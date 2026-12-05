# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""One-shot map localization in a separate process.

Each request (one stereo pair + a guess) creates a fresh cuVSLAM tracker with synchronous SLAM,
calls localize_in_map() once and returns the rig pose in the map. Why this way (cuVSLAM 17.0.1 on
the Orin): background SLAM segfaults right after localize_in_map() succeeds; synchronous SLAM that
keeps tracking after localizing runs a ~2.5 s loop closure on every frame; and the Python binding
never releases the GIL, so a 0.3-1 s localization in a thread would stall the image callback.
A fresh tracker per request costs ~15 ms; localizing took 0.3-1 s on double_loop_test.
"""

import copy
import multiprocessing
import time

from cuvslam_bridge import rig


def _worker(conn, cameras, params, map_dir):
    import cuvslam

    left, right, baseline = cameras
    params = copy.deepcopy(params)
    params.setdefault("slam", {})
    params["slam"]["enabled"] = True
    params["slam"]["sync_mode"] = True
    cuvslam.warm_up_gpu()
    conn.send(("ready", str(cuvslam.get_version())))
    while True:
        request = conn.recv()
        if request is None:
            return
        stamp, frame, guess, settings = request
        t0 = time.perf_counter()
        result = {}
        try:
            tracker = rig.make_tracker(cuvslam, left, right, baseline, params)
            tracker.track(stamp, frame)

            def on_finish(pose, error=""):
                result["pose"], result["error"] = pose, str(error)

            tracker.localize_in_map(
                map_dir,
                stamp,
                rig.transform_to_pose(cuvslam, guess),
                list(frame),
                cuvslam.Tracker.SlamLocalizationSettings(**settings),
                lambda: None,
                on_finish,
            )
            del tracker
        except Exception as e:  # report, keep serving
            result = {"pose": None, "error": f"{type(e).__name__}: {e}"}
        pose = result.get("pose")
        conn.send(
            (
                "result",
                stamp,
                rig.pose_to_transform(pose) if pose is not None else None,
                result.get("error", "no result"),
                time.perf_counter() - t0,
            )
        )


class Localizer:
    """Runs _worker in a spawned process; one request at a time."""

    def __init__(self, cameras, params, map_dir):
        ctx = multiprocessing.get_context(
            "spawn"
        )  # never fork a process that holds CUDA
        self._conn, child = ctx.Pipe()
        self._proc = ctx.Process(
            target=_worker, args=(child, cameras, params, map_dir), daemon=True
        )
        self._proc.start()
        self.ready = False
        self.busy = False

    def request(self, stamp, frame, guess, settings):
        self._conn.send((stamp, tuple(frame), guess, settings))
        self.busy = True

    def poll(self):
        """(stamp, map_T_rig or None, error, seconds) when a result is waiting, else None."""
        while self._conn.poll():
            msg = self._conn.recv()
            if msg[0] == "ready":
                self.ready = True
                continue
            self.busy = False
            return msg[1:]
        if not self._proc.is_alive():
            raise RuntimeError(
                f"localizer process died (exit code {self._proc.exitcode})"
            )
        return None

    def close(self):
        try:
            self._conn.send(None)
        except (BrokenPipeError, OSError):
            pass
        self._proc.join(2.0)
        if self._proc.is_alive():
            self._proc.terminate()
