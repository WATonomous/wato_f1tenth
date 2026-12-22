#!/usr/bin/env python3
"""Infrared frame rate and drops in a car bag (REALSENSE_MODE=vslam, bag preset car_vslam).

Reads the mcap file with plain Python + numpy: the car's host Python has no mcap or ROS packages.
Run it on the car, piped over SSH, so nothing is copied or left there:
    ssh <car> 'cd <checkout>/bags && python3 - <bag dir>' < agents/scripts/bags/frame_gaps.py
Also reads a bag that was never closed (power cut), up to its last whole record.
"""
import glob
import mmap
import os
import struct
import sys

import numpy as np

TOPICS = ["/camera/camera/infra1/image_rect_raw/zstd", "/camera/camera/infra2/image_rect_raw/zstd", "/hal/imu", "/hal/scan"]


def records(buf, pos, end):
    while pos + 9 <= end:
        op = buf[pos]
        ln = struct.unpack_from("<Q", buf, pos + 1)[0]
        if op == 0 or op > 0x0F or pos + 9 + ln > end:
            break
        yield op, pos + 9, ln
        pos += 9 + ln


def read(bag):
    out = {t: [] for t in TOPICS}  # (log_time, header stamp, payload bytes)
    for path in sorted(glob.glob(os.path.join(bag, "*.mcap"))):
        chan = {}
        with open(path, "rb") as f:
            mm = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)

            def handle(buf, op, p, ln):
                if op == 0x04:
                    cid = struct.unpack_from("<H", buf, p)[0]
                    n = struct.unpack_from("<I", buf, p + 4)[0]
                    chan[cid] = bytes(buf[p + 8:p + 8 + n]).decode()
                elif op == 0x05:
                    cid, _s, log_time = struct.unpack_from("<HIQ", buf, p)
                    topic = chan.get(cid)
                    if topic in out:
                        sec, nsec = struct.unpack_from("<iI", buf, p + 22 + 4)
                        out[topic].append((log_time * 1e-9, sec + nsec * 1e-9, ln - 22))

            for op, p, ln in records(mm, 8, len(mm)):
                if op == 0x06:
                    clen = struct.unpack_from("<I", mm, p + 28)[0]
                    if bytes(mm[p + 32:p + 32 + clen]):
                        sys.exit("compressed chunks are not supported")
                    size = struct.unpack_from("<Q", mm, p + 32 + clen)[0]
                    start = p + 40 + clen
                    for op2, p2, ln2 in records(mm, start, start + size):
                        handle(mm, op2, p2, ln2)
                elif op in (0x04, 0x05):
                    handle(mm, op, p, ln)
                elif op == 0x0F:
                    break
    return {k: np.array(v) for k, v in out.items()}


d = read(sys.argv[1])
i1, i2 = d[TOPICS[0]], d[TOPICS[1]]
t0 = i1[0, 0]
dur = i1[-1, 0] - t0
print("bag %s: infra1 %d, infra2 %d frames over %.1f s (%.1f / %.1f Hz)"
      % (os.path.basename(sys.argv[1].rstrip("/")), len(i1), len(i2), dur, len(i1) / dur, len(i2) / dur))
for name, a in (("infra1", i1), ("infra2", i2)):
    st = np.sort(a[:, 1])
    dt = np.diff(st) * 1000
    k = np.round(dt / (1000 / 60.0)).astype(int)  # gap in camera frame periods
    print("  %s header-stamp gaps (in 60 Hz frame periods): 1: %.1f %%, 2: %.1f %%, 3: %.1f %%, 4+: %.1f %%, median %.1f ms, longest %.0f ms"
          % (name, 100 * np.mean(k == 1), 100 * np.mean(k == 2), 100 * np.mean(k == 3), 100 * np.mean(k >= 4), np.median(dt), dt.max()))
    lat = (a[:, 0] - a[:, 1]) * 1000
    print("  %s stamp -> written latency: median %.0f ms, p95 %.0f ms, max %.0f ms; frame size median %.0f KB"
          % (name, np.median(lat), np.percentile(lat, 95), lat.max(), np.median(a[:, 2]) / 1024))
# pattern over time: frames per second, per 1 s bin
b = np.floor(i1[:, 1] - i1[:, 1].min()).astype(int)
per_s = np.bincount(b)[1:-1]
print("  infra1 frames per second: min %d, p10 %d, median %d, max %d; seconds at >= 58: %d of %d"
      % (per_s.min(), np.percentile(per_s, 10), np.median(per_s), per_s.max(), np.sum(per_s >= 58), len(per_s)))
print("  first 40 s, frames per second:", " ".join(str(x) for x in per_s[:40]))
# do the two cameras drop the same frames?
s1, s2 = set(np.round(i1[:, 1], 4)), set(np.round(i2[:, 1], 4))
print("  stamps in both: %d, only infra1: %d, only infra2: %d (same stamps = drops happen per frameset, upstream of the split)"
      % (len(s1 & s2), len(s1 - s2), len(s2 - s1)))
for t in TOPICS[2:]:
    a = d[t]
    if len(a) > 2:
        dt = np.diff(np.sort(a[:, 1])) * 1000
        print("  %s: %.1f Hz, longest gap %.0f ms" % (t, len(a) / (a[-1, 0] - a[0, 0]), dt.max()))
