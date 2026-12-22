#!/usr/bin/env python3
"""Where does an autonomous lap lose time against the raceline?

Splits the speed deficit along the chain raceline -> Stanley command (/hal/drive/autonomy) ->
speed limiter output (/control/speed_limiter) -> wheel speed (/hal/odom), and says how much time each
step costs and where on the lap. Uses the longest autonomous run in the bag.

Plain Python + numpy + scipy (the car's host Python has these, but no mcap or ROS packages). Run it
on the car, piped over SSH, so nothing is copied or left there:
    ssh <car> 'cd <checkout>/bags && python3 - <bag dir> [<bag dir> ...]' < agents/scripts/bags/speed_chain.py
The split between layers is an estimate: a sample's lost time is shared out in proportion to each
layer's speed deficit.
"""
import glob
import math
import mmap
import os
import struct
import sys

import numpy as np

TOPICS = ["/hal/localization/odom", "/hal/odom", "/hal/ekf_odom", "/hal/drive/autonomy", "/hal/dead_man_switch",
          "/control/active_input", "/global_planner/path", "/control/speed_limiter", "/sensors/core"]
L_STEER = 0.3302  # the limiter's wheelbase (vesc.yaml)
MAX_ACCEL = 3.3   # vesc.yaml max_accel


def records(buf, pos, end):
    while pos + 9 <= end:
        op = buf[pos]
        ln = struct.unpack_from("<Q", buf, pos + 1)[0]
        if op == 0 or op > 0x0F or pos + 9 + ln > end:
            break
        yield op, pos + 9, ln
        pos += 9 + ln


def read_bag(bag):
    out = {t: [] for t in TOPICS}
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
                    cid, _s, lt = struct.unpack_from("<HIQ", buf, p)
                    tp = chan.get(cid)
                    if tp in out:
                        out[tp].append((lt * 1e-9, bytes(buf[p + 22:p + ln])))

            for op, p, ln in records(mm, 8, len(mm)):
                if op == 0x06:
                    clen = struct.unpack_from("<I", mm, p + 28)[0]
                    if bytes(mm[p + 32:p + 32 + clen]):
                        sys.exit("compressed chunks not supported")
                    size = struct.unpack_from("<Q", mm, p + 32 + clen)[0]
                    s0 = p + 40 + clen
                    for op2, p2, ln2 in records(mm, s0, s0 + size):
                        handle(mm, op2, p2, ln2)
                elif op in (0x04, 0x05):
                    handle(mm, op, p, ln)
                elif op == 0x0F:
                    break
    return out


class Cdr:
    def __init__(self, b):
        self.b, self.p = b, 4

    def get(self, fmt, size, n=1):
        self.p = 4 + ((self.p - 4 + size - 1) // size) * size
        v = struct.unpack_from("<%d%s" % (n, fmt), self.b, self.p)
        self.p += size * n
        return v

    def string(self):
        n = self.get("I", 4)[0]
        s = self.b[self.p:self.p + n - 1].decode()
        self.p += n
        return s

    def header(self):
        self.get("i", 4)
        self.get("I", 4)
        return self.string()


def dec_odom(b):
    r = Cdr(b)
    r.header()
    r.string()
    x, y, _z, qx, qy, qz, qw = r.get("d", 8, 7)
    r.get("d", 8, 36)
    tw = r.get("d", 8, 6)
    return x, y, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)), tw[0], tw[5]


def dec_ack(b):
    r = Cdr(b)
    r.header()
    v = r.get("f", 4, 5)
    return v[0], v[2]


def dec_path(b):
    r = Cdr(b)
    r.header()
    n = r.get("I", 4)[0]
    pts = []
    for _ in range(n):
        r.header()
        pts.append(r.get("d", 8, 7)[:3])
    return np.array(pts)


def dec_lim(b):
    r = Cdr(b)
    r.header()
    target, limited, _ma, _md = r.get("f", 4, 4)
    r.p += 2
    eff, meas = r.get("f", 4, 2)
    return target, limited, eff, meas


def dec_vesc(b):
    r = Cdr(b)
    r.header()
    v = r.get("d", 8, 13)
    return v[2], v[6], v[7]  # motor current, duty, erpm


def table(msgs, dec):
    return np.array([m[0] for m in msgs]), np.array([dec(m[1]) for m in msgs], dtype=float)


def hold(ts, vs, t):
    return vs[np.clip(np.searchsorted(ts, t, side="right") - 1, 0, len(ts) - 1)]


def analyse(bag):
    raw = read_bag(bag)
    t, loc = table(raw["/hal/localization/odom"], dec_odom)
    t_od, od = table(raw["/hal/odom"], dec_odom)
    t_ekf, ekf = table(raw["/hal/ekf_odom"], dec_odom)
    t_a, aut = table(raw["/hal/drive/autonomy"], dec_ack)
    t_l, lim = table(raw["/control/speed_limiter"], dec_lim)
    t_v, ves = table(raw["/sensors/core"], dec_vesc)
    pts = dec_path(raw["/global_planner/path"][-1][1])
    closed = np.vstack([pts, pts[:1]])
    s_wp = np.concatenate([[0], np.cumsum(np.hypot(np.diff(closed[:, 0]), np.diff(closed[:, 1])))])
    lap = s_wp[-1]
    ds = 0.02
    sd = np.arange(0, lap, ds)
    px, py, pv = (np.interp(sd, s_wp, closed[:, i]) for i in range(3))
    from scipy.spatial import cKDTree
    tree = cKDTree(np.c_[px, py])

    x, y = loc[:, 0], loc[:, 1]
    _, idx = tree.query(np.c_[x, y])
    s = idx * ds
    vref = pv[idx]
    v = np.interp(t, t_od, od[:, 3])
    wz = np.interp(t, t_ekf, ekf[:, 4])
    steer = hold(t_a, aut[:, 0], t)
    vcmd = hold(t_a, aut[:, 1], t)
    vlim = np.interp(t, t_l, lim[:, 1])
    eff = hold(t_l, lim[:, 2], t)
    erpm = np.interp(t, t_v, ves[:, 2])
    duty = np.interp(t, t_v, ves[:, 1])
    dm_t = np.array([m[0] for m in raw["/hal/dead_man_switch"]])
    dm_v = np.array([m[1][4] for m in raw["/hal/dead_man_switch"]])
    dead = hold(dm_t, dm_v, t) > 0
    ai_t = np.array([m[0] for m in raw["/control/active_input"]])
    ai_v = np.array([Cdr(m[1]).string() for m in raw["/control/active_input"]])
    auto = (hold(ai_t, ai_v, t) == "autonomy") & (t >= ai_t[0]) & dead & (vcmd > 0.05)
    # the longest autonomous run
    e = np.flatnonzero(np.diff(np.concatenate([[0], auto.astype(int), [0]])))
    a, b = max(zip(e[::2], e[1::2]), key=lambda r: r[1] - r[0])
    sl = slice(a, b)
    T = t[sl]
    dt = np.diff(np.append(T, T[-1]))
    S = s[sl]
    dS = np.diff(S)
    dS = np.where(dS < -lap / 2, dS + lap, np.where(dS > lap / 2, dS - lap, dS))
    dist = dS.sum()
    plan_t = np.sum(np.abs(dS) / np.maximum(vref[sl][:-1], 0.3))
    print("=" * 96)
    print("BAG %s: autonomous run %.1f s over %.1f m (%.2f laps); the raceline covers the same stretch in %.1f s (+%.1f s)"
          % (os.path.basename(bag.rstrip("/")), T[-1] - T[0], dist, dist / lap, plan_t, T[-1] - T[0] - plan_t))

    V, VR, VC, VL = v[sl], vref[sl], vcmd[sl], vlim[sl]
    loss = dt * (1 - V / np.maximum(VR, 0.3))
    d1 = np.clip(VR - VC, 0, None)
    d2 = np.clip(VC - VL, 0, None)
    d3 = np.clip(VL - V, 0, None)
    tot = d1 + d2 + d3
    pos = (loss > 0) & (tot > 0)
    w = np.where(pos, loss / np.where(tot > 0, tot, 1), 0)
    EFF, STEER = eff[sl], steer[sl]
    launch = V < 1.5
    derate = (~launch) & (EFF < MAX_ACCEL - 0.05)
    choke = V > 8.0
    buckets = {
        "1 Stanley commands below the raceline (speed_lookahead_s: brakes early)": (w * d1).sum(),
        "2a limiter: launch blend below launch_blend_speed": (w * d2 * launch).sum(),
        "2b limiter: corner derating (steering-based friction circle, min_corner_accel floor)": (w * d2 * derate).sum(),
        "2c limiter: plain max_accel cap while behind the raceline": (w * d2 * (~launch & ~derate)).sum(),
        "3a wheel below limiter output above 8 m/s (VESC taper from 8.66 m/s)": (w * d3 * choke).sum(),
        "3b wheel below limiter output below 8 m/s (motor lag)": (w * d3 * ~choke).sum(),
    }
    print("  time lost against the raceline, by the layer that held the speed down (sums to %.1f s):" % loss[pos].sum())
    for k, val in buckets.items():
        print("    %-82s %5.2f s" % (k, val))
    print("  time gained (car faster than the raceline): %.2f s" % -loss[loss < 0].sum())

    # the steering-based derating: how big is its lateral-accel estimate vs the real one
    ay_est = V ** 2 * np.tan(np.abs(STEER)) / L_STEER
    ay_real = np.abs(V * wz[sl])
    m = (V > 2) & (ay_est > 1.0)
    print("  limiter's lateral accel estimate (v^2 tan(steer)/L) vs measured (v * yaw rate) when > 1 m/s^2: median %.2f vs %.2f m/s^2, ratio %.2f"
          % (np.median(ay_est[m]), np.median(ay_real[m]), np.median(ay_est[m] / np.maximum(ay_real[m], 0.1))))
    dr = (~launch) & (VC - VL > 0.3)
    print("  while the limiter held the car back (command 0.3+ m/s above its output, moving): %.1f s; effective accel median %.2f, at the 0.5 floor %.0f %% of that time"
          % (dt[dr].sum(), np.median(EFF[dr]) if dr.any() else float("nan"), 100 * np.mean(EFF[dr] <= 0.55) if dr.any() else 0))
    print("  top speed: wheel %.2f m/s (raceline up to %.2f); time above 8 m/s %.1f s; max ERPM %.0f (taper starts at 40000), max duty %.2f"
          % (V.max(), VR.max(), dt[V > 8].sum(), np.abs(erpm[sl]).max(), np.abs(duty[sl]).max()))
    early = (VC < VR - 0.5) & (V > 3)
    print("  Stanley command 0.5+ m/s below the raceline at the car while above 3 m/s: %.1f s (mean gap %.2f m/s)"
          % (dt[early].sum(), np.mean((VR - VC)[early]) if early.any() else 0))

    # where on the lap: 5 m bins
    bins = (S // 5).astype(int)
    print("  where it is lost (5 m bins, worst 8): s range, time lost, raceline / command / limiter / wheel mean speed, main layer")
    rows = []
    for k in np.unique(bins):
        q = bins == k
        lo = loss[q & pos].sum()
        parts = [(w * d1)[q].sum(), (w * d2)[q].sum(), (w * d3)[q].sum()]
        rows.append((lo, k, VR[q].mean(), VC[q].mean(), VL[q].mean(), V[q].mean(), ["cmd", "limiter", "wheel"][int(np.argmax(parts))],
                     np.median(EFF[q])))
    for lo, k, a1, a2, a3, a4, who, ef in sorted(rows, reverse=True)[:8]:
        print("    s %5.0f-%-5.0f %5.2f s   %5.2f / %5.2f / %5.2f / %5.2f   %-8s eff accel %.2f" % (k * 5, k * 5 + 5, lo, a1, a2, a3, a4, who, ef))


for bag in sys.argv[1:]:
    analyse(bag)
