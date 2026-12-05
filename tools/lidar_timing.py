"""LiDAR point timing (step 6b-2, bench main/main.cpp "l2_lidar_timing") -> tuning::lidar_point_time_offset_us.

map_builder places each LiDAR point with the pose at (point time + lidar_point_time_offset_us), the point time being
its packet's timestamp + 1 deg per point at the rpm. If that time is off by dt while the robot turns at omega, every
point is rotated by omega x dt: a wall smears and turns, one way while spinning CCW and the other way spinning CW.

The bench records a still scan (A), 2 turns CCW, 2 turns CW and a still scan (B), all in the RAW LiDAR frame. This tool
applies geometry.h (lidar_pose, lidar_direction_sign), finds the walls in still A, and tries offsets: the right one
puts the points of both spins back on those walls. It reports the offset per spin (they must agree), how sharp the
walls are with and without it, and how far the IMU heading moved after the 4 turns (still B vs still A).

Usage:
    log the bench with the dashboard (Bench tab) or tools/telem_rx.py --no-plot; the newest log of either is used
    python tools/lidar_timing.py [telem_logs/<run>] [--run N] [--plot] [--save fig.png]
    python tools/lidar_timing.py --selftest   (synthetic spins with a known timing error)
"""

import argparse
import math
import os
import random
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lidar_calib as lc  # noqa: E402  (csv reading, log roots, wall fitting)

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
GEOM_H = os.path.join(ROOT, "components", "config", "include", "geometry.h")
TUNING_H = os.path.join(ROOT, "components", "config", "include", "tuning.h")

# Mirrors of main.cpp (keep in step)
TAG_STILL_A, TAG_CCW, TAG_CW, TAG_STILL_B = 1, 2, 3, 4
NAMES = {TAG_STILL_A: "still A", TAG_CCW: "spin CCW", TAG_CW: "spin CW", TAG_STILL_B: "still B"}

MIN_R_M, MAX_R_M = 0.15, 1.5
SEARCH_MS, STEP_MS = 40.0, 0.25
TRUNC_M = 0.03            # a point further than this from every wall counts as clutter (fixed cost)
NOMINAL_RPM = 250.0


# ---------------------------------------------------------------- firmware constants
def read_geometry():
    """-> (x m, y m, yaw rad, sign) from geometry.h, so the tool always uses what the robot uses."""
    txt = open(GEOM_H, encoding="utf-8").read()
    m = re.search(r"lidar_pose\s*=\s*\{\s*([-\d.]+)f?\s*,\s*([-\d.]+)f?\s*,\s*([-\d.]+)f?\s*\}", txt)
    s = re.search(r"lidar_direction_sign\s*=\s*([-\d.]+)f?", txt)
    if not m or not s:
        sys.exit(f"could not read lidar_pose / lidar_direction_sign from {GEOM_H}")
    return float(m.group(1)), float(m.group(2)), float(m.group(3)), float(s.group(1))


def read_offset_now():
    m = re.search(r"lidar_point_time_offset_us\s*=\s*(-?\d+)", open(TUNING_H, encoding="utf-8").read())
    return int(m.group(1)) if m else 0


# ---------------------------------------------------------------- loading
def load(folder, run):
    """-> dict: pose (t s, x, y, yaw unwrapped), pts {tag: (t s, raw deg, range m)}, rpm, texts, run"""
    pts_rows = {}
    for r in lc.read_csv(os.path.join(folder, "points.csv")):
        tag = int(float(r.get("tag", 0) or 0))
        if tag:
            pts_rows.setdefault(tag >> 4, []).append(r)
    if not pts_rows:
        sys.exit(f"{folder}/points.csv has no bench points (tag != 0): wrong bench?")
    run = max(pts_rows) if run is None else run
    if run not in pts_rows:
        sys.exit(f"run {run} not in the log (runs {sorted(pts_rows)})")

    mt, mx, my, myaw = [], [], [], []
    for r in lc.read_csv(os.path.join(folder, "motion.csv")):
        if int(float(r["step"])) == run:
            mt.append(float(r["t_s"]))
            mx.append(float(r["x_m"]))
            my.append(float(r["y_m"]))
            myaw.append(float(r["yaw_rad"]))
    if len(mt) < 100:
        sys.exit("motion.csv has (almost) no poses for this run")
    o = np.argsort(mt)
    pose = tuple(np.asarray(v, float)[o] for v in (mt, mx, my, myaw))
    pose = (pose[0], pose[1], pose[2], np.unwrap(pose[3]))

    rpms = [float(r["extra"]) / 10.0 for r in lc.read_csv(os.path.join(folder, "loop_stats.csv"))
            if r.get("source") == "LIDAR" and pose[0][0] <= float(r["t_s"]) <= pose[0][-1] and float(r["extra"]) > 0]
    rpm = float(np.median(rpms)) if rpms else NOMINAL_RPM
    us_per_deg = 60e6 / (rpm * 360.0)

    acc = {}
    for r in pts_rows[run]:
        if "sector_t_us" in r:      # dashboard log: t_us = record time, sector_t_us = packet time (low 32 bits)
            hdr_us, low = float(r["t_us"]), int(float(r["sector_t_us"]))
        else:                       # telem_rx.py log: t_s = record time, t_us = packet time
            hdr_us, low = float(r["t_s"]) * 1e6, int(float(r["t_us"]))
        t_pkt = hdr_us - ((int(round(hdr_us)) - low) % (1 << 32))
        lst = acc.setdefault(int(float(r["tag"])) & 0x0F, ([], [], []))
        for i in range(int(float(r["count"]))):
            x, y = float(r[f"x{i}"]), float(r[f"y{i}"])
            a = math.degrees(math.atan2(y, x)) % 360.0
            d = round(a)
            if abs(a - d) > 0.45:   # not on a whole degree: not a raw-frame point
                continue
            d %= 360
            lst[0].append((t_pkt + (d % 4) * us_per_deg) * 1e-6)
            lst[1].append(d)
            lst[2].append(math.hypot(x, y) / 1000.0)
    pts = {k: tuple(np.asarray(v, float) for v in lst) for k, lst in acc.items()}
    texts = [(float(r["t_s"]), r["source"], r["text"]) for r in lc.read_csv(os.path.join(folder, "text.csv"))]
    return {"run": run, "pose": pose, "pts": pts, "rpm": rpm, "texts": texts}


# ---------------------------------------------------------------- geometry
def robot_xy(deg, rng, geom):
    lx, ly, yaw, sign = geom
    a = sign * np.radians(deg) + yaw
    return lx + rng * np.cos(a), ly + rng * np.sin(a)


def to_world(p, pose, t_query):
    """robot-frame points at times t_query -> world (odometry frame), pose interpolated; mask = inside the pose log"""
    t, x, y, yaw = pose
    ok = (t_query >= t[0]) & (t_query <= t[-1])
    px, py, pa = np.interp(t_query, t, x), np.interp(t_query, t, y), np.interp(t_query, t, yaw)
    c, s = np.cos(pa), np.sin(pa)
    return px + c * p[0] - s * p[1], py + s * p[0] + c * p[1], ok


def wall_dist(wx, wy, lines):
    d = np.full(wx.shape, np.inf)
    for (a, rho) in lines:
        d = np.minimum(d, np.abs(wx * math.cos(a) + wy * math.sin(a) - rho))
    return d


def spin_rate(pose, t_pts):
    t, _, _, yaw = pose
    w = np.gradient(yaw, t)
    return float(np.median(np.abs(np.interp(t_pts, t, w))))


def analyse(data, geom):
    pts, pose = data["pts"], data["pose"]
    for k in (TAG_STILL_A, TAG_CCW, TAG_CW):
        if k not in pts or len(pts[k][0]) < 500:
            return {"error": f"{NAMES[k]}: too few points ({len(pts.get(k, [[]])[0])})"}
    keep = {k: (v[2] >= MIN_R_M) & (v[2] <= MAX_R_M) for k, v in pts.items()}
    rob = {k: robot_xy(v[1][keep[k]], v[2][keep[k]], geom) for k, v in pts.items()}
    tq = {k: v[0][keep[k]] for k, v in pts.items()}

    # reference walls: still A in the world frame (standing still: timing does not matter)
    wx, wy, ok = to_world(rob[TAG_STILL_A], pose, tq[TAG_STILL_A])
    ref = list(zip(wx[ok], wy[ok]))
    _, lines = lc.find_walls(ref, random.Random(1))
    lines = [ln for ln, n in lines]
    if not lines:
        return {"error": "no walls found in still A"}
    d_ref = wall_dist(wx[ok], wy[ok], lines)
    ref_rms = float(np.sqrt(np.mean(d_ref[d_ref < TRUNC_M] ** 2)))

    offs = np.arange(-SEARCH_MS, SEARCH_MS + 1e-9, STEP_MS)

    def cost_curve(k):
        out = []
        for dt in offs:
            x, y, ok = to_world(rob[k], pose, tq[k] + dt * 1e-3)
            d = np.minimum(wall_dist(x[ok], y[ok], lines), TRUNC_M)
            out.append(float(np.mean(d ** 2)))
        return np.asarray(out)

    def best_of(c):
        i = int(np.argmin(c))
        if 0 < i < len(c) - 1:      # parabola through the 3 lowest
            den = c[i - 1] - 2 * c[i] + c[i + 1]
            frac = 0.5 * (c[i - 1] - c[i + 1]) / den if den > 0 else 0.0
            return offs[i] + frac * STEP_MS
        return offs[i]

    def sharp(k, dt_ms):
        x, y, ok = to_world(rob[k], pose, tq[k] + dt_ms * 1e-3)
        d = wall_dist(x[ok], y[ok], lines)
        on = d < TRUNC_M
        return float(np.sqrt(np.mean(d[on] ** 2))), int(on.sum())

    res = {"lines": lines, "ref_rms": ref_rms, "offs": offs, "rpm": data["rpm"], "rob": rob, "tq": tq}
    curves = {k: cost_curve(k) for k in (TAG_CCW, TAG_CW)}
    res["curves"] = curves
    res["best"] = {k: best_of(c) for k, c in curves.items()}
    res["both"] = best_of(curves[TAG_CCW] + curves[TAG_CW])
    res["rate"] = {k: spin_rate(pose, tq[k]) for k in (TAG_CCW, TAG_CW)}
    res["sharp"] = {k: (sharp(k, 0.0), sharp(k, res["both"])) for k in (TAG_CCW, TAG_CW)}

    # IMU heading after 4 turns: walls of still B vs still A (same walls; robot did not move)
    if TAG_STILL_B in pts and len(pts[TAG_STILL_B][0]) > 500:
        bx, by, okb = to_world(rob[TAG_STILL_B], pose, tq[TAG_STILL_B])
        best_rot, best_c = 0.0, None
        for rot in np.arange(-3.0, 3.0001, 0.02):           # rotate B about the robot, find the fit to A's walls
            c, s = math.cos(math.radians(rot)), math.sin(math.radians(rot))
            cx, cy = float(np.mean(pose[1])), float(np.mean(pose[2]))
            x = cx + c * (bx[okb] - cx) - s * (by[okb] - cy)
            y = cy + s * (bx[okb] - cx) + c * (by[okb] - cy)
            v = float(np.mean(np.minimum(wall_dist(x, y, lines), TRUNC_M) ** 2))
            if best_c is None or v < best_c:
                best_rot, best_c = rot, v
        res["imu_drift_deg"] = -best_rot
    return res


# ---------------------------------------------------------------- report
def report(res, geom, data):
    if "error" in res:
        sys.exit("FAILED: " + res["error"])
    ok = lambda good: "ok   " if good else "CHECK"
    now = read_offset_now()
    print(f"\ngeometry.h used: lidar_pose = ({geom[0] * 1000:.0f}, {geom[1] * 1000:.0f}) mm, "
          f"yaw {math.degrees(geom[2]):+.2f} deg, sign {geom[3]:+.0f};  LiDAR {res['rpm']:.1f} rpm")
    print(f"walls in still A: {len(res['lines'])}, fit rms {res['ref_rms'] * 1000:.1f} mm (the floor for the spins)")
    print("\n            rate      best offset    wall rms at 0 / at best (points on walls)")
    for k in (TAG_CCW, TAG_CW):
        (r0, n0), (r1, n1) = res["sharp"][k]
        print(f"  {NAMES[k]:9s} {res['rate'][k]:4.2f} rad/s  {res['best'][k]:+7.2f} ms     "
              f"{r0 * 1000:5.1f} / {r1 * 1000:5.1f} mm  ({n0} / {n1})")
    gap = res["best"][TAG_CCW] - res["best"][TAG_CW]
    print(f"\nchecks")
    print(f"  {ok(abs(gap) < 2.0)} CCW vs CW offsets differ by {gap:+.2f} ms (same timing both ways)")
    w = 0.5 * (res["rate"][TAG_CCW] + res["rate"][TAG_CW])
    print(f"  at {w:.2f} rad/s an offset of {res['both']:+.1f} ms turns the scan by {math.degrees(w * res['both'] * 1e-3):+.2f} deg "
          f"= {w * abs(res['both']) * 1e-3 * 1000:.1f} mm at 1 m")
    if "imu_drift_deg" in res:
        dr = res["imu_drift_deg"]
        print(f"  {ok(abs(dr) < 0.5)} IMU heading after 4 turns (still B vs still A walls): {dr:+.2f} deg")
    print(f"\ntuning.h now:      lidar_point_time_offset_us = {now};")
    print(f"tuning.h proposed: lidar_point_time_offset_us = {int(round(res['both'] * 1000))};   (both spins together)")


def plot(res, data, geom, save):
    import matplotlib
    if save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    pose = data["pose"]
    fig, axs = plt.subplots(1, 3, figsize=(17, 6))
    ax = axs[0]
    for k, col in ((TAG_CCW, "tab:blue"), (TAG_CW, "tab:orange")):
        ax.plot(res["offs"], np.sqrt(res["curves"][k]) * 1000, color=col, label=f"{NAMES[k]} best {res['best'][k]:+.1f} ms")
    ax.axvline(res["both"], color="k", ls="--", lw=1, label=f"both {res['both']:+.1f} ms")
    ax.set_xlabel("time offset (ms)")
    ax.set_ylabel("rms distance to the walls, capped (mm)")
    ax.set_title("which offset keeps the walls sharp")
    ax.grid(True)
    ax.legend(fontsize=8)
    for ax, dt, title in ((axs[1], 0.0, "spins with offset 0"), (axs[2], res["both"], f"spins with {res['both']:+.1f} ms")):
        x, y, ok = to_world(res["rob"][TAG_STILL_A], pose, res["tq"][TAG_STILL_A])
        ax.plot(x[ok], y[ok], ".", ms=1, color="k", label="still A")
        for k, col in ((TAG_CCW, "tab:blue"), (TAG_CW, "tab:orange")):
            x, y, ok = to_world(res["rob"][k], pose, res["tq"][k] + dt * 1e-3)
            ax.plot(x[ok], y[ok], ".", ms=1, color=col, alpha=0.5, label=NAMES[k])
        ax.set_aspect("equal")
        ax.grid(True)
        ax.set_title(title)
        ax.set_xlabel("x (m)")
        ax.legend(fontsize=8, markerscale=8, loc="lower left")
    fig.tight_layout()
    if save:
        fig.savefig(save, dpi=120)
        print(f"saved {save}")
    else:
        plt.show()


# ---------------------------------------------------------------- self test
def trapezoid(total, vmax, acc):
    """-> function t -> angle travelled, and its duration"""
    ta = vmax / acc
    da = 0.5 * acc * ta * ta
    if 2 * da > total:
        ta = math.sqrt(total / acc)
        vmax, da = acc * ta, 0.5 * total
    tc = (total - 2 * da) / vmax
    T = 2 * ta + tc

    def f(t):
        if t <= 0:
            return 0.0
        if t < ta:
            return 0.5 * acc * t * t
        if t < ta + tc:
            return da + vmax * (t - ta)
        if t < T:
            u = T - t
            return total - 0.5 * acc * u * u
        return total
    return f, T


def synth(geom, lag_us=4000.0, jitter_us=5000.0, imu_lag_us=3000.0, seed=3):
    """Corner (front wall x 0.72, left wall y 0.35, a back wall x -0.9), robot spinning on the spot. Packet stamps
    are late by lag + U(0, jitter); poses report the yaw imu_lag late. True offset = imu_lag - lag - jitter / 2."""
    rng = random.Random(seed)
    yaw0 = 0.2
    f, T = trapezoid(4 * math.pi, 2.0, 6.0)
    phases = [("still", 4.0, 0), ("ccw", T, 1), ("still", 1.0, 0), ("cw", T, -1), ("still", 1.0, 0), ("still", 4.0, 0)]
    tags = [TAG_STILL_A, TAG_CCW, None, TAG_CW, None, TAG_STILL_B]
    t0s, acc_t = [], 0.0
    for _, d, _ in phases:
        t0s.append(acc_t)
        acc_t += d
    end = acc_t

    def yaw_true(t):
        y = yaw0
        for (kind, d, sgn), t0 in zip(phases, t0s):
            if t > t0 and sgn:
                y += sgn * f(min(t - t0, d))
        return y

    def tag_at(t):
        for (kind, d, _), t0, tg in zip(phases, t0s, tags):
            if t0 <= t < t0 + d:
                return tg
        return None

    walls = [(0.0, 0.72), (math.pi / 2, 0.35), (math.pi, 0.9)]
    lx, ly, yaw_off, sign = geom
    tp = np.arange(0.0, end, 0.005)
    pose = (tp, np.zeros_like(tp), np.zeros_like(tp), np.array([yaw_true(t - imu_lag_us * 1e-6) for t in tp]))
    us_per_deg = 60e6 / (250.0 * 360.0)
    acc = {}
    t, deg = 0.0, 0
    while t < end - 0.05:
        stamp = t + (3 * us_per_deg + lag_us + rng.uniform(0, jitter_us)) * 1e-6   # packet sent after its last point
        tg = tag_at(t)
        for j in range(4):
            tj = t + j * us_per_deg * 1e-6
            y = yaw_true(tj)
            a = y + sign * math.radians(deg + j) + yaw_off
            ox, oy = lx * math.cos(y) - ly * math.sin(y), lx * math.sin(y) + ly * math.cos(y)
            best = None
            for (wa, rho) in walls:
                den = math.cos(a - wa)
                if den > 1e-6:
                    r = (rho - (ox * math.cos(wa) + oy * math.sin(wa))) / den
                    best = r if best is None or r < best else best
            if tg is None or best is None or rng.random() < 0.1:
                continue
            r = best + rng.gauss(0.0, 0.006)
            if MIN_R_M <= r <= 6.0:
                lst = acc.setdefault(tg, ([], [], []))
                lst[0].append(stamp + j * us_per_deg * 1e-6)   # the firmware's point time: stamp + j deg
                lst[1].append((deg + j) % 360)
                lst[2].append(r)
        t += 4 * us_per_deg * 1e-6
        deg = (deg + 4) % 360
    pts = {k: tuple(np.asarray(v, float) for v in lst) for k, lst in acc.items()}
    truth_ms = (imu_lag_us - lag_us - jitter_us / 2 - 3 * us_per_deg) * 1e-3
    return {"run": 1, "pose": pose, "pts": pts, "rpm": 250.0, "texts": []}, truth_ms


def selftest():
    geom = read_geometry()
    data, truth = synth(geom)
    res = analyse(data, geom)
    if "error" in res:
        sys.exit("SELFTEST FAILED: " + res["error"])
    report(res, geom, data)
    err = res["both"] - truth
    gap = res["best"][TAG_CCW] - res["best"][TAG_CW]
    print(f"\nselftest: true offset {truth:+.2f} ms, found {res['both']:+.2f} ms (error {err:+.2f}), "
          f"CCW-CW {gap:+.2f} ms, IMU drift {res.get('imu_drift_deg', float('nan')):+.2f} deg")
    good = abs(err) < 0.6 and abs(gap) < 1.5 and abs(res.get("imu_drift_deg", 9)) < 0.1
    print("SELFTEST", "PASSED" if good else "FAILED")
    return 0 if good else 1


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", nargs="?", help="log folder (default: newest with points.csv)")
    ap.add_argument("--run", type=int, help="bench run number (default: the last one in the log)")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--save", help="save the plot to this file instead of showing it")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    folder = args.folder or lc.newest_log(lc.LOG_ROOTS)
    data = load(folder, args.run)
    geom = read_geometry()
    n = {NAMES[k]: len(v[0]) for k, v in sorted(data["pts"].items())}
    print(f"log {folder}, run {data['run']}: points {n}")
    for t, src, txt in data["texts"]:
        if src in ("CTRL", "LIDAR") and not txt.startswith("touch"):
            print(f"  {t:8.2f} {src:5s} {txt}")
    res = analyse(data, geom)
    report(res, geom, data)
    if args.plot or args.save:
        plot(res, data, geom, args.save)
    return 0


if __name__ == "__main__":
    sys.exit(main())
