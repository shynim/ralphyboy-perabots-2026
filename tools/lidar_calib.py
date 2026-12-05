"""LiDAR calibration from two flat walls (step 6b-1, bench main/main.cpp "l2_lidar_calib").

The bench records the RAW LiDAR scan (driver offset 0, sign +1) standing still (A), drives 0.30 m straight ahead,
and records again (B). This tool fits the FRONT and LEFT walls as lines in each stance and works out:

  direction sign   the left wall must be 90 deg counter-clockwise of the front wall; if it is clockwise, the LDS02RR
                   counts its angles clockwise and geometry::lidar_direction_sign must be -1.
  angle offset     from the drive, not from how square you placed the robot: the walls' distances change by the
                   LiDAR's own motion, which gives the motion direction in the LiDAR frame; the robot moved straight
                   ahead (its odometry says how straight), so offset = robot motion angle - LiDAR motion angle.
                   -> geometry::lidar_pose.yaw_rad (passed to lidar_driver::set_angle_calib).
  position x, y    needs your tape measurements (below) -> geometry::lidar_pose.x_m / y_m.
  checks           robot yaw vs the walls from the drive vs from your tape, corner angle, LiDAR distance moved vs
                   odometry (range scale), wall-normal turn between A (far) and B (near) vs the IMU (an angle error
                   that depends on range shows up here), line-fit noise, half-vs-half repeatability.

Tape measurements, in mm, taken BEFORE touching B7 (robot in stance A), tape horizontal, square to the wall:
  --front-left   front wall -> front of the LEFT tyre (the tread at axle height, nearest the wall)
  --front-right  front wall -> front of the RIGHT tyre
  --side         left wall  -> outer face of the LEFT tyre
  --tyre-width   width of the tyre tread (default 18, a guess: measure it once)
Optional: --lidar-xy "x,y" (mm, from CAD or a ruler): then it also reports the LiDAR range bias per wall.

Usage:
    while the bench runs, record it with the dashboard (Bench tab) or tools/telem_rx.py --no-plot; the newest log of
    either is used unless a folder is given
    python tools/lidar_calib.py [telem_logs/<run>] --front-left 512 --front-right 514 --side 143 [--plot]
    python tools/lidar_calib.py --selftest  (synthetic walls with known answers)
"""

import argparse
import csv
import glob
import math
import os
import random
import statistics
import sys

# Mirrors of the firmware (keep in step):
TRACK_MM = 123.0          # geometry::wheel_track_m (tape, wheel centres, wheels moved 5 Dec)
TYRE_R_MM = 22.5          # nominal 45 mm tyre: the tape goes to its front at axle height
TYRE_W_MM = 18.0          # tyre tread width (a guess, not measured yet)
DRIVE_M = 0.30            # main.cpp k_drive_m
PH_A, PH_B = 2, 5         # main.cpp bench_phase record_a / record_b
GEOM_NOW = (10.0, 0.0, 0.0, 1.0)  # geometry.h lidar_pose x mm, y mm, yaw deg, lidar_direction_sign

MIN_R_M = 0.15
FIT_TOL_M = 0.015         # a point within this of a line belongs to it
CORNER_KEEP_OUT_M = 0.04  # final fits ignore points this close to the other wall (corner mixed returns)
MIN_WALL_POINTS = 150


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def deg(a):
    return math.degrees(a)


# ---------------------------------------------------------------- loading
def read_csv(path):
    """Rows as dicts. Reads telem_rx.py logs (t_s, source, seq) and dashboard session logs (t_us, src, rseq)."""
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        if "t_s" not in r and "t_us" in r:
            r["t_s"] = str(float(r["t_us"]) * 1e-6)
        if "source" not in r and "src" in r:
            r["source"] = r["src"]
    return rows


# telem_rx.py logs here, the dashboard (sibling repo Robot-Dashboard) logs its sessions there
LOG_ROOTS = ["telem_logs", os.path.join("..", "Robot-Dashboard", "telem_logs")]


def newest_log(roots):
    cands = [p for root in roots for p in glob.glob(os.path.join(root, "*", "points.csv"))]
    if not cands:
        sys.exit(f"no points.csv under {' or '.join(roots)} (log the bench with the dashboard or telem_rx.py)")
    return os.path.dirname(max(cands, key=os.path.getmtime))


def load_run(folder, run):
    """-> run, {1: [(x, y) m], 2: [...]}, odometry dict, texts"""
    pts = {}
    for r in read_csv(os.path.join(folder, "points.csv")):
        tag = int(float(r.get("tag", r.get("reserved", 0)) or 0))  # "reserved" in logs before 6 Dec
        if tag == 0:
            continue
        rr, stance = tag >> 4, tag & 0x0F
        n = int(float(r["count"]))
        lst = pts.setdefault(rr, {}).setdefault(stance, [])
        for i in range(n):
            lst.append((float(r[f"x{i}"]) / 1000.0, float(r[f"y{i}"]) / 1000.0))
    if not pts:
        sys.exit(f"{folder}/points.csv has no calibration points (tag != 0): wrong bench?")
    if run is None:
        run = max(pts)
    if run not in pts or 1 not in pts[run] or 2 not in pts[run]:
        sys.exit(f"run {run}: need stances A and B, have runs {sorted(pts)} with "
                 f"{ {k: sorted(v) for k, v in pts.items()} }")

    poses = {PH_A: [], PH_B: []}
    for r in read_csv(os.path.join(folder, "motion.csv")):
        if int(float(r["step"])) == run and int(float(r["phase"])) in poses:
            poses[int(float(r["phase"]))].append((float(r["x_m"]), float(r["y_m"]), float(r["yaw_rad"])))
    if not poses[PH_A] or not poses[PH_B]:
        sys.exit("motion.csv has no poses for stances A and B of this run")

    def med(lst):
        return tuple(statistics.median(p[k] for p in lst) for k in range(3))

    a, b = med(poses[PH_A]), med(poses[PH_B])
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    odo = {"along": dx * c + dy * s, "side": -dx * s + dy * c, "dyaw": wrap(b[2] - a[2]),
           "yaw_spread_a": max(p[2] for p in poses[PH_A]) - min(p[2] for p in poses[PH_A])}
    texts = [(float(r["t_s"]), r["source"], r["text"]) for r in read_csv(os.path.join(folder, "text.csv"))]
    return run, pts[run][1], pts[run][2], odo, texts


# ---------------------------------------------------------------- line fitting
# A line is (a, rho): points with x cos a + y sin a = rho, rho >= 0, so a = direction of the wall's foot point.
def line_dist(p, ln):
    return p[0] * math.cos(ln[0]) + p[1] * math.sin(ln[0]) - ln[1]


def tls(pts):
    n = len(pts)
    cx = sum(p[0] for p in pts) / n
    cy = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - cx) ** 2 for p in pts)
    syy = sum((p[1] - cy) ** 2 for p in pts)
    sxy = sum((p[0] - cx) * (p[1] - cy) for p in pts)
    a = 0.5 * math.atan2(2.0 * sxy, sxx - syy) + math.pi / 2.0  # normal = across the main axis
    rho = cx * math.cos(a) + cy * math.sin(a)
    if rho < 0.0:
        a, rho = a + math.pi, -rho
    return (wrap(a), rho)


def ransac(pts, rng, iters=300):
    sample = pts if len(pts) <= 2500 else rng.sample(pts, 2500)
    best, best_n = None, -1
    for _ in range(iters):
        p, q = rng.sample(sample, 2)
        dx, dy = q[0] - p[0], q[1] - p[1]
        if math.hypot(dx, dy) < 0.05:
            continue
        a = math.atan2(dy, dx) + math.pi / 2.0
        ln = (a, p[0] * math.cos(a) + p[1] * math.sin(a))
        n = sum(1 for r in sample if abs(line_dist(r, ln)) < FIT_TOL_M)
        if n > best_n:
            best, best_n = ln, n
    return best


def refine(pts, ln, other=None):
    """Least-squares fit on the points near ln (minus the corner zone), twice; -> line, inliers, rms."""
    for _ in range(3):
        inl = [p for p in pts if abs(line_dist(p, ln)) < FIT_TOL_M
               and (other is None or abs(line_dist(p, other)) > CORNER_KEEP_OUT_M)]
        if len(inl) < 10:
            return ln, inl, float("nan")
        ln = tls(inl)
    rms = math.sqrt(sum(line_dist(p, ln) ** 2 for p in inl) / len(inl))
    return ln, inl, rms


def find_walls(pts, rng):
    """The two most-supported lines that are ~90 deg apart -> [(line, n)] x2."""
    lines, rest = [], list(pts)
    for _ in range(5):
        if len(rest) < MIN_WALL_POINTS:
            break
        ln = ransac(rest, rng)
        if ln is None:
            break
        ln, inl, _ = refine(rest, ln)
        if len(inl) < MIN_WALL_POINTS:
            break
        lines.append((ln, len(inl)))
        rest = [p for p in rest if abs(line_dist(p, ln)) >= 2.0 * FIT_TOL_M]
    best, best_n = None, -1
    for i in range(len(lines)):
        for j in range(i + 1, len(lines)):
            gap = abs(abs(wrap(lines[i][0][0] - lines[j][0][0])) - math.pi / 2.0)
            if gap < math.radians(12.0) and lines[i][1] + lines[j][1] > best_n:
                best, best_n = (lines[i], lines[j]), lines[i][1] + lines[j][1]
    return best, lines


def solve2(r0, r1, b):
    """[r0; r1] x = b for 2-vectors."""
    det = r0[0] * r1[1] - r0[1] * r1[0]
    return ((b[0] * r1[1] - r0[1] * b[1]) / det, (r0[0] * b[1] - b[0] * r1[0]) / det)


def unit(a):
    return (math.cos(a), math.sin(a))


# ---------------------------------------------------------------- the calibration
def calibrate(ptsA, ptsB, odo, tape, max_r, seed=1):
    rng = random.Random(seed)
    ptsA = [p for p in ptsA if MIN_R_M <= math.hypot(*p) <= max_r]
    ptsB = [p for p in ptsB if MIN_R_M <= math.hypot(*p) <= max_r]
    pairA, linesA = find_walls(ptsA, rng)
    pairB, linesB = find_walls(ptsB, rng)
    if pairA is None or pairB is None:
        return {"error": f"no two perpendicular walls found within {max_r} m "
                         f"(lines A {[(round(deg(l[0][0]), 1), round(l[0][1], 3), l[1]) for l in linesA]}, "
                         f"B {[(round(deg(l[0][0]), 1), round(l[0][1], 3), l[1]) for l in linesB]})"}

    # Same wall in A and B: closest normal direction (the robot turns < 2 deg between them).
    wa = [pairA[0][0], pairA[1][0]]
    wb = [pairB[0][0], pairB[1][0]]
    if abs(wrap(wa[0][0] - wb[0][0])) > abs(wrap(wa[0][0] - wb[1][0])):
        wb.reverse()
    # Front wall = the one the drive came closer to.
    if (wa[1][1] - wb[1][1]) > (wa[0][1] - wb[0][1]):
        wa.reverse()
        wb.reverse()
    # Final fits with the corner zone kept out.
    fA, inFA, rmsFA = refine(ptsA, wa[0], wa[1])
    lA, inLA, rmsLA = refine(ptsA, wa[1], wa[0])
    fB, inFB, rmsFB = refine(ptsB, wb[0], wb[1])
    lB, inLB, rmsLB = refine(ptsB, wb[1], wb[0])

    # Direction sign: left wall normal 90 deg CCW of the front one in a CCW-counting frame.
    turn = wrap(lA[0] - fA[0])
    sign = 1.0 if turn > 0.0 else -1.0
    if abs(abs(turn) - math.pi / 2.0) > math.radians(12.0):
        return {"error": f"walls are {deg(turn):.1f} deg apart, not ~90"}
    if sign < 0.0:  # work in the sign-corrected frame: angle_s = sign * raw
        fA, lA, fB, lB = [(wrap(-ln[0]), ln[1]) for ln in (fA, lA, fB, lB)]

    # LiDAR motion A -> B in its own A frame: each wall's distance shrinks by normal . motion.
    dF, dL = fA[1] - fB[1], lA[1] - lB[1]
    v = solve2(unit(fA[0]), unit(lA[0]), (dF, dL))
    beta = math.atan2(odo["side"], odo["along"])          # robot motion angle in robot A frame
    offset = wrap(beta - math.atan2(v[1], v[0]))           # robot angle = sign * raw + offset
    d_lidar = math.hypot(*v)
    d_odo = math.hypot(odo["along"], odo["side"])

    phF, phL = wrap(fA[0] + offset), wrap(lA[0] + offset)  # wall normals in robot A frame
    res = {
        "sign": sign, "offset": offset, "turn": turn,
        "yaw_drive": -phF, "corner": wrap(phL - phF),
        "d_lidar": d_lidar, "d_odo": d_odo,
        "normal_turn_F": wrap(fB[0] - fA[0]), "normal_turn_L": wrap(lB[0] - lA[0]), "dyaw": odo["dyaw"],
        "rhoF": (fA[1], fB[1]), "rhoL": (lA[1], lB[1]),
        "n": (len(inFA), len(inLA), len(inFB), len(inLB)), "rms": (rmsFA, rmsLA, rmsFB, rmsLB),
        "lines": {"fA": fA, "lA": lA, "fB": fB, "lB": lB}, "pts": (ptsA, ptsB),
    }

    if tape is not None:
        T, r, h = TRACK_MM / 1000.0, TYRE_R_MM / 1000.0, (TRACK_MM + tape["tyre_w"]) / 2000.0
        fl, fr, s = tape["front_left"] / 1000.0, tape["front_right"] / 1000.0, tape["side"] / 1000.0
        # Front wall distance from the axle midpoint along its normal, from each tyre.
        xf = 0.5 * ((fl + r * math.cos(phF) + 0.5 * T * math.sin(phF)) +
                    (fr + r * math.cos(phF) - 0.5 * T * math.sin(phF)))
        dl = s + h * math.sin(phL)
        res["yaw_tape"] = -math.asin(max(-1.0, min(1.0, (fr - fl) / T)))
        res["xy_A"] = solve2(unit(phF), unit(phL), (xf - fA[1], dl - lA[1]))
        # Stance B: the same walls, the axle moved by the odometry displacement, normals turned by dyaw.
        disp = (odo["along"], odo["side"])
        xfB = xf - (unit(phF)[0] * disp[0] + unit(phF)[1] * disp[1])
        dlB = dl - (unit(phL)[0] * disp[0] + unit(phL)[1] * disp[1])
        res["xy_B"] = solve2(unit(wrap(fB[0] + offset)), unit(wrap(lB[0] + offset)), (xfB - fB[1], dlB - lB[1]))
        res["wall_xf"], res["wall_dl"] = xf, dl
        if tape.get("lidar_xy") is not None:
            lx, ly = tape["lidar_xy"][0] / 1000.0, tape["lidar_xy"][1] / 1000.0
            res["bias_F"] = fA[1] - (xf - (unit(phF)[0] * lx + unit(phF)[1] * ly))
            res["bias_L"] = lA[1] - (dl - (unit(phL)[0] * lx + unit(phL)[1] * ly))
    return res


# ---------------------------------------------------------------- report
def report(res, halves, tape):
    if "error" in res:
        sys.exit("FAILED: " + res["error"])
    ok = lambda good: "ok " if good else "CHECK"
    print("\nwalls (raw LiDAR frame)              A (far)            B (near)")
    print(f"  front: dist / points / fit rms   {res['rhoF'][0] * 1000:7.1f} mm {res['n'][0]:5d} {res['rms'][0] * 1000:4.1f} mm"
          f"   {res['rhoF'][1] * 1000:7.1f} mm {res['n'][2]:5d} {res['rms'][2] * 1000:4.1f} mm")
    print(f"  left : dist / points / fit rms   {res['rhoL'][0] * 1000:7.1f} mm {res['n'][1]:5d} {res['rms'][1] * 1000:4.1f} mm"
          f"   {res['rhoL'][1] * 1000:7.1f} mm {res['n'][3]:5d} {res['rms'][3] * 1000:4.1f} mm")

    sign_txt = "counter-clockwise (+1)" if res["sign"] > 0 else "CLOCKWISE (-1)"
    print(f"\ndirection: left wall is {deg(res['turn']):+.1f} deg from the front wall -> LiDAR counts {sign_txt}")
    spread = max(h["offset"] for h in halves) - min(h["offset"] for h in halves) if halves else float("nan")
    print(f"angle offset (from the drive): {deg(res['offset']):+.2f} deg   (half vs half: {deg(spread):.2f} deg apart)")
    print(f"\nchecks")
    dd = res["d_lidar"] / res["d_odo"] - 1.0
    print(f"  {ok(abs(dd) < 0.01)} LiDAR moved {res['d_lidar'] * 1000:.1f} mm, odometry {res['d_odo'] * 1000:.1f} mm "
          f"({dd * 100:+.2f} %: range scale)")
    print(f"  {ok(abs(abs(res['corner']) - math.pi / 2) < math.radians(1.0))} corner angle {deg(res['corner']):.2f} deg "
          f"(walls not square -> the offset is still right, the position less so)")
    tF = deg(res["normal_turn_F"] + res["dyaw"])
    tL = deg(res["normal_turn_L"] + res["dyaw"])
    print(f"  {ok(abs(tF) < 0.4 and abs(tL) < 0.4)} wall normals A->B vs IMU yaw change {deg(res['dyaw']):+.2f} deg: "
          f"front {tF:+.2f}, left {tL:+.2f} deg (not 0 = angle error that changes with range)")
    print(f"  robot yaw vs front wall in A: {deg(res['yaw_drive']):+.2f} deg from the drive", end="")
    if "yaw_tape" in res:
        dy = deg(res["yaw_tape"] - res["yaw_drive"])
        print(f", {deg(res['yaw_tape']):+.2f} deg from the tape  [{ok(abs(dy) < 0.6).strip()} {dy:+.2f}]")
    else:
        print()

    if "xy_A" in res:
        (xa, ya), (xb, yb) = res["xy_A"], res["xy_B"]
        print(f"\nLiDAR centre vs axle midpoint (x ahead, y left): A {xa * 1000:+.1f}, {ya * 1000:+.1f} mm"
              f"   B {xb * 1000:+.1f}, {yb * 1000:+.1f} mm   (A-B: {math.hypot(xa - xb, ya - yb) * 1000:.1f} mm)")
        print(f"  (walls from your tape: front {res['wall_xf'] * 1000:.1f} mm, left {res['wall_dl'] * 1000:.1f} mm "
              f"from the axle midpoint)")
        if "bias_F" in res:
            print(f"  with LiDAR at --lidar-xy: range bias front {res['bias_F'] * 1000:+.1f} mm, "
                  f"left {res['bias_L'] * 1000:+.1f} mm (+ = reads long)")
        x_mm, y_mm = 0.5 * (xa + xb) * 1000, 0.5 * (ya + yb) * 1000
    else:
        print("\n(no tape values: position not computed; give --front-left --front-right --side)")
        x_mm, y_mm = GEOM_NOW[0], GEOM_NOW[1]

    print("\ngeometry.h now:      lidar_pose = {%.3ff, %.3ff, %.4ff}; lidar_direction_sign = %.1ff;  (%+.1f deg)"
          % (GEOM_NOW[0] / 1000, GEOM_NOW[1] / 1000, math.radians(GEOM_NOW[2]), GEOM_NOW[3], GEOM_NOW[2]))
    print("geometry.h proposed: lidar_pose = {%.3ff, %.3ff, %.4ff}; lidar_direction_sign = %.1ff;  (%+.2f deg)"
          % (x_mm / 1000, y_mm / 1000, res["offset"], res["sign"], deg(res["offset"])))


def plot(res, odo, save):
    import matplotlib.pyplot as plt

    sign, off = res["sign"], res["offset"]
    lx, ly = res.get("xy_A", (GEOM_NOW[0] / 1000, GEOM_NOW[1] / 1000))

    def to_robot(p):
        a = sign * math.atan2(p[1], p[0]) + off
        r = math.hypot(*p)
        return (lx + r * math.cos(a), ly + r * math.sin(a))

    c, s = math.cos(odo["dyaw"]), math.sin(odo["dyaw"])
    A = [to_robot(p) for p in res["pts"][0]]
    B = [(odo["along"] + c * x - s * y, odo["side"] + s * x + c * y) for x, y in (to_robot(p) for p in res["pts"][1])]
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(13, 6))
    ax.plot([p[0] for p in A], [p[1] for p in A], ".", ms=1, color="tab:blue", label="A (robot A frame)")
    ax.plot([p[0] for p in B], [p[1] for p in B], ".", ms=1, color="tab:orange", label="B, moved by odometry")
    ax.plot([0, odo["along"]], [0, odo["side"]], "k-", lw=2, label="axle midpoint A -> B")
    ax.plot([lx], [ly], "r+", ms=12, label="LiDAR")
    ax.set_aspect("equal")
    ax.grid(True)
    ax.legend(loc="lower left", fontsize=8)
    ax.set_title("calibrated scans: A and B must lie on the same walls")
    ax.set_xlabel("x ahead (m)")
    ax.set_ylabel("y left (m)")
    for key, pts, col in (("fA", res["pts"][0], "tab:blue"), ("lA", res["pts"][0], "tab:cyan"),
                          ("fB", res["pts"][1], "tab:orange"), ("lB", res["pts"][1], "tab:red")):
        ln = res["lines"][key]
        ln_raw = (sign * ln[0], ln[1])  # back to the raw frame the points are in
        near = [p for p in pts if abs(line_dist(p, ln_raw)) < FIT_TOL_M]
        ax2.plot([deg(wrap(sign * math.atan2(p[1], p[0]) + off)) for p in near],
                 [line_dist(p, ln_raw) * 1000 for p in near], ".", ms=1, color=col, label=key)
    ax2.set_xlabel("bearing in robot frame (deg)")
    ax2.set_ylabel("distance from the fitted wall (mm)")
    ax2.set_title("fit residuals (a slope or bow = range error vs bearing)")
    ax2.grid(True)
    ax2.legend(fontsize=8, markerscale=8)
    fig.tight_layout()
    if save:
        fig.savefig(save, dpi=130)
        print(f"saved {save}")
    else:
        plt.show()


# ---------------------------------------------------------------- self test
def synth(seed=7):
    """Two walls, a robot placed 1.2 deg off square, LiDAR at (12, -3) mm, offset 93.4 deg, clockwise counting."""
    rng = random.Random(seed)
    truth = {"sign": -1.0, "offset": math.radians(93.4), "lx": 0.012, "ly": -0.003, "yaw": math.radians(1.2)}
    xf_w, yl_w = 0.72, 0.27      # front wall x, left wall y (world, axle midpoint of A at 0, 0)
    poseA = (0.0, 0.0, truth["yaw"])
    along, side, dyaw = 0.3003, 0.0012, math.radians(0.15)
    c, s = math.cos(poseA[2]), math.sin(poseA[2])
    poseB = (c * along - s * side, s * along + c * side, poseA[2] + dyaw)

    def scan(pose):
        out = []
        lxw = pose[0] + math.cos(pose[2]) * truth["lx"] - math.sin(pose[2]) * truth["ly"]
        lyw = pose[1] + math.sin(pose[2]) * truth["lx"] + math.cos(pose[2]) * truth["ly"]
        for _rev in range(30):
            for k in range(360):
                raw = math.radians(k)
                a = pose[2] + truth["sign"] * raw + truth["offset"]
                ca, sa = math.cos(a), math.sin(a)
                hits = []
                if ca > 1e-6:
                    hits.append((xf_w - lxw) / ca)
                if sa > 1e-6:
                    hits.append((yl_w - lyw) / sa)
                if not hits or rng.random() < 0.15:
                    continue
                r = min(hits) + rng.gauss(0.0, 0.008)
                if rng.random() < 0.01:
                    r = rng.uniform(0.2, 1.0)  # clutter
                if MIN_R_M <= r <= 6.0:
                    out.append((round(r * math.cos(raw) * 1000) / 1000, round(r * math.sin(raw) * 1000) / 1000))
        return out

    T, rt, w = TRACK_MM / 1000, TYRE_R_MM / 1000, TYRE_W_MM / 1000
    cy, sy = math.cos(truth["yaw"]), math.sin(truth["yaw"])
    fl = xf_w - (rt * cy - 0.5 * T * sy)   # tyre fronts (r, +-T/2) in world x
    fr = xf_w - (rt * cy + 0.5 * T * sy)
    sd = yl_w - (0.5 * T + 0.5 * w) * cy
    tape = {"front_left": round(fl * 1000), "front_right": round(fr * 1000), "side": round(sd * 1000),
            "tyre_w": TYRE_W_MM, "lidar_xy": None}
    odo = {"along": along, "side": side, "dyaw": dyaw, "yaw_spread_a": 0.0}
    return scan(poseA), scan(poseB), odo, tape, truth


def selftest():
    A, B, odo, tape, truth = synth()
    res = calibrate(A, B, odo, tape, 1.5)
    if "error" in res:
        sys.exit("SELFTEST FAILED: " + res["error"])
    xa, ya = res["xy_A"]
    errs = {"sign": res["sign"] - truth["sign"], "offset deg": deg(wrap(res["offset"] - truth["offset"])),
            "x mm": (xa - truth["lx"]) * 1000, "y mm": (ya - truth["ly"]) * 1000,
            "yaw deg": deg(res["yaw_drive"] - truth["yaw"])}
    print("selftest errors:", ", ".join(f"{k} {v:+.3f}" for k, v in errs.items()))
    good = (errs["sign"] == 0 and abs(errs["offset deg"]) < 0.15 and abs(errs["x mm"]) < 1.5
            and abs(errs["y mm"]) < 1.5 and abs(errs["yaw deg"]) < 0.15)
    print("SELFTEST", "PASSED" if good else "FAILED")
    return 0 if good else 1


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", nargs="?", help="telem_logs/<run> (default: newest with points.csv)")
    ap.add_argument("--run", type=int, help="bench run number (default: the last one in the log)")
    ap.add_argument("--front-left", type=float, help="mm, front wall -> front of the left tyre")
    ap.add_argument("--front-right", type=float, help="mm, front wall -> front of the right tyre")
    ap.add_argument("--side", type=float, help="mm, left wall -> outer face of the left tyre")
    ap.add_argument("--tyre-width", type=float, default=TYRE_W_MM, help=f"mm (default {TYRE_W_MM})")
    ap.add_argument("--lidar-xy", help='"x,y" mm of the LiDAR centre from CAD / a ruler: reports range bias')
    ap.add_argument("--max-range", type=float, default=1.5, help="m, ignore points further than this (default 1.5)")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--save", help="save the plot to this file instead of showing it")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    folder = args.folder or newest_log(LOG_ROOTS)
    run, A, B, odo, texts = load_run(folder, args.run)
    print(f"log {folder}, run {run}: {len(A)} points in A, {len(B)} in B")
    for t, src, txt in texts:
        if src in ("CTRL", "LIDAR") and txt[:2] in ("A ", "B ", "dr", "ST", "DO", "AB", "FA", "LI"):
            print(f"  {t:8.2f} {src:5s} {txt}")
    if odo["yaw_spread_a"] > math.radians(0.2):
        print(f"  WARNING: yaw moved {deg(odo['yaw_spread_a']):.2f} deg while A was recorded (touched the robot?)")

    tape = None
    if args.front_left is not None and args.front_right is not None and args.side is not None:
        tape = {"front_left": args.front_left, "front_right": args.front_right, "side": args.side,
                "tyre_w": args.tyre_width, "lidar_xy": None}
        if args.lidar_xy:
            tape["lidar_xy"] = tuple(float(v) for v in args.lidar_xy.split(","))

    res = calibrate(A, B, odo, tape, args.max_range)
    halves = []
    if "error" not in res:
        for part in (0, 1):  # first / second 4 s of each stance: how repeatable the offset is
            h = calibrate(A[part * len(A) // 2:(part + 1) * len(A) // 2],
                          B[part * len(B) // 2:(part + 1) * len(B) // 2], odo, None, args.max_range, seed=2 + part)
            if "error" not in h:
                halves.append(h)
    report(res, halves, tape)
    if args.plot or args.save:
        plot(res, odo, args.save)
    return 0


if __name__ == "__main__":
    sys.exit(main())
