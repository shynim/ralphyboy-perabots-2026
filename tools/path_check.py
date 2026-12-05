"""Check a path bench run (main/main.cpp, step 5b): follow_path with the path_follower tracker.

Per path it prints what the robot itself measured (pose_estimator = encoder distance + IMU heading): where it
stopped vs the goal (in the start frame: + along = past the goal, + left = left of it), the worst distance from the
path on straights and near corners, time, and how many ticks each speed limit was in charge. Compare the end error
with your tape: the robot can only see what its wheels and IMU see (a sideways slip is invisible to it).

Usage:
    python tools/telem_rx.py --no-plot      (while the bench runs; Ctrl+C after "DONE")
    python tools/path_check.py [telem_logs/<run>] [--plot]
"""

import argparse
import csv
import glob
import math
import os
import sys

RUN, REST, WAIT = 1, 2, 3
LIMITS = ["cruise", "accel", "corner", "curve", "goal", "spin"]
STEP = 0.025
# main.cpp k_paths / k_replan_path, start frame (x ahead, y left), metres
PATHS = [
    ("P1 L", [(0.0, 0.0), (0.60, 0.0), (0.60, 0.40)], None),
    ("P2 dogleg", [(0.0, 0.0), (0.25, 0.0), (0.45, 0.20), (0.75, 0.20), (0.95, 0.0), (1.20, 0.0)], None),
    ("P3 replan", [(0.0, 0.0), (1.20, 0.0)], [(0.40, 0.0), (0.50, 0.0), (0.65, 0.15), (1.20, 0.15)]),
]


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def newest_log(root):
    cands = sorted(glob.glob(os.path.join(root, "*", "path.csv")))
    if not cands:
        sys.exit(f"no path.csv under {root}/ (run telem_rx.py while the bench runs)")
    return os.path.dirname(cands[-1])


def load(folder):
    rows = []
    with open(os.path.join(folder, "path.csv"), newline="") as f:
        for r in csv.DictReader(f):
            rows.append({k: (float(v) if k != "source" else v) for k, v in r.items()})
    rows.sort(key=lambda r: r["t_s"])
    return rows


def to_world(pts, start):
    c, s = math.cos(start["yaw_rad"]), math.sin(start["yaw_rad"])
    return [(start["x_m"] + c * x - s * y, start["y_m"] + s * x + c * y) for x, y in pts]


def to_start(x, y, start):
    c, s = math.cos(start["yaw_rad"]), math.sin(start["yaw_rad"])
    dx, dy = x - start["x_m"], y - start["y_m"]
    return dx * c + dy * s, -dx * s + dy * c


def dist_to(poly, x, y):
    best = 1e9
    for (ax, ay), (bx, by) in zip(poly, poly[1:]):
        sx, sy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((x - ax) * sx + (y - ay) * sy) / (sx * sx + sy * sy)))
        best = min(best, math.hypot(ax + t * sx - x, ay + t * sy - y))
    return best


def corners(poly):
    out = []
    for i in range(1, len(poly) - 1):
        h1 = math.atan2(poly[i][1] - poly[i - 1][1], poly[i][0] - poly[i - 1][0])
        h2 = math.atan2(poly[i + 1][1] - poly[i][1], poly[i + 1][0] - poly[i][0])
        if abs(wrap(h2 - h1)) > 0.17:
            out.append(poly[i])
    return out


def analyse(rows):
    res = {}
    for n in sorted({int(r["step"]) for r in rows if r["phase"] == RUN}):
        run = [r for r in rows if int(r["step"]) == n and r["phase"] == RUN]
        if len(run) < 10 or n - 1 >= len(PATHS):
            continue
        name, pts, after = PATHS[n - 1]
        before = [r for r in rows if r["t_s"] < run[0]["t_s"]][-1:] or run[:1]
        start = before[-1]
        settled = [r for r in rows if r["t_s"] > run[-1]["t_s"] and int(r["step"]) == n][:20] or run[-1:]
        end = settled[-1]
        plan = to_world(pts, start)
        plan2 = to_world(after, start) if after else None
        i_re = next((i for i, r in enumerate(run) if int(r["limit"]) & 0x80), None)
        straight, corner = 0.0, 0.0
        for i, r in enumerate(run):
            poly = plan2 if (plan2 and i_re is not None and i >= i_re) else plan
            d = dist_to(poly, r["x_m"], r["y_m"])
            near = any(math.hypot(r["x_m"] - cx, r["y_m"] - cy) < 0.12 for cx, cy in corners(poly))
            if near:
                corner = max(corner, d)
            else:
                straight = max(straight, d)
        goal = (plan2 or plan)[-1]
        gx, gy = to_start(goal[0], goal[1], start)
        ex, ey = to_start(end["x_m"], end["y_m"], start)
        counts = [0] * len(LIMITS)
        for r in run:
            counts[int(r["limit"]) & 0x7F] += 1
        res[n] = {"name": name, "plan": plan, "plan2": plan2, "run": run, "start": start, "end": end,
                  "end_along_mm": 1000 * (ex - gx), "end_left_mm": 1000 * (ey - gy),
                  "straight_mm": 1000 * straight, "corner_mm": 1000 * corner, "dur_s": run[-1]["t_s"] - run[0]["t_s"],
                  "vmax": max(r["vx_mps"] for r in run), "counts": counts, "replanned": i_re is not None,
                  "t_replan": (run[i_re]["t_s"] - run[0]["t_s"]) if i_re is not None else None}
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", help="telem_logs/<run> folder (default: newest with a path.csv)")
    ap.add_argument("--logs", default="telem_logs")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()
    folder = args.log or newest_log(args.logs)
    rows = load(folder)
    res = analyse(rows)
    print(f"{folder}: {len(rows)} samples, {len(res)} paths\n")
    print("path        | end vs goal mm   | worst from path mm  | time s | vx max | ticks per speed limit")
    print("            |  along    left   | straight  corners   |        |  m/s   | " + " ".join(f"{x:>6}" for x in LIMITS))
    for n, r in res.items():
        print(f"{r['name']:<11} | {r['end_along_mm']:+6.1f}  {r['end_left_mm']:+6.1f}   |  {r['straight_mm']:5.1f}"
              f"    {r['corner_mm']:5.1f}    | {r['dur_s']:5.2f}  |  {r['vmax']:.2f}  | "
              + " ".join(f"{c:6d}" for c in r["counts"]))
        if r["replanned"]:
            print(f"{'':<11}   replan at {r['t_replan']:.2f} s")
        elif r["plan2"]:
            print(f"{'':<11}   NO REPLAN seen")
    print("\nTargets (robot's view): end within 10 mm, straights <= 10 mm, corners on the point."
          "\nThen compare the end with your tape: the robot cannot see a sideways slip.")
    if args.plot:
        plot(res)


def plot(res):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, len(res) + 1, figsize=(5 * (len(res) + 1), 5))
    for ax, (n, r) in zip(axes, res.items()):
        st = r["start"]
        px = [to_start(x, y, st) for x, y in r["plan"]]
        ax.plot([p[0] for p in px], [p[1] for p in px], "k--", lw=1, label="plan")
        if r["plan2"]:
            p2 = [to_start(x, y, st) for x, y in r["plan2"]]
            ax.plot([p[0] for p in p2], [p[1] for p in p2], "k:", lw=1.5, label="replan")
        dr = [to_start(q["x_m"], q["y_m"], st) for q in r["run"]]
        ax.plot([p[0] for p in dr], [p[1] for p in dr], lw=1.2, label="driven (robot's view)")
        ax.set_title(f"{r['name']}: end {r['end_along_mm']:+.0f} / {r['end_left_mm']:+.0f} mm")
        ax.set_aspect("equal")
        ax.grid(True)
        ax.legend(fontsize=7)
        ax.set_xlabel("x ahead, m")
        ax.set_ylabel("y left, m")
    ax = axes[-1]
    for n, r in res.items():
        t0 = r["run"][0]["t_s"]
        ax.plot([q["t_s"] - t0 for q in r["run"]], [q["vx_mps"] for q in r["run"]], lw=0.8, label=f"{r['name']} vx")
    ax.set_title("forward speed command, m/s")
    ax.set_xlabel("s since path start")
    ax.grid(True)
    ax.legend(fontsize=7)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
