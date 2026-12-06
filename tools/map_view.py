"""Show the robot's occupancy map from a run (step 6): map rows (type 13), LiDAR points (type 14) and the pose.

It draws the newest complete map (grey unknown, white free, black occupied, magenta sonar-only), the last LiDAR points, the robot's track,
and, with --cubes, your taped cube positions as 10 cm squares. With --cubes it also scores the map the same way as
host_test/test_map_builder: occupied cells further than 1.5 cells from any taped cube are "false" (cells next to the
map border are skipped: walls there are not taped), a cube is "seen" with >= 3 occupied cells on it, and the mean
distance of occupied cells from the cube surfaces says how sharp the cubes are.
Planned paths (step 7b: type 14 with tag 255) are drawn too: the last one solid orange, earlier ones dashed.

Usage:
    log the bench with the dashboard (Bench tab) or tools/telem_rx.py --no-plot; the newest log of either is used
    python tools/map_view.py [log folder] [--cubes "x,y; x,y; ..."] [--points 400] [--save map.png]
Cube centres in metres, map frame (the bench prints which frame it uses). Several runs in one log: the last map.
"""

import argparse
import csv
import glob
import math
import os
import sys

UNKNOWN, FREE, OCC = 0, 1, 2


# telem_rx.py logs here, the dashboard (sibling repo Robot-Dashboard) logs its sessions there
LOG_ROOTS = ["telem_logs", os.path.join("..", "Robot-Dashboard", "telem_logs")]


def newest_log(roots):
    cands = [p for root in roots for p in glob.glob(os.path.join(root, "*", "map.csv"))]
    if not cands:
        sys.exit(f"no map.csv under {' or '.join(roots)} (log the bench with the dashboard or telem_rx.py)")
    return os.path.dirname(max(cands, key=os.path.getmtime))


def read_csv(path):
    """Rows as dicts; telem_rx.py logs and dashboard session logs (t_us record time instead of t_s)."""
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        if "t_s" not in r and "t_us" in r and "sector_t_us" not in r and "row" in r:
            r["t_s"] = str(float(r["t_us"]) * 1e-6)
    return rows


def load_map(folder):
    rows = read_csv(os.path.join(folder, "map.csv"))
    by_seq = {}
    run, last_seq = 0, None
    for r in rows:  # file order; a new bench run starts a new map whose snapshot numbers start again
        seq = int(float(r["seq"]))
        if last_seq is not None and seq < last_seq:
            run += 1
        last_seq = seq
        by_seq.setdefault((run, seq), {})[int(float(r["row"]))] = r
    for key in sorted(by_seq, reverse=True):  # newest complete snapshot of the last run
        rr, seq = by_seq[key], key[1]
        any_r = next(iter(rr.values()))
        n_rows, n_cols = int(float(any_r["rows"])), int(float(any_r["cols"]))
        if len(rr) < n_rows:
            continue
        grid = [[UNKNOWN] * n_cols for _ in range(n_rows)]
        for row, r in rr.items():
            words = [int(float(r[f"w{i}"])) for i in range(17)]
            for c in range(min(n_cols, 136)):
                grid[row][c] = (words[c // 8] >> (2 * (c % 8))) & 3
        meta = {"seq": seq, "cols": n_cols, "rows": n_rows, "ox": float(any_r["origin_x_mm"]) / 1000,
                "oy": float(any_r["origin_y_mm"]) / 1000, "cell": float(any_r["cell_mm"]) / 1000}
        return grid, meta
    sys.exit("no complete map snapshot in map.csv")


def load_points(folder, last_n):
    pts = []
    for r in read_csv(os.path.join(folder, "points.csv")):
        if int(float(r.get("tag", r.get("reserved", 0)) or 0)) != 0:
            continue  # lidar_calib bench (raw LiDAR frame) or a 7b plan (load_plans)
        n = int(float(r["count"]))
        for i in range(n):
            pts.append((float(r[f"x{i}"]) / 1000, float(r[f"y{i}"]) / 1000))
    return pts[-last_n:] if last_n else pts


def load_plans(folder):
    """Step 7b plans: type 14 records with tag 255, sector_seq = plan number (low byte), t_us = first point index."""
    plans, order = {}, []
    for r in read_csv(os.path.join(folder, "points.csv")):
        if int(float(r.get("tag", 0) or 0)) != 255:
            continue
        seq, first = int(float(r["sector_seq"])), int(float(r.get("sector_t_us", 0) or 0))
        if first == 0 and seq in plans:  # the plan number wrapped (or a new run): a new plan
            order.remove(seq)
            del plans[seq]
        if seq not in plans:
            plans[seq] = {}
            order.append(seq)
        for i in range(int(float(r["count"]))):
            plans[seq][first + i] = (float(r[f"x{i}"]) / 1000, float(r[f"y{i}"]) / 1000)
    return [[p[k] for k in sorted(p)] for p in (plans[s] for s in order)]


def load_track(folder):
    for name in ("path.csv", "motion.csv", "map_pose.csv"):
        rows = read_csv(os.path.join(folder, name))
        if rows and "x_m" in rows[0]:
            return [(float(r["x_m"]), float(r["y_m"])) for r in rows]
    return []


def parse_cubes(text):
    out = []
    for part in (text or "").split(";"):
        part = part.strip()
        if part:
            x, y = (float(v) for v in part.split(","))
            out.append((x, y))
    return out


def score(grid, meta, cubes, size=0.10):
    cell, h = meta["cell"], size / 2
    false, occ, dist_sum = 0, 0, 0.0
    hits = [0] * len(cubes)
    for row in range(1, meta["rows"] - 1):
        for col in range(1, meta["cols"] - 1):
            if grid[row][col] != OCC:
                continue
            occ += 1
            cx, cy = meta["ox"] + (col + 0.5) * cell, meta["oy"] + (row + 0.5) * cell
            best, bi = 1e9, -1
            for i, (x, y) in enumerate(cubes):
                d = math.hypot(max(abs(cx - x) - h, 0.0), max(abs(cy - y) - h, 0.0))
                if d < best:
                    best, bi = d, i
            dist_sum += min(best, 1.5 * cell)
            if best > 1.5 * cell:
                false += 1
            else:
                hits[bi] += 1
    seen = sum(1 for k in hits if k >= 3)
    return {"occupied": occ, "false": false, "seen": seen, "mean_mm": 1000 * dist_sum / occ if occ else 0.0}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", help="telem_logs/<run> folder (default: newest with a map.csv)")
    ap.add_argument("--cubes", help='taped cube centres, metres: "x,y; x,y"')
    ap.add_argument("--points", type=int, default=400, help="how many of the last LiDAR points to draw (0 = all)")
    ap.add_argument("--save", help="write the figure to this file instead of showing it")
    args = ap.parse_args()
    folder = args.log or newest_log(LOG_ROOTS)
    grid, meta = load_map(folder)
    cubes = parse_cubes(args.cubes)
    n_occ = sum(1 for row in grid for v in row if v == OCC)
    n_free = sum(1 for row in grid for v in row if v == FREE)
    print(f"{folder}: map #{meta['seq']} {meta['cols']} x {meta['rows']} cells of {meta['cell'] * 1000:.0f} mm, "
          f"{n_occ} occupied, {n_free} free")
    if cubes:
        s = score(grid, meta, cubes)
        print(f"vs {len(cubes)} taped cubes: false cells {s['false']}, cubes seen {s['seen']}/{len(cubes)}, "
              f"mean off cube surface {s['mean_mm']:.1f} mm (inside 1.5 cells)")
        print("targets: false 0, every cube in view seen, mean off surface <= 12 mm")

    import matplotlib
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Rectangle
    fig, ax = plt.subplots(figsize=(7, 10))
    ext = [meta["ox"], meta["ox"] + meta["cols"] * meta["cell"], meta["oy"], meta["oy"] + meta["rows"] * meta["cell"]]
    # 3 = occupied but seen only by the ultrasonics (step 8a): magenta
    ax.imshow(grid, origin="lower", extent=ext, cmap=ListedColormap(["#bbbbbb", "#ffffff", "#000000", "#d81b60"]),
              vmin=0, vmax=3, interpolation="nearest")
    pts = load_points(folder, args.points)
    if pts:
        ax.plot([p[0] for p in pts], [p[1] for p in pts], ".", ms=2, color="tab:red", label="LiDAR points (last)")
    track = load_track(folder)
    if track:
        ax.plot([p[0] for p in track], [p[1] for p in track], "-", lw=1, color="tab:blue", label="robot track")
    plans = load_plans(folder)
    for k, pl in enumerate(plans):
        last = k == len(plans) - 1
        ax.plot([p[0] for p in pl], [p[1] for p in pl], "-" if last else "--", lw=1.6 if last else 0.9,
                color="tab:orange", alpha=1.0 if last else 0.5,
                label=f"plan ({len(plans)} in the log, last solid)" if last else None)
    for x, y in cubes:
        ax.add_patch(Rectangle((x - 0.05, y - 0.05), 0.10, 0.10, fill=False, ec="tab:green", lw=1.5))
    ax.set_title(f"map #{meta['seq']}" + (" (green: taped cubes)" if cubes else ""))
    ax.set_xlabel("x, m")
    ax.set_ylabel("y, m")
    ax.set_aspect("equal")
    ax.legend(fontsize=7, loc="upper right")
    plt.tight_layout()
    if args.save:
        plt.savefig(args.save, dpi=110)
        print(f"saved {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
