"""Calibration B: when can each ultrasonic be trusted? Robot spins in place in a room corner (task 5 on the robot).

    python3 tools/sonar_trust.py telem_logs/<run>             # every spin recording in that log
    python3 tools/sonar_trust.py telem_logs/<run> --plot 2    # range vs heading per sonar for recording 2

Setup: two flat, LiDAR-visible walls meeting in a corner; the robot's wheel centre ~0.30 m from both (any heading).
Each recording: 3 s still (the LiDAR finds the two walls: Hough + line fit), 2 slow turns (every ping with the pose
from path.csv), 2 s still. Every echo is compared with three truths:
  axis    the wall hit along the sonar's axis (what the map assumes today)
  perp    the perpendicular distance to a wall (a flat face mirrors the sound back along its normal)
  corner  the distance to the corner (a 90 deg corner sends sound back from almost any direction)
Per sonar and incidence angle (sonar axis vs the wall's normal, 0 = square to the wall) it reports how often an
echo came back, matched the axis truth (= safe to map on the axis) or only the perp / corner truth (= a phantom if
mapped on the axis). It also estimates each sonar's real mounting yaw: the centre of the angles where the wall
answers at its perpendicular distance.
"""
import argparse
import bisect
import csv
import math
import os
import statistics
import sys
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lidar_trust import read_geometry, read_raw  # noqa: E402

SONAR_NAMES = ["F", "FL", "FR", "L", "R"]
MATCH_M = 0.025          # an echo matches a truth within this
LISTEN_M = 0.60          # tuning::sonar_max_range_m
BIN_DEG = 10


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------- walls from the still LiDAR scan
def fit_line(pts):
    """Total least squares: (nx, ny, rho) with n unit, n.p = rho."""
    mx = statistics.mean(p[0] for p in pts)
    my = statistics.mean(p[1] for p in pts)
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    th = 0.5 * math.atan2(2 * sxy, sxx - syy)  # direction of the line
    nx, ny = -math.sin(th), math.cos(th)
    return nx, ny, nx * mx + ny * my


def find_walls(pts, max_r=1.2):
    """Two dominant lines (Hough on 1 deg x 1 cm, then TLS on the inliers), at least 60 deg apart."""
    pts = [p for p in pts if math.hypot(*p) < max_r]
    walls = []
    for _ in range(2):
        best = None
        for d in range(0, 180):
            phi = math.radians(d)
            if walls and abs(math.cos(phi - walls[0]["phi"])) > math.cos(math.radians(60)):
                continue
            c, s = math.cos(phi), math.sin(phi)
            hist = defaultdict(int)
            for x, y in pts:
                hist[round((x * c + y * s) / 0.01)] += 1
            k, n = max(hist.items(), key=lambda kv: kv[1])
            if best is None or n > best[0]:
                best = (n, phi, k * 0.01)
        if best is None or best[0] < 20:
            return None
        _, phi, rho = best
        inl = [p for p in pts if abs(p[0] * math.cos(phi) + p[1] * math.sin(phi) - rho) < 0.015]
        nx, ny, r = fit_line(inl)
        if r < 0:
            nx, ny, r = -nx, -ny, -r  # normal points from the robot origin to the wall
        res = statistics.pstdev([p[0] * nx + p[1] * ny - r for p in inl])
        walls.append(dict(nx=nx, ny=ny, rho=r, phi=math.atan2(ny, nx), n=len(inl), res=res, pts=inl))
        pts = [p for p in pts if p not in inl]
    # The corner, and which way each wall runs from it (toward its points).
    a, b = walls
    det = a["nx"] * b["ny"] - a["ny"] * b["nx"]
    cx = (a["rho"] * b["ny"] - b["rho"] * a["ny"]) / det
    cy = (a["nx"] * b["rho"] - b["nx"] * a["rho"]) / det
    for w in walls:
        tx, ty = -w["ny"], w["nx"]
        side = statistics.mean((p[0] - cx) * tx + (p[1] - cy) * ty for p in w["pts"])
        w["tx"], w["ty"] = (tx, ty) if side > 0 else (-tx, -ty)
    return walls, (cx, cy)


# ---------------------------------------------------------------- truths for one ping
def on_wall(w, corner, x, y, margin=0.0):
    """Is (x, y) (a point on the wall's line) on the wall's side of the corner?"""
    return (x - corner[0]) * w["tx"] + (y - corner[1]) * w["ty"] >= -margin


def truths(sx, sy, ax, walls, corner):
    """axis range, [(perp distance, incidence rad) per wall], corner distance + its angle off the axis."""
    ux, uy = math.cos(ax), math.sin(ax)
    axis = None
    per = []
    for w in walls:
        d = w["rho"] - (sx * w["nx"] + sy * w["ny"])   # sensor -> wall along the normal (> 0: in front)
        den = ux * w["nx"] + uy * w["ny"]
        if den > 1e-6:
            t = d / den
            hx, hy = sx + t * ux, sy + t * uy
            if t > 0 and on_wall(w, corner, hx, hy) and (axis is None or t < axis):
                axis = t
        fx, fy = sx + d * w["nx"], sy + d * w["ny"]       # foot of the perpendicular
        inc = wrap(ax - math.atan2(w["ny"], w["nx"]))      # axis vs the direction to the wall, 0 = square to it
        per.append((d if on_wall(w, corner, fx, fy, 0.02) else None, inc))
    cd = math.hypot(corner[0] - sx, corner[1] - sy)
    c_off = wrap(math.atan2(corner[1] - sy, corner[0] - sx) - ax)
    return axis, per, cd, c_off


# ---------------------------------------------------------------- logs
def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def spin_window(texts, tag):
    """(t still start, t spin start, t done) from the CTRL texts of recording `tag`."""
    t0 = ts = te = None
    for r in texts:
        txt = r["text"]
        if txt.startswith(f"calib rec {tag}: still"):
            t0 = float(r["t_s"])
        elif txt == f"calib rec {tag}: spinning":
            ts = float(r["t_s"])
        elif txt == f"calib rec {tag} done":
            te = float(r["t_s"])
    return t0, ts, te


def analyse_rec(tag, run, raw_turns, raw_spans, texts, path_rows, sonar_rows, lidar, sonars, args):
    t0, ts, te = spin_window(texts, tag)
    if ts is None or te is None:
        print(f"rec {tag}: no spin texts (an A recording, or cut short): skipped")
        return None
    # Still scan: raw LiDAR records before the spin (robot frame; the turns are in arrival order).
    lx, ly = lidar
    # read_raw keeps no time per point: keep only the turns that arrived before the spin.
    n_still_turns = max(1, int((ts - raw_spans[tag][0]) * 250 / 60) - 1)
    still = []
    for t in raw_turns.get(tag, [])[:n_still_turns]:
        for a, r, valid, weak in t:
            if valid:
                still.append((lx + r * math.cos(a), ly + r * math.sin(a)))
    fw = find_walls(still)
    if fw is None:
        print(f"rec {tag}: two walls not found in the still scan ({len(still)} points)")
        return None
    walls, corner = fw
    # Pose track in the start frame.
    tr = [(float(r["t_s"]), float(r["x_m"]), float(r["y_m"]), float(r["yaw_rad"]))
          for r in path_rows if t0 - 0.5 <= float(r["t_s"]) <= te + 0.5]
    if len(tr) < 10:
        print(f"rec {tag}: no pose records")
        return None
    yaw_u, prev, acc = [], tr[0][3], 0.0
    for _, _, _, y in tr:
        acc += wrap(y - prev)
        prev = y
        yaw_u.append(acc)
    ts_list = [p[0] for p in tr]
    i0 = bisect.bisect_left(ts_list, ts)
    x0, y0_, c0 = tr[i0][1], tr[i0][2], tr[0][3]
    base = yaw_u[i0]

    def pose_at(t):
        i = min(max(bisect.bisect_left(ts_list, t), 1), len(tr) - 1)
        a, b = tr[i - 1], tr[i]
        f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
        dx = a[1] + f * (b[1] - a[1]) - x0
        dy = a[2] + f * (b[2] - a[2]) - y0_
        dyaw = yaw_u[i - 1] + f * (yaw_u[i] - yaw_u[i - 1]) - base
        c, s = math.cos(-c0), math.sin(-c0)
        return dx * c - dy * s, dx * s + dy * c, dyaw

    spin_deg = math.degrees(yaw_u[min(bisect.bisect_left(ts_list, te), len(tr) - 1)] - base)
    drift = math.hypot(*pose_at(te)[:2])
    pings = []
    for r in sonar_rows:
        t = float(r["t_s"])
        if not (ts <= t <= te):
            continue
        sid = int(r["sensor_id"])
        if sid >= len(sonars):
            continue
        px, py, dyaw = pose_at(t)
        sx0, sy0, syaw = sonars[sid]
        c, s = math.cos(dyaw), math.sin(dyaw)
        sx, sy = px + sx0 * c - sy0 * s, py + sx0 * s + sy0 * c
        ax = syaw + dyaw
        echo = int(r["status"]) == 0 and int(r["no_echo"]) == 0
        rng = float(r["range_m"]) if echo else None
        pings.append((sid, dyaw, rng, truths(sx, sy, ax, walls, corner)))
    return dict(tag=tag, walls=walls, corner=corner, spin_deg=spin_deg, drift=drift, pings=pings)


def classify(rng, tru):
    axis, per, cd, c_off = tru
    if rng is None:
        return "none"
    if axis is not None and abs(rng - axis) <= MATCH_M:
        return "axis"
    if any(d is not None and abs(rng - d) <= MATCH_M for d, _ in per):
        return "perp"
    if abs(rng - cd) <= MATCH_M:
        return "corner"
    return "other"


def report(res, sonars):
    w = res["walls"]
    print(f"\n== rec {res['tag']}: walls at {w[0]['rho']*100:.1f} cm ({math.degrees(w[0]['phi']):+.0f} deg, "
          f"{w[0]['n']} pts, sd {w[0]['res']*1000:.1f} mm) and {w[1]['rho']*100:.1f} cm "
          f"({math.degrees(w[1]['phi']):+.0f} deg), corner angle "
          f"{math.degrees(abs(wrap(w[0]['phi'] - w[1]['phi']))):.0f} deg; spun {res['spin_deg']:.0f} deg, "
          f"wheel centre drifted {res['drift']*1000:.0f} mm")
    print("sonar pings echo | axis perp corner other | yaw offset  heard-perp half-angle | phantom = echo not on the axis truth")
    out = {}
    for sid in range(len(sonars)):
        ps = [p for p in res["pings"] if p[0] == sid]
        cls = [classify(p[2], p[3]) for p in ps]
        n, ne = len(ps), sum(c != "none" for c in cls)
        cnt = {k: cls.count(k) for k in ("axis", "perp", "corner", "other")}
        # Mount yaw: incidence angles where the echo equals the perpendicular distance to that wall.
        incs = []
        for p in ps:
            # Both walls can match in a square corner: the one the sonar faces most squarely answered.
            m = [inc for d, inc in p[3][1]
                 if p[2] is not None and d is not None and abs(p[2] - d) <= MATCH_M and d <= LISTEN_M]
            if m:
                incs.append(math.degrees(min(m, key=abs)))
        if incs:
            centre = statistics.median(incs)
            spread = sorted(abs(i - centre) for i in incs)
            half = spread[int(0.9 * (len(spread) - 1))]
            mount = f"{-centre:+5.1f} deg  {half:5.1f} deg ({len(incs)})"
        else:
            mount = "    -"
        out[sid] = (cls, incs)
        phantom = ne - cnt["axis"]
        print(f"{SONAR_NAMES[sid]:5s} {n:5d} {ne:4d} | {cnt['axis']:4d} {cnt['perp']:4d} {cnt['corner']:6d} "
              f"{cnt['other']:5d} | {mount:28s} | {phantom} ({(phantom / ne * 100) if ne else 0:.0f} % of echoes)")
    # Trust vs incidence (all sonars together, nearest wall the axis meets): echo rate and axis-correct rate.
    print("incidence to the wall the axis hits (deg) | pings  echo%  axis-correct%  (axis range <= 0.60 m)")
    bins = defaultdict(lambda: [0, 0, 0])
    for sid, dyaw, rng, tru in res["pings"]:
        axis, per, cd, c_off = tru
        if axis is None or axis > LISTEN_M:
            continue
        # incidence on the wall the axis meets: the smaller |inc| of the walls whose ray hit is that range
        incs = [abs(inc) for d, inc in per if d is not None]
        inc = math.degrees(min(incs)) if incs else 90.0
        b = int(inc // BIN_DEG) * BIN_DEG
        bins[b][0] += 1
        if rng is not None:
            bins[b][1] += 1
            if abs(rng - axis) <= MATCH_M:
                bins[b][2] += 1
    for b in sorted(bins):
        n, e, ok = bins[b]
        print(f"  {b:3d}-{b + BIN_DEG:<3d}                              | {n:5d}  {e / n * 100:4.0f}%  {ok / n * 100:6.0f}%")
    return out


def plot(res, sonars):
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(len(sonars), 1, figsize=(10, 2.2 * len(sonars)), sharex=True)
    for sid, ax in enumerate(axs):
        ps = sorted((p for p in res["pings"] if p[0] == sid), key=lambda p: p[1])
        hd = [math.degrees(p[1]) for p in ps]
        ax.plot(hd, [p[3][0] if p[3][0] is not None and p[3][0] < 1.0 else float("nan") for p in ps], "g-",
                lw=1, label="axis truth")
        for k in range(2):
            ax.plot(hd, [p[3][1][k][0] if p[3][1][k][0] is not None and p[3][1][k][0] < 1.0 else float("nan")
                         for p in ps], ":", lw=1, label=f"perp wall {k + 1}")
        ax.plot(hd, [p[3][2] for p in ps], "c--", lw=0.8, label="corner")
        for c, col in (("axis", "g"), ("perp", "orange"), ("corner", "c"), ("other", "r")):
            sel = [p for p in ps if classify(p[2], p[3]) == c]
            ax.plot([math.degrees(p[1]) for p in sel], [p[2] for p in sel], ".", color=col, ms=5)
        ax.set_ylim(0, 0.8)
        ax.set_ylabel(SONAR_NAMES[sid] + " m")
        ax.grid(True, alpha=0.3)
    axs[0].legend(loc="upper right", fontsize=7, ncol=4)
    axs[-1].set_xlabel("heading turned since the spin started (deg)")
    fig.suptitle(f"rec {res['tag']}: dots = echoes (green axis-correct, orange perp, cyan corner, red other)")
    plt.tight_layout()
    plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="a telem_logs/<run> folder")
    ap.add_argument("--plot", type=int, help="draw this recording")
    args = ap.parse_args()
    lidar, sonars = read_geometry()
    raw_turns, raw_spans = read_raw(args.run)
    texts = read_csv(os.path.join(args.run, "text.csv"))
    path_rows = read_csv(os.path.join(args.run, "path.csv"))
    sonar_rows = read_csv(os.path.join(args.run, "sonar.csv"))
    results = {}
    for tag in sorted(raw_turns):
        res = analyse_rec(tag, args.run, raw_turns, raw_spans, texts, path_rows, sonar_rows, lidar, sonars, args)
        if res is not None:
            report(res, sonars)
            results[tag] = res
    if args.plot is not None:
        if args.plot not in results:
            sys.exit(f"recording {args.plot} has no spin result")
        plot(results[args.plot], sonars)


if __name__ == "__main__":
    main()
