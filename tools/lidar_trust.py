"""Calibration A: when can the LiDAR (and the sonars) be trusted on a cube? Robot still, task 4 on the robot.

    python3 tools/lidar_trust.py plan [--set fine]        # the placement list (recording number -> what to place)
    python3 tools/lidar_trust.py telem_logs/<run>         # score every recording in that log
    python3 tools/lidar_trust.py telem_logs/<run> --plot 5     # look at recording 5 (robot frame)

Placements are measured from the WHEEL CENTRE (axle midpoint, the robot origin) to the nearest point of the cube:
the face for face-on, the corner for 45 deg. bearing 0 = straight ahead, +90 = left. face 0 = face-on to the robot,
45 = corner toward it. If a recording was redone or skipped, copy the plan to <run>/placements.csv
(`plan --out <run>/placements.csv`) and fix the rows: the tool uses that file when it exists.

Per recording (only VALID points count as the LiDAR seeing something; weak / invalid are listed):
  turns     LiDAR turns recorded
  det       share of turns with >= 2 points on the cube (within --tol of its surface)
  pts/turn  points on the cube per turn, of `beams` beams that hit it by geometry
  err       median range error on the cube (mm, + = the LiDAR says farther) and its spread
  thru      valid points on cube beams FARTHER than the cube (the beam missed the black face, saw behind)
  short     valid points on cube beams NEARER than the cube (phantom in front)
  weak/inv  weak-flagged / invalid points on cube beams
  edge      valid points beside the cube (within --edge-deg of its edges), not on it, closer than --zone:
            mixed-pixel phantoms
  ph/turn   valid points per turn in the FRONT half closer than --zone that are not the cube: phantoms
  rear      the same for the rear half (the user sits there: noise, not scored)
Sonars: echoes / pings during the recording, median range, and the expected range to the cube (nearest point in a
+-15 deg cone; '-' = the cube is not in that sonar's cone).
"""
import argparse
import csv
import math
import os
import re
import statistics
import sys
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CUBE_M = 0.10
SONAR_NAMES = ["F", "FL", "FR", "L", "R"]
SONAR_HALF_BEAM_DEG = 15.0

# Default plan. rec 1 and the last are empty baselines, rec 2 the reference (step 1's smoke test). Distances from the wheel centre to the cube's nearest point.
FRONT_DIST = [0.15, 0.20, 0.25, 0.30, 0.40, 0.50, 0.60, 0.80]
FACES = [0, 20, 45]


def default_plan():
    rows = [("none", 0.0, 0, 0, "empty floor, nothing in front"),
            ("black", 0.30, 0, 0, "reference: face-on ahead")]
    for face in FACES:
        for d in FRONT_DIST:
            if (face, d) != (0, 0.30):
                rows.append(("black", d, face, 0, "ahead"))
    for d in (0.30, 0.60):
        for face in (0, 45):
            rows.append(("white", d, face, 0, "control"))
    for b in (45, -45):
        for d in (0.30, 0.50):
            rows.append(("black", d, 0, b, "front-left" if b > 0 else "front-right"))
    rows.append(("none", 0.0, 0, 0, "empty floor again (drift check)"))
    return [dict(rec=i + 1, colour=c, dist_m=d, face_deg=f, bearing_deg=b, note=n)
            for i, (c, d, f, b, n) in enumerate(rows)]


def fine_plan():
    """Step 3: where between face-on and 20 deg the LiDAR loses a black face, and the invalid-beam cue far away.
    face > 0 = the near corner on the robot's LEFT (cube turned counter-clockwise seen from above)."""
    rows = [("black", 0.30, 0, 0, "reference: face-on")]
    for d in (0.30, 0.60):
        for face in (5, 10, 15):
            rows.append(("black", d, face, 0, "fine angle"))
    rows.append(("black", 1.00, 45, 0, "far: invalid-beam cue"))
    rows.append(("black", 1.50, 45, 0, "far: invalid-beam cue"))
    rows.append(("none", 0.0, 0, 0, "empty floor (the same beams without the cube)"))
    return [dict(rec=i + 1, colour=c, dist_m=d, face_deg=f, bearing_deg=b, note=n)
            for i, (c, d, f, b, n) in enumerate(rows)]


PLANS = {"a": default_plan, "fine": fine_plan}


def load_plan(path):
    out = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            out.append(dict(rec=int(r["rec"]), colour=r["colour"], dist_m=float(r["dist_m"]),
                            face_deg=float(r["face_deg"]), bearing_deg=float(r["bearing_deg"]), note=r.get("note", "")))
    return out


def write_plan(plan, path):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["rec", "colour", "dist_m", "face_deg", "bearing_deg", "note"])
        w.writeheader()
        for p in plan:
            w.writerow(p)


def read_geometry():
    """lidar_pose and sonar_poses from components/config/include/geometry.h (kept in step with the firmware)."""
    txt = open(os.path.join(ROOT, "components/config/include/geometry.h")).read()
    num = r"(-?[0-9.]+)f?"
    m = re.search(r"lidar_pose\s*=\s*\{\s*" + num + r"\s*,\s*" + num, txt)
    lidar = (float(m.group(1)), float(m.group(2)))
    body = re.search(r"sonar_poses\[sonar_count\]\s*=\s*\{(.*?)\};", txt, re.S).group(1)
    sonars = [(float(a), float(b), float(c)) for a, b, c in
              re.findall(r"\{\s*" + num + r"\s*,\s*" + num + r"\s*,\s*" + num + r"\s*\}", body)]
    return lidar, sonars


class Cube:
    """10 cm square seen from above, placed by its nearest point to the robot origin."""

    def __init__(self, dist_m, face_deg, bearing_deg):
        b = math.radians(bearing_deg)
        f = math.radians(face_deg)
        reach = CUBE_M / 2 * (abs(math.cos(f)) + abs(math.sin(f)))  # centre -> nearest point along the bearing
        self.cx = (dist_m + reach) * math.cos(b)
        self.cy = (dist_m + reach) * math.sin(b)
        self.th = b + f

    def to_local(self, x, y):
        dx, dy = x - self.cx, y - self.cy
        c, s = math.cos(-self.th), math.sin(-self.th)
        return dx * c - dy * s, dx * s + dy * c

    def ray(self, ox, oy, ang, half=CUBE_M / 2):
        """Range along a ray from (ox, oy) to the square grown/shrunk to `half`, or None."""
        px, py = self.to_local(ox, oy)
        c, s = math.cos(ang - self.th), math.sin(ang - self.th)
        t0, t1 = -1e9, 1e9
        for p, d in ((px, c), (py, s)):
            if abs(d) < 1e-9:
                if abs(p) > half:
                    return None
                continue
            a, b = (-half - p) / d, (half - p) / d
            t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
        if t0 > t1 or t1 < 0:
            return None
        return max(t0, 0.0)

    def dist(self, x, y):
        """Distance from a point to the cube's outline (0 inside)."""
        lx, ly = self.to_local(x, y)
        h = CUBE_M / 2
        return math.hypot(max(abs(lx) - h, 0.0), max(abs(ly) - h, 0.0))

    def corners(self):
        h = CUBE_M / 2
        c, s = math.cos(self.th), math.sin(self.th)
        return [(self.cx + a * c - b * s, self.cy + a * s + b * c) for a, b in ((h, h), (-h, h), (-h, -h), (h, -h), (h, h))]


def read_raw(run):
    """tag -> list of turns; a turn = list of (angle_rad, range_m, valid, weak), in arrival order."""
    path = os.path.join(run, "lidar_raw.csv")
    if not os.path.exists(path):
        sys.exit(f"no {path}: was task 4 recording and telem_rx.py logging?")
    pts = defaultdict(list)
    times = defaultdict(list)
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            tag = int(r["tag"])
            times[tag].append(float(r["t_s"]))
            for i in range(int(r["count"])):
                a = int(r[f"a{i}"]) / 100.0
                v = int(r[f"r{i}"])
                pts[tag].append((math.radians(a), (v & 0x3FFF) / 1000.0, bool(v & 0x8000), bool(v & 0x4000)))
    turns = {}
    for tag, lst in pts.items():
        out, cur, prev = [], [], None
        for p in lst:
            if prev is not None and abs(p[0] - prev) > math.pi:  # angle wrapped: a new turn
                out.append(cur)
                cur = []
            cur.append(p)
            prev = p[0]
        if cur:
            out.append(cur)
        # The first and last turns are partial (recording starts / ends mid-turn): drop them if short.
        turns[tag] = [t for t in out if len(t) >= 300]
    return turns, {k: (min(v), max(v)) for k, v in times.items()}


def read_sonar(run):
    path = os.path.join(run, "sonar.csv")
    rows = []
    if os.path.exists(path):
        with open(path, newline="") as f:
            for r in csv.DictReader(f):
                rows.append((float(r["t_s"]), int(r["sensor_id"]), int(r["status"]), int(r["no_echo"]), float(r["range_m"])))
    return rows


def sonar_expected(cube, pose):
    """Nearest cube point inside the sonar's +-15 deg cone (sampled), or None."""
    if cube is None:
        return None
    sx, sy, syaw = pose
    best = None
    for k in range(-30, 31):
        r = cube.ray(sx, sy, syaw + math.radians(SONAR_HALF_BEAM_DEG * k / 30.0))
        if r is not None and (best is None or r < best):
            best = r
    return best


def score(p, turns, lidar, args):
    lx, ly = lidar
    cube = Cube(p["dist_m"], p["face_deg"], p["bearing_deg"]) if p["colour"] != "none" else None
    edge = math.radians(args.edge_deg)
    # Which beam angles (whole degrees) hit the cube core / pass beside it.
    core_beams, near_beams = {}, set()
    if cube is not None:
        for d in range(360):
            a = math.radians(d)
            r_core = cube.ray(lx, ly, a, CUBE_M / 2 - 0.005)
            if r_core is not None:
                core_beams[d] = cube.ray(lx, ly, a)
        for d in core_beams:
            for k in range(1, int(args.edge_deg) + 1):
                for dd in ((d + k) % 360, (d - k) % 360):
                    if dd not in core_beams:
                        near_beams.add(dd)
    det_turns, on_cube, errs = 0, [], []
    thru = short = weak = inv = edge_ph = front_ph = rear_ph = 0
    for t in turns:
        hits = 0
        for a, r, valid, wk in t:
            d = int(round(math.degrees(a))) % 360
            x, y = lx + r * math.cos(a), ly + r * math.sin(a)
            if d in core_beams:
                exp = core_beams[d]
                if wk:
                    weak += 1
                if not valid:
                    inv += 1
                    continue
                e = r - exp
                if abs(e) <= args.tol:
                    hits += 1
                    errs.append(e)
                elif e > 0:
                    thru += 1
                else:
                    short += 1
                continue
            if not valid or r > args.zone:
                continue
            if cube is not None and cube.dist(x, y) <= args.tol:
                continue  # the cube's outline seen from a grazing beam: fine
            if d in near_beams:
                edge_ph += 1
            elif math.cos(a) >= 0.0:
                front_ph += 1
            else:
                rear_ph += 1
        on_cube.append(hits)
        if hits >= 2:
            det_turns += 1
    n = max(len(turns), 1)
    return dict(turns=len(turns), beams=len(core_beams), det=det_turns / n if cube else None,
                pts=statistics.mean(on_cube) if (cube and on_cube) else 0.0,
                err_mm=statistics.median(errs) * 1000 if errs else None,
                spread_mm=(statistics.pstdev(errs) * 1000 if len(errs) > 1 else None),
                thru=thru / n, short=short / n, weak=weak / n, inv=inv / n, edge=edge_ph / n,
                ph=front_ph / n, rear=rear_ph / n, cube=cube)


def fmt(v, f="{:.1f}", none="-"):
    return none if v is None else f.format(v)


def analyse(args):
    lidar, sonars = read_geometry()
    plan_path = os.path.join(args.run, "placements.csv")
    plan = load_plan(plan_path) if os.path.exists(plan_path) else PLANS[args.set]()
    by_rec = {p["rec"]: p for p in plan}
    turns, spans = read_raw(args.run)
    sonar_rows = read_sonar(args.run)
    print(f"LiDAR at x {lidar[0]*1000:.0f} y {lidar[1]*1000:.0f} mm; tol {args.tol*1000:.0f} mm, zone {args.zone:.2f} m; "
          f"plan from {'placements.csv' if os.path.exists(plan_path) else 'list ' + args.set}")
    print("rec colour  dist face  brg | turns  det  pts/beams  err±sd mm   thru short weak  inv | edge ph/turn rear |"
          " sonars echoes/pings median (expected)")
    results = []
    for tag in sorted(turns):
        p = by_rec.get(tag)
        if p is None:
            print(f"{tag:3d} (not in the plan: {len(turns[tag])} turns)")
            continue
        s = score(p, turns[tag], lidar, args)
        results.append((p, s))
        t0, t1 = spans[tag]
        son = []
        for i, pose in enumerate(sonars):
            pings = [r for r in sonar_rows if r[1] == i and t0 <= r[0] <= t1 + 0.1]
            echoes = [r[4] for r in pings if r[2] == 0 and r[3] == 0]
            exp = sonar_expected(s["cube"], pose)
            med = f"{statistics.median(echoes):.2f}" if echoes else "-"
            son.append(f"{SONAR_NAMES[i]} {len(echoes)}/{len(pings)} {med}({fmt(exp, '{:.2f}')})")
        err = "-" if s["err_mm"] is None else f"{s['err_mm']:+.0f}±{fmt(s['spread_mm'], '{:.0f}')}"
        det = "-" if s["det"] is None else f"{s['det']*100:3.0f}%"
        print(f"{tag:3d} {p['colour']:6s} {p['dist_m']:4.2f} {p['face_deg']:4.0f} {p['bearing_deg']:4.0f} | "
              f"{s['turns']:5d} {det:>4s} {s['pts']:4.1f}/{s['beams']:<4d} {err:>10s}  "
              f"{s['thru']:4.1f} {s['short']:5.1f} {s['weak']:4.1f} {s['inv']:4.1f} | "
              f"{s['edge']:4.1f} {s['ph']:7.2f} {s['rear']:4.1f} | " + "  ".join(son))
    # Trust table: black cubes ahead, detection by distance x face angle.
    black = [(p, s) for p, s in results if p["colour"] == "black" and p["bearing_deg"] == 0]
    if black:
        faces = sorted({p["face_deg"] for p, _ in black})
        dists = sorted({p["dist_m"] for p, _ in black})
        print("\nBLACK cube ahead, detection (share of turns with >= 2 points on it):")
        print("dist m  " + "".join(f"face {f:>3.0f}  " for f in faces))
        for d in dists:
            cells = []
            for f in faces:
                m = [s for p, s in black if p["dist_m"] == d and p["face_deg"] == f]
                cells.append(f"{m[0]['det']*100:6.0f}%   " if m else "     -    ")
            print(f"{d:6.2f}  " + "".join(cells))
    return results, lidar


def plot(args, results, lidar):
    import matplotlib.pyplot as plt
    turns, _ = read_raw(args.run)
    want = [(p, s) for p, s in results if p["rec"] == args.plot]
    if not want:
        sys.exit(f"recording {args.plot} not found")
    p, s = want[0]
    lx, ly = lidar
    fig, ax = plt.subplots(figsize=(7, 7))
    for t in turns[args.plot]:
        for a, r, valid, wk in t:
            if r <= 0 or r > 1.5:
                continue
            x, y = lx + r * math.cos(a), ly + r * math.sin(a)
            ax.plot(-y, x, ".", ms=2, color=("tab:orange" if wk else "k") if valid else "tab:red", alpha=0.5)
    if s["cube"] is not None:
        cs = s["cube"].corners()
        ax.plot([-c[1] for c in cs], [c[0] for c in cs], "b-", lw=1.5)
    ax.plot([0.072, 0.072, -0.072, -0.072, 0.072], [0.09, -0.105, -0.105, 0.09, 0.09], "g-", lw=1)
    ax.set_aspect("equal")
    ax.set_xlim(-0.9, 0.9)
    ax.set_ylim(-0.6, 1.2)
    ax.grid(True, alpha=0.3)
    ax.set_title(f"rec {p['rec']}: {p['colour']} {p['dist_m']:.2f} m face {p['face_deg']:.0f} bearing "
                 f"{p['bearing_deg']:.0f}  (black valid, orange weak, red invalid; up = ahead)")
    plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="'plan', or a telem_logs/<run> folder")
    ap.add_argument("--out", help="plan: write it as CSV here (e.g. <run>/placements.csv)")
    ap.add_argument("--tol", type=float, default=0.03, help="on the cube within this (m), default 0.03")
    ap.add_argument("--zone", type=float, default=0.90, help="phantom zone radius from the LiDAR (m), default 0.90")
    ap.add_argument("--edge-deg", type=float, default=4.0, help="beams this close to the cube's edges = edge, default 4")
    ap.add_argument("--plot", type=int, help="draw this recording")
    ap.add_argument("--set", choices=sorted(PLANS), default="a",
                    help="which list: a = the full sweep (34), fine = step 3 (10); default a")
    args = ap.parse_args()
    if args.run == "plan":
        plan = PLANS[args.set]()
        if args.out:
            write_plan(plan, args.out)
            print(f"wrote {args.out}")
        for p in plan:
            what = "nothing" if p["colour"] == "none" else \
                f"{p['colour']} cube, {p['dist_m']:.2f} m, face {p['face_deg']:.0f} deg, bearing {p['bearing_deg']:+.0f}"
            print(f"rec {p['rec']:2d}: {what}  ({p['note']})")
        return
    results, lidar = analyse(args)
    if args.plot is not None:
        plot(args, results, lidar)


if __name__ == "__main__":
    main()
