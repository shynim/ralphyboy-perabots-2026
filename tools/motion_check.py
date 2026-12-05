"""Check a motion bench run (main/main.cpp, step 4c-2b): profiled drive (heading + line hold) / turn primitives.

Per step it prints what the robot itself measured (pose_estimator = encoder distance + IMU heading), in the
step's own frame: drives -> distance along, sideways, heading change, worst heading error while driving;
turns -> angle turned and its error. Compare the drive rows with your tape and the turn rows with the floor line:
a drive can show 0 sideways here and still have moved sideways on the floor if the IMU heading were wrong.

Usage:
    python tools/telem_rx.py --no-plot      (while the bench runs; Ctrl+C after "DONE")
    python tools/motion_check.py [telem_logs/<run>] [--plot]
"""

import argparse
import csv
import glob
import math
import os
import sys

RUN, REST, WAIT = 1, 2, 3
DRIVE, TURN = 0, 1
# main.cpp k_steps: (name, amount) with metres for drives, degrees for turns
STEPS = [("A1 fwd", 1.0), ("A1 back", -1.0), ("A2 fwd", 1.0), ("A2 back", -1.0), ("A3 fwd", 1.0), ("A3 back", -1.0),
         ("B +90", 90.0), ("B -90", -90.0), ("B +180", 180.0), ("B -180", -180.0), ("S spin", 3600.0),
         ("C1", 0.5), ("C1 L", 90.0), ("C2", 0.5), ("C2 L", 90.0), ("C3", 0.5), ("C3 L", 90.0), ("C4", 0.5),
         ("C4 L", 90.0)]


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def newest_log(root):
    cands = sorted(glob.glob(os.path.join(root, "*", "motion.csv")))
    if not cands:
        sys.exit(f"no motion.csv under {root}/ (run telem_rx.py while the bench runs)")
    return os.path.dirname(cands[-1])


def load(folder):
    rows = []
    with open(os.path.join(folder, "motion.csv"), newline="") as f:
        for r in csv.DictReader(f):
            rows.append({k: (float(v) if k != "source" else v) for k, v in r.items()})
    rows.sort(key=lambda r: r["t_s"])
    return rows


def analyse(rows):
    res = {}
    for n in sorted({int(r["step"]) for r in rows if r["phase"] == RUN}):
        run = [r for r in rows if int(r["step"]) == n and r["phase"] == RUN]
        if len(run) < 10:
            continue
        before = [r for r in rows if r["t_s"] < run[0]["t_s"]][-1:] or run[:1]
        after = [r for r in rows if r["t_s"] > run[-1]["t_s"] and int(r["step"]) == n][:20] or run[-1:]
        s0, s1 = before[-1], after[-1]
        c0, si0 = math.cos(s0["yaw_rad"]), math.sin(s0["yaw_rad"])
        dx, dy = s1["x_m"] - s0["x_m"], s1["y_m"] - s0["y_m"]
        name, amount = STEPS[n - 1] if n - 1 < len(STEPS) else (f"s{n}", 0.0)
        kind = int(run[0]["kind"])
        # heading change summed sample by sample (whole turns of a spin count)
        seg = [s0] + run + after
        dyaw = math.degrees(sum(wrap(b["yaw_rad"] - a["yaw_rad"]) for a, b in zip(seg, seg[1:])))
        res[n] = {
            "name": name, "amount": amount, "kind": kind,
            "along_mm": 1000 * (dx * c0 + dy * si0), "side_mm": 1000 * (-dx * si0 + dy * c0), "dyaw_deg": dyaw,
            "max_herr_deg": max(abs(math.degrees(wrap(r["ref_yaw_rad"] - r["yaw_rad"]))) for r in run),
            "dur_s": run[-1]["t_s"] - run[0]["t_s"],
            "vmax": max(max(abs(r["volts_left"]), abs(r["volts_right"])) for r in run),
            "rows": run,
        }
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", help="telem_logs/<run> folder (default: newest with a motion.csv)")
    ap.add_argument("--logs", default="telem_logs")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()
    folder = args.log or newest_log(args.logs)
    rows = load(folder)
    res = analyse(rows)
    print(f"{folder}: {len(rows)} samples, {len(res)} steps")

    print("\nstep name      | drive: along mm  side mm  yaw chg deg  max heading err deg | time s | V peak")
    for n, r in res.items():
        if r["kind"] == DRIVE:
            print(f"s{n:<3} {r['name']:<9} |  {r['along_mm']:+8.1f} {r['side_mm']:+7.1f}   {r['dyaw_deg']:+6.2f}"
                  f"          {r['max_herr_deg']:5.2f}          | {r['dur_s']:5.2f}  | {r['vmax']:4.1f}")
    print("\nstep name      | turn: turned deg  error deg  max lag behind profile deg | time s | V peak")
    for n, r in res.items():
        if r["kind"] == TURN:
            print(f"s{n:<3} {r['name']:<9} |  {r['dyaw_deg']:+8.2f}  {r['dyaw_deg'] - r['amount']:+6.2f}"
                  f"           {r['max_herr_deg']:5.2f}                | {r['dur_s']:5.2f}  | {r['vmax']:4.1f}")

    a = [n for n, r in res.items() if r["name"].startswith("A")]
    if a:
        sides = [abs(res[n]["side_mm"]) for n in a]
        print(f"\nA (robot's view): side per drive up to {max(sides):.1f} mm, worst heading error "
              f"{max(res[n]['max_herr_deg'] for n in a):.2f} deg")
        if len(a) >= 6:
            f0 = res[a[0]]["rows"][0]
            e = ([r for r in rows if int(r["step"]) == a[-1] and r["phase"] in (REST, WAIT)][:20]
                 or res[a[-1]]["rows"])[-1]
            c0, s0 = math.cos(f0["yaw_rad"]), math.sin(f0["yaw_rad"])
            dx, dy = e["x_m"] - f0["x_m"], e["y_m"] - f0["y_m"]
            print(f"  creep after 6 m: {1000 * (dx * c0 + dy * s0):+.1f} mm along, {1000 * (-dx * s0 + dy * c0):+.1f} mm"
                  f" left, heading {math.degrees(wrap(e['yaw_rad'] - f0['yaw_rad'])):+.2f} deg"
                  f"  -> compare with your tape (target < 10 mm)")
    turns = [r for r in res.values() if r["kind"] == TURN and r["name"].startswith("B")]
    if turns:
        worst = max(abs(r["dyaw_deg"] - r["amount"]) for r in turns)
        print(f"B (IMU): worst turn error {worst:.2f} deg (target <= 0.5 deg; check it against the floor line too)")
    spin = [r for r in res.values() if r["name"] == "S spin"]
    if spin:
        print(f"S (IMU): spin {spin[0]['dyaw_deg']:+.1f} deg. If the floor line says the robot is X deg past (CCW) "
              f"its start angle, the IMU under-reads by X/3600 (e.g. 18 deg = 0.5 %); short of it = over-reads.")
    sq = [n for n, r in res.items() if r["name"].startswith("C")]
    if len(sq) >= 8:
        first = res[sq[0]]["rows"][0]
        # end = settled pose just after the last turn (first 20 rows after RUN), not the end of the wait: the robot
        # may be picked up or nudged while you measure, and the IMU records that.
        last_rows = [r for r in rows if int(r["step"]) == sq[-1] and r["phase"] in (REST, WAIT)][:20]             or res[sq[-1]]["rows"]
        end = last_rows[-1]
        off = 1000 * math.hypot(end["x_m"] - first["x_m"], end["y_m"] - first["y_m"])
        print(f"C (robot's view): ends {off:.1f} mm from where it started, heading "
              f"{math.degrees(wrap(end['yaw_rad'] - first['yaw_rad'])):+.2f} deg (target < 20 mm on the floor)")

    if args.plot:
        plot(res)


def plot(res):
    import matplotlib.pyplot as plt
    fig, (ax_d, ax_t) = plt.subplots(1, 2, figsize=(14, 5))
    for n, r in res.items():
        t0 = r["rows"][0]["t_s"]
        t = [q["t_s"] - t0 for q in r["rows"]]
        err = [math.degrees(wrap(q["ref_yaw_rad"] - q["yaw_rad"])) for q in r["rows"]]
        (ax_d if r["kind"] == DRIVE else ax_t).plot(t, err, lw=0.8, label=f"s{n} {r['name']}")
    ax_d.set_title("drives: heading error (start heading - IMU heading), deg")
    ax_t.set_title("turns: profile angle - IMU heading, deg")
    for ax in (ax_d, ax_t):
        ax.set_xlabel("s since step start")
        ax.grid(True)
        ax.legend(fontsize=7)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
