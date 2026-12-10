"""Fit the odometry geometry from the calibration bench (main/main.cpp, step 4c-1).

The encoders give each wheel's distance at the diameters in geometry.h (dL, dR). The real distances are
kL*dL and kR*dR (kL, kR = real / configured wheel size, 1.0 = already right), and the IMU gives the real
heading change:
    yaw = (kR*dR - kL*dL) / B          B = effective track width (where the wheels really touch the floor)
Every move (2 spins, 2 straights) is one such equation in u = kL/B and v = kR/B (weighted least squares);
the tape measurement of the forward straight, S = (kL*dL + kR*dR) / 2, then fixes the scale.
  spins     -> mostly B (how far the wheels must roll for one turn)
  straights -> mostly kR - kL (unequal wheels make a "straight" curve)
  tape      -> kL + kR (the true wheel size)

Usage:
    python tools/telem_rx.py --no-plot        (while the bench runs; Ctrl+C after "DONE")
    python tools/calib_fit.py --measured-m 0.993            (newest telem_logs/<run>/calib.csv)
    python tools/calib_fit.py telem_logs/20261205_120000 --measured-m 0.993
"""

import argparse
import csv
import glob
import math
import os
import sys

MOVE, SETTLE, REST, WAIT = 1, 2, 3, 4
SPIN, STRAIGHT = 0, 1
NAMES = {1: "spin CCW", 2: "spin CW", 3: "fwd 1 m", 4: "back 1 m"}  # main.cpp k_moves order
SIGMA_DEG = {SPIN: 1.0, STRAIGHT: 0.2}  # expected yaw noise per move kind (spins slip/scrub more)


def newest_log(root):
    cands = sorted(glob.glob(os.path.join(root, "*", "calib.csv")))
    if not cands:
        sys.exit(f"no calib.csv under {root}/ (run telem_rx.py while the bench runs)")
    return os.path.dirname(cands[-1])


def load(folder):
    path = os.path.join(folder, "calib.csv")
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            d = {k: (float(v) if k not in ("source", "src") else v) for k, v in r.items()}
            if "t_s" not in d:  # the dashboard's CSV has t_us (telem_rx.py: t_s)
                d["t_s"] = d["t_us"] * 1e-6
            rows.append(d)
    rows.sort(key=lambda r: r["t_s"])
    return path, rows


def mean(xs):
    return sum(xs) / len(xs) if xs else float("nan")


def analyse(rows):
    """Per move: dL, dR (m, nominal), yaw change (rad, IMU at rest before vs after), kind."""
    moves = {}
    for m in sorted({int(r["move"]) for r in rows if r["phase"] in (MOVE, SETTLE)}):
        run = [r for r in rows if int(r["move"]) == m and r["phase"] in (MOVE, SETTLE)]
        t0, t1 = run[0]["t_s"], run[-1]["t_s"]
        before = [r for r in rows if t0 - 0.4 <= r["t_s"] < t0 and r["phase"] in (REST, WAIT)]
        settle = [r for r in run if r["phase"] == SETTLE and r["t_s"] >= t1 - 0.2]
        if len(run) < 50 or not before or not settle:
            print(f"m{m}: incomplete in the log (WiFi loss?), skipped")
            continue
        moves[m] = {
            "kind": int(run[0]["kind"]),
            "dL": settle[-1]["pos_left_m"],
            "dR": settle[-1]["pos_right_m"],
            "yaw": mean([r["imu_yaw_rad"] for r in settle]) - mean([r["imu_yaw_rad"] for r in before]),
            "imu_alive": run[-1]["imu_seq"] > run[0]["imu_seq"],
            "vmax": max(max(abs(r["volts_left"]), abs(r["volts_right"])) for r in run),
            "track_err_mm": 1000.0 * max(max(abs(abs(r["pos_left_m"]) - r["target_pos_m"]),
                                             abs(abs(r["pos_right_m"]) - r["target_pos_m"])) for r in run),
        }
    return moves


def imu_drift(rows):
    """deg/min while standing still: the longest rest/wait in which neither wheel moved (re-placing the robot
    by hand between moves turns it, so those periods are skipped)."""
    segs = []
    cur = []
    for r in rows:
        if r["phase"] in (REST, WAIT) and (not cur or (r["phase"] == cur[-1]["phase"] and r["move"] == cur[-1]["move"])):
            cur.append(r)
        else:
            if cur:
                segs.append(cur)
            cur = [r] if r["phase"] in (REST, WAIT) else []
    if cur:
        segs.append(cur)
    still = [sg for sg in segs if len(sg) >= 100
             and abs(sg[-1]["pos_left_m"] - sg[0]["pos_left_m"]) < 2e-4
             and abs(sg[-1]["pos_right_m"] - sg[0]["pos_right_m"]) < 2e-4]
    if not still:
        return None, 0.0
    best = max(still, key=len)
    dt = best[-1]["t_s"] - best[0]["t_s"]
    return math.degrees(best[-1]["imu_yaw_rad"] - best[0]["imu_yaw_rad"]) / dt * 60.0, dt


def solve_uv(moves, yaw_sign):
    """Weighted least squares for u = kL/B, v = kR/B from yaw = v*dR - u*dL."""
    a11 = a12 = a22 = b1 = b2 = 0.0
    for mv in moves.values():
        w = 1.0 / math.radians(SIGMA_DEG[mv["kind"]]) ** 2
        x1, x2, y = -mv["dL"], mv["dR"], yaw_sign * mv["yaw"]
        a11 += w * x1 * x1
        a12 += w * x1 * x2
        a22 += w * x2 * x2
        b1 += w * x1 * y
        b2 += w * x2 * y
    det = a11 * a22 - a12 * a12
    if abs(det) < 1e-12:
        sys.exit("cannot solve: need both spins and straights in the log")
    return (a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", help="telem_logs/<run> folder (default: newest with a calib.csv)")
    ap.add_argument("--logs", default="telem_logs")
    ap.add_argument("--measured-m", type=float, help="tape: how far the robot really went on m3 (fwd), metres")
    ap.add_argument("--track-mm", type=float, default=123.0, help="geometry.h wheel_track_m the run used, mm")
    ap.add_argument("--wheel-left-mm", type=float, default=43.17, help="geometry.h wheel_diameter_left_m, mm")
    ap.add_argument("--wheel-right-mm", type=float, default=43.82, help="geometry.h wheel_diameter_right_m, mm")
    ap.add_argument("--json", action="store_true", help="also print one 'FIT_JSON {...}' line (the dashboard reads it)")
    args = ap.parse_args()

    folder = args.log or newest_log(args.logs)
    path, rows = load(folder)
    moves = analyse(rows)
    print(f"{path}: {len(rows)} samples, {len(moves)} moves")
    if not moves:
        sys.exit("no complete moves")

    print("\nmove  kind      | dL mm     dR mm    | IMU yaw deg | wheel loop max err mm | V peak | IMU alive")
    for m, mv in moves.items():
        print(f"m{m}   {NAMES.get(m, '?'):<9} | {1000 * mv['dL']:+8.1f} {1000 * mv['dR']:+8.1f} | "
              f"{math.degrees(mv['yaw']):+10.2f}  |        {mv['track_err_mm']:5.1f}          | {mv['vmax']:4.1f}   | "
              f"{'yes' if mv['imu_alive'] else 'NO'}")
    if not all(mv["imu_alive"] for mv in moves.values()):
        sys.exit("\nIMU seq did not change during a move: IMU not running, fix that first")

    # IMU sign: a CCW spin (right wheel forward, dR > dL) must turn the robot CCW = positive yaw.
    spins = [mv for mv in moves.values() if mv["kind"] == SPIN]
    yaw_sign = 1.0
    for mv in spins:
        if (mv["dR"] - mv["dL"]) * mv["yaw"] < 0.0:
            yaw_sign = -1.0
    print(f"\nIMU yaw sign: {'OK (CCW = +)' if yaw_sign > 0 else 'REVERSED: the driver needs yaw_sign -1 (set_calibration)'}")
    drift, drift_s = imu_drift(rows)
    if drift is not None:
        print(f"IMU drift at standstill: {drift:+.2f} deg/min (over {drift_s:.0f} s, wheels not moving)")

    for mv in spins:
        b = (mv["dR"] - mv["dL"]) / (yaw_sign * mv["yaw"])
        print(f"  spin {math.degrees(yaw_sign * mv['yaw']):+8.1f} deg (4 turns = 1440) -> track at the configured"
              f" wheels {1000 * b:6.1f} mm")
    for m, mv in moves.items():
        if mv["kind"] == STRAIGHT:
            print(f"  m{m} straight: heading changed {math.degrees(yaw_sign * mv['yaw']):+.2f} deg over "
                  f"{1000 * abs(0.5 * (mv['dL'] + mv['dR'])):.0f} mm (unequal wheels or floor)")

    u, v = solve_uv(moves, yaw_sign)
    fwd = moves.get(3)
    if args.measured_m and fwd:
        b = 2.0 * args.measured_m / (u * fwd["dL"] + v * fwd["dR"])
        basis = f"tape {args.measured_m * 1000:.1f} mm on m3"
    else:
        b = 2.0 / (u + v)
        basis = "NO tape measurement: assumes the configured mean wheel size is right (pass --measured-m)"
    kl, kr = u * b, v * b

    print(f"\nfit ({basis}):")
    dl_mm, dr_mm = args.wheel_left_mm * kl, args.wheel_right_mm * kr
    print(f"  wheel scale vs geometry.h: L {kl:.4f}  R {kr:.4f}   (1.0000 = already right)")
    print(f"  wheel diameter L {dl_mm:.2f} mm  R {dr_mm:.2f} mm   mean {0.5 * (dl_mm + dr_mm):.2f} mm"
          f"   (geometry.h L {args.wheel_left_mm:.2f} R {args.wheel_right_mm:.2f})")
    print(f"  effective track {1000 * b:.1f} mm   (geometry.h {args.track_mm:.1f})")
    print("  residuals (IMU yaw - model):")
    for m, mv in moves.items():
        pred = (kr * mv["dR"] - kl * mv["dL"]) / b
        print(f"    m{m} {NAMES.get(m, '?'):<9} {math.degrees(yaw_sign * mv['yaw'] - pred):+6.2f} deg")
    if fwd:
        s = 0.5 * (kl * fwd["dL"] + kr * fwd["dR"])
        print(f"  m3 distance with the fit: {1000 * s:.1f} mm (encoders with geometry.h said "
              f"{1000 * 0.5 * (fwd['dL'] + fwd['dR']):.1f})")

    print("\nfor geometry.h:")
    print(f"  wheel_diameter_left_m = {dl_mm / 1000:.5f}f;")
    print(f"  wheel_diameter_right_m = {dr_mm / 1000:.5f}f;")
    print(f"  wheel_diameter_m = {0.5 * (dl_mm + dr_mm) / 1000:.5f}f;   // mean")
    print(f"  wheel_track_m = {b:.4f}f;")
    if args.json:
        import json
        print("FIT_JSON " + json.dumps({
            "taped": bool(args.measured_m and fwd), "yaw_sign_ok": yaw_sign > 0, "scale_l": kl, "scale_r": kr,
            "params": {"wheel_diameter_left_m": round(dl_mm / 1000, 6), "wheel_diameter_right_m": round(dr_mm / 1000, 6),
                       "wheel_track_m": round(b, 5)}}))


if __name__ == "__main__":
    main()
