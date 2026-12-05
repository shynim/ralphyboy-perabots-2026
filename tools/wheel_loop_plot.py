"""Analyse a closed-loop wheel bench run (main/main.cpp, step 4b): wheel_pi following trapezoid profiles.

Per move (each config drives forward, then back) it prints:
    position error while the profile runs: worst and wobble (sd), mm  <- the pass/fail measure
    volts jitter while cruising (sd), V: how hard the loop works against encoder noise
    rms speed error (encoder speed vs target, mm/s): mostly encoder quantisation with a 1-tick window
    (1 count per 5 ms = 19.8 mm/s), so it is shown but not judged
    position error when the profile ends, and after the 0.5 s coast (mm, + = went too far)
    peak volts, time the integrator sat on its clamp, direction flips (reverse braking handshakes)
then a per-config verdict, and with --plot: speed, position error and volts per config.

Usage:
    python tools/telem_rx.py --no-plot      (while the bench runs; Ctrl+C after "DONE")
    python tools/wheel_loop_plot.py         (newest telem_logs/<run>/wheel_loop.csv)
    python tools/wheel_loop_plot.py telem_logs/20261205_090000 --plot
"""

import argparse
import csv
import glob
import math
import os
import statistics
import sys

MOVE, SETTLE, REST = 1, 2, 3
CONFIG_NAMES = ["H1 kp29", "F1 kp58 w1", "F2 kp58 w2", "L1 kp14.5", "F1f kp58 fast"]  # main.cpp k_configs order
# (step 4b-1 log 20261205_083533 used: FF only, PI x0.5, PI x1, PI x1 fast)
INTEGRATOR_CLAMP_V = 4.0  # tuning::wheel_pi_max_integrator_volts (position term)


def newest_log(root):
    cands = sorted(glob.glob(os.path.join(root, "*", "wheel_loop.csv")))
    if not cands:
        sys.exit(f"no wheel_loop.csv under {root}/ (run telem_rx.py while the bench runs)")
    return os.path.dirname(cands[-1])


def load_rows(folder):
    path = os.path.join(folder, "wheel_loop.csv")
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append({k: (float(v) if k not in ("source",) else v) for k, v in r.items()})
    rows.sort(key=lambda r: r["t_s"])
    return path, rows


def load_dir_events(folder):
    path = os.path.join(folder, "dir_event.csv")
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return [float(r["t_s"]) for r in csv.DictReader(f)]


def analyse_move(rows, dir_times):
    mv = [r for r in rows if r["phase"] == MOVE]
    st = [r for r in rows if r["phase"] == SETTLE]
    if len(mv) < 20:
        return None
    res = {"config": int(mv[0]["config"]), "dir": "fwd" if mv[-1]["target_pos_m"] >= 0 else "back",
           "n": len(mv)}
    for w, sk, pk, vk, ik in (("L", "speed_left_mps", "pos_left_m", "volts_left", "integ_left_v"),
                              ("R", "speed_right_mps", "pos_right_m", "volts_right", "integ_right_v")):
        err = [r["target_mps"] - r[sk] for r in mv]
        res[f"rms_{w}"] = 1000.0 * math.sqrt(sum(e * e for e in err) / len(err))
        res[f"max_{w}"] = 1000.0 * max(abs(e) for e in err)
        last = st[0] if st else mv[-1]
        res[f"end_{w}"] = 1000.0 * (last[pk] - last["target_pos_m"])
        fin = st[-1] if st else mv[-1]
        res[f"set_{w}"] = 1000.0 * (fin[pk] - fin["target_pos_m"])
        res[f"vmax_{w}"] = max(abs(r[vk]) for r in mv)
        res[f"isat_{w}"] = 100.0 * sum(1 for r in mv if abs(r[ik]) >= 0.99 * INTEGRATOR_CLAMP_V) / len(mv)
        pe = [1000.0 * (r[pk] - r["target_pos_m"]) for r in mv]
        res[f"pmax_{w}"] = max(abs(e) for e in pe)
        res[f"psd_{w}"] = statistics.pstdev(pe)
        top = max(abs(q["target_mps"]) for q in mv)
        cruise = [r[vk] for r in mv if abs(r["target_mps"]) >= 0.999 * top]
        res[f"vjit_{w}"] = statistics.pstdev(cruise) if len(cruise) > 2 else 0.0
    t0, t1 = mv[0]["t_s"], mv[-1]["t_s"]
    res["flips"] = sum(1 for t in dir_times if t0 + 0.05 < t <= t1 + 0.01)
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", help="telem_logs/<run> folder (default: newest with a wheel_loop.csv)")
    ap.add_argument("--logs", default="telem_logs", help="log root for the default (telem_logs/)")
    ap.add_argument("--plot", action="store_true", help="plot per config (matplotlib)")
    args = ap.parse_args()

    folder = args.log or newest_log(args.logs)
    if folder.endswith(".csv"):
        folder = os.path.dirname(folder)
    path, rows = load_rows(folder)
    dir_times = load_dir_events(folder)
    print(f"{path}: {len(rows)} samples, {len(dir_times)} direction handshakes")

    moves = sorted({int(r["move"]) for r in rows if r["phase"] in (MOVE, SETTLE)})
    results = {}
    print("\nmove config         dir  | pos err max L/R mm | wobble L/R | end L/R mm | settled L/R mm |"
          " V jitter L/R | Vpeak L/R | speed rms L/R | flips")
    for m in moves:
        mr = [r for r in rows if int(r["move"]) == m and r["phase"] in (MOVE, SETTLE)]
        res = analyse_move(mr, dir_times)
        if res is None:
            print(f"m{m}: too few samples (WiFi loss?), skipped")
            continue
        results[m] = (res, mr)
        name = CONFIG_NAMES[res["config"]] if res["config"] < len(CONFIG_NAMES) else str(res["config"])
        print(f"m{m:<3} {name:<14} {res['dir']:<4} |      {res['pmax_L']:4.1f} {res['pmax_R']:4.1f}     | "
              f"{res['psd_L']:4.2f} {res['psd_R']:4.2f}  | {res['end_L']:+5.1f} {res['end_R']:+5.1f} | "
              f"{res['set_L']:+6.1f} {res['set_R']:+6.1f}  |  {res['vjit_L']:4.2f} {res['vjit_R']:4.2f}   | "
              f"{res['vmax_L']:4.1f} {res['vmax_R']:4.1f} |  {res['rms_L']:5.1f} {res['rms_R']:5.1f}  | {res['flips']:3d}")

    print("\nper config (both moves, both wheels):")
    for c, name in enumerate(CONFIG_NAMES):
        rs = [res for (res, _) in results.values() if res["config"] == c]
        if not rs:
            continue
        pmax = max(max(r["pmax_L"], r["pmax_R"]) for r in rs)
        end = max(max(abs(r["end_L"]), abs(r["end_R"])) for r in rs)
        side = max(abs(r["end_L"] - r["end_R"]) for r in rs)
        vjit = max(max(r["vjit_L"], r["vjit_R"]) for r in rs)
        isat = max(max(r["isat_L"], r["isat_R"]) for r in rs)
        flips = sum(r["flips"] for r in rs)
        ok = pmax <= 3.0 and end <= 2.0 and vjit <= 0.6
        notes = ["OK" if ok else "CHECK"]
        if vjit > 0.6:
            notes.append("jittery volts")
        if isat > 20.0:
            notes.append("position term often clamped")
        if flips > 4:
            notes.append(f"{flips} direction flips")
        print(f"  {name:<14} pos err max {pmax:4.1f} mm  end {end:4.1f} mm  L-R end {side:4.1f} mm  "
              f"V jitter {vjit:4.2f}  {' '.join(notes)}")
    print("pass: position error <= 3 mm during the move, end <= 2 mm, cruise V jitter <= 0.6 V, no oscillation"
          " in the plot")
    print("(~+0.75 mm 'ahead' while cruising is wheel_pi summing the target once per tick, not the robot)")

    if args.plot:
        plot(results)


def plot(results):
    import matplotlib.pyplot as plt
    configs = sorted({res["config"] for (res, _) in results.values()})
    fig, axes = plt.subplots(len(configs), 3, figsize=(15, 3.2 * len(configs)), squeeze=False)
    for row, c in enumerate(configs):
        ax_v, ax_p, ax_u = axes[row]
        for m, (res, mr) in results.items():
            if res["config"] != c:
                continue
            sgn = 1.0 if res["dir"] == "fwd" else -1.0
            t0 = mr[0]["t_s"]
            t = [r["t_s"] - t0 for r in mr]
            ls = "-" if sgn > 0 else "--"
            ax_v.plot(t, [sgn * r["target_mps"] for r in mr], "k", lw=1.0, ls=ls)
            ax_v.plot(t, [sgn * r["speed_left_mps"] for r in mr], "tab:blue", lw=0.8, ls=ls, label=f"m{m} L")
            ax_v.plot(t, [sgn * r["speed_right_mps"] for r in mr], "tab:orange", lw=0.8, ls=ls, label=f"m{m} R")
            ax_p.plot(t, [1000 * sgn * (r["pos_left_m"] - r["target_pos_m"]) for r in mr], "tab:blue", lw=0.8, ls=ls)
            ax_p.plot(t, [1000 * sgn * (r["pos_right_m"] - r["target_pos_m"]) for r in mr], "tab:orange", lw=0.8, ls=ls)
            ax_u.plot(t, [sgn * r["volts_left"] for r in mr], "tab:blue", lw=0.8, ls=ls)
            ax_u.plot(t, [sgn * r["volts_right"] for r in mr], "tab:orange", lw=0.8, ls=ls)
            ax_u.plot(t, [sgn * r["integ_left_v"] for r in mr], "tab:cyan", lw=0.6, ls=ls)
            ax_u.plot(t, [sgn * r["integ_right_v"] for r in mr], "tab:red", lw=0.6, ls=ls)
        name = CONFIG_NAMES[c] if c < len(CONFIG_NAMES) else str(c)
        ax_v.set_title(f"{name}: speed (black target, blue L, orange R; dashed = back)")
        ax_v.set_ylabel("m/s")
        ax_p.set_title("position error mm (+ = ahead of profile)")
        ax_u.set_title("volts (blue L, orange R) and position term (cyan L, red R)")
        for ax in (ax_v, ax_p, ax_u):
            ax.grid(True)
            ax.set_xlabel("s since move start")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
