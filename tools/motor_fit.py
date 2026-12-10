"""Fit the drive-train model from a motor ID bench run (main/main.cpp, step 4a-2).

Method (P. Harrison, UKMARS, see refs/NOTES.md): after a voltage step a wheel's speed is first order,
    v(t) = Km * (V - bias) * (1 - exp(-t / Tm))
Steady speed vs volts is a straight line: slope Km (m/s per V), x-intercept = bias (stiction volts).
Tm is fitted per run on the distance curve (an integral, so less noisy than differentiated speed).

Prints, per wheel and direction, Km / bias / Tm, then the wheel_pi values for tuning.h:
    ks = bias,  kv = 1/Km,  ka = Tm/Km                       (feedforward)
    Kp = 16 Tm / (Km z^2 Td^2),  Kd = (8 Tm / Td - 1) / Km    (Harrison's PD on position, z = 0.707)
    our wheel_pi is PI on speed = PD on position:  ki = Kp,  kp = Kd

Usage:
    python tools/telem_rx.py --no-plot      (while the bench runs; Ctrl+C after "DONE")
    python tools/motor_fit.py               (newest telem_logs/<run>/motor_id.csv)
    python tools/motor_fit.py telem_logs/20261204_201500 --plot
"""

import argparse
import csv
import glob
import math
import os
import statistics
import sys

RUN, REST = 1, 2


def load(path):
    if os.path.isdir(path):
        path = os.path.join(path, "motor_id.csv")
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):  # telem_rx.py CSV has t_s, the dashboard's t_us
            rows.append({
                "t": float(r["t_s"]) if "t_s" in r else float(r["t_us"]) * 1e-6, "run": int(r["run"]), "phase": int(r["phase"]),
                "cl": int(r["count_left"]), "cr": int(r["count_right"]),
                "v": float(r["volts_left"]), "dl": float(r["duty_left"]), "dr": float(r["duty_right"]),
            })
    rows.sort(key=lambda r: r["t"])
    return path, rows


def newest_log(root):
    cands = sorted(glob.glob(os.path.join(root, "*", "motor_id.csv")))
    if not cands:
        sys.exit(f"no motor_id.csv under {root}/ (run telem_rx.py while the bench runs)")
    return os.path.dirname(cands[-1])


def speed_at(t, x, i, half=2):
    a, b = max(0, i - half), min(len(t) - 1, i + half)
    return (x[b] - x[a]) / (t[b] - t[a]) if t[b] > t[a] else 0.0


def fit_wheel(t, x, duty, steady_s, fit_s):
    """One wheel, one run. Returns dict(vss, t0, tm, t63, rmse_mm) or None if it never moved."""
    k0 = next((i for i, d in enumerate(duty) if abs(d) > 0.0), None)
    if k0 is None or t[-1] - t[k0] < steady_s + 0.1:
        return None
    t0 = t[k0]
    a = next(i for i in range(len(t)) if t[i] >= t[-1] - steady_s)
    vss = (x[-1] - x[a]) / (t[-1] - t[a])
    if abs(vss) < 0.01:
        return {"vss": vss, "t0": t0, "tm": None, "t63": None, "rmse_mm": None}

    # Tm: least squares on distance since the step, x(tau) = vss * (tau - Tm (1 - exp(-tau/Tm)))
    pts = [(t[i] - t0, x[i] - x[k0]) for i in range(k0, len(t)) if t[i] - t0 <= fit_s]
    best = (float("inf"), None)
    for k in range(2, 600):
        tm = k * 0.0005
        sse = sum((dx - vss * (tau - tm * (1.0 - math.exp(-tau / tm)))) ** 2 for tau, dx in pts)
        if sse < best[0]:
            best = (sse, tm)
    rmse_mm = 1000.0 * math.sqrt(best[0] / max(1, len(pts)))

    t63 = None
    for i in range(k0 + 2, len(t) - 2):
        if speed_at(t, x, i) / vss >= 0.632:
            t63 = t[i] - t0
            break
    return {"vss": vss, "t0": t0, "tm": best[1], "t63": t63, "rmse_mm": rmse_mm}


def line_fit(pairs):
    """Least squares v = a*V + b. Returns (Km, bias, r2)."""
    n = len(pairs)
    if n < 2:
        return None
    mx = sum(p[0] for p in pairs) / n
    my = sum(p[1] for p in pairs) / n
    sxx = sum((p[0] - mx) ** 2 for p in pairs)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pairs)
    if sxx <= 0.0:
        return None
    a = sxy / sxx
    b = my - a * mx
    ss_tot = sum((p[1] - my) ** 2 for p in pairs)
    ss_res = sum((p[1] - (a * p[0] + b)) ** 2 for p in pairs)
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 1.0
    return a, -b / a, r2


def pd_gains(km, tm, td, zeta=0.707):
    kp = 16.0 * tm / (km * zeta * zeta * td * td)
    kd = (8.0 * tm / td - 1.0) / km
    return kp, kd


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", help="telem_logs/<run> folder or a motor_id.csv (default: newest)")
    ap.add_argument("--logs", default="telem_logs", help="log root for the default (telem_logs/)")
    ap.add_argument("--cpr", type=float, default=1430.0, help="counts per wheel turn (geometry.h)")
    ap.add_argument("--wheel-d", type=float, default=0.045, help="wheel diameter m (geometry.h)")
    ap.add_argument("--steady", type=float, default=0.3, help="steady-state window at the end of a run, s")
    ap.add_argument("--fit-window", type=float, default=0.6, help="Tm fit uses the first N s after the step")
    ap.add_argument("--tm-max-volts", type=float, default=4.0, help="Tm from runs at or below this (slip above)")
    ap.add_argument("--kp-scale", type=float, default=0.25,
                    help="wheel_pi kp = this x Harrison's Kd at Td = Tm (4b-2: x1 oscillated at ~20 Hz, x0.25 chosen)")
    ap.add_argument("--json", action="store_true", help="also print one 'FIT_JSON {...}' line (the dashboard reads it)")
    ap.add_argument("--plot", action="store_true", help="plot speed curves with the fitted model (matplotlib)")
    args = ap.parse_args()

    path, rows = load(args.log or newest_log(args.logs))
    m_per_count = math.pi * args.wheel_d / args.cpr
    print(f"{path}: {len(rows)} samples, {m_per_count * 1000:.4f} mm/count")

    runs = sorted({r["run"] for r in rows if r["phase"] == RUN})
    if not runs:
        sys.exit("no run samples in this log")

    results = []  # (run, volts, wheel, fit, t, x)
    print("\nrun   volts | wheel  steady m/s   Tm ms  t63 ms  fit rmse mm")
    for rn in runs:
        rr = [r for r in rows if r["run"] == rn and r["phase"] == RUN]
        if len(rr) < 50:
            print(f"r{rn:02d}  only {len(rr)} samples (WiFi loss?), skipped")
            continue
        volts = rr[0]["v"]
        t = [r["t"] for r in rr]
        for wheel, ck, dk in (("L", "cl", "dl"), ("R", "cr", "dr")):
            x = [r[ck] * m_per_count for r in rr]
            fit = fit_wheel(t, x, [r[dk] for r in rr], args.steady, args.fit_window)
            if fit is None:
                print(f"r{rn:02d} {volts:+6.2f} |   {wheel}    no step seen")
                continue
            results.append((rn, volts, wheel, fit, t, x))
            tm = f"{fit['tm'] * 1000:6.1f}" if fit["tm"] else "     -"
            t63 = f"{fit['t63'] * 1000:6.0f}" if fit["t63"] else "     -"
            rm = f"{fit['rmse_mm']:6.2f}" if fit["rmse_mm"] is not None else "     -"
            print(f"r{rn:02d} {volts:+6.2f} |   {wheel}    {fit['vss']:+8.3f}   {tm}  {t63}  {rm}")

    print("\nper wheel and direction (Km = m/s per V, bias = V before it moves):")
    groups = {}
    for wheel in ("L", "R"):
        for sign, name in ((1, "fwd"), (-1, "rev")):
            moving = [(abs(v), abs(f["vss"])) for (_, v, w, f, _, _) in results
                      if w == wheel and v * sign > 0 and f["tm"] is not None]
            tms = [f["tm"] for (_, v, w, f, _, _) in results
                   if w == wheel and v * sign > 0 and f["tm"] is not None and abs(v) <= args.tm_max_volts]
            lf = line_fit(moving)
            if lf is None or not tms:
                print(f"  {wheel} {name}: not enough moving runs")
                continue
            km, bias, r2 = lf
            tm = statistics.median(tms)
            groups[(wheel, name)] = (km, bias, tm)
            print(f"  {wheel} {name}: Km {km:.4f}  bias {bias:.3f} V  Tm {tm * 1000:.0f} ms"
                  f"  (R^2 {r2:.4f}, {len(moving)} runs; Tm from {len(tms)})")

    if not groups:
        sys.exit("nothing to fit")
    km = statistics.mean(g[0] for g in groups.values())
    bias = statistics.mean(g[1] for g in groups.values())
    tm = statistics.mean(g[2] for g in groups.values())
    print(f"\naverage: Km {km:.4f} m/s/V   bias {bias:.3f} V   Tm {tm * 1000:.0f} ms"
          f"   -> top speed at 6 V ~ {km * (6.0 - bias):.2f} m/s")
    spread = max(g[0] for g in groups.values()) / min(g[0] for g in groups.values()) - 1.0
    if spread > 0.10:
        print(f"  note: Km differs by {spread * 100:.0f} % between wheels/directions: consider per-wheel kv")

    print("\nwheel_pi feedforward (tuning.h):")
    print(f"  ks_v           = {bias:.3f}")
    print(f"  kv_v_per_mps   = {1.0 / km:.3f}")
    print(f"  ka_v_per_mps2  = {tm / km:.4f}")
    print("wheel_pi PI gains from Harrison's PD formulas (zeta 0.707):")
    for label, td in (("Td = Tm  ", tm), ("Td = Tm/2", tm / 2.0)):
        kp_pos, kd_pos = pd_gains(km, tm, td)
        print(f"  {label}: PD Kp {kp_pos:8.2f} V/m  Kd {kd_pos:6.3f} V.s/m   ->  wheel_pi kp = {kd_pos:.3f}  ki = {kp_pos:.2f}")

    kp_pos, kd_pos = pd_gains(km, tm, tm)
    print(f"\nsuggested (Td = Tm, kp x{args.kp_scale:g}): ks {bias:.3f}  kv {1.0 / km:.3f}  ka {tm / km:.4f}"
          f"  kp {args.kp_scale * kd_pos:.2f}  ki {kp_pos:.0f}")
    if args.json:
        import json
        print("FIT_JSON " + json.dumps({
            "km": km, "bias": bias, "tm": tm, "km_spread": spread,
            "params": {"wheel_ff_ks": round(bias, 4), "wheel_ff_kv": round(1.0 / km, 4),
                       "wheel_ff_ka": round(tm / km, 4), "wheel_pi_kp": round(args.kp_scale * kd_pos, 3),
                       "wheel_pi_ki": round(kp_pos, 1)}}))

    if args.plot:
        plot(results, groups, args)


def plot(results, groups, args):
    import matplotlib.pyplot as plt
    fig, (ax_v, ax_ss) = plt.subplots(1, 2, figsize=(13, 5))
    for (rn, volts, wheel, f, t, x) in results:
        if f["tm"] is None:
            continue
        k0 = next(i for i in range(len(t)) if t[i] >= f["t0"])
        ts = [t[i] - f["t0"] for i in range(k0, len(t))]
        vs = [speed_at(t, x, i) for i in range(k0, len(t))]
        line, = ax_v.plot(ts, vs, lw=0.8, label=f"r{rn} {wheel} {volts:+.1f} V")
        ax_v.plot(ts, [f["vss"] * (1 - math.exp(-tt / f["tm"])) for tt in ts], "--", lw=0.8, color=line.get_color())
    ax_v.set_xlabel("s since step")
    ax_v.set_ylabel("m/s")
    ax_v.set_title("speed (solid) vs fitted first-order model (dashed)")
    ax_v.grid(True)
    for (wheel, name), (km, bias, _) in groups.items():
        sign = 1 if name == "fwd" else -1
        pts = [(abs(v), abs(f["vss"])) for (_, v, w, f, _, _) in results if w == wheel and v * sign > 0]
        ax_ss.plot([p[0] for p in pts], [p[1] for p in pts], "o", label=f"{wheel} {name}")
        vmax = max(p[0] for p in pts)
        ax_ss.plot([bias, vmax], [0.0, km * (vmax - bias)], "-", lw=0.8)
    ax_ss.set_xlabel("volts")
    ax_ss.set_ylabel("steady speed m/s")
    ax_ss.set_title("steady speed vs volts (line: Km, x-intercept: bias)")
    ax_ss.grid(True)
    ax_ss.legend(fontsize=8)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
