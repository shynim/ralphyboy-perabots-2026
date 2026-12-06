"""Live WiFi telemetry viewer + logger for PeraBot debug builds (see sdkconfig.debug).

    pip install matplotlib
    python tools/telem_rx.py                 # finds the robot by its beacon
    python tools/telem_rx.py --robot 192.168.137.50   # or name it (IP is in the robot's boot log)
    python tools/telem_rx.py --no-plot       # text only

Laptop and robot must be on the same 2.4 GHz hotspot. The first run, Windows asks to allow
Python through the firewall: allow it (also on "Public" networks if the hotspot is marked Public).
Every record is saved to telem_logs/<date_time>/<type>.csv for replay after a bad run.

Layouts mirror components/core/include/telem.h: change both together.
"""
import argparse
import csv
import os
import socket
import struct
import threading
import time
from collections import deque

PORT = 47269                     # config::tuning::telem_udp_port
FRAME_MAGIC = b"PBT1"
BEACON_MAGIC = b"PBTB"
HELLO = b"PBTH"
HELLO_PERIOD_S = 1.0

HEADER = struct.Struct("<IIHBBI")      # telem_frame_header (16 B)
RECORD = struct.Struct("<QBBHI48s")    # log_record (64 B)
SOURCES = {0: "CTRL", 1: "SUPERVISOR", 2: "IO", 3: "IMU", 4: "LIDAR", 5: "PERCEPT", 6: "MISSION", 7: "TELEM"}

# record_type -> (name, payload struct, field names)
TYPES = {
    1: ("ctrl", struct.Struct("<9f2I2BH"),
        ["target_left_mps", "target_right_mps", "meas_left_mps", "meas_right_mps", "duty_left", "duty_right",
         "x_m", "y_m", "yaw_rad", "exec_us", "period_us", "mode", "flags", "reserved"]),
    2: ("loop_stats", struct.Struct("<5Ii2I4I"),
        ["max_exec_us", "max_jitter_us", "late_count", "ring_dropped", "stack_free_bytes", "rssi_dbm",
         "frames_sent", "send_fail", "max_period_us", "items", "max_age_us", "extra"]),
    3: ("text", None, ["text"]),
    4: ("dir_event", struct.Struct("<3I2b2B8I"),
        ["req_id", "latency_us", "i2c_write_us", "left_dir", "right_dir", "ok", "reserved0"] + [f"r{i}" for i in range(8)]),
    5: ("device_health", struct.Struct("<2BH3I8I"),
        ["dev_id", "state", "reserved0", "error_count", "drop_count", "last_sample_age_us"] + [f"r{i}" for i in range(8)]),
}
TYPES[6] = ("sonar", struct.Struct("<4Bf4I6I"),
            ["sensor_id", "status", "no_echo", "stuck", "range_m", "seq", "interval_us", "age_us", "step_max_us",
             "rise_delay_us", "ping_gap_us"]
            + [f"r{i}" for i in range(4)])
TYPES[7] = ("cpu", struct.Struct("<12HI2H4I"),
            ["idle0", "idle1"] + [f"task{i}" for i in range(8)] + ["other0", "other1", "window_us", "unpinned",
             "psram_stack_mask", "ctrl_wake_max_us", "ctrl_overruns", "ctrl_timer_misses", "ctrl_isr_late_max_us"])
TYPES[8] = ("motor_id", struct.Struct("<2I2i6f2BHI"),
            ["run", "t_run_us", "count_left", "count_right", "volts_left", "volts_right", "duty_left", "duty_right",
             "speed_left_mps", "speed_right_mps", "phase", "flags", "reserved0", "reserved1"])
TYPES[9] = ("wheel_loop", struct.Struct("<H2BI10f"),
            ["move", "phase", "config", "t_move_us", "target_mps", "target_pos_m", "pos_left_m", "pos_right_m",
             "speed_left_mps", "speed_right_mps", "volts_left", "volts_right", "integ_left_v", "integ_right_v"])
TYPES[10] = ("calib", struct.Struct("<H2BI9fI"),
             ["move", "phase", "kind", "t_move_us", "target_mps", "target_pos_m", "pos_left_m", "pos_right_m",
              "speed_left_mps", "speed_right_mps", "volts_left", "volts_right", "imu_yaw_rad", "imu_seq"])
TYPES[11] = ("motion", struct.Struct("<H2BI10f"),
             ["step", "phase", "kind", "t_step_us", "x_m", "y_m", "yaw_rad", "ref_yaw_rad", "vx_mps", "omega_radps",
              "target_left_mps", "target_right_mps", "volts_left", "volts_right"])
TYPES[12] = ("path", struct.Struct("<H2BI10f"),
             ["step", "phase", "limit", "t_step_us", "x_m", "y_m", "yaw_rad", "cross_track_m", "remaining_m", "vx_mps",
              "omega_radps", "carrot_x_m", "carrot_y_m", "speed_limit_mps"])
TYPES[13] = ("map", struct.Struct("<H2BIhhBB17H"),
             ["row", "cols", "rows", "seq", "origin_x_mm", "origin_y_mm", "cell_mm", "reserved"]
             + [f"w{i}" for i in range(17)])
TYPES[14] = ("points", struct.Struct("<H2BI20h"),
             ["count", "sector_seq", "tag", "t_us"] + [f"{a}{i}" for i in range(10) for a in ("x", "y")])
# Calibration raw LiDAR points: a = angle 0.01 deg, r = bits 0..13 range mm, bit 14 weak, bit 15 valid.
TYPES[15] = ("lidar_raw", struct.Struct("<H2BI20H"),
             ["count", "sector_seq", "tag", "t_us"] + [f"{a}{i}" for i in range(10) for a in ("a", "r")])
# loop_stats items / max_age_us / extra meaning per task (see main.cpp fields_for)
STAT_FIELDS = {"CTRL": ("cycles", "imu age", "obstacle age"), "IO": ("sonars", "sonar age", "sonar step"),
               "IMU": ("samples", "sample age", "max gap"), "LIDAR": ("sectors", None, "rpm x10"),
               "PERCEPT": ("sectors", "sector age", "plans"), "MISSION": ("cycles", "obstacle age", None),
               "TELEM": ("records", None, None)}
# Task schedule, mirrors main/main.cpp k_sched: core, priority, design period, late limit (us).
SCHEDULE = [("CTRL", 1, 20, 5000, 5100), ("IO", 0, 20, 5000, 10000), ("IMU", 0, 19, 5000, 10000),
            ("LIDAR", 0, 18, 5000, 10000), ("PERCEPT", 0, 10, 20000, 40000), ("MISSION", 0, 8, 50000, 100000),
            ("TELEM", 0, 2, 20000, 40000)]
TASK_IDX = {"CTRL": 0, "IO": 2, "IMU": 3, "LIDAR": 4, "PERCEPT": 5, "MISSION": 6, "TELEM": 7}
WARMUP_S = 10.0                  # robot boot, sensor start-up, WiFi join: not counted (as on the robot)
STALE_IMU_US = 50000             # timing::stale_imu_us
STALE_OBSTACLE_US = 200000       # timing::stale_obstacle_summary_us
RED, GREEN, RESET = "\033[1;31m", "\033[32m", "\033[0m"
SONARS = ["F", "FL", "FR", "L", "R"]
DEVICES = {0: "lidar", 1: "imu", 2: "sonar_f", 3: "sonar_fl", 4: "sonar_fr", 5: "sonar_l", 6: "sonar_r", 7: "line",
           8: "colour", 9: "motors", 10: "encoders", 11: "arm", 12: "expander", 13: "pixels"}
HEALTH = {0: "ok", 1: "DEGRADED", 2: "FAILED"}


class Telemetry:
    def __init__(self, robot_ip, log_dir):
        self.robot = robot_ip
        self.lock = threading.Lock()
        self.ctrl = deque(maxlen=2000)       # (t_s, fields dict), ~20 s at 100 Hz
        self.stats = {}                      # source name -> latest loop_stats dict
        self.worst = {}                      # source name -> worst since start (exec, period, late total, age)
        self.cpu = None                      # latest cpu dict
        self.idle_min = [1000, 1000]         # per core, 0.1 % units, after warm-up
        self.texts = deque(maxlen=8)
        self.dir_lat = deque(maxlen=200)     # recent dir handshake latencies (us)
        self.dir_fail = 0
        self.health = {}                     # device name -> latest health dict
        self.sonar = deque(maxlen=1500)      # (t_s, sensor_id, range_m or None)
        self.sonar_stats = {i: {"n": 0, "no_echo": 0, "stuck": 0, "err": 0, "last": None, "iv": deque(maxlen=50),
                                "rise": deque(maxlen=50), "gap": deque(maxlen=50)}
                            for i in range(5)}
        self.sonar_step_max = 0
        self.frames = 0
        self.lost = 0
        self.last_seq = None
        self.robot_dropped = 0
        self.rate_hist = deque(maxlen=50)
        self.last_rx = 0.0
        os.makedirs(log_dir, exist_ok=True)
        self.log_dir = log_dir
        self.writers = {}
        self.files = []

    def writer(self, name, fields):
        if name not in self.writers:
            f = open(os.path.join(self.log_dir, name + ".csv"), "w", newline="")
            self.files.append(f)
            w = csv.writer(f)
            w.writerow(["t_s", "source", "seq"] + fields)
            self.writers[name] = w
        return self.writers[name]

    def frame(self, data):
        if len(data) < HEADER.size or data[:4] != FRAME_MAGIC:
            return
        _, seq, count, _version, _flags, dropped = HEADER.unpack_from(data)
        with self.lock:
            self.frames += 1
            if self.last_seq is not None and seq > self.last_seq + 1:
                self.lost += seq - self.last_seq - 1
            if self.last_seq is not None and seq < self.last_seq:   # robot rebooted
                self.lost = 0
            self.last_seq = seq
            self.robot_dropped = dropped
            self.rate_hist.append(time.monotonic())
            self.last_rx = time.monotonic()
            for i in range(count):
                off = HEADER.size + i * RECORD.size
                if off + RECORD.size > len(data):
                    break
                self.record(*RECORD.unpack_from(data, off))

    def record(self, t_us, source, rtype, _flags, rseq, payload):
        t_s = t_us * 1e-6
        src = SOURCES.get(source, str(source))
        if rtype not in TYPES:
            return
        name, st, fields = TYPES[rtype]
        if st is None:
            text = payload.split(b"\0", 1)[0].decode("ascii", "replace")
            self.texts.append(f"{t_s:9.3f} {src}: {text}")
            self.writer(name, fields).writerow([f"{t_s:.6f}", src, rseq, text])
            return
        vals = st.unpack(payload)
        self.writer(name, fields).writerow([f"{t_s:.6f}", src, rseq] + [f"{v:.5g}" if isinstance(v, float) else v for v in vals])
        d = dict(zip(fields, vals))
        if name == "ctrl":
            self.ctrl.append((t_s, d))
        elif name == "loop_stats":
            self.stats[src] = d
            if t_s >= WARMUP_S:
                w = self.worst.setdefault(src, {"exec": 0, "period": 0, "late": 0, "age": 0, "extra": 0})
                w["exec"] = max(w["exec"], d["max_exec_us"])
                w["period"] = max(w["period"], d["max_period_us"])
                w["late"] += d["late_count"]
                w["age"] = max(w["age"], d["max_age_us"])
                w["extra"] = max(w["extra"], d["extra"])
        elif name == "cpu":
            self.cpu = d
            if t_s >= WARMUP_S:
                self.idle_min = [min(self.idle_min[0], d["idle0"]), min(self.idle_min[1], d["idle1"])]
                self.ctrl_wake_worst = max(getattr(self, "ctrl_wake_worst", 0), d["ctrl_wake_max_us"])
                self.ctrl_isr_worst = max(getattr(self, "ctrl_isr_worst", 0), d["ctrl_isr_late_max_us"])
        elif name == "dir_event":
            self.dir_lat.append(d["latency_us"])
            if not d["ok"]:
                self.dir_fail += 1
        elif name == "sonar":
            sid = d["sensor_id"]
            if sid in self.sonar_stats:
                st = self.sonar_stats[sid]
                st["n"] += 1
                st["no_echo"] += d["no_echo"]
                st["stuck"] += d["stuck"]
                st["err"] += 1 if d["status"] == 5 else 0  # sample_status::error = no response
                if d["rise_delay_us"]:
                    st["rise"].append(d["rise_delay_us"])
                if d["ping_gap_us"]:
                    st["gap"].append(d["ping_gap_us"])
                st["last"] = None if d["no_echo"] else d["range_m"]
                if d["interval_us"]:
                    st["iv"].append(d["interval_us"])
                self.sonar_step_max = max(self.sonar_step_max, d["step_max_us"])
                self.sonar.append((t_s, sid, None if d["no_echo"] else d["range_m"]))
        elif name == "device_health":
            self.health[DEVICES.get(d["dev_id"], str(d["dev_id"]))] = d

    def timing_rows(self):
        """[(text, state)] state: "ok" / "bad" / "" (header, no data). Worst values are after the warm-up."""
        with self.lock:
            rows = [("TASK     CORE PRIO   DESIGN    NOW     WORST     LIMIT  LATE    EXEC    CPU  STATUS", "")]
            for name, core, prio, design, limit in SCHEDULE:
                w = self.worst.get(name)
                if w is None:
                    rows.append((f"{name:8s}  {core}   {prio:2d}  {design/1000:5.1f} ms   (warming up / no data)", ""))
                    continue
                bad = w["late"] > 0 or w["period"] > limit
                cpu = self.cpu[f"task{TASK_IDX[name]}"] / 10.0 if self.cpu else 0.0
                now_p = self.stats.get(name, {}).get("max_period_us", 0)
                rows.append((f"{name:8s}  {core}   {prio:2d}  {design/1000:5.1f} ms {now_p/1000:5.1f} ms "
                             f"{w['period']/1000:6.1f} ms "
                             f"{limit/1000:6.1f} ms {w['late']:5d} {w['exec']/1000:5.1f} ms {cpu:5.1f}%  "
                             f"{'BAD' if bad else 'OK'}", "bad" if bad else "ok"))
            if self.cpu:
                c, m = self.cpu, self.idle_min
                low = m[0] < 200 or m[1] < 200
                rows.append((f"CPU idle  core0 {c['idle0']/10:.0f}% (min {m[0]/10:.0f}%)   core1 {c['idle1']/10:.0f}% "
                             f"(min {m[1]/10:.0f}%)   {'LOW' if low else 'OK'}", "bad" if low else "ok"))
            if self.cpu:
                c = self.cpu
                wake = getattr(self, "ctrl_wake_worst", 0)
                isr = getattr(self, "ctrl_isr_worst", 0)
                bad = wake > 100 or isr > 100 or c["ctrl_overruns"] or c["ctrl_timer_misses"] or c["psram_stack_mask"]
                rows.append((f"CTRL WAKE isr late worst {isr} us  isr->task now {c['ctrl_wake_max_us']} us worst {wake} us (limit 100)  "
                             f"overruns {c['ctrl_overruns']}  misses {c['ctrl_timer_misses']}  "
                             f"psram stacks {c['psram_stack_mask']:#x}   {'BAD' if bad else 'OK'}",
                             "bad" if bad else "ok"))
            ctrl = self.worst.get("CTRL")
            if ctrl:
                bad = ctrl["age"] > STALE_IMU_US or ctrl["extra"] > STALE_OBSTACLE_US
                rows.append((f"DATA AGE  imu->CTRL {ctrl['age']/1000:.0f} ms (limit {STALE_IMU_US//1000})   "
                             f"lidar->CTRL {ctrl['extra']/1000:.0f} ms (limit {STALE_OBSTACLE_US//1000})   "
                             f"{'BAD' if bad else 'OK'}", "bad" if bad else "ok"))
            return rows

    def readings(self):
        with self.lock:
            now = time.monotonic()
            rate = sum(1 for t in self.rate_hist if now - t < 1.0)
            total = self.frames + self.lost
            loss = 100.0 * self.lost / total if total else 0.0
            link = "receiving" if now - self.last_rx < 1.0 else ("waiting for robot" if self.robot is None else "no data")
            out = [f"link {link} | robot {self.robot or '?'} | {rate} frames/s | lost {loss:.1f}%"]
            st = self.stats
            ctrl = self.ctrl[-1][1] if self.ctrl else None
            if "IMU" in st:
                yaw = f"yaw {ctrl['yaw_rad'] * 57.2958:7.1f} deg  " if ctrl else ""
                out.append(f"IMU     {yaw}{st['IMU']['items']} samples/s  max gap {st['IMU']['extra']/1000:.0f} ms")
            if "LIDAR" in st:
                out.append(f"LIDAR   {st['LIDAR']['extra']/10:.1f} rpm  {st['LIDAR']['items']} sectors/s")
            parts = []
            for i, ss in self.sonar_stats.items():
                parts.append(f"{SONARS[i]} " + ("--  " if ss["last"] is None else f"{ss['last']:.2f}"))
            if any(ss["n"] for ss in self.sonar_stats.values()):
                out.append("SONAR   " + "  ".join(parts) + "   (m, -- = nothing within 0.30 m)")
            if ctrl:
                out.append(f"WHEELS  L {ctrl['meas_left_mps']:+.2f} R {ctrl['meas_right_mps']:+.2f} m/s   "
                           f"duty L {ctrl['duty_left']:+.2f} R {ctrl['duty_right']:+.2f}")
            if self.dir_lat:
                lat = sorted(self.dir_lat)
                out.append(f"DIR     handshake median {lat[len(lat)//2]/1000:.1f} ms, worst {lat[-1]/1000:.1f} ms "
                           f"(limit 20), failed {self.dir_fail}")
            bad = [f"{n} {HEALTH.get(h['state'], h['state'])}" for n, h in sorted(self.health.items()) if h["state"]]
            if bad:
                out.append("DEVICES " + "  ".join(bad))
            out += list(self.texts)[-3:]
            return out

    def summary(self):
        """Console version (--no-plot): timing table with red/green, then readings."""
        lines = []
        for text, state in self.timing_rows():
            lines.append((RED + text + RESET) if state == "bad" else (GREEN + text + RESET) if state == "ok" else text)
        return "\n".join(lines + [""] + self.readings())

    def flush(self):
        # Once a second, so a killed window or a crash loses at most ~1 s of log.
        with self.lock:
            for f in self.files:
                f.flush()

    def close(self):
        for f in self.files:
            f.close()


def rx_loop(sock, tel, stop):
    last_hello = 0.0
    last_flush = time.monotonic()
    while not stop.is_set():
        if time.monotonic() - last_flush >= 1.0:
            tel.flush()
            last_flush = time.monotonic()
        if tel.robot and time.monotonic() - last_hello >= HELLO_PERIOD_S:
            try:
                sock.sendto(HELLO, (tel.robot, PORT))
            except OSError:
                pass
            last_hello = time.monotonic()
        try:
            data, addr = sock.recvfrom(2048)
        except socket.timeout:
            continue
        except OSError:
            continue
        if data[:4] == BEACON_MAGIC:
            if tel.robot is None:
                tel.robot = addr[0]
                print(f"found robot at {addr[0]}")
            if addr[0] == tel.robot:
                last_hello = 0.0     # answer at once
        elif data[:4] == FRAME_MAGIC and addr[0] == tel.robot:
            tel.frame(data)


def run_plot(tel, sonar_max_m):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig = plt.figure(figsize=(15, 8))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1], height_ratios=[1.1, 1])
    ax_tab = fig.add_subplot(gs[0, 0])
    ax_read = fig.add_subplot(gs[1, 0])
    ax_s = fig.add_subplot(gs[0, 1])
    ax_w = fig.add_subplot(gs[1, 1])
    fig.canvas.manager.set_window_title("PeraBot real-time bench")
    for ax in (ax_tab, ax_read):
        ax.axis("off")
    ax_tab.set_title(f"TIMING  (NOW = last second, WORST = since the first {WARMUP_S:.0f} s; red = was late)", fontsize=10,
                     loc="left")
    ax_read.set_title("READINGS", fontsize=10, loc="left")
    n_rows = 1 + len(SCHEDULE) + 3
    row_txt = [ax_tab.text(0, 1 - i / n_rows, "", va="top", family="monospace", fontsize=9) for i in range(n_rows)]
    read_txt = ax_read.text(0, 1, "", va="top", family="monospace", fontsize=9)

    sonar_lines = [ax_s.plot([], [], ".-", ms=3, lw=0.8, label=n)[0] for n in SONARS]
    ax_s.set_ylabel("sonar range (m)", fontsize=8)
    ax_s.set_ylim(0, sonar_max_m)
    ax_s.legend(loc="upper left", fontsize=7, ncol=5)
    ax_s.grid(alpha=0.3)
    wheel = {k: ax_w.plot([], [], label=k, color=c)[0] for k, c in (("meas_left_mps", "C0"), ("meas_right_mps", "C3"))}
    ax_w.set_ylabel("wheel speed (m/s)", fontsize=8)
    ax_w.set_xlabel("robot time (s)")
    ax_w.legend(loc="upper left", fontsize=7)
    ax_w.grid(alpha=0.3)

    def update(_):
        rows = tel.timing_rows()
        for i, t in enumerate(row_txt):
            if i < len(rows):
                text, state = rows[i]
                t.set_text(text)
                t.set_color("red" if state == "bad" else "green" if state == "ok" else "black")
                t.set_fontweight("bold" if state == "bad" or i == 0 else "normal")
            else:
                t.set_text("")
        read_txt.set_text("\n".join(tel.readings()))
        with tel.lock:
            pts = list(tel.ctrl)
            son = list(tel.sonar)
        if son:
            t_end = son[-1][0]
            for i, ln in enumerate(sonar_lines):
                ln.set_data([p[0] for p in son if p[1] == i],
                            [p[2] if p[2] is not None else float("nan") for p in son if p[1] == i])
            ax_s.set_xlim(max(son[0][0], t_end - 10.0), t_end + 0.1)
        if pts:
            t = [p[0] for p in pts]
            for k, ln in wheel.items():
                ln.set_data(t, [p[1][k] for p in pts])
            ax_w.set_xlim(max(t[0], t[-1] - 10.0), t[-1] + 0.1)
            vals = [p[1][k] for p in pts for k in wheel]
            lo, hi = min(vals), max(vals)
            pad = max(0.05, 0.1 * (hi - lo))
            ax_w.set_ylim(lo - pad, hi + pad)
        return row_txt + [read_txt] + sonar_lines + list(wheel.values())

    _anim = FuncAnimation(fig, update, interval=250, blit=False, cache_frame_data=False)
    plt.tight_layout()
    plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", help="robot IP (default: found from its beacon)")
    ap.add_argument("--no-plot", action="store_true", help="print a status line per second instead of plotting")
    ap.add_argument("--logs", default="telem_logs", help="log folder (default telem_logs/)")
    ap.add_argument("--sonar-max", type=float, default=0.6, metavar="M",
                    help="sonar plot top in metres (default 0.6; the driver reports up to 0.30)")
    args = ap.parse_args()

    log_dir = os.path.join(args.logs, time.strftime("%Y%m%d_%H%M%S"))
    tel = Telemetry(args.robot, log_dir)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
    sock.bind(("", PORT))
    sock.settimeout(0.2)
    print(f"listening on UDP {PORT}, logging to {log_dir}")

    stop = threading.Event()
    th = threading.Thread(target=rx_loop, args=(sock, tel, stop), daemon=True)
    th.start()
    try:
        if args.no_plot:
            os.system("")                          # enables ANSI colours in the Windows console
            while True:
                time.sleep(1.0)
                print("\033[2J\033[H" + tel.summary(), flush=True)
        else:
            run_plot(tel, args.sonar_max)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        th.join(timeout=1.0)
        tel.close()
        sock.close()
        print(f"saved logs in {log_dir}")


if __name__ == "__main__":
    main()
