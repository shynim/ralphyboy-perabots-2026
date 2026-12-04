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
         "frames_sent", "send_fail", "r0", "r1", "r2", "r3"]),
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

    def summary(self):
        with self.lock:
            now = time.monotonic()
            rate = sum(1 for t in self.rate_hist if now - t < 1.0)
            total = self.frames + self.lost
            loss = 100.0 * self.lost / total if total else 0.0
            link = "receiving" if now - self.last_rx < 1.0 else ("waiting for robot" if self.robot is None else "no data")
            lines = [f"link {link} | robot {self.robot or '?'} | {rate} frames/s | lost {self.lost} ({loss:.2f}%) "
                     f"| robot-side dropped {self.robot_dropped}"]
            for src in ("CTRL", "IO", "TELEM"):
                s = self.stats.get(src)
                if s:
                    extra = (f"  rssi {s['rssi_dbm']} dBm  send fail {s['send_fail']}" if src == "TELEM" else "")
                    lines.append(f"{src:5s} exec max {s['max_exec_us']:5d} us  jitter max {s['max_jitter_us']:5d} us  "
                                 f"late {s['late_count']}  stack free {s['stack_free_bytes']}{extra}")
            if self.dir_lat:
                lat = sorted(self.dir_lat)
                lines.append(f"dir handshakes: {len(lat)} recent, median {lat[len(lat)//2]} us, "
                             f"worst {lat[-1]} us (limit 20000), failed {self.dir_fail}")
            if any(st["n"] for st in self.sonar_stats.values()):
                parts = []
                for i, st in self.sonar_stats.items():
                    rng = "  -- " if st["last"] is None else f"{st['last']:.2f}m"
                    iv = sorted(st["iv"])
                    gap = f"{iv[len(iv)//2]/1000:.0f}/{iv[-1]/1000:.0f}ms" if iv else "-"
                    bad = ((f" ne{st['no_echo']}" if st["no_echo"] else "") + (f" STUCK{st['stuck']}" if st["stuck"] else "")
                           + (f" NORESP{st['err']}" if st["err"] else ""))
                    if st["rise"]:
                        bad += f" rise<={max(st['rise'])}us"
                    if st["gap"]:
                        bad += f" pinggap>={min(st['gap'])/1000:.1f}ms"
                    parts.append(f"{SONARS[i]} {rng} gap {gap}{bad}")
                lines.append("sonar: " + " | ".join(parts) + f" | step max {self.sonar_step_max} us")
            if self.health:
                lines.append("devices: " + "  ".join(
                    f"{n} {HEALTH.get(h['state'], h['state'])}" + (f" (err {h['error_count']})" if h["error_count"] else "")
                    for n, h in sorted(self.health.items())))
            return "\n".join(lines)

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

    fig, (ax_w, ax_d, ax_s, ax_t) = plt.subplots(4, 1, figsize=(11, 11),
                                                 gridspec_kw={"height_ratios": [2.5, 2, 2, 1.6]})
    sonar_lines = [ax_s.plot([], [], ".-", ms=3, lw=0.8, label=n)[0] for n in SONARS]
    ax_s.set_ylabel("sonar range (m)", fontsize=8)
    ax_s.set_ylim(0, sonar_max_m)
    ax_s.legend(loc="upper left", fontsize=7, ncol=5)
    ax_s.grid(alpha=0.3)
    fig.canvas.manager.set_window_title("PeraBot telemetry")
    # target_* = whatever the bench commands (speed, or duty in open-loop benches): plotted with duty.
    panels = (
        (ax_w, "measured wheel speed (m/s)", (("meas_left_mps", "C0", "-"), ("meas_right_mps", "C3", "-"))),
        (ax_d, "duty: applied (solid) / target (dashed)", (
            ("duty_left", "C0", "-"), ("target_left_mps", "C0", "--"),
            ("duty_right", "C3", "-"), ("target_right_mps", "C3", "--"))),
    )
    groups = []
    for ax, label, keys in panels:
        lns = {k: ax.plot([], [], label=k, color=c, ls=ls, lw=1.4 if ls == "-" else 1)[0] for k, c, ls in keys}
        ax.set_ylabel(label, fontsize=8)
        ax.legend(loc="upper left", fontsize=7)
        ax.grid(alpha=0.3)
        groups.append((ax, lns))
    ax_d.set_xlabel("robot time (s)")
    lines = {k: ln for _, lns in groups for k, ln in lns.items()}
    ax_t.axis("off")
    text = ax_t.text(0, 1, "", va="top", family="monospace", fontsize=9)

    def update(_):
        with tel.lock:
            pts = list(tel.ctrl)
            msgs = list(tel.texts)
            son = list(tel.sonar)
        if son:
            t_end = son[-1][0]
            for i, ln in enumerate(sonar_lines):
                xs = [p[0] for p in son if p[1] == i]
                ys = [p[2] if p[2] is not None else float("nan") for p in son if p[1] == i]
                ln.set_data(xs, ys)
            ax_s.set_xlim(max(son[0][0], t_end - 10.0), t_end + 0.1)
        if pts:
            t = [p[0] for p in pts]
            for ax, lns in groups:
                for k, ln in lns.items():
                    ln.set_data(t, [p[1][k] for p in pts])
                ax.set_xlim(max(t[0], t[-1] - 10.0), t[-1] + 0.1)
                vals = [p[1][k] for p in pts for k in lns]
                lo, hi = min(vals), max(vals)
                pad = max(0.05, 0.1 * (hi - lo))
                ax.set_ylim(lo - pad, hi + pad)
        text.set_text(tel.summary() + ("\n" + "\n".join(msgs[-3:]) if msgs else ""))
        return list(lines.values()) + sonar_lines + [text]

    _anim = FuncAnimation(fig, update, interval=100, blit=False, cache_frame_data=False)
    plt.tight_layout()
    plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", help="robot IP (default: found from its beacon)")
    ap.add_argument("--no-plot", action="store_true", help="print a status line per second instead of plotting")
    ap.add_argument("--logs", default="telem_logs", help="log folder (default telem_logs/)")
    ap.add_argument("--sonar-max", type=float, default=0.6, metavar="M",
                    help="sonar plot top in metres (default 0.6; the driver reports up to 1.5)")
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
            while True:
                time.sleep(1.0)
                print(tel.summary(), flush=True)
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
