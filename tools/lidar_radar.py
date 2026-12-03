"""Live radar view for the L1 LiDAR bench firmware.

    pip install pyserial matplotlib
    python tools/lidar_radar.py --port COM14

Close the ESP-IDF serial monitor first: only one program can open the port.
"""
import argparse
import math
import statistics
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


class Radar:
    def __init__(self):
        self.points = {}                  # degree 0..359 -> (range_m, flags, time)
        self.history = deque(maxlen=60)   # (good, bad) per stats line, about 60 s
        self.status = "waiting for data..."
        self.buf = b""

    def feed(self, data):
        self.buf += data
        *lines, self.buf = self.buf.split(b"\n")
        self.buf = self.buf[-200:]
        for raw in lines:
            self.line(raw.decode("ascii", "ignore").strip())

    def line(self, text):
        f = text.split(",")
        try:
            if f[0] == "P" and len(f) == 4:
                deg, mm, flags = int(f[1]), int(f[2]), int(f[3])
                if -180 <= deg <= 180:
                    # one slot per degree: a new reading replaces the old one
                    self.points[deg % 360] = (mm / 1000.0, flags, time.monotonic())
            elif f[0] == "S" and len(f) == 8:
                good, bad = int(f[1]), int(f[2])
                secs, rpm, duty = float(f[3]), float(f[4]), float(f[5])
                self.history.append((good, bad))
                g = sum(h[0] for h in self.history)
                b = sum(h[1] for h in self.history)
                pct = 100.0 * g / (g + b) if g + b else 0.0
                health = int(f[6])
                self.status = (f"good {pct:.2f}% (last {len(self.history)} s)   "
                               f"{good / secs:.0f} pkt/s   bad {bad}/s\n"
                               f"rpm {rpm:.1f}   duty {duty:.0f}%   health {health}   "
                               f"stack free {int(f[7])} B")
                print(self.status.replace("\n", "   "))
            elif text:
                print(text)               # boot and error messages
        except (ValueError, ZeroDivisionError):
            pass                          # a damaged line

    def fresh(self, max_age):
        now = time.monotonic()
        return {d: p for d, p in self.points.items() if now - p[2] <= max_age and p[1] & 1}

    @staticmethod
    def bearing(points, centre):
        near = [points[d % 360][0] for d in range(centre - 3, centre + 4) if d % 360 in points]
        return f"{statistics.median(near):.3f} m" if near else "--"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="serial port of the UART USB connector, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--max-range", type=float, default=2.5, help="plot radius in metres")
    ap.add_argument("--max-age", type=float, default=0.5, help="seconds before a point disappears")
    ap.add_argument("--hide-weak", action="store_true")
    ap.add_argument("--log", help="also save the raw serial stream to this file")
    ap.add_argument("--replay", help="plot a saved log instead of reading a port")
    ap.add_argument("--save", help="with --replay: write a PNG and exit")
    args = ap.parse_args()
    if not args.port and not args.replay:
        ap.error("give --port or --replay")

    radar = Radar()
    ser = log = None
    if args.replay:
        with open(args.replay, "rb") as fh:
            radar.feed(fh.read())
        args.max_age = float("inf")
    else:
        import serial
        ser = serial.Serial()
        ser.port, ser.baudrate, ser.timeout = args.port, args.baud, 0
        ser.dtr = ser.rts = False         # do not hold the board in reset
        ser.open()
        ser.reset_input_buffer()
        log = open(args.log, "wb") if args.log else None

    fig = plt.figure(figsize=(8, 9))
    ax = fig.add_subplot(111, projection="polar")
    fig.subplots_adjust(top=0.80, bottom=0.08)
    ax.set_theta_zero_location("N")       # robot front at the top
    ax.set_theta_direction(1)             # positive angle = robot's left
    ax.set_ylim(0, args.max_range)
    ax.set_thetagrids([0, 90, 180, 270], ["FRONT", "LEFT", "BACK", "RIGHT"])
    ax.fill_between([math.radians(d) for d in range(361)], 0, 0.15, color="0.85")  # blind zone
    strong = ax.scatter([], [], s=10, c="tab:blue", label="valid")
    weak = ax.scatter([], [], s=10, c="tab:orange", label="weak signal")
    ax.legend(loc="lower left", bbox_to_anchor=(-0.1, -0.08))
    title = fig.suptitle("", fontsize=10, y=0.97)

    def update(_=None):
        if ser:
            data = ser.read(ser.in_waiting or 1)
            if log:
                log.write(data)
            radar.feed(data)
        pts = radar.fresh(args.max_age)
        for artist, is_weak in ((strong, False), (weak, True)):
            sel = [(math.radians(d), p[0]) for d, p in pts.items()
                   if bool(p[1] & 2) == is_weak and not (is_weak and args.hide_weak)]
            artist.set_offsets(sel if sel else [(0.0, -1.0)])
        title.set_text(f"{radar.status}\npoints {len(pts)}/360\n"
                       f"front {radar.bearing(pts, 0)}   left {radar.bearing(pts, 90)}   "
                       f"back {radar.bearing(pts, 180)}   right {radar.bearing(pts, 270)}")

    if args.save:
        update()
        fig.savefig(args.save, dpi=110)
        return
    anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
    try:
        plt.show()
    finally:
        if ser:
            ser.close()
        if log:
            log.close()


if __name__ == "__main__":
    main()
