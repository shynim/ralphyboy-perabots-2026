"""LiDAR mount position (x, y) from a 6b-2 spin log (bench apps/l2_lidar_timing): the right position makes the walls
seen from every heading overlap. Turning on the spot, a LiDAR off the pivot travels a small circle, so a wall seen at
0 and 180 deg is 2x the error apart. Score: mean distance from each point to the nearest point taken at a heading
>= 60 deg away. Only x, y are observable this way (yaw and range scale barely change the score: the first block
prints them for information only; trust the "x, y only" result and the CCW / CW agreement).

Usage (from the repo root):  python3 tools/lidar_pose_spin.py <dashboard or telem_rx log folder of the 6b-2 bench>"""
import math
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import lidar_timing as lt  # noqa: E402

folder = sys.argv[1]
data = lt.load(folder, None)
geom_now = lt.read_geometry()
off_s = lt.read_offset_now() * 1e-6
pose = data["pose"]

T, D, R, TAG = [], [], [], []
for tag, (t, d, r) in data["pts"].items():
    keep = (r > 0.15) & (r < 1.5)
    T.append(t[keep]); D.append(d[keep]); R.append(r[keep]); TAG.append(np.full(keep.sum(), tag))
T, D, R, TAG = (np.concatenate(v) for v in (T, D, R, TAG))
head = np.interp(T + off_s, pose[0], pose[3])
w = np.abs(np.interp(T + off_s, pose[0], np.gradient(pose[3], pose[0])))
print(f"{len(T)} points, tags {sorted(set(TAG))}, spin rate median {np.median(w[TAG != 1]):.2f} rad/s, "
      f"heading span {math.degrees(head.max() - head.min()):.0f} deg; pivot drift "
      f"{1000 * math.hypot(np.ptp(pose[1]), np.ptp(pose[2])):.0f} mm")
rng = np.random.default_rng(1)
sel = rng.choice(len(T), size=min(6000, len(T)), replace=False)
T, D, R, head, TAG = T[sel], D[sel], R[sel], head[sel], TAG[sel]


def world(lx, ly, yaw, k):
    g = (lx, ly, yaw, geom_now[3])
    px, py = lt.robot_xy(D, R * k, g)
    wx, wy, ok = lt.to_world((px, py), pose, T + off_s)
    return wx, wy


hb = np.floor(np.mod(head, 2 * math.pi) / math.radians(60)).astype(int)   # 6 heading groups


def cost(lx, ly, yaw, k):
    wx, wy = world(lx, ly, yaw, k)
    P = np.c_[wx, wy]
    out = []
    for b in range(6):
        m = hb == b
        others = ~m & (np.abs(hb - b) % 6 != 1) & (np.abs(hb - b) % 6 != 5)   # >= 60 deg away
        if m.sum() < 50 or others.sum() < 50:
            continue
        d, _ = cKDTree(P[others]).query(P[m])
        out.append(np.minimum(d, 0.05))
    return float(np.mean(np.concatenate(out)))


x0, y0, a0, _ = geom_now
print(f"geometry.h now: x {x0*1000:+.1f} y {y0*1000:+.1f} mm yaw {math.degrees(a0):.2f} deg -> "
      f"cost {cost(x0, y0, a0, 1.0)*1000:.2f} mm")
best = None
for k in (0.98, 1.0, 1.02, 1.03):
    for dx in np.arange(-0.04, 0.0401, 0.005):
        for dy in np.arange(-0.04, 0.0401, 0.005):
            c = cost(x0 + dx, y0 + dy, a0, k)
            if best is None or c < best[0]:
                best = (c, x0 + dx, y0 + dy, a0, k)
# refine around the best
c, bx, by, ba, bk = best
for dx in np.arange(-0.005, 0.0051, 0.001):
    for dy in np.arange(-0.005, 0.0051, 0.001):
        for da in np.radians(np.arange(-1.0, 1.01, 0.25)):
            cc = cost(bx + dx, by + dy, ba + da, bk)
            if cc < best[0]:
                best = (cc, bx + dx, by + dy, ba + da, bk)
c, bx, by, ba, bk = best
print(f"best fit:       x {bx*1000:+.1f} y {by*1000:+.1f} mm yaw {math.degrees(ba):.2f} deg range x{bk:.2f} -> "
      f"cost {c*1000:.2f} mm")
# how sharp is the minimum? cost along y and x through the best point
print("y scan:", " ".join(f"{(by+d)*1000:+.0f}:{cost(bx, by+d, ba, bk)*1000:.2f}" for d in np.arange(-0.03, 0.031, 0.01)))
print("x scan:", " ".join(f"{(bx+d)*1000:+.0f}:{cost(bx+d, by, ba, bk)*1000:.2f}" for d in np.arange(-0.03, 0.031, 0.01)))

print("\n-- x, y only (yaw and range as geometry.h) --")
best = None
for dx in np.arange(-0.02, 0.0201, 0.001):
    for dy in np.arange(-0.03, 0.0101, 0.001):
        c = cost(x0 + dx, y0 + dy, a0, 1.0)
        if best is None or c < best[0]:
            best = (c, x0 + dx, y0 + dy)
c, bx, by = best
print(f"best: x {bx*1000:+.1f} y {by*1000:+.1f} mm -> cost {c*1000:.2f} mm (now {cost(x0, y0, a0, 1.0)*1000:.2f})")
print("y scan:", " ".join(f"{(by+d)*1000:+.0f}:{cost(bx, by+d, a0, 1.0)*1000:.2f}" for d in np.arange(-0.012, 0.0121, 0.004)))
# per spin direction (CCW tag 2 vs CW tag 3) to see if they agree
for tg, nm in ((2, "CCW"), (3, "CW")):
    m0 = TAG == tg
    sv = (T, D, R, head, hb)
    T2, D2, R2, H2, B2 = (v[m0 | (TAG == 1) | (TAG == 4)] for v in sv)
    TT, DD, RR, HH, BB = T, D, R, head, hb
    T, D, R, head, hb = T2, D2, R2, H2, B2
    bb = min(((cost(x0 + dx, y0 + dy, a0, 1.0), x0 + dx, y0 + dy) for dx in np.arange(-0.02, 0.0201, 0.002)
              for dy in np.arange(-0.03, 0.0101, 0.002)))
    print(f"{nm} only: x {bb[1]*1000:+.1f} y {bb[2]*1000:+.1f} mm")
    T, D, R, head, hb = TT, DD, RR, HH, BB
