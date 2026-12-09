#!/usr/bin/env python3
"""Turn a Trial 2 dashboard log into a beam file for host_test/replay_maze.cpp.

LiDAR points (points.csv, tag 0 <= 0.8 m and 251 further, map frame) get their beam origin from the newest CTRL
pose (path.csv) at the record's time, plus the LiDAR offset (geometry::lidar_pose x 7 mm). Side sonar samples
(sonar.csv, L = 3, R = 4) get the sensor pose the same way; front (F = 0) echoes too, as F lines. The maze lock (text.csv "lock rot ... x0 X y0 Y") gives
the start grid; points before it are left out.
Output lines:  G x0 y0 pitch | B t ox oy hx hy | S t sx sy axis range echo | F t sx sy axis range
Usage: maze_beams.py <log dir> > beams.txt
"""
import bisect, csv, math, re, sys

LIDAR_X = 0.007
SONARS = {0: (0.095, 0.0, 0.0), 3: (0.056, 0.050, math.pi / 2), 4: (0.056, -0.050, -math.pi / 2)}
BIAS = 0.010

d = sys.argv[1]
lock_t, grid = None, None
for row in csv.DictReader(open(f'{d}/text.csv')):
    m = re.match(r'lock rot ([-+.\d]+) deg x0 (-?\d+) y0 (-?\d+)', row['text'])
    if m:
        lock_t = int(row['t_us'])
        grid = (int(m.group(2)) / 1000, int(m.group(3)) / 1000)
if grid is None:
    sys.exit('no lock in text.csv')
pt, pp = [], []
for row in csv.DictReader(open(f'{d}/path.csv')):
    pt.append(int(row['t_us']))
    pp.append((float(row['x_m']), float(row['y_m']), float(row['yaw_rad'])))

def pose_at(t):
    i = bisect.bisect_right(pt, t) - 1
    return pp[i] if i >= 0 else None

out = [f'G {grid[0]} {grid[1]} 0.25']
start = lock_t + 300000  # CTRL applies the lock a tick later; give it time
for row in csv.DictReader(open(f'{d}/points.csv')):
    t = int(row['t_us'])
    if t < start or row['tag'] not in ('0', '251'):
        continue
    p = pose_at(t)
    if p is None:
        continue
    ox, oy = p[0] + LIDAR_X * math.cos(p[2]), p[1] + LIDAR_X * math.sin(p[2])
    for i in range(int(row['count'])):
        out.append(f"B {t} {ox:.4f} {oy:.4f} {int(row[f'x{i}']) / 1000:.4f} {int(row[f'y{i}']) / 1000:.4f}")
for row in csv.DictReader(open(f'{d}/sonar.csv')):
    sid = int(row['sensor_id'])
    t = int(row['t_us'])
    if sid not in SONARS or t < start or row['status'] != '0':
        continue
    p = pose_at(t)
    if p is None:
        continue
    sx0, sy0, syaw = SONARS[sid]
    c, s = math.cos(p[2]), math.sin(p[2])
    echo = row['no_echo'] == '0'
    rng = float(row['range_m']) + BIAS if echo else 0.0
    if sid == 0:
        if echo:
            out.append(f"F {t} {p[0] + c * sx0 - s * sy0:.4f} {p[1] + s * sx0 + c * sy0:.4f} {p[2] + syaw:.4f} {rng:.4f}")
        continue
    out.append(f"S {t} {p[0] + c * sx0 - s * sy0:.4f} {p[1] + s * sx0 + c * sy0:.4f} {p[2] + syaw:.4f} {rng:.4f} "
               f"{1 if echo else 0}")
out[1:] = sorted(out[1:], key=lambda l: int(l.split()[1]))
print('\n'.join(out))
