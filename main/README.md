# main/: Trial 1 bench firmware

## Module map

All code is in `namespace perabot::app`. Each file includes only `common/app.h`.

| File | What it holds |
|---|---|
| `app_main.cpp` | Boot. OTA starts first. Then PSRAM buffers, `init_hardware`, and task creation (SENSOR_IO first, CTRL second, PERCEPT and PLAN on PSRAM stacks). |
| `common/app.h` | Shared surface: `bench_phase`, `led_event`, message structs (`plan_msg loc_result exit_msg escape_msg nogo_msg sonar_ping`), every cross-task object as `extern` (mailboxes, atomics, telem channels, PSRAM pointers), helpers, `loop_window`, task entry points. |
| `common/app_config.h` | The bench's `k_` constants: periods, sequence timing, speeds, field and grid, sonar safety, recovery. Robot-wide values stay in `components/config`. |
| `common/shared.cpp` | Definitions for app.h, plus the helpers `sonar_m`, `fmt_tenths`, `push_health`, `post_led_event`. |
| `common/board.cpp` | HAL and driver objects, `init_hardware`. |
| `ctrl/ctrl.h` | `ctrl_loop` class: CTRL state (members) and the order of the loop stages. |
| `ctrl/ctrl_task.cpp` | The 5 ms loop: sense, abort, sequence, plans, primitive, sonar watch, wheels and motors, next step, telemetry. Also gains and primitive config. |
| `ctrl/ctrl_servo.cpp` | **Not reachable** (7 Dec: only tasks 1-3 on button 2; `k_task_count` = 4 brings it back). Was task 4, **arm servo setup** (the only code that pulses the servos): both centred at 1500 us to fit the horns, then hold button 2 and set 5 positions (grip retracted, gripped; lift down, neutral, up): button 1 tap = -30 us, button 2 tap = +30 us, hold button 2 = save. Values are printed as TELEM text; a last hold ends it (pulses off). LED magenta. |
| `ctrl/ctrl_trial1.cpp` | **Trial 1 logic**: task select (button 2), start of a run, phases, taking plans, recovery, the next move when one finishes, the robot's track. |
| `io/sensor_io_task.cpp` | I2C owner: direction handshake, STBY, sonars → filter → PERCEPT / CTRL / START fix, buttons. |
| `io/imu_task.cpp`, `io/lidar_task.cpp` | Sensor tasks. The LiDAR motor runs only while `s_lidar_on` is set. |
| `percept/percept_task.cpp` | `map_builder` (0.5 m), the start spin's points, `sonar_placer`, snapshots to PLAN, map / point records. |
| `plan/plan_internal.h` | PLAN-only state and functions, shared by the three plan files. |
| `plan/plan_map.cpp` | Planning map (sure cells + no-go marks), turn clearance, `find_escape`, plan / marks / map records (layer 2 = no-cross area). |
| `plan/plan_localise.cpp` | START fix (v2): `wall_fix` on the start spin's LiDAR points, moves them into the trial frame. |
| `plan/plan_task.cpp` | `make_plan` (complete → no-go → inflate → A* → smooth, then relax), replan when blocked, look and escape answers. |
| `telem/telem_task.cpp`, `telem/leds.*` | Channels to WiFi and UART, LEDs, boot report, OTA confirm. |

Where to change what:
- **Trial 1 behaviour:** `ctrl/ctrl_trial1.cpp`.
- **Planning and margins:** `plan/`.
- **Mapping:** `percept/` and `components/perception`.
- **Numbers:** `common/app_config.h`, or `components/config` for robot-wide values.
- **A new cross-task value:** declare it in `app.h` and define it in `shared.cpp`.

## Trial 1 sequence, v2 (6 Dec: rebuilt on calibrations A and B; CTRL phases, telemetry numbers in `bench_phase`)

**Task 2 = Trial 2, steps 3-5: maze lock, cell moves, explorer** (`ctrl/ctrl_trial2.cpp`, `percept/percept_maze.cpp`, LED
green). Place the robot on the red entry marker facing +x into the maze. The pose is set there. The LiDAR and sonars
turn on.
- **Lock:** PERCEPT collects 1.5 s of LiDAR points (≤ 0.8 m, inside the maze area) and runs `fit_maze_grid`. It takes
  up to 3 tries, else it uses the nominal grid. CTRL turns the heading by the lock's rotation.
- **Evidence:** `maze_evidence` votes on every edge from all LiDAR beams (not while turning) and the L / R sonars.
  Every wall segment has its own measured position (a hand-built maze is not regular: home maze ~25.8 x 25.6 cm,
  segments of one line up to 5 cm apart); the cell grid is a robust fit to them. Only trusted states: a wall needs a
  close hit, open needs beams through the whole band where the wall could be. Debug a run offline:
  `tools/maze_beams.py <dashboard log dir> > beams.txt`, then `host_test/replay_maze.cpp` (checks against Figure 1).
  PERCEPT sends CTRL a `maze_view` (lines + edges) every 100 ms and the dashboard the cells every second (record 48:
  walls yellow, visited cells green, Map tab "robot map").
- **Button 2 tap = go / stop.** Step 5 explorer (`planning/explorer`, run on PLAN: `plan/plan_maze.cpp`; CTRL asks
  at each cell centre and stands until the answer). It plans the whole rest of the run as one tour and replans at
  every cell: stops = unread dead ends (at the neighbour, facing in), cells that could still be dead ends (also those
  not reachable yet, planned through unknown edges as if open, so a region is finished before it is left), and
  unknown edges that decide the shortest path; cost = cells + 0.3 per 90 deg turn (Dijkstra over cell x heading);
  the tour ends at the exit. Order: exact (Held-Karp) up to 11 stops, else a heuristic tour per possible first stop;
  the stop chosen last time is kept unless another plan saves > 0.8 cell (no back and forth). PLAN logs each answer:
  `tour S st R rd C c ex|heu m|l|r|d Tms`. Steps: *move* one cell (only through edges known open), *look* (turn so a
  side sonar faces an unknown edge on its own cell; still unknown after 2 s = a wall, `maze: edge c,r S unknown:
  wall`), *read* (drive in until the colour sensor is over the centre, dwell 0.6 s, reverse out; `read c,r`, `back
  at c,r`), *done*: `clues: blue B green G right R left L` + `clues: path N cells`, saved to NVS by TELEM (`clues:
  saved to NVS`), record 48 marks dead ends (tile 3 = not read) and the path (flag b2); then the explorer's route to
  the exit cell and out (30 cm past its centre): `maze: out, N cells, T s`. Colours are not read yet (no papers):
  blue/green = 0. Stop inside a dead end: go = back out first. Stops after 90 cells.
  Straight runs (no stop per cell): 10 cm before the leg's last centre CTRL asks PLAN about that cell; "straight on"
  (a move or the exit route in the same direction, or out of the exit) adds the next cell to the path being followed
  (`update_path`, the timeout restarts). Cells passed print their `cell ...` line as the robot passes the centre.
  Host: `host_test/test_maze_explore.cpp [n] [n|w|o]` (narrow / 360 deg sight / whole maze known = the lower bound):
  1000 mazes 50.7 / 49.5 / 46.6 cells driven incl. the drive out (greedy nearest-first was 63.9 / 59.5).
- **Pose fixes while driving straight:** every new L / R / F echo is compared with the distance to the known wall it
  should hear (that segment's measured position ± half the wall thickness; F looks up to 2 open cells ahead). The
  leg's target is the cell centre between its real walls (one wall: half a cell from it). Within 4 cm: 30 % of the
  difference, ≤ 4 mm a ping. L + R together = keep both at their expected values (the user's "keep L and R equal").
- Each arrival prints `cell c,r H lat L fwd F nN` (last side residual, + = the robot was left of its pose; last front
  residual; fixes in the leg). Button 1 tap = report (edge counts, the measured pitch, line positions and hits, an
  ASCII maze: `--`/`|` wall, blank open, `?` unknown, `()` the robot). Hold button 2 = end.

**Task 4 = calibration bench** (`ctrl/ctrl_calib.cpp`, LED cyan): button 2 tap = next mode, button 1 tap = go, hold
button 2 = end. Mode 0 *maze look* (Trial 2 step 2): LiDAR + sonars on, robot still, every LiDAR point up to 3 m on the
dashboard, button 1 = 3 s report (`son ...` each sonar vs the corridor placement, `lid ...` LiDAR ahead / left / behind /
right). Mode 1 *colour trace* (step 1a, parked): LED index 2 off R off G off B off W, `col ...` / `cr ...` lines.
SENSOR_IO owns the LED chain (TELEM picks LEDs 0/1 in `s_led_px`).

**Setup.** At power-on nothing runs. On button 2 (B7), a tap picks the task (1 → 2 → 3; LED index 0 blinks red / green / blue) and a 1 s hold confirms it. For task 1, the LiDAR spins up and the run starts once its rpm is in band.

**Placing the robot:** centred in START (or slightly right), facing straight along the field (+y). That is the guess pose until the fix.

**What counts as an obstacle (the map):**
- **LiDAR:** valid returns within **0.5 m** (`map_max_range_m`). It never invents points, but it sees black faces only face-on, so a missing cube is normal. Further points are shown only (grey, tag 251).
- **Sonars (`perception::sonar_placer`):** echoes up to **0.15 m** only (`sonar_map_max_m`). An echo is the perpendicular distance to a face within ±42° of the axis, so one echo says nothing about where. A point is placed only when pings from **different headings** (taken while turning) agree on one flat face or one corner. Each ping uses the pose at its own time.
- **No cube completion.** Cells are inflated by 7 cm; the outline of that area is the no-cross line (record 47 layer 2).

**Phases:**
- **rest:** 2 s, hands off. Mapping runs in the guess frame.
- **exit:** follows a fixed arc out of START (6 cm straight, 60° right turn of radius 30 cm, 4 cm on). No turn on the spot near the start walls. A front echo under 12 cm cuts it short.
- **spin (start):** one slow turn at about (0.30, 0.46). PERCEPT keeps the LiDAR points within 0.5 m.
- **locating:** PLAN's `wall_fix` finds the left and bottom walls' face-on stretches and corrects x, y and heading. A new, empty map starts in the trial frame: the spin's points are used for the fix only, never as obstacles. No fix: one more spin, then it goes on from the guess.
- **map:** 1 s still. **plan:** inflate 7 cm → A* to (1.10, 2.22) → `smooth_path`.
- **aim / drive:** as before. Front echoes slow it below 0.35 m. A confirmed F / FL / FR echo under **12 cm** → **probe**: stop, turn ±50° (scan phase, so the sonars can place it), replan. The same spot probed twice leaves a no-go mark.
- **recover / door / settle / done:** as before (`plan_escape`, back up along the track, wiggle; turn to +x, through the door).


**Trial 1 frame:** origin at the START square's outer corner. x runs across the field (the door is in the x = 1.22 wall); y runs along it (2.44 m).
