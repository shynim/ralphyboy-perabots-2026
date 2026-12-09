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
| `ctrl/ctrl_servo.cpp` | **Not reachable** (7 Dec: only tasks 1-3 on button 2; call `servo_start()` from `task_select` to bring it back). Was task 4, **arm servo setup** (the only code that pulses the servos): both centred at 1500 us to fit the horns, then hold button 2 and set 5 positions (grip retracted, gripped; lift down, neutral, up): button 1 tap = -30 us, button 2 tap = +30 us, hold button 2 = save. Values are printed as TELEM text; a last hold ends it (pulses off). LED magenta. |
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
  A 90 deg turn answer = a corner arc (radius 9 cm, tangent to both centrelines; the corner cell is booked where
  the arc starts) instead of stop + turn + go. A "look" answer to that early ask (an edge of the cell still unknown: every
  look in 20261209_105232 came right after an arc, LiDAR votes are off while turning > 0.3 rad/s) = ask again with
  each new maze view down to 3 cm before the centre (`k_maze_reask_min_m`, 9 Dec, not robot-run yet). Task 2 limits (`use_maze_limits`, off again at the end / halt):
  0.25 m/s, turns 1.5 rad/s (arcs ~0.13 m/s; 2 rad/s entered at 0.24 and swung, run 20261207_202019), corners
  followed up to 100 deg, 0.5 m/s^2 sideways, a turn ends within 1.5 deg (0.5 made it creep back and forth).
  Host sim of the arc (ideal motors): <= 13 mm off the line, axle >= 115 mm from the inner post (body <= 94 mm).
  Front sonar (9 Dec): echoes give open votes only to the edges ahead in the robot's row with their face >= 6 cm
  before the echo (not above 0.58 m); replays of 11 runs: 0 votes on a real wall. Evidence: LiDAR hits on the face or end of a measured perpendicular wall (+- 3 cm) are not wall votes for an edge
  meeting it (near the blind zone, wall-end hits land ~3 cm off and flipped an open doorway to unknown: a needless
  look, then a forced wall, and dead end (2,4) was missed in 202019; replays of 3 runs now 0 such flips).
  Host: `host_test/test_maze_explore.cpp [n] [n|w|o]` (narrow / 360 deg sight / whole maze known = the lower bound):
  1000 mazes 50.7 / 49.5 / 46.6 cells driven incl. the drive out (greedy nearest-first was 63.9 / 59.5).
- **Pose fixes while driving straight:** every new L / R / F echo is compared with the distance to the known wall it
  should hear (that segment's measured position ± half the wall thickness; F looks up to 2 open cells ahead). The
  leg's target is the cell centre between its real walls (one wall: half a cell from it). Within 4 cm: 30 % of the
  difference, ≤ 4 mm a ping. L + R together = keep both at their expected values (the user's "keep L and R equal").
  Front-wall guard (9 Dec, not robot-run): a leg ending at a cell with a measured wall ahead; an F echo (2 agreeing,
  on the edge's middle, last 30 cm) over 1.5 cm nearer than the pose says pulls the leg's end back by that (≤ 6 cm,
  never further on): `front guard c,r: end -N mm`. For touches after long straights (pose long beyond the fix's gate).
- Each arrival prints `cell c,r H lat L fwd F nN` (last side residual, + = the robot was left of its pose; last front
  residual; fixes in the leg). Button 1 tap = report (edge counts, the measured pitch, line positions and hits, an
  ASCII maze: `--`/`|` wall, blank open, `?` unknown, `()` the robot). Hold button 2 = end.

**Calibration 1 = colour** (`ctrl/ctrl_calib.cpp`, LED cyan): idle, button 1 taps cycle the calibrations (LED index 1 = calibrations only: the pick cyan colour / magenta line, their status colours and ok / refused blinks; index 0 = tasks only; index 1 off once a task is tapped), hold button 1
enters. Inside: button 2 tap = next mode, button 1 tap = go, hold button 2 = end. Mode 1 (on entry) *colour trace*: LED
index 2 off R off G off B off W, `col ...` / `cr ...` lines.
Mode 2 *colour calibration* (index 1 = the surface to take: white floor, blue, green, red marker): tap 1 = 3 reads
(keep still), `cal ...` lines, saved to NVS at once (TELEM; loaded at boot), then the next surface; with all 4
`sep FB 10 FG ...` every pair in % + `colour sep ok` / `LOW` (< 8). Mode 3 *colour test*: reads one after another,
index 1 = result (white floor, blue, green, red, magenta unknown), `T <tile> <d floor> <d blue> <d green> <d red>
m<margin> off/r/g/b` (distances in % of the brightest signature).
A read (`drivers/colour`, SENSOR_IO, 0.73 s): off (`colour_off_settle_us` 300 ms: the LDR falls slowly), R, G, B
(`colour_settle_us` 90 ms; trace 9 Dec: rises to 98 % in 30-90 ms, falls in ~240 ms), each then `colour_avg_us` averaged;
`perception/tiles` = nearest signature (LED response lit - off, 0.95-1.05x scale), unknown beyond 7 %. Most of the
response is LED light reaching the LDR directly (~2500 counts on any surface), so surfaces are only 10-28 % apart (9 Dec
home calibration; reads repeat within ~1 %). In the maze a dead end is read until one read is clear (margin >= 8 %) or
two agree (margin >= 4 %; 3 reads, 4 s at most): `t c,r#n ...`, then
`read c,r: blue|green|red|none|unknown`; blue / green go into the clues and record 48 (tile 1 / 2).
SENSOR_IO owns the LED chain (TELEM picks LEDs 0/1 in `s_led_px`).

**Calibration 2 = line sensor** (QTR-8RC, 9 Dec; raw reads + position worked on the robot, the sweep-only flow not
yet run): button 1 tap twice (index 1 magenta), hold button 1 = the sweep starts at once (index 1 amber, emitters on):
move every channel over the line and the floor; tap 1 or 10 s = stop: `mn` / `mx`, saved to NVS "line_cal" (loaded at
boot) if every range >= `qtr_min_range_us`, else `line calib: weak ch ...` (not saved); then idle, emitters off. Hold 2
= abort. SENSOR_IO reads while `s_line_mode` != 0 (`drivers/line`: arm 8 GPIO fall-edge IRQs, charge all pins 10 us
with one register write, release, after 2.5 ms each channel = fall - release, no fall = 2500; a read every 5 ms).
Emitters = MCP23017 A6 (LEDON, off from boot). Position: `perception/line_position` (as `readLineBlack()`): 0..7000,
channel 1 = 0 = the robot's RIGHT; `line_offset_m` + = left; lost = the end it was last seen.

**Setup.** At power-on nothing runs. On button 2 (B7), a tap picks the task (1 → 2 → 3; LED index 0 blinks red / green / blue); button 1 (B6) taps cycle the calibrations (index 1: cyan colour, magenta line). A 1 s hold on button 2 starts the task, on button 1 enters the calibration. For task 1, the LiDAR spins up and the run starts once its rpm is in band.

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

## Trial 1 status notes (moved from CLAUDE.md 9 Dec)
- Power-on: nothing runs (LiDAR motor off via `set_motor_enabled(false)`, sonars silent, LEDs off). Button 2 tap (< 0.6 s) cycles task 1 -> 2 -> 3, LED index 0 blinks red / green / blue; hold 1 s = confirm (double white blink, 3 red = refused). Task 1: LiDAR on, the run starts when rpm is in band (>= 1.5 s, gives up after 10 s); tasks 2/3 only confirm (not written). Done / halted -> LiDAR + sonars off. During a run index 0 shows the phase colour. Button 1: tap = next calibration, hold 1 s = enter it; both buttons held 3 s while idle = boot the other OTA slot. **Works on the robot (6 Dec, f1286dc).** 9 Dec: index 1 = calibrations only.
- **Trial 1 v2 (6 Dec, best so far; start fix works on the robot, margin / explore / probe changes not yet run):** robot placed centred in START facing +y.
  2 s rest -> exit arc (6 cm, 60 deg right arc r 0.30, 4 cm; no spin inside START: walls are in the LiDAR blind zone)
  -> fix spin collecting LiDAR points (guess frame) -> PLAN `fit_start_walls` on the left + bottom walls' face-on
  stretches (plausible x 0.15-0.6, y 0.2-0.8; 2 tries, else go on from the guess) -> estimator reset, map epoch++,
  new empty map (spin points = wall fix only) -> plan -> drive -> door, as before. F echo < 8 cm, FL/FR < 6 cm (`k_probe_m_by`) = probe: stop
  + scan +-50 deg (a placed sonar point is an obstacle at once; no-go marks go where the sonar heard the echo; a
  guard stop during a probe sweep marks the echo too). No cube completion: map copy + no-go stamps -> inflate 7 cm (2.5 cm cells: 7 = 6 cm, 8 = 9 cm; 5 cm < half width) -> A* (unknown +5 % only: explore) -> `smooth_path`.
  Dashboard (fw-sync): red mapped points, grey far points, cyan placed sonar, yellow no-cross outline, path.
- Never stop: failures -> phase recover (stand, `plan_escape`, legs, replan); probe stops leave a no-go disc; a failed plan retries at once with turn room 95 then 90 mm (margin stays 7 cm); at each level a corner too tight to turn at is blocked and A* searches again, up to 6 times (`too tight at x,y: other way`, 9 Dec); no-go marks are kept for the whole run (12), never dropped to find a path; path > 45 deg off the nose -> aim phase; 2 failed plans -> scan +-45 deg, 3+ -> 360. Only ABORT, dir fault or no LiDAR points halt. Speeds: path 0.12 m/s, turns 0.6 rad/s, front sonars slow it below 0.35 m (rate limited, no stutter).
- Phases (telemetry numbers): waiting 0 rest 1 localise 2 locating 3 map 4 exit 5 look 6 spin 7 plan 8 drive 9 door 10 settle 11 done 12 halted 13 recover 14 aim 15 scan 16 servo 17. Button 2 selects tasks 1-3 only; the arm servo setup (MG90S on 5 V, `ctrl/ctrl_servo.cpp`, was task 4) is kept in the code but not reachable (`k_task_count` 3, no path calls it); lift up blocks the LiDAR, so rest at neutral; positions measured 7 Dec: `tuning.h` `servo_*_us`; no arm driver yet. Sensor calibrations A/B were removed from the firmware 7 Dec (in git up to 4f5e46c; `tools/*_trust.py` kept).
- Last v2 floor run 20261207_140213: goal reached (end 2.6 mm), 113 s, 7 replans, 1 recovery. Task 1 TODO: faster A* (replans
  up to 0.77 s), less sonar slow-down (0.052 m/s mean), faster start spin, longer LiDAR range, sturdier sonar driving.
- Last v1 floor run 20261206_100150: goal reached (end -0.3, -1.2 mm), 7 replans, 1 recovery.
- Internal RAM is tight in the debug build: from the LED build (6 Dec 14:19) CTRL, created last, silently failed to
  start (no CTRL loop stats in the logs = this). Now CTRL is created second, every create is checked (TELEM text
  "boot: tasks ok, iram N free" ~3 s after boot; a missing task = fast red blink on index 0), PERCEPT + PLAN stacks
  are in PSRAM (`xTaskCreatePinnedToCoreWithCaps`). Fix confirmed on the robot 6 Dec (f1286dc).
- Memory: map buffers in PSRAM (heap_caps_malloc in app_main); debug build DIRAM ~19.6 KB free, normal ~71 KB. A* came_from is int16.
- Arena walls: black, 10 cm high (user, 7 Dec; LiDAR plane 7.8 cm, seen face-on only like the cubes). OPEN: sonar beam model / far-echo phantoms next to walls; endless recover if the goal is unreachable (by design); the start look-around is still a 360.
