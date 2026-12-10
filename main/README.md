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
| `ctrl/ctrl_trial3.cpp` | **Task 3** (Trial 3), step 1 = the line bench (9 Dec): see "Task 3" below. |
| `ctrl/ctrl_servo.cpp` | **Calibration 3 = arm** (`ctrl/ctrl_servo.cpp`, 9 Dec; index 1 yellow): button 1 taps until yellow, hold button 1.
Positions from NVS "arm_cal" (magic ARM2, loaded at boot), else `tuning.h` `servo_*_us` = all 1500 (reset 9 Dec: the
grip stopped following commands after pushing on its stop at 1380; the ARM1 blob is ignored). **Force:** the servos
get pulses only in set and test (both held: a soft lift drops the arm onto the jaws); everywhere else soft (no
pulses), enforced every CTRL tick (`arm_servo_tick`), tasks included. **Motion:** every move glides at
`k_servo_slew_us_per_s` (400 us/s) from the last pulse sent; a servo not driven since boot goes straight to its first
target. On entry *choose* (both soft): tap 2 = set / test (index 1 yellow / green), tap 1 = start it. *Set*: the 5
positions in turn (grip retracted, gripped; lift down, neutral, up), that servo moves there (lift holds neutral while
the grip is set, grip holds retracted while the lift is set); tap 1 = -30 us, tap 2 = +30 us (600-2400 us), hold 1 =
keep (saved to NVS at once), next; after the 5th the values are printed, back to choose (test picked). Set end
positions just short of the mechanical stop (a servo on its stop hums and heats). *Test* (from rest: lift neutral,
grip retracted): tap 1 = the next position, tap 2 = pick-and-place (rest, down, grip, up, down, open, rest; each move
done + 0.4 s), hold 1 = back to choose. Hold 2 = end. No arm driver yet.

**Setup.** At power-on nothing runs. On button 2 (B7), a tap picks the task (1 → 2 → 3; LED index 0 blinks red / green / blue); button 1 (B6) taps cycle the calibrations (index 1: cyan colour, magenta line, yellow arm). A 1 s hold on button 2 starts the task, on button 1 enters the calibration. For task 1, the LiDAR spins up and the run starts once its rpm is in band.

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

## Drive calibration from the dashboard (10 Dec, not yet run on the robot)
Wheel diameters L / R, track, wheel_pi ks kv ka kp ki are no longer fixed at build time: `common/drive_cal.*` holds them
(defaults = geometry.h / tuning.h). TELEM loads NVS blob `drive_cal` at boot (both builds) and answers the dashboard's
param commands (ids 240-247, PBTC via `EspUdpLink::take_command`); CTRL applies a new set only while idle
(`ctrl_drive.cpp drive_tick`: encoders, wheel_pi, primitives, estimator). `ctrl_drive.cpp` also runs the old benches
as phase `drive_bench` (29) on request: 1 motor ID (16 open-loop steps, record 8), 2 odometry (2 spins x4, 1 m fwd,
1 m back with Next stops, record 10). Stops on dashboard ABORT, the ABORT button, no dashboard ~4 s, a motor fault.
Robot-Dashboard Calibrate tab: Start -> moves -> bridge runs tools/motor_fit.py / calib_fit.py (`--json`) on the bench's
rows -> Apply (RAM) -> Save (NVS). Order: odometry first (Km is in m/s). motor_fit's kp = 0.25 x Kd at Td = Tm.

## Task 3 (Trial 3, the Nine-Point Board)

**Rulebook** (pp. 4, 13-14, figures 1/4/8): board 92 across x 122 deep, cells 30 x 40 (from the entrance), pieces at
cell centres; lines 2 cm. Numbering seen from the entrance, near row first: `6 1 8 / 7 5 3 / 2 9 4` (checked on
figure 1). Blue tiles = cylinder 1, green = cube 1, right turns = cylinder 2, left = cube 2; side = more tiles; win =
15 - our two. Drive on the lines; leave one only for short straight moves into the target cell / onto a collection
piece (collisions with pieces cost marks, "accurate navigation along the grid lines" earns them).

**Run** (task 3; needs calibrations 2 + 3). Start on the line before the collection crossing, heading toward the
board. Hold 2 = start (prints `board: blue side, ours 3 5, win 7` and `ops: rRLRSL-tRPtRLRLE`), tap 2 = go / stop,
hold 2 = end (servos go soft: the piece drops). LED index 0 blue. Clues: `k_board_test_clues` (app_config.h, user
9 Dec; Task 2's NVS clues not used yet); `k_green_left` = green square left at the crossing.
`planning/board_solver`: solve + the program (one op per letter: jct letter, `-` dist, `t`+L/R turn, `P` place, `E`
end). Route: pickup branch (lowercase = slow approach + pickup), back to the crossing, board T -> grid line x1 (cols
0-1) / x2 (col 2) [leg = half width, measured], up it [first leg = depth, measured] to the line on the target cell's
far side, its midpoint (half width), face away from the entrance, place (reverse depth/2 - grip depth, lift down,
open, forward, lift up), back to x1 / x2, up to the far edge, the exit T, follow into END (axle 12.5 cm in).
Measured legs print `board: half width N mm` / `depth N mm` (outside 0.5-1.5x the rulebook: default kept).

**Line following** (step 1, works 9 Dec): `follow_line` primitive (pure pursuit to the QTR row, 88 mm ahead (user measured 9 Dec; CAD 73 stopped short of junctions), 0.20 m/s;
heading hold on junction / white reads). `perception::line_events` by topology: **junction** (>= 4 dark incl. an end
channel for >= 6 mm; straight = a line 3 cm past it), **area**, **end**, and **square** (approach / END only: all 8
channels within 0.30 for 3 mm). A junction with more than one way on uses the current op's letter (S drives on;
L R B stop the axle on its centre, IMU turn, line within 15 mm else sweep +20/-40/+20 deg); one way on is taken.
Log `jct N: LSR -> X ##......`. Turns 2.2 rad/s within 1.5 deg (`use_board_limits`; 0.5 deg timed a 180 out, 9 Dec).

**Pickup** (step 2, works 9 Dec): the line into the square stops it (`square at D mm m0.xx`; green reads white,
m0.07), back off 6 cm, turn 180, lift down + open, reverse edge + 6 + 5 cm - `k_pick_grip_depth_m` (80 mm guess) +
1 cm push, grip (fast, 3000 us/s, then 0.6 s hold: a slow grip looked like leaving early), lift UP (user). Arm starts up + closed at task start (the first-drive jump happens standing still); Task 3 moves glide at 1000 us/s. Servos stay powered through Task 3 (user, 9 Dec).

Host tests `test_line_events`, `test_board_solver`. Full run works on the robot (10 Dec). A white stretch on a
normal follow = lost: sweep +-20 deg, same op (a missed corner stopped a run 9 Dec); a branch seen off-centre (3
channels to an end) then white = a corner. Not yet robot-run: those two, and place = snap open, back out, close, lift up.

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
- Phases (telemetry numbers): waiting 0 rest 1 localise 2 locating 3 map 4 exit 5 look 6 spin 7 plan 8 drive 9 door 10 settle 11 done 12 halted 13 recover 14 aim 15 scan 16 servo 17 (unused since 9 Dec). Button 2 selects tasks 1-3 only; the arm setup is calibration 3 (was task 4); lift up blocks the LiDAR, so rest at neutral; positions measured 7 Dec: `tuning.h` `servo_*_us` (defaults; NVS "arm_cal" once calibrated); no arm driver yet. Sensor calibrations A/B were removed from the firmware 7 Dec (in git up to 4f5e46c; `tools/*_trust.py` kept).
- Last v2 floor run 20261207_140213: goal reached (end 2.6 mm), 113 s, 7 replans, 1 recovery. Task 1 TODO: faster A* (replans
  up to 0.77 s), less sonar slow-down (0.052 m/s mean), faster start spin, longer LiDAR range, sturdier sonar driving.
- Last v1 floor run 20261206_100150: goal reached (end -0.3, -1.2 mm), 7 replans, 1 recovery.
- Internal RAM is tight in the debug build: from the LED build (6 Dec 14:19) CTRL, created last, silently failed to
  start (no CTRL loop stats in the logs = this). Now CTRL is created second, every create is checked (TELEM text
  "boot: tasks ok, iram N free" ~3 s after boot; a missing task = fast red blink on index 0), PERCEPT + PLAN stacks
  are in PSRAM (`xTaskCreatePinnedToCoreWithCaps`). Fix confirmed on the robot 6 Dec (f1286dc).
- Memory: map buffers in PSRAM (heap_caps_malloc in app_main); debug build DIRAM ~19.6 KB free, normal ~71 KB. A* came_from is int16.
- Arena walls: black, 10 cm high (user, 7 Dec; LiDAR plane 7.8 cm, seen face-on only like the cubes). OPEN: sonar beam model / far-echo phantoms next to walls; endless recover if the goal is unreachable (by design); the start look-around is still a 360.
