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
