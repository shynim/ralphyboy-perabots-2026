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
| `ctrl/ctrl_calib.cpp` | **Tasks 4 / 5, sensor-trust calibration**: LiDAR + sonars on; a button 2 tap = one recording (raw LiDAR points, record 15, tagged with the recording number), a hold = end. Task 4 (A, `tools/lidar_trust.py`): robot still, 5 s. Task 5 (B, `tools/sonar_trust.py`): 3 s still, 2 slow turns in place (0.3 rad/s), 2 s still. LED index 0: magenta (A) / cyan (B) = ready, white = recording. |
| `ctrl/ctrl_trial1.cpp` | **Trial 1 logic**: task select (button 2), start of a run, phases, taking plans, recovery, the next move when one finishes, the robot's track. |
| `io/sensor_io_task.cpp` | I2C owner: direction handshake, STBY, sonars → filter → PERCEPT / CTRL / START fix, buttons. |
| `io/imu_task.cpp`, `io/lidar_task.cpp` | Sensor tasks. The LiDAR motor runs only while `s_lidar_on` is set. |
| `percept/percept_task.cpp` | Localise points, `map_builder`, sonar fusion, snapshots to PLAN, map records. |
| `plan/plan_internal.h` | PLAN-only state and functions, shared by the three plan files. |
| `plan/plan_map.cpp` | Cube completion (kept cubes), turn clearance, no-go marks, `find_escape`, plan/marks/map records. |
| `plan/plan_localise.cpp` | START fix: `corner_fit`, sonar fit, guess, `plan_start_exit`. |
| `plan/plan_task.cpp` | `make_plan` (complete → no-go → inflate → A* → smooth, then relax), replan when blocked, look and escape answers. |
| `telem/telem_task.cpp`, `telem/leds.*` | Channels to WiFi and UART, LEDs, boot report, OTA confirm. |

Where to change what:
- **Trial 1 behaviour:** `ctrl/ctrl_trial1.cpp`.
- **Planning and margins:** `plan/`.
- **Mapping:** `percept/` and `components/perception`.
- **Numbers:** `common/app_config.h`, or `components/config` for robot-wide values.
- **A new cross-task value:** declare it in `app.h` and define it in `shared.cpp`.

## Trial 1 sequence (CTRL phases; the telemetry numbers are in `bench_phase`)

**Setup.** At power-on nothing runs. On button 2 (B7), a tap picks the task (1 → 2 → 3; LED index 0 blinks red / green / blue) and a 1 s hold confirms it. For task 1, the LiDAR spins up and the run starts once its rpm is in band.

**Phases:**
- **rest:** 2 s, hands off.
- **localise:** 3 s still. PERCEPT stores LiDAR points (robot frame) and SENSOR_IO stores sonar echoes up to 30 cm.
  - PLAN fits the START corner: the far walls give the heading and the near walls the position. If the near walls are black, the sonars give the position at the LiDAR heading.
  - If nothing fits, it stands 3 s and tries again (3 tries), then goes on from its best guess.
  - The estimator is then set to the fix, and mapping starts on the arena grid.
- **map:** 1 s still, mapping.
- **exit:** `plan_start_exit` gives a straight, an optional partial turn, then a straight, until the robot is 11.5 cm from both start walls. It never spins in the corner; the gripper is at the rear.
- **look:** PLAN checks that a spin here is clear. If so, a 360° look-around (black cubes echo only when the beam hits them face-on).
- **plan:** `complete_cubes` (grown only from a straight LiDAR face) → inflate 9 cm → A* to (1.10, 2.22) → `smooth_path` (pivots 10.5 cm clear).
- **aim:** if the path leaves more than 45° off the nose, turn to face it first and let the sonars look.
- **drive:** follow the path at 0.12 m/s; the front sonars slow it below 0.35 m. PLAN replans when the path is blocked. A confirmed front echo under 6 cm → recover, and a no-go mark is left.
- **recover:** it never just stops.
  - It stands still, then PLAN's `plan_escape` finds a spot where a full turn is clear (straight / turn / straight), and from there it replans.
  - No escape: it backs up along its own track or wiggles 10° toward the open side.
  - Plans that keep failing relax the inflation from 9 to 8 to 7.5 cm. After 2 failed plans it scans ±45°; after 3 or more, a full 360.
- **door:** turn to +x, then drive through the door to (1.275, 2.22).
- **settle:** 1 s still, then the summary.
- **done.** Only ABORT, a direction fault or no LiDAR points → **halted**.

Ultrasonics: a ping is used only when 3 in a row agree (`sonar_filter`). `fuse_sonar_echo` merges the confirmed echo into the LiDAR map. Cells only the sonars saw are `cell_unconfirmed` (3): obstacles to A*, never grown into cubes.

**Trial 1 frame:** origin at the START square's outer corner. x runs across the field (the door is in the x = 1.22 wall); y runs along it (2.44 m).
