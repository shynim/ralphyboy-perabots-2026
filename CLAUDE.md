# PeraBots 2026 robot firmware (ESP32-S3 N16R8)

Autonomous 3-trial robot: T1 obstacle field → T2 maze clues (tiles + turns) → T3 magic-square board. Competition **12 Dec 2026**.
Design source: the user's "PeraBots Robot Software Architecture" doc + arch.md (not in the repo). Follow it; flag deviations, never silently redesign. Rulebook: `refs/rules.pdf` (text: `swift` + PDFKit, no poppler).

## Token rules (big project: keep reads small)
- This file = current state + map only. History lives in git (`git show ff509e5:CLAUDE.md` = the long 7 Dec version, `7c8c413` = 6 Dec) and in `main/README.md` (behaviour of every task, run results, Trial 1 notes). Open README sections with grep, not whole.
- Grep for a symbol before opening a file; read a `.cpp` only to change or debug it; read headers by grep (`grep -n "class\|(" x.h`).
- Never read (Read is denied in `.claude/settings.json`): `sdkconfig*` (4k lines; `.wifi` = secrets), `build*/`, `*.exe`, `__pycache__/`, `telem_logs/*/` whole files (grep/awk `text.csv`), `refs/codebases/`.
- Robot logs: `../Robot-Dashboard/telem_logs/<stamp>/text.csv` (dashboard) or `telem_logs/` (tools/telem_rx.py). Filter: `grep -vE "loop|health"`.
- Builds: pipe through `grep -E "error|warning:|Project build complete"`; tests: `| tail -3`.
- Edit with small exact replacements (python/sed), not whole-file rewrites of big files.

## Toolchain
- ESP-IDF **v6.1.1** (doc says 5.5.6), Mac, EIM at `~/.espressif/v6.1.1/esp-idf`. `source tools/idf_env.sh` (sets `PERABOT_PORT` if one USB serial port).
- Debug WiFi build: `tools/debug.sh build` / `tools/debug.sh ota` (robot idle + on the hotspot; "robot not found" = off / not on WiFi, "broken pipe" = not idle). `tools/ota.py --info` = what the robot runs (the ELF sha; the build date in it can be stale). Competition build: `idf.py build` in `build/` (no radio: verify with nm). Two OTA slots + rollback; both buttons held 3 s idle = other slot. The cable is unreliable: OTA.
- `rm -rf build` if idf.py complains the python path differs (extension vs shell).
- Host tests (no CMake): each `host_test/test_*.cpp` is a standalone `main()`; in bash:
  `INC=$(for d in components/*/include; do printf -- "-I%s " $d; done); clang++ -std=c++17 -O1 $INC host_test/test_x.cpp components/*/*.cpp -o $S/test_x` (S = scratchpad). Known failing: `test_drivers_trial1` (IMU yaw assert), `test_hal_3b` (old API).

## Code style (user's, overrides the doc)
snake_case everything (types too); enums `enum class x : uint8_t`. HAL Esp* classes and some HAL interfaces are PascalCase (`Clock Store AnalogIn PixelOut`, `EspUartSource`...): keep each as is. Namespaces `perabot::{config::{pins,geometry,tuning,timing},core,hal,drivers,perception,estimation,control,planning,app}`. `inline constexpr` in config headers; `k_` local constants, trailing `_` members, `s_` statics in main. `noexcept`, no exceptions/RTTI/heap after init, `float`, fixed arrays, units in names (`_m _rad _us _mps _radps`). Headers `components/<c>/include/*.h` `#pragma once`; short why-comments. HAL `.cpp`: ESP code under `#if defined(ESP_PLATFORM)` + host fallbacks. Only `perabot_hal/`, `system/`, `main/` include ESP-IDF. TELEM text lines ≤ 47 chars. Commit only when asked, short lowercase messages per phase.

## Architecture
Layers call downward only: mission → planning → perception/estimation/control → drivers → hal. Data up via `mailbox` (≤128 B), `triple_buffer`, `spsc_ring`. Core 1 = CTRL only (200 Hz). Core 0: SUPERVISOR 21, SENSOR_IO 20 (sole I2C/ADC/RMT owner), IMU 19, LIDAR 18, PERCEPT 10, PLAN/MISSION 8, TELEM 2 (`timing.h`). Drivers: `init/step(now_us)/latest()/health()/safe()`; algorithms get time passed in. Motor direction via MCP23017 port B handshake; fast stop = both PWMs low. Every pin/geometry/tuning/timing value lives in `components/config/include/*.h` (app-level ones in `main/common/app_config.h`).

## Repo map (9 Dec)
- `main/` = the bench app (all trials), namespace `perabot::app`. **Read `main/README.md` first** (module map, every task's sequence, results). `common/` (app.h shared types + cross-task state, app_config.h, shared.cpp), `ctrl/` (ctrl_task loop, ctrl_trial1, ctrl_trial2 maze, ctrl_calib colour + line calibration, ctrl_servo arm calibration), `io/` (sensor_io: sonars, buttons, colour, LEDs), `percept/` (map, percept_maze), `plan/` (A*, plan_maze explorer), `telem/` (telem_task, leds). Button 2 tap = task 1→2→3; hold 2 = start the task; button 1 taps = calibration (1 colour, 2 line, 3 arm), hold 1 = enter it, hold 2 = end. Colour: 2 = next mode, 1 = go. Line: one sweep. Arm: README.
- `components/`: config, core (types units mailbox triple_buffer spsc_ring crc telem), perabot_hal (clock nvs uart i2c adc pcnt pwm capture rmt udp_link ota), drivers (expander imu sonar lidar motors encoders colour), perception (occupancy map_builder deskew scan_assembler cube_complete corner_fit sonar_fusion wall_fix sonar_placer sonar_grow maze_evidence wall_fit tiles), estimation (pose_history pose_estimator), control (wheel_pi path_follower governor primitives trapezoid_profile), planning (astar start_exit escape maze_model turns explorer). New `.cpp` → add to that component's CMake SRCS.
- `apps/<name>/` = frozen passed benches (old ones assume active-low buttons, imu yaw sign +1). `tools/` = idf_env.sh debug.sh ota.py telem_rx.py (logger) maze_beams.py + plot/fit scripts. `host_test/` (replay_maze.cpp replays a run's beams vs Figure 1). `../Robot-Dashboard/` = friend's dashboard (`./run.sh --no-fake`; record layouts in its PROTOCOL.md, mirrored in tools/telem_rx.py).
- Not written: drivers `pixels arm ui` (line = raw + calibrate + position; junctions = perception line_events); planning `line_graph`; `mission/`, `system/` (must use GPTimer, not vTaskDelay loops), host_test CMake.

## Status (9 Dec)
- **Task 1** (Trial 1 v2): reaches the maze door on the floor (best 113 s). TODO list: auto-memory trial1-v2-progress.
- **Task 2** (Trial 2): tour explorer + straight runs + corner arcs; full runs give correct clues. 7-9 Dec fixes not yet run on the robot: wall-end hits no longer flip doorways (maze_evidence `on_wall_face`), turns 1.5 rad/s, maze yaw tolerance 1.5°, colour reads in dead ends. Details: README task 2 + memory trial2-progress.
- **Colour** (9 Dec): LDR + WS2812 index 2; calibrated floor / blue / green / red in colour calibration mode 2 (NVS "colour_refs"), mode 3 = live test. Works, but LED light leaks into the LDR (surfaces only 10-28 % apart): suggested a black tube. Recalibrate at the venue (2-min window).
- **Line sensor** (9 Dec): raw reads + position work on the robot (ch 1 = right). Calibration 2 = one sweep (tap 1 / 10 s) -> NVS; sweep-only flow not yet run (README). LEDs: index 0 = tasks only, index 1 = calibrations only (pick cyan colour / magenta line / yellow arm, status, blinks).
- **Arm** (9 Dec): calibration 3: choose (tap 2) set 5 positions -> NVS "arm_cal" / test, tap 1 = go (README). Servos soft (no pulses) everywhere except arm set / test (user rule; `arm_servo_tick` every tick), moves glide 400 us/s. Defaults reset to 1500 (ARM2: old blob ignored); grip servo stopped following commands 9 Dec (hardware?). Not yet run.
- **Task 3** (9 Dec): full run works on the robot (10 Dec): pickup, grid, place, END (planning/board_solver program, perception line_events); clues from a test set (app_config), Task 2 NVS handover not done. Not yet robot-run: off-centre corner fallback, lost-line sweep, place (snap open, close + lift up once clear). Slow grip = servo power / hardware (code commands are fast, logs). Servos powered in Task 3 (user ok).

- **Drive calibration** (10 Dec): wheels L/R, track, wheel_pi ks kv ka kp ki now runtime (`main/common/drive_cal`, NVS "drive_cal", header values = defaults), recalibrated from the dashboard Calibrate tab (motor ID + odometry benches in `ctrl/ctrl_drive.cpp`, fits = tools/motor_fit.py / calib_fit.py via the bridge). Not yet run on the robot (README).

## Hardware facts (values in config headers)
- TB6612 A = right, B = left; left encoder negative forward; cpr 1430; 8 V rail; N20. Motor ID Km 0.120 m/s/V, bias 0.78 V, Tm 118 ms; wheel_pi kp 14.5 ki 2268.
- Wheels L 43.17 / R 43.82 mm, track 121.2 (recalibrate: tape 123); `imu_yaw_sign -1`, BNO085 heading trusted.
- LiDAR 250 rpm, blind < 15 cm, plane 7.8 cm; sees black only face-on, never phantoms; maze trust ≤ 0.8 m.
- Sonars F L R FL FR (HC-SR04): echo = perpendicular distance to the nearest face within ±42°; FR yaw -36°; maze F/L/R ~10 mm short; FL/FR useless on maze walls.
- QTR-8RC on GPIO 4 5 6 7 15 16 17 18 (ch 1..8), LEDON = MCP23017 A6 (high = on).
- Buttons MCP23017 B6 = 1, B7 = 2, active high. WS2812 on GPIO 42: 0 tasks, 1 calibrations, 2 colour sensor. Colour LDR GPIO1 (ADC1 ch0), sensor 7 cm ahead of the axle, 2 cm right.
- Home maze = Figure 1 layout, ~25.8 × 25.6 cm pitch (rulebook 25), segments up to 5 cm off. Arena walls black 10 cm; maze walls white.
- Debug build internal RAM is tight: big buffers + PERCEPT/PLAN stacks in PSRAM; TELEM prints "boot: tasks ok, iram N free".

## Known deviations / open (raise with the user, don't fix unasked)
IDF 6.1.1, snake_case, LiDAR 250 rpm, HAL named `perabot_hal`; WiFi telemetry + OTA are debug-only (not in the doc); hotspot creds in git-ignored `sdkconfig.wifi` (never commit); `sdkconfig.wifi.example` deletion left uncommitted. Governor direction-blind, unused. pose_estimator re-applies a clamped correction every tick (latent). Look timeout forces a wall (fine while the evidence is clean).
