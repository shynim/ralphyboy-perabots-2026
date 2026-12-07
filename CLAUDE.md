# PeraBots 2026 robot firmware (ESP32-S3 N16R8)

Autonomous 3-trial competition robot (T1 obstacle field → T2 maze clues → T3 magic-square board). Competition **12 Dec 2026**.
The design source is the "PeraBots Robot Software Architecture" doc plus arch.md (the user has them; they are not in the repo). Stick to it unless something is clearly wrong; flag deviations, don't silently redesign.

**Token rule for Claude:** the long step-by-step history (bench results 3-6 Dec) was cut from this file on 6 Dec; it is in git (`git show 7c8c413:CLAUDE.md`), read it only when a detail is needed. Use this file's map and API index before opening files. Read a `.cpp` only when changing or debugging it. Grep for a symbol instead of reading whole headers. Never read `sdkconfig` (4k lines), `build/`, `*.exe`, or `__pycache__/`.

## Toolchain (actual, differs from the arch doc)
- **ESP-IDF v6.1.1** (the arch doc says 5.5.6, but the project was moved to 6.1.1 and the HAL was patched for 6.1 types). Target esp32s3, flash over UART.
- **Mac (Apple silicon) since 5 Dec**, moved from Windows 11. IDF from EIM at `~/.espressif/v6.1.1/esp-idf`, tools + venv in `~/.espressif/tools`. VS Code ESP-IDF extension, clangd = `~/.espressif/tools/esp-clangd/...`, uses `build/compile_commands.json`.
- **OTA (6 Dec):** `tools/debug.sh ota` = debug build + `tools/ota.py` upload over the hotspot (robot idle; finds it
  by a UDP "PBTQ" query, HTTP POST to port 8032 with the hotspot password as `X-Perabot-Key`, waits for the reboot,
  checks the ELF SHA). Two 3 MB slots (`partitions.csv` ota_0/ota_1) + `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`: an
  upload is confirmed (`hal::ota_mark_valid`) only after WiFi + OTA server are up and 10 s uptime, else the next
  reboot rolls back. OTA starts before init_hardware (an init failure still serves uploads). Competition build: no
  radio, confirms itself after init; touch button 1 (B6) held 3 s while idle = `ota_boot_other_slot` (back to the
  debug build, no cable). Changing the partition table/bootloader needs ONE cable flash. `tools/ota.py --info`.
- Build/flash from a shell: `source tools/idf_env.sh` (activates IDF, sets `PERABOT_PORT` if exactly one USB serial port is present), then `idf.py build`, `idf.py -p "$PERABOT_PORT" flash monitor`. Debug WiFi build: `tools/debug.sh` (Mac version of `debug.ps1`, same checks). If `idf.py` says "configured with .../python3 ... run fullclean", the extension and the shell configured `build/` with different python paths: `rm -rf build` and rebuild from one route.
- Host tests: no CMake yet (`host_test/CMakeLists.txt` from the arch doc is not written). Each `host_test/test_*.cpp` is a standalone `main()` using `assert`. On the Mac build with Apple clang into a scratch dir (the committed `.exe`s are Windows builds); linking every component `.cpp` works for all tests:
  `clang++ -std=c++17 -O1 $(for d in components/*/include; do printf -- "-I%s " $d; done) host_test/test_x.cpp components/*/*.cpp -o <scratch>/test_x` (run it in bash; zsh does not word-split `$(...)` lists stored in variables).
  Status 6 Dec: all pass except `test_drivers_trial1` (known IMU yaw assert) and `test_hal_3b` (does not compile, old `RegisterBus`).
- `sdkconfig.defaults`: 240 MHz, FREERTOS_HZ=1000, octal PSRAM, UART0 console, no exceptions/RTTI, perf opt, coredump to flash, ISR cache-safe flags. `partitions.csv`: nvs, ota_0 + ota_1 3 MB each, coredump, storage 9.6 MB.

## Code style (follow it exactly, it's the user's chosen style and overrides the arch doc's PascalCase)
- **snake_case for everything**: types (`lidar_sector`, `triple_buffer`, `lidar_driver`), functions, methods, fields (`timestamp_us`, `range_m`, `point_count`). Enums are `enum class foo : uint8_t`.
- **Exception:** ESP HAL implementation classes and some HAL interfaces are PascalCase (`EspUartSource`, `EspPwmOutput`, `Clock`, `Store`, `AnalogIn`, `PixelOut`, `TestClock`). Other HAL interfaces are snake_case (`byte_source`, `register_bus`, `pulse_counter`, `pwm_output`, `edge_timer`). Keep each one as it is.
- Namespaces: `perabot::config::{pins,geometry,tuning,timing}`, `perabot::core`, `perabot::hal`, `perabot::drivers`, `perabot::perception`, `perabot::estimation`, `perabot::control`, `perabot::planning`.
- Constants: `inline constexpr` in config headers; class/file-local constants use the `k_` prefix (`k_pkt_len`). Members use a trailing `_` (`latest_`). Statics in main use the `s_` prefix.
- Methods are `noexcept`; no exceptions, no RTTI, no heap after init, `float` not `double`, fixed-size arrays only, units in names (`_m`, `_rad`, `_us`, `_mps`, `_radps`).
- Headers live in `components/<comp>/include/*.h` with `#pragma once`. Comments are short and explain why.
- HAL `.cpp` files wrap ESP-IDF code in `#if defined(ESP_PLATFORM)`, with host fallbacks/test injectors (`inject_test_pulse`, `set_test_count`), so they also compile under g++.
- Only `perabot_hal/` and `system/` (and the bench `main/`) include ESP-IDF/FreeRTOS headers.
- The user commits per phase/test with short lowercase messages ("phase 2 deskew added and tested"). Commit only when asked.

## Architecture essentials (from the arch doc)
- Layers call downward only: mission → planning → perception/estimation/control → drivers → hal → ESP-IDF. Data goes up through `mailbox` (≤128 B, spinlock hooks), `triple_buffer` (big frames), and `spsc_ring` (streams).
- Cores: **core 1 = CTRL only** (200 Hz, prio 20, GPTimer, QTR ISRs). **Core 0**: SUPERVISOR 21, SENSOR_IO 20 (sole I2C/ADC/RMT owner), IMU 19, LIDAR 18, PERCEPT 10, MISSION 8, TELEM 2. Values are in `timing.h`.
- Driver contract: `init / step(now_us) / latest() / health() / safe()`. Algorithms never read clocks/hardware; time is passed in.
- Motor direction goes through the MCP23017 (port B) with a `dir_request`→`dir_applied` handshake (20 ms timeout). Fast stop is both PWMs low, with no I2C needed.
- Every pin/geometry/tuning/timing value lives only in `components/config/include/*.h`.

## Repo map (status 6 Dec 2026)
```
CMakeLists.txt        EXTRA_COMPONENT_DIRS: config core perabot_hal drivers perception control estimation planning
                      (mission system commented out). When enabling a component, add its missing .cpp files to SRCS.
main/                 CURRENT bench = Trial 1 (k_tag "l2_trial1"), split by task on 6 Dec (was one 2.8k-line main.cpp
                      at 1c3d013, behaviour unchanged). READ main/README.md FIRST: module map + the Trial 1 sequence.
                      common/app.h (shared types + extern cross-task state), common/app_config.h (k_ constants),
                      ctrl/ (ctrl_loop class: ctrl_task.cpp loop stages, ctrl_trial1.cpp = Trial 1 logic), io/,
                      percept/, plan/ (plan_internal.h), telem/, app_main.cpp. Namespace perabot::app.
                      Workflow: develop in main/, once passed copy to apps/<name>/main/.
apps/<name>/          standalone passed benches (../../components + root sdkconfig.defaults, no OTA): l0_boot_expander,
                      l1_imu_bench, l1_lidar_bench, l1_motors_encoders, l1_telem_bench, l2_t1_io_motors, l2_t1_io_sonars,
                      l2_t1_realtime, l2_motor_id, l2_wheel_loop, l2_odom_calib, l2_motion, l2_path, l2_lidar_calib,
                      l2_lidar_timing, l2_standing_map, l2_moving_map, l2_plan_live. Old apps assume active-low buttons
                      and imu yaw sign +1.
tools/                idf_env.sh (source: IDF + PERABOT_PORT), debug.sh (debug WiFi build/flash/monitor, `ota`),
                      ota.py, telem_rx.py (viewer/logger -> telem_logs/), map_view.py, lidar_radar.py, motor_fit.py,
                      wheel_loop_plot.py, calib_fit.py, motion_check.py, path_check.py, lidar_pose_spin.py
../Robot-Dashboard/   friend's web dashboard (branch fw-sync): ./run.sh --no-fake; Map tab (LiDAR/sonar layers) + Bench
components/
  config/include/     pins.h geometry.h tuning.h timing.h        (header-only)
  core/include/       types.h units.h mailbox.h triple_buffer.h spsc_ring.h crc.h telem.h (header-only)
  perabot_hal/        clock nvs uart i2c adc pcnt pwm capture rmt udp_link ota
  drivers/            expander imu sonar lidar motors encoders colour (driver_io.h = HAL interface aliases)
  perception/         occupancy occupancy_grid map_builder deskew scan_assembler cube_complete corner_fit sonar_fusion
                      wall_fix sonar_placer sonar_grow (Trial 1 v2)
  estimation/         pose_history pose_estimator
  control/            wheel_pi path_follower governor primitives trapezoid_profile
  planning/           astar start_exit escape maze_model turns explorer
host_test/            test_*.cpp standalone mains (+ old Windows .exe)
```
Trial 2 (7 Dec): perception `maze_evidence` (per-segment walls + robust grid fit) `wall_fit` (maze lock);
tools/maze_beams.py + host_test/replay_maze.cpp replay a run's beams vs the Figure 1 maze.
**Not written yet:** drivers `line pixels arm ui`; perception `tiles`; planning `board_solver line_graph`; `mission/`, `system/`, `host_test/CMakeLists.txt`. Old `trial1_runner` (removed 3 Dec) is in git history for `mission/trial1`.

## API index (public surface; grep the header for full args)
**core/types.h** enums: `sample_status health_state robot_mode mission_state trial_id colour_class line_pattern primitive_type motion_status arm_state dir_state button_id button_event_type system_event_type device_id task_id`.
Structs: `imu_sample wheel_sample line_sample sonar_sample lidar_sector obstacle_summary colour_sample pose pose_history_entry pose_correction motion_command motion_result wheel_target dir_request dir_applied map_snapshot system_event health_report task_led_command arm_command log_record calib_data maze_clues`. Samples carry `timestamp_us, seq, status`.
**core/units.h**: `k_pi k_two_pi k_half_pi k_deg_to_rad k_rad_to_deg k_sonar_us_to_m` + angle/clamp helpers.
**mailbox<T>** `set_critical_hooks write read`; **triple_buffer<T>** `acquire_write publish acquire_read`; **spsc_ring<T,N>** `push pop size clear`; **crc.h**. **telem.h**: `telem_channel` (one per producer task: `push push_text pop dropped`), `telem_frame_builder`, records: 13 map row, 14 lidar points (tags 255 plan, 254 marks, 253 unplaced sonar echo on its axis, 252 placed sonar point, 251 LiDAR beyond 0.5 m, 0 mapped LiDAR), 15 raw LiDAR (calibration), 37 pose, 47 map grid (`telem_fill_map_grid(..., layer)`: layer 0 planner map, 1 sensor sources 1 LiDAR / 2 sonar / 3 both, 2 no-cross mask = inflated). Layouts mirrored in `tools/telem_rx.py` and the dashboard's `telem_proto.py` / PROTOCOL.md.

**hal** (interface → Esp impl): `Clock`→`EspSystemClock`/`TestClock`; `Store`→`EspNvsStore`; `byte_source`→`EspUartSource`; `register_bus`→`EspI2cBus` (`write_reg read_reg recover_bus`); `pulse_counter`→`EspPcntCounter`; `pwm_output`→`EspPwmOutput` (`set_duty force_low_immediate`); `edge_timer`→`EspCaptureTimer`; `AnalogIn`→`EspAdcChannel`; `PixelOut`→`EspRmtPixels` (`init(gpio, n) write_pixels(rgb8*, n)`); `datagram_link`→`EspUdpLink` (stubs unless `CONFIG_PERABOT_TELEM_WIFI`; answers "PBTQ" with "PBTI"); ota.h: `EspOtaServer(start(port,key,allow*) busy running)`, `ota_mark_valid ota_boot_other_slot ota_running_info`.

**drivers**: `expander_driver(step set_trigger set_stby apply_direction read_port_b_inputs)`; `imu_driver(set_calibration step latest)`; `lidar_driver(init(uart,pwm,triple_buffer*,obs) set_angle_calib set_motor_enabled motor_enabled step latest current_rpm)`; `sonar_array_driver(set_schedule step latest(id) health(id))`; `encoders_driver(set_geometry step)`; `motor_driver(set_rail_voltage set_deadband set_slew_limit apply_wheel_targets)`. All have `health()` and `safe()`.
**estimation**: `pose_estimator(init step latest set_wheel_scale)`, `pose_history(push sample_at newest oldest size clear)` cap 256.
**perception**: `occupancy_grid(init add_ray add_point_hit(x,y,w,near) state evidence fixed clear_fixed world_to_cell snapshot(out,now,mark_unconfirmed) source_cells)`; `map_builder(add_sector(sector, pose_history) grid)`; `deskew`/`scan_assembler`; `complete_cubes(src, out, cube_m, view*, cube_complete_opts{require_face face_cells face_min_m boxes max_boxes})`; wall_fix.h `fit_start_walls(x,y,n,cx,cy,params)→wall_fix_result{ok rot_rad dx_m dy_m ...}` `apply_wall_fix`; sonar_placer.h `sonar_placer::add(id, r, sx, sy, axis, t_us)→sonar_place{echo placed face x_m y_m ...}`; corner_fit.h `fit_start_corner fit_start_sonars predict_start_sonar`; sonar_fusion.h `sonar_filter::update(id, range, sx, sy, axis)→{confirmed range_m streak}`, `fuse_sonar_echo(grid, sx, sy, axis, r, half_beam, weight, near)→wall/reinforced/beside/placed/lidar_free/outside`.
**control**: `wheel_pi(set_gains reset step(target, speed, pos_m, dt))`, `path_follower(track set_path replace_path)`, `governor` (unused, see below), `primitives(start_stop start_drive_distance start_turn_to start_turn_by start_follow_path update_path step path_track)`.
**planning**: `plan_astar_bounded`, `smooth_path(..., pivot_rule*)`, `escape_start`, `obstacle_clearance_m`, `first_blocked_point`; start_exit.h `plan_start_exit start_footprint_clearance`; escape.h `gather_obstacle_points footprint_clearance_m plan_escape(pose, ox, oy, n, escape_params)→escape_plan{ok spin_here first_m turn_rad second_m}`. explorer.h `explore_next(model, c, r, h, explore_work&)→explore_step{action move/look/read/done dir target edge stops reads tour_units exact exit_route}` (tour over unread dead ends + maybe-dead-end cells + path-deciding edges, ending at the exit; not reentrant: PLAN only; `work.commit_key = k_no_commit` per run).

## Hardware facts and calibration (measured; values live in config headers)
- Motors: TB6612 channel A = RIGHT, B = LEFT (handled in pins.h). Left encoder counts negative forward (`encoder_sign_left -1`). cpr 1430, rail 8 V, N20 motors. Motor ID: Km 0.120 m/s/V, bias 0.78 V, Tm 118 ms. wheel_pi kp 14.5 ki 2268; the "integral" is position error vs encoder distance. motor_driver reverses a wheel only past 0.8 V opposite.
- Odometry: wheel diameters L 43.17 R 43.82 mm, track 121.2 (tape now 123 after the wheels moved: recalibrate), `imu_yaw_sign -1`; BNO085 heading trusted fully (10-turn spin square).
- LiDAR: 250 rpm (band 230-270), blind < 15 cm, scan plane 7.8 cm (cubes 10 cm, black: echoes only near face-on), mapping only <= 0.5 m (`map_max_range_m`), a return needs 2 of its 4 neighbour beams within max(2 cm, 5 %) (`lidar_min_support`, ghosts dropped, shown grey); calibration A: black seen only face-on (< ~20 deg), never phantoms, reads ~1.3 % short, `lidar_point_time_offset_us` 18200, lidar_pose x 7 y 0 mm from the spin fit.
- Sonars: 5 HC-SR04 (F, L, R, FL, FR), an echo = perpendicular distance to the nearest face within +-42 deg of the axis (calibration B), FR yaw -36 deg. v2 maps sonar only <= 0.15 m (`sonar_map_max_m`) via `sonar_placer` (needs rotation; still/straight = never placed). `sonar_grow` (7 Dec, v2): an echo with 2 agreeing pings, driving or still, whose axis point is within 6 cm of a sensed obstacle grows it out to there (2 echoes per cell; never from nothing / shrinks; grown cells never anchor; wall echoes ignored); dashboard record 47 layer 3.
- Touch buttons: MCP23017 B6 = button 1, B7 = button 2, active high (confirmed). WS2812 chain on GPIO 42: 2 setup LEDs + a colour-sensor LED to be soldered; `pins.h` indices (0 colour sensor, 1 task LED) are NOT verified: the self-test (button 1 short touch) shows index 0 red, 1 green, 2 blue: ask the user which is which.
- Partition table changes need one cable flash; otherwise flash over OTA (the cable is unreliable).

## Trial 2 (main/, task 2), 7 Dec
Status, decisions and results: main/README.md (task 2) + auto-memory trial2-progress. Steps 0-4 done (lock, wall
evidence, left-hand cell moves out of the exit); colour sensor parked (no papers yet). Home maze = rulebook Figure 1
layout but ~25.8 x 25.6 cm pitch with segments up to 5 cm off their line. Step 5 explorer: first full run 7 Dec
(20261207_180654) clues + all 85 edges right, 64 cells 300 s (greedy order); then the tour explorer on PLAN
(`plan/plan_maze.cpp`, host_test/test_maze_explore). Next: robot run of the tour explorer, then step 6 speed.

## Trial 1 bench (main/) behaviour, 6 Dec
- Power-on: nothing runs (LiDAR motor off via `set_motor_enabled(false)`, sonars silent, LEDs off). Button 2 tap (< 0.6 s) cycles task 1 -> 2 -> 3, LED index 0 blinks red / green / blue; hold 1 s = confirm (double white blink, 3 red = refused). Task 1: LiDAR on, the run starts when rpm is in band (>= 1.5 s, gives up after 10 s); tasks 2/3 only confirm (not written). Done / halted -> LiDAR + sonars off. During a run index 0 shows the phase colour. Button 1: short = LED self-test, held 3 s while idle = boot the other OTA slot. **Works on the robot (6 Dec, f1286dc). Next: button 1 + LED index 1 (user will specify).**
- **Trial 1 v2 (6 Dec, best so far; start fix works on the robot, margin / explore / probe changes not yet run):** robot placed centred in START facing +y.
  2 s rest -> exit arc (6 cm, 60 deg right arc r 0.30, 4 cm; no spin inside START: walls are in the LiDAR blind zone)
  -> fix spin collecting LiDAR points (guess frame) -> PLAN `fit_start_walls` on the left + bottom walls' face-on
  stretches (plausible x 0.15-0.6, y 0.2-0.8; 2 tries, else go on from the guess) -> estimator reset, map epoch++,
  new empty map (spin points = wall fix only) -> plan -> drive -> door, as before. F echo < 8 cm, FL/FR < 6 cm (`k_probe_m_by`) = probe: stop
  + scan +-50 deg (a placed sonar point is an obstacle at once; no-go marks go where the sonar heard the echo; a
  guard stop during a probe sweep marks the echo too). No cube completion: map copy + no-go stamps -> inflate 7 cm (2.5 cm cells: 7 = 6 cm, 8 = 9 cm; 5 cm < half width) -> A* (unknown +5 % only: explore) -> `smooth_path`.
  Dashboard (fw-sync): red mapped points, grey far points, cyan placed sonar, yellow no-cross outline, path.
- Never stop: failures -> phase recover (stand, `plan_escape`, legs, replan); probe stops leave a no-go disc; a failed plan retries at once with turn room 95 then 90 mm (margin stays 7 cm); path > 45 deg off the nose -> aim phase; 2 failed plans -> scan +-45 deg, 3+ -> 360. Only ABORT, dir fault or no LiDAR points halt. Speeds: path 0.12 m/s, turns 0.6 rad/s, front sonars slow it below 0.35 m (rate limited, no stutter).
- Phases (telemetry numbers): waiting 0 rest 1 localise 2 locating 3 map 4 exit 5 look 6 spin 7 plan 8 drive 9 door 10 settle 11 done 12 halted 13 recover 14 aim 15 scan 16 servo 17. Button 2 selects tasks 1-3 only; the arm servo setup (MG90S on 5 V, `ctrl/ctrl_servo.cpp`, was task 4) is kept in the code but not reachable (`k_task_count` 3); lift up blocks the LiDAR, so rest at neutral; positions measured 7 Dec: `tuning.h` `servo_*_us`; no arm driver yet. Sensor calibrations A/B were removed from the firmware 7 Dec (in git up to 4f5e46c; `tools/*_trust.py` kept).
- Last v2 floor run 20261207_140213: goal reached (end 2.6 mm), 113 s, 7 replans, 1 recovery. Task 1 TODO: faster A* (replans
  up to 0.77 s), less sonar slow-down (0.052 m/s mean), faster start spin, longer LiDAR range, sturdier sonar driving.
- Last v1 floor run 20261206_100150: goal reached (end -0.3, -1.2 mm), 7 replans, 1 recovery.
- Internal RAM is tight in the debug build: from the LED build (6 Dec 14:19) CTRL, created last, silently failed to
  start (no CTRL loop stats in the logs = this). Now CTRL is created second, every create is checked (TELEM text
  "boot: tasks ok, iram N free" ~3 s after boot; a missing task = fast red blink on index 0), PERCEPT + PLAN stacks
  are in PSRAM (`xTaskCreatePinnedToCoreWithCaps`). Fix confirmed on the robot 6 Dec (f1286dc).
- Memory: map buffers in PSRAM (heap_caps_malloc in app_main); debug build DIRAM ~19.6 KB free, normal ~71 KB. A* came_from is int16.
- Arena walls: black, 10 cm high (user, 7 Dec; LiDAR plane 7.8 cm, seen face-on only like the cubes). OPEN: sonar beam model / far-echo phantoms next to walls; endless recover if the goal is unreachable (by design); the start look-around is still a 360.

## Known deviations / cleanup candidates (raise them with the user, don't fix unasked)
- IDF 6.1.1 vs the doc's 5.5.6; snake_case vs PascalCase; LiDAR 250 rpm vs 300; HAL component named `perabot_hal`.
- WiFi telemetry + OTA are NOT in the arch doc (UART TELEM only). Debug-only: `CONFIG_PERABOT_TELEM_WIFI` set only by `sdkconfig.debug`, built in `build_debug/` by `tools/debug.sh` (a bare `idf.py -B build_debug` reconfigures it radio-free: always use the script). Hotspot creds in git-ignored `sdkconfig.wifi` (never commit it). The normal `build/` has zero WiFi code (check with nm): the robot can't use radio at the venue.
- Committed `.exe`s and `__pycache__` (never commit `tools/__pycache__/`); `test.py` belongs in `tools/`.
- QTR edge-IRQ path (`inject_test_fall`) is unlocked/non-IRAM: fix when the line driver is written (the sonar capture path was fixed 4 Dec).
- Governor is direction-blind (any sensor <= 14 cm latches a stop, < 35 cm scales to 20 %): unused, needs a redesign.
- Bench tasks use `vTaskDelay` loops, not GPTimer + notify: `system/` must use GPTimer.
