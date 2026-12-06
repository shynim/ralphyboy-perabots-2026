# PeraBots 2026 robot firmware (ESP32-S3 N16R8)

Autonomous 3-trial competition robot (T1 obstacle field → T2 maze clues → T3 magic-square board). Competition **12 Dec 2026**.
The design source is the "PeraBots Robot Software Architecture" doc plus arch.md (the user has them; they are not in the repo). Stick to it unless something is clearly wrong; flag deviations, don't silently redesign.

**Token rule for Claude:** use this file's map and API index before opening files. Read a `.cpp` only when changing or debugging it. Grep for a symbol instead of reading whole headers. Never read `sdkconfig` (4k lines), `build/`, `*.exe`, or `__pycache__/`.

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
  Status 5 Dec on the Mac: 20/22 pass; `test_drivers_trial1` (known IMU yaw), `test_hal_3b` does not compile (old PascalCase `RegisterBus`).
- `sdkconfig.defaults`: 240 MHz, FREERTOS_HZ=1000, octal PSRAM, UART0 console, no exceptions/RTTI, perf opt, coredump to flash, ISR cache-safe flags. `partitions.csv`: nvs, factory 3 MB, coredump, storage.

## Code style (follow it exactly, it's the user's chosen style and overrides the arch doc's PascalCase)
- **snake_case for everything**: types (`lidar_sector`, `triple_buffer`, `lidar_driver`), functions, methods, fields (`timestamp_us`, `range_m`, `point_count`). Enums are `enum class foo : uint8_t`.
- **Exception:** ESP HAL implementation classes and some HAL interfaces are PascalCase (`EspUartSource`, `EspPwmOutput`, `Clock`, `Store`, `AnalogIn`, `PixelOut`, `TestClock`). Other HAL interfaces are snake_case (`byte_source`, `register_bus`, `pulse_counter`, `pwm_output`, `edge_timer`). Keep each one as it is.
- Namespaces: `perabot::config::{pins,geometry,tuning,timing}`, `perabot::core`, `perabot::hal`, `perabot::drivers`, `perabot::perception`, `perabot::estimation`, `perabot::control`, `perabot::planning`.
- Constants: `inline constexpr` in config headers; class/file-local constants use the `k_` prefix (`k_pkt_len`). Members use a trailing `_` (`latest_`). Statics in main use the `s_` prefix.
- Methods are `noexcept`; no exceptions, no RTTI, no heap after init, `float` not `double`, fixed-size arrays only, units in names (`_m`, `_rad`, `_us`, `_mps`, `_radps`).
- Headers live in `components/<comp>/include/*.h` with `#pragma once`. Comments are short and explain why.
- HAL `.cpp` files wrap ESP-IDF code in `#if defined(ESP_PLATFORM)`, with host fallbacks/test injectors (`inject_test_pulse`, `set_test_count`), so they also compile under g++.
- Only `perabot_hal/` and `system/` (and bench `main.cpp`) include ESP-IDF/FreeRTOS headers.
- The user commits per phase/test with short lowercase messages ("phase 2 deskew added and tested"). Commit only when asked.

## Architecture essentials (from the arch doc)
- Layers call downward only: mission → planning → perception/estimation/control → drivers → hal → ESP-IDF. Data goes up through `mailbox` (≤128 B, spinlock hooks), `triple_buffer` (big frames), and `spsc_ring` (streams).
- Cores: **core 1 = CTRL only** (200 Hz, prio 20, GPTimer, QTR ISRs). **Core 0**: SUPERVISOR 21, SENSOR_IO 20 (sole I2C/ADC/RMT owner), IMU 19, LIDAR 18, PERCEPT 10, MISSION 8, TELEM 2. Values are in `timing.h`.
- Driver contract: `init / step(now_us) / latest() / health() / safe()`. Algorithms never read clocks/hardware; time is passed in.
- Motor direction goes through the MCP23017 (port B) with a `dir_request`→`dir_applied` handshake (20 ms timeout). Fast stop is both PWMs low, with no I2C needed.
- Every pin/geometry/tuning/timing value lives only in `components/config/include/*.h`.

## Repo map (status as of 5 Dec 2026)
```
CMakeLists.txt        EXTRA_COMPONENT_DIRS: config core perabot_hal drivers perception control estimation planning
                      (mission system are commented out)
main/main.cpp         the CURRENT bench under test (now: step 8a, Trial 1 on the real field, written + built, NOT yet run;
                      the 7b plan-on-live-map bench is in apps/l2_plan_live, PASSED 6 Dec run 2).
                      6b-1 PASSED (apps/l2_lidar_calib -> geometry.h lidar_pose/sign), 6b-2 PASSED (apps/l2_lidar_timing
                      -> tuning.h lidar_point_time_offset_us 18200), 6b-3 done (apps/l2_standing_map), 6b-4 PASSED
                      (apps/l2_moving_map), see the 6b-3 / 6b-4 notes below. Workflow: develop a bench in main/, once it passes
                      copy it to apps/<name>/main/main.cpp.
apps/<name>/          standalone IDF projects using ../../components + root sdkconfig.defaults:
                      l0_boot_expander, l1_imu_bench, l1_lidar_bench, l1_motors_encoders (PASSED 3 Dec;
                      l1_telem_bench (WiFi telemetry, PASSED 3 Dec: CTRL late 0, ~0.2% frame loss);
                      l2_t1_io_motors (step 1, PASSED 4 Dec: dir handshake ~1 ms, CTRL late 0 with WiFi);
                      l2_t1_io_sonars (step 2, PASSED 4 Dec: 5 sonars, 0.30 m, ~50 ms ping gap);
                      l2_t1_realtime (step 3, PASSED 4 Dec); l2_motor_id (step 4a-2, PASSED 5 Dec:
                      Km 0.120 m/s/V, bias 0.78 V, Tm 118 ms -> tuning.h wheel_ff_* / wheel_pi_*);
                      l2_wheel_loop (step 4b, PASSED 5 Dec: kp 14.5 ki 2268, end error <= 0.3 mm, record type 9);
                      l2_odom_calib (step 4c-1, PASSED 5 Dec: per-wheel diameters, track, IMU sign; record type 10
                      -> tools/calib_fit.py); l2_motion (step 4c-2b, PASSED 5 Dec: profiled drive + line hold,
                      turns <= 0.5 deg, 10-turn spin square by eye = BNO085 scale exact, square closes 5 mm; record
                      type 11 -> tools/motion_check.py); l2_path (step 5b, PASSED 5 Dec: L / dogleg / replan,
                      ends 3 mm, <= 2.2 mm off path, record type 12 -> tools/path_check.py); l2_standing_map
                      (step 6b-3, 5 Dec: white-faced cubes 4/5 + 0 phantom cells, black cubes 1/5); l2_moving_map
                      (step 6b-4, PASSED 5 Dec: black cubes 4/5, 0 phantom, 9.4 mm, path end 3 mm; record 12 = track);
                      l2_plan_live (step 7b, PASSED 6 Dec run 2: goal reached, closest true cube 82 mm);
                      ultrasonic bench was never committed)
tools/lidar_radar.py  live LiDAR radar plot for l1_lidar_bench radar mode
tools/telem_rx.py     WiFi telemetry viewer/logger (beacon discovery, live plot, CSVs in telem_logs/)
tools/motor_fit.py    fits Km/bias/Tm from motor_id.csv; tools/wheel_loop_plot.py analyses wheel_loop.csv
tools/lidar_pose_spin.py  LiDAR mount x/y from a 6b-2 spin log (walls from all headings overlap)
tools/debug.sh        debug (WiFi) build/flash/monitor wrapper (debug.ps1 = Windows); refuses to flash if WiFi is not in the build
tools/idf_env.sh      source it: activates IDF on the Mac + finds the robot port (PERABOT_PORT)
tools/ota.py          over-the-air upload (tools/debug.sh ota), --info, --bin, --ip
../Robot-Dashboard/   web dashboard (friend's repo, branch fw-sync): ./run.sh --no-fake (run.ps1 on Windows); Bench tab = live view of the bench
components/
  config/include/     pins.h geometry.h tuning.h timing.h        (header-only)
  core/include/       types.h units.h mailbox.h triple_buffer.h spsc_ring.h crc.h telem.h (header-only)
  perabot_hal/        clock nvs uart i2c adc pcnt pwm capture rmt udp_link ota  (.h in include/, .cpp)
  drivers/            expander imu sonar lidar motors encoders (all in CMake)
                      driver_io.h = aliases of HAL interfaces into perabot::drivers
  perception/         occupancy occupancy_grid map_builder deskew scan_assembler cube_complete corner_fit sonar_fusion (all in CMake, REQUIRES estimation)
  estimation/         pose_history pose_estimator (both in CMake)
  control/            wheel_pi path_follower governor primitives trapezoid_profile (all in CMake)
  planning/           astar start_exit escape (REQUIRES perception)
host_test/            test_*.cpp (+ committed .exe): astar deskew drivers_trial1 est_percept_plan governor
                      telem capture sonar hal_3b hal_3c hal_clock_nvs occupancy path_follower pose_estimator
                      pose_history primitives scan_assembler trial1_e2e wheel_pi planner path_track map_builder
                      trial1_start sonar_fusion escape
```
**Not written yet:** drivers `line colour pixels arm ui`; perception `wall_fit tiles`; planning `maze_model explorer turns board_solver line_graph`; all of `mission/` and `system/`; `apps/`; `tools/`; `host_test/CMakeLists.txt`.
**Removed 3 Dec:** old `trial1_runner` (was misplaced in HAL) and its test `test_hal_3d_trial1`; recover from git history (before the removal commit) when writing `mission/trial1` / `system`.
**Built so far:** Phase 0–4 for Trial 1. On hardware: L0 passed, IMU over UART works, LiDAR works (target rpm is **250**, not 300; ok band 230–270).
When enabling a component in the top CMake, also add its missing `.cpp` files to its `SRCS`.

## API index (public surface; grep the header for full args)
**core/types.h** enums: `sample_status health_state robot_mode mission_state trial_id colour_class line_pattern primitive_type motion_status arm_state dir_state button_id button_event_type system_event_type device_id task_id`.
Structs: `imu_sample wheel_sample line_sample sonar_sample lidar_sector obstacle_summary colour_sample pose pose_history_entry pose_correction motion_command motion_result wheel_target dir_request dir_applied map_snapshot system_event health_report task_led_command arm_command log_record calib_data maze_clues`. Samples carry `timestamp_us, seq, status`.
**core/units.h**: `k_pi k_two_pi k_half_pi k_deg_to_rad k_rad_to_deg k_sonar_us_to_m` + angle/clamp helpers.
**mailbox<T>**: `set_critical_hooks(enter,exit,ctx)`, `write`, `read`. **triple_buffer<T>**: `acquire_write`, `publish`, `acquire_read(const T*&)`. **spsc_ring<T,N>**: `push pop size clear`. **crc.h**: crc32, lidar/rvc checksums. **telem.h**: `telem_channel(task_id)` (`push push_text pop dropped`, one per producer task), `telem_frame_builder` (`begin add full finish`), payloads `telem_ctrl_snapshot telem_loop_stats`, `telem_record_type`; layouts mirrored in `tools/telem_rx.py`.

**hal** (interface → Esp impl): `Clock`→`EspSystemClock`/`TestClock` (`now_us`); `Store`→`EspNvsStore` (`init save_blob load_blob`); `byte_source`→`EspUartSource` (`init read(timestamped_byte*,max,now) flush`); `register_bus`→`EspI2cBus` (`init write_reg read_reg recover_bus`); `pulse_counter`→`EspPcntCounter`; `pwm_output`→`EspPwmOutput` (`init set_duty force_low_immediate`); `edge_timer`→`EspCaptureTimer` (`init_capture init_edge_irq arm disarm poll_last_pulse poll_fall_time`); `AnalogIn`→`EspAdcChannel`; `PixelOut`→`EspRmtPixels` (`rgb8`); `datagram_link`→`EspUdpLink` (`init(ssid,pass,port) poll(now) peer_ready send stats`, stubs unless `CONFIG_PERABOT_TELEM_WIFI`).

**drivers**: `expander_driver(init(bus,addr,…) step set_trigger set_stby apply_direction read_port_b_inputs shadow_port*)`; `imu_driver(init(uart,mbox) set_calibration step latest)`; `lidar_driver(init(uart,pwm,triple_buffer*,obs) set_angle_calib step latest latest_obstacle_summary current_rpm motor_duty)`; `sonar_array_driver(init(expander,…) set_schedule step latest(id) health(id))`; `encoders_driver(init set_geometry step→wheel_sample)`; `motor_driver(init set_rail_voltage set_deadband set_slew_limit apply_wheel_targets→motor_step_output applied_*_dir)`. All have `health()` and `safe()`.
**estimation**: `pose_estimator(init step(dt,…)→pose latest)`, `pose_history(push sample_at newest oldest size clear)`, capacity 256.
**perception**: `occupancy_grid(init add_ray state evidence world_to_cell snapshot)` evidence map + `occupancy_params`; `map_builder(init add_sector(sector, pose_history) grid stats last_points)` + `map_builder_params`; `scan_assembler`/`deskew` (`set_lidar_extrinsics`, `assemble_sector`/`deskew_sector_to_trial_frame`); free fns `init_occupancy update_occupancy_from_lidar update_occupancy_from_sonar inflate_occupancy build_obstacle_summary`, `cell_state`. telem.h: `telem_map_row` (type 13, `telem_fill_map_row`), `telem_lidar_points` (type 14), `telem_pose` (37) and `telem_map_grid` (47, `telem_fill_map_grid`) = Robot-Dashboard PROTOCOL.md layouts; viewer `tools/map_view.py`. `occupancy_grid` also: `add_point_hit(x, y, weight)` (sonar evidence, no k_lidar bit), `snapshot(out, now, mark_unconfirmed)` -> `cell_unconfirmed` (3), `clear_fixed(col, row)`. `corner_fit.h`: `fit_start_corner(x, y, n, params)→corner_fit_result`, `fit_start_sonars(angle, ranges[5], params, hb_lo, hb_hi)→sonar_fix`, `predict_start_sonar`.
**control**: `wheel_pi(set_gains reset step)`, `path_follower(set_params compute_pursuit_target→pursuit_output; step 5 tracker: set_path replace_path track→path_track_output, path_limit)`, `governor(set_limits clear_stop_latch filter_target→wheel_target)` + `governor_status`, `primitives(set_config start_stop start_drive_distance start_turn_to start_follow_path update_path step→primitive_output)` with its own `primitive_kind/primitive_status` enums.
**planning**: `plan_astar_bounded(...)→astar_result`, `plan_gap_fallback(...)`, `smooth_path(inflated, in_x, in_y, n, step_m, out_x, out_y, max_out)` (line-of-sight straightening + resample). perception `complete_cubes(src, out, cube_m, view*)→cube_complete_stats` (`refused`). `start_exit.h`: `plan_start_exit(pose)→start_exit{first_m, turn_rad, second_m}`, `start_footprint_clearance`. `escape.h`: `gather_obstacle_points(map,x,y,r,ox,oy,max)`, `footprint_clearance_m` (box ∩ 10.5 cm disc), `plan_escape(pose, ox, oy, n, escape_params{max_back_m...})→escape_plan{ok spin_here first_m turn_rad second_m}`. perception `sonar_fusion.h`: `sonar_filter(update(id, range, sx, sy, axis)→sonar_reading{confirmed streak})`, `fuse_sonar_echo(grid, sx, sy, axis, r, half_beam, weight)→sonar_fuse_result`; `occupancy_grid::fixed(c,r)`; `complete_cubes(..., view, cube_complete_opts{require_face, face_cells, boxes, max_boxes})`. `obstacle_clearance_m`, `escape_start`, `first_blocked_point`, `pivot_rule`.

## Known deviations / cleanup candidates (raise them with the user, don't fix unasked)
- IDF 6.1.1 vs the doc's 5.5.6; snake_case vs the doc's PascalCase; LiDAR 250 rpm vs 300.
- HAL component is named `perabot_hal` (not `hal`) to avoid an IDF name clash.
- Committed `.exe`s and `__pycache__`; `test.py` belongs in `tools/`.
- Host test `test_drivers_trial1` fails at the IMU yaw assert (line ~207) since the on-robot `imu.cpp` fix; encoder/motor parts pass.
- Motors bench (3 Dec): TB6612 channel A drives the RIGHT motor, B the LEFT (wires unreachable) → handled in `pins.h`: `motor_pwm_left_gpio=21`, `mcp_left_in1/2_bit`=B4/B5, right = GPIO2 + B2/B3; `expander.h` uses `k_left_*`/`k_right_*` masks from pins; left encoder raw count is negative going forward → `geometry::encoder_sign_left = -1`, applied in `encoders_driver`. Deadband ≈0.06–0.07 duty both wheels, ~9,900 counts/s per unit duty, reversal 2 ticks, brake ~110 ms.
- `EspPwmOutput` maps LEDC timer = channel % 4, so servo-lift ch 4 shares timer 0 with the left motor (50 Hz vs 20 kHz clash), and `set_duty` after `force_low_immediate` re-inits at a hard-coded 20 kHz. Fix before the arm bench.
- WiFi debug telemetry is NOT in the arch doc (it only has TELEM over UART). Debug-only: `CONFIG_PERABOT_TELEM_WIFI` (perabot_hal/Kconfig) is set only by `sdkconfig.debug`, built in `build_debug/` with its own sdkconfig via **`tools/debug.sh`** (Windows: `debug.ps1`) (= `idf.py -B build_debug -D SDKCONFIG=build_debug/sdkconfig -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.debug;sdkconfig.wifi" ...`, then checks `CONFIG_PERABOT_TELEM_WIFI 1` before flashing). idf.py does NOT cache SDKCONFIG/SDKCONFIG_DEFAULTS: a bare `idf.py -B build_debug flash` reconfigured build_debug from the root radio-free sdkconfig on 4 Dec. Hotspot creds in git-ignored `sdkconfig.wifi`. The normal `build/` has zero WiFi code (checked with nm). WiFi components are always in perabot_hal PRIV_REQUIRES because IDF resolves REQUIRES before CONFIG_ values; the code is #if'd out. Robot can't use radio at the venue: final rehearsals use the normal build.
- Partition table: `partitions.csv` (CUSTOM, set in sdkconfig.defaults + sdkconfig since 3 Dec; before that IDF's 1 MB single-app+coredump table was used). Since 6 Dec two 3 MB OTA slots (was one 3 MB factory app), storage 9.6 MB. The apps/ benches have no OTA: uploaded, they run until the next reset, then the rollback returns to the last confirmed image.
- Sonar echo width (4 Dec): `EspCaptureTimer::on_hw_edge` (IRAM) uses the MCPWM hardware-latched `cap_value` ticks at the driver-reported resolution (S3 capture timer runs at APB 80 MHz, the 1 MHz request is ignored), Q32 conversion, spinlock-guarded vs SENSOR_IO. Before, it used ISR time (WiFi latency = cm errors) and read 64-bit fields unlocked. QTR edge-IRQ path (`inject_test_fall`) is still unlocked/non-IRAM: fix when the line driver is written.
- Task buttons (5 Dec): 2 capacitive touch modules on MCP23017 **B6/B7** (not push buttons on B0/B1). `pins.h` `mcp_btn_task1/2_bit` + `mcp_btn_active_high` (assumed TTP223 default HIGH = touched, check on the bench). Old benches in `apps/` still assume active-low.
- Wheel control (5 Dec, step 4b): `wheel_pi::step(target, meas_speed, meas_pos_m, dt)`: the "integral" is now the
  position error vs encoder distance (Harrison), not integrated speed. `encoders_driver` speed uses a fixed window
  (`tuning::encoder_speed_window_ticks` = 1; the old 4-tick-below-20-counts rule made full gains oscillate).
  `motor_driver` reverses a wheel only for > `tuning::motor_reverse_volts` (0.8 V) opposite, or a target the other
  way; smaller opposite commands give 0 V (fewer I2C dir handshakes than the arch doc's plain sign rule).
- Odometry (5 Dec, step 4c-1): `geometry.h` has per-wheel effective diameters (L 43.17, R 43.82 mm; nominal 45),
  track 121.2 mm (wheels moved 5 Dec: track now 123 mm by tape, effective value to recalibrate) and `imu_yaw_sign = -1` (BNO085 raw yaw is CW-positive). 4c-2 tape: 1 m drives within ~1 mm, so the mean diameter
  is fine. The ~3 deg/m CCW drift (both directions) is removed by heading + line hold; the IMU is not the cause
  (10-turn spin ends square). Old apps still pass yaw sign +1.
- Primitives (5 Dec, step 4c-2): drive_distance and turn follow a `trapezoid_profile` (time based, no slew);
  drive holds the start heading (omega = `tuning::heading_kp_per_s` x error, clamped), turn = profile rate + kp x
  error, done after `primitive_settle_s` in tolerance or `primitive_finish_timeout_s` (turn out of tol -> timed_out).
  Added `start_turn_by(pose, delta, rate, now, timeout)` (turns > 180 deg); `start_turn_to` wraps into it.
  `pose_estimator::set_wheel_scale(m/count L, R)`: distance from counts (heading still from the IMU).
  4c-2b: drive also holds the start LINE (ref heading leans by `line_kp_rad_per_m` x sideways offset, max 3 deg);
  turn tolerance 0.5 deg (1 deg let turns park ~0.7 deg over).
- Path following (5 Dec, step 5a, host sim only): `follow_path` now uses `path_follower::track` (own copy of the
  path, forward-only progress, lookahead 5-12 cm with speed, corner caps + braking pass with a one-lookahead lead,
  goal approach v <= min(sqrt(2ad), 4 d)). Corners > 30 deg (`tuning::path_sharp_corner_rad`) are stop + turn on
  the spot, not rounded: rounding 45 deg cut 13-20 mm vs ~1-1.5 cm margin after the 9 cm inflation (rulebook
  scores collisions). A* is 8-connected (45 deg corners, zig-zags on shallow slopes). Test: host_test/test_path_track.
  Floor-tested 5 Dec (5b). OPEN for step 6/7: turn-on-the-spot sweeps 10.5 cm (`max_safe_turn_in_place_radius_m`)
  but obstacles are inflated 9 cm, so a pivot on a corner point at the inflation edge can clip a cube by ~1.5 cm:
  the planner must keep pivot points >= 10.5 cm clear (or check them).
- Perception (5 Dec, step 6a, host sim only): `map_builder` = per-point pose from the shared `pose_history` (deskew),
  `occupancy_grid` evidence counts (hit +3, ray -1, occupied >= 5, rays keep 4 cm before their return, map range
  1.5 m, no mapping while turning > 1 rad/s until `lidar_point_time_offset_us` is calibrated). Test:
  host_test/test_map_builder (5 cubes, drive + spin: 0 false cells, 5.7 mm mean off surface; no deskew 6 false cells).
  Fixed: lidar_driver marks VALID points with flag 0x01 but deskew/scan_assembler/tests used 0x80 = invalid (so
  build_obstacle_summary ignored all test points, test_trial1_e2e's safety layer was blind); deskew/scan_assembler
  applied the LiDAR yaw offset twice (the driver already applies it via set_angle_calib: calibrate only there).
- 6b-3 standing map (5 Dec): the competition cubes are BLACK; the LiDAR echoes only near face-on black faces (1/5
  cubes seen standing still; white-faced 4/5, the 5th hidden, 0 phantom cells). User's plan: LiDAR first, add the
  ultrasonics if needed. The map was ~2 cm left: `lidar_pose` x/y refit from the 6b-2 spin log with
  tools/lidar_pose_spin.py = 7, 0 mm (was 9, 11 from 6b-1 tape; user trusts the spin fit). Range scale OPEN: cubes
  say ~2.5 % short, 6b-1's drive said 2.3 % long (maybe a constant offset). map_view's mean error is quantised by
  the 25 mm cells; fit faces from points.csv for mm-level numbers.
- 6b-4 moving map (5 Dec, PASSED): path past the cubes + 360 deg spin at 0.8 rad/s (under the 1 rad/s map gate).
  With 1.5 m map range a mapped black cube was ERASED during the spin: beams pass over black cubes past ~0.6 m (scan
  plane 7.8 cm vs 10 cm cube tops, LiDAR slightly tilted, user confirmed) and the wall echo behind cleared it.
  -> `tuning::map_max_range_m` 1.5 -> 0.6 (hits only within 0.6 m, further returns clear only to 0.6 m): 4/5 seen,
  0 phantom. The LiDAR is blind under 15 cm (`lidar_min_range_m`): a cube passed 12-14 cm away stays unmapped unless
  seen earlier -> ultrasonics (user's fallback plan). test_map_builder pins its far-cube cases to 1.5 m and adds a
  case at the robot's range.
- 7a planner on the host (5 Dec): pipeline = map snapshot -> `complete_cubes` (grows each cube-sized cluster to
  `trial1_cube_size_m` toward its unseen side; walls > 2 cubes left alone) -> `inflate_occupancy` (9 cm) ->
  `plan_astar_bounded` -> `smooth_path`. `tuning::map_latch_occupied`: once occupied, rays never clear a cell
  (rays grazing a black cube's edge hit the wall behind and eroded cube 1 from 6 to 3 cells in the real 6b-4 run;
  replayed with the latch: 8 cells, 0 false). host_test/test_planner embeds both real 6b-4 maps replayed with the
  latch: closest 8.8 / 9.6 cm to the true cubes (tyres need 7), pivots >= 12.4 cm (need 10.5). 10.5 cm inflation
  is WORSE (squeezes A* into detours, 2 pivots clipped at 9.5 cm): keep 9 cm; a pivot-clearance check in the
  planner is still open. test_map_builder's sim now stamps packets `lidar_point_time_offset_us` early like the real
  LiDAR (the old exact stamps made the no-gate spin case fail at 12.6 mm). The latch is not tested on the robot yet.
- 7b live planning bench (6 Dec, main.cpp, written + built, not yet on the floor): stand 3 s, 360 deg look-around at
  the start, PLAN task (MISSION slot, prio 8, core 0) plans on a snapshot (PERCEPT -> triple buffer every 200 ms),
  CTRL follows; while driving PLAN checks the rest of the path each snapshot (`first_blocked_point`) and replans
  (`update_path`). Goal (0.95, -0.15). New planning fns: `escape_start` (start inside the margin -> nearest free
  cell, robot pose prepended), `obstacle_clearance_m`, `smooth_path(..., pivot_rule*)` moves corners > 30 deg
  (stop + turn) 10.5 cm clear of the completed map (straightening otherwise parks them on the 9 cm margin edge:
  8.8 cm on map 233312). PLAN refuses (robot halts) if a turn point is still too close or a replan starts with a
  turn on the spot near a cube (the escape case). Map buffers (3 snapshots + 2 planner copies, ~25 KB) are
  heap_caps_malloc'd from PSRAM in app_main: internal DRAM overflowed by 496 B with them static (debug build).
  Plans go out as type 14 tag 255 (map_view.py + dashboard Bench view draw them).
  Run 1 (6 Dec, log 20261206_001026): stopped safely at (0.683, -0.138): cube 3 seen only as its corner cell, and
  complete_cubes grew a lone cell evenly both ways, half a cube onto seen-free cells 3.7 cm from the robot -> replan
  refused. Fixed: the cube box is placed over the fewest free cells (into the unseen side); test_planner replays that
  map (8.7 cm, replan accepted). WiFi lost most frames that run (305 CTRL gaps > 50 ms; robot rings dropped 0).
- 8a Trial 1 bench (6 Dec, main.cpp, written + built both variants, NOT yet on the floor). Rulebook 2.2: robot
  anywhere in the 25 cm START square at any heading; trial frame = dashboard arena frame (START outer corner, x across
  the 1.22 m field, y along 2.44 m); goal = maze entry through the door in the x = 1.22 wall, y 2.095-2.345
  (geometry.h trial1_*, from rulebook Figure 1: MEASURE the real arena). Sequence: 3 s still (LiDAR robot-frame
  points to PSRAM + sonar pings) -> PLAN `fit_start_corner` (far walls give the heading, near walls the position;
  near walls echo poorly: inside the LiDAR's 15 cm and black) -> else LiDAR heading + `fit_start_sonars` -> else
  the robot stays put. Estimator re-init with offset = heading - IMU yaw, arena map 50 x 99 (border walls fixed,
  door cells cleared), `plan_start_exit` (straight / partial turn with its sweep checked / straight: the gripper
  is at the rear, so it must not spin in the corner), look-around spin if `turn_clearance_m` (cubes-only map +
  exact wall lines, door = gap) allows, plan to the approach point (1.10, 2.22), drive with replans, turn to +x,
  straight to (1.275, 2.22). Sonars: echoes <= 20 cm, turn rate < 0.5 rad/s -> `add_point_hit` weight 2 (state 3,
  inflated as obstacles by inflate/A*, never grown by complete_cubes); F/FL/FR echo < 6 cm while driving forward
  -> stop, replan 0.6 s later (max 3). Telemetry: pose 37 (20 Hz), map_grid 47 from PLAN (1 Hz + each plan; 3 =
  completed or sonar-only), plan tag 255, marks tag 254. Host sim (test_trial1_start, 200 poses per case): every
  surface echoes 200/200 <= 1.3 mm; black walls (50 deg incidence, +-2.5 % range scale, 10-20 deg sonar beams) ~70-75 %
  localised, 0 wrong (> 15 mm / 1.5 deg), the rest refused. Key fixes on the way: contiguous near-wall stretches
  (cube faces lined up looked like a wall), near-wall evidence only within 0.5 m (a row of cubes), far walls in the
  LS with free offsets (heading only), sonar fix needs a unique optimum (12 mm margin), unknown beam width as a
  range interval, blind zone = silence, lost pings cost nothing. Cube completion refuses a box that covers more
  than 2 (need - 1) seen-free cells (ghost in open floor) and never grows onto the robot. A* came_from int16 (debug
  build DIRAM 24.5 KB left, 7b ran with ~27). OPEN: real arena wall colour/height; the sonar beam model; phantom
  sonar cells next to walls narrow the field; latched cells are never cleared.
- 8a+ fusion + never-stop (6 Dec, user request, written + built both variants, host-tested, NOT on the floor):
  sonars listen to 0.60 m (`sonar_max_range_m`, decide window 6.5 ms; the START fix still models <= 0.30 m via
  `sonar_start_fix_max_m`). SENSOR_IO runs `sonar_filter` (3 pings in a row agree within 3 cm after the sensor's own
  motion along the beam) -> PERCEPT fuses only confirmed echoes (`fuse_sonar_echo`: wall on the arc = dropped,
  occupied arc cell reinforced, else beside an occupied cell, else nearest-axis arc cell not LiDAR-free (ev <= -3);
  weight 5 <= 0.35 m, 2 beyond). Cubes complete only with a straight face (row/col run >= 4 cells or a straight
  diagonal >= 6 cm); PLAN keeps every completed box for the run (`s_trusted`, stamped into every completion). Speeds
  0.12 m/s path, 0.6 rad/s turns, 0.5 rad/s spins; front sonars slow it below 0.35 m. No halts except ABORT, dir
  fault, no LiDAR points: localisation retries 3x then guesses (LiDAR heading + sonar/centre); exit/plan/replan
  failures, timeouts and confirmed (streak >= 2) sonar stops < 6 cm -> phase `recover` (14): stand 0.6 s -> PLAN
  `plan_escape` (map + fresh sonar points, backing only along CTRL's straight 2 cm track) -> legs (sonar guard on
  getting closer) -> slow spin -> replan; no escape: back up the track <= 8 cm or wiggle 10 deg to the open side.
  Sonar stops leave a no-go disc (4 cm, 13 cm ahead, max 6) dropped oldest-first if no path; repeated plan failures
  relax inflation 9 -> 8 -> 7.5 cm and the turn need 10.5 -> 9.5 -> 9 cm. Debug build DIRAM 20 KB left.
  OPEN: the sonar arc model / weights, whether far (> 0.35 m) echoes add phantom cells, endless recover loops if the
  goal is truly unreachable (by design), spin has no sonar guard.
- 8a++ (6 Dec, after commit fcac8c3, built + host-tested, NOT on the floor): confirmed sonar echoes <= 0.25 m
  (`sonar_box_max_m`, weight 5) set `k_sonar_near`: such cells snapshot as cell_occupied, so cube completion grows
  them (sonars find cubes); farther sonar cells stay 3. `occupancy_grid::source_cells` -> record 47 **layer 1**
  (byte 9, was reserved0: 1 LiDAR, 2 sonar, 3 both) from PERCEPT 1 Hz; sonar echoes as record 14 tag 252 (confirmed)
  / 253 (raw), beam axis at range. Rerouting no longer spins 360: after an escape -> replan at once; a path leaving
  > 45 deg off the nose is faced first (phase `aim` 15, slow turn + 0.6 s sonar dwell, PLAN may replan meanwhile);
  2 failed plans in a row -> phase `scan` 16 (turn to goal bearing -45, sweep +90 at 0.4 rad/s); 3+ -> full spin.
  Sonar guard also on aim/scan turns. The start look-around (after the corner exit) is still a 360. Dashboard
  (fw-sync, uncommitted): Map tab checkboxes LiDAR cells / sonar cells / LiDAR pts / sonar echoes; Bench "sonar".
- Step 6b plan (agreed 5 Dec, NOT started; the user has 10 cm black cubes + a board): new bench in main/ = 5b path
  bench + LIDAR task + PERCEPT task (map_builder fed the shared pose_history written by CTRL), telem type 13 map rows
  + type 14 points (telem_rx.py already decodes them, viewer tools/map_view.py --cubes). Sub-steps, one at a time:
  (1) LiDAR angle + position check against a flat wall (new tools/lidar_calib.py) -> set_angle_calib / lidar_pose;
  (2) `lidar_point_time_offset_us` from a spin test (wall must stay put while spinning);
  (3) standing map, cubes taped at known spots, score with map_view --cubes (targets: false 0, all seen, <= 12 mm);
  (4) moving map: dogleg path + spin. geometry.h lidar/body/sonar values are guesses the user confirmed as roughly
  right; a designer top-view (CAD) image is coming to refine lidar_pose, outline, sweep radius, sonar poses. Scan
  height still needs a ruler/side view.
- Governor (found 5 Dec, NOT changed, needs a redesign before it is used): direction-blind. Any LiDAR sector or
  sonar (incl. the side ones, 6 cm off centre) <= 14 cm latches a stop; < 35 cm scales wheel targets down to 20 %
  (breaks path tracking). In a Trial 1 corridor the side sonars read ~3 cm. test_trial1_e2e now needs 40 s, not 15.
- Bench tasks use `vTaskDelay`-style loops, not the GPTimer + notify the arch specifies (fine for benches; `system/` must use GPTimer).
