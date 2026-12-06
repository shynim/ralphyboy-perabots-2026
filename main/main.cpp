// L2 step 8a: Trial 1 on the real field (rulebook 2.2). The robot stands anywhere in the 25 cm START square (bottom
// left corner of Section 1), at any heading. It finds where it is from the walls, leaves the corner without spinning
// there, maps the field while it drives, plans round the cubes and drives through the door into the maze entry.
// Trial 1 frame (= dashboard arena frame): origin at the START square's outer corner, x across the field (the
// door is in the x = 1.22 wall), y along it (2.44 m). ABORT (GPIO0) stops everything.
//
// Sequence (button 2 / B7: tap to pick task 1, hold 1 s to confirm; hold again after DONE / a stop to rerun):
//   rest     2 s hands off
//   localise 3 s still: LiDAR points (robot frame) + sonar pings. PLAN fits the START corner (corner_fit): the far
//            walls give the heading, the near walls the position; if the near walls do not echo (black walls),
//            the sonars give the position at the LiDAR heading. Nothing safe found: it stands 3 s more and tries
//            again (3 tries), then goes on from its best guess (slowly, the sonars watching).
//            The pose estimator is then set to that pose (heading offset = pose - IMU yaw) and mapping starts on the
//            arena grid (border walls fixed, the door left open).
//   map      1 s still, mapping
//   exit     plan_start_exit: straight move, maybe a partial turn (its sweep checked), straight move, until the
//            centre is 11.5 cm from both start walls (turning on the spot sweeps 10.5 cm; the gripper is at the rear)
//   look     PLAN checks the map round the robot; if clear, a 360 deg look-around (black cubes echo face-on only)
//   plan     PLAN: complete_cubes (only LiDAR-confirmed cells are grown, never onto open floor) -> inflate 9 cm
//            (sonar-only cells too) -> A* to the approach point (1.10, 2.22) -> smooth_path (pivots 10.5 cm clear)
//   drive    follow the path at 0.12 m/s (slower when a front sonar hears something near); PLAN re-checks it on
//            every snapshot and replans when it is blocked; a confirmed front sonar echo under 6 cm -> recover
//   recover  the robot never just stops (8a+). Stop, wait for fresh sonars, PLAN finds a way to a spot where a full
//            turn is clear (planning::plan_escape: straight / partial turn / straight against the map + fresh sonar
//            echoes; backing up only along its own straight track) -> slow look-around spin -> replan. No escape:
//            back up the track, or turn 10 deg toward the side the sonars say is open, and ask again. A sonar stop
//            leaves a no-go mark where it got stuck, so the replan goes another way (marks are dropped again,
//            oldest first, if no path exists with them). Plans that keep failing relax the margins a little.
//   door     turn to +x, drive straight through the door to the goal (1.275, 2.22) = the maze entry zone
//   settle   1 s still, then the summary
// Ultrasonics (60 cm): they localise in the START square (sound does not care about colour; echoes <= 30 cm), slow
// the robot down, stop it, and map. A ping is used only when 3 in a row agree (perception::sonar_filter: spikes are
// dropped); the confirmed echo is fused with the LiDAR map (fuse_sonar_echo: a wall on the beam arc explains it, an
// object the LiDAR already has takes it, arc cells the LiDAR saw through are not used). Cells only the sonars saw
// are cell_unconfirmed (3): obstacles to the planner, never grown into cubes.
// Cubes: a LiDAR group is completed to a 10 cm cube only when a straight face of it was seen (the back is then a
// cube behind that face); such a box is kept for the rest of the run (never removed, even if later views disagree).
//
// CTRL (core 1, 5 ms): encoders, IMU -> pose_estimator -> shared pose_history -> primitives -> wheel_pi x2 -> motors;
//   path record (type 12) every tick, pose (type 37, trial frame) at 20 Hz.
// LIDAR (core 0, 5 ms): lidar_driver -> sectors (triple buffer).
// PERCEPT (core 0, 5 ms): localise: sectors -> robot-frame points (PSRAM). Then sectors -> map_builder, sonar echoes
//   -> add_point_hit; snapshots to PLAN every 200 ms; map rows (type 13) every 2 s and the points used (type 14).
// PLAN (core 0, 20 ms, prio_mission): localisation, look check, plans (type 14 tag 255), marks (type 14 tag 254:
//   start, its heading, approach, goal), the map with completed cubes (type 47, 3 = inferred) every second.
// SENSOR_IO (core 0): sole I2C owner: dir_request -> port B -> dir_applied, STBY, 5 sonars (F, L, R, F, FL, FR, one
//   ping at a time), touch button 2 on B7.
// IMU (core 0, 5 ms): BNO085 UART-RVC -> mailbox. TELEM (core 0): WiFi to the dashboard / telem_rx.py + UART text.
// Dashboard: Map tab (Trial 1 field: map, completed cubes, plan, start, goal, pose) and Bench tab.
// LEDs (WS2812 chain on GPIO 42, driven from TELEM): self-test at boot and on a short touch of button 1 while idle
//   (index 0 red, 1 green, 2 blue for 3 s = which LED is which; then red, green, blue, white on all), then the bench
//   state on every LED: idle blue (breathing), starting yellow, moving green, recover orange (blinking), done white,
//   stopped red (blinking).
// OTA (debug build): tools/ota.py uploads a new image over the hotspot while the robot is idle (waiting / done /
//   stopped); it is confirmed once WiFi and the OTA server are up again, else the next reboot goes back to the old
//   one. Touch button 1 (B6) held 3 s while idle boots the other slot (e.g. from the radio-free competition build
//   back to the debug build, no cable).

#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>

#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "astar.h"
#include "capture.h"
#include "clock.h"
#include "corner_fit.h"
#include "cube_complete.h"
#include "encoders.h"
#include "escape.h"
#include "expander.h"
#include "geometry.h"
#include "imu.h"
#include "i2c.h"
#include "lidar.h"
#include "mailbox.h"
#include "map_builder.h"
#include "motors.h"
#include "occupancy.h"
#include "ota.h"
#include "pcnt.h"
#include "pins.h"
#include "pose_estimator.h"
#include "pose_history.h"
#include "primitives.h"
#include "pwm.h"
#include "rmt.h"
#include "sonar.h"
#include "sonar_fusion.h"
#include "spsc_ring.h"
#include "start_exit.h"
#include "telem.h"
#include "timing.h"
#include "triple_buffer.h"
#include "tuning.h"
#include "types.h"
#include "uart.h"
#include "udp_link.h"
#include "units.h"
#include "wheel_pi.h"

enum class bench_phase : uint8_t {
    waiting = 0, rest = 1, localise = 2, locating = 3, map = 4, exit = 5, look = 6, spin = 7, plan = 8, drive = 9,
    door = 10, settle = 11, done = 12, halted = 13, recover = 14, aim = 15, scan = 16
};

namespace {

namespace pins = perabot::config::pins;
namespace geometry = perabot::config::geometry;
namespace timing = perabot::config::timing;
namespace tuning = perabot::config::tuning;
namespace core = perabot::core;
namespace hal = perabot::hal;
namespace drivers = perabot::drivers;
namespace perception = perabot::perception;
namespace planning = perabot::planning;

constexpr const char* k_tag = "l2_trial1";
constexpr uint32_t k_ctrl_period_ms = 5u;
constexpr uint32_t k_io_wait_ms = 5u;              // SENSOR_IO also wakes on its own every 5 ms
constexpr uint64_t k_ctrl_late_us = 6000ull;
constexpr uint64_t k_io_late_us = 10000ull;
constexpr uint32_t k_imu_period_ms = 5u;           // RVC sends every 10 ms; polling at 5 ms keeps timestamps tight
constexpr uint64_t k_imu_late_us = 10000ull;
constexpr size_t k_imu_uart_rx_bytes = 1024u;
constexpr uint32_t k_lidar_period_ms = 5u;
constexpr uint64_t k_lidar_late_us = 10000ull;
constexpr size_t k_lidar_uart_rx_bytes = 2048u;
constexpr uint32_t k_percept_period_ms = 5u;
constexpr uint64_t k_percept_late_us = 20000ull;
constexpr uint32_t k_glitch_filter_ns = 1000u;
constexpr uint8_t k_mcp_gpiob_reg = 0x13u;         // MCP23017 GPIOB: touch buttons B6/B7 (pins::mcp_btn_*)
constexpr size_t k_sonars = geometry::sonar_count;

#if defined(CONFIG_PERABOT_TELEM_WIFI)
constexpr const char* k_ssid = CONFIG_PERABOT_TELEM_WIFI_SSID;
constexpr const char* k_password = CONFIG_PERABOT_TELEM_WIFI_PASSWORD;
#else
constexpr const char* k_ssid = "";
constexpr const char* k_password = "";
#endif

// ---------------------------------------------------------------- sequence
constexpr uint64_t k_first_rest_us = 2000000ull;  // after the LiDAR is up: hands off before anything starts
constexpr uint64_t k_btn2_tap_max_us = 600000ull;     // released sooner = a tap (next task)
constexpr uint64_t k_btn2_hold_us = 1000000ull;       // held this long = confirm
constexpr uint64_t k_spinup_min_us = 1500000ull;      // LiDAR motor on -> at least this before the run starts
constexpr uint64_t k_spinup_timeout_us = 10000000ull; // rpm still out of band: give up, back to idle
constexpr uint64_t k_localise_us = 3000000ull;    // standing scan + sonar pings for the START fix
constexpr uint64_t k_locate_wait_us = 5000000ull; // PLAN's answer (fits take < 1 s)
constexpr uint64_t k_map_still_us = 1000000ull;   // mapping still before the first move
constexpr uint64_t k_look_wait_us = 2000000ull;
constexpr uint64_t k_settle_us = 1000000ull;
constexpr float k_drive_mps = 0.12f;              // slow: more pings per cm, gentler stops (user, 6 Dec)
constexpr float k_exit_mps = 0.07f;
constexpr float k_door_mps = 0.10f;
constexpr float k_turn_radps = 0.6f;              // corners; + heading correction stays well under the 1.0 map gate
constexpr float k_spin_radps = 0.5f;              // look-around spins: slow, more LiDAR and sonar per degree
constexpr float k_recover_mps = 0.05f;            // recovery moves
constexpr float k_recover_turn_radps = 0.4f;
constexpr float k_wiggle_rad = 0.1745f;           // no escape found: turn 10 deg toward the open side and ask again
constexpr uint64_t k_recover_still_us = 600000ull;  // stopped this long before asking (fresh sonar pings)
constexpr uint64_t k_escape_wait_us = 2000000ull;
constexpr uint8_t k_max_loc_tries = 3u;
// Rerouting turns only where it needs to look (no blind 360): a new path that leaves more than this off the nose is
// faced first with a slow turn, then the robot waits so the front sonars confirm the way before it drives.
constexpr float k_aim_min_rad = 0.7854f;          // = the tracker's own turn-on-the-spot threshold (path_follower)
constexpr uint64_t k_aim_dwell_us = 600000ull;    // 3 front pings / 2 side-front pings agree in this
constexpr float k_scan_half_rad = 0.7854f;        // plans keep failing: sweep the front sonars +-45 deg toward the goal
static_assert(k_turn_radps < tuning::map_max_turn_rate_radps, "turns would stop the mapping");
constexpr float k_spin_rad = 2.0f * core::k_pi;
constexpr uint64_t k_move_timeout_us = 10000000ull;
constexpr uint64_t k_path_timeout_us = 40000000ull;
constexpr uint64_t k_spin_timeout_us = 20000000ull;  // 7 s of profile + margin
constexpr uint64_t k_plan_wait_us = 3000000ull;    // CTRL gives up on a plan after this

// Trial 1 field (geometry.h): plan to the approach point, then straight through the door to the goal.
constexpr float k_approach_x_m = geometry::trial1_approach_x_m;
constexpr float k_goal_x_m = geometry::trial1_goal_x_m;
constexpr float k_goal_y_m = geometry::trial1_goal_y_m;
constexpr uint64_t k_replan_gap_us = 400000ull;    // at most one replan per this
constexpr uint32_t k_plan_period_ms = 20u;
constexpr uint32_t k_astar_budget = 8000u;         // expanded nodes (4950 cells)
constexpr float k_escape_max_m = 0.12f;            // a start inside the margin backs out to a free cell this close
constexpr float k_point_step_m = 0.025f;
constexpr uint64_t k_map_send_period_us = 1000000ull;  // type 47 (completed map) from PLAN

constexpr float k_cell_m = geometry::trial1_grid_cell_m;
constexpr float k_origin_x_m = geometry::trial1_grid_origin_x_m;
constexpr float k_origin_y_m = geometry::trial1_grid_origin_y_m;
constexpr uint8_t k_cols = geometry::trial1_grid_cols;
constexpr uint8_t k_rows = geometry::trial1_grid_rows;
static_assert(static_cast<size_t>(k_cols) * k_rows <= tuning::max_grid_cells, "map too big");
static_assert(k_cols <= core::k_telem_map_row_cells, "map row too wide for a record");
// A sector is used once the pose at its newest point's time + offset exists: CTRL writes a pose every 5 ms.
constexpr uint64_t k_pose_margin_us = 10000ull;
constexpr uint64_t k_snapshot_period_us = 2000000ull;  // map rows to telemetry (the Bench view)
constexpr uint64_t k_plan_snap_period_us = 200000ull;  // map snapshots to PLAN
constexpr uint16_t k_rows_per_tick = 8u;          // map rows sent per PERCEPT tick
constexpr size_t k_sector_queue = 4u;
constexpr float k_no_slew_duty_per_s = 1000.0f;   // wheel_pi owns the voltage; no extra filter in the driver

// Localisation: standing scan points (robot frame) kept in PSRAM, the corner fit reads them all.
constexpr size_t k_loc_points = 8000u;
constexpr float k_loc_max_range_m = 3.0f;
constexpr size_t k_sonar_keep = 16u;               // pings per sonar kept for the START fix (median)

// Ultrasonic mapping and safety.
constexpr float k_sonar_map_max_turn_radps = 0.5f;
constexpr float k_sonar_stop_m = 0.06f;            // confirmed F / FL / FR echo this close driving forward: recover
constexpr float k_sonar_turn_guard_m = 0.035f;     // ... any front / side echo this close during a recovery turn
constexpr uint8_t k_sonar_stop_streak = 2u;        // pings in a row that agree (one spike never stops the robot)
constexpr float k_sonar_slow_from_m = 0.35f;       // front echo nearer than this: drive slower ...
constexpr float k_sonar_slow_min = 0.35f;          // ... down to this fraction of the speed at the stop distance
constexpr uint32_t k_sonar_fresh_ms = 200u;           // stop / guard decisions: newest ping only
// Slow-down: the side-front sonars ping every 300 ms, so an echo is held until the sensor's next ping (it dropped
// out between pings with the 200 ms window: 6 Dec run, speed jumped 0.12 <-> 0.05 every 0.3 s). The factor then moves
// at a limited rate: down fast enough to brake, up gently.
constexpr uint32_t k_sonar_hold_ms = static_cast<uint32_t>(timing::stale_sonar_us / 1000ull);
constexpr float k_slow_down_per_s = 2.0f;         // 1 -> 0.35 in ~0.33 s (0.12 m/s: ~0.24 m/s^2)
constexpr float k_slow_up_per_s = 0.5f;           // 0.35 -> 1 in ~1.3 s
constexpr float k_sonar_stop_min_remaining_m = 0.15f;  // not at the very end (the door is open there)
// Getting unstuck.
constexpr size_t k_trail_n = 64u;                  // CTRL's own track, a point every 2 cm (backing up follows it)
constexpr float k_trail_step_m = 0.02f;
constexpr float k_back_max_m = 0.15f;
constexpr size_t k_max_nogo = 6u;                  // no-go marks where the robot got stuck
constexpr float k_nogo_ahead_m = 0.13f;            // ... this far ahead of it
constexpr float k_nogo_radius_m = 0.04f;
constexpr size_t k_max_trusted = 16u;              // completed cubes kept for the run
constexpr uint16_t k_escape_points = 400u;
perabot::control::wheel_pi_gains wheel_gains() {
    perabot::control::wheel_pi_gains g{};
    g.kp = tuning::wheel_pi_kp;
    g.ki = tuning::wheel_pi_ki;
    g.ks_v = tuning::wheel_ff_ks;
    g.kv_v_per_mps = tuning::wheel_ff_kv;
    g.ka_v_per_mps2 = tuning::wheel_ff_ka;
    g.max_volts = tuning::motor_rail_volts;
    g.max_integrator_volts = tuning::wheel_pi_max_integrator_volts;
    g.reverse_freeze_s = tuning::wheel_pi_reverse_freeze_s;
    return g;
}

// As the 5b path bench, except the turn rate (mapping needs <= 1 rad/s).
perabot::control::primitive_config primitive_cfg() {
    perabot::control::primitive_config c{};
    c.track_width_m = geometry::wheel_track_m;
    c.max_linear_mps = tuning::max_wheel_speed_mps;
    c.max_angular_radps = k_turn_radps;
    c.linear_accel_mps2 = tuning::max_accel_mps2;
    c.angular_accel_radps2 = tuning::turn_accel_radps2;
    c.dist_tolerance_m = tuning::path_goal_tol_m;
    c.yaw_tolerance_rad = tuning::turn_heading_tol_rad;
    c.lookahead_m = tuning::pursuit_lookahead_max_m;
    c.default_timeout_us = 15000000ull;
    c.heading_kp_per_s = tuning::heading_kp_per_s;
    c.max_heading_corr_radps = tuning::max_heading_corr_radps;
    c.settle_s = tuning::primitive_settle_s;
    c.finish_timeout_s = tuning::primitive_finish_timeout_s;
    c.line_kp_rad_per_m = tuning::line_kp_rad_per_m;
    c.max_line_corr_rad = tuning::max_line_corr_rad;
    c.path_lookahead_min_m = tuning::pursuit_lookahead_min_m;
    c.max_lat_accel_mps2 = tuning::path_max_lat_accel_mps2;
    c.path_goal_gain_per_s = tuning::path_goal_gain_per_s;
    c.path_sharp_corner_rad = tuning::path_sharp_corner_rad;
    return c;
}

// A path from PLAN to CTRL (triple buffer: PLAN writes, CTRL reads; seq 0 = nothing yet).
struct plan_msg {
    uint32_t seq;
    bool ok;                 // false: no safe path (CTRL stops)
    uint16_t n;
    float x_m[tuning::max_path_points];
    float y_m[tuning::max_path_points];
};


float s_path_x[tuning::max_path_points];   // CTRL's copy of the path it follows
float s_path_y[tuning::max_path_points];

// The START fix, PLAN -> CTRL.
struct loc_result {
    uint32_t seq;
    bool ok;
    bool by_sonar;           // heading from the LiDAR, position from the sonars
    float x_m;
    float y_m;
    float angle_rad;
};

// The way out of the START corner, PLAN -> CTRL (computed on the ESP32 with the fix).
struct exit_msg {
    uint32_t seq;
    planning::start_exit way;
};

// A way to a spot where a full turn is clear, PLAN -> CTRL (answer to s_escape_request).
struct escape_msg {
    uint32_t seq;
    planning::escape_plan way;
};

// Where the robot got stuck, CTRL -> PLAN: a no-go mark for the next plans.
struct nogo_msg {
    uint32_t seq;
    float x_m;
    float y_m;
};

// A sonar ping for PERCEPT: the sample, whether the filter confirmed it, and the sensor's pose at the ping.
struct sonar_ping {
    core::sonar_sample smp;
    bool confirmed;
    float sx_m;
    float sy_m;
    float axis_rad;
    float turn_rate_radps;
};

// ---------------------------------------------------------------- shared state
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE s_sonar_mux = portMUX_INITIALIZER_UNLOCKED;
void crit_enter(void* ctx) { portENTER_CRITICAL(static_cast<portMUX_TYPE*>(ctx)); }
void crit_exit(void* ctx) { portEXIT_CRITICAL(static_cast<portMUX_TYPE*>(ctx)); }

hal::EspSystemClock s_clock;
hal::EspUdpLink s_link;
bool s_link_ok = false;
hal::EspRmtPixels s_pixels;                    // TELEM only
std::atomic<uint32_t> s_led_test{0u};          // SENSOR_IO -> TELEM: run the LED self-test again
// One-shot LED animations on index 0 (setup feedback).
enum class led_event : uint8_t { none = 0, task1 = 1, task2 = 2, task3 = 3, confirm = 4, refused = 5 };
hal::EspOtaServer s_ota;                       // debug builds: uploads over WiFi (tools/ota.py)
std::atomic<bool> s_ota_allow{true};           // CTRL -> OTA: the robot is idle (motors off), uploads allowed
hal::EspI2cBus s_i2c;
hal::EspPwmOutput s_pwm_left;
hal::EspPwmOutput s_pwm_right;
hal::EspPcntCounter s_pcnt_left;
hal::EspPcntCounter s_pcnt_right;
hal::EspUartSource s_imu_uart;
hal::EspUartSource s_lidar_uart;
hal::EspPwmOutput s_lidar_pwm;
hal::EspCaptureTimer s_echo[k_sonars];
drivers::expander_driver s_expander;
drivers::motor_driver s_motors;
drivers::encoders_driver s_encoders;
drivers::imu_driver s_imu;
drivers::lidar_driver s_lidar;
drivers::sonar_array_driver s_sonars;          // SENSOR_IO only
perabot::control::wheel_pi s_pi_left;
perabot::control::wheel_pi s_pi_right;
perabot::control::primitives s_prim;
perabot::estimation::pose_estimator s_est;
perabot::estimation::pose_history s_hist;      // CTRL writes, PERCEPT / PLAN read (lock-free)
perception::map_builder s_map;                 // PERCEPT only
core::map_snapshot s_snap;                     // PERCEPT only
core::lidar_sector s_queue[k_sector_queue];    // PERCEPT only: sectors waiting for their poses

core::mailbox<core::dir_request> s_dir_req;
core::mailbox<core::dir_applied> s_dir_applied;
core::mailbox<core::imu_sample> s_imu_mbox;
core::mailbox<loc_result> s_loc_mbox;          // PLAN -> CTRL
core::mailbox<exit_msg> s_exit_mbox;           // PLAN -> CTRL
core::mailbox<escape_msg> s_escape_mbox;       // PLAN -> CTRL
core::mailbox<nogo_msg> s_nogo_mbox;           // CTRL -> PLAN
core::triple_buffer<core::lidar_sector> s_sectors;
core::spsc_ring<sonar_ping, 16> s_sonar_ring;  // SENSOR_IO -> PERCEPT (mapping)
perception::sonar_filter s_sonar_filter;       // SENSOR_IO only
// Map buffers in PSRAM (allocated once in app_main, before the tasks): they would not fit internal RAM.
core::triple_buffer<core::map_snapshot>* s_snaps = nullptr;  // PERCEPT -> PLAN
core::triple_buffer<plan_msg>* s_plans = nullptr;            // PLAN -> CTRL
float* s_loc_x = nullptr;                      // PERCEPT writes while localising, PLAN reads after (robot frame)
float* s_loc_y = nullptr;
std::atomic<uint32_t> s_loc_n{0u};
// Sonar pings while localising (SENSOR_IO writes under s_sonar_mux, PLAN reads after): echo ranges, and pings.
float s_loc_sonar_m[k_sonars][k_sonar_keep];
uint8_t s_loc_sonar_echoes[k_sonars];
uint8_t s_loc_sonar_pings[k_sonars];

std::atomic<bool> s_stby_want{false};
// Task select (button 2): SENSOR_IO counts taps (< 0.6 s) and holds (>= 1 s); CTRL picks / confirms when idle.
std::atomic<uint32_t> s_btn2_taps{0u};
std::atomic<uint32_t> s_btn2_holds{0u};
std::atomic<bool> s_lidar_on{false};         // CTRL -> LIDAR: motor on (off at power-on and when idle)
std::atomic<bool> s_sonar_on{false};         // CTRL -> SENSOR_IO: ping the sonars (off at power-on and when idle)
std::atomic<uint32_t> s_led_event{0u};       // CTRL -> TELEM: (count << 4) | led_event kind
std::atomic<bool> s_tasks_ok{true};          // app_main -> TELEM: false = a task could not be created
void post_led_event(led_event e) {
    const uint32_t old = s_led_event.load();
    s_led_event.store((((old >> 4) + 1u) << 4) | static_cast<uint32_t>(e));
}
std::atomic<bool> s_collect{false};          // CTRL -> PERCEPT, SENSOR_IO: gather the START fix data
std::atomic<uint32_t> s_loc_request{0u};     // CTRL -> PLAN: fit the START corner now
std::atomic<bool> s_loc_last_try{false};     // CTRL -> PLAN: no fix this time = go on from the best guess
std::atomic<uint32_t> s_escape_request{0u};  // CTRL -> PLAN: find a way to a spot where a full turn is clear
std::atomic<uint32_t> s_escape_back_mm{0u};  // CTRL -> PLAN: how far it may back up (straight along its track)
std::atomic<bool> s_mapping{false};          // CTRL -> PERCEPT: add sectors and sonar echoes to the map
std::atomic<uint32_t> s_map_epoch{0u};       // CTRL -> PERCEPT: a new run, start a new map
std::atomic<uint32_t> s_plan_request{0u};    // CTRL -> PLAN: plan from the robot now, on a newer snapshot
std::atomic<uint32_t> s_look_request{0u};    // CTRL -> PLAN: is a spin on the spot clear of the map here?
std::atomic<uint32_t> s_look_answer{0u};     // PLAN -> CTRL: request number << 1 | ok
std::atomic<bool> s_driving{false};          // CTRL -> PLAN: following its path, check it and replan
std::atomic<uint8_t> s_phase{0u};            // CTRL -> PLAN (its records)
std::atomic<uint32_t> s_lidar_rpm_x10{0u};   // LIDAR -> CTRL: start only with the motor in its band
std::atomic<uint32_t> s_sonar_mm[k_sonars];  // SENSOR_IO -> CTRL: newest echo (0 = none)
std::atomic<uint32_t> s_sonar_ms[k_sonars];  // ... and when (ms since boot)
std::atomic<uint8_t> s_sonar_streak[k_sonars];  // ... and how many pings in a row agree (sonar_filter)
TaskHandle_t s_sensor_io_handle = nullptr;

core::telem_channel s_ch_ctrl{core::task_id::task_ctrl};
core::telem_channel s_ch_io{core::task_id::task_sensor_io};
core::telem_channel s_ch_imu{core::task_id::task_imu};
core::telem_channel s_ch_lidar{core::task_id::task_lidar};
core::telem_channel s_ch_percept{core::task_id::task_percept};
core::telem_channel s_ch_telem{core::task_id::task_telem};
core::telem_channel s_ch_plan{core::task_id::task_mission};
core::telem_channel* const s_channels[] = {&s_ch_ctrl, &s_ch_io, &s_ch_imu, &s_ch_lidar, &s_ch_percept, &s_ch_plan, &s_ch_telem};

TickType_t ticks_at_least_one(uint32_t ms) {
    const TickType_t t = pdMS_TO_TICKS(ms);
    return (t > 0) ? t : 1;
}
// Per-task loop health over one stats window; owned by that task only.
struct loop_window {
    uint32_t max_exec_us = 0u;
    uint32_t max_jitter_us = 0u;
    uint32_t late = 0u;
    uint32_t max_period_us = 0u;
    uint32_t items = 0u;       // per task: CTRL cycles, IMU samples, LIDAR sectors, PERCEPT sectors mapped
    uint32_t max_age_us = 0u;  // per task: CTRL imu age, IMU sample age, PERCEPT sector age when mapped
    uint32_t extra = 0u;       // per task: IMU max gap between samples, LIDAR rpm x10
    uint64_t window_start_us = 0ull;

    void age(uint64_t age_us) {
        if (age_us > max_age_us) max_age_us = static_cast<uint32_t>(age_us);
    }

    void record(uint64_t period_us, uint64_t nominal_us, uint64_t late_us, uint64_t exec_us, bool late_only = false) {
        uint64_t jitter = 0ull;
        if (period_us > nominal_us) {
            jitter = period_us - nominal_us;
        } else if (!late_only) {
            jitter = nominal_us - period_us;
        }
        if (exec_us > max_exec_us) max_exec_us = static_cast<uint32_t>(exec_us);
        if (period_us > max_period_us) max_period_us = static_cast<uint32_t>(period_us);
        if (jitter > max_jitter_us) max_jitter_us = static_cast<uint32_t>(jitter);
        if (period_us > late_us) ++late;
    }

    bool due(uint64_t now_us) const { return now_us - window_start_us >= timing::telem_stats_period_us; }

    void publish(uint64_t now_us, core::telem_channel& ch) {
        core::telem_loop_stats st{};
        st.max_exec_us = max_exec_us;
        st.max_jitter_us = max_jitter_us;
        st.late_count = late;
        st.ring_dropped = ch.dropped();
        st.stack_free_bytes = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
        st.max_period_us = max_period_us;
        st.items = items;
        st.max_age_us = max_age_us;
        st.extra = extra;
        (void)ch.push(now_us, core::telem_record_type::loop_stats, &st, sizeof(st));
        *this = loop_window{};
        window_start_us = now_us;
    }
};

void push_health(core::telem_channel& ch, uint64_t now_us, const core::health_report& rep) {
    core::telem_device_health h{};
    h.dev_id = static_cast<uint8_t>(rep.dev_id);
    h.state = static_cast<uint8_t>(rep.state);
    h.error_count = rep.error_count;
    h.drop_count = rep.drop_count;
    h.last_sample_age_us = (rep.last_sample_us > 0ull && now_us >= rep.last_sample_us)
                               ? static_cast<uint32_t>(now_us - rep.last_sample_us)
                               : 0u;
    (void)ch.push(now_us, core::telem_record_type::device_health, &h, sizeof(h));
}

constexpr float k_m_per_count_l = core::k_pi * geometry::wheel_diameter_left_m / geometry::encoder_cpr_left;
constexpr float k_m_per_count_r = core::k_pi * geometry::wheel_diameter_right_m / geometry::encoder_cpr_right;

// "+123.4" from tenths, for the 48-byte summary lines (no %f in them).
void fmt_tenths(char* buf, size_t n, int32_t t) {
    std::snprintf(buf, n, "%c%" PRId32 ".%" PRId32, t < 0 ? '-' : '+', std::abs(t) / 10, std::abs(t) % 10);
}

bool lidar_rpm_ok() {
    const float rpm = static_cast<float>(s_lidar_rpm_x10.load()) * 0.1f;
    return rpm >= tuning::lidar_rpm_min_ok && rpm <= tuning::lidar_rpm_max_ok;
}

const char* phase_name(bench_phase ph) {
    switch (ph) {
        case bench_phase::exit: return "exit";
        case bench_phase::spin: return "spin";
        case bench_phase::drive: return "path";
        case bench_phase::door: return "door";
        case bench_phase::recover: return "recover";
        case bench_phase::aim: return "aim";
        case bench_phase::scan: return "scan";
        default: return "move";
    }
}

// CTRL's own track (trial frame), a point every k_trail_step_m: the way back is known free.
float s_trail_x[k_trail_n];
float s_trail_y[k_trail_n];
size_t s_trail_head = 0u;  // next slot
size_t s_trail_len = 0u;

void trail_clear() {
    s_trail_head = 0u;
    s_trail_len = 0u;
}

void trail_add(const core::pose& p) {
    if (s_trail_len > 0u) {
        const size_t last = (s_trail_head + k_trail_n - 1u) % k_trail_n;
        if (std::hypot(p.x_m - s_trail_x[last], p.y_m - s_trail_y[last]) < k_trail_step_m) return;
    }
    s_trail_x[s_trail_head] = p.x_m;
    s_trail_y[s_trail_head] = p.y_m;
    s_trail_head = (s_trail_head + 1u) % k_trail_n;
    if (s_trail_len < k_trail_n) ++s_trail_len;
}

// How far the robot can back up in a straight line along its own track (the rear has no sensor): track points
// behind it within 2.5 cm of the line, newest first, until the track turns away.
float trail_back_m(const core::pose& p) {
    const float c = std::cos(p.angle_rad);
    const float s = std::sin(p.angle_rad);
    float limit = 0.0f;
    for (size_t k = 0u; k < s_trail_len; ++k) {
        const size_t i = (s_trail_head + k_trail_n - 1u - k) % k_trail_n;
        const float dx = s_trail_x[i] - p.x_m;
        const float dy = s_trail_y[i] - p.y_m;
        const float behind = -(dx * c + dy * s);
        const float side = std::fabs(-dx * s + dy * c);
        if (behind < 0.01f && limit == 0.0f) continue;  // points ahead (after an earlier back-up) or under it
        if (side > 0.025f || behind < limit - 0.02f) break;
        limit = std::fmax(limit, behind);
        if (limit >= k_back_max_m) return k_back_max_m;
    }
    return limit;
}

// Newest echo of a sonar in metres if no older than max_age_ms and at least `streak` pings agree, else NAN.
float sonar_m(uint8_t id, uint32_t now_ms, uint8_t streak, uint32_t max_age_ms = k_sonar_fresh_ms) {
    const uint32_t mm = s_sonar_mm[id].load();
    if (mm == 0u || now_ms - s_sonar_ms[id].load() > max_age_ms || s_sonar_streak[id].load() < streak) {
        return NAN;
    }
    return static_cast<float>(mm) * 0.001f;
}

// ---------------------------------------------------------------- CTRL (core 1)
void ctrl_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t tick = 0u;

    bench_phase ph = bench_phase::waiting;
    uint32_t run = 0u;
    uint64_t phase_start_us = 0ull;
    uint64_t run_start_us = 0ull;
    bool localised = false;
    bool by_sonar = false;
    planning::start_exit way{};
    uint8_t exit_leg = 0u;        // next exit leg: 0 first move, 1 turn, 2 second move
    uint8_t door_leg = 0u;        // 0 turning to +x, 1 driving through
    uint32_t look_req = 0u;
    bool plan_asked = false;
    uint64_t plan_ask_after_us = 0ull;
    float max_cross_m = 0.0f;
    float turned_rad = 0.0f;      // summed tick by tick during the spin
    uint32_t last_plan_seq = 0u;
    uint32_t replans = 0u;
    uint32_t recoveries = 0u;
    uint8_t loc_tries = 0u;
    uint8_t rec_step = 0u;        // recover: 0 standing still, 1 asked PLAN, 2 doing its legs
    uint32_t rec_req = 0u;
    uint64_t rec_ask_us = 0ull;
    float rec_back_m = 0.0f;
    planning::escape_plan rec_way{};
    uint8_t rec_leg = 0u;
    bool rec_spin_after = false;  // the legs end where a full turn is clear: look around, then plan
    uint32_t rec_start_mm[k_sonars]{};  // sonar ranges when a recovery leg started (the guard trips on getting closer)
    uint32_t nogo_seq = 0u;
    float slow_f = 1.0f;          // sonar slow-down factor, rate limited
    uint8_t plan_fails = 0u;      // plans failed in a row (no path / none in time): 2 -> scan toward the goal, 3+ -> 360
    uint8_t aim_leg = 0u;         // aim: 0 turning to the path, 1 waiting for the sonars
    uint8_t scan_leg = 0u;        // scan: 0 to one side of the goal bearing, 1 sweep to the other
    size_t path_n = 0u;           // points in s_path_x/y (the path being aimed at / followed)
    float prev_yaw_rad = 0.0f;
    uint32_t pose_seq = 0u;
    uint8_t task_sel = 0u;           // 0 none (power-on), 1..3 picked by button 2 taps
    uint32_t taps_seen = s_btn2_taps.load();
    uint32_t holds_seen = s_btn2_holds.load();
    uint64_t spinup_since_us = 0ull; // task 1 confirmed, waiting for the LiDAR rpm
    core::imu_sample imu{};
    s_pi_left.set_gains(wheel_gains());
    s_pi_right.set_gains(wheel_gains());
    s_prim.set_config(primitive_cfg());
    s_est.init(core::pose{}, geometry::wheel_track_m, 0.0f, 0.0f);
    s_est.set_wheel_scale(k_m_per_count_l, k_m_per_count_r);

    auto enter = [&](bench_phase next, uint64_t now_us) {
        ph = next;
        phase_start_us = now_us;
        s_phase.store(static_cast<uint8_t>(next));
    };
    auto motors_on = [&](bool on) {
        s_stby_want.store(on);
        if (s_sensor_io_handle != nullptr) xTaskNotifyGive(s_sensor_io_handle);
    };
    auto halt = [&](uint64_t now_us, const char* why) {
        enter(bench_phase::halted, now_us);
        s_driving.store(false);
        s_mapping.store(false);
        s_collect.store(false);
        s_motors.safe();
        motors_on(false);
        (void)s_ch_ctrl.push_text(now_us, why);
    };
    auto fresh_wheels = [&]() {
        s_pi_left.reset();
        s_pi_right.reset();
    };
    // Plan from where the robot is (after `delay_us`: a sonar stop waits for its echoes to reach the map).
    auto ask_plan = [&](uint64_t now_us, uint64_t delay_us) {
        enter(bench_phase::plan, now_us);
        plan_asked = false;
        plan_ask_after_us = now_us + delay_us;
    };
    // Never just stop: stand still, then PLAN finds a way to a spot where a full turn is clear. `nogo`: mark the
    // spot ahead so the next plan goes another way.
    auto recover = [&](uint64_t now_us, const core::pose& p, const char* why, bool nogo) {
        s_driving.store(false);
        ++recoveries;
        rec_step = 0u;
        enter(bench_phase::recover, now_us);
        if (nogo) {
            nogo_msg m{++nogo_seq, p.x_m + k_nogo_ahead_m * std::cos(p.angle_rad),
                       p.y_m + k_nogo_ahead_m * std::sin(p.angle_rad)};
            s_nogo_mbox.write(m);
        }
        char line[64];
        std::snprintf(line, sizeof(line), "recover %" PRIu32 ": %s", recoveries, why);
        (void)s_ch_ctrl.push_text(now_us, line);
    };
    auto look_spin = [&](uint64_t now_us, const core::pose& p, const char* what) {
        turned_rad = 0.0f;
        s_prim.start_turn_by(p, k_spin_rad, k_spin_radps, now_us, k_spin_timeout_us);
        fresh_wheels();
        enter(bench_phase::spin, now_us);
        (void)s_ch_ctrl.push_text(now_us, what);
    };
    auto note_sonar_start = [&](uint64_t now_us) {  // the guards trip only on getting closer than this
        for (uint8_t id = 0u; id < k_sonars; ++id) {
            const float d = sonar_m(id, static_cast<uint32_t>(now_us / 1000ull), 1u);
            rec_start_mm[id] = std::isfinite(d) ? static_cast<uint32_t>(std::lround(d * 1000.0f)) : 100000u;
        }
    };
    // Drive the path in s_path_x/y; if it leaves well off the nose, face it first (aim) and let the sonars look.
    auto go_path = [&](uint64_t now_us, const core::pose& p) {
        size_t k = 1u;
        while (k + 1u < path_n && std::hypot(s_path_x[k] - p.x_m, s_path_y[k] - p.y_m) < 0.05f) ++k;
        const float h0 = std::atan2(s_path_y[k] - p.y_m, s_path_x[k] - p.x_m);
        s_driving.store(true);
        if (path_n >= 2u && std::fabs(core::wrap_angle_rad(h0 - p.angle_rad)) > k_aim_min_rad) {
            s_prim.start_turn_to(p, h0, k_spin_radps, now_us, k_move_timeout_us);
            fresh_wheels();
            note_sonar_start(now_us);
            aim_leg = 0u;
            enter(bench_phase::aim, now_us);
            char line[48];
            std::snprintf(line, sizeof(line), "aim: turn %+d deg to the path",
                          static_cast<int>(std::lround(core::wrap_angle_rad(h0 - p.angle_rad) * core::k_rad_to_deg)));
            (void)s_ch_ctrl.push_text(now_us, line);
            return;
        }
        s_prim.start_follow_path(s_path_x, s_path_y, path_n, k_drive_mps, now_us, k_path_timeout_us);
        fresh_wheels();
        max_cross_m = 0.0f;
        enter(bench_phase::drive, now_us);
        (void)s_ch_ctrl.push_text(now_us, "drive: to the door");
    };
    // At a spot where turning is clear after a recovery: replan at once (the new path is aimed at, not a blind
    // 360). Plans that keep failing: sweep the front sonars across the goal side; after that, a full look-around.
    auto after_escape = [&](uint64_t now_us, const core::pose& p) {
        if (plan_fails >= 3u) {
            look_spin(now_us, p, "recover: plans keep failing, full look-around");
        } else if (plan_fails == 2u) {
            const float b = std::atan2(k_goal_y_m - p.y_m, k_approach_x_m - p.x_m);
            s_prim.start_turn_to(p, b - k_scan_half_rad, k_recover_turn_radps, now_us, k_move_timeout_us);
            fresh_wheels();
            note_sonar_start(now_us);
            scan_leg = 0u;
            enter(bench_phase::scan, now_us);
            (void)s_ch_ctrl.push_text(now_us, "scan: front sonars across the goal side, +-45 deg");
        } else {
            (void)s_ch_ctrl.push_text(now_us, "recover: clear, replanning");
            ask_plan(now_us, 0ull);
        }
    };
    auto start_localise = [&](uint64_t now_us) {
        s_loc_last_try.store(loc_tries + 1u >= k_max_loc_tries);
        s_collect.store(true);
        enter(bench_phase::localise, now_us);
    };

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_ctrl_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        const float dt_s = static_cast<float>(period_us) * 1e-6f;
        const uint64_t in_phase_us = now_us - phase_start_us;

        const core::wheel_sample ws = s_encoders.step(now_us);
        core::imu_sample fresh{};
        if (s_imu_mbox.read(fresh)) imu = fresh;
        if (now_us - imu.timestamp_us > timing::stale_imu_us) imu.status = core::sample_status::stale;
        const core::pose pose = s_est.step(dt_s, ws, imu, nullptr, now_us);
        s_hist.push(pose);
        if (localised) trail_add(pose);
        turned_rad += core::wrap_angle_rad(pose.angle_rad - prev_yaw_rad);
        prev_yaw_rad = pose.angle_rad;

        if (ph != bench_phase::halted && gpio_get_level(static_cast<gpio_num_t>(pins::abort_btn_gpio)) == 0) {
            halt(now_us, "ABORT button: motors off, mapping stopped");
        }

        // ---- sequencer
        // Button 2: taps pick the task (1 -> 2 -> 3 -> 1, blink red / green / blue), a 1 s hold confirms it
        // (double white blink). Task 1 then spins the LiDAR up and starts once its rpm is in band.
        const uint32_t taps = s_btn2_taps.load();
        const uint32_t holds = s_btn2_holds.load();
        const bool tapped = taps != taps_seen;
        const bool held = holds != holds_seen;
        taps_seen = taps;
        holds_seen = holds;
        perabot::control::primitive_output po{};
        bool step_done = false;  // the running primitive finished this tick
        const bool idle = ph == bench_phase::waiting || ph == bench_phase::done || ph == bench_phase::halted;
        const bool spinning_up = spinup_since_us != 0ull;
        s_ota_allow.store(idle && !spinning_up && !tapped && !held);
        if (idle && !spinning_up) {
            s_lidar_on.store(false);
            s_sonar_on.store(false);
        }
        if (idle && !spinning_up && tapped) {
            task_sel = static_cast<uint8_t>(task_sel % 3u + 1u);
            post_led_event(static_cast<led_event>(task_sel));
            if (ph != bench_phase::waiting) enter(bench_phase::waiting, now_us);  // the old result's LED goes off
            char line[48];
            std::snprintf(line, sizeof(line), "task %u selected: hold button 2 to confirm", task_sel);
            (void)s_ch_ctrl.push_text(now_us, line);
        } else if (idle && !spinning_up && held) {
            if (task_sel == 0u) {
                post_led_event(led_event::refused);
                (void)s_ch_ctrl.push_text(now_us, "no task selected: tap button 2 first");
            } else if (s_ota.busy()) {
                post_led_event(led_event::refused);
                (void)s_ch_ctrl.push_text(now_us, "OTA upload running: no start");
            } else if (task_sel != 1u) {
                post_led_event(led_event::confirm);
                char line[48];
                std::snprintf(line, sizeof(line), "task %u confirmed: not written yet", task_sel);
                (void)s_ch_ctrl.push_text(now_us, line);
            } else {
                post_led_event(led_event::confirm);
                s_lidar_on.store(true);
                s_sonar_on.store(true);
                spinup_since_us = now_us;
                (void)s_ch_ctrl.push_text(now_us, "task 1 confirmed: LiDAR spinning up");
            }
        } else if (idle && spinning_up) {
            if (now_us - spinup_since_us > k_spinup_timeout_us) {
                spinup_since_us = 0ull;
                s_lidar_on.store(false);
                s_sonar_on.store(false);
                post_led_event(led_event::refused);
                char a[16];
                char line[64];
                fmt_tenths(a, sizeof(a), static_cast<int32_t>(s_lidar_rpm_x10.load()));
                std::snprintf(line, sizeof(line), "LIDAR rpm %s not in band after 10 s: not started", a);
                (void)s_ch_ctrl.push_text(now_us, line);
            } else if (lidar_rpm_ok() && now_us - spinup_since_us >= k_spinup_min_us) {
                spinup_since_us = 0ull;
                // Not localised yet: the estimator's own frame (the robot at the touch) until the START fix.
                s_est.init(core::pose{}, geometry::wheel_track_m, -imu.yaw_rad, 0.0f);
                s_hist.clear();
                s_driving.store(false);
                s_mapping.store(false);
                localised = false;
                prev_yaw_rad = 0.0f;
                recoveries = 0u;
                replans = 0u;
                loc_tries = 0u;
                plan_fails = 0u;
                trail_clear();
                ++run;
                run_start_us = now_us;
                enter(bench_phase::rest, now_us);
                motors_on(true);
                char line[48];
                std::snprintf(line, sizeof(line), "START run %" PRIu32 ": hands off, 2 s", run);
                (void)s_ch_ctrl.push_text(now_us, line);
            }
        } else if (ph == bench_phase::rest && in_phase_us >= k_first_rest_us) {
            start_localise(now_us);
            (void)s_ch_ctrl.push_text(now_us, "localise: 3 s still, LiDAR + sonars");
        } else if (ph == bench_phase::localise && in_phase_us >= k_localise_us) {
            s_collect.store(false);
            s_loc_request.fetch_add(1u);
            enter(bench_phase::locating, now_us);
        } else if (ph == bench_phase::locating) {
            loc_result lr{};
            exit_msg em{};
            const uint32_t want = s_loc_request.load();
            if (s_loc_mbox.read(lr) && lr.seq == want && s_exit_mbox.read(em) && em.seq == want) {
                ++loc_tries;
                if (!lr.ok && loc_tries < k_max_loc_tries) {
                    start_localise(now_us);
                    (void)s_ch_ctrl.push_text(now_us, "not localised: 3 s more, trying again");
                } else if (!lr.ok) {
                    halt(now_us, "no LiDAR points at all: check the LiDAR");
                } else {
                    // The trial frame from now on: heading offset = fixed heading - IMU yaw now.
                    core::pose p{};
                    p.x_m = lr.x_m;
                    p.y_m = lr.y_m;
                    p.angle_rad = lr.angle_rad;
                    s_est.init(p, geometry::wheel_track_m, lr.angle_rad - imu.yaw_rad, 0.0f);
                    s_hist.clear();
                    prev_yaw_rad = lr.angle_rad;
                    localised = true;
                    by_sonar = lr.by_sonar;
                    way = em.way;
                    s_map_epoch.fetch_add(1u);
                    s_mapping.store(true);
                    enter(bench_phase::map, now_us);
                }
            } else if (in_phase_us >= k_locate_wait_us) {
                start_localise(now_us);
                (void)s_ch_ctrl.push_text(now_us, "no START answer within 5 s: trying again");
            }
        } else if (ph == bench_phase::map && in_phase_us >= k_map_still_us) {
            if (way.ok) {
                exit_leg = 0u;
                enter(bench_phase::exit, now_us);
                step_done = true;  // start the first leg below
            } else {
                recover(now_us, pose, "no way out of the corner found", false);
            }
        } else if (ph == bench_phase::recover && rec_step == 0u && in_phase_us >= k_recover_still_us) {
            rec_back_m = trail_back_m(pose);
            s_escape_back_mm.store(static_cast<uint32_t>(std::lround(rec_back_m * 1000.0f)));
            rec_req = s_escape_request.fetch_add(1u) + 1u;
            rec_ask_us = now_us;
            rec_step = 1u;
        } else if (ph == bench_phase::recover && rec_step == 1u) {
            escape_msg em{};
            if (s_escape_mbox.read(em) && em.seq == rec_req) {
                const uint32_t now_ms = static_cast<uint32_t>(now_us / 1000ull);
                if (em.way.spin_here) {
                    after_escape(now_us, pose);
                } else if (em.way.ok) {
                    rec_way = em.way;
                    rec_spin_after = true;
                    rec_leg = 0u;
                    rec_step = 2u;
                    step_done = true;
                } else if (rec_back_m >= 0.03f) {
                    rec_way = planning::escape_plan{true, false, -std::fmin(rec_back_m, 0.08f), 0.0f, 0.0f, 0.0f};
                    rec_spin_after = false;
                    rec_leg = 0u;
                    rec_step = 2u;
                    step_done = true;
                    (void)s_ch_ctrl.push_text(now_us, "recover: backing up along the track");
                } else {
                    // Wiggle toward the side the sonars say is open (no echo = open), then ask again.
                    auto open_m = [&](uint8_t id) {
                        const float d = sonar_m(id, now_ms, 1u);
                        return std::isfinite(d) ? d : tuning::sonar_max_range_m;
                    };
                    const float left = std::fmin(open_m(1u), open_m(3u));
                    const float right = std::fmin(open_m(2u), open_m(4u));
                    const float best = std::fmax(left, right);
                    if (best > 0.08f) {
                        const float dir = (left >= right) ? 1.0f : -1.0f;
                        rec_way = planning::escape_plan{true, false, 0.0f, dir * k_wiggle_rad, 0.0f, 0.0f};
                        rec_spin_after = false;
                        rec_leg = 0u;
                        rec_step = 2u;
                        step_done = true;
                        (void)s_ch_ctrl.push_text(now_us, dir > 0.0f ? "recover: wiggle left" : "recover: wiggle right");
                    } else {
                        recover(now_us, pose, "boxed in: waiting for the sonars", false);
                    }
                }
            } else if (now_us - rec_ask_us >= k_escape_wait_us) {
                rec_step = 0u;
                enter(bench_phase::recover, now_us);
            }
        } else if (ph == bench_phase::look) {
            const uint32_t ans = s_look_answer.load();
            if ((ans >> 1) == look_req) {
                if ((ans & 1u) != 0u) {
                    look_spin(now_us, pose, "spin: 360 deg look-around");
                } else {
                    (void)s_ch_ctrl.push_text(now_us, "look-around skipped: cube too near");
                    ask_plan(now_us, 0ull);
                }
            } else if (in_phase_us >= k_look_wait_us) {
                ask_plan(now_us, 0ull);
            }
        }

        if (ph == bench_phase::plan && !plan_asked && now_us >= plan_ask_after_us) {
            plan_asked = true;
            s_plan_request.fetch_add(1u);
        }

        // ---- paths from PLAN
        const plan_msg* pm = nullptr;
        (void)s_plans->acquire_read(pm);
        const bool new_plan = pm != nullptr && pm->seq != 0u && pm->seq != last_plan_seq;
        if (new_plan) last_plan_seq = pm->seq;
        auto take_path = [&]() -> size_t {
            const size_t n = (pm->n <= tuning::max_path_points) ? pm->n : tuning::max_path_points;
            std::memcpy(s_path_x, pm->x_m, n * sizeof(float));
            std::memcpy(s_path_y, pm->y_m, n * sizeof(float));
            return n;
        };
        if (ph == bench_phase::plan && plan_asked) {
            if (new_plan && pm->ok) {
                path_n = take_path();
                plan_fails = 0u;
                go_path(now_us, pose);
            } else if (new_plan) {
                ++plan_fails;
                recover(now_us, pose, "no path (PLAN says why)", false);
            } else if (now_us - plan_ask_after_us >= k_plan_wait_us) {
                ++plan_fails;
                recover(now_us, pose, "no plan within 3 s", false);
            }
        } else if (ph == bench_phase::aim && new_plan) {  // PLAN replanned while aiming: face the new path
            if (pm->ok) {
                path_n = take_path();
                go_path(now_us, pose);
            } else {
                ++plan_fails;
                recover(now_us, pose, "replan failed (PLAN says why)", false);
            }
        } else if (ph == bench_phase::aim && aim_leg == 1u && in_phase_us >= k_aim_dwell_us) {
            s_prim.start_follow_path(s_path_x, s_path_y, path_n, k_drive_mps, now_us, k_path_timeout_us);
            fresh_wheels();
            max_cross_m = 0.0f;
            enter(bench_phase::drive, now_us);
            (void)s_ch_ctrl.push_text(now_us, "drive: to the door");
        } else if (ph == bench_phase::drive && new_plan) {
            if (pm->ok) {
                path_n = take_path();
                s_prim.update_path(s_path_x, s_path_y, path_n);
                ++replans;
            } else {
                ++plan_fails;
                recover(now_us, pose, "replan failed (PLAN says why)", false);
            }
        }

        // ---- primitive -> wheel targets -> wheel loops
        const bool moving_phase = (ph == bench_phase::exit || ph == bench_phase::spin || ph == bench_phase::drive ||
                                   ph == bench_phase::door || (ph == bench_phase::recover && rec_step == 2u) ||
                                   (ph == bench_phase::aim && aim_leg == 0u) || ph == bench_phase::scan) &&
                                  !step_done;
        if (moving_phase) {
            po = s_prim.step(pose, dt_s, now_us);
            if (ph == bench_phase::drive) {
                max_cross_m = std::fmax(max_cross_m, std::fabs(s_prim.path_track().cross_track_m));
            }
        }
        bool running = moving_phase && po.status == perabot::control::primitive_status::running;

        // ---- ultrasonics while moving: slow down near echoes, stop (-> recover) on a confirmed one right ahead
        static constexpr const char* k_names[k_sonars] = {"F", "FL", "FR", "L", "R"};
        const uint32_t now_ms = static_cast<uint32_t>(now_us / 1000ull);
        float want_slow = 1.0f;
        if (ph == bench_phase::drive && running && s_prim.twist_vx_mps() > 0.02f) {
            float ahead = 1e9f;
            for (uint8_t id = 0u; id < 3u; ++id) {  // F, FL, FR: any echo slows (held until the next ping)
                const float d = sonar_m(id, now_ms, 1u, k_sonar_hold_ms);
                if (std::isfinite(d)) ahead = std::fmin(ahead, d);
            }
            if (ahead < k_sonar_slow_from_m) {
                const float f = (ahead - k_sonar_stop_m) / (k_sonar_slow_from_m - k_sonar_stop_m);
                want_slow =
                    std::fmin(1.0f, std::fmax(k_sonar_slow_min, k_sonar_slow_min + (1.0f - k_sonar_slow_min) * f));
            }
            if (s_prim.path_track().remaining_m > k_sonar_stop_min_remaining_m) {
                for (uint8_t id = 0u; id < 3u; ++id) {
                    const float d = sonar_m(id, now_ms, k_sonar_stop_streak);
                    if (!(d < k_sonar_stop_m)) continue;
                    char line[48];
                    std::snprintf(line, sizeof(line), "sonar %s %d mm ahead", k_names[id],
                                  static_cast<int>(std::lround(d * 1000.0f)));
                    running = false;
                    recover(now_us, pose, line, true);
                    break;
                }
            }
        }
        // Recovery legs: stop if a sonar on the moving side gets closer than the guard (the rear has none: backing
        // up follows the track). A turn swings the front, so all five count; driving forward, the front three.
        if (((ph == bench_phase::recover && rec_step == 2u) || ph == bench_phase::aim || ph == bench_phase::scan) &&
            running) {
            const bool turning = s_prim.active_kind() == perabot::control::primitive_kind::turn_to;
            const bool forward = !turning && s_prim.twist_vx_mps() > 0.005f;
            const uint8_t ids = turning ? k_sonars : (forward ? 3u : 0u);
            for (uint8_t id = 0u; id < ids; ++id) {
                const float d = sonar_m(id, now_ms, k_sonar_stop_streak);
                const float guard = turning ? k_sonar_turn_guard_m : 0.045f;
                if (!(d < guard) || static_cast<uint32_t>(std::lround(d * 1000.0f)) + 10u > rec_start_mm[id]) continue;
                char line[48];
                std::snprintf(line, sizeof(line), "guard: sonar %s %d mm", k_names[id],
                              static_cast<int>(std::lround(d * 1000.0f)));
                running = false;
                recover(now_us, pose, line, false);
                break;
            }
        }

        // Rate-limited slow-down (no steps); back to 1 outside path following.
        if (ph != bench_phase::drive) want_slow = 1.0f;
        slow_f = (want_slow < slow_f) ? std::fmax(want_slow, slow_f - k_slow_down_per_s * dt_s)
                                      : std::fmin(want_slow, slow_f + k_slow_up_per_s * dt_s);
        const float slow = (ph == bench_phase::drive) ? slow_f : 1.0f;
        const float tgt_l = running ? slow * po.target.left_speed_mps : 0.0f;
        const float tgt_r = running ? slow * po.target.right_speed_mps : 0.0f;
        const float pos_l_m = static_cast<float>(ws.left_count) * k_m_per_count_l;
        const float pos_r_m = static_cast<float>(ws.right_count) * k_m_per_count_r;
        float volts_l = 0.0f;
        float volts_r = 0.0f;
        if (running) {
            volts_l = s_pi_left.step(tgt_l, ws.left_speed_mps, pos_l_m, dt_s);
            volts_r = s_pi_right.step(tgt_r, ws.right_speed_mps, pos_r_m, dt_s);
        } else {
            fresh_wheels();
        }

        // ---- motors
        drivers::motor_step_output out{};
        if (ph != bench_phase::halted) {
            core::wheel_target target{};
            target.issue_time_us = now_us;
            target.left_speed_mps = tgt_l;
            target.right_speed_mps = tgt_r;
            out = s_motors.apply_wheel_targets(target, volts_l, volts_r, dt_s, now_us, s_pi_left.is_frozen(),
                                               s_pi_right.is_frozen());
            if (out.dir_pending_left || out.dir_pending_right) xTaskNotifyGive(s_sensor_io_handle);
            s_motors.step(now_us);
            if (out.dir_timeout_fault || s_motors.health().state == core::health_state::health_failed) {
                halt(now_us, "FAULT: direction handshake timed out (>20 ms)");
            }
        }

        // ---- a step finished: the next one
        const bool finished = (moving_phase && !running && ph != bench_phase::halted && ph != bench_phase::plan &&
                               !(ph == bench_phase::recover && rec_step != 2u) &&
                               !(ph == bench_phase::aim && aim_leg != 0u)) ||
                              step_done;
        if (finished) {
            const bool ok = step_done || po.status == perabot::control::primitive_status::completed;
            char a[32];
            char b[32];
            char c[32];
            char line[160];  // real lines are < 47 chars (push_text keeps 47)
            if (!ok) {
                std::snprintf(line, sizeof(line), "%s timed out", phase_name(ph));
                recover(now_us, pose, line, false);
            } else if (ph == bench_phase::recover) {
                bool started = false;
                while (!started && rec_leg < 3u) {
                    const uint8_t leg = rec_leg++;
                    if (leg == 0u && std::fabs(rec_way.first_m) > 1e-3f) {
                        s_prim.start_drive_distance(pose, rec_way.first_m, k_recover_mps, now_us, k_move_timeout_us);
                        started = true;
                    } else if (leg == 1u && std::fabs(rec_way.turn_rad) > 1e-3f) {
                        s_prim.start_turn_by(pose, rec_way.turn_rad, k_recover_turn_radps, now_us, k_move_timeout_us);
                        started = true;
                    } else if (leg == 2u && std::fabs(rec_way.second_m) > 1e-3f) {
                        s_prim.start_drive_distance(pose, rec_way.second_m, k_recover_mps, now_us, k_move_timeout_us);
                        started = true;
                    }
                }
                if (started) {
                    fresh_wheels();
                    note_sonar_start(now_us);
                } else if (rec_spin_after) {
                    after_escape(now_us, pose);
                } else {
                    recover(now_us, pose, "asking again", false);
                }
            } else if (ph == bench_phase::exit) {
                bool started = false;
                while (!started && exit_leg < 3u) {
                    const uint8_t leg = exit_leg++;
                    if (leg == 0u && std::fabs(way.first_m) > 1e-3f) {
                        s_prim.start_drive_distance(pose, way.first_m, k_exit_mps, now_us, k_move_timeout_us);
                        started = true;
                    } else if (leg == 1u && std::fabs(way.turn_rad) > 1e-3f) {
                        s_prim.start_turn_by(pose, way.turn_rad, k_turn_radps, now_us, k_move_timeout_us);
                        started = true;
                    } else if (leg == 2u && std::fabs(way.second_m) > 1e-3f) {
                        s_prim.start_drive_distance(pose, way.second_m, k_exit_mps, now_us, k_move_timeout_us);
                        started = true;
                    }
                }
                if (started) {
                    fresh_wheels();
                    enter(bench_phase::exit, now_us);
                } else {
                    look_req = s_look_request.fetch_add(1u) + 1u;
                    enter(bench_phase::look, now_us);
                }
            } else if (ph == bench_phase::aim) {  // facing the path: let the sonars look before driving
                aim_leg = 1u;
                enter(bench_phase::aim, now_us);
            } else if (ph == bench_phase::scan && scan_leg == 0u) {
                scan_leg = 1u;
                s_prim.start_turn_by(pose, 2.0f * k_scan_half_rad, k_recover_turn_radps, now_us, k_move_timeout_us);
                fresh_wheels();
                note_sonar_start(now_us);
                enter(bench_phase::scan, now_us);
            } else if (ph == bench_phase::scan) {
                (void)s_ch_ctrl.push_text(now_us, "scan done, planning");
                ask_plan(now_us, 0ull);
            } else if (ph == bench_phase::spin) {
                fmt_tenths(a, sizeof(a), static_cast<int32_t>(std::lround(turned_rad * core::k_rad_to_deg * 10.0f)));
                std::snprintf(line, sizeof(line), "spin %s deg, planning", a);
                (void)s_ch_ctrl.push_text(now_us, line);
                ask_plan(now_us, 0ull);
            } else if (ph == bench_phase::drive) {
                s_driving.store(false);
                fmt_tenths(c, sizeof(c), static_cast<int32_t>(std::lround(max_cross_m * 1e4f)));
                std::snprintf(line, sizeof(line), "at the door, cross max %s mm", c);
                (void)s_ch_ctrl.push_text(now_us, line);
                door_leg = 0u;
                s_prim.start_turn_to(pose, 0.0f, k_turn_radps, now_us, k_move_timeout_us);
                fresh_wheels();
                enter(bench_phase::door, now_us);
            } else if (ph == bench_phase::door && door_leg == 0u) {
                door_leg = 1u;
                s_prim.start_drive_distance(pose, k_goal_x_m - pose.x_m, k_door_mps, now_us, k_move_timeout_us);
                fresh_wheels();
                enter(bench_phase::door, now_us);
            } else if (ph == bench_phase::door) {
                // End error vs the goal (+ = past it / left of it).
                fmt_tenths(a, sizeof(a), static_cast<int32_t>(std::lround((pose.x_m - k_goal_x_m) * 1e4f)));
                fmt_tenths(b, sizeof(b), static_cast<int32_t>(std::lround((pose.y_m - k_goal_y_m) * 1e4f)));
                std::snprintf(line, sizeof(line), "GOAL: end %s %s mm", a, b);
                (void)s_ch_ctrl.push_text(now_us, line);
                std::snprintf(line, sizeof(line), "replans %" PRIu32 ", recoveries %" PRIu32 ", %.1f s", replans,
                              recoveries, static_cast<double>(now_us - run_start_us) * 1e-6);
                (void)s_ch_ctrl.push_text(now_us, line);
                enter(bench_phase::settle, now_us);
            }
        } else if (ph == bench_phase::settle && in_phase_us >= k_settle_us) {
            s_mapping.store(false);
            motors_on(false);
            enter(bench_phase::done, now_us);
            char line[64];
            std::snprintf(line, sizeof(line), "DONE (start by %s): hold button 2 to run again", by_sonar ? "sonar" : "lidar");
            (void)s_ch_ctrl.push_text(now_us, line);
        }

        // ---- the robot's track for map_view / path_check (path.csv), every tick of a run
        if (ph != bench_phase::waiting && ph != bench_phase::done && ph != bench_phase::halted) {
            const perabot::control::path_track_output& tr = s_prim.path_track();
            core::telem_path_sample m{};
            m.step = static_cast<uint16_t>(run);
            m.phase = static_cast<uint8_t>(ph);
            m.limit = static_cast<uint8_t>(tr.limit);
            m.t_step_us = static_cast<uint32_t>(now_us - run_start_us);
            m.x_m = pose.x_m;
            m.y_m = pose.y_m;
            m.yaw_rad = pose.angle_rad;
            m.cross_track_m = (ph == bench_phase::drive) ? tr.cross_track_m : 0.0f;
            m.remaining_m = (ph == bench_phase::drive) ? tr.remaining_m : 0.0f;
            m.vx_mps = running ? s_prim.twist_vx_mps() : 0.0f;
            m.omega_radps = running ? s_prim.twist_omega_radps() : 0.0f;
            m.carrot_x_m = tr.carrot_x_m;
            m.carrot_y_m = tr.carrot_y_m;
            m.speed_limit_mps = tr.speed_limit_mps;
            (void)s_ch_ctrl.push(now_us, core::telem_record_type::path_sample, &m, sizeof(m));
        }

        // ---- live view in the dashboard / telem_rx.py (100 Hz), pose for the Map tab (20 Hz)
        if (++tick % tuning::telem_ctrl_decimation == 0u) {
            core::telem_ctrl_snapshot s{};
            s.target_left_mps = tgt_l;
            s.target_right_mps = tgt_r;
            s.meas_left_mps = ws.left_speed_mps;
            s.meas_right_mps = ws.right_speed_mps;
            s.duty_left = out.left_duty01;
            s.duty_right = out.right_duty01;
            s.x_m = pose.x_m;
            s.y_m = pose.y_m;
            s.yaw_rad = pose.angle_rad;
            s.exec_us = static_cast<uint32_t>(s_clock.now_us() - now_us);
            s.period_us = static_cast<uint32_t>(period_us);
            s.mode = static_cast<uint8_t>(ph);
            (void)s_ch_ctrl.push(now_us, core::telem_record_type::ctrl_snapshot, &s, sizeof(s));
        }
        if (localised && tick % 10u == 0u) {
            core::telem_pose p{};
            p.x_m = pose.x_m;
            p.y_m = pose.y_m;
            p.angle_rad = pose.angle_rad;
            p.speed_mps = pose.speed_mps;
            p.turn_rate_radps = pose.turn_rate_radps;
            p.quality = by_sonar ? 0.8f : 1.0f;
            p.trial_id = 1u;
            p.mission_state = static_cast<uint8_t>(ph);
            p.robot_mode = 0u;
            p.seq = ++pose_seq;
            (void)s_ch_ctrl.push(now_us, core::telem_record_type::pose, &p, sizeof(p));
        }

        win.items += 1u;
        if (imu.timestamp_us > 0ull && now_us >= imu.timestamp_us) win.age(now_us - imu.timestamp_us);
        win.record(period_us, timing::ctrl_period_us, k_ctrl_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            push_health(s_ch_ctrl, now_us, s_motors.health());
            push_health(s_ch_ctrl, now_us, s_encoders.health());
            win.publish(now_us, s_ch_ctrl);
        }
    }
}

// ---------------------------------------------------------------- LIDAR (core 0)
void lidar_task(void*) {
    // UART initialised here so its interrupt is allocated on core 0.
    const bool ok = s_lidar_pwm.init(pins::ledc_ch_lidar_motor, pins::lidar_motor_pwm_gpio,
                                     pins::lidar_motor_pwm_freq_hz, pins::pwm_resolution_bits, false) &&
                    s_lidar_uart.init(pins::lidar_uart_port, pins::lidar_uart_rx_gpio, pins::lidar_uart_tx_gpio,
                                      static_cast<int>(pins::lidar_uart_baud), k_lidar_uart_rx_bytes, true) &&
                    s_lidar.init(&s_lidar_uart, &s_lidar_pwm, &s_sectors, nullptr);
    if (!ok) {
        s_lidar_pwm.force_low_immediate();
        (void)s_ch_lidar.push_text(s_clock.now_us(), "LIDAR init FAILED: task stopped");
        vTaskDelete(nullptr);
        return;
    }
    s_lidar.set_angle_calib(geometry::lidar_pose.yaw_rad, geometry::lidar_direction_sign);  // 6b-1
    s_lidar.set_motor_enabled(false);  // still at power-on: CTRL turns it on when task 1 is confirmed
    s_lidar_uart.flush();

    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_lidar_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        s_lidar.set_motor_enabled(s_lidar_on.load());
        s_lidar.step(now_us);
        const uint32_t rpm_x10 = static_cast<uint32_t>(std::lround(s_lidar.current_rpm() * 10.0f));
        s_lidar_rpm_x10.store(rpm_x10);

        win.record(period_us, k_lidar_period_ms * 1000ull, k_lidar_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            win.extra = rpm_x10;
            push_health(s_ch_lidar, now_us, s_lidar.health());
            win.publish(now_us, s_ch_lidar);
        }
    }
}

// ---------------------------------------------------------------- PERCEPT (core 0)
void send_points(uint64_t now_us, uint8_t sector_seq, uint64_t sector_end_us) {
    const float* xs = nullptr;
    const float* ys = nullptr;
    const size_t n = s_map.last_points(xs, ys);
    core::telem_lidar_points rec{};
    rec.sector_seq = sector_seq;
    rec.tag = 0u;  // map frame
    rec.t_us = static_cast<uint32_t>(sector_end_us);
    for (size_t i = 0u; i < n; ++i) {
        rec.xy_mm[2u * rec.count] = static_cast<int16_t>(std::lround(xs[i] * 1000.0f));
        rec.xy_mm[2u * rec.count + 1u] = static_cast<int16_t>(std::lround(ys[i] * 1000.0f));
        if (++rec.count == 10u) {
            (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &rec, sizeof(rec));
            rec.count = 0u;
        }
    }
    if (rec.count > 0u) (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &rec, sizeof(rec));
}

// A confirmed sonar echo -> fused into the map (sonar_fusion: beam arc vs the LiDAR's cells). Counts per result.
uint32_t s_fuse_count[6];  // PERCEPT only, per perception::sonar_fuse_result
void map_sonar_echo(const sonar_ping& ping) {
    const core::sonar_sample& smp = ping.smp;
    if (!ping.confirmed || smp.status != core::sample_status::ok || smp.no_echo || smp.sensor_id >= k_sonars) return;
    if (!(smp.range_m >= tuning::sonar_min_range_m) || smp.range_m > tuning::sonar_max_range_m) return;
    if (std::fabs(ping.turn_rate_radps) > k_sonar_map_max_turn_radps) return;
    // Close confirmed echoes are accurate (beam <= +-6.5 cm, on axis for a face): they count like the LiDAR, so the
    // sonars find cubes too (cube completion grows their cells).
    const bool box = smp.range_m <= tuning::sonar_box_max_m;
    const int16_t w = box ? tuning::sonar_fuse_weight_box
                          : ((smp.range_m <= tuning::sonar_fuse_near_m) ? tuning::sonar_fuse_weight_near
                                                                        : tuning::sonar_fuse_weight_far);
    const perception::sonar_fuse_result r = perception::fuse_sonar_echo(
        s_map.grid(), ping.sx_m, ping.sy_m, ping.axis_rad, smp.range_m, tuning::sonar_half_beam_rad, w, box);
    ++s_fuse_count[static_cast<uint8_t>(r)];
}

// Ultrasonic echoes to the dashboard (record 14, tag 252 confirmed / 253 not): the beam axis at the echo's range.
core::telem_lidar_points s_echo_rec[2];  // PERCEPT only: [0] confirmed, [1] not
uint8_t* s_src_p = nullptr;              // PERCEPT only: sensor-source cells (PSRAM), record 47 layer 1

void flush_echoes(uint64_t now_us, size_t k) {
    if (s_echo_rec[k].count == 0u) return;
    (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &s_echo_rec[k], sizeof(s_echo_rec[k]));
    s_echo_rec[k] = core::telem_lidar_points{};
}

void send_echo(uint64_t now_us, const sonar_ping& ping) {
    const core::sonar_sample& smp = ping.smp;
    if (smp.status != core::sample_status::ok || smp.no_echo || !(smp.range_m >= tuning::sonar_min_range_m) ||
        smp.range_m > tuning::sonar_max_range_m) {
        return;
    }
    const size_t k = ping.confirmed ? 0u : 1u;
    core::telem_lidar_points& rec = s_echo_rec[k];
    if (rec.count == 0u) {
        rec.tag = ping.confirmed ? 252u : 253u;
        rec.t_us = static_cast<uint32_t>(smp.timestamp_us);
    }
    const float x = ping.sx_m + smp.range_m * std::cos(ping.axis_rad);
    const float y = ping.sy_m + smp.range_m * std::sin(ping.axis_rad);
    rec.xy_mm[2u * rec.count] = static_cast<int16_t>(std::lround(x * 1000.0f));
    rec.xy_mm[2u * rec.count + 1u] = static_cast<int16_t>(std::lround(y * 1000.0f));
    if (++rec.count == 10u) flush_echoes(now_us, k);
}

void percept_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;

    uint64_t last_end_us = 0ull;
    size_t q_head = 0u;            // oldest waiting sector
    size_t q_len = 0u;
    uint32_t q_dropped = 0u;
    uint32_t epoch = 0u;
    bool was_mapping = false;
    bool was_collecting = false;
    bool have_map = false;
    uint8_t sector_seq = 0u;
    uint64_t last_snap_us = 0ull;
    uint64_t last_plan_snap_us = 0ull;
    uint32_t sonar_hits = 0u;
    uint16_t snap_row = k_rows;    // == rows: no snapshot being sent
    uint16_t src_chunk = 0xFFFFu;  // sensor-source layer chunk being sent (0xFFFF: none)
    uint16_t src_seq = 0u;
    uint64_t last_src_us = 0ull;
    const uint64_t hold_us = static_cast<uint64_t>(
        (tuning::lidar_point_time_offset_us > 0) ? tuning::lidar_point_time_offset_us : 0) + k_pose_margin_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_percept_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        const bool mapping = s_mapping.load();
        const bool collecting = s_collect.load();
        if (collecting && !was_collecting) s_loc_n.store(0u);
        was_collecting = collecting;

        // A new run: a new map on the arena grid (trial frame; CTRL set the pose and cleared the history).
        const uint32_t e = s_map_epoch.load();
        if (mapping && e != epoch) {
            epoch = e;
            perception::map_builder_params p{};
            have_map = s_map.init(k_origin_x_m, k_origin_y_m, k_cell_m, k_cols, k_rows, true, p);
            // The door in the right wall stays open: its cells are ordinary (unknown) cells.
            for (uint8_t r = 0u; r < k_rows; ++r) {
                const float y0 = k_origin_y_m + static_cast<float>(r) * k_cell_m;
                if (y0 >= geometry::trial1_door_y0_m - 0.005f && y0 + k_cell_m <= geometry::trial1_door_y1_m + 0.005f) {
                    s_map.grid().clear_fixed(k_cols - 1, r);
                }
            }
            q_len = 0u;
            q_dropped = 0u;
            sonar_hits = 0u;
            std::memset(s_fuse_count, 0, sizeof(s_fuse_count));
            last_snap_us = now_us;
            if (!have_map) (void)s_ch_percept.push_text(now_us, "map init FAILED");
        }

        // New sector -> queue (copied: the triple buffer slot is reused), or the START fix points.
        const core::lidar_sector* sec = nullptr;
        (void)s_sectors.acquire_read(sec);
        if (sec != nullptr && sec->point_count > 0u && sec->end_time_us != last_end_us) {
            last_end_us = sec->end_time_us;
            if (collecting && s_loc_x != nullptr) {
                // Standing still: the robot frame needs no pose. The driver already applied the yaw calibration.
                uint32_t n = s_loc_n.load();
                for (uint16_t i = 0u; i < sec->point_count && n < k_loc_points; ++i) {
                    const float r = sec->range_m[i];
                    if ((sec->flags[i] & 0x01u) == 0u || !(r >= tuning::lidar_min_range_m) || r > k_loc_max_range_m) {
                        continue;
                    }
                    s_loc_x[n] = geometry::lidar_pose.x_m + r * std::cos(sec->angle_rad[i]);
                    s_loc_y[n] = geometry::lidar_pose.y_m + r * std::sin(sec->angle_rad[i]);
                    ++n;
                }
                s_loc_n.store(n);
            } else if (mapping && have_map) {
                if (q_len == k_sector_queue) {  // full: drop the oldest
                    q_head = (q_head + 1u) % k_sector_queue;
                    --q_len;
                    ++q_dropped;
                }
                s_queue[(q_head + q_len) % k_sector_queue] = *sec;
                ++q_len;
            }
        }

        // Map the sectors whose poses all exist now.
        while (q_len > 0u && mapping && have_map) {
            const core::lidar_sector& s = s_queue[q_head];
            if (now_us < s.end_time_us + hold_us) break;
            (void)s_map.add_sector(s, s_hist);
            win.items += 1u;
            win.age(now_us - s.end_time_us);
            send_points(now_us, ++sector_seq, s.end_time_us);
            q_head = (q_head + 1u) % k_sector_queue;
            --q_len;
        }

        // Sonar echoes (the ring is always drained).
        sonar_ping ping{};
        while (s_sonar_ring.pop(ping)) {
            if (mapping && have_map) {
                send_echo(now_us, ping);
                if (ping.confirmed) {
                    map_sonar_echo(ping);
                    ++sonar_hits;
                }
            }
        }
        flush_echoes(now_us, 0u);
        flush_echoes(now_us, 1u);

        // Which sensor found each cell (record 47 layer 1): every second, 8 chunks per tick.
        if (have_map && s_src_p != nullptr && mapping && src_chunk == 0xFFFFu && now_us - last_src_us >= 1000000ull) {
            last_src_us = now_us;
            s_map.grid().source_cells(s_src_p);
            src_chunk = 0u;
            ++src_seq;
        }
        for (uint16_t k = 0u; k < 8u && src_chunk != 0xFFFFu; ++k) {
            core::telem_map_grid rec{};
            if (!core::telem_fill_map_grid(s_src_p, k_cols, k_rows, k_cell_m, k_origin_x_m, k_origin_y_m, 1u, src_seq,
                                           src_chunk, rec, 1u)) {
                src_chunk = 0xFFFFu;
                break;
            }
            (void)s_ch_percept.push(now_us, core::telem_record_type::map_grid, &rec, sizeof(rec));
            ++src_chunk;
        }

        // Snapshots (occupied cells only the sonars saw = 3): rows to telemetry every 2 s, to PLAN every 200 ms.
        const bool stopped = was_mapping && !mapping;
        if (have_map && ((mapping && now_us - last_snap_us >= k_snapshot_period_us) || stopped)) {
            last_snap_us = now_us;
            s_map.grid().snapshot(s_snap, now_us, true);
            snap_row = 0u;
        }
        if (have_map && ((mapping && now_us - last_plan_snap_us >= k_plan_snap_period_us) || stopped)) {
            last_plan_snap_us = now_us;
            s_map.grid().snapshot(s_snaps->acquire_write(), now_us, true);
            s_snaps->publish();
        }
        for (uint16_t k = 0u; k < k_rows_per_tick && snap_row < s_snap.rows; ++k, ++snap_row) {
            core::telem_map_row row{};
            core::telem_fill_map_row(s_snap, snap_row, row);
            (void)s_ch_percept.push(now_us, core::telem_record_type::map_row, &row, sizeof(row));
        }
        if (stopped && have_map) {
            const perception::map_builder_stats& st = s_map.stats();
            uint32_t occ = 0u;
            uint32_t sonar_only = 0u;
            for (size_t i = 0u; i < static_cast<size_t>(k_cols) * k_rows; ++i) {
                if (s_snap.grid[i] == static_cast<uint8_t>(perception::cell_state::cell_occupied)) ++occ;
                if (s_snap.grid[i] == static_cast<uint8_t>(perception::cell_state::cell_unconfirmed)) ++sonar_only;
            }
            char line[96];
            std::snprintf(line, sizeof(line), "map: %" PRIu32 " occ, %" PRIu32 " sonar-only, %" PRIu32 " sectors",
                          occ, sonar_only, st.sectors);
            (void)s_ch_percept.push_text(now_us, line);
            std::snprintf(line, sizeof(line), "skipped: no pose %" PRIu32 " turn %" PRIu32 " q drop %" PRIu32,
                          st.points_no_pose, st.points_turning, q_dropped);
            (void)s_ch_percept.push_text(now_us, line);
            // Confirmed sonar echoes: reinforced / beside / placed / wall / lidar-free.
            std::snprintf(line, sizeof(line), "sonar fuse R%" PRIu32 " B%" PRIu32 " P%" PRIu32 " W%" PRIu32 " F%" PRIu32,
                          s_fuse_count[0], s_fuse_count[1], s_fuse_count[2], s_fuse_count[3], s_fuse_count[4]);
            (void)s_ch_percept.push_text(now_us, line);
        }
        was_mapping = mapping;

        win.record(period_us, k_percept_period_ms * 1000ull, k_percept_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            win.extra = sonar_hits;
            win.publish(now_us, s_ch_percept);
        }
    }
}

// ---------------------------------------------------------------- PLAN (core 0, the arch's MISSION slot)
// The tracker turns on the spot first when its path leaves more than this off the nose (path_follower.cpp).
constexpr float k_in_place_enter_rad = 0.7854f;
constexpr float k_robot_free_radius_m = 0.09f;  // cube completion never grows a cube onto the robot

core::map_snapshot* s_comp_p = nullptr;         // PLAN only: the snapshot with completed cubes (PSRAM)
core::map_snapshot* s_inf_p = nullptr;          // PLAN only: inflated (PSRAM)
core::map_snapshot* s_cubes_p = nullptr;        // PLAN only: completed, without the wall band (PSRAM)
uint8_t* s_show_p = nullptr;                    // PLAN only: the map as the dashboard shows it (PSRAM)
plan_msg* s_plan_p = nullptr;                   // PLAN only: the path it last sent (PSRAM)
planning::astar_result s_astar;                 // PLAN only
float s_in_x[tuning::max_path_points + 2u];     // PLAN only: robot + A* cells + approach point
float s_in_y[tuning::max_path_points + 2u];
core::pose s_start_fix{};                       // PLAN only: for the marks
bool s_have_fix = false;
perception::cube_box s_trusted[k_max_trusted];  // PLAN only: completed cubes, kept for the whole run
size_t s_n_trusted = 0u;
float s_nogo_x[k_max_nogo];                     // PLAN only: where the robot got stuck (oldest first)
float s_nogo_y[k_max_nogo];
size_t s_n_nogo = 0u;
uint8_t s_relax = 0u;                           // PLAN only: plans failed in a row (0..2) -> smaller margins
uint8_t s_plan_relax = 0u;                      // PLAN only: the level the current plan was made with
float s_esc_x[k_escape_points];                 // PLAN only: obstacle points for plan_escape
float s_esc_y[k_escape_points];
// Margins by relax level: obstacle inflation (tyres need 7 cm) and the clearance a turn on the spot needs.
constexpr float k_inflation_m[3] = {geometry::trial1_obstacle_inflation_m, 0.080f, 0.075f};
constexpr float k_turn_need_m[3] = {geometry::max_safe_turn_in_place_radius_m, 0.095f, 0.090f};

// The plan as points (type 14, tag 255), in path order; t_us = index of the record's first point.
void send_plan(uint64_t now_us, const plan_msg& p) {
    core::telem_lidar_points rec{};
    rec.sector_seq = static_cast<uint8_t>(p.seq);
    rec.tag = 255u;
    for (uint16_t i = 0u; i < p.n; ++i) {
        if (rec.count == 0u) rec.t_us = i;
        rec.xy_mm[2u * rec.count] = static_cast<int16_t>(std::lround(p.x_m[i] * 1000.0f));
        rec.xy_mm[2u * rec.count + 1u] = static_cast<int16_t>(std::lround(p.y_m[i] * 1000.0f));
        if (++rec.count == 10u) {
            (void)s_ch_plan.push(now_us, core::telem_record_type::lidar_points, &rec, sizeof(rec));
            rec.count = 0u;
        }
    }
    if (rec.count > 0u) (void)s_ch_plan.push(now_us, core::telem_record_type::lidar_points, &rec, sizeof(rec));
}

// Trial 1 marks (type 14, tag 254): the start fix and its heading, the approach point, the goal.
void send_marks(uint64_t now_us) {
    if (!s_have_fix) return;
    const float pts[4][2] = {{s_start_fix.x_m, s_start_fix.y_m},
                             {s_start_fix.x_m + 0.05f * std::cos(s_start_fix.angle_rad),
                              s_start_fix.y_m + 0.05f * std::sin(s_start_fix.angle_rad)},
                             {k_approach_x_m, k_goal_y_m},
                             {k_goal_x_m, k_goal_y_m}};
    core::telem_lidar_points rec{};
    rec.tag = 254u;
    rec.count = 4u;
    for (uint16_t i = 0u; i < 4u; ++i) {
        rec.xy_mm[2u * i] = static_cast<int16_t>(std::lround(pts[i][0] * 1000.0f));
        rec.xy_mm[2u * i + 1u] = static_cast<int16_t>(std::lround(pts[i][1] * 1000.0f));
    }
    (void)s_ch_plan.push(now_us, core::telem_record_type::lidar_points, &rec, sizeof(rec));
}

// The map as the robot plans on it (type 47): LiDAR cells 2, cells added by cube completion or seen only by the
// sonars 3. s_comp_p must hold the completion of `snap`.
void send_map(uint64_t now_us, const core::map_snapshot& snap) {
    const size_t total = static_cast<size_t>(snap.cols) * snap.rows;
    for (size_t i = 0u; i < total; ++i) {
        const uint8_t raw = snap.grid[i];
        const bool grown = s_comp_p->grid[i] == static_cast<uint8_t>(perception::cell_state::cell_occupied) &&
                           raw != static_cast<uint8_t>(perception::cell_state::cell_occupied);
        s_show_p[i] = grown ? static_cast<uint8_t>(perception::cell_state::cell_unconfirmed) : raw;
    }
    core::telem_map_grid rec{};
    for (uint16_t chunk = 0u;
         core::telem_fill_map_grid(s_show_p, snap.cols, snap.rows, snap.cell_size_m, snap.origin_x_m, snap.origin_y_m,
                                   1u, static_cast<uint16_t>(snap.seq), chunk, rec);
         ++chunk) {
        (void)s_ch_plan.push(now_us, core::telem_record_type::map_grid, &rec, sizeof(rec));
    }
}

bool boxes_overlap(const perception::cube_box& a, const perception::cube_box& b) {
    return a.c0 <= b.c1 && b.c0 <= a.c1 && a.r0 <= b.r1 && b.r0 <= a.r1;
}

// Completes the snapshot's cubes (straight face seen only), keeps every new box for the rest of the run and stamps
// all kept boxes in again (a later view may lose a face; a kept cube never goes away).
void complete(const core::map_snapshot& snap, const core::pose& robot) {
    const perception::cube_complete_view view{robot.x_m, robot.y_m, k_robot_free_radius_m};
    perception::cube_box fresh[k_max_trusted];
    perception::cube_complete_opts opts{};
    opts.require_face = true;
    opts.boxes = fresh;
    opts.max_boxes = static_cast<uint16_t>(k_max_trusted);
    const perception::cube_complete_stats st =
        perception::complete_cubes(snap, *s_comp_p, geometry::trial1_cube_size_m, &view, &opts);
    for (uint16_t i = 0u; i < st.boxes; ++i) {
        bool known = false;
        for (size_t k = 0u; k < s_n_trusted && !known; ++k) known = boxes_overlap(fresh[i], s_trusted[k]);
        if (!known && s_n_trusted < k_max_trusted) s_trusted[s_n_trusted++] = fresh[i];
    }
    for (size_t k = 0u; k < s_n_trusted; ++k) {
        const perception::cube_box& b = s_trusted[k];
        for (int r = b.r0; r <= b.r1; ++r) {
            for (int c = b.c0; c <= b.c1; ++c) {
                if (c >= 0 && r >= 0 && c < s_comp_p->cols && r < s_comp_p->rows) {
                    s_comp_p->grid[static_cast<size_t>(r) * s_comp_p->cols + c] =
                        static_cast<uint8_t>(perception::cell_state::cell_occupied);
                }
            }
        }
    }
    // Cubes only: the walls' cells reach up to a cell inside the true wall line, so turns are checked against
    // the walls themselves (turn_clearance_m) and against this map without its two-cell border band.
    *s_cubes_p = *s_comp_p;
    for (int r = 0; r < s_cubes_p->rows; ++r) {
        for (int c = 0; c < s_cubes_p->cols; ++c) {
            if (c < 2 || r < 2 || c >= s_cubes_p->cols - 2 || r >= s_cubes_p->rows - 2) {
                s_cubes_p->grid[static_cast<size_t>(r) * s_cubes_p->cols + c] =
                    static_cast<uint8_t>(perception::cell_state::cell_free);
            }
        }
    }
}

// Room for a turn on the spot at (x, y): the mapped cubes (s_cubes_p, after complete) and the field's walls, the
// door being a gap in the right wall (its jambs count).
float turn_clearance_m(float x, float y) {
    namespace g = geometry;
    float d = planning::obstacle_clearance_m(*s_cubes_p, x, y, 0.3f);
    d = std::fmin(d, std::fmin(x, y));
    d = std::fmin(d, g::trial1_field_length_m - y);
    if (y > g::trial1_door_y0_m && y < g::trial1_door_y1_m) {
        const float dx = g::trial1_field_width_m - x;
        d = std::fmin(d, std::fmin(std::hypot(dx, y - g::trial1_door_y0_m), std::hypot(dx, g::trial1_door_y1_m - y)));
    } else {
        d = std::fmin(d, g::trial1_field_width_m - x);
    }
    return d;
}

// The no-go marks into the completed map (as cell_unconfirmed: obstacles to A*, not cubes). Not in s_cubes_p: they
// are not physical, so turn checks ignore them.
void stamp_nogo(core::map_snapshot& m) {
    for (size_t k = 0u; k < s_n_nogo; ++k) {
        for (int r = 0; r < m.rows; ++r) {
            const float y = m.origin_y_m + (static_cast<float>(r) + 0.5f) * m.cell_size_m;
            if (std::fabs(y - s_nogo_y[k]) > k_nogo_radius_m) continue;
            for (int c = 0; c < m.cols; ++c) {
                const float x = m.origin_x_m + (static_cast<float>(c) + 0.5f) * m.cell_size_m;
                uint8_t& cell = m.grid[static_cast<size_t>(r) * m.cols + c];
                if (std::hypot(x - s_nogo_x[k], y - s_nogo_y[k]) <= k_nogo_radius_m &&
                    cell != static_cast<uint8_t>(perception::cell_state::cell_occupied)) {
                    cell = static_cast<uint8_t>(perception::cell_state::cell_unconfirmed);
                }
            }
        }
    }
}

void drop_oldest_nogo() {
    if (s_n_nogo == 0u) return;
    for (size_t k = 1u; k < s_n_nogo; ++k) {
        s_nogo_x[k - 1u] = s_nogo_x[k];
        s_nogo_y[k - 1u] = s_nogo_y[k];
    }
    --s_n_nogo;
}

// A way to a spot where a full turn is clear: the completed map (kept cubes, walls) and the fresh, agreeing sonar
// echoes (the beam's centre and edges, as points) near the robot.
planning::escape_plan find_escape(const core::map_snapshot& snap, const core::pose& pose, float max_back_m) {
    complete(snap, pose);
    uint16_t n = planning::gather_obstacle_points(*s_comp_p, pose.x_m, pose.y_m, 0.45f, s_esc_x, s_esc_y,
                                                  k_escape_points);
    const uint32_t now_ms = static_cast<uint32_t>(s_clock.now_us() / 1000ull);
    for (uint8_t id = 0u; id < k_sonars; ++id) {
        const uint32_t mm = s_sonar_mm[id].load();
        if (mm == 0u || mm > 350u || now_ms - s_sonar_ms[id].load() > 400u || s_sonar_streak[id].load() < 2u) continue;
        const auto& sp = geometry::sonar_poses[id];
        const float c = std::cos(pose.angle_rad);
        const float s = std::sin(pose.angle_rad);
        const float sx = pose.x_m + c * sp.x_m - s * sp.y_m;
        const float sy = pose.y_m + s * sp.x_m + c * sp.y_m;
        const float r = static_cast<float>(mm) * 0.001f;
        for (int k = -2; k <= 2 && n < k_escape_points; ++k) {
            const float a = pose.angle_rad + sp.yaw_rad + 0.5f * static_cast<float>(k) * tuning::sonar_half_beam_rad;
            s_esc_x[n] = sx + r * std::cos(a);
            s_esc_y[n] = sy + r * std::sin(a);
            ++n;
        }
    }
    planning::escape_params prm{};
    prm.max_back_m = max_back_m;
    return planning::plan_escape(pose, s_esc_x, s_esc_y, n, prm);
}

// Median of the echoes a sonar gave while localising; NAN if it mostly heard nothing.
float sonar_median(uint8_t id) {
    float v[k_sonar_keep];
    uint8_t n = 0u;
    uint8_t pings = 0u;
    portENTER_CRITICAL(&s_sonar_mux);
    n = s_loc_sonar_echoes[id];
    pings = s_loc_sonar_pings[id];
    std::memcpy(v, s_loc_sonar_m[id], sizeof(v));
    portEXIT_CRITICAL(&s_sonar_mux);
    if (n > k_sonar_keep) n = static_cast<uint8_t>(k_sonar_keep);
    if (n < 3u || 2u * n < pings) return NAN;
    for (uint8_t i = 1u; i < n; ++i) {  // insertion sort, n <= 16
        const float x = v[i];
        uint8_t j = i;
        for (; j > 0u && v[j - 1u] > x; --j) v[j] = v[j - 1u];
        v[j] = x;
    }
    return v[n / 2u];
}

// The START fix (corner_fit) and the way out of the corner; answers CTRL through the two mailboxes.
void localise(uint64_t now_us, uint32_t seq) {
    char line[64];
    const uint32_t n = s_loc_n.load();
    perception::corner_fit_params prm{};
    const perception::corner_fit_result r = perception::fit_start_corner(s_loc_x, s_loc_y, n, prm);
    float ranges[k_sonars];
    for (uint8_t i = 0u; i < k_sonars; ++i) ranges[i] = sonar_median(i);
    std::snprintf(line, sizeof(line), "fit: %" PRIu32 " pts, L%u/%u B%u/%u R%u T%u ru %d%%", n, r.n_left,
                  r.stretches_left, r.n_bottom, r.stretches_bottom, r.n_right, r.n_top,
                  static_cast<int>(std::lround(r.runner_up * 100.0f)));
    (void)s_ch_plan.push_text(now_us, line);
    std::snprintf(line, sizeof(line), "sonar mm F%d FL%d FR%d L%d R%d",
                  std::isfinite(ranges[0]) ? static_cast<int>(std::lround(ranges[0] * 1000.0f)) : -1,
                  std::isfinite(ranges[1]) ? static_cast<int>(std::lround(ranges[1] * 1000.0f)) : -1,
                  std::isfinite(ranges[2]) ? static_cast<int>(std::lround(ranges[2] * 1000.0f)) : -1,
                  std::isfinite(ranges[3]) ? static_cast<int>(std::lround(ranges[3] * 1000.0f)) : -1,
                  std::isfinite(ranges[4]) ? static_cast<int>(std::lround(ranges[4] * 1000.0f)) : -1);
    (void)s_ch_plan.push_text(now_us, line);

    loc_result lr{};
    lr.seq = seq;
    const char* why = nullptr;
    if (r.ok) {
        lr.ok = true;
        lr.x_m = r.x_m;
        lr.y_m = r.y_m;
        lr.angle_rad = r.angle_rad;
        // The sonars as a cross-check only (the LiDAR fit is the better one when the near walls echo).
        const perception::sonar_fix sf = perception::fit_start_sonars(r.angle_rad, ranges, prm);
        if (sf.ok) {
            std::snprintf(line, sizeof(line), "sonar check: %+d %+d mm vs lidar",
                          static_cast<int>(std::lround((sf.x_m - r.x_m) * 1000.0f)),
                          static_cast<int>(std::lround((sf.y_m - r.y_m) * 1000.0f)));
            (void)s_ch_plan.push_text(now_us, line);
        }
    } else if (!r.heading_ok) {
        why = "heading ambiguous (far walls not seen)";
    } else {
        // Black near walls: the LiDAR heading, the sonars' position.
        const perception::sonar_fix sf = perception::fit_start_sonars(r.angle_rad, ranges, prm);
        if (sf.ok) {
            lr.ok = true;
            lr.by_sonar = true;
            lr.x_m = sf.x_m;
            lr.y_m = sf.y_m;
            lr.angle_rad = r.angle_rad;
            std::snprintf(line, sizeof(line), "position by sonar: %u echoes, margin %d mm", sf.used,
                          static_cast<int>(std::lround(sf.margin_m * 1000.0f)));
            (void)s_ch_plan.push_text(now_us, line);
        } else {
            why = "near walls unseen, sonars ambiguous";
        }
    }
    if (!lr.ok && s_loc_last_try.load() && r.points > 0u) {
        // Last try: go on from the best guess (never just stand there). Heading: the best LiDAR heading. Position:
        // the sonars' best fit if any echo was used, else the middle of the START square.
        const perception::sonar_fix sf = perception::fit_start_sonars(r.angle_rad, ranges, prm);
        lr.ok = true;
        lr.by_sonar = true;
        lr.angle_rad = r.angle_rad;
        const bool sonar_in = sf.used > 0u && sf.x_m > 0.05f && sf.y_m > 0.05f && sf.x_m < prm.square_m &&
                              sf.y_m < prm.square_m;
        lr.x_m = sonar_in ? sf.x_m : 0.5f * prm.square_m;
        lr.y_m = sonar_in ? sf.y_m : 0.5f * prm.square_m;
        std::snprintf(line, sizeof(line), "GUESS start (%s): %s", sonar_in ? "sonar" : "centre", why);
        (void)s_ch_plan.push_text(now_us, line);
    }
    exit_msg em{};
    em.seq = seq;
    if (lr.ok) {
        core::pose p{};
        p.x_m = lr.x_m;
        p.y_m = lr.y_m;
        p.angle_rad = lr.angle_rad;
        em.way = planning::plan_start_exit(p);
        s_start_fix = p;
        s_have_fix = true;
        std::snprintf(line, sizeof(line), "START x %d y %d mm, %d deg (%s)",
                      static_cast<int>(std::lround(lr.x_m * 1000.0f)), static_cast<int>(std::lround(lr.y_m * 1000.0f)),
                      static_cast<int>(std::lround(lr.angle_rad * core::k_rad_to_deg)), lr.by_sonar ? "sonar" : "lidar");
        (void)s_ch_plan.push_text(now_us, line);
        if (em.way.ok) {
            std::snprintf(line, sizeof(line), "exit: %+d mm, turn %+d deg, %+d mm",
                          static_cast<int>(std::lround(em.way.first_m * 1000.0f)),
                          static_cast<int>(std::lround(em.way.turn_rad * core::k_rad_to_deg)),
                          static_cast<int>(std::lround(em.way.second_m * 1000.0f)));
            (void)s_ch_plan.push_text(now_us, line);
        }
        send_marks(now_us);
    } else {
        std::snprintf(line, sizeof(line), "NOT localised: %s", why);
        (void)s_ch_plan.push_text(now_us, line);
    }
    s_exit_mbox.write(em);
    s_loc_mbox.write(lr);
}

// complete (+ no-go marks) -> inflate -> A* to the approach point -> smooth; fills *s_plan_p. false + why when there
// is no safe path. Margins by s_relax.
bool make_plan_once(const core::map_snapshot& snap, const core::pose& from, char* why, size_t why_n,
                    float& worst_turn_m) {
    core::map_snapshot& s_comp = *s_comp_p;
    core::map_snapshot& s_inf = *s_inf_p;
    plan_msg& s_plan = *s_plan_p;
    worst_turn_m = 1.0f;
    complete(snap, from);
    stamp_nogo(s_comp);
    perception::inflate_occupancy(s_comp, s_inf, k_inflation_m[s_relax]);
    float sx = 0.0f;
    float sy = 0.0f;
    if (!planning::escape_start(s_inf, from.x_m, from.y_m, k_escape_max_m, sx, sy)) {  // CTRL recovers
        std::snprintf(why, why_n, "boxed in");
        return false;
    }
    s_astar = planning::plan_astar_bounded(s_inf, sx, sy, k_approach_x_m, k_goal_y_m, k_astar_budget);
    if (!s_astar.found) {
        std::snprintf(why, why_n, "%s", s_astar.exhausted_budget ? "A* budget" : "no path");
        return false;
    }
    // A* joins cell centres: start at the robot itself and end on the approach point itself.
    uint16_t m = 0u;
    const bool escaped = (sx != from.x_m || sy != from.y_m);
    if (escaped) {  // inside the margin: back out to the free cell first
        s_in_x[m] = from.x_m;
        s_in_y[m] = from.y_m;
        ++m;
    }
    for (uint16_t i = 0u; i < s_astar.path_len && m < tuning::max_path_points + 1u; ++i, ++m) {
        s_in_x[m] = s_astar.path_x[i];
        s_in_y[m] = s_astar.path_y[i];
    }
    if (!escaped && m > 0u) {  // the first A* cell is the robot's own cell
        s_in_x[0] = from.x_m;
        s_in_y[0] = from.y_m;
    }
    s_in_x[m] = k_approach_x_m;
    s_in_y[m] = k_goal_y_m;
    ++m;
    // Corners sharper than path_sharp_corner_rad are stop + turn on the spot: moved clear of the mapped cubes.
    const planning::pivot_rule rule{&s_comp, geometry::max_safe_turn_in_place_radius_m, tuning::path_sharp_corner_rad};
    s_plan.n = planning::smooth_path(s_inf, s_in_x, s_in_y, m, k_point_step_m, s_plan.x_m, s_plan.y_m,
                                     static_cast<uint16_t>(tuning::max_path_points), &rule);
    if (s_plan.n < 2u) {
        std::snprintf(why, why_n, "path too short");
        return false;
    }
    // Turns on the spot sweep max_safe_turn_in_place_radius_m: at the start if the path leaves well off the nose,
    // at every sharp corner (the tracker stops there) and at the approach point (the turn to the door).
    const float h0 = std::atan2(s_plan.y_m[1] - s_plan.y_m[0], s_plan.x_m[1] - s_plan.x_m[0]);
    if (std::fabs(core::wrap_angle_rad(h0 - from.angle_rad)) > k_in_place_enter_rad) {
        worst_turn_m = std::fmin(worst_turn_m, turn_clearance_m(from.x_m, from.y_m));
    }
    for (uint16_t i = 1u; i + 1u < s_plan.n; ++i) {
        const float h1 = std::atan2(s_plan.y_m[i] - s_plan.y_m[i - 1u], s_plan.x_m[i] - s_plan.x_m[i - 1u]);
        const float h2 = std::atan2(s_plan.y_m[i + 1u] - s_plan.y_m[i], s_plan.x_m[i + 1u] - s_plan.x_m[i]);
        if (std::fabs(core::wrap_angle_rad(h2 - h1)) > tuning::path_sharp_corner_rad) {
            worst_turn_m = std::fmin(worst_turn_m, turn_clearance_m(s_plan.x_m[i], s_plan.y_m[i]));
        }
    }
    // The approach point: the turn to face the door.
    worst_turn_m = std::fmin(worst_turn_m, turn_clearance_m(k_approach_x_m, k_goal_y_m));
    if (worst_turn_m < k_turn_need_m[s_relax]) {
        std::snprintf(why, why_n, "turn %d mm from a cube", static_cast<int>(std::lround(worst_turn_m * 1000.0f)));
        return false;
    }
    return true;
}

// make_plan_once; with no path, the no-go marks are dropped oldest first (a way there beats no way) and it tries
// again. Still nothing: the next plan uses smaller margins (s_relax, up to 2); a plan found resets them.
bool make_plan(const core::map_snapshot& snap, const core::pose& from, char* why, size_t why_n, float& worst_turn_m) {
    for (;;) {
        if (make_plan_once(snap, from, why, why_n, worst_turn_m)) {
            s_plan_relax = s_relax;
            s_relax = 0u;
            return true;
        }
        if (s_n_nogo == 0u) break;
        drop_oldest_nogo();
        (void)s_ch_plan.push_text(s_clock.now_us(), "no path: dropped a no-go mark");
    }
    if (s_relax < 2u) ++s_relax;
    return false;
}

void plan_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t answered = 0u;
    uint32_t loc_answered = 0u;
    uint32_t look_answered = 0u;
    uint32_t escape_answered = 0u;
    uint32_t nogo_seq = 0u;
    uint32_t epoch = 0u;
    bool pending = false;
    uint64_t pending_after_us = 0ull;
    uint64_t last_snap_us = 0ull;
    uint64_t last_replan_us = 0ull;
    uint64_t last_map_us = 0ull;
    uint16_t progress = 0u;
    uint32_t seq = 0u;
    plan_msg& s_plan = *s_plan_p;
    s_plan = plan_msg{};
    core::map_snapshot& s_inf = *s_inf_p;

    auto publish = [&](uint64_t now_us, bool ok, const char* what, const char* why, float worst_turn_m) {
        s_plan.ok = ok;
        s_plan.seq = ++seq;
        if (!ok) s_plan.n = 0u;
        s_plans->acquire_write() = s_plan;
        s_plans->publish();
        char line[64];
        if (ok) {
            std::snprintf(line, sizeof(line), "%s %" PRIu32 ": %u pts, turns >= %d mm", what, seq, s_plan.n,
                          static_cast<int>(std::lround(worst_turn_m * 1000.0f)));
            send_plan(now_us, s_plan);
            send_marks(now_us);
        } else {
            std::snprintf(line, sizeof(line), "%s FAILED: %s", what, why);
        }
        (void)s_ch_plan.push_text(now_us, line);
    };

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_plan_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        // A new run's map: forget the last run's kept cubes, no-go marks and relax level.
        const uint32_t e = s_map_epoch.load();
        if (e != epoch) {
            epoch = e;
            s_n_trusted = 0u;
            s_n_nogo = 0u;
            s_relax = 0u;
            s_plan_relax = 0u;
        }
        nogo_msg ng{};
        if (s_nogo_mbox.read(ng) && ng.seq != nogo_seq) {
            nogo_seq = ng.seq;
            if (s_n_nogo == k_max_nogo) drop_oldest_nogo();
            s_nogo_x[s_n_nogo] = ng.x_m;
            s_nogo_y[s_n_nogo] = ng.y_m;
            ++s_n_nogo;
        }

        const uint32_t loc_req = s_loc_request.load();
        if (loc_req != loc_answered) {
            loc_answered = loc_req;
            s_have_fix = false;
            localise(now_us, loc_req);
            win.items += 1u;
        }

        const uint32_t req = s_plan_request.load();
        if (req != answered) {  // plan on the first snapshot taken after the request
            answered = req;
            pending = true;
            pending_after_us = now_us;
        }
        const core::map_snapshot* snap = nullptr;
        (void)s_snaps->acquire_read(snap);
        const bool have_snap = snap != nullptr && snap->timestamp_us != 0ull && s_mapping.load();
        const bool fresh = have_snap && snap->timestamp_us != last_snap_us;
        core::pose pose{};
        const bool have_pose = s_hist.newest(pose);

        // Is a spin on the spot here clear of everything mapped (cubes and walls)?
        const uint32_t look = s_look_request.load();
        if (look != look_answered && have_snap && have_pose) {
            look_answered = look;
            complete(*snap, pose);
            const float clear = turn_clearance_m(pose.x_m, pose.y_m);
            const bool ok = clear >= geometry::max_safe_turn_in_place_radius_m + 0.005f;
            s_look_answer.store((look << 1) | (ok ? 1u : 0u));
            char line[48];
            std::snprintf(line, sizeof(line), "look: nearest mapped %d mm", static_cast<int>(std::lround(clear * 1000.0f)));
            (void)s_ch_plan.push_text(now_us, line);
        }

        // A way out for CTRL's recovery (on the newest snapshot; CTRL has stood still for a while by then).
        const uint32_t esc = s_escape_request.load();
        if (esc != escape_answered && have_snap && have_pose) {
            escape_answered = esc;
            escape_msg em{};
            em.seq = esc;
            em.way = find_escape(*snap, pose, static_cast<float>(s_escape_back_mm.load()) * 0.001f);
            s_escape_mbox.write(em);
            char line[64];
            if (em.way.spin_here) {
                std::snprintf(line, sizeof(line), "escape: spin here (%d mm clear)",
                              static_cast<int>(std::lround(em.way.end_clear_m * 1000.0f)));
            } else if (em.way.ok) {
                std::snprintf(line, sizeof(line), "escape: %+d mm, turn %+d deg, %+d mm",
                              static_cast<int>(std::lround(em.way.first_m * 1000.0f)),
                              static_cast<int>(std::lround(em.way.turn_rad * core::k_rad_to_deg)),
                              static_cast<int>(std::lround(em.way.second_m * 1000.0f)));
            } else {
                std::snprintf(line, sizeof(line), "escape: none (back <= %u mm)",
                              static_cast<unsigned>(s_escape_back_mm.load()));
            }
            (void)s_ch_plan.push_text(now_us, line);
            send_map(now_us, *snap);
            win.items += 1u;
        }

        if (fresh && have_pose) {
            last_snap_us = snap->timestamp_us;
            char why[40] = "";
            float worst = 1.0f;
            bool sent_map = false;
            if (pending && snap->timestamp_us > pending_after_us) {
                pending = false;
                progress = 0u;
                const bool ok = make_plan(*snap, pose, why, sizeof(why), worst);
                publish(now_us, ok, "plan", why, worst);
                send_map(now_us, *snap);
                sent_map = true;
                last_map_us = now_us;
                win.items += 1u;
            } else if (s_driving.load() && s_plan.ok && now_us - last_replan_us >= k_replan_gap_us) {
                // Where the robot is along the path: the nearest point at or after the last one (forward only).
                float best = 1e9f;
                const uint16_t end = static_cast<uint16_t>(std::fmin(s_plan.n, progress + 24u));
                for (uint16_t i = progress; i < end; ++i) {
                    const float d = std::hypot(s_plan.x_m[i] - pose.x_m, s_plan.y_m[i] - pose.y_m);
                    if (d < best) {
                        best = d;
                        progress = i;
                    }
                }
                complete(*snap, pose);
                perception::inflate_occupancy(*s_comp_p, s_inf, k_inflation_m[s_plan_relax]);
                const uint16_t hit =
                    planning::first_blocked_point(s_inf, s_plan.x_m, s_plan.y_m, s_plan.n, static_cast<uint16_t>(progress + 1u));
                if (hit < s_plan.n) {
                    last_replan_us = now_us;
                    char line[64];
                    std::snprintf(line, sizeof(line), "path blocked %d mm ahead: replan",
                                  static_cast<int>(std::lround(k_point_step_m * 1000.0f * static_cast<float>(hit - progress))));
                    (void)s_ch_plan.push_text(now_us, line);
                    progress = 0u;
                    const bool ok = make_plan(*snap, pose, why, sizeof(why), worst);
                    publish(now_us, ok, "replan", why, worst);
                    win.items += 1u;
                }
            }
            if (!sent_map && now_us - last_map_us >= k_map_send_period_us) {
                last_map_us = now_us;
                complete(*snap, pose);
                send_map(now_us, *snap);
                send_marks(now_us);
            }
        }

        win.record(period_us, k_plan_period_ms * 1000ull, 100000ull, s_clock.now_us() - now_us);
        if (win.due(now_us)) win.publish(now_us, s_ch_plan);
    }
}

// ---------------------------------------------------------------- IMU (core 0)
void imu_task(void*) {
    // UART initialised here so its interrupt is allocated on core 0.
    const bool ok = s_imu_uart.init(pins::imu_uart_port, pins::imu_uart_rx_gpio, pins::imu_uart_tx_gpio,
                                    static_cast<int>(pins::imu_uart_baud), k_imu_uart_rx_bytes, true) &&
                    s_imu.init(&s_imu_uart, &s_imu_mbox);
    if (!ok) {
        (void)s_ch_imu.push_text(s_clock.now_us(), "IMU init FAILED: task stopped");
        vTaskDelete(nullptr);
        return;
    }
    s_imu.set_calibration(0.0f, 0.0f, geometry::imu_yaw_sign);  // CCW positive
    s_imu_uart.flush();

    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t last_seq = 0u;
    uint64_t last_sample_us = 0ull;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_imu_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        s_imu.step(now_us);
        const core::imu_sample smp = s_imu.latest();
        if (smp.seq != last_seq && smp.timestamp_us > 0ull) {
            win.items += 1u;
            if (now_us >= smp.timestamp_us) win.age(now_us - smp.timestamp_us);
            if (last_sample_us > 0ull && smp.timestamp_us > last_sample_us) {
                const uint32_t gap_us = static_cast<uint32_t>(smp.timestamp_us - last_sample_us);
                if (gap_us > win.extra) win.extra = gap_us;
            }
            last_seq = smp.seq;
            last_sample_us = smp.timestamp_us;
        }

        win.record(period_us, k_imu_period_ms * 1000ull, k_imu_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            push_health(s_ch_imu, now_us, s_imu.health());
            win.publish(now_us, s_ch_imu);
        }
    }
}

// ---------------------------------------------------------------- SENSOR_IO (core 0)
// A new sonar result: through the spike filter (sensor pose from the newest pose), to PERCEPT (mapping), to CTRL
// (slow-down / stop / turn guard), and into the START fix while localising (echoes <= 30 cm only: its model).
void take_sonar(const core::sonar_sample& smp, bool collecting) {
    const uint8_t id = smp.sensor_id;
    if (id >= k_sonars) return;
    const bool echo = smp.status == core::sample_status::ok && !smp.no_echo && smp.range_m >= tuning::sonar_min_range_m &&
                      smp.range_m <= tuning::sonar_max_range_m;
    core::pose p{};
    (void)s_hist.newest(p);
    const auto& sp = geometry::sonar_poses[id];
    const float c = std::cos(p.angle_rad);
    const float s = std::sin(p.angle_rad);
    sonar_ping ping{};
    ping.smp = smp;
    ping.sx_m = p.x_m + c * sp.x_m - s * sp.y_m;
    ping.sy_m = p.y_m + s * sp.x_m + c * sp.y_m;
    ping.axis_rad = p.angle_rad + sp.yaw_rad;
    ping.turn_rate_radps = p.turn_rate_radps;
    const perception::sonar_reading rd =
        s_sonar_filter.update(id, echo ? smp.range_m : NAN, ping.sx_m, ping.sy_m, ping.axis_rad);
    ping.confirmed = rd.confirmed;
    (void)s_sonar_ring.push(ping);
    s_sonar_mm[id].store(echo ? static_cast<uint32_t>(std::lround(smp.range_m * 1000.0f)) : 0u);
    s_sonar_streak[id].store(rd.streak);
    s_sonar_ms[id].store(static_cast<uint32_t>(smp.timestamp_us / 1000ull));
    if (!collecting) return;
    const bool fix_echo = echo && smp.range_m <= tuning::sonar_start_fix_max_m;
    portENTER_CRITICAL(&s_sonar_mux);
    if (s_loc_sonar_pings[id] < 255u) ++s_loc_sonar_pings[id];
    if (fix_echo && s_loc_sonar_echoes[id] < k_sonar_keep) {
        s_loc_sonar_m[id][s_loc_sonar_echoes[id]] = smp.range_m;
        ++s_loc_sonar_echoes[id];
    }
    portEXIT_CRITICAL(&s_sonar_mux);
}

void sensor_io_task(void*) {
    uint32_t last_req_id = 0u;
    bool stby_applied = false;
    bool was_collecting = false;
    uint64_t prev_us = s_clock.now_us();
    uint64_t last_btn_us = 0ull;
    uint8_t last_buttons = 0xFFu;
    uint64_t btn1_since_us = 0ull;
    uint64_t btn2_since_us = 0ull;
    bool btn2_held_sent = false;
    bool sonar_was_on = false;
    uint32_t sonar_seq[k_sonars]{};
    loop_window win{};
    win.window_start_us = prev_us;
    (void)s_expander.set_stby(false);  // motors off until a run starts
    s_sonar_filter.reset();

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, ticks_at_least_one(k_io_wait_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        core::dir_request req{};
        if (s_dir_req.read(req) && req.req_id != last_req_id) {
            const uint64_t t0 = s_clock.now_us();
            core::dir_applied applied{};
            (void)s_expander.apply_direction(req, applied, t0);
            const uint64_t t1 = s_clock.now_us();
            s_dir_applied.write(applied);
            last_req_id = req.req_id;

            core::telem_dir_event ev{};
            ev.req_id = req.req_id;
            ev.latency_us = (t1 >= req.issue_time_us) ? static_cast<uint32_t>(t1 - req.issue_time_us) : 0u;
            ev.i2c_write_us = static_cast<uint32_t>(t1 - t0);
            ev.left_dir = static_cast<int8_t>(applied.left_dir);
            ev.right_dir = static_cast<int8_t>(applied.right_dir);
            ev.ok = applied.ok ? 1u : 0u;
            (void)s_ch_io.push(now_us, core::telem_record_type::dir_event, &ev, sizeof(ev));
        }

        const bool want = s_stby_want.load();
        if (want != stby_applied && s_expander.set_stby(want)) {
            stby_applied = want;
        }

        // Sonars: one ping at a time on the driver's schedule (F, L, R, F, FL, FR).
        const bool collecting = s_collect.load();
        if (collecting && !was_collecting) {
            portENTER_CRITICAL(&s_sonar_mux);
            std::memset(s_loc_sonar_echoes, 0, sizeof(s_loc_sonar_echoes));
            std::memset(s_loc_sonar_pings, 0, sizeof(s_loc_sonar_pings));
            portEXIT_CRITICAL(&s_sonar_mux);
        }
        was_collecting = collecting;
        const bool sonar_on = s_sonar_on.load();
        if (sonar_on && !sonar_was_on) s_sonar_filter.reset();  // no echoes from the last run
        sonar_was_on = sonar_on;
        if (sonar_on) s_sonars.step(now_us);  // silent until a task is confirmed
        for (uint8_t id = 0u; id < k_sonars; ++id) {
            const core::sonar_sample smp = s_sonars.latest(id);
            if (smp.seq == sonar_seq[id] || smp.timestamp_us == 0ull) continue;
            sonar_seq[id] = smp.seq;
            take_sonar(smp, collecting);
            core::telem_sonar_sample rec{};
            rec.sensor_id = id;
            rec.status = static_cast<uint8_t>(smp.status);
            rec.no_echo = smp.no_echo ? 1u : 0u;
            rec.stuck = smp.stuck ? 1u : 0u;
            rec.range_m = smp.range_m;
            rec.seq = smp.seq;
            (void)s_ch_io.push(now_us, core::telem_record_type::sonar_sample, &rec, sizeof(rec));
        }

        // Touch buttons at 50 Hz. Button 2 (B7): released within 0.6 s = tap (next task), held 1 s = confirm.
        if (now_us - last_btn_us >= timing::btn_poll_period_us) {
            last_btn_us = now_us;
            uint8_t gpiob = 0u;
            if (s_i2c.read_reg(pins::mcp23017_addr, k_mcp_gpiob_reg, &gpiob, 1u)) {
                const uint8_t raw = gpiob & (pins::mcp_btn_task1_bit | pins::mcp_btn_task2_bit);
                const uint8_t touched = pins::mcp_btn_active_high ? raw : static_cast<uint8_t>(~raw & (pins::mcp_btn_task1_bit | pins::mcp_btn_task2_bit));
                const bool first_read = last_buttons == 0xFFu;
                last_buttons = raw;
                if ((touched & pins::mcp_btn_task2_bit) != 0u) {
                    // A finger already on it at power-on is not a press.
                    if (btn2_since_us == 0ull && !first_read) btn2_since_us = now_us;
                    if (btn2_since_us != 0ull && !btn2_held_sent && now_us - btn2_since_us >= k_btn2_hold_us) {
                        btn2_held_sent = true;
                        s_btn2_holds.fetch_add(1u);
                        (void)s_ch_io.push_text(now_us, "button 2 held: confirm");
                    }
                } else {
                    if (btn2_since_us != 0ull && !btn2_held_sent && now_us - btn2_since_us <= k_btn2_tap_max_us) {
                        s_btn2_taps.fetch_add(1u);
                        (void)s_ch_io.push_text(now_us, "button 2 tap");
                    }
                    btn2_since_us = 0ull;
                    btn2_held_sent = false;
                }
                // Touch button 1 (B6) while idle: a short touch (< 1 s) runs the LED self-test again; held 3 s
                // boots the other app slot (OTA, no cable).
                if ((touched & pins::mcp_btn_task1_bit) == 0u && btn1_since_us != 0ull &&
                    now_us - btn1_since_us < 1000000ull && s_ota_allow.load()) {
                    s_led_test.fetch_add(1u);
                    (void)s_ch_io.push_text(now_us, "touch button 1: LED self-test");
                }
                if ((touched & pins::mcp_btn_task1_bit) != 0u && s_ota_allow.load()) {
                    if (btn1_since_us == 0ull) btn1_since_us = now_us;
                    if (now_us - btn1_since_us >= 3000000ull) {
                        std::printf("button 1 held 3 s: booting the other app slot\n");
                        if (!hal::ota_boot_other_slot()) {
                            (void)s_ch_io.push_text(now_us, "other slot: no valid image");
                            btn1_since_us = now_us + 60000000ull;  // not again for a minute
                        }
                    }
                } else {
                    btn1_since_us = 0ull;
                }
            }
        }

        s_expander.step(now_us);

        win.record(period_us, k_io_wait_ms * 1000ull, k_io_late_us, s_clock.now_us() - now_us, true);
        if (win.due(now_us)) {
            push_health(s_ch_io, now_us, s_expander.health());
            for (uint8_t id = 0u; id < k_sonars; ++id) push_health(s_ch_io, now_us, s_sonars.health(id));
            win.publish(now_us, s_ch_io);
        }
    }
}

// ---------------------------------------------------------------- TELEM (core 0)
const char* source_name(uint8_t id) {
    switch (static_cast<core::task_id>(id)) {
        case core::task_id::task_ctrl: return "CTRL";
        case core::task_id::task_sensor_io: return "IO";
        case core::task_id::task_imu: return "IMU";
        case core::task_id::task_lidar: return "LIDAR";
        case core::task_id::task_percept: return "PERCEPT";
        case core::task_id::task_mission: return "PLAN";
        case core::task_id::task_telem: return "TELEM";
        default: return "?";
    }
}

const char* device_name(uint8_t id) {
    switch (static_cast<core::device_id>(id)) {
        case core::device_id::dev_lidar: return "lidar";
        case core::device_id::dev_motors: return "motors";
        case core::device_id::dev_encoders: return "encoders";
        case core::device_id::dev_expander: return "expander";
        case core::device_id::dev_imu: return "imu";
        case core::device_id::dev_sonar_f: return "sonar F";
        case core::device_id::dev_sonar_fl: return "sonar FL";
        case core::device_id::dev_sonar_fr: return "sonar FR";
        case core::device_id::dev_sonar_l: return "sonar L";
        case core::device_id::dev_sonar_r: return "sonar R";
        default: return "device";
    }
}

// UART copy of the slow records, so the bench is readable with no PC tool too.
void print_record(const core::log_record& rec) {
    switch (static_cast<core::telem_record_type>(rec.record_type)) {
        case core::telem_record_type::loop_stats: {
            core::telem_loop_stats st{};
            std::memcpy(&st, rec.payload, sizeof(st));
            if (st.late_count != 0u || st.ring_dropped != 0u) {  // quiet unless something is wrong
                std::printf("%-7s late %" PRIu32 "  dropped %" PRIu32 "  exec max %" PRIu32 " us\n",
                            source_name(rec.source_id), st.late_count, st.ring_dropped, st.max_exec_us);
            }
            break;
        }
        case core::telem_record_type::device_health: {
            core::telem_device_health h{};
            std::memcpy(&h, rec.payload, sizeof(h));
            if (h.state != 0u || h.error_count != 0u) {
                std::printf("  %s %s errors %" PRIu32 " drops %" PRIu32 "\n", device_name(h.dev_id),
                            h.state == 1u ? "DEGRADED" : "FAILED", h.error_count, h.drop_count);
            }
            break;
        }
        case core::telem_record_type::text:
            std::printf("  [%s] %.48s\n", source_name(rec.source_id), reinterpret_cast<const char*>(rec.payload));
            break;
        default:
            break;
    }
}

// ---------------------------------------------------------------- LEDs (from TELEM, core 0)
constexpr size_t k_leds = 3u;          // the 2 setup LEDs + the colour sensor's (writing a missing one is harmless)
constexpr uint8_t k_led_max = 40u;     // of 255: bright enough indoors, ~10 mA per LED
constexpr uint64_t k_led_test_us = 3000000ull + 4u * 600000ull + 1500000ull;

hal::rgb8 scale(hal::rgb8 c, float f) {
    auto k = [&](uint8_t v) { return static_cast<uint8_t>(std::lround(static_cast<float>(v) * f)); };
    return hal::rgb8{k(c.r), k(c.g), k(c.b)};
}

// The self-test frame at time t into it; false once it is over.
bool led_test_frame(uint64_t t, hal::rgb8* px) {
    const hal::rgb8 r{k_led_max, 0, 0}, g{0, k_led_max, 0}, b{0, 0, k_led_max}, w{k_led_max, k_led_max, k_led_max};
    if (t < 3000000ull) {  // which is which: index 0 red, 1 green, 2 blue
        px[0] = r;
        px[1] = g;
        px[2] = b;
        return true;
    }
    t -= 3000000ull;
    const hal::rgb8 seq[4] = {r, g, b, w};
    if (t < 4u * 600000ull) {  // each colour on every LED (a dead colour channel shows here)
        for (size_t i = 0u; i < k_leds; ++i) px[i] = seq[t / 600000ull];
        return true;
    }
    t -= 4u * 600000ull;
    if (t < 1500000ull) {  // white ramp up and down: smooth = the timing is right
        const float f = 1.0f - std::fabs(static_cast<float>(t) / 750000.0f - 1.0f);
        for (size_t i = 0u; i < k_leds; ++i) px[i] = scale(w, f);
        return true;
    }
    return false;
}

// One-shot animation frame on index 0, t after the event; false once it is over.
//  task 1/2/3: one 300 ms blink red / green / blue; confirm: two quick white blinks; refused: three quick red.
bool led_event_frame(led_event e, uint64_t t, hal::rgb8& px) {
    const hal::rgb8 off{0, 0, 0};
    switch (e) {
        case led_event::task1:
        case led_event::task2:
        case led_event::task3: {
            if (t >= 300000ull) return false;
            px = (e == led_event::task1) ? hal::rgb8{k_led_max, 0, 0}
                 : (e == led_event::task2) ? hal::rgb8{0, k_led_max, 0} : hal::rgb8{0, 0, k_led_max};
            return true;
        }
        case led_event::confirm:
        case led_event::refused: {
            const uint64_t blinks = (e == led_event::confirm) ? 2u : 3u;
            const uint64_t k_half_us = 100000ull;  // 100 ms on, 100 ms off
            if (t >= blinks * 2u * k_half_us) return false;
            const bool on = (t / k_half_us) % 2u == 0u;
            px = !on ? off : (e == led_event::confirm) ? hal::rgb8{k_led_max, k_led_max, k_led_max}
                                                         : hal::rgb8{k_led_max, 0, 0};
            return true;
        }
        default:
            return false;
    }
}

// The bench state on index 0 while a task runs (off at power-on / after a tap; index 1 is kept for later).
void led_state_frame(uint64_t now_us, hal::rgb8* px) {
    const auto ph = static_cast<bench_phase>(s_phase.load());
    const bool blink = (now_us / 250000ull) % 2u == 0u;
    hal::rgb8 c{0, 0, k_led_max};
    switch (ph) {
        case bench_phase::waiting: c = hal::rgb8{0, 0, 0}; break;
        case bench_phase::rest:
        case bench_phase::localise:
        case bench_phase::locating:
        case bench_phase::map: c = hal::rgb8{k_led_max, k_led_max, 0}; break;
        case bench_phase::recover: c = blink ? hal::rgb8{k_led_max, k_led_max / 3u, 0} : hal::rgb8{0, 0, 0}; break;
        case bench_phase::settle:
        case bench_phase::done: c = hal::rgb8{k_led_max, k_led_max, k_led_max}; break;
        case bench_phase::halted: c = blink ? hal::rgb8{k_led_max, 0, 0} : hal::rgb8{0, 0, 0}; break;
        default: c = hal::rgb8{0, k_led_max, 0}; break;  // exit, look, spin, plan, drive, door, aim, scan
    }
    px[0] = c;
}

void telem_task(void*) {
    core::telem_frame_builder frame;
    uint32_t frame_seq = 0u;
    TickType_t wake = xTaskGetTickCount();
    uint64_t last_link_print_us = 0ull;
    bool confirmed = false;
    bool boot_reported = false;
    // LEDs: RMT set up here so its interrupt is on core 0.
    const bool leds_ok = s_pixels.init(pins::rgb_chain_din_gpio, k_leds);
    std::printf("LEDs on GPIO %d: %s\n", pins::rgb_chain_din_gpio, leds_ok ? "ok" : "RMT init FAILED");
    uint32_t led_test_seen = s_led_test.load();
    uint64_t led_test_start_us = 0ull;  // power-on: LEDs stay off (button 1 short touch = self-test)
    uint32_t led_event_seen = s_led_event.load();
    led_event led_ev = led_event::none;
    uint64_t led_ev_start_us = 0ull;
    uint8_t led_step_printed = 0xFFu;
    hal::rgb8 led_last[k_leds]{};
    bool led_any = false;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(static_cast<uint32_t>(timing::telem_frame_period_us / 1000ull)));
        const uint64_t now_us = s_clock.now_us();

        s_link.poll(now_us);

        // LEDs: the self-test (boot, or button 1), else the bench state. Written only when something changes.
        if (leds_ok) {
            const uint32_t req = s_led_test.load();
            if (req != led_test_seen) {
                led_test_seen = req;
                led_test_start_us = now_us;
                led_step_printed = 0xFFu;
            }
            const uint32_t ev = s_led_event.load();
            if (ev != led_event_seen) {
                led_event_seen = ev;
                led_ev = static_cast<led_event>(ev & 0x0Fu);
                led_ev_start_us = now_us;
            }
            hal::rgb8 px[k_leds]{};
            const uint64_t t = now_us - led_test_start_us;
            const bool testing = led_test_start_us != 0ull && led_test_frame(t, px);
            if (testing) {
                const uint8_t step = (t < 3000000ull) ? 0u : (t < 5400000ull ? 1u : 2u);
                if (step != led_step_printed) {
                    led_step_printed = step;
                    static constexpr const char* k_steps[3] = {
                        "LED test 1/3: index 0 RED, index 1 GREEN, index 2 BLUE (3 s)",
                        "LED test 2/3: all red, green, blue, white (0.6 s each)",
                        "LED test 3/3: white fade up and down"};
                    std::printf("%s\n", k_steps[step]);
                    (void)s_ch_telem.push_text(now_us, step == 0u ? "LED test: 0 red 1 green 2 blue" :
                                                       (step == 1u ? "LED test: all R, G, B, W" : "LED test: white fade"));
                }
            } else {
                led_test_start_us = 0ull;
                led_state_frame(now_us, px);
                if (!s_tasks_ok.load()) px[0] = ((now_us / 100000ull) % 2u == 0u) ? hal::rgb8{k_led_max, 0, 0} : hal::rgb8{0, 0, 0};
                if (led_ev != led_event::none && !led_event_frame(led_ev, now_us - led_ev_start_us, px[0])) {
                    led_ev = led_event::none;
                }
            }
            bool changed = !led_any;
            for (size_t i = 0u; i < k_leds; ++i) {
                changed = changed || px[i].r != led_last[i].r || px[i].g != led_last[i].g || px[i].b != led_last[i].b;
            }
            if (changed) {
                led_any = s_pixels.write_pixels(px, k_leds);
                for (size_t i = 0u; i < k_leds; ++i) led_last[i] = px[i];
            }
        }

        // Boot report once (the dashboard log shows whether every task exists and the internal RAM left).
        if (!boot_reported && now_us >= 3000000ull) {
            boot_reported = true;
            char line[64];
            std::snprintf(line, sizeof(line), "boot: %s, iram %u free, blk %u",
                          s_tasks_ok.load() ? "tasks ok" : "TASK MISSING",
                          static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                          static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
            (void)s_ch_telem.push_text(now_us, line);
        }
        // An uploaded image confirms itself once it has shown it can take the next upload (and ran 10 s).
        if (!confirmed && s_ota.running() && s_link.has_ip() && now_us >= 10000000ull) {
            confirmed = true;
            const bool was_pending = hal::ota_running_info().pending_verify;
            if (hal::ota_mark_valid() && was_pending) {
                (void)s_ch_telem.push_text(now_us, "OTA: new image confirmed");
            }
        }
        const bool sending = s_link_ok && s_link.peer_ready();

        uint32_t dropped_total = 0u;
        for (core::telem_channel* ch : s_channels) dropped_total += ch->dropped();
        frame.begin(frame_seq, dropped_total);

        bool any = true;
        while (any) {
            any = false;
            for (core::telem_channel* ch : s_channels) {
                core::log_record rec{};
                if (!ch->pop(rec)) continue;
                any = true;
                print_record(rec);
                if (!sending) continue;
                if (frame.full()) {
                    const size_t len = frame.finish();
                    (void)s_link.send(frame.data(), len);
                    frame.begin(++frame_seq, dropped_total);
                }
                (void)frame.add(rec);
            }
        }
        if (sending && frame.record_count() > 0u) {
            const size_t len = frame.finish();
            (void)s_link.send(frame.data(), len);
            ++frame_seq;
        }

        if (s_link_ok && now_us - last_link_print_us >= 5000000ull) {
            last_link_print_us = now_us;
            std::printf("wifi: %s  lidar rpm %" PRIu32 ".%" PRIu32 "\n",
                        s_link.peer_ready() ? "PC connected (logging)"
                                            : (s_link.has_ip() ? "waiting for the dashboard" : "joining"),
                        s_lidar_rpm_x10.load() / 10u, s_lidar_rpm_x10.load() % 10u);
        }
        std::fflush(stdout);
    }
}

bool init_hardware() {
    gpio_config_t abort_cfg{};
    abort_cfg.pin_bit_mask = 1ULL << pins::abort_btn_gpio;
    abort_cfg.mode = GPIO_MODE_INPUT;
    abort_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    abort_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    abort_cfg.intr_type = GPIO_INTR_DISABLE;
    const bool abort_ok = gpio_config(&abort_cfg) == ESP_OK;

    // Expander first, so STBY is written low before the PWM pins come alive.
    const bool i2c_ok = s_i2c.init(pins::i2c0_port, pins::i2c0_sda_gpio, pins::i2c0_scl_gpio, pins::i2c0_freq_hz,
                                   timing::i2c_timeout_ms);
    const bool exp_ok = i2c_ok && s_expander.init(&s_i2c, pins::mcp23017_addr);

    const bool pwm_ok = s_pwm_left.init(pins::ledc_ch_motor_left, pins::motor_pwm_left_gpio, pins::motor_pwm_freq_hz,
                                        pins::pwm_resolution_bits, false) &&
                        s_pwm_right.init(pins::ledc_ch_motor_right, pins::motor_pwm_right_gpio,
                                         pins::motor_pwm_freq_hz, pins::pwm_resolution_bits, false);
    const bool pcnt_ok =
        s_pcnt_left.init(pins::pcnt_unit_left, pins::enc_left_a_gpio, pins::enc_left_b_gpio, k_glitch_filter_ns) &&
        s_pcnt_right.init(pins::pcnt_unit_right, pins::enc_right_a_gpio, pins::enc_right_b_gpio, k_glitch_filter_ns);

    // Echo pins in sonar id order (geometry::sonar_poses): F, FL, FR, L, R. As apps/l2_t1_io_sonars (PASSED 4 Dec).
    static constexpr int k_echo_gpio[k_sonars] = {pins::sonar_echo_front_gpio, pins::sonar_echo_fl_gpio,
                                                  pins::sonar_echo_fr_gpio, pins::sonar_echo_left_gpio,
                                                  pins::sonar_echo_right_gpio};
    bool echo_ok = true;
    perabot::hal::edge_timer* echo_ptrs[k_sonars]{};
    for (size_t i = 0u; i < k_sonars; ++i) {
        echo_ok = s_echo[i].init_capture(static_cast<int>(i), k_echo_gpio[i], true) && echo_ok;
        echo_ptrs[i] = &s_echo[i];
    }
    const bool sonar_ok = exp_ok && echo_ok && s_sonars.init(&s_expander, echo_ptrs, nullptr);

    const bool motors_ok = pwm_ok && s_motors.init(&s_pwm_left, &s_pwm_right, &s_dir_req, &s_dir_applied);
    const bool enc_ok = pcnt_ok && s_encoders.init(&s_pcnt_left, &s_pcnt_right, nullptr);
    if (motors_ok) {
        s_motors.set_rail_voltage(tuning::motor_rail_volts);
        s_motors.set_slew_limit(k_no_slew_duty_per_s);  // wheel_pi output goes straight to the motor
        s_motors.set_deadband(0.0f, 0.0f);              // stiction is in wheel_pi's ks feedforward
        s_motors.set_reverse_threshold(tuning::motor_reverse_volts);
    }

    ESP_LOGI(k_tag, "init: abort=%d i2c=%d expander=%d pwm=%d pcnt=%d motors=%d encoders=%d sonar=%d", abort_ok,
             i2c_ok, exp_ok, pwm_ok, pcnt_ok, motors_ok, enc_ok, sonar_ok);
    return abort_ok && exp_ok && motors_ok && enc_ok && sonar_ok;
}

}  // namespace

extern "C" void app_main(void) {
    s_dir_req.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_dir_applied.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_imu_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_loc_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_exit_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    for (size_t i = 0u; i < k_sonars; ++i) {
        s_sonar_mm[i].store(0u);
        s_sonar_ms[i].store(0u);
    }

    vTaskDelay(pdMS_TO_TICKS(300));
    const hal::ota_app_info app = hal::ota_running_info();
    ESP_LOGI(k_tag, "app %s %s, built %s, slot %s%s", app.project, app.elf_sha256, app.built, app.slot,
             app.pending_verify ? " (NEW: not confirmed yet)" : "");
    // WiFi + OTA first: whatever fails below, the robot can still take a fixed image over the air.
    s_link_ok = s_link.init(k_ssid, k_password, tuning::telem_udp_port);
    if (s_link_ok && !s_ota.start(tuning::ota_http_port, k_password, &s_ota_allow)) {
        ESP_LOGE(k_tag, "OTA server did not start");
    }
    // Something failed: no robot tasks, but keep answering tools/ota.py (discovery + uploads).
    auto serve_ota_only = []() {
        s_ota_allow.store(true);
        for (;;) {
            s_link.poll(s_clock.now_us());
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    };
    // Big buffers in PSRAM: map snapshots, plans, the START scan.
    void* snaps_mem = heap_caps_malloc(sizeof(core::triple_buffer<core::map_snapshot>), MALLOC_CAP_SPIRAM);
    void* plans_mem = heap_caps_malloc(sizeof(core::triple_buffer<plan_msg>), MALLOC_CAP_SPIRAM);
    s_comp_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    s_inf_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    s_cubes_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    s_show_p = static_cast<uint8_t*>(heap_caps_malloc(tuning::max_grid_cells, MALLOC_CAP_SPIRAM));
    s_plan_p = static_cast<plan_msg*>(heap_caps_malloc(sizeof(plan_msg), MALLOC_CAP_SPIRAM));
    s_loc_x = static_cast<float*>(heap_caps_malloc(k_loc_points * sizeof(float), MALLOC_CAP_SPIRAM));
    s_loc_y = static_cast<float*>(heap_caps_malloc(k_loc_points * sizeof(float), MALLOC_CAP_SPIRAM));
    s_src_p = static_cast<uint8_t*>(heap_caps_malloc(tuning::max_grid_cells, MALLOC_CAP_SPIRAM));
    if (snaps_mem == nullptr || plans_mem == nullptr || s_comp_p == nullptr || s_inf_p == nullptr ||
        s_cubes_p == nullptr || s_show_p == nullptr || s_plan_p == nullptr || s_loc_x == nullptr || s_loc_y == nullptr ||
        s_src_p == nullptr) {
        ESP_LOGE(k_tag, "PSRAM buffers: allocation FAILED (is PSRAM up?). Nothing will run.");
        serve_ota_only();
    }
    s_snaps = new (snaps_mem) core::triple_buffer<core::map_snapshot>();
    s_plans = new (plans_mem) core::triple_buffer<plan_msg>();
    if (!init_hardware()) {
        s_motors.safe();
        s_expander.safe();
        s_sonars.safe();
        ESP_LOGE(k_tag, "init failed: nothing will move. Check wiring and the line above. OTA still works.");
        serve_ota_only();
    }
#if !defined(CONFIG_PERABOT_TELEM_WIFI)
    (void)hal::ota_mark_valid();  // radio-free build: it booted and found its hardware
#endif

    if (s_link_ok) {
        ESP_LOGI(k_tag, "DEBUG build: WiFi telemetry on. Start the dashboard (./run.sh --no-fake).");
    } else {
#if defined(CONFIG_PERABOT_TELEM_WIFI)
        ESP_LOGE(k_tag, "WiFi init failed (empty SSID in sdkconfig.wifi?). UART summaries only.");
#else
        ESP_LOGI(k_tag, "competition build: no radio, UART summaries only.");
#endif
    }
    ESP_LOGI(k_tag, "Trial 1: robot in the START square, any heading. Touch B7: 2 s rest, 3 s localise, exit the "
                    "corner, look-around, plan, drive to (%.3f, %.3f) through the door at %.2f m/s.",
             static_cast<double>(k_goal_x_m), static_cast<double>(k_goal_y_m), static_cast<double>(k_drive_mps));

    // SENSOR_IO first: STBY low before anything else runs, and its handle exists before CTRL can notify it. CTRL
    // next: it is the one that must exist (from 6 Dec 14:19 the LED build left too little internal RAM and CTRL,
    // created last, silently failed: buttons were seen, nothing acted on them). PERCEPT and PLAN (8 KB stacks, no
    // flash writes, no ISR work) run on PSRAM stacks to keep internal RAM free.
    bool tasks_ok = true;
    auto made = [&](BaseType_t r, const char* name) {
        if (r != pdPASS) {
            tasks_ok = false;
            ESP_LOGE(k_tag, "task %s NOT created (internal RAM %u free)", name,
                     static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
        }
    };
    auto made_ext = [&](TaskFunction_t fn, const char* name, uint32_t stack, UBaseType_t prio) {
        BaseType_t r = xTaskCreatePinnedToCoreWithCaps(fn, name, stack, nullptr, prio, nullptr,
                                                       timing::core_io_and_mission, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (r != pdPASS) {
            r = xTaskCreatePinnedToCore(fn, name, stack, nullptr, prio, nullptr, timing::core_io_and_mission);
        }
        made(r, name);
    };
    made(xTaskCreatePinnedToCore(sensor_io_task, "SENSOR_IO", timing::stack_bytes_sensor_io, nullptr,
                                 timing::prio_sensor_io, &s_sensor_io_handle, timing::core_io_and_mission), "SENSOR_IO");
    made(xTaskCreatePinnedToCore(ctrl_task, "CTRL", timing::stack_bytes_ctrl, nullptr, timing::prio_ctrl, nullptr,
                                 timing::core_ctrl), "CTRL");
    made(xTaskCreatePinnedToCore(imu_task, "IMU", timing::stack_bytes_imu, nullptr, timing::prio_imu, nullptr,
                                 timing::core_io_and_mission), "IMU");
    made(xTaskCreatePinnedToCore(lidar_task, "LIDAR", timing::stack_bytes_lidar, nullptr, timing::prio_lidar,
                                 nullptr, timing::core_io_and_mission), "LIDAR");
    made_ext(percept_task, "PERCEPT", timing::stack_bytes_percept, timing::prio_percept);
    made_ext(plan_task, "PLAN", timing::stack_bytes_mission, timing::prio_mission);
    made(xTaskCreatePinnedToCore(telem_task, "TELEM", timing::stack_bytes_telem, nullptr, timing::prio_telem,
                                 nullptr, timing::core_io_and_mission), "TELEM");
    s_tasks_ok.store(tasks_ok);
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(k_tag, "internal RAM after start: %u free, largest block %u",
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
             static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
}
