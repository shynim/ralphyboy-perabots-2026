// L2 step 7b: the robot plans on its live map. The 6b-4 mapping chain (LiDAR -> map_builder with the shared
// pose_history), then a PLAN task (the arch's MISSION slot) runs the 7a pipeline on map snapshots: complete_cubes ->
// inflate_occupancy (9 cm) -> A* -> smooth_path, and hands the path to CTRL (follow_path). While driving it checks the
// rest of the path against every new snapshot (5 Hz) and replans from the robot's pose when it is blocked.
// ROBOT ON THE FLOOR on the tape cross, facing along the tape line; the 6b-3 cube layout (centres, map frame):
//   (0.40, 0.00) (0.65, 0.35) (0.70, -0.30) (1.00, 0.10) (0.30, -0.35). ABORT (GPIO0) stops everything.
// The layout is used only for the end report (closest true cube); the robot does not know it.
//
// Sequence (one touch of B7; touch again after DONE to repeat from the same start spot):
//   rest   2 s hands off. At the touch the pose is reset: map frame = the robot at the touch (x ahead, y left)
//   stand  3 s mapping standing still
//   spin   360 deg CCW on the spot at the start (nearest cube face 25 cm): every face near-ish seen face-on
//   plan   the first path on a snapshot taken after the spin (gives up after 3 s)
//   drive  follow the path to the goal (0.95, -0.15) at 0.20 m/s, replans as the map grows
//   settle 2 s still, then the last map snapshot and the summary
// Sharp corners (stop + turn on the spot) are moved max_safe_turn_in_place_radius_m clear of the mapped (completed)
// cubes by smooth_path's pivot rule; a plan is still refused (the robot stops) if one cannot be, or if a replan
// starts with a turn on the spot that close to a cube: the turn would sweep into it.
// Check: python3 tools/map_view.py --cubes "0.40,0.00; 0.65,0.35; 0.70,-0.30; 1.00,0.10; 0.30,-0.35" (path = plan)
//
// CTRL (core 1, 5 ms): encoders, IMU -> pose_estimator -> shared pose_history -> primitives -> wheel_pi x2 -> motors;
//   a path record (type 12) per tick while it runs; takes new paths from PLAN (triple buffer).
// LIDAR (core 0, 5 ms): lidar_driver -> sectors (triple buffer).
// PERCEPT (core 0, 5 ms): sectors -> map_builder; map snapshots to PLAN every 200 ms (triple buffer); map rows
//   (type 13, 1 Hz) and the points it used (type 14, tag 0).
// PLAN (core 0, 20 ms, prio_mission): the planner above; each plan as type 14 points with tag 255 (map frame, in
//   path order, sector_seq = plan number, t_us = index of the record's first point).
// SENSOR_IO (core 0): sole I2C owner: dir_request -> port B -> dir_applied, STBY, touch button 2 on B7.
// IMU (core 0, 5 ms): BNO085 UART-RVC -> mailbox. TELEM (core 0): WiFi to the dashboard / telem_rx.py + UART text.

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
#include "clock.h"
#include "cube_complete.h"
#include "encoders.h"
#include "expander.h"
#include "geometry.h"
#include "imu.h"
#include "i2c.h"
#include "lidar.h"
#include "mailbox.h"
#include "map_builder.h"
#include "motors.h"
#include "occupancy.h"
#include "pcnt.h"
#include "pins.h"
#include "pose_estimator.h"
#include "pose_history.h"
#include "primitives.h"
#include "pwm.h"
#include "telem.h"
#include "timing.h"
#include "triple_buffer.h"
#include "tuning.h"
#include "types.h"
#include "uart.h"
#include "udp_link.h"
#include "units.h"
#include "wheel_pi.h"

namespace {

namespace pins = perabot::config::pins;
namespace geometry = perabot::config::geometry;
namespace timing = perabot::config::timing;
namespace tuning = perabot::config::tuning;
namespace core = perabot::core;
namespace hal = perabot::hal;
namespace drivers = perabot::drivers;
namespace perception = perabot::perception;

constexpr const char* k_tag = "l2_plan_live";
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

#if defined(CONFIG_PERABOT_TELEM_WIFI)
constexpr const char* k_ssid = CONFIG_PERABOT_TELEM_WIFI_SSID;
constexpr const char* k_password = CONFIG_PERABOT_TELEM_WIFI_PASSWORD;
#else
constexpr const char* k_ssid = "";
constexpr const char* k_password = "";
#endif

// ---------------------------------------------------------------- test sequence and map (tools/map_view.py)
constexpr uint64_t k_first_rest_us = 2000000ull;  // after a touch: hands off before anything starts
constexpr uint64_t k_stand_us = 3000000ull;       // standing map first (the 6b-3 view)
constexpr uint64_t k_settle_us = 2000000ull;      // still at the goal, then the last snapshot
constexpr float k_drive_mps = 0.20f;
constexpr float k_turn_radps = 0.8f;              // corners and spin; + heading correction peaks 0.9 (sim) < 1.0 map gate
static_assert(k_turn_radps < tuning::map_max_turn_rate_radps, "turns would stop the mapping");
constexpr float k_spin_rad = 2.0f * core::k_pi;
constexpr uint64_t k_path_timeout_us = 30000000ull;
constexpr uint64_t k_spin_timeout_us = 20000000ull;  // 7 s of profile + margin

// Path in the map frame (x ahead, y left), metres; cut into 2.5 cm points like A* hands over.
constexpr float k_goal_x_m = 0.95f;                // between cubes 3 and 4, >= 20 cm from both
constexpr float k_goal_y_m = -0.15f;
constexpr uint64_t k_plan_wait_us = 3000000ull;    // CTRL gives up on the first plan after this
constexpr uint64_t k_replan_gap_us = 400000ull;    // at most one replan per this
constexpr uint32_t k_plan_period_ms = 20u;
constexpr uint32_t k_astar_budget = 4000u;         // expanded nodes (2880 cells)
constexpr float k_escape_max_m = 0.12f;            // a start inside the margin backs out to a free cell this close
// The true layout, for the end report only.
constexpr float k_cubes[5][2] = {{0.40f, 0.00f}, {0.65f, 0.35f}, {0.70f, -0.30f}, {1.00f, 0.10f}, {0.30f, -0.35f}};
constexpr float k_point_step_m = 0.025f;

constexpr float k_cell_m = 0.025f;
constexpr float k_origin_x_m = -0.30f;            // grid corner in the map frame
constexpr float k_origin_y_m = -0.60f;
constexpr uint8_t k_cols = 60u;                   // x: -0.30 .. +1.20 m
constexpr uint8_t k_rows = 48u;                   // y: -0.60 .. +0.60 m
static_assert(static_cast<size_t>(k_cols) * k_rows <= tuning::max_grid_cells, "map too big");
static_assert(k_cols <= core::k_telem_map_row_cells, "map row too wide for a record");
// A sector is used once the pose at its newest point's time + offset exists: CTRL writes a pose every 5 ms.
constexpr uint64_t k_pose_margin_us = 10000ull;
constexpr uint64_t k_snapshot_period_us = 1000000ull;  // map rows to telemetry
constexpr uint64_t k_plan_snap_period_us = 200000ull;   // map snapshots to PLAN
constexpr uint16_t k_rows_per_tick = 8u;          // map rows sent per PERCEPT tick (spreads a snapshot over 30 ms)
constexpr size_t k_sector_queue = 4u;
constexpr float k_no_slew_duty_per_s = 1000.0f;   // wheel_pi owns the voltage; no extra filter in the driver

enum class bench_phase : uint8_t { waiting = 0, rest = 1, stand = 2, drive = 3, spin = 4, settle = 5, done = 6, halted = 7, plan = 8 };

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

// ---------------------------------------------------------------- shared state
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
void crit_enter(void* ctx) { portENTER_CRITICAL(static_cast<portMUX_TYPE*>(ctx)); }
void crit_exit(void* ctx) { portEXIT_CRITICAL(static_cast<portMUX_TYPE*>(ctx)); }

hal::EspSystemClock s_clock;
hal::EspUdpLink s_link;
bool s_link_ok = false;
hal::EspI2cBus s_i2c;
hal::EspPwmOutput s_pwm_left;
hal::EspPwmOutput s_pwm_right;
hal::EspPcntCounter s_pcnt_left;
hal::EspPcntCounter s_pcnt_right;
hal::EspUartSource s_imu_uart;
hal::EspUartSource s_lidar_uart;
hal::EspPwmOutput s_lidar_pwm;
drivers::expander_driver s_expander;
drivers::motor_driver s_motors;
drivers::encoders_driver s_encoders;
drivers::imu_driver s_imu;
drivers::lidar_driver s_lidar;
perabot::control::wheel_pi s_pi_left;
perabot::control::wheel_pi s_pi_right;
perabot::control::primitives s_prim;
perabot::estimation::pose_estimator s_est;
perabot::estimation::pose_history s_hist;      // CTRL writes, PERCEPT reads (lock-free)
perception::map_builder s_map;                 // PERCEPT only
core::map_snapshot s_snap;                     // PERCEPT only
core::lidar_sector s_queue[k_sector_queue];    // PERCEPT only: sectors waiting for their poses

core::mailbox<core::dir_request> s_dir_req;
core::mailbox<core::dir_applied> s_dir_applied;
core::mailbox<core::imu_sample> s_imu_mbox;
core::triple_buffer<core::lidar_sector> s_sectors;
// Map buffers in PSRAM (allocated once in app_main, before the tasks): ~25 KB would not fit internal RAM.
core::triple_buffer<core::map_snapshot>* s_snaps = nullptr;  // PERCEPT -> PLAN
core::triple_buffer<plan_msg> s_plans;             // PLAN -> CTRL
std::atomic<bool> s_stby_want{false};
std::atomic<bool> s_start_request{false};
std::atomic<bool> s_mapping{false};          // CTRL -> PERCEPT: add sectors to the map
std::atomic<uint32_t> s_map_epoch{0u};       // CTRL -> PERCEPT: a new run, start a new map
std::atomic<uint32_t> s_plan_request{0u};    // CTRL -> PLAN: plan from the robot now, on a newer snapshot
std::atomic<bool> s_driving{false};          // CTRL -> PLAN: following its path, check it and replan
std::atomic<uint32_t> s_lidar_rpm_x10{0u};   // LIDAR -> CTRL: start only with the motor in its band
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

// Robot centre to the nearest TRUE cube's surface (end report only; the robot plans on its map).
float true_clearance_m(float x, float y) {
    const float half = 0.5f * geometry::trial1_cube_size_m;
    float best = 1e9f;
    for (const auto& q : k_cubes) {
        best = std::fmin(best, std::hypot(std::fmax(std::fabs(x - q[0]) - half, 0.0f),
                                          std::fmax(std::fabs(y - q[1]) - half, 0.0f)));
    }
    return best;
}

bool lidar_rpm_ok() {
    const float rpm = static_cast<float>(s_lidar_rpm_x10.load()) * 0.1f;
    return rpm >= tuning::lidar_rpm_min_ok && rpm <= tuning::lidar_rpm_max_ok;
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
    float max_cross_m = 0.0f;
    float turned_rad = 0.0f;   // summed tick by tick during the spin
    float min_clear_m = 1.0f;  // robot centre to the nearest true cube, while driving
    uint32_t last_plan_seq = 0u;
    uint32_t replans = 0u;
    float prev_yaw_rad = 0.0f;
    core::imu_sample imu{};
    s_pi_left.set_gains(wheel_gains());
    s_pi_right.set_gains(wheel_gains());
    s_prim.set_config(primitive_cfg());
    s_est.init(core::pose{}, geometry::wheel_track_m, 0.0f, 0.0f);
    s_est.set_wheel_scale(k_m_per_count_l, k_m_per_count_r);

    auto enter = [&](bench_phase next, uint64_t now_us) {
        ph = next;
        phase_start_us = now_us;
    };
    auto motors_on = [&](bool on) {
        s_stby_want.store(on);
        if (s_sensor_io_handle != nullptr) xTaskNotifyGive(s_sensor_io_handle);
    };
    auto halt = [&](uint64_t now_us, const char* why) {
        ph = bench_phase::halted;
        s_driving.store(false);
        s_mapping.store(false);
        s_motors.safe();
        motors_on(false);
        (void)s_ch_ctrl.push_text(now_us, why);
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
        turned_rad += core::wrap_angle_rad(pose.angle_rad - prev_yaw_rad);
        prev_yaw_rad = pose.angle_rad;

        if (ph != bench_phase::halted && gpio_get_level(static_cast<gpio_num_t>(pins::abort_btn_gpio)) == 0) {
            halt(now_us, "ABORT button: motors off, mapping stopped");
        }

        // ---- sequencer
        const bool touched = s_start_request.exchange(false);
        if ((ph == bench_phase::waiting || ph == bench_phase::done) && touched) {
            if (!lidar_rpm_ok()) {
                char a[16];
                char line[64];
                fmt_tenths(a, sizeof(a), static_cast<int32_t>(s_lidar_rpm_x10.load()));
                std::snprintf(line, sizeof(line), "LIDAR rpm %s not in band yet: touch again", a);
                (void)s_ch_ctrl.push_text(now_us, line);
            } else {
                // The map frame = the robot now: pose to 0 (heading too: offset = -IMU yaw), old poses gone.
                s_est.init(core::pose{}, geometry::wheel_track_m, -imu.yaw_rad, 0.0f);
                s_hist.clear();
                s_driving.store(false);
                prev_yaw_rad = 0.0f;
                ++run;
                run_start_us = now_us;
                enter(bench_phase::rest, now_us);
                motors_on(true);
                char line[48];
                std::snprintf(line, sizeof(line), "START run %" PRIu32 ": hands off, maps in 2 s", run);
                (void)s_ch_ctrl.push_text(now_us, line);
            }
        } else if (ph == bench_phase::rest && in_phase_us >= k_first_rest_us) {
            enter(bench_phase::stand, now_us);
            s_map_epoch.fetch_add(1u);
            s_mapping.store(true);
            (void)s_ch_ctrl.push_text(now_us, "mapping: 3 s standing, then a look-around");
        } else if (ph == bench_phase::stand && in_phase_us >= k_stand_us) {
            turned_rad = 0.0f;
            s_prim.start_turn_by(pose, k_spin_rad, k_turn_radps, now_us, k_spin_timeout_us);
            s_pi_left.reset();
            s_pi_right.reset();
            enter(bench_phase::spin, now_us);
            (void)s_ch_ctrl.push_text(now_us, "spin: 360 deg look-around");
        }

        // ---- paths from PLAN
        const plan_msg* pm = nullptr;
        (void)s_plans.acquire_read(pm);
        const bool new_plan = pm != nullptr && pm->seq != 0u && pm->seq != last_plan_seq;
        if (new_plan) last_plan_seq = pm->seq;
        auto take_path = [&]() -> size_t {
            const size_t n = (pm->n <= tuning::max_path_points) ? pm->n : tuning::max_path_points;
            std::memcpy(s_path_x, pm->x_m, n * sizeof(float));
            std::memcpy(s_path_y, pm->y_m, n * sizeof(float));
            return n;
        };
        if (ph == bench_phase::plan) {
            if (new_plan && pm->ok) {
                const size_t n = take_path();
                s_prim.start_follow_path(s_path_x, s_path_y, n, k_drive_mps, now_us, k_path_timeout_us);
                s_pi_left.reset();
                s_pi_right.reset();
                max_cross_m = 0.0f;
                min_clear_m = 1.0f;
                replans = 0u;
                s_driving.store(true);
                enter(bench_phase::drive, now_us);
                (void)s_ch_ctrl.push_text(now_us, "drive: to the goal (0.95, -0.15)");
            } else if (new_plan) {
                halt(now_us, "no path: stopped (PLAN says why)");
            } else if (in_phase_us >= k_plan_wait_us) {
                halt(now_us, "no plan within 3 s: stopped");
            }
        } else if (ph == bench_phase::drive && new_plan) {
            if (pm->ok) {
                const size_t n = take_path();
                s_prim.update_path(s_path_x, s_path_y, n);
                ++replans;
            } else {
                halt(now_us, "replan failed: stopped (PLAN says why)");
            }
        }

        // ---- primitive -> wheel targets -> wheel loops (drive and spin only)
        perabot::control::primitive_output po{};
        const bool moving_phase = (ph == bench_phase::drive || ph == bench_phase::spin);
        if (moving_phase) {
            po = s_prim.step(pose, dt_s, now_us);
            if (ph == bench_phase::drive) {
                max_cross_m = std::fmax(max_cross_m, std::fabs(s_prim.path_track().cross_track_m));
                min_clear_m = std::fmin(min_clear_m, true_clearance_m(pose.x_m, pose.y_m));
            }
        }
        const bool running = moving_phase && po.status == perabot::control::primitive_status::running;
        const float tgt_l = running ? po.target.left_speed_mps : 0.0f;
        const float tgt_r = running ? po.target.right_speed_mps : 0.0f;
        const float pos_l_m = static_cast<float>(ws.left_count) * k_m_per_count_l;
        const float pos_r_m = static_cast<float>(ws.right_count) * k_m_per_count_r;
        float volts_l = 0.0f;
        float volts_r = 0.0f;
        if (running) {
            volts_l = s_pi_left.step(tgt_l, ws.left_speed_mps, pos_l_m, dt_s);
            volts_r = s_pi_right.step(tgt_r, ws.right_speed_mps, pos_r_m, dt_s);
        } else {
            s_pi_left.reset();
            s_pi_right.reset();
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

        // ---- a step finished: summary, then the next one
        if (moving_phase && !running && ph != bench_phase::halted) {
            const char* st = (po.status == perabot::control::primitive_status::completed) ? "ok" : "TIMEOUT";
            char a[32];
            char b[32];
            char c[32];
            char line[160];  // real lines are < 47 chars (push_text keeps 47)
            if (ph == bench_phase::drive) {
                // End error vs the goal (+ = past it / left of it, map frame = start frame), worst cross-track.
                s_driving.store(false);
                fmt_tenths(a, sizeof(a), static_cast<int32_t>(std::lround((pose.x_m - k_goal_x_m) * 1e4f)));
                fmt_tenths(b, sizeof(b), static_cast<int32_t>(std::lround((pose.y_m - k_goal_y_m) * 1e4f)));
                fmt_tenths(c, sizeof(c), static_cast<int32_t>(std::lround(max_cross_m * 1e4f)));
                std::snprintf(line, sizeof(line), "goal end %s %s mm, cross %s %s", a, b, c, st);
                (void)s_ch_ctrl.push_text(now_us, line);
                std::snprintf(line, sizeof(line), "replans %" PRIu32 ", closest true cube %d mm", replans,
                              static_cast<int>(std::lround(min_clear_m * 1000.0f)));
                (void)s_ch_ctrl.push_text(now_us, line);
                enter(bench_phase::settle, now_us);
            } else {
                fmt_tenths(a, sizeof(a), static_cast<int32_t>(std::lround(turned_rad * core::k_rad_to_deg * 10.0f)));
                std::snprintf(line, sizeof(line), "spin %s deg %s, planning", a, st);
                (void)s_ch_ctrl.push_text(now_us, line);
                s_plan_request.fetch_add(1u);
                enter(bench_phase::plan, now_us);
            }
        } else if (ph == bench_phase::settle && in_phase_us >= k_settle_us) {
            s_mapping.store(false);
            motors_on(false);
            enter(bench_phase::done, now_us);
            (void)s_ch_ctrl.push_text(now_us, "DONE: python3 tools/map_view.py --cubes");
        }

        // ---- the robot's track for map_view / path_check (path.csv), every tick of a run
        if (ph == bench_phase::rest || ph == bench_phase::stand || ph == bench_phase::drive ||
            ph == bench_phase::spin || ph == bench_phase::plan || ph == bench_phase::settle) {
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

        // ---- live view in the dashboard / telem_rx.py (100 Hz)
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
    bool have_map = false;
    uint8_t sector_seq = 0u;
    uint64_t last_snap_us = 0ull;
    uint64_t last_plan_snap_us = 0ull;
    uint16_t snap_row = k_rows;    // == rows: no snapshot being sent
    const uint64_t hold_us = static_cast<uint64_t>(
        (tuning::lidar_point_time_offset_us > 0) ? tuning::lidar_point_time_offset_us : 0) + k_pose_margin_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_percept_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        const bool mapping = s_mapping.load();

        // A new run: a new map (map frame = the robot at the touch; CTRL reset the pose and the history).
        const uint32_t e = s_map_epoch.load();
        if (mapping && e != epoch) {
            epoch = e;
            perception::map_builder_params p{};
            have_map = s_map.init(k_origin_x_m, k_origin_y_m, k_cell_m, k_cols, k_rows, false, p);
            q_len = 0u;
            q_dropped = 0u;
            last_snap_us = now_us;
            if (!have_map) (void)s_ch_percept.push_text(now_us, "map init FAILED");
        }

        // New sector -> queue (copied: the triple buffer slot is reused).
        const core::lidar_sector* sec = nullptr;
        (void)s_sectors.acquire_read(sec);
        if (sec != nullptr && sec->point_count > 0u && sec->end_time_us != last_end_us) {
            last_end_us = sec->end_time_us;
            if (mapping && have_map) {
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

        // Snapshots: every second while mapping, and a last one when mapping stops; rows spread over ticks.
        const bool stopped = was_mapping && !mapping;
        if (have_map && ((mapping && now_us - last_snap_us >= k_snapshot_period_us) || stopped)) {
            last_snap_us = now_us;
            s_map.grid().snapshot(s_snap, now_us);
            snap_row = 0u;
        }
        if (have_map && ((mapping && now_us - last_plan_snap_us >= k_plan_snap_period_us) || stopped)) {
            last_plan_snap_us = now_us;
            s_map.grid().snapshot(s_snaps->acquire_write(), now_us);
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
            for (uint8_t r = 0u; r < k_rows; ++r) {
                for (uint8_t c = 0u; c < k_cols; ++c) {
                    if (s_map.grid().state(c, r) == perception::cell_state::cell_occupied) ++occ;
                }
            }
            char line[96];
            std::snprintf(line, sizeof(line), "map: %" PRIu32 " occ, %" PRIu32 " sectors, %" PRIu32 " pts",
                          occ, st.sectors, st.points_used);
            (void)s_ch_percept.push_text(now_us, line);
            std::snprintf(line, sizeof(line), "skipped: no pose %" PRIu32 " turn %" PRIu32 " q drop %" PRIu32,
                          st.points_no_pose, st.points_turning, q_dropped);
            (void)s_ch_percept.push_text(now_us, line);
        }
        was_mapping = mapping;

        win.record(period_us, k_percept_period_ms * 1000ull, k_percept_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) win.publish(now_us, s_ch_percept);
    }
}

// ---------------------------------------------------------------- PLAN (core 0, the arch's MISSION slot)
namespace planning = perabot::planning;

// The tracker turns on the spot first when its path leaves more than this off the nose (path_follower.cpp).
constexpr float k_in_place_enter_rad = 0.7854f;

core::map_snapshot* s_comp_p = nullptr;         // PLAN only: the snapshot with completed cubes (PSRAM)
core::map_snapshot* s_inf_p = nullptr;          // PLAN only: inflated (PSRAM)
planning::astar_result s_astar;                 // PLAN only
float s_in_x[tuning::max_path_points + 2u];     // PLAN only: robot + A* cells + goal
float s_in_y[tuning::max_path_points + 2u];
plan_msg s_plan;                                // PLAN only: the path it last sent (for the replan check)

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

// The 7a pipeline from the robot's pose to the goal; fills s_plan.n / x / y. false + why when there is no safe path.
bool make_plan(const core::map_snapshot& snap, const core::pose& from, char* why, size_t why_n, float& worst_turn_m) {
    core::map_snapshot& s_comp = *s_comp_p;
    core::map_snapshot& s_inf = *s_inf_p;
    worst_turn_m = 1.0f;
    (void)perception::complete_cubes(snap, s_comp);
    perception::inflate_occupancy(s_comp, s_inf);
    float sx = 0.0f;
    float sy = 0.0f;
    if (!planning::escape_start(s_inf, from.x_m, from.y_m, k_escape_max_m, sx, sy)) {
        std::snprintf(why, why_n, "boxed in");
        return false;
    }
    s_astar = planning::plan_astar_bounded(s_inf, sx, sy, k_goal_x_m, k_goal_y_m, k_astar_budget);
    if (!s_astar.found) {
        std::snprintf(why, why_n, "%s", s_astar.exhausted_budget ? "A* budget" : "no path");
        return false;
    }
    // A* joins cell centres: start at the robot itself and end on the goal itself (run 2: 13 mm off at both ends).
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
    s_in_x[m] = k_goal_x_m;  // the last A* cell is the goal's cell (free, A* checked it)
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
    // and at every sharp corner (the tracker stops there).
    const float h0 = std::atan2(s_plan.y_m[1] - s_plan.y_m[0], s_plan.x_m[1] - s_plan.x_m[0]);
    if (std::fabs(core::wrap_angle_rad(h0 - from.angle_rad)) > k_in_place_enter_rad) {
        worst_turn_m = std::fmin(worst_turn_m, planning::obstacle_clearance_m(s_comp, from.x_m, from.y_m, 0.3f));
    }
    for (uint16_t i = 1u; i + 1u < s_plan.n; ++i) {
        const float h1 = std::atan2(s_plan.y_m[i] - s_plan.y_m[i - 1u], s_plan.x_m[i] - s_plan.x_m[i - 1u]);
        const float h2 = std::atan2(s_plan.y_m[i + 1u] - s_plan.y_m[i], s_plan.x_m[i + 1u] - s_plan.x_m[i]);
        if (std::fabs(core::wrap_angle_rad(h2 - h1)) > tuning::path_sharp_corner_rad) {
            worst_turn_m = std::fmin(worst_turn_m, planning::obstacle_clearance_m(s_comp, s_plan.x_m[i], s_plan.y_m[i], 0.3f));
        }
    }
    if (worst_turn_m < geometry::max_safe_turn_in_place_radius_m) {
        std::snprintf(why, why_n, "turn %d mm from a cube", static_cast<int>(std::lround(worst_turn_m * 1000.0f)));
        return false;
    }
    return true;
}

void plan_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t answered = 0u;
    bool pending = false;
    uint64_t pending_after_us = 0ull;
    uint64_t last_snap_us = 0ull;
    uint64_t last_replan_us = 0ull;
    uint16_t progress = 0u;
    uint32_t seq = 0u;
    s_plan = plan_msg{};
    core::map_snapshot& s_comp = *s_comp_p;
    core::map_snapshot& s_inf = *s_inf_p;

    auto publish = [&](uint64_t now_us, bool ok, const char* what, const char* why, float worst_turn_m) {
        s_plan.ok = ok;
        s_plan.seq = ++seq;
        if (!ok) s_plan.n = 0u;
        s_plans.acquire_write() = s_plan;
        s_plans.publish();
        char line[64];
        if (ok) {
            std::snprintf(line, sizeof(line), "%s %" PRIu32 ": %u pts, turns >= %d mm", what, seq, s_plan.n,
                          static_cast<int>(std::lround(worst_turn_m * 1000.0f)));
            send_plan(now_us, s_plan);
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

        const uint32_t req = s_plan_request.load();
        if (req != answered) {  // plan on the first snapshot taken after the request
            answered = req;
            pending = true;
            pending_after_us = now_us;
        }
        const core::map_snapshot* snap = nullptr;
        (void)s_snaps->acquire_read(snap);
        const bool fresh = snap != nullptr && snap->timestamp_us != 0ull && snap->timestamp_us != last_snap_us;
        core::pose pose{};
        if (fresh && s_hist.newest(pose)) {
            last_snap_us = snap->timestamp_us;
            char why[40] = "";
            float worst = 1.0f;
            if (pending && snap->timestamp_us > pending_after_us) {
                pending = false;
                progress = 0u;
                const bool ok = make_plan(*snap, pose, why, sizeof(why), worst);
                publish(now_us, ok, "plan", why, worst);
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
                (void)perception::complete_cubes(*snap, s_comp);
                perception::inflate_occupancy(s_comp, s_inf);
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
void sensor_io_task(void*) {
    uint32_t last_req_id = 0u;
    bool stby_applied = false;
    uint64_t prev_us = s_clock.now_us();
    uint64_t last_btn_us = 0ull;
    uint8_t last_buttons = 0xFFu;
    loop_window win{};
    win.window_start_us = prev_us;
    (void)s_expander.set_stby(false);  // motors off until a run starts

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

        // Touch button 2 (B7) at 50 Hz: a press (released -> touched edge) starts the sequence.
        if (now_us - last_btn_us >= timing::btn_poll_period_us) {
            last_btn_us = now_us;
            uint8_t gpiob = 0u;
            if (s_i2c.read_reg(pins::mcp23017_addr, k_mcp_gpiob_reg, &gpiob, 1u)) {
                const uint8_t raw = gpiob & (pins::mcp_btn_task1_bit | pins::mcp_btn_task2_bit);
                const uint8_t touched = pins::mcp_btn_active_high ? raw : static_cast<uint8_t>(~raw & (pins::mcp_btn_task1_bit | pins::mcp_btn_task2_bit));
                if (raw != last_buttons) {
                    const bool was_touched = pins::mcp_btn_active_high ? (last_buttons & pins::mcp_btn_task2_bit) != 0u
                                                                       : (last_buttons & pins::mcp_btn_task2_bit) == 0u;
                    if (last_buttons != 0xFFu && !was_touched && (touched & pins::mcp_btn_task2_bit) != 0u) {
                        s_start_request.store(true);
                        (void)s_ch_io.push_text(now_us, "touch button 2 pressed");
                    }
                }
                last_buttons = raw;
            }
        }

        s_expander.step(now_us);

        win.record(period_us, k_io_wait_ms * 1000ull, k_io_late_us, s_clock.now_us() - now_us, true);
        if (win.due(now_us)) {
            push_health(s_ch_io, now_us, s_expander.health());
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

void telem_task(void*) {
    core::telem_frame_builder frame;
    uint32_t frame_seq = 0u;
    TickType_t wake = xTaskGetTickCount();
    uint64_t last_link_print_us = 0ull;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(static_cast<uint32_t>(timing::telem_frame_period_us / 1000ull)));
        const uint64_t now_us = s_clock.now_us();

        s_link.poll(now_us);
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

    const bool motors_ok = pwm_ok && s_motors.init(&s_pwm_left, &s_pwm_right, &s_dir_req, &s_dir_applied);
    const bool enc_ok = pcnt_ok && s_encoders.init(&s_pcnt_left, &s_pcnt_right, nullptr);
    if (motors_ok) {
        s_motors.set_rail_voltage(tuning::motor_rail_volts);
        s_motors.set_slew_limit(k_no_slew_duty_per_s);  // wheel_pi output goes straight to the motor
        s_motors.set_deadband(0.0f, 0.0f);              // stiction is in wheel_pi's ks feedforward
        s_motors.set_reverse_threshold(tuning::motor_reverse_volts);
    }

    ESP_LOGI(k_tag, "init: abort=%d i2c=%d expander=%d pwm=%d pcnt=%d motors=%d encoders=%d", abort_ok, i2c_ok,
             exp_ok, pwm_ok, pcnt_ok, motors_ok, enc_ok);
    return abort_ok && exp_ok && motors_ok && enc_ok;
}

}  // namespace

extern "C" void app_main(void) {
    s_dir_req.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_dir_applied.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_imu_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);

    vTaskDelay(pdMS_TO_TICKS(300));
    void* snaps_mem = heap_caps_malloc(sizeof(core::triple_buffer<core::map_snapshot>), MALLOC_CAP_SPIRAM);
    s_comp_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    s_inf_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    if (snaps_mem == nullptr || s_comp_p == nullptr || s_inf_p == nullptr) {
        ESP_LOGE(k_tag, "PSRAM map buffers: allocation FAILED (is PSRAM up?). Nothing will run.");
        return;
    }
    s_snaps = new (snaps_mem) core::triple_buffer<core::map_snapshot>();
    if (!init_hardware()) {
        s_motors.safe();
        s_expander.safe();
        ESP_LOGE(k_tag, "init failed: nothing will move. Check wiring and the line above.");
        return;
    }

    s_link_ok = s_link.init(k_ssid, k_password, tuning::telem_udp_port);
    if (s_link_ok) {
        ESP_LOGI(k_tag, "DEBUG build: WiFi telemetry on. Start the dashboard (./run.sh --no-fake).");
    } else {
#if defined(CONFIG_PERABOT_TELEM_WIFI)
        ESP_LOGE(k_tag, "WiFi init failed (empty SSID in sdkconfig.wifi?). UART summaries only.");
#else
        ESP_LOGE(k_tag, "competition build: radio not built in. This bench needs WiFi: use tools/debug.sh.");
#endif
    }
    ESP_LOGI(k_tag, "plan on the live map: touch B7: 2 s rest, 3 s standing map, 360 deg look-around, plan, drive to "
                    "(%.2f, %.2f) at %.2f m/s.",
             static_cast<double>(k_goal_x_m), static_cast<double>(k_goal_y_m), static_cast<double>(k_drive_mps));

    // SENSOR_IO first: STBY low before anything else runs, and its handle exists before CTRL can notify it.
    (void)xTaskCreatePinnedToCore(sensor_io_task, "SENSOR_IO", timing::stack_bytes_sensor_io, nullptr,
                                  timing::prio_sensor_io, &s_sensor_io_handle, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(imu_task, "IMU", timing::stack_bytes_imu, nullptr, timing::prio_imu, nullptr,
                                  timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(lidar_task, "LIDAR", timing::stack_bytes_lidar, nullptr, timing::prio_lidar,
                                  nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(percept_task, "PERCEPT", timing::stack_bytes_percept, nullptr,
                                  timing::prio_percept, nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(plan_task, "PLAN", timing::stack_bytes_mission, nullptr, timing::prio_mission,
                                  nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(telem_task, "TELEM", timing::stack_bytes_telem, nullptr, timing::prio_telem,
                                  nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(ctrl_task, "CTRL", timing::stack_bytes_ctrl, nullptr, timing::prio_ctrl, nullptr,
                                  timing::core_ctrl);
}
