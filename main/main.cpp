// L2 step 6b-4: moving map. The 6b-3 map (LiDAR -> map_builder with the shared pose_history) while the robot drives
// a path through the cubes (the 5b chain: pose_estimator -> follow_path -> wheel_pi -> motors) and then spins once,
// so every cube is seen from many angles, including face-on (black cubes only echo near face-on, 6b-3).
// ROBOT ON THE FLOOR on the tape cross, facing along the tape line; the 6b-3 cube layout (centres, map frame):
//   (0.40, 0.00) (0.65, 0.35) (0.70, -0.30) (1.00, 0.10) (0.30, -0.35). ABORT (GPIO0) stops everything.
//
// Sequence (one touch of B7; touch again after DONE to repeat from the same start spot):
//   rest   2 s hands off. At the touch the pose is reset: map frame = the robot at the touch (x ahead, y left)
//   stand  3 s mapping standing still (the 6b-3 view, for comparison)
//   drive  path (0,0) -> (0.15,0) -> (0.30,0.18) -> (0.78,0.18) at 0.20 m/s: left of cube 1, between cubes 1 and 2
//          (5-6 cm clear of the 14 cm tyres), corners are stop + turn on the spot (sweep 10.5 cm, >= 13.9 cm clear)
//   spin   360 deg CCW on the spot at (0.78, 0.18), nearest cube corner 14.4 cm
//   settle 2 s still, then the last map snapshot
// Turns run at 0.8 rad/s (peaks 0.9 with the heading correction in the sim): below tuning::map_max_turn_rate_radps
// (1 rad/s), so the map keeps building while turning. Host sim: path ends 3 mm off, closest robot centre to a cube
// 119 mm driving (tyres need 70) and 137 mm pivoting (needs 105).
// Check: python3 tools/map_view.py --cubes "0.40,0.00; 0.65,0.35; 0.70,-0.30; 1.00,0.10; 0.30,-0.35"
//
// CTRL (core 1, 5 ms): encoders, IMU -> pose_estimator -> shared pose_history (read by PERCEPT) -> primitives ->
//   wheel_pi x2 -> motor_driver; a path record (type 12) per tick while it runs.
// LIDAR (core 0, 5 ms): lidar_driver with geometry.h's angle calibration -> sectors (triple buffer).
// PERCEPT (core 0, 5 ms): each sector waits until the pose 18 ms after its points exists, map_builder.add_sector;
//   map rows (type 13) and the points it used (type 14, tag 0, map frame).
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

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "clock.h"
#include "encoders.h"
#include "expander.h"
#include "geometry.h"
#include "imu.h"
#include "i2c.h"
#include "lidar.h"
#include "mailbox.h"
#include "map_builder.h"
#include "motors.h"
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

constexpr const char* k_tag = "l2_moving_map";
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
constexpr uint64_t k_settle_us = 2000000ull;      // still after the spin, then the last snapshot
constexpr float k_drive_mps = 0.20f;
constexpr float k_turn_radps = 0.8f;              // corners and spin; + heading correction peaks 0.9 (sim) < 1.0 map gate
static_assert(k_turn_radps < tuning::map_max_turn_rate_radps, "turns would stop the mapping");
constexpr float k_spin_rad = 2.0f * core::k_pi;
constexpr uint64_t k_path_timeout_us = 30000000ull;
constexpr uint64_t k_spin_timeout_us = 20000000ull;  // 7 s of profile + margin

// Path in the map frame (x ahead, y left), metres; cut into 2.5 cm points like A* hands over.
constexpr float k_path_x[] = {0.0f, 0.15f, 0.30f, 0.78f};
constexpr float k_path_y[] = {0.0f, 0.0f, 0.18f, 0.18f};
constexpr uint8_t k_path_n = 4u;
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
constexpr uint64_t k_snapshot_period_us = 1000000ull;
constexpr uint16_t k_rows_per_tick = 8u;          // map rows sent per PERCEPT tick (spreads a snapshot over 30 ms)
constexpr size_t k_sector_queue = 4u;
constexpr float k_no_slew_duty_per_s = 1000.0f;   // wheel_pi owns the voltage; no extra filter in the driver

enum class bench_phase : uint8_t { waiting = 0, rest = 1, stand = 2, drive = 3, spin = 4, settle = 5, done = 6, halted = 7 };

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

// The path in the map frame (the pose is reset to 0 at the touch), straight segments cut into k_point_step_m points.
float s_path_x[tuning::max_path_points];
float s_path_y[tuning::max_path_points];

size_t build_path() {
    size_t n = 0u;
    for (uint8_t i = 0u; i < k_path_n; ++i) {
        const uint32_t parts =
            (i == 0u) ? 1u
                      : static_cast<uint32_t>(std::ceil(std::hypot(k_path_x[i] - k_path_x[i - 1u],
                                                                   k_path_y[i] - k_path_y[i - 1u]) /
                                                        (k_point_step_m * 1.0001f)));
        for (uint32_t k = 1u; k <= parts && n < tuning::max_path_points; ++k) {
            const float f = static_cast<float>(k) / static_cast<float>(parts);
            s_path_x[n] = (i == 0u) ? k_path_x[0] : k_path_x[i - 1u] + f * (k_path_x[i] - k_path_x[i - 1u]);
            s_path_y[n] = (i == 0u) ? k_path_y[0] : k_path_y[i - 1u] + f * (k_path_y[i] - k_path_y[i - 1u]);
            ++n;
        }
    }
    return n;
}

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
std::atomic<bool> s_stby_want{false};
std::atomic<bool> s_start_request{false};
std::atomic<bool> s_mapping{false};          // CTRL -> PERCEPT: add sectors to the map
std::atomic<uint32_t> s_map_epoch{0u};       // CTRL -> PERCEPT: a new run, start a new map
std::atomic<uint32_t> s_lidar_rpm_x10{0u};   // LIDAR -> CTRL: start only with the motor in its band
TaskHandle_t s_sensor_io_handle = nullptr;

core::telem_channel s_ch_ctrl{core::task_id::task_ctrl};
core::telem_channel s_ch_io{core::task_id::task_sensor_io};
core::telem_channel s_ch_imu{core::task_id::task_imu};
core::telem_channel s_ch_lidar{core::task_id::task_lidar};
core::telem_channel s_ch_percept{core::task_id::task_percept};
core::telem_channel s_ch_telem{core::task_id::task_telem};
core::telem_channel* const s_channels[] = {&s_ch_ctrl, &s_ch_io, &s_ch_imu, &s_ch_lidar, &s_ch_percept, &s_ch_telem};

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
            (void)s_ch_ctrl.push_text(now_us, "mapping: 3 s standing, then the path");
        } else if (ph == bench_phase::stand && in_phase_us >= k_stand_us) {
            const size_t n = build_path();
            s_prim.start_follow_path(s_path_x, s_path_y, n, k_drive_mps, now_us, k_path_timeout_us);
            s_pi_left.reset();
            s_pi_right.reset();
            max_cross_m = 0.0f;
            enter(bench_phase::drive, now_us);
            (void)s_ch_ctrl.push_text(now_us, "drive: path to (0.78, 0.18)");
        }

        // ---- primitive -> wheel targets -> wheel loops (drive and spin only)
        perabot::control::primitive_output po{};
        const bool moving_phase = (ph == bench_phase::drive || ph == bench_phase::spin);
        if (moving_phase) {
            po = s_prim.step(pose, dt_s, now_us);
            if (ph == bench_phase::drive) {
                max_cross_m = std::fmax(max_cross_m, std::fabs(s_prim.path_track().cross_track_m));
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
                fmt_tenths(a, sizeof(a), static_cast<int32_t>(std::lround((pose.x_m - k_path_x[k_path_n - 1u]) * 1e4f)));
                fmt_tenths(b, sizeof(b), static_cast<int32_t>(std::lround((pose.y_m - k_path_y[k_path_n - 1u]) * 1e4f)));
                fmt_tenths(c, sizeof(c), static_cast<int32_t>(std::lround(max_cross_m * 1e4f)));
                std::snprintf(line, sizeof(line), "path end %s %s mm, cross max %s %s", a, b, c, st);
                (void)s_ch_ctrl.push_text(now_us, line);
                turned_rad = 0.0f;
                s_prim.start_turn_by(pose, k_spin_rad, k_turn_radps, now_us, k_spin_timeout_us);
                s_pi_left.reset();
                s_pi_right.reset();
                enter(bench_phase::spin, now_us);
                (void)s_ch_ctrl.push_text(now_us, "spin: 360 deg CCW");
            } else {
                fmt_tenths(a, sizeof(a), static_cast<int32_t>(std::lround(turned_rad * core::k_rad_to_deg * 10.0f)));
                std::snprintf(line, sizeof(line), "spin %s deg %s, settle 2 s", a, st);
                (void)s_ch_ctrl.push_text(now_us, line);
                enter(bench_phase::settle, now_us);
            }
        } else if (ph == bench_phase::settle && in_phase_us >= k_settle_us) {
            s_mapping.store(false);
            motors_on(false);
            enter(bench_phase::done, now_us);
            (void)s_ch_ctrl.push_text(now_us, "DONE: python3 tools/map_view.py --cubes");
        }

        // ---- the robot's track for map_view / path_check (path.csv), every tick of a run
        if (ph == bench_phase::rest || ph == bench_phase::stand || ph == bench_phase::drive ||
            ph == bench_phase::spin || ph == bench_phase::settle) {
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
    ESP_LOGI(k_tag, "moving map: touch B7: 2 s rest, 3 s standing map, path at %.2f m/s, 360 deg spin at %.1f rad/s.",
             static_cast<double>(k_drive_mps), static_cast<double>(k_turn_radps));

    // SENSOR_IO first: STBY low before anything else runs, and its handle exists before CTRL can notify it.
    (void)xTaskCreatePinnedToCore(sensor_io_task, "SENSOR_IO", timing::stack_bytes_sensor_io, nullptr,
                                  timing::prio_sensor_io, &s_sensor_io_handle, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(imu_task, "IMU", timing::stack_bytes_imu, nullptr, timing::prio_imu, nullptr,
                                  timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(lidar_task, "LIDAR", timing::stack_bytes_lidar, nullptr, timing::prio_lidar,
                                  nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(percept_task, "PERCEPT", timing::stack_bytes_percept, nullptr,
                                  timing::prio_percept, nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(telem_task, "TELEM", timing::stack_bytes_telem, nullptr, timing::prio_telem,
                                  nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(ctrl_task, "CTRL", timing::stack_bytes_ctrl, nullptr, timing::prio_ctrl, nullptr,
                                  timing::core_ctrl);
}
