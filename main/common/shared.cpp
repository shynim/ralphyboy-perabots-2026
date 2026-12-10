// Definitions of the objects declared in app.h (shared between tasks) and the small helpers.
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "app.h"

namespace perabot::app {

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE s_sonar_mux = portMUX_INITIALIZER_UNLOCKED;
void crit_enter(void* ctx) { portENTER_CRITICAL(static_cast<portMUX_TYPE*>(ctx)); }
void crit_exit(void* ctx) { portEXIT_CRITICAL(static_cast<portMUX_TYPE*>(ctx)); }

hal::EspSystemClock s_clock;
hal::EspUdpLink s_link;
bool s_link_ok = false;
hal::EspOtaServer s_ota;
std::atomic<bool> s_ota_allow{true};

perabot::estimation::pose_history s_hist;

core::mailbox<core::dir_request> s_dir_req;
core::mailbox<core::dir_applied> s_dir_applied;
core::mailbox<core::imu_sample> s_imu_mbox;
core::mailbox<loc_result> s_loc_mbox;
core::mailbox<maze_lock_msg> s_maze_lock_mbox;
core::mailbox<core::colour_sample> s_colour_mbox;
core::mailbox<perception::colour_refs> s_colour_refs_mbox;
core::triple_buffer<maze_view> s_maze_views;
core::triple_buffer<maze_ask> s_maze_asks;
core::triple_buffer<maze_answer> s_maze_answers;
core::mailbox<exit_msg> s_exit_mbox;
core::mailbox<escape_msg> s_escape_mbox;
core::mailbox<nogo_msg> s_nogo_mbox;
core::triple_buffer<core::lidar_sector> s_sectors;
core::spsc_ring<sonar_ping, 16> s_sonar_ring;
core::triple_buffer<core::map_snapshot>* s_snaps = nullptr;
core::triple_buffer<plan_msg>* s_plans = nullptr;
float* s_loc_x = nullptr;
float* s_loc_y = nullptr;
std::atomic<uint32_t> s_loc_n{0u};
float s_loc_sonar_m[k_sonars][k_sonar_keep];
uint8_t s_loc_sonar_echoes[k_sonars];
uint8_t s_loc_sonar_pings[k_sonars];

std::atomic<bool> s_stby_want{false};
std::atomic<uint32_t> s_btn1_taps{0u};
std::atomic<uint32_t> s_btn2_taps{0u};
std::atomic<uint32_t> s_btn1_holds{0u};
std::atomic<uint32_t> s_btn2_holds{0u};
std::atomic<bool> s_lidar_on{false};
std::atomic<bool> s_sonar_on{false};
std::atomic<uint32_t> s_led_event{0u};
std::atomic<uint32_t> s_led_px[pins::rgb_chain_count]{};
std::atomic<uint32_t> s_colour_trace_req{0u};
std::atomic<uint32_t> s_colour_read_req{0u};
std::atomic<uint32_t> s_colour_save_req{0u};
std::atomic<uint32_t> s_calib_led{0u};
std::atomic<uint8_t> s_calib_sel{0u};
std::atomic<uint8_t> s_line_mode{0u};
core::mailbox<core::line_sample> s_line_mbox;
core::mailbox<perception::line_calib> s_line_cal_mbox;
std::atomic<uint32_t> s_line_save_req{0u};
core::mailbox<arm_positions> s_arm_mbox;
core::mailbox<drive_cal> s_drive_cal_mbox;
std::atomic<uint32_t> s_drive_bench_req{0u};
std::atomic<uint32_t> s_drive_bench_next{0u};
std::atomic<uint32_t> s_drive_bench_abort{0u};
std::atomic<uint8_t> s_drive_bench_kind{0u};
std::atomic<bool> s_pc_alive{false};
std::atomic<uint32_t> s_arm_save_req{0u};
std::atomic<bool> s_maze_on{false};
std::atomic<uint32_t> s_maze_lock_req{0u};
std::atomic<uint32_t> s_maze_applied{0u};
std::atomic<uint32_t> s_maze_report_req{0u};
std::atomic<uint64_t> s_maze_path_cells{0u};
std::atomic<uint64_t> s_maze_read_cells{0u};
std::atomic<uint64_t> s_maze_blue_cells{0u};
std::atomic<uint64_t> s_maze_green_cells{0u};
core::maze_clues s_clues{};
std::atomic<uint32_t> s_clues_save_req{0u};
std::atomic<bool> s_tasks_ok{true};
std::atomic<bool> s_collect{false};
std::atomic<uint32_t> s_loc_request{0u};
std::atomic<bool> s_loc_last_try{false};
std::atomic<uint32_t> s_escape_request{0u};
std::atomic<uint32_t> s_escape_back_mm{0u};
std::atomic<bool> s_mapping{false};
std::atomic<uint32_t> s_map_epoch{0u};
std::atomic<uint32_t> s_plan_request{0u};
std::atomic<uint32_t> s_look_request{0u};
std::atomic<uint32_t> s_look_answer{0u};
std::atomic<bool> s_driving{false};
std::atomic<uint8_t> s_phase{0u};
std::atomic<uint32_t> s_lidar_rpm_x10{0u};
std::atomic<uint32_t> s_sonar_mm[k_sonars];
std::atomic<uint32_t> s_sonar_ms[k_sonars];
std::atomic<uint8_t> s_sonar_streak[k_sonars];
TaskHandle_t s_sensor_io_handle = nullptr;

core::telem_channel s_ch_ctrl{core::task_id::task_ctrl};
core::telem_channel s_ch_io{core::task_id::task_sensor_io};
core::telem_channel s_ch_imu{core::task_id::task_imu};
core::telem_channel s_ch_lidar{core::task_id::task_lidar};
core::telem_channel s_ch_percept{core::task_id::task_percept};
core::telem_channel s_ch_telem{core::task_id::task_telem};
core::telem_channel s_ch_plan{core::task_id::task_mission};
core::telem_channel* const s_channels[7] = {&s_ch_ctrl, &s_ch_io, &s_ch_imu, &s_ch_lidar,
                                            &s_ch_percept, &s_ch_plan, &s_ch_telem};

TickType_t ticks_at_least_one(uint32_t ms) {
    const TickType_t t = pdMS_TO_TICKS(ms);
    return (t > 0) ? t : 1;
}

void post_led_event(led_event e) {
    const uint32_t old = s_led_event.load();
    s_led_event.store((((old >> 4) + 1u) << 4) | static_cast<uint32_t>(e));
}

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

void fmt_tenths(char* buf, size_t n, int32_t t) {
    std::snprintf(buf, n, "%c%" PRId32 ".%" PRId32, t < 0 ? '-' : '+', std::abs(t) / 10, std::abs(t) % 10);
}

bool lidar_rpm_ok() {
    const float rpm = static_cast<float>(s_lidar_rpm_x10.load()) * 0.1f;
    return rpm >= tuning::lidar_rpm_min_ok && rpm <= tuning::lidar_rpm_max_ok;
}

float sonar_m(uint8_t id, uint32_t now_ms, uint8_t streak, uint32_t max_age_ms) {
    const uint32_t mm = s_sonar_mm[id].load();
    if (mm == 0u || now_ms - s_sonar_ms[id].load() > max_age_ms || s_sonar_streak[id].load() < streak) {
        return NAN;
    }
    return static_cast<float>(mm) * 0.001f;
}

}  // namespace perabot::app
