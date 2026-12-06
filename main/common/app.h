// The Trial 1 bench's shared surface: message types between tasks, the objects more than one task touches (defined
// in shared.cpp / board.cpp), small helpers and the task entry points. Every bench file includes this one header.
// Ownership rule: an object used by one task only lives in that task's file, not here.
#pragma once

#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "app_config.h"
#include "astar.h"
#include "capture.h"
#include "clock.h"
#include "corner_fit.h"
#include "cube_complete.h"
#include "encoders.h"
#include "escape.h"
#include "expander.h"
#include "i2c.h"
#include "imu.h"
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
#include "sonar_placer.h"
#include "spsc_ring.h"
#include "start_exit.h"
#include "telem.h"
#include "triple_buffer.h"
#include "types.h"
#include "uart.h"
#include "udp_link.h"
#include "wall_fix.h"
#include "wheel_pi.h"

namespace perabot::app {

namespace hal = perabot::hal;
namespace drivers = perabot::drivers;
namespace perception = perabot::perception;
namespace planning = perabot::planning;

// CTRL's phase (telemetry `mode` / `mission_state` / path `phase` numbers: tools and the dashboard use them).
enum class bench_phase : uint8_t {
    waiting = 0, rest = 1, localise = 2, locating = 3, map = 4, exit = 5, look = 6, spin = 7, plan = 8, drive = 9,
    door = 10, settle = 11, done = 12, halted = 13, recover = 14, aim = 15, scan = 16,
    calib = 17  // tasks 4 / 5: sensor-trust calibration (button 2 tap = one recording)
};

// One-shot LED animations on index 0 (setup feedback).
enum class led_event : uint8_t { none = 0, task1 = 1, task2 = 2, task3 = 3, confirm = 4, refused = 5, task4 = 6, task5 = 7 };

// ---------------------------------------------------------------- messages between tasks
// A path from PLAN to CTRL (triple buffer: PLAN writes, CTRL reads; seq 0 = nothing yet).
struct plan_msg {
    uint32_t seq;
    bool ok;                 // false: no safe path (CTRL stops)
    uint16_t n;
    float x_m[tuning::max_path_points];
    float y_m[tuning::max_path_points];
};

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

// ---------------------------------------------------------------- shared objects (shared.cpp)
extern portMUX_TYPE s_mux;        // mailbox critical sections
extern portMUX_TYPE s_sonar_mux;  // the START-fix sonar arrays below
void crit_enter(void* ctx);
void crit_exit(void* ctx);

extern hal::EspSystemClock s_clock;
extern hal::EspUdpLink s_link;
extern bool s_link_ok;
extern hal::EspOtaServer s_ota;                // debug builds: uploads over WiFi (tools/ota.py)
extern std::atomic<bool> s_ota_allow;          // CTRL -> OTA: the robot is idle (motors off), uploads allowed
extern std::atomic<uint32_t> s_led_test;       // SENSOR_IO -> TELEM: run the LED self-test again

extern perabot::estimation::pose_history s_hist;  // CTRL writes, PERCEPT / PLAN / SENSOR_IO read (lock-free)

extern core::mailbox<core::dir_request> s_dir_req;
extern core::mailbox<core::dir_applied> s_dir_applied;
extern core::mailbox<core::imu_sample> s_imu_mbox;
extern core::mailbox<loc_result> s_loc_mbox;          // PLAN -> CTRL
extern core::mailbox<exit_msg> s_exit_mbox;           // PLAN -> CTRL
extern core::mailbox<escape_msg> s_escape_mbox;       // PLAN -> CTRL
extern core::mailbox<nogo_msg> s_nogo_mbox;           // CTRL -> PLAN
extern core::triple_buffer<core::lidar_sector> s_sectors;  // LIDAR -> PERCEPT
extern core::spsc_ring<sonar_ping, 16> s_sonar_ring;  // SENSOR_IO -> PERCEPT (mapping)
// Big buffers in PSRAM (allocated once in app_main, before the tasks).
extern core::triple_buffer<core::map_snapshot>* s_snaps;  // PERCEPT -> PLAN
extern core::triple_buffer<plan_msg>* s_plans;            // PLAN -> CTRL
extern float* s_loc_x;                         // PERCEPT writes during the start spin (guess frame); PLAN reads them
extern float* s_loc_y;                         // after, moves them into the trial frame, PERCEPT replays them
extern std::atomic<uint32_t> s_loc_n;
extern float s_loc_cx;                         // PLAN -> PERCEPT: the spin centre in the trial frame (rays' origin)
extern float s_loc_cy;
extern std::atomic<bool> s_loc_fixed;          // PLAN -> PERCEPT: s_loc_x/y are in the trial frame, replay them
// Sonar pings while localising (SENSOR_IO writes under s_sonar_mux, PLAN reads after): echo ranges, and pings.
extern float s_loc_sonar_m[k_sonars][k_sonar_keep];
extern uint8_t s_loc_sonar_echoes[k_sonars];
extern uint8_t s_loc_sonar_pings[k_sonars];

// Flags and request counters (atomics; the writer -> reader is in the comment).
extern std::atomic<bool> s_stby_want;            // CTRL -> SENSOR_IO: motor driver STBY
extern std::atomic<uint32_t> s_btn2_taps;        // SENSOR_IO -> CTRL: button 2 taps (< 0.6 s)
extern std::atomic<uint32_t> s_btn2_holds;       // SENSOR_IO -> CTRL: button 2 holds (>= 1 s)
extern std::atomic<bool> s_lidar_on;             // CTRL -> LIDAR: motor on (off at power-on and when idle)
extern std::atomic<bool> s_sonar_on;             // CTRL -> SENSOR_IO: ping the sonars (off at power-on and when idle)
extern std::atomic<uint8_t> s_calib_tag;         // CTRL -> PERCEPT, TELEM: calibration recording number (0 = none)
extern std::atomic<bool> s_calib_b;              // CTRL -> TELEM: calibration B (spin) mode, for the LED colour
extern std::atomic<uint32_t> s_led_event;        // CTRL -> TELEM: (count << 4) | led_event kind
extern std::atomic<bool> s_tasks_ok;             // app_main -> TELEM: false = a task could not be created
extern std::atomic<bool> s_collect;              // CTRL -> PERCEPT, SENSOR_IO: gather the START fix data
extern std::atomic<uint32_t> s_loc_request;      // CTRL -> PLAN: fit the START corner now
extern std::atomic<bool> s_loc_last_try;         // CTRL -> PLAN: no fix this time = go on from the best guess
extern std::atomic<uint32_t> s_escape_request;   // CTRL -> PLAN: find a way to a spot where a full turn is clear
extern std::atomic<uint32_t> s_escape_back_mm;   // CTRL -> PLAN: how far it may back up (straight along its track)
extern std::atomic<bool> s_mapping;              // CTRL -> PERCEPT: add sectors and sonar echoes to the map
extern std::atomic<uint32_t> s_map_epoch;        // CTRL -> PERCEPT, PLAN: a new run, start a new map
extern std::atomic<uint32_t> s_plan_request;     // CTRL -> PLAN: plan from the robot now, on a newer snapshot
extern std::atomic<uint32_t> s_look_request;     // CTRL -> PLAN: is a spin on the spot clear of the map here?
extern std::atomic<uint32_t> s_look_answer;      // PLAN -> CTRL: request number << 1 | ok
extern std::atomic<bool> s_driving;              // CTRL -> PLAN: following its path, check it and replan
extern std::atomic<uint8_t> s_phase;             // CTRL -> PLAN, TELEM (bench_phase)
extern std::atomic<uint32_t> s_lidar_rpm_x10;    // LIDAR -> CTRL: start only with the motor in its band
extern std::atomic<uint32_t> s_sonar_mm[k_sonars];     // SENSOR_IO -> CTRL: newest echo (0 = none)
extern std::atomic<uint32_t> s_sonar_ms[k_sonars];     // ... and when (ms since boot)
extern std::atomic<uint8_t> s_sonar_streak[k_sonars];  // ... and how many pings in a row agree (sonar_filter)
extern TaskHandle_t s_sensor_io_handle;          // CTRL notifies it (direction requests, STBY)

// One telemetry channel per producer task; TELEM drains s_channels.
extern core::telem_channel s_ch_ctrl;
extern core::telem_channel s_ch_io;
extern core::telem_channel s_ch_imu;
extern core::telem_channel s_ch_lidar;
extern core::telem_channel s_ch_percept;
extern core::telem_channel s_ch_telem;
extern core::telem_channel s_ch_plan;
extern core::telem_channel* const s_channels[7];

// ---------------------------------------------------------------- hardware (board.cpp)
extern hal::EspI2cBus s_i2c;                   // SENSOR_IO only after init
extern drivers::expander_driver s_expander;    // SENSOR_IO only after init
extern drivers::motor_driver s_motors;         // CTRL
extern drivers::encoders_driver s_encoders;    // CTRL
extern drivers::sonar_array_driver s_sonars;   // SENSOR_IO
bool init_hardware();

// ---------------------------------------------------------------- helpers (shared.cpp)
TickType_t ticks_at_least_one(uint32_t ms);
void post_led_event(led_event e);
void push_health(core::telem_channel& ch, uint64_t now_us, const core::health_report& rep);
// "+123.4" from tenths, for the 48-byte summary lines (no %f in them).
void fmt_tenths(char* buf, size_t n, int32_t t);
bool lidar_rpm_ok();
// Newest echo of a sonar in metres if no older than max_age_ms and at least `streak` pings agree, else NAN.
float sonar_m(uint8_t id, uint32_t now_ms, uint8_t streak, uint32_t max_age_ms = k_sonar_fresh_ms);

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

// ---------------------------------------------------------------- PSRAM buffers owned by one task
bool plan_alloc_buffers();     // plan_map.cpp
bool percept_alloc_buffers();  // percept_task.cpp

// ---------------------------------------------------------------- task entry points
void ctrl_task(void*);       // ctrl/ctrl_task.cpp     core 1
void sensor_io_task(void*);  // io/sensor_io_task.cpp  core 0
void imu_task(void*);        // io/imu_task.cpp
void lidar_task(void*);      // io/lidar_task.cpp
void percept_task(void*);    // percept/percept_task.cpp
void plan_task(void*);       // plan/plan_task.cpp
void telem_task(void*);      // telem/telem_task.cpp

}  // namespace perabot::app
