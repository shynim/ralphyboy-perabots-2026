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
#include "colour.h"
#include "tiles.h"
#include "corner_fit.h"
#include "drive_cal.h"
#include "cube_complete.h"
#include "encoders.h"
#include "escape.h"
#include "explorer.h"
#include "expander.h"
#include "i2c.h"
#include "imu.h"
#include "lidar.h"
#include "line.h"
#include "line_events.h"
#include "line_position.h"
#include "mailbox.h"
#include "map_builder.h"
#include "maze_evidence.h"
#include "motors.h"
#include "occupancy.h"
#include "ota.h"
#include "pcnt.h"
#include "pins.h"
#include "pose_estimator.h"
#include "sonar_grow.h"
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
#include "turns.h"
#include "types.h"
#include "uart.h"
#include "udp_link.h"
#include "wall_fix.h"
#include "wall_fit.h"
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
    servo = 17,  // unused since 9 Dec (the arm setup is calibration 3, phase calib)
    calib = 18,  // colour calibration (ctrl_calib.cpp)
    maze = 19,        // task 2: standing (maze lock, waiting for go, deciding the next cell)
    maze_turn = 20,   // task 2: turning on the spot at a cell centre
    maze_drive = 21,  // task 2: driving to the next cell centre
    maze_read = 22,   // task 2: driving into a dead end (colour sensor over its centre)
    maze_back = 23,   // task 2: reversing out of a dead end to the cell it came from
    line = 24,        // task 3 (line bench): standing on the line
    line_follow = 25, // task 3: following the line (stops on the centre of a junction / at an end)
    line_turn = 26,   // task 3: turning on a junction, or sweeping to find the line again
    pick_move = 27,   // task 3: pickup move (back off, turn 180, reverse onto the piece)
    pick_arm = 28,    // task 3: pickup arm step (lower + open, grip, lift)
    drive_bench = 29  // dashboard drive calibration bench (ctrl_drive.cpp): motor ID or odometry
};

// confirm / refused blink index 0 (tasks); calib_confirm / calib_refused blink index 1 (calibrations).
enum class led_event : uint8_t {
    none = 0, task1 = 1, task2 = 2, task3 = 3, confirm = 4, refused = 5, calib_confirm = 6, calib_refused = 7
};
inline bool led_event_on_calib(led_event e) {
    return e == led_event::calib_confirm || e == led_event::calib_refused;
}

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

// The maze lock (Trial 2), PERCEPT -> CTRL: ok = rotate the heading by rot_rad about (pivot_x, pivot_y); CTRL then
// stores seq in s_maze_applied and PERCEPT starts the evidence in the corrected frame.
struct maze_lock_msg {
    uint32_t seq;
    bool ok;
    float rot_rad;
    float pivot_x_m;
    float pivot_y_m;
};

// What PERCEPT believes about the maze, PERCEPT -> CTRL every 100 ms: the cell grid's lines, every edge (2 bits:
// 0 unknown, 1 open, 2 wall) and every wall segment's own centreline as an offset from its line (mm; a hand-built
// maze's segments of one line differ by cm). Vertical edge (line k, row r) at index r * (cols + 1) + k, horizontal
// edge (line k, col c) at k_v + k * cols + c.
struct maze_view {
    static constexpr int k_cols = geometry::maze_cols;
    static constexpr int k_rows = geometry::maze_rows;
    static constexpr int k_v = k_rows * (k_cols + 1);
    static constexpr int k_edges = k_v + (k_rows + 1) * k_cols;
    uint32_t seq;  // 0 = nothing yet
    float lx_m[k_cols + 1];
    float ly_m[k_rows + 1];
    uint8_t edges[(k_edges + 3) / 4];
    int8_t off_mm[k_edges];

    static int index(int c, int r, uint8_t side) {  // side 0 E, 1 N, 2 W, 3 S
        switch (side) {
            case 0u: return r * (k_cols + 1) + c + 1;
            case 2u: return r * (k_cols + 1) + c;
            case 1u: return k_v + (r + 1) * k_cols + c;
            default: return k_v + r * k_cols + c;
        }
    }
    void set(int c, int r, uint8_t side, uint8_t v) {
        const int i = index(c, r, side);
        edges[i / 4] = static_cast<uint8_t>((edges[i / 4] & ~(3u << (2 * (i % 4)))) | ((v & 3u) << (2 * (i % 4))));
    }
    // 0 unknown, 1 open, 2 wall; outside the maze: 0.
    uint8_t edge(int c, int r, uint8_t side) const {
        if (c < 0 || c >= k_cols || r < 0 || r >= k_rows) return 0u;
        const int i = index(c, r, side);
        return static_cast<uint8_t>((edges[i / 4] >> (2 * (i % 4))) & 3u);
    }
    // An edge's wall centreline (x for E / W, y for N / S): its line + the segment's own offset.
    float edge_pos(int c, int r, uint8_t side) const {
        const int i = index(c, r, side);
        float line = 0.0f;
        switch (side) {
            case 0u: line = lx_m[c + 1]; break;
            case 2u: line = lx_m[c]; break;
            case 1u: line = ly_m[r + 1]; break;
            default: line = ly_m[r]; break;
        }
        return line + 0.001f * static_cast<float>(off_mm[i]);
    }
    // The cell's centre between its real walls: both sides walls = midway between them; one = half a cell from it
    // (a corridor beside an open side keeps off its wall); none = the grid. Segments of one line differ by cm in a
    // hand-built maze, and the robot hugged a wall by up to 38 mm centring on the grid (7 Dec).
    static float between(float lo_line, float hi_line, bool lo_wall, bool hi_wall, float lo_pos, float hi_pos) {
        const float half = 0.5f * (hi_line - lo_line);
        if (lo_wall && hi_wall) return 0.5f * (lo_pos + hi_pos);
        if (lo_wall) return lo_pos + half;
        if (hi_wall) return hi_pos - half;
        return lo_line + half;
    }
    bool centre(int c, int r, float& x, float& y) const {
        if (c < 0 || c >= k_cols || r < 0 || r >= k_rows) return false;
        x = between(lx_m[c], lx_m[c + 1], edge(c, r, 2u) == 2u, edge(c, r, 0u) == 2u, edge_pos(c, r, 2u),
                    edge_pos(c, r, 0u));
        y = between(ly_m[r], ly_m[r + 1], edge(c, r, 3u) == 2u, edge(c, r, 1u) == 2u, edge_pos(c, r, 3u),
                    edge_pos(c, r, 1u));
        return true;
    }
    bool cell_of(float x, float y, int& c, int& r) const {
        if (x < lx_m[0] || x > lx_m[k_cols] || y < ly_m[0] || y > ly_m[k_rows]) return false;
        c = 0;
        while (c < k_cols - 1 && x > lx_m[c + 1]) ++c;
        r = 0;
        while (r < k_rows - 1 && y > ly_m[r + 1]) ++r;
        return true;
    }
};

// Trial 2 explorer on PLAN: CTRL asks at a cell centre (the maze as it knows it, its cell and heading), PLAN answers
// the next step (planning::explore_next) with the same seq.
struct maze_ask {
    uint32_t seq;
    planning::maze_model model;
    uint8_t c;
    uint8_t r;
    planning::heading4 h;
    bool new_run;  // forget the stop committed to in the last run
};
struct maze_answer {
    uint32_t seq;
    planning::explore_step step;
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
    uint8_t streak;  // agreeing echoes in a row (sonar_filter)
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

extern perabot::estimation::pose_history s_hist;  // CTRL writes, PERCEPT / PLAN / SENSOR_IO read (lock-free)

extern core::mailbox<core::dir_request> s_dir_req;
extern core::mailbox<core::dir_applied> s_dir_applied;
extern core::mailbox<core::imu_sample> s_imu_mbox;
extern core::mailbox<loc_result> s_loc_mbox;          // PLAN -> CTRL
extern core::mailbox<maze_lock_msg> s_maze_lock_mbox;  // PERCEPT -> CTRL
extern core::mailbox<core::colour_sample> s_colour_mbox;          // SENSOR_IO -> CTRL: the last colour read
extern core::mailbox<perception::colour_refs> s_colour_refs_mbox; // TELEM (NVS at boot) / CTRL (calibration) -> CTRL
extern core::triple_buffer<maze_view> s_maze_views;    // PERCEPT -> CTRL
extern core::triple_buffer<maze_ask> s_maze_asks;      // CTRL -> PLAN: the explorer question at a cell centre
extern core::triple_buffer<maze_answer> s_maze_answers;  // PLAN -> CTRL: its next step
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
// Sonar pings while localising (SENSOR_IO writes under s_sonar_mux, PLAN reads after): echo ranges, and pings.
extern float s_loc_sonar_m[k_sonars][k_sonar_keep];
extern uint8_t s_loc_sonar_echoes[k_sonars];
extern uint8_t s_loc_sonar_pings[k_sonars];

// Flags and request counters (atomics; the writer -> reader is in the comment).
extern std::atomic<bool> s_stby_want;            // CTRL -> SENSOR_IO: motor driver STBY
extern std::atomic<uint32_t> s_btn1_taps;        // SENSOR_IO -> CTRL: button 1 taps (< 0.6 s)
extern std::atomic<uint32_t> s_btn2_taps;        // SENSOR_IO -> CTRL: button 2 taps (< 0.6 s)
extern std::atomic<uint32_t> s_btn1_holds;       // SENSOR_IO -> CTRL: button 1 holds (>= 1 s)
extern std::atomic<uint32_t> s_btn2_holds;       // SENSOR_IO -> CTRL: button 2 holds (>= 1 s)
extern std::atomic<bool> s_lidar_on;             // CTRL -> LIDAR: motor on (off at power-on and when idle)
extern std::atomic<bool> s_sonar_on;             // CTRL -> SENSOR_IO: ping the sonars (off at power-on and when idle)
extern std::atomic<uint32_t> s_led_event;        // CTRL -> TELEM: (count << 4) | led_event kind
extern std::atomic<uint32_t> s_led_px[pins::rgb_chain_count];       // TELEM -> SENSOR_IO: LED frame, 0x00RRGGBB per index (SENSOR_IO
                                                 // owns the chain; it shows its own colour on the sensor LED while reading)
extern std::atomic<uint32_t> s_colour_trace_req; // CTRL -> SENSOR_IO: run one colour settle trace
extern std::atomic<uint32_t> s_colour_read_req;  // CTRL -> SENSOR_IO: one colour read (off R G B) -> s_colour_mbox
extern std::atomic<uint32_t> s_colour_save_req;  // CTRL -> TELEM: save s_colour_refs_mbox to NVS
extern std::atomic<uint8_t> s_line_mode;      // CTRL -> SENSOR_IO: QTR reads 0 off, 1 emitters on, 2 emitters off
extern core::mailbox<core::line_sample> s_line_mbox;  // SENSOR_IO -> CTRL: the last QTR read (raw us)
extern core::mailbox<perception::line_calib> s_line_cal_mbox;  // TELEM (NVS at boot) / CTRL (calibration) -> CTRL
extern std::atomic<uint32_t> s_line_save_req;    // CTRL -> TELEM: save s_line_cal_mbox to NVS
// The arm's 5 servo positions (pulse us, k_servo_poses order: grip retracted, gripped; lift down, neutral, up),
// set in calibration 3 and saved to NVS as one blob. Defaults = tuning::servo_*_us (7 Dec).
struct arm_positions {
    uint32_t magic;
    uint16_t version;
    uint32_t crc32;
    uint16_t us[k_servo_poses];
};
inline constexpr uint32_t k_arm_positions_magic = 0x324D5241u;  // "ARM2" (9 Dec: the ARM1 blob is ignored = reset)
extern core::mailbox<arm_positions> s_arm_mbox;  // TELEM (NVS at boot) / CTRL (calibration) -> CTRL
extern std::atomic<uint32_t> s_arm_save_req;     // CTRL -> TELEM: save s_arm_mbox to NVS
// Drive calibration (drive_cal.h) and the dashboard's drive benches (debug build, Calibrate tab).
extern core::mailbox<drive_cal> s_drive_cal_mbox;  // TELEM (NVS at boot, dashboard) -> CTRL: applied while idle
extern std::atomic<uint32_t> s_drive_bench_req;    // TELEM -> CTRL: (count << 4) | kind (1 motor ID, 2 odometry)
extern std::atomic<uint32_t> s_drive_bench_next;   // TELEM -> CTRL: "next" presses (odometry: after the tape)
extern std::atomic<uint32_t> s_drive_bench_abort;  // TELEM -> CTRL: stop the bench now
extern std::atomic<uint8_t> s_drive_bench_kind;    // CTRL -> TELEM: the running bench, 0 none
extern std::atomic<bool> s_pc_alive;               // TELEM -> CTRL: the dashboard is connected (bench dead man)
extern std::atomic<uint8_t> s_calib_sel;       // CTRL -> TELEM: the picked calibration (LED index 1), 0 none
extern std::atomic<uint32_t> s_calib_led;       // CTRL -> TELEM: index 1 status in a calibration (0 = the calibration colour)
extern std::atomic<bool> s_maze_on;              // CTRL -> PERCEPT: Trial 2 maze lock + evidence
extern std::atomic<uint32_t> s_maze_lock_req;    // CTRL -> PERCEPT: (re)lock now, new evidence
extern std::atomic<uint32_t> s_maze_applied;     // CTRL -> PERCEPT: the lock seq CTRL has applied to the pose
extern std::atomic<uint32_t> s_maze_report_req;  // CTRL -> PERCEPT: print the maze lines and edges
extern std::atomic<uint64_t> s_maze_path_cells;  // CTRL -> PERCEPT: bit per cell index, on the clue path (record 48)
extern std::atomic<uint64_t> s_maze_read_cells;  // CTRL -> PERCEPT: bit per cell index, dead ends read
extern std::atomic<uint64_t> s_maze_blue_cells;  // CTRL -> PERCEPT: bit per cell index, blue tile read there
extern std::atomic<uint64_t> s_maze_green_cells; // CTRL -> PERCEPT: bit per cell index, green tile read there
// Trial 2 clues: CTRL fills s_clues once, then bumps s_clues_save_req; TELEM saves it to NVS (flash writes stall
// both cores' caches for ms: never from CTRL).
extern core::maze_clues s_clues;
extern std::atomic<uint32_t> s_clues_save_req;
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
extern hal::EspPwmOutput s_servo_grip;   // CTRL only; pulses only in the arm calibration (ctrl_servo.cpp)
extern hal::EspPwmOutput s_servo_lift;
extern drivers::motor_driver s_motors;         // CTRL
extern drivers::encoders_driver s_encoders;    // CTRL
extern drivers::sonar_array_driver s_sonars;   // SENSOR_IO
extern drivers::line_driver s_line;            // SENSOR_IO (QTR-8RC raw)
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
// percept_maze.cpp (task 2, called from the PERCEPT loop)
bool percept_maze_alloc();
void percept_maze_sector(uint64_t now_us, const core::lidar_sector& sec, uint8_t seq);
void percept_maze_ping(uint64_t now_us, const sonar_ping& ping);
void percept_maze_tick(uint64_t now_us);

// ---------------------------------------------------------------- task entry points
void ctrl_task(void*);       // ctrl/ctrl_task.cpp     core 1
void sensor_io_task(void*);  // io/sensor_io_task.cpp  core 0
void imu_task(void*);        // io/imu_task.cpp
void lidar_task(void*);      // io/lidar_task.cpp
void percept_task(void*);    // percept/percept_task.cpp
void plan_task(void*);       // plan/plan_task.cpp
void telem_task(void*);      // telem/telem_task.cpp

// A colour distance / margin in % for TELEM text.
inline int pct(float v) { return static_cast<int>(std::lround(v * 100.0f)); }

// A tile colour for TELEM text (colour_black = the bare floor: no tile).
inline const char* tile_name(core::colour_class c) {
    switch (c) {
        case core::colour_class::colour_blue: return "blue";
        case core::colour_class::colour_green: return "green";
        case core::colour_class::colour_red: return "red";
        case core::colour_class::colour_black: return "none";
        default: return "unknown";
    }
}

}  // namespace perabot::app
