#pragma once

// Debug telemetry: per-task record channels and the UDP frame format.
// Producers only memcpy a 64 B log_record into their own lock-free ring; a full ring
// drops the record and counts it, so a producer never waits on telemetry.
// The PC decoder (tools/telem_rx.py) mirrors every layout here: change both together.

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "spsc_ring.h"
#include "tuning.h"
#include "types.h"

namespace perabot::core {

enum class telem_record_type : uint8_t {
    ctrl_snapshot = 1,
    loop_stats = 2,
    text = 3,
    dir_event = 4,
    device_health = 5,
    sonar_sample = 6,
    cpu_stats = 7,
    motor_id_sample = 8,
    wheel_loop_sample = 9,
    calib_sample = 10,
    motion_sample = 11,
    path_sample = 12,
    map_row = 13,
    lidar_points = 14,
    lidar_raw = 15,   // sensor-trust calibration: every LiDAR point as the sensor gave it
    pose = 37,        // Robot-Dashboard PROTOCOL.md numbers (its Map tab draws these)
    param_value = 40, // dashboard parameters (debug build): drive calibration values, see main/common/drive_cal
    nvs_status = 41,
    cmd_ack = 42,
    map_grid = 47,
    maze_cells = 48,  // Trial 2: what the robot believes about the maze cells
};

// record_type 1: one CTRL tick. Pose fields stay 0 until the estimator runs in CTRL.
struct telem_ctrl_snapshot {
    float target_left_mps;
    float target_right_mps;
    float meas_left_mps;
    float meas_right_mps;
    float duty_left;
    float duty_right;
    float x_m;
    float y_m;
    float yaw_rad;
    uint32_t exec_us;
    uint32_t period_us;
    uint8_t mode;
    uint8_t flags;
    uint16_t reserved;
};
static_assert(sizeof(telem_ctrl_snapshot) == config::tuning::log_payload_bytes, "ctrl snapshot must fill the payload");

// record_type 2: loop health of one task over the last report window (maxima reset each window).
struct telem_loop_stats {
    uint32_t max_exec_us;
    uint32_t max_jitter_us;
    uint32_t late_count;
    uint32_t ring_dropped;
    uint32_t stack_free_bytes;
    int32_t rssi_dbm;      // TELEM only: WiFi signal, 0 when unknown
    uint32_t frames_sent;  // TELEM only
    uint32_t send_fail;    // TELEM only
    uint32_t max_period_us;  // longest wake-to-wake time in the window
    uint32_t items;          // samples/sectors/cycles handled in the window (meaning per task)
    uint32_t max_age_us;     // oldest input data this task used (sample timestamp -> use)
    uint32_t extra;          // per task: LIDAR rpm x10, IMU max gap between samples, CTRL max obstacle-summary age
};
static_assert(sizeof(telem_loop_stats) == config::tuning::log_payload_bytes, "loop stats must fill the payload");

// record_type 4: one motor direction handshake done by SENSOR_IO (dir_request -> port B -> dir_applied).
struct telem_dir_event {
    uint32_t req_id;
    uint32_t latency_us;      // dir_request issue -> port B written
    uint32_t i2c_write_us;    // time spent inside apply_direction
    int8_t left_dir;          // core::dir_state (-1 rev, 0 coast, 1 fwd, 2 brake)
    int8_t right_dir;
    uint8_t ok;
    uint8_t reserved0;
    uint32_t reserved[8];
};
static_assert(sizeof(telem_dir_event) == config::tuning::log_payload_bytes, "dir event must fill the payload");

// record_type 5: one device's health_report, sent about once a second per device.
struct telem_device_health {
    uint8_t dev_id;           // core::device_id
    uint8_t state;            // core::health_state
    uint16_t reserved0;
    uint32_t error_count;
    uint32_t drop_count;
    uint32_t last_sample_age_us;
    uint32_t reserved[8];
};
static_assert(sizeof(telem_device_health) == config::tuning::log_payload_bytes, "device health must fill the payload");

// record_type 6: one sonar result (echo or no-echo) as the sonar driver published it.
struct telem_sonar_sample {
    uint8_t sensor_id;        // 0 F, 1 FL, 2 FR, 3 L, 4 R (geometry::sonar_poses order)
    uint8_t status;           // core::sample_status
    uint8_t no_echo;
    uint8_t stuck;
    float range_m;
    uint32_t seq;
    uint32_t interval_us;     // since this sensor's previous result (front ~150 ms, others ~300 ms planned)
    uint32_t age_us;          // sample timestamp -> SENSOR_IO noticed it
    uint32_t step_max_us;     // longest sonar step() (incl. trigger I2C) in SENSOR_IO since the last record
    uint32_t rise_delay_us;   // trigger step -> echo went high (0 when there was no complete pulse)
    uint32_t ping_gap_us;     // previous ping (any sensor) -> this ping; must stay >= timing::sonar_ping_gap_min_us
    uint32_t reserved[4];
};
static_assert(sizeof(telem_sonar_sample) == config::tuning::log_payload_bytes, "sonar sample must fill the payload");

// record_type 7: CPU use over the last stats window, from FreeRTOS run-time stats, in 0.1 % of one core.
struct telem_cpu_stats {
    uint16_t idle_permille[2];        // IDLE0 / IDLE1: free time per core
    uint16_t task_permille[8];        // indexed by core::task_id
    uint16_t other_permille[2];       // everything else that ran on that core (WiFi, lwIP, esp_timer, ipc...)
    uint32_t window_us;
    uint16_t unpinned_permille;       // unused (0): unpinned tasks are counted in other_permille of their core
    uint16_t psram_stack_mask;        // bit per core::task_id: that task's stack is in PSRAM (should be 0)
    uint32_t ctrl_wake_max_us;        // CTRL: GPTimer alarm ISR -> CTRL running, worst in the window
    uint32_t ctrl_overruns;           // CTRL: alarms that fired while the previous cycle still ran (total)
    uint32_t ctrl_timer_misses;       // CTRL: no alarm within 4 periods, woke on the fallback timeout (total)
    uint32_t ctrl_isr_late_max_us;    // CTRL: alarm ISR entry later than the 5 ms grid, worst in the window
};
static_assert(sizeof(telem_cpu_stats) == config::tuning::log_payload_bytes, "cpu stats must fill the payload");

// record_type 8: one CTRL tick of the motor identification bench (open-loop voltage steps).
// Raw counts, not speeds: tools/motor_fit.py differentiates them itself, so no filter lag hides Tm.
struct telem_motor_id_sample {
    uint32_t run;             // 1..N while a step runs or rests after it, 0 before the first
    uint32_t t_run_us;        // since this run's voltage step was commanded
    int32_t count_left;       // wheel_sample counts, forward positive
    int32_t count_right;
    float volts_left;         // commanded (0 while resting)
    float volts_right;
    float duty_left;          // applied by motor_driver, signed by the applied direction
    float duty_right;
    float speed_left_mps;     // encoders_driver speed (averaged), for comparison only
    float speed_right_mps;
    uint8_t phase;            // 0 waiting, 1 run, 2 rest, 3 done, 4 halted
    uint8_t flags;            // bit0/1: left/right direction change pending
    uint16_t reserved0;
    uint32_t reserved1;
};
static_assert(sizeof(telem_motor_id_sample) == config::tuning::log_payload_bytes,
              "motor id sample must fill the payload");

// record_type 9: one CTRL tick of the closed-loop wheel bench (step 4b): profile target vs both wheels.
struct telem_wheel_loop_sample {
    uint16_t move;            // 1..N while a move runs or settles, 0 before the first
    uint8_t phase;            // 0 waiting, 1 move, 2 settle, 3 rest, 4 done, 5 halted
    uint8_t config;           // index into the bench's controller configs (FF only, PI x0.5, ...)
    uint32_t t_move_us;       // since this move started
    float target_mps;         // profile speed, same for both wheels (signed)
    float target_pos_m;       // profile distance since the move started
    float pos_left_m;         // wheel distance since the move started (counts x m/count)
    float pos_right_m;
    float speed_left_mps;     // encoders_driver speed, what wheel_pi saw
    float speed_right_mps;
    float volts_left;         // wheel_pi output (ff + p + i), before the motor driver
    float volts_right;
    float integ_left_v;       // wheel_pi position term (ki x position error), V
    float integ_right_v;
};
static_assert(sizeof(telem_wheel_loop_sample) == config::tuning::log_payload_bytes,
              "wheel loop sample must fill the payload");

// record_type 10: one CTRL tick of the odometry calibration bench (step 4c-1): wheel distances vs IMU yaw.
struct telem_calib_sample {
    uint16_t move;            // 1..N while a move runs, settles or waits; 0 before the first
    uint8_t phase;            // 0 waiting, 1 move, 2 settle, 3 rest, 4 wait for touch, 5 done, 6 halted
    uint8_t kind;             // 0 spin, 1 straight
    uint32_t t_move_us;       // since this move started
    float target_mps;         // profile speed magnitude (left wheel gets sign_l x this, right sign_r x this)
    float target_pos_m;       // profile distance magnitude since the move started
    float pos_left_m;         // wheel distance since the move started (counts x nominal m/count), signed
    float pos_right_m;
    float speed_left_mps;
    float speed_right_mps;
    float volts_left;         // wheel_pi output
    float volts_right;
    float imu_yaw_rad;        // BNO085 yaw, unwrapped (continuous over many turns), sign as the driver reports it
    uint32_t imu_seq;         // imu_sample.seq: rises at ~100 Hz while the IMU is alive
};
static_assert(sizeof(telem_calib_sample) == config::tuning::log_payload_bytes, "calib sample must fill the payload");

// record_type 11: one CTRL tick of the motion bench (step 4c-2): pose_estimator + primitives + wheel loops.
struct telem_motion_sample {
    uint16_t step;            // 1..N while a step runs, rests or waits after it; 0 before the first
    uint8_t phase;            // 0 waiting, 1 run, 2 rest, 3 wait for touch, 4 done, 5 halted
    uint8_t kind;             // 0 drive, 1 turn
    uint32_t t_step_us;       // since this step started
    float x_m;                // pose_estimator pose (encoder distance + IMU heading)
    float y_m;
    float yaw_rad;
    float ref_yaw_rad;        // heading the primitive steers to (drive: start heading; turn: profile angle)
    float vx_mps;             // primitive twist command
    float omega_radps;
    float target_left_mps;    // wheel targets after twist -> wheels
    float target_right_mps;
    float volts_left;         // wheel_pi outputs
    float volts_right;
};
static_assert(sizeof(telem_motion_sample) == config::tuning::log_payload_bytes, "motion sample must fill the payload");

// record_type 12: path bench (L2 step 5b), one per CTRL tick: follow_path with the path_follower tracker.
struct telem_path_sample {
    uint16_t step;            // 1..N while a path runs, rests or waits after it; 0 before the first
    uint8_t phase;            // 0 waiting, 1 run, 2 rest, 3 wait for touch, 4 done, 5 halted
    uint8_t limit;            // bits 0-6: control::path_limit; bit 7: the path was replaced (replan) this step
    uint32_t t_step_us;       // since this step started
    float x_m;                // pose_estimator pose
    float y_m;
    float yaw_rad;
    float cross_track_m;      // + = robot left of the path
    float remaining_m;        // along the path to the goal
    float vx_mps;             // primitive twist command
    float omega_radps;
    float carrot_x_m;
    float carrot_y_m;
    float speed_limit_mps;    // smallest limit before the accel ramp
};
static_assert(sizeof(telem_path_sample) == config::tuning::log_payload_bytes, "path sample must fill the payload");

// record_type 13: one row of the occupancy map (step 6). A full map = rows records with the same seq.
// Cells: 2 bits each (perception::cell_state: 0 unknown, 1 free, 2 occupied), cell c in word c / 8,
// bits 2 * (c % 8); 17 words = 136 cells per row.
struct telem_map_row {
    uint16_t row;
    uint8_t cols;
    uint8_t rows;
    uint32_t seq;             // map snapshot number
    int16_t origin_x_mm;      // map frame of the grid's corner
    int16_t origin_y_mm;
    uint8_t cell_mm;
    uint8_t reserved;
    uint16_t cells[17];
};
static_assert(sizeof(telem_map_row) == config::tuning::log_payload_bytes, "map row must fill the payload");
inline constexpr size_t k_telem_map_row_cells = 17u * 8u;

// Pack row `row` of a map snapshot (cell_state codes) into a record. Rows wider than 136 cells are cut.
inline void telem_fill_map_row(const map_snapshot& m, uint16_t row, telem_map_row& out) noexcept {
    out = telem_map_row{};
    out.row = row;
    out.cols = m.cols;
    out.rows = m.rows;
    out.seq = m.seq;
    out.origin_x_mm = static_cast<int16_t>(m.origin_x_m * 1000.0f);
    out.origin_y_mm = static_cast<int16_t>(m.origin_y_m * 1000.0f);
    out.cell_mm = static_cast<uint8_t>(m.cell_size_m * 1000.0f + 0.5f);
    const size_t n = (m.cols < k_telem_map_row_cells) ? m.cols : k_telem_map_row_cells;
    for (size_t c = 0u; c < n; ++c) {
        const uint16_t v = static_cast<uint16_t>(m.grid[static_cast<size_t>(row) * m.cols + c] & 0x3u);
        out.cells[c / 8u] = static_cast<uint16_t>(out.cells[c / 8u] | (v << (2u * (c % 8u))));
    }
}

// record_type 14: LiDAR points used for the map (after deskew), map frame, mm. Up to 10 per record.
// tag != 0: calibration bench (step 6b-1) points in the RAW LiDAR frame instead (offset 0, sign +1),
// tag = run << 4 | stance (1 = A, 2 = B); see tools/lidar_calib.py.
// tag = 255: a planned path (step 7b), map frame, in path order; sector_seq = plan number (low byte), t_us = index of
// the record's first point (tools/map_view.py, the dashboard's Bench view).
// tag = 254: Trial 1 marks (map frame = trial frame): point 0 = the start pose found by the corner fit, point 1 =
// a point 5 cm ahead of it (its heading), point 2 = the approach point, point 3 = the goal (maze entry).
// tag = 252 / 253: ultrasonic echoes (8a+), map frame: where each echo's beam axis lands at its range. 252 = confirmed
// by the spike filter (used for the map), 253 = not (yet) confirmed. t_us = time of the record's first echo.
struct telem_lidar_points {
    uint16_t count;
    uint8_t sector_seq;       // low byte of map_builder's sector count
    uint8_t tag;              // 0 = map frame (see above)
    uint32_t t_us;            // low 32 bits of the sector's end time
    int16_t xy_mm[20];        // x0, y0, x1, y1, ...
};
static_assert(sizeof(telem_lidar_points) == config::tuning::log_payload_bytes, "lidar points must fill the payload");

// record_type 15: raw LiDAR points of one sector, nothing filtered (invalid and weak points too), for the sensor-trust
// calibration (tools/lidar_trust.py). tag = recording number (1..255). Per point: angle in the LiDAR frame after the
// yaw calibration, in 0.01 deg [0, 36000); range field: bits 0..13 = range mm, bit 14 = weak, bit 15 = valid
// (lidar_sector flags 0x02 / 0x01).
struct telem_lidar_raw {
    uint16_t count;
    uint8_t sector_seq;
    uint8_t tag;
    uint32_t t_us;            // low 32 bits of the sector's end time
    uint16_t pt[20];          // angle0, range0, angle1, range1, ...
};
static_assert(sizeof(telem_lidar_raw) == config::tuning::log_payload_bytes, "lidar raw must fill the payload");

// record_type 3: short event text, NUL-terminated within the payload.
inline constexpr size_t k_telem_text_max = config::tuning::log_payload_bytes;

// Frame = header + up to k_telem_frame_max_records records, kept under one Ethernet MTU.
inline constexpr uint32_t k_telem_frame_magic = 0x31544250u;  // "PBT1" little-endian
inline constexpr uint8_t k_telem_frame_version = 1u;
inline constexpr size_t k_telem_frame_max_records = 21u;

struct telem_frame_header {
    uint32_t magic;
    uint32_t frame_seq;
    uint16_t record_count;
    uint8_t version;
    uint8_t flags;
    uint32_t dropped_total;  // records lost robot-side (rings full) since boot
};
static_assert(sizeof(telem_frame_header) == 16u, "frame header layout is shared with the PC tool");

inline constexpr size_t k_telem_frame_max_bytes =
    sizeof(telem_frame_header) + k_telem_frame_max_records * sizeof(log_record);
static_assert(k_telem_frame_max_bytes <= 1472u, "frame must fit one UDP datagram without fragmentation");

/**
 * One producer's channel: owned by exactly one task (push side) and drained by TELEM (pop side).
 */
class telem_channel {
public:
    explicit telem_channel(task_id source) noexcept : source_(static_cast<uint8_t>(source)) {}

    bool push(uint64_t now_us, telem_record_type type, const void* payload, size_t len) noexcept {
        log_record rec{};
        rec.timestamp_us = now_us;
        rec.source_id = source_;
        rec.record_type = static_cast<uint8_t>(type);
        rec.flags = 0u;
        rec.seq = seq_++;
        const size_t n = (len < sizeof(rec.payload)) ? len : sizeof(rec.payload);
        if (payload != nullptr && n > 0u) {
            std::memcpy(rec.payload, payload, n);
        }
        if (!ring_.push(rec)) {
            dropped_.fetch_add(1u, std::memory_order_relaxed);
            return false;
        }
        return true;
    }

    bool push_text(uint64_t now_us, const char* text) noexcept {
        char buf[k_telem_text_max]{};
        if (text != nullptr) {
            size_t i = 0u;
            for (; i + 1u < sizeof(buf) && text[i] != '\0'; ++i) {
                buf[i] = text[i];
            }
        }
        return push(now_us, telem_record_type::text, buf, sizeof(buf));
    }

    bool pop(log_record& out) noexcept { return ring_.pop(out); }
    uint32_t dropped() const noexcept { return dropped_.load(std::memory_order_relaxed); }

private:
    spsc_ring<log_record, config::tuning::task_log_ring_capacity> ring_;
    std::atomic<uint32_t> dropped_{0u};
    uint32_t seq_{0u};
    uint8_t source_;
};

/**
 * Packs records into one datagram in a caller-owned buffer. TELEM-side only.
 */
class telem_frame_builder {
public:
    void begin(uint32_t frame_seq, uint32_t dropped_total) noexcept {
        header_ = telem_frame_header{};
        header_.magic = k_telem_frame_magic;
        header_.frame_seq = frame_seq;
        header_.version = k_telem_frame_version;
        header_.dropped_total = dropped_total;
    }

    bool full() const noexcept { return header_.record_count >= k_telem_frame_max_records; }
    size_t record_count() const noexcept { return header_.record_count; }

    bool add(const log_record& rec) noexcept {
        if (full()) {
            return false;
        }
        std::memcpy(&buf_[sizeof(telem_frame_header) + header_.record_count * sizeof(log_record)], &rec,
                    sizeof(log_record));
        ++header_.record_count;
        return true;
    }

    // Writes the header and returns the datagram length; the bytes are at data().
    // (Kept separate from data(): send(data(), finish()) is fine because data() never changes.)
    size_t finish() noexcept {
        std::memcpy(&buf_[0], &header_, sizeof(header_));
        return sizeof(telem_frame_header) + header_.record_count * sizeof(log_record);
    }

    const uint8_t* data() const noexcept { return buf_; }

private:
    telem_frame_header header_{};
    alignas(8) uint8_t buf_[k_telem_frame_max_bytes]{};
};

// record_type 37: the fused pose in the trial frame (dashboard Map tab: arena.json trial_frames maps it).
struct telem_pose {
    float x_m;
    float y_m;
    float angle_rad;
    float speed_mps;
    float turn_rate_radps;
    float quality;            // 0..1; 0 = not localised yet (the pose is the estimator's own frame)
    uint8_t trial_id;
    uint8_t mission_state;    // bench: its phase
    uint8_t robot_mode;
    uint8_t reserved0;
    uint32_t seq;
    uint32_t reserved[4];
};
static_assert(sizeof(telem_pose) == config::tuning::log_payload_bytes, "pose must fill the payload");

// record_type 40: one parameter as the robot holds it in RAM. flags b0 = RAM differs from NVS, b1 = a set was
// refused (out of range). req_seq = the command it answers (0 = unasked).
struct telem_param_value {
    uint16_t param_id;
    uint8_t flags;
    uint8_t reserved0;
    float value;
    uint32_t req_seq;
    uint32_t param_count;
    uint32_t reserved[8];
};
static_assert(sizeof(telem_param_value) == config::tuning::log_payload_bytes, "param value must fill the payload");

// record_type 41: the parameter blob in NVS. last_result 0 saved, 1 unchanged, 2 refused (robot busy), 3 error,
// 4 loaded. dirty = RAM differs from NVS.
struct telem_nvs_status {
    uint32_t blob_crc;
    uint16_t blob_version;
    uint8_t last_result;
    uint8_t dirty;
    uint32_t write_count;
    uint32_t req_seq;
    uint32_t ram_crc;
    uint32_t reserved[7];
};
static_assert(sizeof(telem_nvs_status) == config::tuning::log_payload_bytes, "nvs status must fill the payload");

// record_type 42: the answer to one PBTC command. result 0 ok, 1 refused (robot busy), 2 unknown param,
// 3 out of range, 4 bad command, 5 busy (a bench runs).
struct telem_cmd_ack {
    uint32_t req_seq;
    uint8_t cmd;
    uint8_t result;
    uint16_t reserved0;
    uint32_t reserved[10];
};
static_assert(sizeof(telem_cmd_ack) == config::tuning::log_payload_bytes, "cmd ack must fill the payload");

// record_type 47: the occupancy grid in 128-cell chunks, 2 bits per cell: 0 unknown, 1 free, 2 occupied (LiDAR),
// 3 inferred (occupied by cube completion or seen only by the ultrasonics). Cell n = row * cols + col, row 0 at
// the origin (the grid's lower-left corner, trial frame), in bits 2 * (n % 16) of bits[n / 16 % 8].
// flags b0 = the last chunk of a full pass.
struct telem_map_grid {
    uint16_t map_seq;
    uint16_t first_cell;
    uint8_t count;
    uint8_t flags;
    uint8_t trial;
    uint8_t cols;
    uint8_t rows;
    uint8_t layer;           // 0 = the planner's map (codes 0-3); 1 = sensor sources (1 LiDAR, 2 sonar, 3 both)
    uint16_t cell_mm;
    int16_t origin_x_mm;
    int16_t origin_y_mm;
    uint32_t bits[8];
};
static_assert(sizeof(telem_map_grid) == config::tuning::log_payload_bytes, "map grid must fill the payload");
inline constexpr size_t k_telem_map_grid_cells = 128u;

// Chunk `chunk` (128 cells) of a grid of cell codes 0..3 (`cells` = cols x rows, row-major). False past the end.
inline bool telem_fill_map_grid(const uint8_t* cells, uint8_t cols, uint8_t rows, float cell_m, float origin_x_m,
                                float origin_y_m, uint8_t trial, uint16_t map_seq, uint16_t chunk,
                                telem_map_grid& out, uint8_t layer = 0u) noexcept {
    const size_t total = static_cast<size_t>(cols) * rows;
    const size_t first = static_cast<size_t>(chunk) * k_telem_map_grid_cells;
    if (first >= total) return false;
    out = telem_map_grid{};
    const size_t n = (total - first < k_telem_map_grid_cells) ? total - first : k_telem_map_grid_cells;
    out.map_seq = map_seq;
    out.first_cell = static_cast<uint16_t>(first);
    out.count = static_cast<uint8_t>(n);
    out.flags = (first + n >= total) ? 1u : 0u;
    out.trial = trial;
    out.layer = layer;
    out.cols = cols;
    out.rows = rows;
    out.cell_mm = static_cast<uint16_t>(cell_m * 1000.0f + 0.5f);
    out.origin_x_mm = static_cast<int16_t>(std::lround(origin_x_m * 1000.0f));
    out.origin_y_mm = static_cast<int16_t>(std::lround(origin_y_m * 1000.0f));
    for (size_t i = 0u; i < n; ++i) {
        out.bits[i / 16u] |= static_cast<uint32_t>(cells[first + i] & 0x3u) << (2u * (i % 16u));
    }
    return true;
}

// record_type 48 (Robot-Dashboard PROTOCOL.md): up to 11 maze cells, index = row * cols + col (row 0 at the bottom,
// col 0 next to Section 1). walls: b0-b3 = a wall on side N E S W (N = +y), b4-b7 = that side is known. tile: 0 none,
// 1 blue, 2 green, 3 a dead end not checked yet. cell_flags: b0 visited, b1 dead end, b2 on the shortest path.
struct telem_maze_cell {
    uint8_t index;
    uint8_t walls;
    uint8_t tile;
    uint8_t cell_flags;
};
struct telem_maze_cells {
    uint8_t count;
    uint8_t cols;
    uint8_t rows;
    uint8_t explored;  // cells visited
    telem_maze_cell cells[11];
};
static_assert(sizeof(telem_maze_cells) == config::tuning::log_payload_bytes, "maze cells must fill the payload");

}  // namespace perabot::core
