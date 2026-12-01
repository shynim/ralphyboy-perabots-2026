#pragma once

#include <cstddef>
#include <cstdint>

#include "tuning.h"

namespace perabot::core {

enum class sample_status : uint8_t {
    ok = 0,
    stale,
    invalid,
    no_echo,
    stuck,
    error
};

enum class health_state : uint8_t {
    health_ok = 0,
    health_degraded,
    health_failed
};

enum class robot_mode : uint8_t {
    mode_nominal = 0,
    mode_degraded,
    mode_safe
};

enum class mission_state : uint8_t {
    state_boot = 0,
    state_selftest,
    state_idle,
    state_calibrate,
    state_armed,
    state_t1_field,
    state_t2_maze,
    state_t3_board,
    state_finished,
    state_safe
};

enum class trial_id : uint8_t {
    trial_1_field = 1,
    trial_2_maze = 2,
    trial_3_board = 3
};

enum class colour_class : uint8_t {
    colour_unknown = 0,
    colour_white,
    colour_black,
    colour_red,
    colour_blue,
    colour_green
};

enum class line_pattern : uint8_t {
    line_none = 0,
    line_track,
    line_left_branch,
    line_right_branch,
    line_cross,
    line_solid_block
};

enum class primitive_type : uint8_t {
    prim_stop = 0,
    prim_drive_distance,
    prim_turn_to,
    prim_corridor_drive,
    prim_line_follow,
    prim_follow_path,
    prim_reverse_dock
};

enum class motion_status : uint8_t {
    motion_idle = 0,
    motion_running,
    motion_done,
    motion_blocked,
    motion_timeout,
    motion_lost
};

enum class arm_state : uint8_t {
    arm_stowed = 0,
    arm_open_low,
    arm_closed_low,
    arm_carry
};

enum class dir_state : int8_t {
    dir_coast = 0,
    dir_fwd = 1,
    dir_rev = -1,
    dir_brake = 2
};

enum class button_id : uint8_t {
    btn_abort = 0,
    btn_task1,
    btn_task2
};

enum class button_event_type : uint8_t {
    btn_short_press = 0,
    btn_long_press
};

enum class system_event_type : uint8_t {
    evt_button = 0,
    evt_tile_recorded,
    evt_fault,
    evt_trial_complete,
    evt_abort
};

enum class device_id : uint8_t {
    dev_lidar = 0,
    dev_imu,
    dev_sonar_f,
    dev_sonar_fl,
    dev_sonar_fr,
    dev_sonar_l,
    dev_sonar_r,
    dev_line,
    dev_colour,
    dev_motors,
    dev_encoders,
    dev_arm,
    dev_expander,
    dev_pixels
};

enum class task_id : uint8_t {
    task_ctrl = 0,
    task_supervisor,
    task_sensor_io,
    task_imu,
    task_lidar,
    task_percept,
    task_mission,
    task_telem
};

struct imu_sample {
    uint64_t timestamp_us;
    uint32_t seq;
    sample_status status;
    uint8_t frame_index;
    float yaw_rad;
    float pitch_rad;
    float roll_rad;
    float accel_x;
    float accel_y;
    float accel_z;
};

struct wheel_sample {
    uint64_t timestamp_us;
    uint32_t seq;
    sample_status status;
    int32_t left_count;
    int32_t right_count;
    float left_speed_mps;
    float right_speed_mps;
};

struct line_sample {
    uint64_t timestamp_us;
    uint32_t seq;
    sample_status status;
    line_pattern pattern;
    uint8_t active_mask;
    uint16_t raw_us[8];
    float norm[8];
    float offset_m;
};

struct sonar_sample {
    uint64_t timestamp_us;
    uint32_t seq;
    sample_status status;
    uint8_t sensor_id;
    bool no_echo;
    bool stuck;
    float range_m;
};

struct lidar_sector {
    uint64_t start_time_us;
    uint64_t end_time_us;
    float rpm;
    uint16_t point_count;
    uint16_t packet_count;
    float range_m[config::tuning::max_sector_points];
    float angle_rad[config::tuning::max_sector_points];
    uint8_t flags[config::tuning::max_sector_points];
    uint64_t packet_time_us[config::tuning::max_sector_packets];
};

struct obstacle_summary {
    uint64_t timestamp_us;
    uint32_t seq;
    sample_status status;
    float sector_min_range_m[8];
    bool sector_valid[8];
    float min_front_range_m;
};

struct colour_sample {
    uint64_t timestamp_us;
    uint32_t seq;
    sample_status status;
    colour_class colour;
    float confidence;
    uint16_t raw_off;
    uint16_t raw_r;
    uint16_t raw_g;
    uint16_t raw_b;
};

struct pose {
    uint64_t timestamp_us;
    uint32_t seq;
    float x_m;
    float y_m;
    float angle_rad;
    float speed_mps;
    float turn_rate_radps;
    float quality;
};

struct pose_history_entry {
    uint64_t timestamp_us;
    uint32_t seq;
    pose state;
};

struct pose_correction {
    uint64_t timestamp_us;
    uint32_t seq;
    float dx_m;
    float dy_m;
    float d_angle_rad;
    float confidence;
    bool snap_node;
};

struct motion_command {
    uint32_t cmd_id;
    primitive_type type;
    float target_dist_m;
    float target_angle_rad;
    float speed_limit_mps;
    float turn_rate_limit_radps;
    uint32_t timeout_ms;
    uint16_t path_len;
    float path_x[config::tuning::max_path_points];
    float path_y[config::tuning::max_path_points];
};

struct motion_result {
    uint64_t timestamp_us;
    uint32_t cmd_id;
    motion_status status;
    float progress;
    float measured_dist_m;
    float measured_angle_rad;
};

struct wheel_target {
    uint64_t issue_time_us;
    float left_speed_mps;
    float right_speed_mps;
    bool allow_low_clearance_approach;
};

struct dir_request {
    uint32_t req_id;
    uint64_t issue_time_us;
    dir_state left_dir;
    dir_state right_dir;
};

struct dir_applied {
    uint32_t req_id;
    uint64_t applied_time_us;
    dir_state left_dir;
    dir_state right_dir;
    bool ok;
};

struct map_snapshot {
    uint64_t timestamp_us;
    uint32_t seq;
    uint8_t cols;
    uint8_t rows;
    float cell_size_m;
    float origin_x_m;
    float origin_y_m;
    uint8_t grid[config::tuning::max_grid_cells];
};

struct system_event {
    uint64_t timestamp_us;
    system_event_type type;
    uint32_t code;
    int32_t value;
};

struct health_report {
    device_id dev_id;
    health_state state;
    uint64_t last_sample_us;
    uint32_t error_count;
    uint32_t drop_count;
};

struct task_led_command {
    mission_state state;
    trial_id selected_trial;
    uint8_t cal_step;
    colour_class last_tile_colour;
    bool fault_active;
};

struct arm_command {
    uint32_t cmd_id;
    arm_state target_state;
    uint32_t duration_ms;
};

struct log_record {
    uint64_t timestamp_us;
    uint8_t source_id;
    uint8_t record_type;
    uint16_t flags;
    uint32_t seq;
    uint8_t payload[config::tuning::log_payload_bytes];
};

static_assert(sizeof(log_record) == config::tuning::log_record_bytes,
              "log_record must be exactly 64 bytes");

struct calib_data {
    uint32_t magic;
    uint16_t version;
    uint32_t crc32;
    uint16_t qtr_min_us[8];
    uint16_t qtr_max_us[8];
    uint16_t colour_ref[5][4];
    float imu_yaw_offset_rad;
    float imu_delay_ms;
    float wheel_deadband_duty[2];
    bool valid;
};

struct maze_clues {
    uint32_t magic;
    uint16_t version;
    uint32_t crc32;
    uint8_t blue_tiles;
    uint8_t green_tiles;
    uint8_t right_turns;
    uint8_t left_turns;
    float confidence;
    bool valid;
};

}  // namespace perabot::core