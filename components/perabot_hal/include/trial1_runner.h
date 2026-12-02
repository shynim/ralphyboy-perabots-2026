#pragma once

#include <cstddef>
#include <cstdint>

#include "astar.h"
#include "clock.h"
#include "governor.h"
#include "mailbox.h"
#include "nvs.h"
#include "occupancy.h"
#include "pose_estimator.h"
#include "pose_history.h"
#include "primitives.h"
#include "scan_assembler.h"
#include "triple_buffer.h"
#include "tuning.h"
#include "types.h"

namespace perabot::hal {

struct trial1_goal_config {
    float goal_x_m;
    float goal_y_m;
    float cruise_speed_mps;
    float lookahead_m;
    uint32_t max_astar_nodes;
    uint64_t replan_period_us;
    uint64_t heartbeat_timeout_us;
};

struct trial1_persisted_state {
    uint32_t magic;
    uint32_t version;
    uint32_t crc32;
    uint32_t ticks_completed;
    uint32_t replans_completed;
    bool goal_reached;
};

struct trial1_tick_telemetry {
    core::pose current_pose{};
    core::wheel_target desired_target{};
    core::wheel_target governed_target{};
    control::governor_status gov_status{};
    control::primitive_status prim_status{control::primitive_status::completed};
    uint16_t path_len{0u};
    bool used_gap_fallback{false};
    bool goal_reached{false};
};

class trial1_runner {
public:
    trial1_runner(Clock& clock, Store* store = nullptr) noexcept;

    bool init(const core::pose& start_pose, const trial1_goal_config& cfg) noexcept;

    void submit_lidar_sector(const core::lidar_sector& sector) noexcept;
    void submit_sonar_sample(const core::sonar_sample& sample) noexcept;
    void heartbeat(uint64_t now_us) noexcept;

    trial1_tick_telemetry step(float dt_s,
                               const core::wheel_sample& wheels,
                               const core::imu_sample& imu) noexcept;

    bool save_progress(const char* key = "t1_prog") noexcept;
    bool load_progress_checked(const char* key, bool& found_out) noexcept;

    const core::pose& latest_pose() const noexcept { return latest_pose_; }
    const core::map_snapshot& latest_inflated_map() const noexcept { return inflated_map_; }
    const control::governor_status& last_governor_status() const noexcept { return last_gov_status_; }
    uint32_t ticks_completed() const noexcept { return ticks_completed_; }
    uint32_t replans_completed() const noexcept { return replans_completed_; }
    bool goal_reached() const noexcept { return goal_reached_; }

private:
    void plan_route(uint64_t now_us) noexcept;

    Clock& clock_;
    Store* store_{nullptr};

    trial1_goal_config cfg_{
        1.20f,       // goal_x_m
        0.00f,       // goal_y_m
        0.22f,       // cruise_speed_mps
        0.10f,       // lookahead_m
        400u,        // max_astar_nodes
        250000ULL,   // replan_period_us (250 ms)
        500000ULL    // heartbeat_timeout_us (500 ms)
    };

    estimation::pose_estimator estimator_{};
    estimation::pose_history history_{};
    perception::scan_assembler assembler_{};
    control::primitives primitives_{};
    control::governor governor_{};

    core::map_snapshot raw_map_{};
    core::map_snapshot inflated_map_{};
    core::sonar_sample sonars_[config::geometry::sonar_count]{};
    core::obstacle_summary last_obs_{};
    control::governor_status last_gov_status_{};

    core::triple_buffer<core::map_snapshot> map_buf_{};
    core::mailbox<core::pose> pose_mailbox_{};

    planning::astar_result active_plan_{};
    float fallback_path_x_[2]{0.0f, 0.0f};
    float fallback_path_y_[2]{0.0f, 0.0f};
    bool has_plan_{false};
    bool used_gap_fallback_{false};

    core::pose latest_pose_{};
    uint64_t last_heartbeat_us_{0ULL};
    uint64_t last_replan_us_{0ULL};
    uint32_t ticks_completed_{0u};
    uint32_t replans_completed_{0u};
    bool initialized_{false};
    bool goal_reached_{false};
};

}  // namespace perabot::hal
