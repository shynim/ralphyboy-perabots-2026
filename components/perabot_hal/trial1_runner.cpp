#include "trial1_runner.h"

#include <cmath>
#include <cstring>

#include "crc.h"
#include "geometry.h"
#include "pins.h"
#include "timing.h"
#include "units.h"

namespace perabot::hal {

namespace {

constexpr uint32_t k_t1_state_magic = 0x50425431u;  // "PBT1"
constexpr uint32_t k_t1_state_version = 1u;
constexpr float k_default_cell_size_m = 0.05f;
constexpr float k_default_stop_dist_m = 0.14f;
constexpr float k_default_caution_dist_m = 0.35f;
constexpr float k_default_max_angular_radps = 2.00f;
constexpr float k_default_imu_delay_ms = 5.0f;

uint32_t compute_state_crc(const trial1_persisted_state& st) noexcept {
    trial1_persisted_state copy = st;
    copy.crc32 = 0u;
    return core::crc32(reinterpret_cast<const uint8_t*>(&copy), sizeof(copy));
}

}  // namespace

trial1_runner::trial1_runner(Clock& clock, Store* store) noexcept
    : clock_(clock), store_(store) {}

bool trial1_runner::init(const core::pose& start_pose, const trial1_goal_config& cfg) noexcept {
    cfg_ = cfg;
    if (cfg_.max_astar_nodes == 0u) {
        cfg_.max_astar_nodes = 400u;
    }
    if (cfg_.replan_period_us == 0ULL) {
        cfg_.replan_period_us = 250000ULL;
    }
    if (cfg_.heartbeat_timeout_us == 0ULL) {
        cfg_.heartbeat_timeout_us = 500000ULL;
    }

    estimator_.init(
        start_pose,
        config::geometry::wheel_track_m,
        0.0f,
        k_default_imu_delay_ms);

    history_.clear();
    history_.push(start_pose);
    latest_pose_ = start_pose;
    pose_mailbox_.write(latest_pose_);

    assembler_.set_lidar_extrinsics(
        config::geometry::lidar_pose.x_m,
        config::geometry::lidar_pose.y_m,
        config::geometry::lidar_pose.yaw_rad,
        1.0f);

    control::primitive_config pcfg{};
    pcfg.track_width_m = config::geometry::wheel_track_m;
    pcfg.max_linear_mps = config::tuning::max_wheel_speed_mps;
    pcfg.max_angular_radps = k_default_max_angular_radps;
    pcfg.linear_accel_mps2 = config::tuning::max_accel_mps2;
    pcfg.angular_accel_radps2 = 4.00f;
    pcfg.dist_tolerance_m = 0.06f;
    pcfg.yaw_tolerance_rad = 0.05f;
    pcfg.lookahead_m = core::clamp_float(
        cfg_.lookahead_m,
        control::path_follower::k_min_lookahead_m,
        control::path_follower::k_max_lookahead_m);
    pcfg.default_timeout_us = 30000000ULL;
    primitives_.set_config(pcfg);

    governor_.set_limits(
        k_default_stop_dist_m,
        k_default_caution_dist_m,
        config::tuning::max_wheel_speed_mps,
        cfg_.heartbeat_timeout_us);
    governor_.clear_stop_latch();

    perception::init_occupancy(
        raw_map_,
        -0.5f,
        -1.0f,
        k_default_cell_size_m,
        config::geometry::trial1_grid_cols,
        config::geometry::trial1_grid_rows);
    perception::inflate_occupancy(
        raw_map_, inflated_map_, config::geometry::trial1_obstacle_inflation_m);

    core::map_snapshot& slot_map = map_buf_.acquire_write();
    slot_map = inflated_map_;
    map_buf_.publish();

    std::memset(sonars_, 0, sizeof(sonars_));
    for (size_t i = 0u; i < config::geometry::sonar_count; ++i) {
        sonars_[i].sensor_id = static_cast<uint8_t>(i);
        sonars_[i].status = core::sample_status::stale;
    }

    last_obs_ = perception::build_obstacle_summary(nullptr, sonars_, clock_.now_us(), 0u);
    active_plan_ = planning::astar_result{};
    has_plan_ = false;
    used_gap_fallback_ = false;
    goal_reached_ = false;
    ticks_completed_ = 0u;
    replans_completed_ = 0u;

    const uint64_t now = clock_.now_us();
    last_heartbeat_us_ = now;
    last_replan_us_ = 0ULL;
    primitives_.start_stop(now);
    initialized_ = true;

    plan_route(now);
    return true;
}

void trial1_runner::submit_lidar_sector(const core::lidar_sector& sector) noexcept {
    if (!initialized_) {
        return;
    }

    perception::assembled_point pts[config::tuning::max_sector_points]{};
    float xs[config::tuning::max_sector_points]{};
    float ys[config::tuning::max_sector_points]{};
    bool valid[config::tuning::max_sector_points]{};

    const size_t n_pts = assembler_.assemble_sector(
        sector, history_, pts, config::tuning::max_sector_points);

    for (size_t i = 0u; i < n_pts; ++i) {
        if (!pts[i].valid) {
            xs[i] = 0.0f;
            ys[i] = 0.0f;
            valid[i] = false;
            continue;
        }
        core::pose p_at{};
        if (!history_.sample_at(pts[i].timestamp_us, p_at)) {
            p_at = latest_pose_;
        }
        const float cy = std::cos(p_at.angle_rad);
        const float sy = std::sin(p_at.angle_rad);
        xs[i] = p_at.x_m + pts[i].x_robot_m * cy - pts[i].y_robot_m * sy;
        ys[i] = p_at.y_m + pts[i].x_robot_m * sy + pts[i].y_robot_m * cy;
        valid[i] = true;
    }

    perception::update_occupancy_from_lidar(
        raw_map_,
        xs,
        ys,
        valid,
        n_pts,
        latest_pose_.x_m,
        latest_pose_.y_m,
        config::geometry::lidar_pose.x_m,
        config::geometry::lidar_pose.y_m,
        latest_pose_.angle_rad);

    last_obs_ = perception::build_obstacle_summary(
        &sector, sonars_, clock_.now_us(), ticks_completed_);
}

void trial1_runner::submit_sonar_sample(const core::sonar_sample& sample) noexcept {
    if (!initialized_ || sample.sensor_id >= config::geometry::sonar_count) {
        return;
    }
    sonars_[sample.sensor_id] = sample;
    perception::update_occupancy_from_sonar(raw_map_, sample, latest_pose_);
    last_obs_ = perception::build_obstacle_summary(
        nullptr, sonars_, clock_.now_us(), sample.seq);
}

void trial1_runner::heartbeat(uint64_t now_us) noexcept {
    last_heartbeat_us_ = now_us;
}

void trial1_runner::plan_route(uint64_t now_us) noexcept {
    perception::inflate_occupancy(
        raw_map_, inflated_map_, config::geometry::trial1_obstacle_inflation_m);

    core::map_snapshot& slot_map = map_buf_.acquire_write();
    slot_map = inflated_map_;
    map_buf_.publish();

    active_plan_ = planning::plan_astar_bounded(
        inflated_map_,
        latest_pose_.x_m,
        latest_pose_.y_m,
        cfg_.goal_x_m,
        cfg_.goal_y_m,
        cfg_.max_astar_nodes);

    last_replan_us_ = now_us;
    replans_completed_ += 1u;

    if (active_plan_.found && active_plan_.path_len > 0u) {
        has_plan_ = true;
        used_gap_fallback_ = false;
        primitives_.start_follow_path(
            active_plan_.path_x,
            active_plan_.path_y,
            active_plan_.path_len,
            cfg_.cruise_speed_mps,
            now_us);
    } else {
        float fb_x = cfg_.goal_x_m;
        float fb_y = cfg_.goal_y_m;
        planning::plan_gap_fallback(
            latest_pose_,
            last_obs_,
            sonars_,
            cfg_.goal_x_m,
            cfg_.goal_y_m,
            cfg_.lookahead_m * 1.5f,
            fb_x,
            fb_y);
        fallback_path_x_[0] = latest_pose_.x_m;
        fallback_path_y_[0] = latest_pose_.y_m;
        fallback_path_x_[1] = fb_x;
        fallback_path_y_[1] = fb_y;
        has_plan_ = true;
        used_gap_fallback_ = true;
        primitives_.start_follow_path(
            fallback_path_x_,
            fallback_path_y_,
            2u,
            cfg_.cruise_speed_mps * 0.7f,
            now_us);
    }
}

trial1_tick_telemetry trial1_runner::step(float dt_s,
                                          const core::wheel_sample& wheels,
                                          const core::imu_sample& imu) noexcept {
    trial1_tick_telemetry out{};
    if (!initialized_) {
        return out;
    }

    const uint64_t now_us = clock_.now_us();
    latest_pose_ = estimator_.step(dt_s, wheels, imu, nullptr, now_us);
    history_.push(latest_pose_);
    pose_mailbox_.write(latest_pose_);

    const float dx_goal = cfg_.goal_x_m - latest_pose_.x_m;
    const float dy_goal = cfg_.goal_y_m - latest_pose_.y_m;
    const float dist_goal = std::sqrt(dx_goal * dx_goal + dy_goal * dy_goal);
    if (dist_goal <= 0.06f) {
        goal_reached_ = true;
        primitives_.start_stop(now_us);
    } else if (!goal_reached_) {
        const bool due_replan =
            (last_replan_us_ == 0ULL) ||
            (now_us >= last_replan_us_ && (now_us - last_replan_us_) >= cfg_.replan_period_us);
        if (due_replan) {
            plan_route(now_us);
        }
    }

    const control::primitive_output prim_out = primitives_.step(latest_pose_, dt_s, now_us);
    const core::wheel_target governed = governor_.filter_target(
        prim_out.target,
        latest_pose_,
        last_obs_,
        sonars_,
        now_us,
        last_heartbeat_us_,
        &last_gov_status_);

    ticks_completed_ += 1u;

    out.current_pose = latest_pose_;
    out.desired_target = prim_out.target;
    out.governed_target = governed;
    out.gov_status = last_gov_status_;
    out.prim_status = prim_out.status;
    out.path_len = has_plan_ ? (used_gap_fallback_ ? 2u : active_plan_.path_len) : 0u;
    out.used_gap_fallback = used_gap_fallback_;
    out.goal_reached = goal_reached_;
    return out;
}

bool trial1_runner::save_progress(const char* key) noexcept {
    if (store_ == nullptr || key == nullptr || key[0] == '\0') {
        return false;
    }
    trial1_persisted_state st{};
    st.magic = k_t1_state_magic;
    st.version = k_t1_state_version;
    st.ticks_completed = ticks_completed_;
    st.replans_completed = replans_completed_;
    st.goal_reached = goal_reached_;
    st.crc32 = compute_state_crc(st);
    return store_->save_blob(key, &st, sizeof(st));
}

bool trial1_runner::load_progress_checked(const char* key, bool& found_out) noexcept {
    found_out = false;
    if (store_ == nullptr || key == nullptr || key[0] == '\0') {
        return false;
    }
    trial1_persisted_state st{};
    if (!store_->load_blob(key, &st, sizeof(st), found_out)) {
        return false;
    }
    if (!found_out) {
        return true;
    }
    if (st.magic != k_t1_state_magic || st.version != k_t1_state_version) {
        return false;
    }
    if (st.crc32 != compute_state_crc(st)) {
        return false;
    }
    ticks_completed_ = st.ticks_completed;
    replans_completed_ = st.replans_completed;
    goal_reached_ = st.goal_reached;
    return true;
}

}  // namespace perabot::hal
