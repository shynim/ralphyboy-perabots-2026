#!/usr/bin/env python3
"""Generator for Phase 3 Step 3D (Trial 1 HAL + Phase 2 pipeline slice) and host test."""

import argparse
import subprocess
import sys
from pathlib import Path

FILES = {
    "components/hal/include/trial1_runner.h": r"""#pragma once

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
""",
    "components/hal/trial1_runner.cpp": r"""#include "trial1_runner.h"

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
""",
    "host_test/test_hal_3d_trial1.cpp": r"""#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "clock.h"
#include "nvs.h"
#include "trial1_runner.h"

namespace {

class RamStore final : public perabot::hal::Store {
public:
    bool init(const char* ns_name) override {
        if (ns_name == nullptr || ns_name[0] == '\0' || std::strlen(ns_name) >= sizeof(ns_)) {
            return false;
        }
        std::strcpy(ns_, ns_name);
        has_blob_ = false;
        len_ = 0u;
        return true;
    }

    bool save_blob(const char* key, const void* data, size_t len) override {
        if (ns_[0] == '\0' || key == nullptr || key[0] == '\0' || data == nullptr ||
            len == 0u || len > sizeof(buf_)) {
            return false;
        }
        std::strcpy(key_, key);
        std::memcpy(buf_, data, len);
        len_ = len;
        has_blob_ = true;
        return true;
    }

    bool load_blob(const char* key, void* data, size_t len, bool& found_out) override {
        found_out = false;
        if (ns_[0] == '\0' || key == nullptr || key[0] == '\0' || data == nullptr || len == 0u) {
            return false;
        }
        if (!has_blob_ || std::strcmp(key_, key) != 0) {
            return true;
        }
        if (len != len_) {
            return false;
        }
        std::memcpy(data, buf_, len);
        found_out = true;
        return true;
    }

private:
    char ns_[16]{};
    char key_[16]{};
    uint8_t buf_[128]{};
    size_t len_{0u};
    bool has_blob_{false};
};

void test_trial1_runner_end_to_end() {
    perabot::hal::TestClock clk(1000000ULL);
    RamStore store;
    assert(store.init("perabot_t1"));

    perabot::hal::trial1_runner runner(clk, &store);
    perabot::core::pose start{};
    start.timestamp_us = clk.now_us();
    start.x_m = 0.0f;
    start.y_m = 0.0f;
    start.angle_rad = 0.0f;
    start.quality = 1.0f;

    perabot::hal::trial1_goal_config cfg{};
    cfg.goal_x_m = 0.60f;
    cfg.goal_y_m = 0.00f;
    cfg.cruise_speed_mps = 0.25f;
    cfg.lookahead_m = 0.10f;
    cfg.max_astar_nodes = 400u;
    cfg.replan_period_us = 250000ULL;
    cfg.heartbeat_timeout_us = 500000ULL;

    assert(runner.init(start, cfg));
    assert(runner.replans_completed() == 1u);

    perabot::core::lidar_sector sec{};
    sec.start_time_us = clk.now_us();
    sec.end_time_us = clk.now_us() + 5000ULL;
    sec.point_count = 2u;
    sec.packet_count = 0u;
    sec.rpm = 300.0f;
    sec.range_m[0] = 1.20f;
    sec.angle_rad[0] = 0.0f;
    sec.flags[0] = 0x01u;
    sec.range_m[1] = 1.30f;
    sec.angle_rad[1] = 0.20f;
    sec.flags[1] = 0x01u;
    runner.submit_lidar_sector(sec);

    perabot::core::sonar_sample sonar_front{};
    sonar_front.timestamp_us = clk.now_us();
    sonar_front.seq = 1u;
    sonar_front.sensor_id = 0u;
    sonar_front.range_m = 1.15f;
    sonar_front.status = perabot::core::sample_status::ok;
    runner.submit_sonar_sample(sonar_front);

    perabot::core::wheel_sample wheels{};
    wheels.status = perabot::core::sample_status::ok;
    wheels.left_speed_mps = 0.25f;
    wheels.right_speed_mps = 0.25f;

    perabot::core::imu_sample imu{};
    imu.status = perabot::core::sample_status::ok;
    imu.yaw_rad = 0.0f;

    const float dt = 0.02f;
    for (int step_idx = 0; step_idx < 140; ++step_idx) {
        clk.advance_us(20000ULL);
        runner.heartbeat(clk.now_us());
        wheels.left_count += 10;
        wheels.right_count += 10;
        imu.seq += 1u;
        imu.timestamp_us = clk.now_us();

        const auto telem = runner.step(dt, wheels, imu);
        assert(telem.governed_target.left_speed_mps >= 0.0f);
        assert(telem.governed_target.right_speed_mps >= 0.0f);
        if (telem.goal_reached) {
            break;
        }
    }

    assert(runner.goal_reached());
    assert(runner.ticks_completed() > 0u);
    assert(runner.save_progress("t1_prog"));

    perabot::hal::trial1_runner restored(clk, &store);
    assert(restored.init(start, cfg));
    bool found = false;
    assert(restored.load_progress_checked("t1_prog", found));
    assert(found);
    assert(restored.goal_reached());
    assert(restored.ticks_completed() == runner.ticks_completed());
}

void test_stale_heartbeat_stops_motion() {
    perabot::hal::TestClock clk(5000000ULL);
    perabot::hal::trial1_runner runner(clk, nullptr);

    perabot::core::pose start{};
    start.timestamp_us = clk.now_us();
    start.quality = 1.0f;

    perabot::hal::trial1_goal_config cfg{};
    cfg.goal_x_m = 1.0f;
    cfg.goal_y_m = 0.0f;
    cfg.cruise_speed_mps = 0.25f;
    cfg.lookahead_m = 0.10f;
    cfg.max_astar_nodes = 400u;
    cfg.replan_period_us = 250000ULL;
    cfg.heartbeat_timeout_us = 200000ULL;

    assert(runner.init(start, cfg));
    clk.advance_us(300000ULL);

    perabot::core::wheel_sample wheels{};
    wheels.status = perabot::core::sample_status::ok;
    perabot::core::imu_sample imu{};
    imu.status = perabot::core::sample_status::ok;

    const auto telem = runner.step(0.01f, wheels, imu);
    assert(telem.gov_status.heartbeat_stale);
    assert(std::fabs(telem.governed_target.left_speed_mps) < 1e-5f);
    assert(std::fabs(telem.governed_target.right_speed_mps) < 1e-5f);
}

}  // namespace

int main() {
    test_trial1_runner_end_to_end();
    test_stale_heartbeat_stops_motion();
    std::printf("PASS: test_hal_3d_trial1\n");
    return 0;
}
""",
}


def write_files(root: Path, force: bool) -> None:
    for rel_path, content in FILES.items():
        dest = root / rel_path
        dest.parent.mkdir(parents=True, exist_ok=True)
        if dest.exists() and not force:
            print(f"SKIP existing (use --force): {dest}")
            continue
        dest.write_text(content, encoding="utf-8", newline="\n")
        print(f"WROTE: {dest}")


def run_host_test(root: Path) -> int:
    exe_path = root / "host_test" / "test_hal_3d_trial1.exe"
    cmd = [
        "g++",
        "-std=c++17",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-fno-exceptions",
        "-fno-rtti",
        "-Icomponents/core/include",
        "-Icomponents/config/include",
        "-Icomponents/hal/include",
        "-Icomponents/estimation/include",
        "-Icomponents/perception/include",
        "-Icomponents/control/include",
        "-Icomponents/planning/include",
        "components/hal/clock.cpp",
        "components/hal/nvs.cpp",
        "components/hal/trial1_runner.cpp",
        "components/estimation/pose_history.cpp",
        "components/estimation/pose_estimator.cpp",
        "components/perception/scan_assembler.cpp",
        "components/perception/occupancy.cpp",
        "components/control/path_follower.cpp",
        "components/control/governor.cpp",
        "components/control/primitives.cpp",
        "components/planning/astar.cpp",
        "host_test/test_hal_3d_trial1.cpp",
        "-o",
        str(exe_path),
    ]
    print("Compiling:", " ".join(cmd))
    comp = subprocess.run(cmd, cwd=str(root), check=False)
    if comp.returncode != 0:
        return comp.returncode
    print("Running:", str(exe_path))
    run = subprocess.run([str(exe_path)], cwd=str(root), check=False)
    return run.returncode


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate Step 3D Trial 1 integration files and host test.")
    parser.add_argument("--force", action="store_true", help="Overwrite existing generated files.")
    parser.add_argument("--run-test", action="store_true", help="Compile and run host test binary.")
    args = parser.parse_args()

    root = Path.cwd()
    write_files(root, args.force)
    if args.run_test:
        return run_host_test(root)
    return 0


if __name__ == "__main__":
    sys.exit(main())