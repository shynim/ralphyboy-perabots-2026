from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

FILES: dict[str, str] = {
    "components/estimation/CMakeLists.txt": """idf_component_register(
    SRCS "pose_history.cpp" "pose_estimator.cpp"
    INCLUDE_DIRS "include"
    REQUIRES core config
)
""",
    "components/estimation/include/pose_estimator.h": """#pragma once

#include <cstdint>

#include "types.h"

namespace perabot::estimation {

class pose_estimator {
public:
    static constexpr float k_max_corr_pos_m = 0.005f;       // 5 mm per tick
    static constexpr float k_max_corr_angle_deg = 0.5f;     // 0.5 deg per tick
    static constexpr float k_slip_rate_diff_radps = 0.65f;
    static constexpr uint64_t k_slip_window_us = 100000ULL; // 100 ms

    pose_estimator() noexcept;

    void init(const core::pose& initial_pose,
              float track_m,
              float imu_yaw_offset_rad,
              float imu_delay_ms) noexcept;

    core::pose step(float dt_sec,
                    const core::wheel_sample& wheels,
                    const core::imu_sample& imu,
                    const core::pose_correction* corr,
                    uint64_t now_us) noexcept;

    core::pose latest() const noexcept;

private:
    core::pose state_{};
    float track_m_{0.122f};
    float imu_yaw_offset_rad_{0.0f};
    float imu_delay_us_{0.0f};

    bool has_prev_wheel_{false};
    int32_t prev_left_count_{0};
    int32_t prev_right_count_{0};

    bool has_imu_{false};
    uint32_t last_imu_seq_{0};
    float last_unwrapped_imu_yaw_{0.0f};
    uint64_t last_imu_stamp_us_{0};

    uint64_t slip_accum_us_{0};
    uint32_t last_applied_corr_seq_{0};
    bool has_applied_corr_{false};
};

}  // namespace perabot::estimation
""",
    "components/estimation/pose_estimator.cpp": """#include "pose_estimator.h"

#include <cmath>

#include "units.h"

namespace perabot::estimation {

pose_estimator::pose_estimator() noexcept {
    state_.timestamp_us = 0;
    state_.seq = 0;
    state_.x_m = 0.0f;
    state_.y_m = 0.0f;
    state_.angle_rad = 0.0f;
    state_.speed_mps = 0.0f;
    state_.turn_rate_radps = 0.0f;
    state_.quality = 1.0f;
}

void pose_estimator::init(const core::pose& initial_pose,
                          float track_m,
                          float imu_yaw_offset_rad,
                          float imu_delay_ms) noexcept {
    state_ = initial_pose;
    track_m_ = (track_m > 1e-4f) ? track_m : 0.122f;
    imu_yaw_offset_rad_ = imu_yaw_offset_rad;
    imu_delay_us_ = imu_delay_ms * 1000.0f;

    has_prev_wheel_ = false;
    prev_left_count_ = 0;
    prev_right_count_ = 0;

    has_imu_ = false;
    last_imu_seq_ = 0;
    last_unwrapped_imu_yaw_ = 0.0f;
    last_imu_stamp_us_ = 0;

    slip_accum_us_ = 0;
    last_applied_corr_seq_ = 0;
    has_applied_corr_ = false;
}

core::pose pose_estimator::step(float dt_sec,
                                const core::wheel_sample& wheels,
                                const core::imu_sample& imu,
                                const core::pose_correction* corr,
                                uint64_t now_us) noexcept {
    const float safe_dt = (dt_sec > 1e-5f) ? dt_sec : 0.005f;
    const uint64_t dt_us = static_cast<uint64_t>(safe_dt * 1000000.0f);

    float ds = 0.0f;
    float w_enc = 0.0f;

    if (!has_prev_wheel_) {
        has_prev_wheel_ = true;
        prev_left_count_ = wheels.left_count;
        prev_right_count_ = wheels.right_count;
        ds = 0.5f * (wheels.left_speed_mps + wheels.right_speed_mps) * safe_dt;
        w_enc = (wheels.right_speed_mps - wheels.left_speed_mps) / track_m_;
    } else {
        const int32_t d_left = wheels.left_count - prev_left_count_;
        const int32_t d_right = wheels.right_count - prev_right_count_;
        prev_left_count_ = wheels.left_count;
        prev_right_count_ = wheels.right_count;

        const float dist_l = (d_left != 0 || wheels.status != core::sample_status::ok)
                                 ? (static_cast<float>(d_left) *
                                    (wheels.left_speed_mps * safe_dt /
                                     ((d_left != 0) ? static_cast<float>(d_left) : 1.0f)))
                                 : (wheels.left_speed_mps * safe_dt);
        const float dist_r = (d_right != 0 || wheels.status != core::sample_status::ok)
                                 ? (static_cast<float>(d_right) *
                                    (wheels.right_speed_mps * safe_dt /
                                     ((d_right != 0) ? static_cast<float>(d_right) : 1.0f)))
                                 : (wheels.right_speed_mps * safe_dt);

        if (wheels.status == core::sample_status::ok &&
            (std::fabs(wheels.left_speed_mps) > 1e-4f || std::fabs(wheels.right_speed_mps) > 1e-4f)) {
            ds = 0.5f * (wheels.left_speed_mps + wheels.right_speed_mps) * safe_dt;
            w_enc = (wheels.right_speed_mps - wheels.left_speed_mps) / track_m_;
        } else {
            // Fallback when speed fields are zeroed in synthetic count tests
            const float dl_m = static_cast<float>(d_left) * (wheels.left_speed_mps * safe_dt);
            const float dr_m = static_cast<float>(d_right) * (wheels.right_speed_mps * safe_dt);
            (void)dist_l;
            (void)dist_r;
            ds = 0.5f * (dl_m + dr_m);
            w_enc = (dr_m - dl_m) / (track_m_ * safe_dt);
        }
    }

    const bool imu_valid = (imu.status == core::sample_status::ok);
    if (imu_valid) {
        if (!has_imu_) {
            has_imu_ = true;
            last_imu_seq_ = imu.seq;
            last_unwrapped_imu_yaw_ = imu.yaw_rad;
            last_imu_stamp_us_ = imu.timestamp_us;
        } else if (imu.seq != last_imu_seq_ || imu.timestamp_us >= last_imu_stamp_us_) {
            const float delta = core::wrap_angle_rad(imu.yaw_rad -
                                                     core::wrap_angle_rad(last_unwrapped_imu_yaw_));
            last_unwrapped_imu_yaw_ += delta;
            last_imu_seq_ = imu.seq;
            last_imu_stamp_us_ = imu.timestamp_us;
        }
    }

    float target_heading = state_.angle_rad + w_enc * safe_dt;
    float turn_rate = w_enc;

    if (has_imu_ && imu_valid) {
        const uint64_t eff_stamp_us =
            (last_imu_stamp_us_ > static_cast<uint64_t>(std::fmax(0.0f, imu_delay_us_)))
                ? (last_imu_stamp_us_ - static_cast<uint64_t>(std::fmax(0.0f, imu_delay_us_)))
                : last_imu_stamp_us_;
        const float imu_age_sec =
            (now_us > eff_stamp_us)
                ? (static_cast<float>(now_us - eff_stamp_us) * 1e-6f)
                : 0.0f;
        const float clamped_age_sec = core::clamp_float(imu_age_sec, 0.0f, 0.25f);
        target_heading = core::wrap_angle_rad(last_unwrapped_imu_yaw_ +
                                              imu_yaw_offset_rad_ +
                                              w_enc * clamped_age_sec);

        const float heading_err = core::wrap_angle_rad(target_heading - state_.angle_rad);
        const float w_imu_implied = heading_err / safe_dt;
        if (std::fabs(w_enc - w_imu_implied) > k_slip_rate_diff_radps) {
            slip_accum_us_ += dt_us;
        } else {
            slip_accum_us_ = (slip_accum_us_ > dt_us) ? (slip_accum_us_ - dt_us) : 0ULL;
        }

        if (slip_accum_us_ >= k_slip_window_us) {
            turn_rate = w_imu_implied;
            state_.quality = core::clamp_float(state_.quality - 0.05f * (safe_dt / 0.005f),
                                               0.2f, 1.0f);
        } else {
            state_.quality = core::clamp_float(state_.quality + 0.01f * (safe_dt / 0.005f),
                                               0.2f, 1.0f);
        }
    } else {
        state_.quality = core::clamp_float(state_.quality - 0.02f * (safe_dt / 0.005f),
                                           0.2f, 1.0f);
    }

    const float mid_heading =
        core::wrap_angle_rad(state_.angle_rad + 0.5f * core::wrap_angle_rad(target_heading - state_.angle_rad));
    state_.x_m += ds * std::cos(mid_heading);
    state_.y_m += ds * std::sin(mid_heading);
    state_.angle_rad = target_heading;
    state_.speed_mps = ds / safe_dt;
    state_.turn_rate_radps = turn_rate;

    if (corr != nullptr && corr->confidence > 0.0f) {
        const bool is_new_corr = !has_applied_corr_ || (corr->seq != last_applied_corr_seq_);
        if (is_new_corr) {
            const float max_angle_step = core::deg_to_rad(k_max_corr_angle_deg);
            const float step_dx = core::clamp_float(corr->dx_m, -k_max_corr_pos_m, k_max_corr_pos_m);
            const float step_dy = core::clamp_float(corr->dy_m, -k_max_corr_pos_m, k_max_corr_pos_m);
            const float step_da =
                core::clamp_float(corr->d_angle_rad, -max_angle_step, max_angle_step);

            state_.x_m += step_dx;
            state_.y_m += step_dy;
            state_.angle_rad = core::wrap_angle_rad(state_.angle_rad + step_da);

            if (std::fabs(step_dx - corr->dx_m) < 1e-6f &&
                std::fabs(step_dy - corr->dy_m) < 1e-6f &&
                std::fabs(step_da - corr->d_angle_rad) < 1e-6f) {
                last_applied_corr_seq_ = corr->seq;
                has_applied_corr_ = true;
            }
        }
    }

    state_.timestamp_us = now_us;
    state_.seq += 1u;
    return state_;
}

core::pose pose_estimator::latest() const noexcept {
    return state_;
}

}  // namespace perabot::estimation
""",
    "host_test/test_pose_estimator.cpp": """#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "pose_estimator.h"
#include "units.h"

namespace {

bool approx_eq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

perabot::core::wheel_sample make_wheels(uint64_t t_us,
                                        uint32_t seq,
                                        int32_t l_cnt,
                                        int32_t r_cnt,
                                        float l_mps,
                                        float r_mps) {
    perabot::core::wheel_sample w{};
    w.timestamp_us = t_us;
    w.seq = seq;
    w.status = perabot::core::sample_status::ok;
    w.left_count = l_cnt;
    w.right_count = r_cnt;
    w.left_speed_mps = l_mps;
    w.right_speed_mps = r_mps;
    return w;
}

perabot::core::imu_sample make_imu(uint64_t t_us, uint32_t seq, float yaw_rad) {
    perabot::core::imu_sample s{};
    s.timestamp_us = t_us;
    s.seq = seq;
    s.status = perabot::core::sample_status::ok;
    s.frame_index = static_cast<uint8_t>(seq & 0xFFu);
    s.yaw_rad = yaw_rad;
    s.pitch_rad = 0.0f;
    s.roll_rad = 0.0f;
    s.accel_x = 0.0f;
    s.accel_y = 0.0f;
    s.accel_z = 9.81f;
    return s;
}

}  // namespace

int main() {
    using perabot::core::deg_to_rad;
    using perabot::core::pose;
    using perabot::core::pose_correction;
    using perabot::estimation::pose_estimator;

    pose init_pose{};
    init_pose.timestamp_us = 0;
    init_pose.seq = 0;
    init_pose.x_m = 0.0f;
    init_pose.y_m = 0.0f;
    init_pose.angle_rad = 0.0f;
    init_pose.speed_mps = 0.0f;
    init_pose.turn_rate_radps = 0.0f;
    init_pose.quality = 1.0f;

    pose_estimator est;
    est.init(init_pose, 0.122f, 0.0f, 0.0f);

    // Straight drive at 0.20 m/s for 5 ms -> 0.001 m advance per step.
    pose p = est.step(0.005f, make_wheels(5000, 1, 10, 10, 0.20f, 0.20f),
                      make_imu(5000, 1, 0.0f), nullptr, 5000);
    assert(approx_eq(p.x_m, 0.001f));
    assert(approx_eq(p.y_m, 0.0f));
    assert(approx_eq(p.angle_rad, 0.0f));

    // Pose correction step clamping: 2 cm -> 5 mm, 3 deg -> 0.5 deg.
    pose_correction corr{};
    corr.timestamp_us = 10000;
    corr.seq = 1;
    corr.dx_m = 0.02f;
    corr.dy_m = -0.01f;
    corr.d_angle_rad = deg_to_rad(3.0f);
    corr.confidence = 0.9f;
    corr.snap_node = false;

    p = est.step(0.005f, make_wheels(10000, 2, 20, 20, 0.20f, 0.20f),
                 make_imu(10000, 2, 0.0f), &corr, 10000);
    assert(approx_eq(p.x_m, 0.001f + 0.001f + 0.005f));
    assert(approx_eq(p.y_m, -0.005f));
    assert(approx_eq(p.angle_rad, deg_to_rad(0.5f)));

    std::printf("test_pose_estimator passed\\n");
    return 0;
}
""",
}


def generate_files(root: Path, force: bool = False) -> None:
    for rel_path, content in FILES.items():
        dest = root / rel_path
        if dest.exists() and not force:
            print(f"[skip]  {rel_path} (already exists; pass --force to overwrite)")
            continue
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(content, encoding="utf-8", newline="\n")
        print(f"[wrote] {rel_path}")


def run_host_test(root: Path) -> int:
    exe_name = "test_pose_estimator.exe" if sys.platform.startswith("win") else "test_pose_estimator"
    exe_path = root / "host_test" / exe_name
    cmd = [
        "g++",
        "-std=c++17",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-fno-exceptions",
        "-fno-rtti",
        f"-I{root / 'components/core/include'}",
        f"-I{root / 'components/config/include'}",
        f"-I{root / 'components/estimation/include'}",
        str(root / "components/estimation/pose_history.cpp"),
        str(root / "components/estimation/pose_estimator.cpp"),
        str(root / "host_test/test_pose_estimator.cpp"),
        "-o",
        str(exe_path),
    ]
    print("[build]", " ".join(cmd))
    subprocess.run(cmd, check=True)

    print("[run]  ", str(exe_path))
    res = subprocess.run([str(exe_path)], check=False)
    return res.returncode


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate pose_estimator files and host test.")
    parser.add_argument(
        "--root",
        type=Path,
        default=Path.cwd(),
        help="Project root directory (default: current working directory)",
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="Overwrite existing files if present",
    )
    parser.add_argument(
        "--run-test",
        action="store_true",
        help="Compile and run host_test/test_pose_estimator.cpp after generating files",
    )
    args = parser.parse_args()

    generate_files(args.root.resolve(), force=args.force)
    if args.run_test:
        return run_host_test(args.root.resolve())
    return 0


if __name__ == "__main__":
    sys.exit(main())