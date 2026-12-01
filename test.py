from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

FILES: dict[str, str] = {
    "components/control/CMakeLists.txt": """idf_component_register(
    SRCS "path_follower.cpp" "governor.cpp"
    INCLUDE_DIRS "include"
    REQUIRES core config
)
""",
    "components/control/include/governor.h": """#pragma once

#include <cstddef>
#include <cstdint>

#include "types.h"

namespace perabot::control {

enum class governor_state : uint8_t {
    nominal = 0,
    caution = 1,
    stop = 2
};

struct governor_status {
    governor_state state;
    bool stop_latched;
    bool heartbeat_stale;
    float speed_scale;
    float min_clearance_m;
};

class governor {
public:
    static constexpr float k_default_stop_dist_m = 0.14f;
    static constexpr float k_default_caution_dist_m = 0.35f;
    static constexpr float k_default_max_wheel_mps = 0.55f;
    static constexpr uint64_t k_default_heartbeat_timeout_us = 500000ULL;

    governor() noexcept = default;

    void set_limits(float stop_dist_m,
                    float caution_dist_m,
                    float max_wheel_mps,
                    uint64_t heartbeat_timeout_us) noexcept;

    void clear_stop_latch() noexcept;

    core::wheel_target filter_target(const core::wheel_target& desired,
                                     const core::pose& current_pose,
                                     const core::obstacle_summary& lidar_obs,
                                     const core::sonar_sample sonars[5],
                                     uint64_t now_us,
                                     uint64_t last_heartbeat_us,
                                     governor_status* out_status = nullptr) noexcept;

private:
    float stop_dist_m_{k_default_stop_dist_m};
    float caution_dist_m_{k_default_caution_dist_m};
    float max_wheel_mps_{k_default_max_wheel_mps};
    uint64_t heartbeat_timeout_us_{k_default_heartbeat_timeout_us};
    bool stop_latched_{false};
};

}  // namespace perabot::control
""",
    "components/control/governor.cpp": """#include "governor.h"

#include <cmath>

#include "units.h"

namespace perabot::control {

void governor::set_limits(float stop_dist_m,
                        float caution_dist_m,
                        float max_wheel_mps,
                        uint64_t heartbeat_timeout_us) noexcept {
    stop_dist_m_ = (stop_dist_m > 0.02f) ? stop_dist_m : k_default_stop_dist_m;
    caution_dist_m_ =
        (caution_dist_m > stop_dist_m_ + 0.02f) ? caution_dist_m : (stop_dist_m_ + 0.15f);
    max_wheel_mps_ = (max_wheel_mps > 0.05f) ? max_wheel_mps : k_default_max_wheel_mps;
    heartbeat_timeout_us_ =
        (heartbeat_timeout_us > 0ULL) ? heartbeat_timeout_us : k_default_heartbeat_timeout_us;
}

void governor::clear_stop_latch() noexcept {
    stop_latched_ = false;
}

core::wheel_target governor::filter_target(const core::wheel_target& desired,
                                         const core::pose& current_pose,
                                         const core::obstacle_summary& lidar_obs,
                                         const core::sonar_sample sonars[5],
                                         uint64_t now_us,
                                         uint64_t last_heartbeat_us,
                                         governor_status* out_status) noexcept {
    (void)current_pose;

    float min_clear = 10.0f;
    bool has_reading = false;

    if (lidar_obs.status == core::sample_status::ok) {
        if (std::isfinite(lidar_obs.min_front_range_m) && lidar_obs.min_front_range_m > 0.0f) {
            min_clear = lidar_obs.min_front_range_m;
            has_reading = true;
        }
        for (size_t s = 0u; s < 8u; ++s) {
            if (!lidar_obs.sector_valid[s]) {
                continue;
            }
            const float r = lidar_obs.sector_min_range_m[s];
            if (std::isfinite(r) && r > 0.0f && r < min_clear) {
                min_clear = r;
                has_reading = true;
            }
        }
    }

    if (sonars != nullptr) {
        for (size_t i = 0u; i < 5u; ++i) {
            const core::sonar_sample& sm = sonars[i];
            if (sm.status != core::sample_status::ok || sm.no_echo || sm.stuck) {
                continue;
            }
            if (!std::isfinite(sm.range_m) || sm.range_m <= 0.0f) {
                continue;
            }
            if (sm.range_m < min_clear) {
                min_clear = sm.range_m;
                has_reading = true;
            }
        }
    }

    if (!has_reading) {
        min_clear = caution_dist_m_;
    }

    const bool stale =
        (last_heartbeat_us == 0ULL) ||
        (now_us > last_heartbeat_us && (now_us - last_heartbeat_us) > heartbeat_timeout_us_);

    const bool obstacle_too_close = (min_clear <= stop_dist_m_);
    if (obstacle_too_close) {
        stop_latched_ = true;
    }

    float scale = 1.0f;
    governor_state state = governor_state::nominal;

    if (stale || stop_latched_) {
        scale = 0.0f;
        state = governor_state::stop;
    } else if (min_clear < caution_dist_m_) {
        const float span = caution_dist_m_ - stop_dist_m_;
        const float raw_ratio = (span > 1e-4f) ? ((min_clear - stop_dist_m_) / span) : 0.0f;
        scale = core::clamp_float(raw_ratio, 0.20f, 1.0f);
        state = governor_state::caution;
    }

    core::wheel_target out{};
    out.timestamp_us = (desired.timestamp_us != 0ULL) ? desired.timestamp_us : now_us;
    out.seq = desired.seq;
    out.left_speed_mps =
        core::clamp_float(desired.left_speed_mps * scale, -max_wheel_mps_, max_wheel_mps_);
    out.right_speed_mps =
        core::clamp_float(desired.right_speed_mps * scale, -max_wheel_mps_, max_wheel_mps_);

    if (out_status != nullptr) {
        out_status->state = state;
        out_status->stop_latched = stop_latched_;
        out_status->heartbeat_stale = stale;
        out_status->speed_scale = scale;
        out_status->min_clearance_m = min_clear;
    }

    return out;
}

}  // namespace perabot::control
""",
    "host_test/test_governor.cpp": """#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "governor.h"

namespace {

bool approx_eq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

}  // namespace

int main() {
    using perabot::control::governor;
    using perabot::control::governor_state;
    using perabot::control::governor_status;
    using perabot::core::obstacle_summary;
    using perabot::core::pose;
    using perabot::core::sample_status;
    using perabot::core::sonar_sample;
    using perabot::core::wheel_target;

    governor gov;
    gov.set_limits(0.14f, 0.35f, 0.55f, 500000ULL);

    pose p{};
    p.x_m = 0.50f;
    p.y_m = 0.50f;
    p.angle_rad = 0.0f;

    obstacle_summary obs{};
    obs.status = sample_status::ok;
    obs.min_front_range_m = 1.20f;
    for (size_t i = 0u; i < 8u; ++i) {
        obs.sector_valid[i] = true;
        obs.sector_min_range_m[i] = 1.20f;
    }

    sonar_sample sonars[5]{};
    for (size_t i = 0u; i < 5u; ++i) {
        sonars[i].sensor_id = static_cast<uint8_t>(i);
        sonars[i].status = sample_status::no_echo;
        sonars[i].no_echo = true;
    }

    wheel_target desired{};
    desired.timestamp_us = 100000ULL;
    desired.seq = 1u;
    desired.left_speed_mps = 0.30f;
    desired.right_speed_mps = 0.30f;

    governor_status st{};
    wheel_target cmd = gov.filter_target(desired, p, obs, sonars, 100000ULL, 90000ULL, &st);
    assert(st.state == governor_state::nominal);
    assert(!st.stop_latched);
    assert(!st.heartbeat_stale);
    assert(approx_eq(cmd.left_speed_mps, 0.30f));
    assert(approx_eq(cmd.right_speed_mps, 0.30f));

    obs.min_front_range_m = 0.245f;
    obs.sector_min_range_m[0] = 0.245f;
    cmd = gov.filter_target(desired, p, obs, sonars, 105000ULL, 90000ULL, &st);
    assert(st.state == governor_state::caution);
    assert(cmd.left_speed_mps > 0.0f && cmd.left_speed_mps < 0.30f);

    obs.min_front_range_m = 0.10f;
    obs.sector_min_range_m[0] = 0.10f;
    cmd = gov.filter_target(desired, p, obs, sonars, 110000ULL, 90000ULL, &st);
    assert(st.state == governor_state::stop);
    assert(st.stop_latched);
    assert(approx_eq(cmd.left_speed_mps, 0.0f));
    assert(approx_eq(cmd.right_speed_mps, 0.0f));

    obs.min_front_range_m = 1.20f;
    obs.sector_min_range_m[0] = 1.20f;
    cmd = gov.filter_target(desired, p, obs, sonars, 115000ULL, 90000ULL, &st);
    assert(st.stop_latched);
    assert(approx_eq(cmd.left_speed_mps, 0.0f));

    gov.clear_stop_latch();
    cmd = gov.filter_target(desired, p, obs, sonars, 120000ULL, 90000ULL, &st);
    assert(st.state == governor_state::nominal);
    assert(approx_eq(cmd.left_speed_mps, 0.30f));

    cmd = gov.filter_target(desired, p, obs, sonars, 700000ULL, 90000ULL, &st);
    assert(st.state == governor_state::stop);
    assert(st.heartbeat_stale);
    assert(approx_eq(cmd.left_speed_mps, 0.0f));

    std::printf("test_governor passed\\n");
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


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate governor files and host test.")
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--run-test", action="store_true")
    args = parser.parse_args()

    generate_files(args.root.resolve(), force=args.force)
    if args.run_test:
        exe = args.root.resolve() / "host_test/test_governor.exe"
        subprocess.run(
            [
                "g++",
                "-std=c++17",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-fno-exceptions",
                "-fno-rtti",
                f"-I{args.root.resolve() / 'components/core/include'}",
                f"-I{args.root.resolve() / 'components/config/include'}",
                f"-I{args.root.resolve() / 'components/control/include'}",
                str(args.root.resolve() / "components/control/governor.cpp"),
                str(args.root.resolve() / "host_test/test_governor.cpp"),
                "-o",
                str(exe),
            ],
            check=True,
        )
        return subprocess.run([str(exe)], check=False).returncode
    return 0


if __name__ == "__main__":
    sys.exit(main())