from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

FILES: dict[str, str] = {
    "components/perception/CMakeLists.txt": """idf_component_register(
    SRCS "occupancy.cpp" "scan_assembler.cpp" "deskew.cpp"
    INCLUDE_DIRS "include"
    REQUIRES core config estimation
)
""",
    "components/perception/include/deskew.h": """#pragma once

#include <cstddef>
#include <cstdint>

#include "pose_history.h"
#include "tuning.h"
#include "types.h"

namespace perabot::perception {

struct deskewed_point {
    uint64_t timestamp_us;
    float x_world_m;
    float y_world_m;
    float range_m;
    float bearing_rad;
    uint8_t flags;
    bool valid;
};

class deskew {
public:
    static constexpr size_t k_max_points = config::tuning::max_sector_points;
    static constexpr float k_min_valid_range_m = 0.15f;
    static constexpr float k_max_valid_range_m = 6.00f;

    deskew() noexcept = default;

    void set_lidar_extrinsics(float lidar_x_m,
                              float lidar_y_m,
                              float lidar_yaw_offset_rad,
                              float lidar_dir_sign) noexcept;

    size_t deskew_sector_to_trial_frame(const core::lidar_sector& sector,
                                        const estimation::pose_history& history,
                                        deskewed_point* out_points,
                                        size_t max_out) const noexcept;

    void deskew_sector_to_trial_frame(const core::lidar_sector& sector,
                                      const estimation::pose_history& history,
                                      float* out_x_world,
                                      float* out_y_world,
                                      bool* out_valid,
                                      size_t max_pts) const noexcept;

private:
    float lidar_x_m_{0.010f};
    float lidar_y_m_{0.0f};
    float lidar_yaw_offset_rad_{0.0f};
    float lidar_dir_sign_{1.0f};
};

}  // namespace perabot::perception
""",
    "components/perception/deskew.cpp": """#include "deskew.h"

#include <cmath>

#include "units.h"

namespace perabot::perception {

namespace {

uint64_t estimate_point_time_us(const core::lidar_sector& sector,
                               size_t point_idx,
                               size_t total_points) noexcept {
    if (sector.packet_count > 0) {
        const size_t pkt_idx = point_idx / 4u;
        if (pkt_idx < sector.packet_count && sector.packet_time_us[pkt_idx] > 0) {
            const uint64_t base_us = sector.packet_time_us[pkt_idx];
            const size_t sub_idx = point_idx % 4u;
            if (sector.rpm > 1.0f) {
                const float deg_per_pt = 1.0f;
                const float us_per_deg = 60000000.0f / (sector.rpm * 360.0f);
                const uint64_t sub_offset_us =
                    static_cast<uint64_t>(static_cast<float>(sub_idx) * deg_per_pt * us_per_deg);
                return base_us + sub_offset_us;
            }
            return base_us;
        }
    }

    if (total_points <= 1u || sector.end_time_us <= sector.start_time_us) {
        return sector.start_time_us;
    }

    const uint64_t span_us = sector.end_time_us - sector.start_time_us;
    const float alpha = static_cast<float>(point_idx) / static_cast<float>(total_points - 1u);
    return sector.start_time_us +
           static_cast<uint64_t>(static_cast<long double>(alpha) *
                                 static_cast<long double>(span_us));
}

bool lookup_pose_with_fallback(const estimation::pose_history& history,
                               uint64_t query_us,
                               core::pose& out_pose) noexcept {
    if (history.sample_at(query_us, out_pose)) {
        return true;
    }
    core::pose oldest{};
    core::pose newest{};
    if (!history.oldest(oldest) || !history.newest(newest)) {
        return false;
    }
    if (query_us <= oldest.timestamp_us) {
        out_pose = oldest;
        return true;
    }
    out_pose = newest;
    return true;
}

}  // namespace

void deskew::set_lidar_extrinsics(float lidar_x_m,
                                  float lidar_y_m,
                                  float lidar_yaw_offset_rad,
                                  float lidar_dir_sign) noexcept {
    lidar_x_m_ = lidar_x_m;
    lidar_y_m_ = lidar_y_m;
    lidar_yaw_offset_rad_ = lidar_yaw_offset_rad;
    lidar_dir_sign_ = (lidar_dir_sign < 0.0f) ? -1.0f : 1.0f;
}

size_t deskew::deskew_sector_to_trial_frame(const core::lidar_sector& sector,
                                            const estimation::pose_history& history,
                                            deskewed_point* out_points,
                                            size_t max_out) const noexcept {
    if (out_points == nullptr || max_out == 0) {
        return 0;
    }

    const size_t count =
        (static_cast<size_t>(sector.point_count) < max_out)
            ? static_cast<size_t>(sector.point_count)
            : max_out;

    size_t valid_count = 0;
    for (size_t i = 0; i < count; ++i) {
        deskewed_point& pt = out_points[i];
        pt.timestamp_us = estimate_point_time_us(sector, i, count);
        pt.range_m = sector.range_m[i];
        pt.bearing_rad = core::wrap_angle_rad(lidar_dir_sign_ * sector.angle_rad[i] +
                                              lidar_yaw_offset_rad_);
        pt.flags = sector.flags[i];
        pt.x_world_m = 0.0f;
        pt.y_world_m = 0.0f;
        pt.valid = false;

        const bool flag_invalid = ((pt.flags & 0x80u) != 0u);
        const bool range_ok = (pt.range_m >= k_min_valid_range_m) &&
                              (pt.range_m <= k_max_valid_range_m) &&
                              std::isfinite(pt.range_m);
        if (flag_invalid || !range_ok) {
            continue;
        }

        core::pose pose_at_pt{};
        if (!lookup_pose_with_fallback(history, pt.timestamp_us, pose_at_pt)) {
            continue;
        }

        const float x_lidar = pt.range_m * std::cos(pt.bearing_rad);
        const float y_lidar = pt.range_m * std::sin(pt.bearing_rad);

        const float cos_off = std::cos(lidar_yaw_offset_rad_);
        const float sin_off = std::sin(lidar_yaw_offset_rad_);
        const float x_robot = lidar_x_m_ + (x_lidar * cos_off - y_lidar * sin_off);
        const float y_robot = lidar_y_m_ + (x_lidar * sin_off + y_lidar * cos_off);

        const float cos_yaw = std::cos(pose_at_pt.angle_rad);
        const float sin_yaw = std::sin(pose_at_pt.angle_rad);
        pt.x_world_m = pose_at_pt.x_m + (x_robot * cos_yaw - y_robot * sin_yaw);
        pt.y_world_m = pose_at_pt.y_m + (x_robot * sin_yaw + y_robot * cos_yaw);
        pt.valid = true;
        ++valid_count;
    }

    return valid_count;
}

void deskew::deskew_sector_to_trial_frame(const core::lidar_sector& sector,
                                          const estimation::pose_history& history,
                                          float* out_x_world,
                                          float* out_y_world,
                                          bool* out_valid,
                                          size_t max_pts) const noexcept {
    if (out_x_world == nullptr || out_y_world == nullptr || out_valid == nullptr || max_pts == 0) {
        return;
    }

    const size_t count =
        (static_cast<size_t>(sector.point_count) < max_pts)
            ? static_cast<size_t>(sector.point_count)
            : max_pts;

    for (size_t i = 0; i < count; ++i) {
        out_x_world[i] = 0.0f;
        out_y_world[i] = 0.0f;
        out_valid[i] = false;

        const float range_m = sector.range_m[i];
        const uint8_t flags = sector.flags[i];
        const bool flag_invalid = ((flags & 0x80u) != 0u);
        const bool range_ok = (range_m >= k_min_valid_range_m) &&
                              (range_m <= k_max_valid_range_m) &&
                              std::isfinite(range_m);
        if (flag_invalid || !range_ok) {
            continue;
        }

        const uint64_t pt_time_us = estimate_point_time_us(sector, i, count);
        core::pose pose_at_pt{};
        if (!lookup_pose_with_fallback(history, pt_time_us, pose_at_pt)) {
            continue;
        }

        const float bearing = core::wrap_angle_rad(lidar_dir_sign_ * sector.angle_rad[i] +
                                                   lidar_yaw_offset_rad_);
        const float x_lidar = range_m * std::cos(bearing);
        const float y_lidar = range_m * std::sin(bearing);

        const float cos_off = std::cos(lidar_yaw_offset_rad_);
        const float sin_off = std::sin(lidar_yaw_offset_rad_);
        const float x_robot = lidar_x_m_ + (x_lidar * cos_off - y_lidar * sin_off);
        const float y_robot = lidar_y_m_ + (x_lidar * sin_off + y_lidar * cos_off);

        const float cos_yaw = std::cos(pose_at_pt.angle_rad);
        const float sin_yaw = std::sin(pose_at_pt.angle_rad);
        out_x_world[i] = pose_at_pt.x_m + (x_robot * cos_yaw - y_robot * sin_yaw);
        out_y_world[i] = pose_at_pt.y_m + (x_robot * sin_yaw + y_robot * cos_yaw);
        out_valid[i] = true;
    }
}

}  // namespace perabot::perception
""",
    "host_test/test_deskew.cpp": """#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "deskew.h"
#include "pose_history.h"
#include "units.h"

namespace {

bool approx_eq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

perabot::core::pose make_pose(uint64_t t_us, uint32_t seq, float x, float y, float yaw) {
    perabot::core::pose p{};
    p.timestamp_us = t_us;
    p.seq = seq;
    p.x_m = x;
    p.y_m = y;
    p.angle_rad = yaw;
    p.speed_mps = 0.2f;
    p.turn_rate_radps = 0.0f;
    p.quality = 1.0f;
    return p;
}

}  // namespace

int main() {
    using perabot::core::k_half_pi;
    using perabot::core::lidar_sector;
    using perabot::estimation::pose_history;
    using perabot::perception::deskew;
    using perabot::perception::deskewed_point;

    pose_history hist;
    // Pose at 100,000 us: x = 0.20, y = 0.10, yaw = 0 rad
    hist.push(make_pose(100000ULL, 1, 0.20f, 0.10f, 0.0f));
    // Pose at 120,000 us: x = 0.40, y = 0.10, yaw = +90 deg
    hist.push(make_pose(120000ULL, 2, 0.40f, 0.10f, k_half_pi));

    lidar_sector sec{};
    sec.start_time_us = 100000ULL;
    sec.end_time_us = 120000ULL;
    sec.rpm = 300.0f;
    sec.point_count = 3;
    sec.packet_count = 0;  // Use start_time_us..end_time_us interpolation

    // Point 0 at t = 100,000 us: range 1.00 m ahead -> x_robot = 1.01, y_robot = 0.0 -> world (1.21, 0.10)
    sec.range_m[0] = 1.00f;
    sec.angle_rad[0] = 0.0f;
    sec.flags[0] = 0x00u;

    // Point 1 at t = 120,000 us: range 0.50 m ahead -> x_robot = 0.51, y_robot = 0.0, yaw = +90 deg -> world (0.40, 0.61)
    sec.range_m[1] = 0.50f;
    sec.angle_rad[1] = 0.0f;
    sec.flags[1] = 0x00u;

    // Point 2: invalid flag -> invalid
    sec.range_m[2] = 0.80f;
    sec.angle_rad[2] = 0.0f;
    sec.flags[2] = 0x80u;

    deskew dk;
    dk.set_lidar_extrinsics(0.010f, 0.0f, 0.0f, 1.0f);

    deskewed_point pts[3]{};
    const size_t valid_cnt = dk.deskew_sector_to_trial_frame(sec, hist, pts, 3);
    assert(valid_cnt == 2);

    assert(pts[0].valid);
    assert(approx_eq(pts[0].x_world_m, 1.21f));
    assert(approx_eq(pts[0].y_world_m, 0.10f));

    assert(pts[1].valid);
    assert(approx_eq(pts[1].x_world_m, 0.40f));
    assert(approx_eq(pts[1].y_world_m, 0.61f));

    assert(!pts[2].valid);

    std::printf("test_deskew passed\\n");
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
    exe_name = "test_deskew.exe" if sys.platform.startswith("win") else "test_deskew"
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
        f"-I{root / 'components/perception/include'}",
        str(root / "components/estimation/pose_history.cpp"),
        str(root / "components/perception/deskew.cpp"),
        str(root / "host_test/test_deskew.cpp"),
        "-o",
        str(exe_path),
    ]
    print("[build]", " ".join(cmd))
    subprocess.run(cmd, check=True)

    print("[run]  ", str(exe_path))
    res = subprocess.run([str(exe_path)], check=False)
    return res.returncode


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate deskew files and host test.")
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
        help="Compile and run host_test/test_deskew.cpp after generating files",
    )
    args = parser.parse_args()

    generate_files(args.root.resolve(), force=args.force)
    if args.run_test:
        return run_host_test(args.root.resolve())
    return 0


if __name__ == "__main__":
    sys.exit(main())