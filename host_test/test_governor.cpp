#include <cassert>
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

    std::printf("test_governor passed\n");
    return 0;
}
