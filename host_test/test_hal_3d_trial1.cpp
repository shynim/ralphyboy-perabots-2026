#include <cassert>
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
