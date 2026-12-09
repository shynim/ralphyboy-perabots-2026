#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::config::timing {

// ---------------------------------------------------------------------------
// Control loop & FreeRTOS task parameters (240 MHz CPU, 1000 Hz RTOS tick)
// ---------------------------------------------------------------------------
inline constexpr uint64_t ctrl_period_us = 5000ull;       // 200 Hz
inline constexpr uint64_t ctrl_jitter_target_us = 100ull;
inline constexpr uint64_t deadman_period_us = 10000ull;   // 100 Hz check
inline constexpr uint64_t deadman_max_ctrl_age_us = 50000ull;
inline constexpr uint32_t task_wdt_timeout_ms = 1000u;

inline constexpr int core_ctrl = 1;
inline constexpr int core_io_and_mission = 0;

// Higher number = higher FreeRTOS priority (below ESP-IDF timer=22 / IPC=24)
inline constexpr uint32_t prio_supervisor = 21u;
inline constexpr uint32_t prio_ctrl = 20u;
inline constexpr uint32_t prio_sensor_io = 20u;
inline constexpr uint32_t prio_imu = 19u;
inline constexpr uint32_t prio_lidar = 18u;
inline constexpr uint32_t prio_percept = 10u;
inline constexpr uint32_t prio_mission = 8u;
inline constexpr uint32_t prio_telem = 2u;

inline constexpr size_t stack_bytes_ctrl = 4096u;
inline constexpr size_t stack_bytes_supervisor = 3072u;
inline constexpr size_t stack_bytes_sensor_io = 4096u;
inline constexpr size_t stack_bytes_imu = 5120u;  // imu_driver::step keeps 128 timestamped bytes (2 KB) + UART scratch on the stack
inline constexpr size_t stack_bytes_lidar = 4096u;
inline constexpr size_t stack_bytes_percept = 8192u;
inline constexpr size_t stack_bytes_mission = 8192u;
inline constexpr size_t stack_bytes_telem = 4096u;

// Debug telemetry (WiFi/UDP, debug builds only)
inline constexpr uint64_t telem_frame_period_us = 20000ull;    // 50 datagrams/s at most
inline constexpr uint64_t telem_stats_period_us = 1000000ull;  // loop_stats window
inline constexpr uint64_t telem_beacon_period_us = 1000000ull; // "robot here" broadcast while no PC
inline constexpr uint64_t telem_peer_timeout_us = 3000000ull;  // PC hello missing this long -> back to beacons

// ---------------------------------------------------------------------------
// Hardware & bus timing budgets / timeouts (microseconds / milliseconds)
// ---------------------------------------------------------------------------
inline constexpr uint32_t i2c_timeout_ms = 3u;
inline constexpr uint64_t dir_applied_timeout_us = 20000ull;
inline constexpr uint64_t expander_readback_period_us = 100000ull;
inline constexpr uint64_t btn_poll_period_us = 20000ull;      // 50 Hz
inline constexpr uint64_t btn_long_press_us = 1000000ull;     // 1 s
inline constexpr uint64_t btn_cal_hold_us = 2000000ull;       // 2 s
inline constexpr uint64_t qtr_charge_pulse_us = 10ull;
inline constexpr uint64_t qtr_read_period_us = 5000ull;      // one RC read (<= qtr_max_pulse_us) every 5 ms

// Sonars fire one at a time. The range limit (tuning::sonar_max_range_m = 0.60 m) only shortens our own
// listening window (~3.5 ms of echo). The gap between two pings is set by the room: the previous ping keeps
// echoing off walls metres away (HC-SR04 hears up to ~4 m = 23.3 ms of travel). The HC-SR04 datasheet asks
// for 60 ms between pings; 50 ms is the chosen compromise (2x the acoustic minimum, still a usable rate).
inline constexpr uint64_t sonar_ping_gap_min_us = 49000ull;    // hard minimum, trigger to trigger
inline constexpr uint64_t sonar_slot_period_us = 50000ull;     // nominal: first 5 ms SENSOR_IO wake after the minimum
inline constexpr uint64_t sonar_cycle_period_us = 300000ull;   // 6 slots: front every ~150 ms, others every ~300 ms
// Result decided this long after the trigger: echo rise (~0.5 ms incl. the I2C trigger) + 3.5 ms max echo +
// margin. Still high then = nothing within range; never went high = sensor not responding.
inline constexpr uint64_t sonar_decide_after_us = 6500ull;
inline constexpr size_t sonar_schedule_len = 6u;

inline constexpr float lidar_byte_time_us = 86.8f;            // ~1 / (115200 / 10)
inline constexpr uint64_t lidar_silent_restart_us = 300000ull;
inline constexpr uint64_t lidar_silent_fail_us = 2000000ull;
inline constexpr uint64_t imu_silent_warn_us = 50000ull;
inline constexpr uint64_t stall_detect_us = 300000ull;

// ---------------------------------------------------------------------------
// Heartbeat limits, sample staleness & mission progress guards
// ---------------------------------------------------------------------------
inline constexpr uint64_t hb_limit_ctrl_us = 20000ull;
inline constexpr uint64_t hb_limit_imu_us = 50000ull;
inline constexpr uint64_t hb_limit_sensor_io_us = 50000ull;
inline constexpr uint64_t hb_limit_lidar_us = 100000ull;
inline constexpr uint64_t hb_limit_percept_us = 300000ull;
inline constexpr uint64_t hb_limit_mission_us = 500000ull;

inline constexpr uint64_t stale_imu_us = 50000ull;
inline constexpr uint64_t stale_sonar_us = 400000ull;  // > one 300 ms sonar cycle plus a late slot
inline constexpr uint64_t stale_line_us = 10000ull;
inline constexpr uint64_t stale_colour_us = 1000000ull;
inline constexpr uint32_t colour_trace_phase_us = 500000u;  // step 1a settle trace: each LED phase this long
// A colour read (off, R, G, B): each phase waits its settle, then averages. Trace 9 Dec: the LDR rises to 98 % in
// 30-90 ms when the LED lights, but falls slowly (98 % at ~240 ms, still drifting at 500 ms): the off phase (after
// the last read's blue) waits longer. 340 + 3 x 130 = 0.73 s.
inline constexpr uint32_t colour_settle_us = 90000u;
inline constexpr uint32_t colour_off_settle_us = 300000u;
inline constexpr uint32_t colour_avg_us = 40000u;
inline constexpr uint64_t stale_lidar_sector_us = 150000ull;
inline constexpr uint64_t stale_obstacle_summary_us = 200000ull;
inline constexpr uint64_t stale_pose_us = 20000ull;
inline constexpr uint64_t stale_pose_corr_us = 300000ull;
inline constexpr uint64_t stale_motion_result_us = 100000ull;
inline constexpr uint64_t stale_dir_req_us = 20000ull;
inline constexpr uint64_t stale_map_snapshot_us = 500000ull;

inline constexpr uint64_t mission_silence_stop_us = 500000ull;
inline constexpr uint64_t progress_recovery_us = 5000000ull;   // 5 s
inline constexpr uint64_t progress_attempt_fail_us = 15000000ull;  // 15 s
inline constexpr uint64_t tile_led_display_us = 1000000ull;    // 1 s
inline constexpr uint64_t cal_done_led_us = 2000000ull;        // 2 s

}  // namespace perabot::config::timing