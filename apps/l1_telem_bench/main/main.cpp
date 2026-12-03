// L1 telemetry bench: WiFi/UDP debug link cost and reliability. Nothing moves.
// CTRL (core 1, 5 ms): ~300 us fake work, sine "wheel" data, ctrl_snapshot every 2nd tick.
// FAKE_IO (core 0, prio of SENSOR_IO, 10 ms): ~200 us fake work, measures how much WiFi delays core 0.
// TELEM (core 0, prio 2): drains the rings, sends frames to tools/telem_rx.py, prints a UART line per second.
//
// Run it twice and compare the UART lines (CTRL/IO max exec, jitter, late):
//   debug build (WiFi on, see sdkconfig.debug) and the normal build (radio not built in).

#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "clock.h"
#include "telem.h"
#include "timing.h"
#include "tuning.h"
#include "types.h"
#include "udp_link.h"

namespace {

namespace timing = perabot::config::timing;
namespace tuning = perabot::config::tuning;
namespace core = perabot::core;
namespace hal = perabot::hal;

constexpr const char* k_tag = "l1_telem";
constexpr uint32_t k_ctrl_period_ms = 5u;
constexpr uint32_t k_io_period_ms = 10u;
constexpr uint64_t k_io_period_us = 10000ull;
constexpr uint64_t k_ctrl_work_us = 300ull;
constexpr uint64_t k_io_work_us = 200ull;
constexpr uint64_t k_ctrl_late_us = 6000ull;
constexpr uint64_t k_io_late_us = 12000ull;

#if defined(CONFIG_PERABOT_TELEM_WIFI)
constexpr const char* k_ssid = CONFIG_PERABOT_TELEM_WIFI_SSID;
constexpr const char* k_password = CONFIG_PERABOT_TELEM_WIFI_PASSWORD;
#else
constexpr const char* k_ssid = "";
constexpr const char* k_password = "";
#endif

hal::EspSystemClock s_clock;
hal::EspUdpLink s_link;
bool s_link_ok = false;

core::telem_channel s_ch_ctrl{core::task_id::task_ctrl};
core::telem_channel s_ch_io{core::task_id::task_sensor_io};
core::telem_channel s_ch_telem{core::task_id::task_telem};
core::telem_channel* const s_channels[] = {&s_ch_ctrl, &s_ch_io, &s_ch_telem};

TickType_t ticks_at_least_one(uint32_t ms) {
    const TickType_t t = pdMS_TO_TICKS(ms);
    return (t > 0) ? t : 1;
}

// Burns CPU like a real loop body would, without sleeping.
float busy_work(uint64_t until_us, float seed) {
    float acc = seed;
    while (s_clock.now_us() < until_us) {
        acc = acc * 0.999f + std::sinf(acc);
    }
    return acc;
}

// Per-task loop health over one stats window; owned by that task only.
struct loop_window {
    uint32_t max_exec_us = 0u;
    uint32_t max_jitter_us = 0u;
    uint32_t late = 0u;
    uint64_t window_start_us = 0ull;

    void record(uint64_t period_us, uint64_t nominal_us, uint64_t late_us, uint64_t exec_us) {
        const uint64_t jitter = (period_us > nominal_us) ? period_us - nominal_us : nominal_us - period_us;
        if (exec_us > max_exec_us) max_exec_us = static_cast<uint32_t>(exec_us);
        if (jitter > max_jitter_us) max_jitter_us = static_cast<uint32_t>(jitter);
        if (period_us > late_us) ++late;
    }

    void publish_if_due(uint64_t now_us, core::telem_channel& ch) {
        if (now_us - window_start_us < timing::telem_stats_period_us) return;
        core::telem_loop_stats st{};
        st.max_exec_us = max_exec_us;
        st.max_jitter_us = max_jitter_us;
        st.late_count = late;
        st.ring_dropped = ch.dropped();
        st.stack_free_bytes = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
        (void)ch.push(now_us, core::telem_record_type::loop_stats, &st, sizeof(st));
        *this = loop_window{};
        window_start_us = now_us;
    }
};

void ctrl_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t tick = 0u;
    float sink = 1.0f;
    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_ctrl_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        sink = busy_work(now_us + k_ctrl_work_us, sink);

        if (++tick % tuning::telem_ctrl_decimation == 0u) {
            // Smooth sines: any gap in the PC plot is a lost frame.
            const float t_s = static_cast<float>(now_us) * 1e-6f;
            core::telem_ctrl_snapshot s{};
            s.target_left_mps = 0.30f * std::sinf(t_s);
            s.target_right_mps = 0.30f * std::cosf(t_s);
            s.meas_left_mps = s.target_left_mps * 0.95f;
            s.meas_right_mps = s.target_right_mps * 0.95f;
            s.duty_left = s.target_left_mps;
            s.duty_right = s.target_right_mps;
            s.yaw_rad = std::fmod(t_s, 6.2831853f);
            s.exec_us = static_cast<uint32_t>(s_clock.now_us() - now_us);
            s.period_us = static_cast<uint32_t>(period_us);
            s.flags = (sink > 1e30f) ? 1u : 0u;  // keeps busy_work from being optimised away
            (void)s_ch_ctrl.push(now_us, core::telem_record_type::ctrl_snapshot, &s, sizeof(s));
        }

        const uint64_t exec_us = s_clock.now_us() - now_us;
        win.record(period_us, timing::ctrl_period_us, k_ctrl_late_us, exec_us);
        win.publish_if_due(now_us, s_ch_ctrl);
    }
}

void fake_io_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;
    float sink = 2.0f;
    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_io_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        sink = busy_work(now_us + k_io_work_us, sink);
        const uint64_t exec_us = s_clock.now_us() - now_us;
        win.record(period_us, k_io_period_us, k_io_late_us, exec_us);
        win.publish_if_due(now_us, s_ch_io);
    }
}

const char* source_name(uint8_t id) {
    switch (static_cast<core::task_id>(id)) {
        case core::task_id::task_ctrl: return "CTRL";
        case core::task_id::task_sensor_io: return "IO";
        case core::task_id::task_telem: return "TELEM";
        default: return "?";
    }
}

// UART copy of every loop_stats record: the on/off comparison works even with no PC tool.
void print_stats(const core::log_record& rec) {
    core::telem_loop_stats st{};
    std::memcpy(&st, rec.payload, sizeof(st));
    std::printf("%-5s exec max %4" PRIu32 " us  jitter max %4" PRIu32 " us  late %" PRIu32 "  dropped %" PRIu32
                "  stack free %" PRIu32,
                source_name(rec.source_id), st.max_exec_us, st.max_jitter_us, st.late_count, st.ring_dropped,
                st.stack_free_bytes);
    if (rec.source_id == static_cast<uint8_t>(core::task_id::task_telem)) {
        std::printf("  | wifi %s rssi %" PRId32 " dBm  frames %" PRIu32 "  send fail %" PRIu32,
                    !s_link_ok ? "not built in" : (s_link.peer_ready() ? "PC connected" : (s_link.has_ip() ? "waiting for PC" : "joining")),
                    st.rssi_dbm, st.frames_sent, st.send_fail);
    }
    std::printf("\n");
}

void telem_task(void*) {
    core::telem_frame_builder frame;
    uint32_t frame_seq = 0u;
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(static_cast<uint32_t>(timing::telem_frame_period_us / 1000ull)));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        s_link.poll(now_us);
        const bool sending = s_link_ok && s_link.peer_ready();

        uint32_t dropped_total = 0u;
        for (core::telem_channel* ch : s_channels) dropped_total += ch->dropped();
        frame.begin(frame_seq, dropped_total);

        // Round-robin so one busy channel cannot starve the others.
        bool any = true;
        while (any) {
            any = false;
            for (core::telem_channel* ch : s_channels) {
                core::log_record rec{};
                if (!ch->pop(rec)) continue;
                any = true;
                if (rec.record_type == static_cast<uint8_t>(core::telem_record_type::loop_stats)) {
                    print_stats(rec);
                }
                if (!sending) continue;  // still drain so rings never fill while no PC listens
                if (frame.full()) {
                    const size_t len = frame.finish();
                    (void)s_link.send(frame.data(), len);
                    frame.begin(++frame_seq, dropped_total);
                }
                (void)frame.add(rec);
            }
        }
        if (sending && frame.record_count() > 0u) {
            const size_t len = frame.finish();
            (void)s_link.send(frame.data(), len);
            ++frame_seq;
        }

        const uint64_t exec_us = s_clock.now_us() - now_us;
        win.record(period_us, timing::telem_frame_period_us, timing::telem_frame_period_us * 2ull, exec_us);
        if (now_us - win.window_start_us >= timing::telem_stats_period_us) {
            const hal::udp_link_stats ls = s_link.stats();
            core::telem_loop_stats st{};
            st.max_exec_us = win.max_exec_us;
            st.max_jitter_us = win.max_jitter_us;
            st.late_count = win.late;
            st.ring_dropped = s_ch_telem.dropped();
            st.stack_free_bytes = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
            st.rssi_dbm = ls.rssi_dbm;
            st.frames_sent = ls.frames_sent;
            st.send_fail = ls.send_fail;
            (void)s_ch_telem.push(now_us, core::telem_record_type::loop_stats, &st, sizeof(st));
            win = loop_window{};
            win.window_start_us = now_us;
        }
        std::fflush(stdout);
    }
}

}  // namespace

extern "C" void app_main(void) {
    vTaskDelay(pdMS_TO_TICKS(300));
    s_link_ok = s_link.init(k_ssid, k_password, tuning::telem_udp_port);
    if (s_link_ok) {
        ESP_LOGI(k_tag, "DEBUG build: WiFi telemetry on. Run: python tools/telem_rx.py");
    } else {
#if defined(CONFIG_PERABOT_TELEM_WIFI)
        ESP_LOGE(k_tag, "WiFi init failed (empty SSID in sdkconfig.wifi?). UART stats only.");
#else
        ESP_LOGI(k_tag, "competition build: radio not built in. UART stats only (baseline for comparison).");
#endif
    }

    (void)xTaskCreatePinnedToCore(telem_task, "TELEM", timing::stack_bytes_telem, nullptr, timing::prio_telem,
                                  nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(fake_io_task, "FAKE_IO", timing::stack_bytes_sensor_io, nullptr,
                                  timing::prio_sensor_io, nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(ctrl_task, "CTRL", timing::stack_bytes_ctrl, nullptr, timing::prio_ctrl, nullptr,
                                  timing::core_ctrl);
}
