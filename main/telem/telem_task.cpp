// TELEM task (core 0): drains every telem_channel to WiFi (debug build) + UART text, drives the LEDs, reports the
// boot state and confirms an OTA image.
#include <cinttypes>
#include <cstring>

#include "esp_heap_caps.h"
#include "leds.h"

namespace perabot::app {

namespace {
hal::EspRmtPixels s_pixels;  // TELEM only

const char* source_name(uint8_t id) {
    switch (static_cast<core::task_id>(id)) {
        case core::task_id::task_ctrl: return "CTRL";
        case core::task_id::task_sensor_io: return "IO";
        case core::task_id::task_imu: return "IMU";
        case core::task_id::task_lidar: return "LIDAR";
        case core::task_id::task_percept: return "PERCEPT";
        case core::task_id::task_mission: return "PLAN";
        case core::task_id::task_telem: return "TELEM";
        default: return "?";
    }
}

const char* device_name(uint8_t id) {
    switch (static_cast<core::device_id>(id)) {
        case core::device_id::dev_lidar: return "lidar";
        case core::device_id::dev_motors: return "motors";
        case core::device_id::dev_encoders: return "encoders";
        case core::device_id::dev_expander: return "expander";
        case core::device_id::dev_imu: return "imu";
        case core::device_id::dev_sonar_f: return "sonar F";
        case core::device_id::dev_sonar_fl: return "sonar FL";
        case core::device_id::dev_sonar_fr: return "sonar FR";
        case core::device_id::dev_sonar_l: return "sonar L";
        case core::device_id::dev_sonar_r: return "sonar R";
        default: return "device";
    }
}

// UART copy of the slow records, so the bench is readable with no PC tool too.
void print_record(const core::log_record& rec) {
    switch (static_cast<core::telem_record_type>(rec.record_type)) {
        case core::telem_record_type::loop_stats: {
            core::telem_loop_stats st{};
            std::memcpy(&st, rec.payload, sizeof(st));
            if (st.late_count != 0u || st.ring_dropped != 0u) {  // quiet unless something is wrong
                std::printf("%-7s late %" PRIu32 "  dropped %" PRIu32 "  exec max %" PRIu32 " us\n",
                            source_name(rec.source_id), st.late_count, st.ring_dropped, st.max_exec_us);
            }
            break;
        }
        case core::telem_record_type::device_health: {
            core::telem_device_health h{};
            std::memcpy(&h, rec.payload, sizeof(h));
            if (h.state != 0u || h.error_count != 0u) {
                std::printf("  %s %s errors %" PRIu32 " drops %" PRIu32 "\n", device_name(h.dev_id),
                            h.state == 1u ? "DEGRADED" : "FAILED", h.error_count, h.drop_count);
            }
            break;
        }
        case core::telem_record_type::text:
            std::printf("  [%s] %.48s\n", source_name(rec.source_id), reinterpret_cast<const char*>(rec.payload));
            break;
        default:
            break;
    }
}

}  // namespace

void telem_task(void*) {
    core::telem_frame_builder frame;
    uint32_t frame_seq = 0u;
    TickType_t wake = xTaskGetTickCount();
    uint64_t last_link_print_us = 0ull;
    bool confirmed = false;
    bool boot_reported = false;
    // LEDs: RMT set up here so its interrupt is on core 0.
    const bool leds_ok = s_pixels.init(pins::rgb_chain_din_gpio, k_leds);
    std::printf("LEDs on GPIO %d: %s\n", pins::rgb_chain_din_gpio, leds_ok ? "ok" : "RMT init FAILED");
    uint32_t led_test_seen = s_led_test.load();
    uint64_t led_test_start_us = 0ull;  // power-on: LEDs stay off (button 1 short touch = self-test)
    uint32_t led_event_seen = s_led_event.load();
    led_event led_ev = led_event::none;
    uint64_t led_ev_start_us = 0ull;
    uint8_t led_step_printed = 0xFFu;
    hal::rgb8 led_last[k_leds]{};
    bool led_any = false;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(static_cast<uint32_t>(timing::telem_frame_period_us / 1000ull)));
        const uint64_t now_us = s_clock.now_us();

        s_link.poll(now_us);

        // LEDs: the self-test (boot, or button 1), else the bench state. Written only when something changes.
        if (leds_ok) {
            const uint32_t req = s_led_test.load();
            if (req != led_test_seen) {
                led_test_seen = req;
                led_test_start_us = now_us;
                led_step_printed = 0xFFu;
            }
            const uint32_t ev = s_led_event.load();
            if (ev != led_event_seen) {
                led_event_seen = ev;
                led_ev = static_cast<led_event>(ev & 0x0Fu);
                led_ev_start_us = now_us;
            }
            hal::rgb8 px[k_leds]{};
            const uint64_t t = now_us - led_test_start_us;
            const bool testing = led_test_start_us != 0ull && led_test_frame(t, px);
            if (testing) {
                const uint8_t step = (t < 3000000ull) ? 0u : (t < 5400000ull ? 1u : 2u);
                if (step != led_step_printed) {
                    led_step_printed = step;
                    static constexpr const char* k_steps[3] = {
                        "LED test 1/3: index 0 RED, index 1 GREEN, index 2 BLUE (3 s)",
                        "LED test 2/3: all red, green, blue, white (0.6 s each)",
                        "LED test 3/3: white fade up and down"};
                    std::printf("%s\n", k_steps[step]);
                    (void)s_ch_telem.push_text(now_us, step == 0u ? "LED test: 0 red 1 green 2 blue" :
                                                       (step == 1u ? "LED test: all R, G, B, W" : "LED test: white fade"));
                }
            } else {
                led_test_start_us = 0ull;
                led_state_frame(now_us, px);
                if (!s_tasks_ok.load()) px[0] = ((now_us / 100000ull) % 2u == 0u) ? hal::rgb8{k_led_max, 0, 0} : hal::rgb8{0, 0, 0};
                if (led_ev != led_event::none && !led_event_frame(led_ev, now_us - led_ev_start_us, px[0])) {
                    led_ev = led_event::none;
                }
            }
            bool changed = !led_any;
            for (size_t i = 0u; i < k_leds; ++i) {
                changed = changed || px[i].r != led_last[i].r || px[i].g != led_last[i].g || px[i].b != led_last[i].b;
            }
            if (changed) {
                led_any = s_pixels.write_pixels(px, k_leds);
                for (size_t i = 0u; i < k_leds; ++i) led_last[i] = px[i];
            }
        }

        // Boot report once (the dashboard log shows whether every task exists and the internal RAM left).
        if (!boot_reported && now_us >= 3000000ull) {
            boot_reported = true;
            char line[64];
            std::snprintf(line, sizeof(line), "boot: %s, iram %u free, blk %u",
                          s_tasks_ok.load() ? "tasks ok" : "TASK MISSING",
                          static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                          static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
            (void)s_ch_telem.push_text(now_us, line);
        }
        // An uploaded image confirms itself once it has shown it can take the next upload (and ran 10 s).
        if (!confirmed && s_ota.running() && s_link.has_ip() && now_us >= 10000000ull) {
            confirmed = true;
            const bool was_pending = hal::ota_running_info().pending_verify;
            if (hal::ota_mark_valid() && was_pending) {
                (void)s_ch_telem.push_text(now_us, "OTA: new image confirmed");
            }
        }
        const bool sending = s_link_ok && s_link.peer_ready();

        uint32_t dropped_total = 0u;
        for (core::telem_channel* ch : s_channels) dropped_total += ch->dropped();
        frame.begin(frame_seq, dropped_total);

        bool any = true;
        while (any) {
            any = false;
            for (core::telem_channel* ch : s_channels) {
                core::log_record rec{};
                if (!ch->pop(rec)) continue;
                any = true;
                print_record(rec);
                if (!sending) continue;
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

        if (s_link_ok && now_us - last_link_print_us >= 5000000ull) {
            last_link_print_us = now_us;
            std::printf("wifi: %s  lidar rpm %" PRIu32 ".%" PRIu32 "\n",
                        s_link.peer_ready() ? "PC connected (logging)"
                                            : (s_link.has_ip() ? "waiting for the dashboard" : "joining"),
                        s_lidar_rpm_x10.load() / 10u, s_lidar_rpm_x10.load() % 10u);
        }
        std::fflush(stdout);
    }
}
}  // namespace perabot::app
