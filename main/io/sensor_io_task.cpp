// SENSOR_IO task (core 0): sole I2C owner. dir_request -> MCP23017 port B -> dir_applied, STBY, the 5 sonars
// (one ping at a time) through the spike filter to PERCEPT / CTRL / the START fix, touch buttons 1 and 2.
// Also the ADC + RMT owner: the colour sensor (LDR + LED index 2) and the LED chain (TELEM picks the frame).
#include <cmath>
#include <cstring>

#include "app.h"

namespace perabot::app {

namespace {
perception::sonar_filter s_sonar_filter;  // SENSOR_IO only
hal::EspRmtPixels s_pixels;               // SENSOR_IO only (RMT set up here: its interrupt on core 0)
hal::EspAdcChannel s_ldr;                 // SENSOR_IO only
drivers::colour_driver s_colour;          // SENSOR_IO only
drivers::colour_phase_trace s_trace;      // the finished phase being reported

constexpr const char* k_led_names[5] = {"off", "R", "G", "B", "W"};

// One finished trace phase as TELEM text: a summary, then the readings every 20 ms (7 per line).
void report_trace_phase(uint64_t now_us, const drivers::colour_phase_trace& tr) {
    const drivers::colour_settle s = drivers::colour_settle_of(tr);
    const char* name = k_led_names[static_cast<uint8_t>(tr.led) <= 4u ? static_cast<uint8_t>(tr.led) : 0u];
    char line[80];  // real lines are < 48 (the text record's size)
    std::snprintf(line, sizeof(line), "col %u %s %u>%u t90 %u t98 %u sd %d", tr.index, name, s.start_raw, s.final_raw,
                  s.t90_ms, s.t98_ms, static_cast<int>(std::lround(s.sd_raw)));
    (void)s_ch_io.push_text(now_us, line);
    std::printf("%s\n", line);
    uint16_t vals[7];
    uint8_t nv = 0u;
    uint16_t first_ms = 0u;
    uint16_t next_ms = 0u;
    for (uint16_t i = 0u; i < tr.count; ++i) {
        if (tr.t_ms[i] < next_ms) continue;
        if (nv == 0u) first_ms = next_ms;
        vals[nv++] = tr.raw[i];
        next_ms = static_cast<uint16_t>(next_ms + 20u);
        if (nv == 7u || i + 1u == tr.count) {
            int len = std::snprintf(line, sizeof(line), "cr %u %s %u:", tr.index, name, first_ms);
            for (uint8_t k = 0u; k < nv && len > 0 && len < static_cast<int>(sizeof(line)); ++k) {
                len += std::snprintf(line + len, sizeof(line) - static_cast<size_t>(len), " %u", vals[k]);
            }
            (void)s_ch_io.push_text(now_us, line);
            std::printf("%s\n", line);
            nv = 0u;
        }
    }
}

uint32_t pack(hal::rgb8 c) {
    return (static_cast<uint32_t>(c.r) << 16) | (static_cast<uint32_t>(c.g) << 8) | c.b;
}
hal::rgb8 unpack(uint32_t v) {
    return hal::rgb8{static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v)};
}

// A new sonar result: through the spike filter (sensor pose at the ping's time), to PERCEPT (mapping), to CTRL
// (slow-down / stop / turn guard), and into the START fix while localising (echoes <= 30 cm only: its model).
void take_sonar(const core::sonar_sample& smp, bool collecting) {
    const uint8_t id = smp.sensor_id;
    if (id >= k_sonars) return;
    const bool echo = smp.status == core::sample_status::ok && !smp.no_echo && smp.range_m >= tuning::sonar_min_range_m &&
                      smp.range_m <= tuning::sonar_max_range_m;
    // The pose when the ping was measured (the robot may be turning): sonar_placer needs the true sensor pose.
    core::pose p{};
    if (!s_hist.sample_at(smp.timestamp_us, p)) (void)s_hist.newest(p);
    const auto& sp = geometry::sonar_poses[id];
    const float c = std::cos(p.angle_rad);
    const float s = std::sin(p.angle_rad);
    sonar_ping ping{};
    ping.smp = smp;
    ping.sx_m = p.x_m + c * sp.x_m - s * sp.y_m;
    ping.sy_m = p.y_m + s * sp.x_m + c * sp.y_m;
    ping.axis_rad = p.angle_rad + sp.yaw_rad;
    ping.turn_rate_radps = p.turn_rate_radps;
    const perception::sonar_reading rd =
        s_sonar_filter.update(id, echo ? smp.range_m : NAN, ping.sx_m, ping.sy_m, ping.axis_rad);
    ping.confirmed = rd.confirmed;
    ping.streak = rd.streak;
    (void)s_sonar_ring.push(ping);
    s_sonar_mm[id].store(echo ? static_cast<uint32_t>(std::lround(smp.range_m * 1000.0f)) : 0u);
    s_sonar_streak[id].store(rd.streak);
    s_sonar_ms[id].store(static_cast<uint32_t>(smp.timestamp_us / 1000ull));
    if (!collecting) return;
    const bool fix_echo = echo && smp.range_m <= tuning::sonar_start_fix_max_m;
    portENTER_CRITICAL(&s_sonar_mux);
    if (s_loc_sonar_pings[id] < 255u) ++s_loc_sonar_pings[id];
    if (fix_echo && s_loc_sonar_echoes[id] < k_sonar_keep) {
        s_loc_sonar_m[id][s_loc_sonar_echoes[id]] = smp.range_m;
        ++s_loc_sonar_echoes[id];
    }
    portEXIT_CRITICAL(&s_sonar_mux);
}

}  // namespace

void sensor_io_task(void*) {
    uint32_t last_req_id = 0u;
    bool stby_applied = false;
    bool was_collecting = false;
    uint64_t prev_us = s_clock.now_us();
    uint64_t last_btn_us = 0ull;
    uint8_t last_buttons = 0xFFu;
    uint64_t btn1_since_us = 0ull;
    uint64_t btn1_down_us = 0ull;
    uint64_t btn2_since_us = 0ull;
    bool btn2_held_sent = false;
    bool btn1_held_sent = false;
    bool sonar_was_on = false;
    uint32_t sonar_seq[k_sonars]{};
    loop_window win{};
    win.window_start_us = prev_us;
    (void)s_expander.set_stby(false);  // motors off until a run starts
    s_sonar_filter.reset();
    const bool leds_ok = s_pixels.init(pins::rgb_chain_din_gpio, pins::rgb_chain_count);
    std::printf("LEDs on GPIO %d: %s\n", pins::rgb_chain_din_gpio, leds_ok ? "ok" : "RMT init FAILED");
    const bool ldr_ok = s_ldr.init(1, pins::colour_ldr_adc_channel, pins::colour_ldr_adc_gpio);
    (void)s_colour.init(ldr_ok ? &s_ldr : nullptr);
    std::printf("colour LDR on GPIO %d: %s\n", pins::colour_ldr_adc_gpio, ldr_ok ? "ok" : "ADC init FAILED");
    uint32_t trace_req_seen = s_colour_trace_req.load();
    uint32_t read_req_seen = s_colour_read_req.load();
    bool read_pending = false;
    uint32_t led_written[pins::rgb_chain_count]{};
    bool led_any = false;
    uint8_t line_mode_applied = 0u;  // emitters off from the expander init

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, ticks_at_least_one(k_io_wait_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        core::dir_request req{};
        if (s_dir_req.read(req) && req.req_id != last_req_id) {
            const uint64_t t0 = s_clock.now_us();
            core::dir_applied applied{};
            (void)s_expander.apply_direction(req, applied, t0);
            const uint64_t t1 = s_clock.now_us();
            s_dir_applied.write(applied);
            last_req_id = req.req_id;

            core::telem_dir_event ev{};
            ev.req_id = req.req_id;
            ev.latency_us = (t1 >= req.issue_time_us) ? static_cast<uint32_t>(t1 - req.issue_time_us) : 0u;
            ev.i2c_write_us = static_cast<uint32_t>(t1 - t0);
            ev.left_dir = static_cast<int8_t>(applied.left_dir);
            ev.right_dir = static_cast<int8_t>(applied.right_dir);
            ev.ok = applied.ok ? 1u : 0u;
            (void)s_ch_io.push(now_us, core::telem_record_type::dir_event, &ev, sizeof(ev));
        }

        const bool want = s_stby_want.load();
        if (want != stby_applied && s_expander.set_stby(want)) {
            stby_applied = want;
        }

        // Sonars: one ping at a time on the driver's schedule (F, L, R, F, FL, FR).
        const bool collecting = s_collect.load();
        if (collecting && !was_collecting) {
            portENTER_CRITICAL(&s_sonar_mux);
            std::memset(s_loc_sonar_echoes, 0, sizeof(s_loc_sonar_echoes));
            std::memset(s_loc_sonar_pings, 0, sizeof(s_loc_sonar_pings));
            portEXIT_CRITICAL(&s_sonar_mux);
        }
        was_collecting = collecting;
        const bool sonar_on = s_sonar_on.load();
        if (sonar_on && !sonar_was_on) s_sonar_filter.reset();  // no echoes from the last run
        sonar_was_on = sonar_on;
        if (sonar_on) s_sonars.step(now_us);  // silent until a task is confirmed
        for (uint8_t id = 0u; id < k_sonars; ++id) {
            const core::sonar_sample smp = s_sonars.latest(id);
            if (smp.seq == sonar_seq[id] || smp.timestamp_us == 0ull) continue;
            sonar_seq[id] = smp.seq;
            take_sonar(smp, collecting);
            core::telem_sonar_sample rec{};
            rec.sensor_id = id;
            rec.status = static_cast<uint8_t>(smp.status);
            rec.no_echo = smp.no_echo ? 1u : 0u;
            rec.stuck = smp.stuck ? 1u : 0u;
            rec.range_m = smp.range_m;
            rec.seq = smp.seq;
            (void)s_ch_io.push(now_us, core::telem_record_type::sonar_sample, &rec, sizeof(rec));
        }

        // Touch buttons at 50 Hz. Button 2 (B7): released within 0.6 s = tap (next task), held 1 s = confirm.
        if (now_us - last_btn_us >= timing::btn_poll_period_us) {
            last_btn_us = now_us;
            uint8_t gpiob = 0u;
            if (s_i2c.read_reg(pins::mcp23017_addr, k_mcp_gpiob_reg, &gpiob, 1u)) {
                const uint8_t raw = gpiob & (pins::mcp_btn_task1_bit | pins::mcp_btn_task2_bit);
                const uint8_t touched = pins::mcp_btn_active_high ? raw : static_cast<uint8_t>(~raw & (pins::mcp_btn_task1_bit | pins::mcp_btn_task2_bit));
                const bool first_read = last_buttons == 0xFFu;
                last_buttons = raw;
                if ((touched & pins::mcp_btn_task2_bit) != 0u) {
                    // A finger already on it at power-on is not a press.
                    if (btn2_since_us == 0ull && !first_read) btn2_since_us = now_us;
                    if (btn2_since_us != 0ull && !btn2_held_sent && now_us - btn2_since_us >= k_btn2_hold_us) {
                        btn2_held_sent = true;
                        if ((touched & pins::mcp_btn_task1_bit) == 0u) {  // both down = the slot switch, not a confirm
                            s_btn2_holds.fetch_add(1u);
                            (void)s_ch_io.push_text(now_us, "button 2 held: confirm");
                        }
                    }
                } else {
                    if (btn2_since_us != 0ull && !btn2_held_sent && now_us - btn2_since_us <= k_btn2_tap_max_us) {
                        s_btn2_taps.fetch_add(1u);
                        (void)s_ch_io.push_text(now_us, "button 2 tap");
                    }
                    btn2_since_us = 0ull;
                    btn2_held_sent = false;
                }
                // Button 1 (B6): a tap = next calibration (idle) / the mode's action; held 1 s = confirm the calibration.
                // Both buttons held 3 s while idle boot the other app slot (OTA, no cable).
                if ((touched & pins::mcp_btn_task1_bit) != 0u) {
                    if (btn1_down_us == 0ull && !first_read) btn1_down_us = now_us;
                    if (btn1_down_us != 0ull && !btn1_held_sent && now_us - btn1_down_us >= k_btn2_hold_us) {
                        btn1_held_sent = true;
                        if ((touched & pins::mcp_btn_task2_bit) == 0u) {
                            s_btn1_holds.fetch_add(1u);
                            (void)s_ch_io.push_text(now_us, "button 1 held: confirm");
                        }
                    }
                } else {
                    if (btn1_down_us != 0ull && !btn1_held_sent && now_us - btn1_down_us <= k_btn2_tap_max_us) {
                        s_btn1_taps.fetch_add(1u);
                        (void)s_ch_io.push_text(now_us, "button 1 tap");
                    }
                    btn1_down_us = 0ull;
                    btn1_held_sent = false;
                }
                if (touched == (pins::mcp_btn_task1_bit | pins::mcp_btn_task2_bit) && s_ota_allow.load()) {
                    if (btn1_since_us == 0ull) btn1_since_us = now_us;
                    if (now_us - btn1_since_us >= 3000000ull) {
                        std::printf("both buttons held 3 s: booting the other app slot\n");
                        if (!hal::ota_boot_other_slot()) {
                            (void)s_ch_io.push_text(now_us, "other slot: no valid image");
                            btn1_since_us = now_us + 60000000ull;  // not again for a minute
                        }
                    }
                } else {
                    btn1_since_us = 0ull;
                }
            }
        }

        s_expander.step(now_us);

        // QTR-8RC: reads only while CTRL asks (mode 1 = emitters on, 2 = off: ambient check); A6 = LEDON.
        const uint8_t line_mode = s_line_mode.load();
        if (line_mode != line_mode_applied && s_expander.set_qtr_led(line_mode == 1u)) {
            if (line_mode == 0u) s_line.safe();
            line_mode_applied = line_mode;
        }
        if (line_mode != 0u) {
            s_line.step(now_us);
            core::line_sample ls{};
            if (s_line.take(ls)) s_line_mbox.write(ls);
        }

        // Colour sensor: a trace on request (CTRL, calibration), the LDR read on every pass while it is busy.
        const uint32_t trace_req = s_colour_trace_req.load();
        if (trace_req != trace_req_seen) {
            trace_req_seen = trace_req;
            if (!s_colour.tracing()) {
                s_colour.start_trace(now_us, timing::colour_trace_phase_us);
                (void)s_ch_io.push_text(now_us, "colour trace: off R off G off B off W");
            }
        }
        // A read on request (CTRL: calibration, a dead end); one asked while a trace runs starts after it.
        const uint32_t read_req = s_colour_read_req.load();
        if (read_req != read_req_seen) {
            read_req_seen = read_req;
            read_pending = true;
        }
        if (read_pending && !s_colour.busy()) {
            read_pending = false;
            s_colour.start_read(now_us, timing::colour_off_settle_us, timing::colour_settle_us, timing::colour_avg_us);
        }
        s_colour.step(now_us);
        if (s_colour.take_phase(s_trace)) report_trace_phase(now_us, s_trace);
        {
            core::colour_sample cs{};
            if (s_colour.take_read(cs)) s_colour_mbox.write(cs);
        }

        // LED chain: TELEM's frame, the sensor LED from the colour driver while it is reading.
        if (leds_ok) {
            uint32_t want[pins::rgb_chain_count];
            for (size_t i = 0u; i < pins::rgb_chain_count; ++i) want[i] = s_led_px[i].load();
            if (s_colour.busy()) {
                want[pins::rgb_idx_colour_sensor] = pack(s_colour.led());
            }
            bool changed = !led_any;
            for (size_t i = 0u; i < pins::rgb_chain_count; ++i) changed = changed || want[i] != led_written[i];
            if (changed) {
                hal::rgb8 px[pins::rgb_chain_count];
                for (size_t i = 0u; i < pins::rgb_chain_count; ++i) px[i] = unpack(want[i]);
                led_any = s_pixels.write_pixels(px, pins::rgb_chain_count);
                for (size_t i = 0u; i < pins::rgb_chain_count; ++i) led_written[i] = want[i];
            }
        }

        win.record(period_us, k_io_wait_ms * 1000ull, k_io_late_us, s_clock.now_us() - now_us, true);
        if (win.due(now_us)) {
            push_health(s_ch_io, now_us, s_expander.health());
            for (uint8_t id = 0u; id < k_sonars; ++id) push_health(s_ch_io, now_us, s_sonars.health(id));
            win.publish(now_us, s_ch_io);
        }
    }
}
}  // namespace perabot::app
