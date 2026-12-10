// TELEM task (core 0): drains every telem_channel to WiFi (debug build) + UART text, drives the LEDs, reports the
// boot state and confirms an OTA image.
#include <cinttypes>
#include <cstring>

#include "crc.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "leds.h"

namespace perabot::app {

namespace {

constexpr uint32_t k_clues_magic = 0x314D5A43u;  // "CZM1"
hal::EspNvsStore s_nvs;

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

// ---------------------------------------------------------------- dashboard commands (debug build)
// PBTC from Robot-Dashboard (PROTOCOL.md): the drive calibration parameters (ids 240-247, RAM -> NVS on save)
// and the drive benches. Only while the robot is idle (s_ota_allow): no external commands during a run.
enum : uint8_t {
    k_cmd_get_all = 1, k_cmd_set = 2, k_cmd_save = 3, k_cmd_revert = 4, k_cmd_defaults = 5, k_cmd_abort = 10,
    k_cmd_drive_bench = 14, k_cmd_drive_next = 15,
};
enum : uint8_t { k_ack_ok = 0, k_ack_refused = 1, k_ack_unknown_param = 2, k_ack_range = 3, k_ack_bad = 4,
                 k_ack_busy = 5 };
enum : uint8_t { k_nvs_saved = 0, k_nvs_unchanged = 1, k_nvs_refused = 2, k_nvs_error = 3, k_nvs_loaded = 4 };

struct drive_params {
    drive_cal ram{};         // what CTRL is told to use
    drive_cal saved{};       // what NVS holds (defaults when nothing is stored)
    uint32_t write_count = 0u;
    uint8_t last_result = k_nvs_loaded;
    uint32_t seen_seq[8]{};  // recent command seqs and their acks (a resent command is not applied twice)
    uint8_t seen_cmd[8]{};
    uint8_t seen_res[8]{};
    size_t seen_next = 0u;
};
drive_params s_dp;

void push_ack(uint64_t now_us, uint32_t seq, uint8_t cmd, uint8_t result) {
    core::telem_cmd_ack a{};
    a.req_seq = seq;
    a.cmd = cmd;
    a.result = result;
    (void)s_ch_telem.push(now_us, core::telem_record_type::cmd_ack, &a, sizeof(a));
}

void push_param(uint64_t now_us, size_t i, uint32_t seq, bool refused) {
    core::telem_param_value v{};
    v.param_id = k_drive_param_defs[i].id;
    const float ram = *drive_param(s_dp.ram, i);
    v.flags = static_cast<uint8_t>((ram != *drive_param(s_dp.saved, i) ? 1u : 0u) | (refused ? 2u : 0u));
    v.value = ram;
    v.req_seq = seq;
    v.param_count = k_drive_params;
    (void)s_ch_telem.push(now_us, core::telem_record_type::param_value, &v, sizeof(v));
}

void push_nvs(uint64_t now_us, uint32_t seq) {
    core::telem_nvs_status n{};
    n.blob_crc = drive_cal_crc(s_dp.saved);
    n.blob_version = 1u;
    n.last_result = s_dp.last_result;
    n.ram_crc = drive_cal_crc(s_dp.ram);
    n.dirty = (n.ram_crc != n.blob_crc) ? 1u : 0u;
    n.write_count = s_dp.write_count;
    n.req_seq = seq;
    (void)s_ch_telem.push(now_us, core::telem_record_type::nvs_status, &n, sizeof(n));
}

void use_ram_params() {
    drive_cal_seal(s_dp.ram);
    s_drive_cal_mbox.write(s_dp.ram);
}

// One command -> its effect + ack. nvs_ready: TELEM's store (saves happen here, never in CTRL).
uint8_t run_command(uint64_t now_us, const uint8_t* b, size_t len, bool& nvs_ready) {
    uint32_t seq = 0u;
    uint16_t pid = 0u;
    float value = 0.0f;
    std::memcpy(&seq, b + 4, 4);
    const uint8_t cmd = b[8];
    std::memcpy(&pid, b + 10, 2);
    std::memcpy(&value, b + 12, 4);
    (void)len;
    const bool idle = s_ota_allow.load() && s_drive_bench_kind.load() == 0u;
    switch (cmd) {
        case k_cmd_get_all:
            for (size_t i = 0u; i < k_drive_params; ++i) push_param(now_us, i, seq, false);
            push_nvs(now_us, seq);
            return k_ack_ok;
        case k_cmd_set: {
            const int i = drive_param_index(pid);
            if (i < 0) return k_ack_unknown_param;
            if (!idle) return s_drive_bench_kind.load() != 0u ? k_ack_busy : k_ack_refused;
            const drive_param_def& d = k_drive_param_defs[i];
            if (!(value >= d.min && value <= d.max)) {
                push_param(now_us, static_cast<size_t>(i), seq, true);
                return k_ack_range;
            }
            *drive_param(s_dp.ram, static_cast<size_t>(i)) = value;
            use_ram_params();
            push_param(now_us, static_cast<size_t>(i), seq, false);
            push_nvs(now_us, seq);
            return k_ack_ok;
        }
        case k_cmd_save: {
            if (!idle) {
                s_dp.last_result = k_nvs_refused;
            } else if (drive_cal_crc(s_dp.ram) == drive_cal_crc(s_dp.saved)) {
                s_dp.last_result = k_nvs_unchanged;  // no flash write
            } else {
                drive_cal c = s_dp.ram;
                drive_cal_seal(c);
                const bool ok = (nvs_ready || (nvs_ready = s_nvs.init("perabot"))) &&
                                s_nvs.save_blob("drive_cal", &c, sizeof(c));
                if (ok) {
                    s_dp.saved = c;
                    ++s_dp.write_count;
                }
                s_dp.last_result = ok ? k_nvs_saved : k_nvs_error;
                (void)s_ch_telem.push_text(now_us, ok ? "drive cal: saved to NVS" : "drive cal: NVS save FAILED");
            }
            for (size_t i = 0u; i < k_drive_params; ++i) push_param(now_us, i, seq, false);
            push_nvs(now_us, seq);
            return idle ? k_ack_ok : k_ack_refused;
        }
        case k_cmd_revert:
        case k_cmd_defaults:
            if (!idle) return s_drive_bench_kind.load() != 0u ? k_ack_busy : k_ack_refused;
            s_dp.ram = (cmd == k_cmd_revert) ? s_dp.saved : drive_cal_defaults();
            use_ram_params();
            if (cmd == k_cmd_revert) s_dp.last_result = k_nvs_loaded;
            (void)s_ch_telem.push_text(now_us, cmd == k_cmd_revert ? "drive cal: NVS values in use"
                                                                   : "drive cal: header defaults (not saved)");
            for (size_t i = 0u; i < k_drive_params; ++i) push_param(now_us, i, seq, false);
            push_nvs(now_us, seq);
            return k_ack_ok;
        case k_cmd_abort:
            s_drive_bench_abort.fetch_add(1u);
            return k_ack_ok;
        case k_cmd_drive_bench:
            if (pid != 1u && pid != 2u) return k_ack_bad;
            if (s_drive_bench_kind.load() != 0u) return k_ack_busy;
            if (!s_ota_allow.load() || s_ota.busy()) return k_ack_refused;
            s_drive_bench_req.store(((s_drive_bench_req.load() >> 4) + 1u) << 4 | pid);
            return k_ack_ok;
        case k_cmd_drive_next:
            s_drive_bench_next.fetch_add(1u);
            return k_ack_ok;
        default:
            return k_ack_bad;
    }
}

void handle_command(uint64_t now_us, const uint8_t* b, size_t len, bool& nvs_ready) {
    uint32_t seq = 0u;
    std::memcpy(&seq, b + 4, 4);
    for (size_t k = 0u; k < 8u; ++k) {  // a resend: the cached answer, not applied again
        if (s_dp.seen_seq[k] == seq && seq != 0u) {
            push_ack(now_us, seq, s_dp.seen_cmd[k], s_dp.seen_res[k]);
            return;
        }
    }
    const uint8_t res = run_command(now_us, b, len, nvs_ready);
    s_dp.seen_seq[s_dp.seen_next] = seq;
    s_dp.seen_cmd[s_dp.seen_next] = b[8];
    s_dp.seen_res[s_dp.seen_next] = res;
    s_dp.seen_next = (s_dp.seen_next + 1u) % 8u;
    push_ack(now_us, seq, b[8], res);
}

}  // namespace

void telem_task(void*) {
    core::telem_frame_builder frame;
    uint32_t frame_seq = 0u;
    TickType_t wake = xTaskGetTickCount();
    uint64_t last_link_print_us = 0ull;
    bool confirmed = false;
    bool boot_reported = false;
    // LEDs: TELEM picks the frame, SENSOR_IO owns the chain and writes it (s_led_px).
    uint32_t led_event_seen = s_led_event.load();
    led_event led_ev = led_event::none;
    uint64_t led_ev_start_us = 0ull;
    uint32_t clues_saved = s_clues_save_req.load();
    uint32_t colour_saved = s_colour_save_req.load();
    uint32_t line_saved = s_line_save_req.load();
    uint32_t arm_saved = s_arm_save_req.load();
    bool nvs_ready = s_nvs.init("perabot");
    {  // the colour calibration from the last time (venue light: recalibrate there)
        perception::colour_refs refs{};
        bool found = false;
        const bool ok = nvs_ready && s_nvs.load_blob("colour_refs", &refs, sizeof(refs), found) && found;
        bool valid = false;
        if (ok && refs.magic == perception::k_colour_refs_magic) {
            const uint32_t crc = refs.crc32;
            refs.crc32 = 0u;
            valid = core::crc32(reinterpret_cast<const uint8_t*>(&refs), sizeof(refs)) == crc;
        }
        if (valid) s_colour_refs_mbox.write(refs);
        std::printf("colour calibration: %s\n", valid ? "loaded from NVS" : (found ? "NVS blob invalid" : "none"));
    }
    {  // the line sensor calibration from the last time
        perception::line_calib cal{};
        bool found = false;
        const bool ok = nvs_ready && s_nvs.load_blob("line_cal", &cal, sizeof(cal), found) && found;
        bool valid = false;
        if (ok && cal.magic == perception::k_line_calib_magic) {
            const uint32_t crc = cal.crc32;
            cal.crc32 = 0u;
            valid = core::crc32(reinterpret_cast<const uint8_t*>(&cal), sizeof(cal)) == crc;
        }
        if (valid) s_line_cal_mbox.write(cal);
        std::printf("line calibration: %s\n", valid ? "loaded from NVS" : (found ? "NVS blob invalid" : "none"));
    }
    {  // the arm positions from the last time (none = tuning.h defaults, CTRL fills them in)
        arm_positions arm{};
        bool found = false;
        const bool ok = nvs_ready && s_nvs.load_blob("arm_cal", &arm, sizeof(arm), found) && found;
        bool valid = false;
        if (ok && arm.magic == k_arm_positions_magic) {
            const uint32_t crc = arm.crc32;
            arm.crc32 = 0u;
            valid = core::crc32(reinterpret_cast<const uint8_t*>(&arm), sizeof(arm)) == crc;
        }
        if (valid) s_arm_mbox.write(arm);
        std::printf("arm calibration: %s\n", valid ? "loaded from NVS" : (found ? "NVS blob invalid" : "none"));
    }

    {  // drive calibration (wheels, track, wheel_pi): NVS, else geometry.h / tuning.h. Both builds.
        drive_cal c{};
        bool found = false;
        const bool ok = nvs_ready && s_nvs.load_blob("drive_cal", &c, sizeof(c), found) && found;
        const bool valid = ok && drive_cal_valid(c);
        s_dp.saved = valid ? c : drive_cal_defaults();
        s_dp.ram = s_dp.saved;
        s_drive_cal_mbox.write(s_dp.ram);
        std::printf("drive calibration: %s\n", valid ? "loaded from NVS" : (found ? "NVS blob invalid, defaults" : "defaults"));
    }

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(static_cast<uint32_t>(timing::telem_frame_period_us / 1000ull)));
        const uint64_t now_us = s_clock.now_us();

        s_link.poll(now_us);
        s_pc_alive.store(s_link_ok && s_link.peer_ready());
        {
            uint8_t cmd[hal::EspUdpLink::k_cmd_max_bytes];
            for (size_t len; (len = s_link.take_command(cmd)) != 0u;) handle_command(now_us, cmd, len, nvs_ready);
        }

        // LEDs: the bench state, a setup animation over it (index 0 tasks, 1 calibrations). Written only when something changes.
        {
            const uint32_t ev = s_led_event.load();
            if (ev != led_event_seen) {
                led_event_seen = ev;
                led_ev = static_cast<led_event>(ev & 0x0Fu);
                led_ev_start_us = now_us;
            }
            hal::rgb8 px[k_leds]{};
            led_state_frame(now_us, px);
            if (!s_tasks_ok.load()) px[0] = ((now_us / 100000ull) % 2u == 0u) ? hal::rgb8{k_led_max, 0, 0} : hal::rgb8{0, 0, 0};
            hal::rgb8& ev_px = led_event_on_calib(led_ev) ? px[1] : px[0];  // tasks on 0, calibrations on 1
            if (led_ev != led_event::none && !led_event_frame(led_ev, now_us - led_ev_start_us, ev_px)) {
                led_ev = led_event::none;
            }
            for (size_t i = 0u; i < k_leds; ++i) {
                s_led_px[i].store((static_cast<uint32_t>(px[i].r) << 16) | (static_cast<uint32_t>(px[i].g) << 8) |
                                  px[i].b);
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
        // Trial 2 clues -> NVS (Trial 3 after a restart reads them). Here, not in CTRL: a flash write stalls the caches.
        if (s_clues_save_req.load() != clues_saved) {
            clues_saved = s_clues_save_req.load();
            core::maze_clues c = s_clues;
            c.magic = k_clues_magic;
            c.version = 1u;
            c.crc32 = 0u;
            c.crc32 = core::crc32(reinterpret_cast<const uint8_t*>(&c), sizeof(c));
            const bool ok = (nvs_ready || (nvs_ready = s_nvs.init("perabot"))) && s_nvs.save_blob("maze_clues", &c, sizeof(c));
            char line[48];
            std::snprintf(line, sizeof(line), "clues: %s NVS", ok ? "saved to" : "FAILED to save to");
            (void)s_ch_telem.push_text(now_us, line);
        }
        if (s_colour_save_req.load() != colour_saved) {
            colour_saved = s_colour_save_req.load();
            perception::colour_refs refs{};
            bool ok = s_colour_refs_mbox.read(refs);
            if (ok) {
                refs.magic = perception::k_colour_refs_magic;
                refs.version = 1u;
                refs.crc32 = 0u;
                refs.crc32 = core::crc32(reinterpret_cast<const uint8_t*>(&refs), sizeof(refs));
                ok = (nvs_ready || (nvs_ready = s_nvs.init("perabot"))) &&
                     s_nvs.save_blob("colour_refs", &refs, sizeof(refs));
            }
            (void)s_ch_telem.push_text(now_us, ok ? "colour: calibration saved to NVS" : "colour: NVS save FAILED");
        }
        if (s_line_save_req.load() != line_saved) {
            line_saved = s_line_save_req.load();
            perception::line_calib cal{};
            bool ok = s_line_cal_mbox.read(cal);
            if (ok) {
                cal.magic = perception::k_line_calib_magic;
                cal.version = 1u;
                cal.crc32 = 0u;
                cal.crc32 = core::crc32(reinterpret_cast<const uint8_t*>(&cal), sizeof(cal));
                ok = (nvs_ready || (nvs_ready = s_nvs.init("perabot"))) && s_nvs.save_blob("line_cal", &cal, sizeof(cal));
            }
            (void)s_ch_telem.push_text(now_us, ok ? "line: calibration saved to NVS" : "line: NVS save FAILED");
        }
        if (s_arm_save_req.load() != arm_saved) {
            arm_saved = s_arm_save_req.load();
            arm_positions arm{};
            bool ok = s_arm_mbox.read(arm);
            if (ok) {
                arm.magic = k_arm_positions_magic;
                arm.version = 1u;
                arm.crc32 = 0u;
                arm.crc32 = core::crc32(reinterpret_cast<const uint8_t*>(&arm), sizeof(arm));
                ok = (nvs_ready || (nvs_ready = s_nvs.init("perabot"))) && s_nvs.save_blob("arm_cal", &arm, sizeof(arm));
            }
            (void)s_ch_telem.push_text(now_us, ok ? "arm: positions saved to NVS" : "arm: NVS save FAILED");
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
