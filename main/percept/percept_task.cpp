// PERCEPT task (core 0, 5 ms). Localising: sectors -> robot-frame points (s_loc_x/y, PSRAM). Running: sectors ->
// map_builder (pose at each point's time), confirmed sonar echoes -> fuse_sonar_echo; snapshots to PLAN every
// 200 ms, map rows (type 13) every 2 s, the points used (type 14), the sensor-source layer (type 47 layer 1).
#include <cmath>

#include "esp_heap_caps.h"

#include "app.h"

namespace perabot::app {

namespace {
perception::map_builder s_map;               // PERCEPT only
core::map_snapshot s_snap;                   // PERCEPT only
core::lidar_sector s_queue[k_sector_queue];  // PERCEPT only: sectors waiting for their poses
uint8_t* s_src_p = nullptr;                  // PERCEPT only: sensor-source cells (PSRAM), record 47 layer 1

void send_points(uint64_t now_us, uint8_t sector_seq, uint64_t sector_end_us) {
    const float* xs = nullptr;
    const float* ys = nullptr;
    const size_t n = s_map.last_points(xs, ys);
    core::telem_lidar_points rec{};
    rec.sector_seq = sector_seq;
    rec.tag = 0u;  // map frame
    rec.t_us = static_cast<uint32_t>(sector_end_us);
    for (size_t i = 0u; i < n; ++i) {
        rec.xy_mm[2u * rec.count] = static_cast<int16_t>(std::lround(xs[i] * 1000.0f));
        rec.xy_mm[2u * rec.count + 1u] = static_cast<int16_t>(std::lround(ys[i] * 1000.0f));
        if (++rec.count == 10u) {
            (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &rec, sizeof(rec));
            rec.count = 0u;
        }
    }
    if (rec.count > 0u) (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &rec, sizeof(rec));
}

// Calibration (task 4): every point of a sector as the LiDAR gave it, record 15 tagged with the recording number.
void send_raw(uint64_t now_us, const core::lidar_sector& sec, uint8_t sector_seq, uint8_t tag) {
    core::telem_lidar_raw rec{};
    rec.sector_seq = sector_seq;
    rec.tag = tag;
    rec.t_us = static_cast<uint32_t>(sec.end_time_us);
    for (uint16_t i = 0u; i < sec.point_count; ++i) {
        float deg = sec.angle_rad[i] * core::k_rad_to_deg;
        if (deg < 0.0f) deg += 360.0f;
        const long cdeg = std::lround(deg * 100.0f) % 36000L;
        const long mm = std::lround(sec.range_m[i] * 1000.0f);
        uint16_t r = static_cast<uint16_t>((mm < 0L) ? 0L : ((mm > 0x3FFFL) ? 0x3FFFL : mm));
        if ((sec.flags[i] & 0x02u) != 0u) r = static_cast<uint16_t>(r | 0x4000u);
        if ((sec.flags[i] & 0x01u) != 0u) r = static_cast<uint16_t>(r | 0x8000u);
        rec.pt[2u * rec.count] = static_cast<uint16_t>(cdeg);
        rec.pt[2u * rec.count + 1u] = r;
        if (++rec.count == 10u) {
            (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_raw, &rec, sizeof(rec));
            rec.count = 0u;
        }
    }
    if (rec.count > 0u) (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_raw, &rec, sizeof(rec));
}

// A confirmed sonar echo -> fused into the map (sonar_fusion: beam arc vs the LiDAR's cells). Counts per result.
uint32_t s_fuse_count[6];  // PERCEPT only, per perception::sonar_fuse_result
void map_sonar_echo(const sonar_ping& ping) {
    const core::sonar_sample& smp = ping.smp;
    if (!ping.confirmed || smp.status != core::sample_status::ok || smp.no_echo || smp.sensor_id >= k_sonars) return;
    if (!(smp.range_m >= tuning::sonar_min_range_m) || smp.range_m > tuning::sonar_max_range_m) return;
    if (std::fabs(ping.turn_rate_radps) > k_sonar_map_max_turn_radps) return;
    // Close confirmed echoes are accurate (beam <= +-6.5 cm, on axis for a face): they count like the LiDAR, so the
    // sonars find cubes too (cube completion grows their cells).
    const bool box = smp.range_m <= tuning::sonar_box_max_m;
    const int16_t w = box ? tuning::sonar_fuse_weight_box
                          : ((smp.range_m <= tuning::sonar_fuse_near_m) ? tuning::sonar_fuse_weight_near
                                                                        : tuning::sonar_fuse_weight_far);
    const perception::sonar_fuse_result r = perception::fuse_sonar_echo(
        s_map.grid(), ping.sx_m, ping.sy_m, ping.axis_rad, smp.range_m, tuning::sonar_half_beam_rad, w, box);
    ++s_fuse_count[static_cast<uint8_t>(r)];
}

// Ultrasonic echoes to the dashboard (record 14, tag 252 confirmed / 253 not): the beam axis at the echo's range.
core::telem_lidar_points s_echo_rec[2];  // PERCEPT only: [0] confirmed, [1] not

void flush_echoes(uint64_t now_us, size_t k) {
    if (s_echo_rec[k].count == 0u) return;
    (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &s_echo_rec[k], sizeof(s_echo_rec[k]));
    s_echo_rec[k] = core::telem_lidar_points{};
}

void send_echo(uint64_t now_us, const sonar_ping& ping) {
    const core::sonar_sample& smp = ping.smp;
    if (smp.status != core::sample_status::ok || smp.no_echo || !(smp.range_m >= tuning::sonar_min_range_m) ||
        smp.range_m > tuning::sonar_max_range_m) {
        return;
    }
    const size_t k = ping.confirmed ? 0u : 1u;
    core::telem_lidar_points& rec = s_echo_rec[k];
    if (rec.count == 0u) {
        rec.tag = ping.confirmed ? 252u : 253u;
        rec.t_us = static_cast<uint32_t>(smp.timestamp_us);
    }
    const float x = ping.sx_m + smp.range_m * std::cos(ping.axis_rad);
    const float y = ping.sy_m + smp.range_m * std::sin(ping.axis_rad);
    rec.xy_mm[2u * rec.count] = static_cast<int16_t>(std::lround(x * 1000.0f));
    rec.xy_mm[2u * rec.count + 1u] = static_cast<int16_t>(std::lround(y * 1000.0f));
    if (++rec.count == 10u) flush_echoes(now_us, k);
}

}  // namespace

bool percept_alloc_buffers() {
    s_src_p = static_cast<uint8_t*>(heap_caps_malloc(tuning::max_grid_cells, MALLOC_CAP_SPIRAM));
    return s_src_p != nullptr;
}

void percept_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;

    uint64_t last_end_us = 0ull;
    size_t q_head = 0u;            // oldest waiting sector
    size_t q_len = 0u;
    uint32_t q_dropped = 0u;
    uint32_t epoch = 0u;
    bool was_mapping = false;
    bool was_collecting = false;
    bool have_map = false;
    uint8_t sector_seq = 0u;
    uint64_t last_snap_us = 0ull;
    uint64_t last_plan_snap_us = 0ull;
    uint32_t sonar_hits = 0u;
    uint16_t snap_row = k_rows;    // == rows: no snapshot being sent
    uint16_t src_chunk = 0xFFFFu;  // sensor-source layer chunk being sent (0xFFFF: none)
    uint16_t src_seq = 0u;
    uint64_t last_src_us = 0ull;
    const uint64_t hold_us = static_cast<uint64_t>(
        (tuning::lidar_point_time_offset_us > 0) ? tuning::lidar_point_time_offset_us : 0) + k_pose_margin_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_percept_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        const bool mapping = s_mapping.load();
        const bool collecting = s_collect.load();
        if (collecting && !was_collecting) s_loc_n.store(0u);
        was_collecting = collecting;

        // A new run: a new map on the arena grid (trial frame; CTRL set the pose and cleared the history).
        const uint32_t e = s_map_epoch.load();
        if (mapping && e != epoch) {
            epoch = e;
            perception::map_builder_params p{};
            have_map = s_map.init(k_origin_x_m, k_origin_y_m, k_cell_m, k_cols, k_rows, true, p);
            // The door in the right wall stays open: its cells are ordinary (unknown) cells.
            for (uint8_t r = 0u; r < k_rows; ++r) {
                const float y0 = k_origin_y_m + static_cast<float>(r) * k_cell_m;
                if (y0 >= geometry::trial1_door_y0_m - 0.005f && y0 + k_cell_m <= geometry::trial1_door_y1_m + 0.005f) {
                    s_map.grid().clear_fixed(k_cols - 1, r);
                }
            }
            q_len = 0u;
            q_dropped = 0u;
            sonar_hits = 0u;
            std::memset(s_fuse_count, 0, sizeof(s_fuse_count));
            last_snap_us = now_us;
            if (!have_map) (void)s_ch_percept.push_text(now_us, "map init FAILED");
        }

        // New sector -> queue (copied: the triple buffer slot is reused), or the START fix points.
        const core::lidar_sector* sec = nullptr;
        (void)s_sectors.acquire_read(sec);
        if (sec != nullptr && sec->point_count > 0u && sec->end_time_us != last_end_us) {
            last_end_us = sec->end_time_us;
            const uint8_t tag = s_calib_tag.load();
            if (tag != 0u) send_raw(now_us, *sec, ++sector_seq, tag);
            if (collecting && s_loc_x != nullptr) {
                // Standing still: the robot frame needs no pose. The driver already applied the yaw calibration.
                uint32_t n = s_loc_n.load();
                for (uint16_t i = 0u; i < sec->point_count && n < k_loc_points; ++i) {
                    const float r = sec->range_m[i];
                    if ((sec->flags[i] & 0x01u) == 0u || !(r >= tuning::lidar_min_range_m) || r > k_loc_max_range_m) {
                        continue;
                    }
                    s_loc_x[n] = geometry::lidar_pose.x_m + r * std::cos(sec->angle_rad[i]);
                    s_loc_y[n] = geometry::lidar_pose.y_m + r * std::sin(sec->angle_rad[i]);
                    ++n;
                }
                s_loc_n.store(n);
            } else if (mapping && have_map) {
                if (q_len == k_sector_queue) {  // full: drop the oldest
                    q_head = (q_head + 1u) % k_sector_queue;
                    --q_len;
                    ++q_dropped;
                }
                s_queue[(q_head + q_len) % k_sector_queue] = *sec;
                ++q_len;
            }
        }

        // Map the sectors whose poses all exist now.
        while (q_len > 0u && mapping && have_map) {
            const core::lidar_sector& s = s_queue[q_head];
            if (now_us < s.end_time_us + hold_us) break;
            (void)s_map.add_sector(s, s_hist);
            win.items += 1u;
            win.age(now_us - s.end_time_us);
            send_points(now_us, ++sector_seq, s.end_time_us);
            q_head = (q_head + 1u) % k_sector_queue;
            --q_len;
        }

        // Sonar echoes (the ring is always drained).
        sonar_ping ping{};
        while (s_sonar_ring.pop(ping)) {
            if (mapping && have_map) {
                send_echo(now_us, ping);
                if (ping.confirmed) {
                    map_sonar_echo(ping);
                    ++sonar_hits;
                }
            }
        }
        flush_echoes(now_us, 0u);
        flush_echoes(now_us, 1u);

        // Which sensor found each cell (record 47 layer 1): every second, 8 chunks per tick.
        if (have_map && s_src_p != nullptr && mapping && src_chunk == 0xFFFFu && now_us - last_src_us >= 1000000ull) {
            last_src_us = now_us;
            s_map.grid().source_cells(s_src_p);
            src_chunk = 0u;
            ++src_seq;
        }
        for (uint16_t k = 0u; k < 8u && src_chunk != 0xFFFFu; ++k) {
            core::telem_map_grid rec{};
            if (!core::telem_fill_map_grid(s_src_p, k_cols, k_rows, k_cell_m, k_origin_x_m, k_origin_y_m, 1u, src_seq,
                                           src_chunk, rec, 1u)) {
                src_chunk = 0xFFFFu;
                break;
            }
            (void)s_ch_percept.push(now_us, core::telem_record_type::map_grid, &rec, sizeof(rec));
            ++src_chunk;
        }

        // Snapshots (occupied cells only the sonars saw = 3): rows to telemetry every 2 s, to PLAN every 200 ms.
        const bool stopped = was_mapping && !mapping;
        if (have_map && ((mapping && now_us - last_snap_us >= k_snapshot_period_us) || stopped)) {
            last_snap_us = now_us;
            s_map.grid().snapshot(s_snap, now_us, true);
            snap_row = 0u;
        }
        if (have_map && ((mapping && now_us - last_plan_snap_us >= k_plan_snap_period_us) || stopped)) {
            last_plan_snap_us = now_us;
            s_map.grid().snapshot(s_snaps->acquire_write(), now_us, true);
            s_snaps->publish();
        }
        for (uint16_t k = 0u; k < k_rows_per_tick && snap_row < s_snap.rows; ++k, ++snap_row) {
            core::telem_map_row row{};
            core::telem_fill_map_row(s_snap, snap_row, row);
            (void)s_ch_percept.push(now_us, core::telem_record_type::map_row, &row, sizeof(row));
        }
        if (stopped && have_map) {
            const perception::map_builder_stats& st = s_map.stats();
            uint32_t occ = 0u;
            uint32_t sonar_only = 0u;
            for (size_t i = 0u; i < static_cast<size_t>(k_cols) * k_rows; ++i) {
                if (s_snap.grid[i] == static_cast<uint8_t>(perception::cell_state::cell_occupied)) ++occ;
                if (s_snap.grid[i] == static_cast<uint8_t>(perception::cell_state::cell_unconfirmed)) ++sonar_only;
            }
            char line[96];
            std::snprintf(line, sizeof(line), "map: %" PRIu32 " occ, %" PRIu32 " sonar-only, %" PRIu32 " sectors",
                          occ, sonar_only, st.sectors);
            (void)s_ch_percept.push_text(now_us, line);
            std::snprintf(line, sizeof(line), "skipped: no pose %" PRIu32 " turn %" PRIu32 " q drop %" PRIu32,
                          st.points_no_pose, st.points_turning, q_dropped);
            (void)s_ch_percept.push_text(now_us, line);
            // Confirmed sonar echoes: reinforced / beside / placed / wall / lidar-free.
            std::snprintf(line, sizeof(line), "sonar fuse R%" PRIu32 " B%" PRIu32 " P%" PRIu32 " W%" PRIu32 " F%" PRIu32,
                          s_fuse_count[0], s_fuse_count[1], s_fuse_count[2], s_fuse_count[3], s_fuse_count[4]);
            (void)s_ch_percept.push_text(now_us, line);
        }
        was_mapping = mapping;

        win.record(period_us, k_percept_period_ms * 1000ull, k_percept_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            win.extra = sonar_hits;
            win.publish(now_us, s_ch_percept);
        }
    }
}
}  // namespace perabot::app
