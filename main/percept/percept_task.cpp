// PERCEPT task (core 0, 5 ms), Trial 1 v2. Sectors -> map_builder (pose at each point's time): returns within
// map_max_range_m (0.5 m) make obstacles. During the start spin (s_collect) those points are also kept in the guess
// frame (s_loc_x/y) for PLAN's wall fix only: the new map after the fix (new epoch) starts empty, the spin's points
// never make obstacles (7 Dec, user). Sonar pings -> sonar_placer: a point only where pings from different headings agree
// (<= 0.15 m). Snapshots to PLAN every 200 ms, map rows (type 13) every 2 s, points (type 14: tag 0 mapped LiDAR,
// 251 far LiDAR, 252 placed sonar, 253 sonar echo not placed, on its axis), the sensor-source layer (47 layer 1).
#include <cmath>

#include "esp_heap_caps.h"

#include "app.h"

namespace perabot::app {

namespace {
perception::map_builder s_map;               // PERCEPT only
core::map_snapshot s_snap;                   // PERCEPT only
core::lidar_sector s_queue[k_sector_queue];  // PERCEPT only: sectors waiting for their poses
uint8_t* s_src_p = nullptr;                  // PERCEPT only: sensor-source cells (PSRAM), record 47 layer 1

// The sector's points in the map frame: tag 0 = within map_max_range_m (they make obstacles), tag 251 = further
// (shown only, up to k_far_show_m).
void send_points(uint64_t now_us, uint8_t sector_seq, uint64_t sector_end_us) {
    const float* xs = nullptr;
    const float* ys = nullptr;
    const size_t n = s_map.last_points(xs, ys);
    const float* rs = s_map.last_ranges();
    const bool* kept = s_map.last_kept();
    core::telem_lidar_points rec[2]{};
    for (size_t k = 0u; k < 2u; ++k) {
        rec[k].sector_seq = sector_seq;
        rec[k].tag = (k == 0u) ? 0u : 251u;
        rec[k].t_us = static_cast<uint32_t>(sector_end_us);
    }
    for (size_t i = 0u; i < n; ++i) {
        const size_t k = (kept[i] && rs[i] <= tuning::map_max_range_m) ? 0u : 1u;  // grey: far or filtered out
        if (k == 1u && rs[i] > k_far_show_m) continue;
        core::telem_lidar_points& r = rec[k];
        r.xy_mm[2u * r.count] = static_cast<int16_t>(std::lround(xs[i] * 1000.0f));
        r.xy_mm[2u * r.count + 1u] = static_cast<int16_t>(std::lround(ys[i] * 1000.0f));
        if (++r.count == 10u) {
            (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &r, sizeof(r));
            r.count = 0u;
        }
    }
    for (size_t k = 0u; k < 2u; ++k) {
        if (rec[k].count > 0u) {
            (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &rec[k], sizeof(rec[k]));
        }
    }
}

// The start spin's points (guess frame) for PLAN's wall fix: mapped range only.
void collect_points() {
    if (s_loc_x == nullptr) return;
    const float* xs = nullptr;
    const float* ys = nullptr;
    const size_t m = s_map.last_points(xs, ys);
    const float* rs = s_map.last_ranges();
    const bool* kept = s_map.last_kept();
    uint32_t n = s_loc_n.load();
    for (size_t i = 0u; i < m && n < k_loc_points; ++i) {
        if (!kept[i] || rs[i] > tuning::map_max_range_m) continue;
        s_loc_x[n] = xs[i];
        s_loc_y[n] = ys[i];
        ++n;
    }
    s_loc_n.store(n);
}

// Ultrasonics (sonar_placer, calibration B): a point only where the pings agree. The dashboard gets the placed points
// (tag 252) and the echoes not placed, drawn on the sonar's axis (tag 253).
perception::sonar_placer s_placer;       // PERCEPT only
const perception::sonar_grow_params s_grow_prm{};  // tuning.h sonar_grow_*
uint32_t s_sonar_placed = 0u;            // PERCEPT only: per run
uint32_t s_sonar_grown = 0u;             // PERCEPT only: per run, echoes that grew an obstacle
uint8_t* s_grow_p = nullptr;             // PERCEPT only: grown cells (PSRAM), record 47 layer 3
core::telem_lidar_points s_echo_rec[2];  // PERCEPT only: [0] placed, [1] not

void flush_echoes(uint64_t now_us, size_t k) {
    if (s_echo_rec[k].count == 0u) return;
    (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &s_echo_rec[k], sizeof(s_echo_rec[k]));
    s_echo_rec[k] = core::telem_lidar_points{};
}

void send_echo(uint64_t now_us, size_t k, float x, float y, uint64_t t_us) {
    core::telem_lidar_points& rec = s_echo_rec[k];
    if (rec.count == 0u) {
        rec.tag = (k == 0u) ? 252u : 253u;
        rec.t_us = static_cast<uint32_t>(t_us);
    }
    rec.xy_mm[2u * rec.count] = static_cast<int16_t>(std::lround(x * 1000.0f));
    rec.xy_mm[2u * rec.count + 1u] = static_cast<int16_t>(std::lround(y * 1000.0f));
    if (++rec.count == 10u) flush_echoes(now_us, k);
}

void take_ping(uint64_t now_us, const sonar_ping& ping, bool map_it) {
    const core::sonar_sample& smp = ping.smp;
    const bool echo = smp.status == core::sample_status::ok && !smp.no_echo;
    const perception::sonar_place pl =
        s_placer.add(smp.sensor_id, echo ? smp.range_m : NAN, ping.sx_m, ping.sy_m, ping.axis_rad, smp.timestamp_us);
    if (!pl.echo) return;
    // Growth of an obstacle the map already has: repeated echoes, driving or still (not turning fast: pose error).
    if (map_it && ping.streak >= tuning::sonar_grow_min_streak && std::fabs(ping.turn_rate_radps) <= tuning::map_max_turn_rate_radps) {
        const perception::sonar_grow_result gr =
            perception::grow_from_echo(s_map.grid(), ping.sx_m, ping.sy_m, ping.axis_rad, smp.range_m, s_grow_prm);
        if (gr.cells > 0u) ++s_sonar_grown;
    }
    if (pl.placed) {
        if (map_it) s_map.grid().add_point_hit(pl.x_m, pl.y_m, k_sonar_place_weight, true);
        ++s_sonar_placed;
        send_echo(now_us, 0u, pl.x_m, pl.y_m, smp.timestamp_us);
    } else {
        send_echo(now_us, 1u, pl.axis_x_m, pl.axis_y_m, smp.timestamp_us);
    }
}

}  // namespace

bool percept_alloc_buffers() {
    s_src_p = static_cast<uint8_t*>(heap_caps_malloc(tuning::max_grid_cells, MALLOC_CAP_SPIRAM));
    s_grow_p = static_cast<uint8_t*>(heap_caps_malloc(tuning::max_grid_cells, MALLOC_CAP_SPIRAM));
    return s_src_p != nullptr && s_grow_p != nullptr && percept_maze_alloc();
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
    uint16_t snap_row = k_rows;    // == rows: no snapshot being sent
    uint16_t src_chunk = 0xFFFFu;  // sensor-source layer chunk being sent (0xFFFF: none)
    uint16_t src_seq = 0u;
    uint64_t last_src_us = 0ull;
    const uint64_t hold_us = static_cast<uint64_t>(
        (tuning::lidar_point_time_offset_us > 0) ? tuning::lidar_point_time_offset_us : 0) + k_pose_margin_us;
    perception::sonar_placer_params spp{};
    spp.max_range_m = tuning::sonar_map_max_m;
    spp.hear_half_rad = tuning::sonar_hear_half_rad;
    s_placer.set_params(spp);
    s_placer.reset();

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_percept_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        const bool mapping = s_mapping.load();
        const bool collecting = s_collect.load();
        if (collecting && !was_collecting) s_loc_n.store(0u);
        was_collecting = collecting;

        // A new map: at the run's start (guess frame) and after the wall fix (trial frame). CTRL set the pose and
        // cleared the history first.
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
            s_sonar_placed = 0u;
            s_sonar_grown = 0u;
            s_placer.reset();
            last_snap_us = now_us;
            if (!have_map) (void)s_ch_percept.push_text(now_us, "map init FAILED");
        }

        // New sector -> queue (copied: the triple buffer slot is reused).
        const core::lidar_sector* sec = nullptr;
        (void)s_sectors.acquire_read(sec);
        if (sec != nullptr && sec->point_count > 0u && sec->end_time_us != last_end_us) {
            last_end_us = sec->end_time_us;
            if (mapping && have_map) {
                if (q_len == k_sector_queue) {  // full: drop the oldest
                    q_head = (q_head + 1u) % k_sector_queue;
                    --q_len;
                    ++q_dropped;
                }
                s_queue[(q_head + q_len) % k_sector_queue] = *sec;
                ++q_len;
            } else if (!mapping && s_maze_on.load()) {
                percept_maze_sector(now_us, *sec, ++sector_seq);
            }
        }
        percept_maze_tick(now_us);

        // Map the sectors whose poses all exist now.
        while (q_len > 0u && mapping && have_map) {
            const core::lidar_sector& s = s_queue[q_head];
            if (now_us < s.end_time_us + hold_us) break;
            (void)s_map.add_sector(s, s_hist);
            if (collecting) collect_points();
            win.items += 1u;
            win.age(now_us - s.end_time_us);
            send_points(now_us, ++sector_seq, s.end_time_us);
            q_head = (q_head + 1u) % k_sector_queue;
            --q_len;
        }

        // Sonar pings (the ring is always drained).
        sonar_ping ping{};
        while (s_sonar_ring.pop(ping)) {
            if (mapping && have_map) {
                take_ping(now_us, ping, true);
            } else if (s_maze_on.load()) {
                percept_maze_ping(now_us, ping);
            }
        }
        flush_echoes(now_us, 0u);
        flush_echoes(now_us, 1u);

        // Which sensor found each cell (record 47 layer 1): every second, 8 chunks per tick.
        if (have_map && s_src_p != nullptr && mapping && src_chunk == 0xFFFFu && now_us - last_src_us >= 1000000ull) {
            last_src_us = now_us;
            s_map.grid().source_cells(s_src_p);
            s_map.grid().grown_cells(s_grow_p);
            src_chunk = 0u;
            ++src_seq;
        }
        for (uint16_t k = 0u; k < 4u && src_chunk != 0xFFFFu; ++k) {  // layer 1 (source) and 3 (grown) together
            core::telem_map_grid rec{};
            if (!core::telem_fill_map_grid(s_src_p, k_cols, k_rows, k_cell_m, k_origin_x_m, k_origin_y_m, 1u, src_seq,
                                           src_chunk, rec, 1u)) {
                src_chunk = 0xFFFFu;
                break;
            }
            (void)s_ch_percept.push(now_us, core::telem_record_type::map_grid, &rec, sizeof(rec));
            if (core::telem_fill_map_grid(s_grow_p, k_cols, k_rows, k_cell_m, k_origin_x_m, k_origin_y_m, 1u, src_seq,
                                          src_chunk, rec, 3u)) {
                (void)s_ch_percept.push(now_us, core::telem_record_type::map_grid, &rec, sizeof(rec));
            }
            ++src_chunk;
        }

        // Snapshots: rows to telemetry every 2 s, to PLAN every 200 ms (sonar cells are near = occupied).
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
            for (size_t i = 0u; i < static_cast<size_t>(k_cols) * k_rows; ++i) {
                if (s_snap.grid[i] == static_cast<uint8_t>(perception::cell_state::cell_occupied)) ++occ;
            }
            char line[96];
            std::snprintf(line, sizeof(line), "map: %" PRIu32 " occ, sonar %" PRIu32 " placed %" PRIu32 " grew", occ,
                          s_sonar_placed, s_sonar_grown);
            (void)s_ch_percept.push_text(now_us, line);
            std::snprintf(line, sizeof(line), "skipped: no pose %" PRIu32 " turn %" PRIu32 " q drop %" PRIu32,
                          st.points_no_pose, st.points_turning, q_dropped);
            (void)s_ch_percept.push_text(now_us, line);
        }
        was_mapping = mapping;

        win.record(period_us, k_percept_period_ms * 1000ull, k_percept_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            win.extra = s_sonar_placed;
            win.publish(now_us, s_ch_percept);
        }
    }
}
}  // namespace perabot::app
