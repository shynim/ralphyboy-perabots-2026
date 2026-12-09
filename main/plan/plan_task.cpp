// PLAN task (core 0, 20 ms; the arch's MISSION slot): the start wall fix, the look check, escapes for CTRL's
// recovery, plans (sure cells + no-go -> inflate -> A* -> smooth) and replans when the path is blocked, map records.
#include <cinttypes>
#include <cmath>

#include "plan_internal.h"

namespace perabot::app {

namespace {
// complete (+ no-go marks) -> inflate -> A* to the approach point -> smooth; fills *s_plan_p. false + why when there
// is no safe path. Margins by s_relax.
// turn_x / turn_y: where the turn check failed (NAN when it was something else).
bool make_plan_once(const core::map_snapshot& snap, const core::pose& from, char* why, size_t why_n,
                    float& worst_turn_m, float& turn_x, float& turn_y) {
    core::map_snapshot& s_comp = *s_comp_p;
    core::map_snapshot& s_inf = *s_inf_p;
    plan_msg& s_plan = *s_plan_p;
    worst_turn_m = 1.0f;
    turn_x = NAN;
    turn_y = NAN;
    complete(snap, from);  // + no-go marks
    perception::inflate_occupancy(s_comp, s_inf, k_inflation_m[s_relax]);
    float sx = 0.0f;
    float sy = 0.0f;
    if (!planning::escape_start(s_inf, from.x_m, from.y_m, k_escape_max_m, sx, sy)) {  // CTRL recovers
        std::snprintf(why, why_n, "boxed in");
        return false;
    }
    // Unknown costs almost like free: black faces and empty beams leave gaps, the robot goes there to look. Keep-away:
    // the middle of a wide gap, not along the margin (where the front sonars hear the box and it stops to probe).
    planning::compute_clearance(s_inf, s_clear_p);
    const planning::keep_away keep{s_clear_p, k_keep_comfort_m, k_keep_weight};
    s_astar = planning::plan_astar_bounded(s_inf, sx, sy, k_approach_x_m, k_goal_y_m, k_astar_budget, k_unknown_penalty,
                                           &keep);
    if (!s_astar.found) {
        std::snprintf(why, why_n, "%s", s_astar.exhausted_budget ? "A* budget" : "no path");
        return false;
    }
    // A* joins cell centres: start at the robot itself and end on the approach point itself.
    uint16_t m = 0u;
    const bool escaped = (sx != from.x_m || sy != from.y_m);
    if (escaped) {  // inside the margin: back out to the free cell first
        s_in_x[m] = from.x_m;
        s_in_y[m] = from.y_m;
        ++m;
    }
    for (uint16_t i = 0u; i < s_astar.path_len && m < tuning::max_path_points + 1u; ++i, ++m) {
        s_in_x[m] = s_astar.path_x[i];
        s_in_y[m] = s_astar.path_y[i];
    }
    if (!escaped && m > 0u) {  // the first A* cell is the robot's own cell
        s_in_x[0] = from.x_m;
        s_in_y[0] = from.y_m;
    }
    s_in_x[m] = k_approach_x_m;
    s_in_y[m] = k_goal_y_m;
    ++m;
    // Corners sharper than path_sharp_corner_rad are stop + turn on the spot: moved clear of the mapped cubes.
    const planning::pivot_rule rule{&s_comp, geometry::max_safe_turn_in_place_radius_m, tuning::path_sharp_corner_rad};
    s_plan.n = planning::smooth_path(s_inf, s_in_x, s_in_y, m, k_point_step_m, s_plan.x_m, s_plan.y_m,
                                     static_cast<uint16_t>(tuning::max_path_points), &rule, &keep);
    if (s_plan.n < 2u) {
        std::snprintf(why, why_n, "path too short");
        return false;
    }
    // Turns on the spot sweep max_safe_turn_in_place_radius_m: at the start if the path leaves well off the nose,
    // at every sharp corner (the tracker stops there) and at the approach point (the turn to the door).
    const float h0 = std::atan2(s_plan.y_m[1] - s_plan.y_m[0], s_plan.x_m[1] - s_plan.x_m[0]);
    float worst_x = 0.0f;
    float worst_y = 0.0f;
    auto check_turn = [&](float x, float y) {
        const float d = turn_clearance_m(x, y);
        if (d < worst_turn_m) {
            worst_turn_m = d;
            worst_x = x;
            worst_y = y;
        }
    };
    if (std::fabs(core::wrap_angle_rad(h0 - from.angle_rad)) > k_in_place_enter_rad) check_turn(from.x_m, from.y_m);
    for (uint16_t i = 1u; i + 1u < s_plan.n; ++i) {
        const float h1 = std::atan2(s_plan.y_m[i] - s_plan.y_m[i - 1u], s_plan.x_m[i] - s_plan.x_m[i - 1u]);
        const float h2 = std::atan2(s_plan.y_m[i + 1u] - s_plan.y_m[i], s_plan.x_m[i + 1u] - s_plan.x_m[i]);
        if (std::fabs(core::wrap_angle_rad(h2 - h1)) > tuning::path_sharp_corner_rad) {
            check_turn(s_plan.x_m[i], s_plan.y_m[i]);
        }
    }
    // The approach point: the turn to face the door.
    check_turn(k_approach_x_m, k_goal_y_m);
    if (worst_turn_m < k_turn_need_m[s_relax]) {
        std::snprintf(why, why_n, "turn %d mm clear at %d,%d", static_cast<int>(std::lround(worst_turn_m * 1000.0f)),
                      static_cast<int>(std::lround(worst_x * 1000.0f)), static_cast<int>(std::lround(worst_y * 1000.0f)));
        turn_x = worst_x;
        turn_y = worst_y;
        return false;
    }
    return true;
}

// make_plan_once at the normal margins, then with the smaller ones (s_relax 1, 2: margin and turn room). At each
// level, a path whose sharp corner is too tight to turn at gets that corner blocked and A* searches again (the next
// route, e.g. round the other side), up to k_max_turn_blocks times. The no-go marks (where the robot got stuck) stay
// for the whole run: no path with them = no path (CTRL recovers). A plan found resets s_relax.
bool make_plan(const core::map_snapshot& snap, const core::pose& from, char* why, size_t why_n, float& worst_turn_m) {
    bool ok = false;
    for (s_relax = 0u; s_relax < 3u && !ok; ++s_relax) {
        s_n_tblock = 0u;
        for (;;) {
            float tx = NAN;
            float ty = NAN;
            if (make_plan_once(snap, from, why, why_n, worst_turn_m, tx, ty)) {
                s_plan_relax = s_relax;
                ok = true;
                break;
            }
            // Only a corner on the way: the robot's own spot is recovery's (escape), the approach point is fixed.
            const bool corner = std::isfinite(tx) && std::hypot(tx - from.x_m, ty - from.y_m) > k_turn_block_radius_m &&
                                std::hypot(tx - k_approach_x_m, ty - k_goal_y_m) > k_turn_block_radius_m;
            if (!corner || s_n_tblock == k_max_turn_blocks) break;
            s_tblock_x[s_n_tblock] = tx;
            s_tblock_y[s_n_tblock] = ty;
            ++s_n_tblock;
            char line[48];
            std::snprintf(line, sizeof(line), "too tight at %d,%d: other way", static_cast<int>(std::lround(tx * 1000.0f)),
                          static_cast<int>(std::lround(ty * 1000.0f)));
            (void)s_ch_plan.push_text(s_clock.now_us(), line);
        }
    }
    s_n_tblock = 0u;  // blocks are for this search only (the map record and the blocked-path check don't see them)
    s_relax = 0u;
    return ok;
}
}  // namespace

void plan_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t answered = 0u;
    uint32_t loc_answered = 0u;
    uint32_t look_answered = 0u;
    uint32_t escape_answered = 0u;
    uint32_t nogo_seq = 0u;
    uint32_t epoch = 0u;
    bool pending = false;
    uint64_t pending_after_us = 0ull;
    uint64_t last_snap_us = 0ull;
    uint64_t last_replan_us = 0ull;
    uint64_t last_map_us = 0ull;
    uint16_t progress = 0u;
    uint32_t seq = 0u;
    plan_msg& s_plan = *s_plan_p;
    s_plan = plan_msg{};
    core::map_snapshot& s_inf = *s_inf_p;

    auto publish = [&](uint64_t now_us, bool ok, const char* what, const char* why, float worst_turn_m) {
        s_plan.ok = ok;
        s_plan.seq = ++seq;
        if (!ok) s_plan.n = 0u;
        s_plans->acquire_write() = s_plan;
        s_plans->publish();
        char line[64];
        if (ok) {
            std::snprintf(line, sizeof(line), "%s %" PRIu32 ": %u pts, turns >= %d mm", what, seq, s_plan.n,
                          static_cast<int>(std::lround(worst_turn_m * 1000.0f)));
            send_plan(now_us, s_plan);
            send_marks(now_us);
        } else {
            std::snprintf(line, sizeof(line), "%s FAILED: %s", what, why);
        }
        (void)s_ch_plan.push_text(now_us, line);
    };

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_plan_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        plan_maze_step(now_us);

        // A new run's map: forget the last run's kept cubes, no-go marks and relax level.
        const uint32_t e = s_map_epoch.load();
        if (e != epoch) {
            epoch = e;
            s_n_trusted = 0u;
            s_n_nogo = 0u;
            s_relax = 0u;
            s_plan_relax = 0u;
        }
        nogo_msg ng{};
        if (s_nogo_mbox.read(ng) && ng.seq != nogo_seq) {
            nogo_seq = ng.seq;
            if (s_n_nogo == k_max_nogo) drop_oldest_nogo();
            s_nogo_x[s_n_nogo] = ng.x_m;
            s_nogo_y[s_n_nogo] = ng.y_m;
            ++s_n_nogo;
        }

        const uint32_t loc_req = s_loc_request.load();
        if (loc_req != loc_answered) {
            loc_answered = loc_req;
            s_have_fix = false;
            localise(now_us, loc_req);
            win.items += 1u;
        }

        const uint32_t req = s_plan_request.load();
        if (req != answered) {  // plan on the first snapshot taken after the request
            answered = req;
            pending = true;
            pending_after_us = now_us;
        }
        const core::map_snapshot* snap = nullptr;
        (void)s_snaps->acquire_read(snap);
        const bool have_snap = snap != nullptr && snap->timestamp_us != 0ull && s_mapping.load();
        const bool fresh = have_snap && snap->timestamp_us != last_snap_us;
        core::pose pose{};
        const bool have_pose = s_hist.newest(pose);

        // Is a spin on the spot here clear of everything mapped (cubes and walls)?
        const uint32_t look = s_look_request.load();
        if (look != look_answered && have_snap && have_pose) {
            look_answered = look;
            complete(*snap, pose);
            const float clear = turn_clearance_m(pose.x_m, pose.y_m);
            const bool ok = clear >= geometry::max_safe_turn_in_place_radius_m + 0.005f;
            s_look_answer.store((look << 1) | (ok ? 1u : 0u));
            char line[48];
            std::snprintf(line, sizeof(line), "look: nearest mapped %d mm", static_cast<int>(std::lround(clear * 1000.0f)));
            (void)s_ch_plan.push_text(now_us, line);
        }

        // A way out for CTRL's recovery (on the newest snapshot; CTRL has stood still for a while by then).
        const uint32_t esc = s_escape_request.load();
        if (esc != escape_answered && have_snap && have_pose) {
            escape_answered = esc;
            escape_msg em{};
            em.seq = esc;
            em.way = find_escape(*snap, pose, static_cast<float>(s_escape_back_mm.load()) * 0.001f);
            s_escape_mbox.write(em);
            char line[64];
            if (em.way.spin_here) {
                std::snprintf(line, sizeof(line), "escape: spin here (%d mm clear)",
                              static_cast<int>(std::lround(em.way.end_clear_m * 1000.0f)));
            } else if (em.way.ok) {
                std::snprintf(line, sizeof(line), "escape: %+d mm, turn %+d deg, %+d mm",
                              static_cast<int>(std::lround(em.way.first_m * 1000.0f)),
                              static_cast<int>(std::lround(em.way.turn_rad * core::k_rad_to_deg)),
                              static_cast<int>(std::lround(em.way.second_m * 1000.0f)));
            } else {
                std::snprintf(line, sizeof(line), "escape: none (back <= %u mm)",
                              static_cast<unsigned>(s_escape_back_mm.load()));
            }
            (void)s_ch_plan.push_text(now_us, line);
            send_map(now_us, *snap);
            win.items += 1u;
        }

        if (fresh && have_pose) {
            last_snap_us = snap->timestamp_us;
            char why[40] = "";
            float worst = 1.0f;
            bool sent_map = false;
            if (pending && snap->timestamp_us > pending_after_us) {
                pending = false;
                progress = 0u;
                const bool ok = make_plan(*snap, pose, why, sizeof(why), worst);
                publish(now_us, ok, "plan", why, worst);
                send_map(now_us, *snap);
                sent_map = true;
                last_map_us = now_us;
                win.items += 1u;
            } else if (s_driving.load() && s_plan.ok && now_us - last_replan_us >= k_replan_gap_us) {
                // Where the robot is along the path: the nearest point at or after the last one (forward only).
                float best = 1e9f;
                const uint16_t end = static_cast<uint16_t>(std::fmin(s_plan.n, progress + 24u));
                for (uint16_t i = progress; i < end; ++i) {
                    const float d = std::hypot(s_plan.x_m[i] - pose.x_m, s_plan.y_m[i] - pose.y_m);
                    if (d < best) {
                        best = d;
                        progress = i;
                    }
                }
                complete(*snap, pose);
                perception::inflate_occupancy(*s_comp_p, s_inf, k_inflation_m[s_plan_relax]);
                const uint16_t hit =
                    planning::first_blocked_point(s_inf, s_plan.x_m, s_plan.y_m, s_plan.n, static_cast<uint16_t>(progress + 1u));
                if (hit < s_plan.n) {
                    last_replan_us = now_us;
                    char line[64];
                    std::snprintf(line, sizeof(line), "path blocked %d mm ahead: replan",
                                  static_cast<int>(std::lround(k_point_step_m * 1000.0f * static_cast<float>(hit - progress))));
                    (void)s_ch_plan.push_text(now_us, line);
                    progress = 0u;
                    const bool ok = make_plan(*snap, pose, why, sizeof(why), worst);
                    publish(now_us, ok, "replan", why, worst);
                    win.items += 1u;
                }
            }
            if (!sent_map && now_us - last_map_us >= k_map_send_period_us) {
                last_map_us = now_us;
                complete(*snap, pose);
                send_map(now_us, *snap);
                send_marks(now_us);
            }
        }

        win.record(period_us, k_plan_period_ms * 1000ull, 100000ull, s_clock.now_us() - now_us);
        if (win.due(now_us)) win.publish(now_us, s_ch_plan);
    }
}
}  // namespace perabot::app
