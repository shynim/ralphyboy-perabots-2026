// PLAN: the Trial 2 explorer (planning::explore_next). CTRL asks at each cell centre (s_maze_asks) and stands until
// the answer (s_maze_answers): the tour planning takes tens of ms on the ESP32, too long for a CTRL tick.
#include "esp_heap_caps.h"
#include "plan_internal.h"

namespace perabot::app {

namespace {
planning::explore_work* s_work = nullptr;  // ~50 KB, PSRAM
uint32_t s_answered = 0u;
}  // namespace

bool plan_maze_alloc() {
    s_work = static_cast<planning::explore_work*>(heap_caps_malloc(sizeof(planning::explore_work), MALLOC_CAP_SPIRAM));
    if (s_work != nullptr) s_work->commit_key = planning::k_no_commit;
    return s_work != nullptr;
}

void plan_maze_step(uint64_t now_us) {
    const maze_ask* q = nullptr;
    (void)s_maze_asks.acquire_read(q);
    if (q == nullptr || q->seq == 0u || q->seq == s_answered || s_work == nullptr) return;
    s_answered = q->seq;
    if (q->new_run) s_work->commit_key = planning::k_no_commit;
    const uint64_t t0 = s_clock.now_us();
    maze_answer& a = s_maze_answers.acquire_write();
    a.seq = q->seq;
    a.step = planning::explore_next(q->model, q->c, q->r, q->h, *s_work);
    s_maze_answers.publish();
    const uint32_t ms = static_cast<uint32_t>((s_clock.now_us() - t0) / 1000ull);
    // "tour 7 st 3 rd 41.5 c ex 12ms": stops, reads, the planned rest of the run in cells, exact or heuristic.
    static constexpr char k_act[4] = {'m', 'l', 'r', 'd'};
    char line[48];
    std::snprintf(line, sizeof(line), "tour %u st %u rd %u.%u c %s %c %ums", a.step.stops, a.step.reads,
                  a.step.tour_units / planning::k_cell_units, a.step.tour_units % planning::k_cell_units,
                  a.step.exact ? "ex" : "heu", k_act[static_cast<uint8_t>(a.step.action) & 3u],
                  static_cast<unsigned>(ms % 100000u));
    (void)s_ch_plan.push_text(now_us, line);
}

}  // namespace perabot::app
