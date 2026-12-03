// Host test: telemetry channel, frame packing and the UDP link's host fallback.
// g++ -std=c++17 -O1 -Icomponents/core/include -Icomponents/config/include -Icomponents/perabot_hal/include
//     host_test/test_telem.cpp components/perabot_hal/udp_link.cpp -o host_test/test_telem.exe

#include <cassert>
#include <cstdio>
#include <cstring>

#include "telem.h"
#include "timing.h"
#include "tuning.h"
#include "udp_link.h"

using namespace perabot;

namespace {

void test_channel_push_pop() {
    core::telem_channel ch{core::task_id::task_ctrl};
    core::telem_ctrl_snapshot s{};
    s.meas_left_mps = 0.25f;
    s.exec_us = 123u;
    assert(ch.push(1000u, core::telem_record_type::ctrl_snapshot, &s, sizeof(s)));
    assert(ch.push_text(2000u, "hello robot"));

    core::log_record rec{};
    assert(ch.pop(rec));
    assert(rec.timestamp_us == 1000u && rec.seq == 0u);
    assert(rec.source_id == static_cast<uint8_t>(core::task_id::task_ctrl));
    assert(rec.record_type == static_cast<uint8_t>(core::telem_record_type::ctrl_snapshot));
    core::telem_ctrl_snapshot back{};
    std::memcpy(&back, rec.payload, sizeof(back));
    assert(back.meas_left_mps == 0.25f && back.exec_us == 123u);

    assert(ch.pop(rec));
    assert(rec.seq == 1u && std::strcmp(reinterpret_cast<const char*>(rec.payload), "hello robot") == 0);
    assert(!ch.pop(rec));
}

void test_full_ring_drops_without_blocking() {
    core::telem_channel ch{core::task_id::task_sensor_io};
    const size_t cap = config::tuning::task_log_ring_capacity;
    for (size_t i = 0; i < cap; ++i) {
        assert(ch.push(i, core::telem_record_type::text, nullptr, 0u));
    }
    assert(!ch.push(999u, core::telem_record_type::text, nullptr, 0u));
    assert(!ch.push(999u, core::telem_record_type::text, nullptr, 0u));
    assert(ch.dropped() == 2u);
    core::log_record rec{};
    assert(ch.pop(rec) && rec.seq == 0u);
    assert(ch.push(1000u, core::telem_record_type::text, nullptr, 0u));  // room again
    assert(ch.dropped() == 2u);
}

void test_text_is_truncated_and_terminated() {
    core::telem_channel ch{core::task_id::task_telem};
    char long_text[200];
    std::memset(long_text, 'x', sizeof(long_text) - 1u);
    long_text[sizeof(long_text) - 1u] = '\0';
    assert(ch.push_text(0u, long_text));
    core::log_record rec{};
    assert(ch.pop(rec));
    assert(rec.payload[config::tuning::log_payload_bytes - 1u] == '\0');
    assert(std::strlen(reinterpret_cast<const char*>(rec.payload)) == config::tuning::log_payload_bytes - 1u);
}

void test_frame_builder() {
    core::telem_frame_builder fb;
    fb.begin(7u, 3u);
    core::log_record rec{};
    for (size_t i = 0; i < core::k_telem_frame_max_records; ++i) {
        rec.seq = static_cast<uint32_t>(i);
        assert(fb.add(rec));
    }
    assert(fb.full() && !fb.add(rec));

    const size_t len = fb.finish();
    const uint8_t* data = fb.data();
    assert(len == core::k_telem_frame_max_bytes && len <= 1472u);
    core::telem_frame_header h{};
    std::memcpy(&h, data, sizeof(h));
    assert(h.magic == core::k_telem_frame_magic && h.frame_seq == 7u && h.dropped_total == 3u);
    assert(h.record_count == core::k_telem_frame_max_records && h.version == core::k_telem_frame_version);
    core::log_record last{};
    std::memcpy(&last, data + sizeof(h) + (h.record_count - 1u) * sizeof(core::log_record), sizeof(last));
    assert(last.seq == core::k_telem_frame_max_records - 1u);
    // Wire magic must read "PBT1" as bytes (PC side checks this).
    assert(std::memcmp(data, "PBT1", 4) == 0);

    fb.begin(8u, 0u);
    assert(fb.record_count() == 0u && fb.finish() == sizeof(core::telem_frame_header));
}

void test_link_host_fallback() {
    hal::EspUdpLink link;
    assert(!link.init("", "", config::tuning::telem_udp_port));
    assert(link.init("hotspot", "pw", config::tuning::telem_udp_port));
    const uint8_t payload[3] = {1, 2, 3};
    assert(!link.peer_ready() && !link.send(payload, 3u));  // no PC yet: drop, never wait

    link.inject_test_hello(0x0100007Fu, 47269u, 1000000u);
    link.poll(1000000u);
    assert(link.peer_ready() && link.send(payload, 3u));
    const uint8_t* out = nullptr;
    assert(link.test_last_sent(out) == 3u && out[2] == 3u);
    assert(link.stats().frames_sent == 1u);

    link.poll(1000000u + config::timing::telem_peer_timeout_us + 1u);  // hellos stopped
    assert(!link.peer_ready() && !link.send(payload, 3u));
}

// The TELEM path end to end: channel -> frame -> link. (A bench bug sent nullptr frames here.)
void test_channel_frame_link_path() {
    core::telem_channel ch{core::task_id::task_ctrl};
    core::telem_ctrl_snapshot s{};
    s.duty_left = 0.5f;
    for (int i = 0; i < 3; ++i) {
        assert(ch.push(static_cast<uint64_t>(i), core::telem_record_type::ctrl_snapshot, &s, sizeof(s)));
    }
    hal::EspUdpLink link;
    assert(link.init("hotspot", "", config::tuning::telem_udp_port));
    link.inject_test_hello(0x0100007Fu, 47269u, 0u);

    core::telem_frame_builder fb;
    fb.begin(1u, ch.dropped());
    core::log_record rec{};
    while (ch.pop(rec)) {
        assert(fb.add(rec));
    }
    const size_t len = fb.finish();
    assert(link.send(fb.data(), len));
    assert(link.stats().frames_sent == 1u && link.stats().send_fail == 0u);

    const uint8_t* out = nullptr;
    assert(link.test_last_sent(out) == sizeof(core::telem_frame_header) + 3u * sizeof(core::log_record));
    core::telem_frame_header h{};
    std::memcpy(&h, out, sizeof(h));
    assert(h.magic == core::k_telem_frame_magic && h.record_count == 3u && h.frame_seq == 1u);
}

}  // namespace

int main() {
    test_channel_push_pop();
    test_full_ring_drops_without_blocking();
    test_text_is_truncated_and_terminated();
    test_frame_builder();
    test_link_host_fallback();
    test_channel_frame_link_path();
    std::puts("test_telem: all passed");
    return 0;
}
