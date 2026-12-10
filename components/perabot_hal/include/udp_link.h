#pragma once

// Debug-only WiFi STA + UDP link to the PC (tools/telem_rx.py). Compiled to stubs unless
// CONFIG_PERABOT_TELEM_WIFI is set, so the competition build has no radio code at all.
//
// Discovery: while no PC is known the robot broadcasts a beacon ("PBTB") every second;
// the PC answers with a hello ("PBTH") and repeats it every second. The robot then sends
// frames to the hello's source address until hellos stop for telem_peer_timeout_us.

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace perabot::hal {

struct udp_link_stats {
    uint32_t frames_sent;
    uint32_t send_fail;
    uint32_t reconnects;
    int32_t rssi_dbm;  // 0 when not connected
};

class datagram_link {
public:
    virtual ~datagram_link() = default;
    // Starts WiFi; returns at once (connection is asynchronous). false = radio not built in or init failed.
    virtual bool init(const char* ssid, const char* password, uint16_t port) noexcept = 0;
    // Call from TELEM only: sockets, beacons, hello timeouts, RSSI.
    virtual void poll(uint64_t now_us) noexcept = 0;
    virtual bool peer_ready() const noexcept = 0;
    virtual bool send(const uint8_t* data, size_t len) noexcept = 0;
    virtual udp_link_stats stats() const noexcept = 0;
};

class EspUdpLink final : public datagram_link {
public:
    EspUdpLink() = default;
    EspUdpLink(const EspUdpLink&) = delete;
    EspUdpLink& operator=(const EspUdpLink&) = delete;

    bool init(const char* ssid, const char* password, uint16_t port) noexcept override;
    void poll(uint64_t now_us) noexcept override;
    bool peer_ready() const noexcept override { return peer_ready_; }
    bool send(const uint8_t* data, size_t len) noexcept override;
    udp_link_stats stats() const noexcept override;

    bool has_ip() const noexcept { return got_ip_.load(std::memory_order_acquire); }
    // Dashboard commands ("PBTC", 16 or 48 B) from the connected PC, queued by poll(). Call from the task that polls.
    // Returns the length (0 = none) and copies it to out.
    static constexpr size_t k_cmd_max_bytes = 48u;
    size_t take_command(uint8_t (&out)[k_cmd_max_bytes]) noexcept;
    uint32_t ip_addr() const noexcept { return ip_addr_.load(std::memory_order_relaxed); }  // network order

    // Host-test hooks (no effect on the ESP build).
    void inject_test_hello(uint32_t peer_ip, uint16_t peer_port, uint64_t now_us) noexcept;
    size_t test_last_sent(const uint8_t*& out) const noexcept;

    // Called from the ESP-IDF event task only.
    void on_got_ip(uint32_t ip) noexcept;
    void on_disconnected() noexcept;

private:
    void handle_hello(uint32_t peer_ip, uint16_t peer_port, uint64_t now_us) noexcept;

    bool initialized_ = false;
    uint16_t port_ = 0u;
    int sock_ = -1;
    bool peer_ready_ = false;
    uint32_t peer_ip_ = 0u;    // network order
    uint16_t peer_port_ = 0u;  // host order
    uint64_t last_hello_us_ = 0ull;
    uint64_t last_beacon_us_ = 0ull;
    uint64_t last_rssi_us_ = 0ull;
    static constexpr size_t k_cmd_slots = 4u;
    uint8_t cmd_buf_[k_cmd_slots][k_cmd_max_bytes]{};
    uint8_t cmd_len_[k_cmd_slots]{};
    size_t cmd_head_ = 0u;  // next to take
    size_t cmd_count_ = 0u;
    uint32_t frames_sent_ = 0u;
    uint32_t send_fail_ = 0u;
    int32_t rssi_dbm_ = 0;
    std::atomic<bool> got_ip_{false};
    std::atomic<uint32_t> ip_addr_{0u};
    std::atomic<uint32_t> reconnects_{0u};
#if !defined(ESP_PLATFORM)
    uint8_t test_buf_[1500]{};
    size_t test_len_ = 0u;
#endif
};

}  // namespace perabot::hal
