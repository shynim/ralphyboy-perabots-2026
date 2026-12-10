#include "udp_link.h"

#include <cstring>

#include "timing.h"

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

#if defined(ESP_PLATFORM) && defined(CONFIG_PERABOT_TELEM_WIFI)
#define PERABOT_UDP_REAL 1
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#endif

namespace perabot::hal {

namespace {

#if defined(PERABOT_UDP_REAL)
constexpr uint8_t k_beacon_magic[4] = {'P', 'B', 'T', 'B'};
// "Where are you?" from tools/ota.py (the beacon stops once the dashboard is connected): answered to the sender.
constexpr uint8_t k_query_magic[4] = {'P', 'B', 'T', 'Q'};
constexpr uint8_t k_query_reply[4] = {'P', 'B', 'T', 'I'};
constexpr uint8_t k_hello_magic[4] = {'P', 'B', 'T', 'H'};
constexpr uint8_t k_cmd_magic[4] = {'P', 'B', 'T', 'C'};
constexpr const char* k_tag = "udp_link";

void on_wifi_event(void* arg, esp_event_base_t base, int32_t id, void* data) {
    (void)base;
    (void)data;
    auto* self = static_cast<EspUdpLink*>(arg);
    if (id == WIFI_EVENT_STA_START) {
        (void)esp_wifi_connect();
    } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
        self->on_disconnected();
        (void)esp_wifi_connect();  // keep retrying; the robot must not care if the hotspot comes and goes
    }
}

void on_ip_event(void* arg, esp_event_base_t base, int32_t id, void* data) {
    (void)base;
    if (id == IP_EVENT_STA_GOT_IP && data != nullptr) {
        const auto* ev = static_cast<const ip_event_got_ip_t*>(data);
        static_cast<EspUdpLink*>(arg)->on_got_ip(ev->ip_info.ip.addr);
    }
}
#endif

}  // namespace

bool EspUdpLink::init(const char* ssid, const char* password, uint16_t port) noexcept {
    initialized_ = false;
    port_ = port;
    if (ssid == nullptr || ssid[0] == '\0' || port == 0u) {
        return false;
    }

#if defined(PERABOT_UDP_REAL)
    if (esp_netif_init() != ESP_OK) {
        return false;
    }
    const esp_err_t loop_err = esp_event_loop_create_default();
    if (loop_err != ESP_OK && loop_err != ESP_ERR_INVALID_STATE) {
        return false;
    }
    if (esp_netif_create_default_wifi_sta() == nullptr) {
        return false;
    }
    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&init_cfg) != ESP_OK) {
        return false;
    }
    if (esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &on_wifi_event, this, nullptr) != ESP_OK ||
        esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &on_ip_event, this, nullptr) != ESP_OK) {
        return false;
    }

    wifi_config_t wc{};
    const size_t ssid_len = std::strlen(ssid);
    std::memcpy(wc.sta.ssid, ssid, (ssid_len < sizeof(wc.sta.ssid)) ? ssid_len : sizeof(wc.sta.ssid));
    const size_t pass_len = (password != nullptr) ? std::strlen(password) : 0u;
    if (pass_len > 0u) {
        std::memcpy(wc.sta.password, password,
                    (pass_len < sizeof(wc.sta.password)) ? pass_len : sizeof(wc.sta.password));
    }
    wc.sta.threshold.authmode = (pass_len > 0u) ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;  // phone hotspots are often WPA2/WPA3 mixed

    if (esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK || esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK ||
        esp_wifi_set_config(WIFI_IF_STA, &wc) != ESP_OK || esp_wifi_start() != ESP_OK) {
        return false;
    }
    // No modem sleep: steadier latency for live plots (costs some mA, fine on the bench).
    (void)esp_wifi_set_ps(WIFI_PS_NONE);
    ESP_LOGI(k_tag, "WiFi started, joining \"%s\" (UDP port %u)", ssid, static_cast<unsigned>(port));
#else
    (void)password;
#if defined(ESP_PLATFORM)
    return false;  // radio not built into this firmware
#endif
#endif

    initialized_ = true;
    return true;
}

void EspUdpLink::on_got_ip(uint32_t ip) noexcept {
    ip_addr_.store(ip, std::memory_order_relaxed);
    got_ip_.store(true, std::memory_order_release);
}

void EspUdpLink::on_disconnected() noexcept {
    if (got_ip_.exchange(false, std::memory_order_acq_rel)) {
        reconnects_.fetch_add(1u, std::memory_order_relaxed);
    }
}

void EspUdpLink::handle_hello(uint32_t peer_ip, uint16_t peer_port, uint64_t now_us) noexcept {
    peer_ip_ = peer_ip;
    peer_port_ = peer_port;
    last_hello_us_ = now_us;
    peer_ready_ = true;
}

size_t EspUdpLink::take_command(uint8_t (&out)[k_cmd_max_bytes]) noexcept {
    if (cmd_count_ == 0u) return 0u;
    const size_t len = cmd_len_[cmd_head_];
    std::memcpy(out, cmd_buf_[cmd_head_], len);
    cmd_head_ = (cmd_head_ + 1u) % k_cmd_slots;
    --cmd_count_;
    return len;
}

void EspUdpLink::poll(uint64_t now_us) noexcept {
    if (!initialized_) {
        return;
    }

#if defined(PERABOT_UDP_REAL)
    if (!got_ip_.load(std::memory_order_acquire)) {
        if (sock_ >= 0) {
            (void)lwip_close(sock_);
            sock_ = -1;
        }
        peer_ready_ = false;
        rssi_dbm_ = 0;
        return;
    }

    if (sock_ < 0) {
        const int s = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (s < 0) {
            return;
        }
        int on = 1;
        (void)lwip_setsockopt(s, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));
        sockaddr_in local{};
        local.sin_family = AF_INET;
        local.sin_port = htons(port_);
        local.sin_addr.s_addr = htonl(INADDR_ANY);
        if (lwip_bind(s, reinterpret_cast<sockaddr*>(&local), sizeof(local)) != 0) {
            (void)lwip_close(s);
            return;
        }
        (void)lwip_fcntl(s, F_SETFL, O_NONBLOCK);
        sock_ = s;
        last_beacon_us_ = 0ull;
        esp_ip4_addr_t ip{};
        ip.addr = ip_addr_.load(std::memory_order_relaxed);
        ESP_LOGI(k_tag, "got IP " IPSTR ", waiting for tools/telem_rx.py", IP2STR(&ip));
    }

    // Drain hellos and commands (non-blocking; at most a few per poll).
    for (int i = 0; i < 6; ++i) {
        uint8_t rx[k_cmd_max_bytes];
        sockaddr_in from{};
        socklen_t from_len = sizeof(from);
        const int n = lwip_recvfrom(sock_, rx, sizeof(rx), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from),
                                    &from_len);
        if (n <= 0) {
            break;
        }
        if (n >= 4 && std::memcmp(rx, k_hello_magic, 4) == 0) {
            if (!peer_ready_) {
                esp_ip4_addr_t pip{};
                pip.addr = from.sin_addr.s_addr;
                ESP_LOGI(k_tag, "PC " IPSTR " connected", IP2STR(&pip));
            }
            handle_hello(from.sin_addr.s_addr, ntohs(from.sin_port), now_us);
        } else if ((n == 16 || n == 48) && std::memcmp(rx, k_cmd_magic, 4) == 0 && peer_ready_ &&
                   from.sin_addr.s_addr == peer_ip_) {
            if (cmd_count_ < k_cmd_slots) {  // full: dropped, the PC resends until it gets the ack
                const size_t slot = (cmd_head_ + cmd_count_) % k_cmd_slots;
                std::memcpy(cmd_buf_[slot], rx, static_cast<size_t>(n));
                cmd_len_[slot] = static_cast<uint8_t>(n);
                ++cmd_count_;
            }
            last_hello_us_ = now_us;
        } else if (n >= 4 && std::memcmp(rx, k_query_magic, 4) == 0) {
            (void)lwip_sendto(sock_, k_query_reply, sizeof(k_query_reply), 0, reinterpret_cast<sockaddr*>(&from),
                              from_len);
        }
    }
#endif

    if (peer_ready_ && now_us - last_hello_us_ > config::timing::telem_peer_timeout_us) {
        peer_ready_ = false;
    }

#if defined(PERABOT_UDP_REAL)
    if (!peer_ready_ && (last_beacon_us_ == 0ull || now_us - last_beacon_us_ >= config::timing::telem_beacon_period_us)) {
        last_beacon_us_ = now_us;
        uint8_t beacon[8];
        std::memcpy(beacon, k_beacon_magic, 4);
        const uint32_t up_ms = static_cast<uint32_t>(now_us / 1000ull);
        std::memcpy(&beacon[4], &up_ms, 4);
        sockaddr_in bc{};
        bc.sin_family = AF_INET;
        bc.sin_port = htons(port_);
        bc.sin_addr.s_addr = htonl(INADDR_BROADCAST);
        (void)lwip_sendto(sock_, beacon, sizeof(beacon), 0, reinterpret_cast<sockaddr*>(&bc), sizeof(bc));
    }

    if (now_us - last_rssi_us_ >= config::timing::telem_stats_period_us) {
        last_rssi_us_ = now_us;
        wifi_ap_record_t ap{};
        rssi_dbm_ = (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) ? static_cast<int32_t>(ap.rssi) : 0;
    }
#endif
}

bool EspUdpLink::send(const uint8_t* data, size_t len) noexcept {
    if (!initialized_ || !peer_ready_ || data == nullptr || len == 0u) {
        return false;
    }
#if defined(PERABOT_UDP_REAL)
    if (sock_ < 0) {
        return false;
    }
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(peer_port_);
    to.sin_addr.s_addr = peer_ip_;
    const int n = lwip_sendto(sock_, data, len, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&to), sizeof(to));
    if (n != static_cast<int>(len)) {
        ++send_fail_;  // usually ENOMEM when the air is busy: drop, never wait
        return false;
    }
#elif !defined(ESP_PLATFORM)
    test_len_ = (len < sizeof(test_buf_)) ? len : sizeof(test_buf_);
    std::memcpy(test_buf_, data, test_len_);
#endif
    ++frames_sent_;
    return true;
}

udp_link_stats EspUdpLink::stats() const noexcept {
    udp_link_stats s{};
    s.frames_sent = frames_sent_;
    s.send_fail = send_fail_;
    s.reconnects = reconnects_.load(std::memory_order_relaxed);
    s.rssi_dbm = rssi_dbm_;
    return s;
}

void EspUdpLink::inject_test_hello(uint32_t peer_ip, uint16_t peer_port, uint64_t now_us) noexcept {
#if !defined(ESP_PLATFORM)
    handle_hello(peer_ip, peer_port, now_us);
#else
    (void)peer_ip;
    (void)peer_port;
    (void)now_us;
#endif
}

size_t EspUdpLink::test_last_sent(const uint8_t*& out) const noexcept {
#if !defined(ESP_PLATFORM)
    out = test_buf_;
    return test_len_;
#else
    out = nullptr;
    return 0u;
#endif
}

}  // namespace perabot::hal
