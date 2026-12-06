#include "ota.h"

#include <cstdio>
#include <cstring>

#if defined(ESP_PLATFORM)
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#if defined(CONFIG_PERABOT_TELEM_WIFI)
#include "esp_http_server.h"
#define PERABOT_OTA_SERVER 1
#endif
#endif

namespace perabot::hal {

namespace {

[[maybe_unused]] constexpr const char* k_tag = "ota";
[[maybe_unused]] constexpr size_t k_buf_bytes = 4096u;

void copy_str(char* dst, size_t n, const char* src) {
    std::snprintf(dst, n, "%s", (src != nullptr) ? src : "");
}

}  // namespace

ota_app_info ota_running_info() noexcept {
    ota_app_info out{};
#if defined(ESP_PLATFORM)
    const esp_partition_t* run = esp_ota_get_running_partition();
    copy_str(out.slot, sizeof(out.slot), (run != nullptr) ? run->label : "?");
    const esp_app_desc_t* d = esp_app_get_description();
    copy_str(out.project, sizeof(out.project), d->project_name);
    copy_str(out.version, sizeof(out.version), d->version);
    std::snprintf(out.built, sizeof(out.built), "%s %s", d->date, d->time);
    for (int i = 0; i < 8; ++i) std::snprintf(&out.elf_sha256[2 * i], 3, "%02x", d->app_elf_sha256[i]);
    esp_ota_img_states_t st{};
    out.pending_verify = run != nullptr && esp_ota_get_state_partition(run, &st) == ESP_OK &&
                         st == ESP_OTA_IMG_PENDING_VERIFY;
#else
    copy_str(out.slot, sizeof(out.slot), "host");
#endif
    return out;
}

bool ota_mark_valid() noexcept {
#if defined(ESP_PLATFORM)
    const esp_partition_t* run = esp_ota_get_running_partition();
    esp_ota_img_states_t st{};
    if (run == nullptr || esp_ota_get_state_partition(run, &st) != ESP_OK || st != ESP_OTA_IMG_PENDING_VERIFY) {
        return true;  // flashed by cable or already confirmed
    }
    return esp_ota_mark_app_valid_cancel_rollback() == ESP_OK;
#else
    return true;
#endif
}

bool ota_boot_other_slot() noexcept {
#if defined(ESP_PLATFORM)
    const esp_partition_t* other = esp_ota_get_next_update_partition(nullptr);
    esp_app_desc_t d{};
    if (other == nullptr || esp_ota_get_partition_description(other, &d) != ESP_OK) return false;
    esp_ota_img_states_t st{};
    if (esp_ota_get_state_partition(other, &st) == ESP_OK &&
        (st == ESP_OTA_IMG_INVALID || st == ESP_OTA_IMG_ABORTED)) {
        return false;
    }
    if (esp_ota_set_boot_partition(other) != ESP_OK) return false;  // also verifies the image
    ESP_LOGW(k_tag, "booting the other slot (%s: %s %s %s)", other->label, d.project_name, d.date, d.time);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
#endif
    return false;
}

#if defined(PERABOT_OTA_SERVER)
namespace {

esp_err_t on_info(httpd_req_t* req) {
    const ota_app_info a = ota_running_info();
    char body[256];
    std::snprintf(body, sizeof(body),
                  "{\"slot\":\"%s\",\"project\":\"%s\",\"version\":\"%s\",\"built\":\"%s\",\"elf_sha256\":\"%s\","
                  "\"pending\":%s}",
                  a.slot, a.project, a.version, a.built, a.elf_sha256, a.pending_verify ? "true" : "false");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, body, HTTPD_RESP_USE_STRLEN);
}

esp_err_t on_upload(httpd_req_t* req) {
    auto* self = static_cast<EspOtaServer*>(req->user_ctx);
    return (self->handle_upload(req) == 0) ? ESP_OK : ESP_FAIL;
}

esp_err_t fail(httpd_req_t* req, const char* status, const char* msg) {
    ESP_LOGE(k_tag, "upload refused: %s", msg);
    httpd_resp_set_status(req, status);
    httpd_resp_send(req, msg, HTTPD_RESP_USE_STRLEN);
    return ESP_FAIL;
}

}  // namespace
#endif

bool EspOtaServer::start(uint16_t port, const char* key, const std::atomic<bool>* allow) noexcept {
#if defined(PERABOT_OTA_SERVER)
    if (running_ || key == nullptr || key[0] == '\0' || allow == nullptr) return false;
    key_ = key;
    allow_ = allow;
    // The copy buffer in PSRAM (internal RAM is short in the debug build). esp_ota_write copies it before writing.
    buf_ = static_cast<uint8_t*>(heap_caps_malloc(k_buf_bytes, MALLOC_CAP_SPIRAM));
    if (buf_ == nullptr) return false;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = port;
    cfg.ctrl_port = static_cast<uint16_t>(port + 1u);
    cfg.core_id = 0;                // never on CTRL's core
    cfg.task_priority = 4;          // above lwIP (3) and TELEM (2), below every robot task
    cfg.stack_size = 5120;
    cfg.max_uri_handlers = 4;
    cfg.max_open_sockets = 2;
    cfg.recv_wait_timeout = 10;     // s: a stalled upload is given up (the running image is untouched)
    httpd_handle_t h = nullptr;
    if (httpd_start(&h, &cfg) != ESP_OK) return false;
    httpd_uri_t info{};
    info.uri = "/info";
    info.method = HTTP_GET;
    info.handler = on_info;
    httpd_uri_t up{};
    up.uri = "/ota";
    up.method = HTTP_POST;
    up.handler = on_upload;
    up.user_ctx = this;
    if (httpd_register_uri_handler(h, &info) != ESP_OK || httpd_register_uri_handler(h, &up) != ESP_OK) {
        httpd_stop(h);
        return false;
    }
    server_ = h;
    running_ = true;
    ESP_LOGI(k_tag, "OTA server on port %u (tools/ota.py)", static_cast<unsigned>(port));
    return true;
#else
    (void)port;
    (void)key;
    (void)allow;
    return false;
#endif
}

int EspOtaServer::handle_upload(void* r) noexcept {
#if defined(PERABOT_OTA_SERVER)
    auto* req = static_cast<httpd_req_t*>(r);
    char got[72] = {};
    if (httpd_req_get_hdr_value_str(req, "X-Perabot-Key", got, sizeof(got)) != ESP_OK || std::strcmp(got, key_) != 0) {
        return fail(req, "403 Forbidden", "wrong or missing X-Perabot-Key");
    }
    if (!allow_->load(std::memory_order_acquire)) {
        return fail(req, "409 Conflict", "robot is running: stop it first");
    }
    const esp_partition_t* target = esp_ota_get_next_update_partition(nullptr);
    if (target == nullptr) return fail(req, "500 Internal Server Error", "no OTA slot (partition table?)");
    if (req->content_len == 0u || req->content_len > target->size) {
        return fail(req, "413 Payload Too Large", "image empty or bigger than the slot");
    }
    if (busy_.exchange(true)) return fail(req, "409 Conflict", "another upload is running");

    ESP_LOGW(k_tag, "upload %u bytes -> %s", static_cast<unsigned>(req->content_len), target->label);
    esp_ota_handle_t h = 0;
    // Sequential: erases sector by sector as it writes (no multi-second erase of the whole slot up front).
    if (esp_ota_begin(target, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK) {
        busy_.store(false);
        return fail(req, "500 Internal Server Error", "esp_ota_begin failed");
    }
    size_t left = req->content_len;
    int timeouts = 0;
    while (left > 0u) {
        const int n = httpd_req_recv(req, reinterpret_cast<char*>(buf_), (left < k_buf_bytes) ? left : k_buf_bytes);
        if (n == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 3) continue;
        if (n <= 0) {
            esp_ota_abort(h);
            busy_.store(false);
            return fail(req, "408 Request Timeout", "upload cut off: nothing changed");
        }
        timeouts = 0;
        if (esp_ota_write(h, buf_, static_cast<size_t>(n)) != ESP_OK) {
            esp_ota_abort(h);
            busy_.store(false);
            return fail(req, "500 Internal Server Error", "flash write failed: nothing changed");
        }
        left -= static_cast<size_t>(n);
    }
    // esp_ota_end checks the image (magic, chip, segments, SHA-256 digest).
    if (esp_ota_end(h) != ESP_OK) {
        busy_.store(false);
        return fail(req, "400 Bad Request", "image check failed (not an ESP32-S3 app / corrupted): nothing changed");
    }
    if (esp_ota_set_boot_partition(target) != ESP_OK) {
        busy_.store(false);
        return fail(req, "500 Internal Server Error", "could not set the boot slot: nothing changed");
    }
    httpd_resp_sendstr(req, "OK: rebooting into the new image");
    ESP_LOGW(k_tag, "upload OK, rebooting into %s", target->label);
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return 0;
#else
    (void)r;
    return -1;
#endif
}

}  // namespace perabot::hal
