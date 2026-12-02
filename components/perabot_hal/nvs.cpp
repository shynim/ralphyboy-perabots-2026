#include "nvs.h"

#include <cstring>

#if defined(ESP_PLATFORM)
#include "esp_err.h"
#include "nvs.h"
#include "nvs_flash.h"
#endif

namespace perabot::hal {

namespace {

bool copy_ns_bounded(char* dst, size_t dst_cap, const char* src) {
    if (dst == nullptr || dst_cap == 0 || src == nullptr) {
        return false;
    }
    const size_t n = std::strlen(src);
    if (n == 0 || n >= dst_cap) {
        return false;
    }
    std::memcpy(dst, src, n + 1U);
    return true;
}

}  // namespace

EspNvsStore::~EspNvsStore() {
#if defined(ESP_PLATFORM)
    if (initialized_ && handle_ != 0U) {
        nvs_close(static_cast<nvs_handle_t>(handle_));
        handle_ = 0U;
    }
#endif
    initialized_ = false;
}

bool EspNvsStore::init(const char* ns_name) {
    initialized_ = false;
    handle_ = 0U;
    if (!copy_ns_bounded(ns_name_, sizeof(ns_name_), ns_name)) {
        return false;
    }

#if defined(ESP_PLATFORM)
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        err = nvs_flash_erase();
        if (err != ESP_OK) {
            return false;
        }
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return false;
    }

    nvs_handle_t h = 0;
    err = nvs_open(ns_name_, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return false;
    }
    handle_ = static_cast<uint32_t>(h);
#endif

    initialized_ = true;
    return true;
}

bool EspNvsStore::save_blob(const char* key, const void* data, size_t len) {
    if (!initialized_ || key == nullptr || key[0] == '\0' || data == nullptr || len == 0) {
        return false;
    }

#if defined(ESP_PLATFORM)
    const nvs_handle_t h = static_cast<nvs_handle_t>(handle_);
    const esp_err_t w_err = nvs_set_blob(h, key, data, len);
    if (w_err != ESP_OK) {
        return false;
    }
    const esp_err_t c_err = nvs_commit(h);
    return (c_err == ESP_OK);
#else
    return true;
#endif
}

bool EspNvsStore::load_blob(const char* key, void* data, size_t len, bool& found_out) {
    found_out = false;
    if (!initialized_ || key == nullptr || key[0] == '\0' || data == nullptr || len == 0) {
        return false;
    }

#if defined(ESP_PLATFORM)
    const nvs_handle_t h = static_cast<nvs_handle_t>(handle_);
    size_t required = 0;
    const esp_err_t q_err = nvs_get_blob(h, key, nullptr, &required);
    if (q_err == ESP_ERR_NVS_NOT_FOUND) {
        found_out = false;
        return true;
    }
    if (q_err != ESP_OK) {
        return false;
    }
    if (required != len) {
        return false;
    }
    size_t io_len = len;
    const esp_err_t r_err = nvs_get_blob(h, key, data, &io_len);
    if (r_err != ESP_OK || io_len != len) {
        return false;
    }
    found_out = true;
    return true;
#else
    return true;
#endif
}

}  // namespace perabot::hal
