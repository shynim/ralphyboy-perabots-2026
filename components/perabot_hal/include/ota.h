#pragma once

// Over-the-air flashing (debug builds) and the two-slot boot logic (all builds).
//
// The flash holds two app slots (partitions.csv ota_0 / ota_1). An upload goes into the slot that is NOT running, so
// a failed or cut upload changes nothing. The new image is checked (SHA-256, chip, size) before it is made the boot
// slot. With CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE a freshly uploaded image starts "pending": if it reboots before
// it calls ota_mark_valid() (a crash at boot, or an old bench without OTA) the bootloader goes back to the previous
// image. The bench marks itself valid only once it has proven it can take the next upload (WiFi up, server running).
//
// EspOtaServer: HTTP on the hotspot (debug builds only: CONFIG_PERABOT_TELEM_WIFI; stubs otherwise).
//   GET  /info  -> running slot, project, version, build time, ELF SHA-256 (the PC checks the new image runs)
//   POST /ota   -> the raw .bin as the body; header X-Perabot-Key must match the key. Refused (409) while
//                  `allow` is false (the robot is running). Reboots into the new image ~0.5 s after "OK".
// tools/ota.py does the PC side.

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace perabot::hal {

struct ota_app_info {
    char slot[17];          // partition label, e.g. "ota_0"
    char project[33];
    char version[33];
    char built[33];         // "date time"
    char elf_sha256[17];    // first 8 bytes, hex
    bool pending_verify;    // started by an upload, not yet confirmed
};

ota_app_info ota_running_info() noexcept;

// Confirms the running image (cancels the rollback). Harmless if it is already confirmed / flashed by cable.
bool ota_mark_valid() noexcept;

// Boots the other slot if it holds a valid image (e.g. back to the WiFi debug build from the competition build,
// no cable needed). Restarts on success; returns false if there is nothing valid to go to.
bool ota_boot_other_slot() noexcept;

class EspOtaServer {
public:
    EspOtaServer() = default;
    EspOtaServer(const EspOtaServer&) = delete;
    EspOtaServer& operator=(const EspOtaServer&) = delete;

    // Starts the HTTP server (WiFi must be initialised; it serves once an IP arrives). `allow` is read on every
    // upload; `key` must outlive the server. false = not built in or the server did not start.
    bool start(uint16_t port, const char* key, const std::atomic<bool>* allow) noexcept;
    bool running() const noexcept { return running_; }
    // An upload is being written (the robot must not start a run).
    bool busy() const noexcept { return busy_.load(std::memory_order_acquire); }

    // Called from the HTTP server task only.
    int handle_upload(void* req) noexcept;

private:
    bool running_ = false;
    const char* key_ = nullptr;
    const std::atomic<bool>* allow_ = nullptr;
    std::atomic<bool> busy_{false};
    void* server_ = nullptr;
    uint8_t* buf_ = nullptr;
};

}  // namespace perabot::hal
