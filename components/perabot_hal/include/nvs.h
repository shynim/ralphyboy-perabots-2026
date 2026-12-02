#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::hal {

class Store {
public:
    virtual ~Store() = default;
    virtual bool init(const char* ns_name) = 0;
    virtual bool save_blob(const char* key, const void* data, size_t len) = 0;
    virtual bool load_blob(const char* key, void* data, size_t len, bool& found_out) = 0;
};

class EspNvsStore final : public Store {
public:
    EspNvsStore() = default;
    ~EspNvsStore() override;

    EspNvsStore(const EspNvsStore&) = delete;
    EspNvsStore& operator=(const EspNvsStore&) = delete;

    bool init(const char* ns_name) override;
    bool save_blob(const char* key, const void* data, size_t len) override;
    bool load_blob(const char* key, void* data, size_t len, bool& found_out) override;

private:
    bool initialized_ = false;
    uint32_t handle_ = 0U;
    char ns_name_[16]{};
};

}  // namespace perabot::hal
