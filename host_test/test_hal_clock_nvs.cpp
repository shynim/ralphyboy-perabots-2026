#include <cassert>
#include <cstdio>
#include <cstring>

#include "clock.h"
#include "nvs.h"
#include "types.h"
#include "units.h"

namespace {

class MemoryStore final : public perabot::hal::Store {
public:
    bool init(const char* ns_name) override {
        if (ns_name == nullptr || ns_name[0] == '\0' || std::strlen(ns_name) >= sizeof(ns_)) {
            return false;
        }
        std::strcpy(ns_, ns_name);
        has_blob_ = false;
        blob_len_ = 0;
        return true;
    }

    bool save_blob(const char* key, const void* data, size_t len) override {
        if (ns_[0] == '\0' || key == nullptr || key[0] == '\0' || data == nullptr || len == 0 || len > sizeof(buf_)) {
            return false;
        }
        std::strcpy(key_, key);
        std::memcpy(buf_, data, len);
        blob_len_ = len;
        has_blob_ = true;
        return true;
    }

    bool load_blob(const char* key, void* data, size_t len, bool& found_out) override {
        found_out = false;
        if (ns_[0] == '\0' || key == nullptr || key[0] == '\0' || data == nullptr || len == 0) {
            return false;
        }
        if (!has_blob_ || std::strcmp(key_, key) != 0) {
            found_out = false;
            return true;
        }
        if (len != blob_len_) {
            return false;
        }
        std::memcpy(data, buf_, len);
        found_out = true;
        return true;
    }

private:
    char ns_[16]{};
    char key_[16]{};
    uint8_t buf_[512]{};
    size_t blob_len_ = 0;
    bool has_blob_ = false;
};

void test_clock() {
    perabot::hal::TestClock clk(1000000ULL);
    assert(clk.now_us() == 1000000ULL);
    clk.advance_us(5000ULL);
    assert(clk.now_us() == 1005000ULL);
    clk.set_now_us(2500000ULL);
    assert(clk.now_us() == 2500000ULL);

    perabot::hal::EspSystemClock sys_clk;
    assert(sys_clk.now_us() == 0ULL);
}

void test_store_and_types() {
    MemoryStore store;
    assert(!store.init(""));
    assert(store.init("perabot_cal"));

    perabot::core::maze_clues in_clues{};
    in_clues.magic = 0x50424331U;
    in_clues.version = 1U;
    in_clues.crc32 = 0x12345678U;
    in_clues.blue_tiles = 2U;
    in_clues.green_tiles = 1U;
    in_clues.right_turns = 3U;
    in_clues.left_turns = 2U;
    in_clues.confidence = 0.95f;
    in_clues.valid = true;

    bool found = false;
    perabot::core::maze_clues out_clues{};
    assert(store.load_blob("clues", &out_clues, sizeof(out_clues), found));
    assert(!found);

    assert(store.save_blob("clues", &in_clues, sizeof(in_clues)));
    assert(store.load_blob("clues", &out_clues, sizeof(out_clues), found));
    assert(found);
    assert(out_clues.valid);
    assert(out_clues.blue_tiles == 2U);
    assert(out_clues.green_tiles == 1U);
    assert(out_clues.right_turns == 3U);
    assert(out_clues.left_turns == 2U);
    assert(perabot::core::clamp_float(out_clues.confidence, 0.0f, 1.0f) > 0.94f);
}

}  // namespace

int main() {
    test_clock();
    test_store_and_types();
    std::printf("PASS: test_hal_clock_nvs\n");
    return 0;
}
