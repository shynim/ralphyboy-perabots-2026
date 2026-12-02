#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::hal {

struct rgb8 {
    uint8_t r;
    uint8_t g;
    uint8_t b;
};

class PixelOut {
public:
    virtual ~PixelOut() = default;
    virtual bool init(int gpio, size_t num_leds) = 0;
    virtual bool write_pixels(const rgb8* pixels, size_t count) = 0;
};

class EspRmtPixels final : public PixelOut {
public:
    EspRmtPixels() = default;
    ~EspRmtPixels() override;

    EspRmtPixels(const EspRmtPixels&) = delete;
    EspRmtPixels& operator=(const EspRmtPixels&) = delete;

    bool init(int gpio, size_t num_leds) override;
    bool write_pixels(const rgb8* pixels, size_t count) override;

    size_t num_leds() const { return num_leds_; }
    rgb8 last_pixel(size_t idx) const;

private:
    bool initialized_ = false;
    int gpio_ = -1;
    size_t num_leds_ = 0U;
    rgb8 cache_[8]{};
    void* chan_handle_ = nullptr;
    void* encoder_handle_ = nullptr;
};

}  // namespace perabot::hal
