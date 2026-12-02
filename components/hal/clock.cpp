#include "clock.h"

#if defined(ESP_PLATFORM)
#include "esp_timer.h"
#endif

namespace perabot::hal {

uint64_t EspSystemClock::now_us() const {
#if defined(ESP_PLATFORM)
    const int64_t t = esp_timer_get_time();
    return (t > 0) ? static_cast<uint64_t>(t) : 0ULL;
#else
    return 0ULL;
#endif
}

}  // namespace perabot::hal
