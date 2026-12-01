#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace perabot::core {

using critical_enter_fn = void (*)(void* ctx);
using critical_exit_fn = void (*)(void* ctx);

/**
 * @brief Latest-value mailbox for payloads up to 128 bytes.
 * Uses a caller-provided critical section hook (e.g., FreeRTOS spinlock) so
 * readers and writers never block or suffer priority inversion.
 */
template <typename T>
class mailbox {
public:
    static_assert(sizeof(T) <= 128u, "mailbox payload must be <= 128 bytes");

    mailbox()
        : value_{},
          has_value_(false),
          enter_fn_(nullptr),
          exit_fn_(nullptr),
          lock_ctx_(nullptr) {}

    /**
     * @brief Configures optional critical-section enter/exit callbacks.
     */
    void set_critical_hooks(critical_enter_fn enter_fn, critical_exit_fn exit_fn, void* ctx) {
        enter_fn_ = enter_fn;
        exit_fn_ = exit_fn;
        lock_ctx_ = ctx;
    }

    /**
     * @brief Overwrites the stored item atomically with respect to readers/writers.
     */
    void write(const T& item) {
        lock();
        std::memcpy(&value_, &item, sizeof(T));
        has_value_ = true;
        unlock();
    }

    /**
     * @brief Copies the latest item into out if at least one write occurred.
     * @return true if a valid item was read, false if mailbox is still empty.
     */
    bool read(T& out) const {
        lock();
        const bool ok = has_value_;
        if (ok) {
            std::memcpy(&out, &value_, sizeof(T));
        }
        unlock();
        return ok;
    }

private:
    void lock() const {
        if (enter_fn_ != nullptr) {
            enter_fn_(lock_ctx_);
        }
    }

    void unlock() const {
        if (exit_fn_ != nullptr) {
            exit_fn_(lock_ctx_);
        }
    }

    mutable T value_;
    mutable bool has_value_;
    critical_enter_fn enter_fn_;
    critical_exit_fn exit_fn_;
    void* lock_ctx_;
};

}  // namespace perabot::core