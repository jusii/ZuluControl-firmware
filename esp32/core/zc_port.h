/**
 * ZuluControl-firmware ESP32 port
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * https://www.gnu.org/licenses/gpl-3.0.html
 **/

// The few platform hooks the portable core needs: a lock that is safe from
// both an interrupt handler and a task, and the attribute that keeps
// interrupt-path code out of flash. ZC_ISR goes on definitions only; the
// small helpers the interrupt path calls are forced inline into them.

#pragma once

#if defined(ESP_PLATFORM)

#include "freertos/FreeRTOS.h"
#include "esp_attr.h"

#define ZC_ISR IRAM_ATTR
#define ZC_INLINE __attribute__((always_inline)) inline

namespace zc {
class Lock {
public:
   ZC_INLINE void lock() { portENTER_CRITICAL_SAFE(&mux_); }
   ZC_INLINE void unlock() { portEXIT_CRITICAL_SAFE(&mux_); }

private:
   portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};
}  // namespace zc

#else

#include <mutex>

#define ZC_ISR
#define ZC_INLINE inline

namespace zc {
// The unit tests run the master on one thread and the controller on another
class Lock {
public:
   void lock() { mutex_.lock(); }
   void unlock() { mutex_.unlock(); }

private:
   std::mutex mutex_;
};
}  // namespace zc

#endif

namespace zc {
class LockGuard {
public:
   ZC_INLINE explicit LockGuard(Lock& lock) : lock_(lock) { lock_.lock(); }
   ZC_INLINE ~LockGuard() { lock_.unlock(); }
   LockGuard(const LockGuard&) = delete;
   LockGuard& operator=(const LockGuard&) = delete;

private:
   Lock& lock_;
};
}  // namespace zc
