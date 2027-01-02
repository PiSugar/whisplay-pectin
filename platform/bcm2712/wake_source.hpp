#pragma once
#include <stdint.h>

namespace pectin::power {
// Calls of kernel/shim/el2.c about an interrupt
inline uint64_t sleep_call(uint64_t id, uint32_t intid, bool on = true) noexcept {
    register uint64_t x0 __asm__("x0") = id;
    register uint64_t x1 __asm__("x1") = intid;
    register uint64_t x2 __asm__("x2") = on;
    __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2) : "memory");
    return x0;
}
inline bool ends_sleep(uint32_t intid, bool on = true) noexcept { return sleep_call(0x77770009ULL, intid, on) == 0; }
inline bool ended_sleep(uint32_t intid) noexcept { return sleep_call(0x7777000aULL, intid) == 1; }
// An event that macOS has already taken while it falls asleep: the next sleep ends at once.
inline void ends_next_sleep(uint32_t intid, bool on) noexcept { (void)sleep_call(0x7777000bULL, intid, on); }

} // namespace pectin::power
