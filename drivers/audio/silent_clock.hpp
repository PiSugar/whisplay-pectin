// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>

namespace pectin::silent_clock {

// A sample buffer that no hardware reads. Positions follow from the nanoseconds since the start,
// so late timers and rounding do not add up.
struct Ring {
    uint32_t hz, frames;

    constexpr uint64_t position(uint64_t ns) const noexcept {
        return ns / kSecond * hz + ns % kSecond * hz / kSecond;
    }
    constexpr uint32_t frame(uint64_t ns) const noexcept { return static_cast<uint32_t>(position(ns) % frames); }
    constexpr uint64_t wraps(uint64_t ns) const noexcept { return position(ns) / frames; }
    // The first nanosecond after so many wraps.
    constexpr uint64_t wrap_time(uint64_t wraps) const noexcept {
        const uint64_t at = wraps * frames;
        return at / hz * kSecond + (at % hz * kSecond + hz - 1) / hz;
    }
    constexpr uint32_t ms_to_next_wrap(uint64_t ns) const noexcept {
        return static_cast<uint32_t>((wrap_time(wraps(ns) + 1) - ns + 999'999) / 1'000'000);
    }

private:
    static constexpr uint64_t kSecond = 1'000'000'000;
};

} // namespace pectin::silent_clock
