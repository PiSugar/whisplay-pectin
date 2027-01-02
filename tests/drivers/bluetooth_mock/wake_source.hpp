// SPDX-License-Identifier: MIT
#pragma once
#include "../../../kernel/shim/sleep.h"

namespace pectin::power {
inline LineSet sources{};
inline bool ends_sleep(uint32_t intid, bool on = true) noexcept {
    if (intid < 32 || intid >= SleepWords * 32) return false;
    set_line(sources, intid, on);
    return true;
}
}
