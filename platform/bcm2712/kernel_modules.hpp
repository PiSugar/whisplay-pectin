#pragma once
#include "firmware_tree.hpp"

namespace pectin::firmware {

// Whether cmdline.txt loads a Linux module, given with "_". As in Linux, "-" and "_" are the same, and
// repeated options add up.
template<size_t N>
bool loads(FdtValue arguments, const char (&module)[N]) noexcept {
    constexpr char option[] = "modules_load=";
    constexpr uint32_t option_length = sizeof option - 1;
    const auto *s = arguments.bytes;
    uint32_t end = 0;
    while (s && end < arguments.size && s[end]) ++end;
    const auto space = [](uint8_t c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; };
    const auto same = [&](uint32_t at, const char *name, uint32_t length) {
        uint32_t n = 0;
        while (n < length && at + n < end && (s[at + n] == '-' ? '_' : s[at + n]) == static_cast<uint8_t>(name[n])) ++n;
        return n == length;
    };
    for (uint32_t i = 0; i < end;) {
        if (space(s[i])) {
            ++i;
            continue;
        }
        const bool list = same(i, option, option_length);
        if (list) i += option_length;
        while (i < end && !space(s[i])) {
            const uint32_t start = i;
            while (i < end && !space(s[i]) && s[i] != ',') ++i;
            if (list && i - start == N - 1 && same(start, module, N - 1)) return true;
            if (i < end && s[i] == ',') ++i;
        }
    }
    return false;
}

} // namespace pectin::firmware
