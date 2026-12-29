#pragma once
#include "firmware_tree.hpp"

// Which microSD cards may queue commands, from dtparam=sd_cqe in config.txt.
namespace pectin::sd {

enum class Queueing : uint8_t { off, trusted, capable };

inline Queueing discover(firmware::Tree t) noexcept {
    constexpr auto slot = "/soc@107c000000/mmc@fff000";
    const auto value = t.get(slot, "supports-cqe");
    if (!t.enabled(slot) || value.size != 4) return Queueing::off;
    switch (firmware::load_be32(value.bytes)) {
    case 0: return Queueing::off;
    case 2: return Queueing::capable;
    default: return Queueing::trusted;   // as in Raspberry Pi's kernel
    }
}
} // namespace pectin::sd
