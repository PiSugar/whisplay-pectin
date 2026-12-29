#pragma once
#include "sd_tree.hpp"

// What a card says about queueing, its cache and power off, and which cards
// to believe. SD Physical Layer Simplified Specification 6.00, sections 5.7
// and 5.8.
namespace pectin::sdhci::card {

constexpr unsigned page = 512;

// Address of a register set: a function, and a byte in its 128 KiB.
struct Registers {
    uint8_t function = 0;
    uint32_t offset = 0;
    bool valid = false;
};

// CMD48 and CMD49 with a data block of one page, of which `bytes` count.
constexpr uint32_t extension(Registers set, unsigned offset, unsigned bytes) noexcept {
    return uint32_t(set.function) << 27 | (set.offset + offset) << 9 | (bytes - 1);
}

// Offsets in the performance registers.
enum Performance : unsigned { cache_support = 4, queue_depth = 6, cache_enable = 260, cache_flush = 261, queue_enable = 262 };
// Offsets in the power registers.
enum Power : unsigned { power_status = 1, power_setting = 2 };

struct Functions {
    Registers power, performance;
};

inline uint32_t little(const uint8_t *p, unsigned bytes) noexcept {
    uint32_t value = 0;
    while (bytes--) value = value << 8 | p[bytes];
    return value;
}

// General Information fills one or two pages. `size` is what was read.
inline unsigned general_bytes(const uint8_t *info) noexcept {
    const auto length = little(info + 2, 2);
    return little(info, 2) || length < 16 || length > 2 * page ? 0 : length;
}

inline Functions functions(const uint8_t *info, unsigned size) noexcept {
    constexpr unsigned header = 16, extension_bytes = 48;
    const unsigned length = general_bytes(info);
    if (!length || length > size) return {};
    Functions found;
    unsigned at = header;
    for (unsigned left = info[4]; left; --left) {
        if (at < header || at + extension_bytes > length) return {};
        const auto *e = info + at;
        const auto code = little(e, 2), address = little(e + 44, 4);
        // Both functions have one register set. A command can't cross a page,
        // and the performance registers fill one.
        if ((code == 1 || code == 2) && e[42] == 1) {
            auto &set = code == 1 ? found.power : found.performance;
            const unsigned used = code == 1 ? power_setting + 1 : page;
            const Registers r{uint8_t(address >> 18 & 15), address & 0x1ffff, true};
            if (set.valid || r.offset % page + used > page || address >> 22 || address >> 17 & 1) return {};
            set = r;
        }
        const auto next = little(e + 40, 2);
        if (!next) break;
        if (next < at + extension_bytes) return {};
        at = next;
    }
    return found;
}

// Tasks the card can hold, or 0 when it can't queue safely. The specification
// asks a card that queues for a cache and for power off notification.
inline unsigned queue_tasks(const uint8_t *power, const uint8_t *performance) noexcept {
    const unsigned depth = performance[queue_depth];
    if (!depth || depth > 31 || !(performance[cache_support] & 1) || !(power[power_status] & 0x10)) return 0;
    return depth + 1;
}

// The CID as the controller returns it, without the checksum.
struct Identity {
    uint8_t manufacturer, revision, month;
    uint16_t oem, year;
    uint32_t name;   // its first four characters

    explicit Identity(const uint32_t *cid) noexcept
        : manufacturer(uint8_t(cid[3] >> 16)), revision(uint8_t(cid[1] >> 16)), month(cid[0] & 15),
          oem(uint16_t(cid[3])), year(uint16_t(2000 + (cid[0] >> 4 & 255))),
          name(cid[2]) {}

    // Revision first, then the date, as Raspberry Pi's list compares them.
    uint32_t age() const noexcept { return uint32_t(revision) << 16 | uint32_t(year - 2000) << 4 | month; }
};

// Raspberry Pi's lists for its kernel (drivers/mmc/core/quirks.h).
inline bool trusted(const Identity &c) noexcept {
    const auto since = [&](uint8_t maker, uint16_t oem, uint8_t revision, unsigned year, unsigned month) {
        return c.manufacturer == maker && c.oem == oem &&
               c.age() >= (uint32_t(revision) << 16 | (year - 2000) << 4 | month);
    };
    return since(0xad, 0x4c53, 0x10, 2000, 0) ||  // Raspberry Pi's own cards, by Longsys
           since(0x74, 0x4a60, 0x20, 2026, 4);    // and by Transcend
}

// Cards that don't finish a cache flush, or stop answering after one.
inline bool broken_cache(const Identity &c) noexcept {
    const auto made = [&](uint8_t maker, uint16_t oem, unsigned first, unsigned last) {
        return c.manufacturer == maker && c.oem == oem && c.year >= first && c.year <= last;
    };
    return made(0x9f, 0x5449, 2019, 2022) ||      // Kingston Canvas Go! Plus
           (made(0x12, 0x3456, 2022, 2022) && c.month == 2 && c.name == 0x41535443 /* ASTC */) || // Gigastone
           made(0x1b, 0x534d, 2023, 2023) ||      // Samsung Pro Plus, Evo Plus and Pro Ultimate
           made(0x03, 0x5344, 2019, 2020);        // SanDisk Extreme and Extreme Pro
}

inline bool may_queue(sd::Queueing setting, const Identity &c) noexcept {
    return setting != sd::Queueing::off && !broken_cache(c) && (setting == sd::Queueing::capable || trusted(c));
}

} // namespace pectin::sdhci::card
