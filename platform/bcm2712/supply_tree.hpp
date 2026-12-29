#pragma once
#include "firmware_tree.hpp"

// The power supply, as far as it described itself to the bootloader: what it is rated for, not what the Pi draws.
// https://www.raspberrypi.com/documentation/computers/configuration.html
namespace pectin::supply {

// A property as the firmware wrote it: big-endian 32-bit values.
template <uint32_t N> struct Raw {
    uint8_t bytes[4 * N];
    uint32_t size;
    void read(firmware::FdtValue v) noexcept {
        size = v.bytes && v.size <= sizeof bytes && v.size % 4 == 0 ? v.size : 0;
        for (uint32_t i = 0; i < size; ++i) bytes[i] = v.bytes[i];
    }
    uint32_t operator[](uint32_t i) const noexcept { return 4 * i < size ? firmware::load_be32(bytes + 4 * i) : 0; }
};

struct Supply {
    uint32_t current;    // in milliamperes, zero if the bootloader doesn't say
    uint32_t millivolts; // zero if the supply sent no list
    bool official;       // Raspberry Pi's 27 W supply
    Raw<2> id;           // USB vendor ID and product VDO, only from Raspberry Pi's own supply
    Raw<7> objects;      // what the supply offers, as USB PD power data objects

    constexpr uint32_t watts() const noexcept {
        return static_cast<uint32_t>(uint64_t(current) * millivolts / 1000000);
    }
};

inline Supply read(firmware::Tree t) noexcept {
    Supply s{};
    const auto limit = t.get("/chosen/power", "max_current");
    if (limit.bytes && limit.size == 4) s.current = firmware::load_be32(limit.bytes);
    s.objects.read(t.get("/chosen/power", "usbpd_power_data_objects"));
    s.id.read(t.get("/chosen/power", "rpi_power_supply"));
    // USB PD puts a fixed 5 V first, the only voltage a Pi 5 uses, in units of 50 mV and 10 mA.
    const uint32_t first = s.objects[0], volts = (first >> 10 & 0x3ff) * 50, amperes = (first & 0x3ff) * 10;
    if (first >> 30 == 0 && volts >= 4750 && volts <= 5500 && amperes) {
        s.millivolts = volts;
        // PSU_MAX_CURRENT in the bootloader settings can raise max_current, but not what the supply offers.
        if (!s.current || amperes < s.current) s.current = amperes;
    }
    // The product ID is the upper half of the product VDO. A supply of any other make has no such property.
    s.official = s.id[0] == 0x2e8a && s.id[1] >> 16 == 0x000f;
    return s;
}
} // namespace pectin::supply
