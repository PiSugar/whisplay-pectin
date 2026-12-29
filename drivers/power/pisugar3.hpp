#pragma once
#include <stdint.h>

namespace pectin::pisugar3 {
using Reader=bool (*)(uint8_t,uint8_t &);
void start(Reader read);
constexpr uint8_t address=0x57;

// The MCU also answers in its bootloader. Only the application exposes
// battery telemetry. Check the vendor string before accepting any readings.
template<class Read> bool identify(Read read) {
    uint8_t value;
    if (!read(0,value) || value!=3 || !read(1,value) || value!=0x0f) return false;
    constexpr char vendor[]="www.pisugar.com";
    for (unsigned i=0;i<sizeof(vendor)-1;++i)
        if (!read(0xf0+i,value) || value!=vendor[i]) return false;
    return true;
}

struct Sample {
    unsigned millivolts, percent;
    bool external, chargeEnabled;
    bool charging() const { return external && chargeEnabled && percent<100; }
    bool operator==(const Sample &) const = default;
};

template<class Read> bool sample(Read read, Sample &out) {
    uint8_t status,level,hi,lo,check;
    // Individual byte transactions can straddle an MCU voltage update.
    if (!read(2,status) || !read(0x2a,level) || level>100 ||
        !read(0x22,hi) || !read(0x23,lo) || !read(0x22,check) || check!=hi) return false;
    unsigned mv=(unsigned(hi)<<8)|lo;
    if (!mv || mv==0xffff) return false;
    out={mv,level,bool(status&0x80),bool(status&0x40)};
    return true;
}
}
