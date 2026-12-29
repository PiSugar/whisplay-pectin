#pragma once
#include <stdint.h>

namespace pectin::whisplay_audio {
// 50 MHz reference -> 1536 MHz VCO -> 61.44 MHz -> 3.072 MHz BCLK.
constexpr uint32_t rate=48000, slots=2, slotBits=32, bclk=rate*slots*slotBits;
constexpr uint64_t feedback=((uint64_t(bclk)*20*5*5<<24)+25000000)/50000000;
constexpr uint32_t frames=12288, bytes=frames*8;
constexpr uint64_t fifo=0xc0400a01c8ULL;
constexpr uint32_t valid=1u<<31, last=1u<<30;
struct alignas(64) Block {
    uint64_t source, destination, transfersMinusOne, next;
    uint32_t control, flags;
    uint64_t status[3];
};
static_assert(sizeof(Block)==64);
constexpr Block playback(uint64_t bus) {
    // 32-bit words, four transfers per burst. Only the memory address increments.
    return {bus, fifo, bytes/4-1, bus+bytes,
            (1u<<6)|(2u<<8)|(2u<<11)|(1u<<14)|(1u<<18),
            valid|last|(1u<<6)|(3u<<7)|(1u<<15)|(3u<<16), {}};
}
constexpr Block capture(uint64_t bus) {
    // One 32-bit FIFO read per slot. Only the destination increments.
    return {0xc0400a01c0ULL, bus, bytes/4-1, bus+bytes,
            (1u<<4)|(2u<<8)|(2u<<11)|(1u<<14)|(1u<<18),
            playback(bus).flags, {}};
}
// Left-justified signed PCM24 to IEEE binary32 without kernel FP instructions.
constexpr uint32_t normalized(uint32_t word) {
    const uint32_t sign=word&0x80000000u;
    const uint32_t sample=word&0xffffff00u;
    const uint32_t mag=sign ? 0u-sample : sample;
    if (!mag) return 0;
    const unsigned shift=__builtin_clz(mag);
    return sign | ((127u-shift)<<23) | ((mag<<shift)>>8 & 0x7fffffu);
}
constexpr bool position(uint64_t bus, uint64_t current, uint32_t &frame) {
    if (current<bus || current-bus>bytes) return false;
    frame=uint32_t(current-bus)/8%frames;
    return true;
}
// All four stereo pairs share one TX DMA port. Only SDO0 is wired to the DAC.
template<class IO> unsigned transmitters(IO &io) {
    unsigned mask=0;
    for (unsigned pair=0;pair<4;++pair)
        mask|=(io.rd32(0x2c+pair*0x40)&1u)<<pair;
    return mask;
}
template<class IO> bool stereo(IO &io) {
    for (unsigned pair=0;pair<4;++pair) io.wr32(0x2c+pair*0x40,0);
    io.wr32(0x10,16); // 64 clocks per frame
    io.wr32(0x34,5);
    io.wr32(0x4c,7);
    io.wr32(0x3c,0x33);
    io.wr32(0x2c,1);
    return transmitters(io)==1;
}
constexpr uint32_t slot(int32_t pcm24) { return uint32_t(pcm24)<<8; }
}
