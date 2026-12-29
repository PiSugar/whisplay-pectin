#include "rp1_pcm.hpp"
#include <cassert>
#include <bit>
#include <cstdio>
using namespace pectin::whisplay_audio;
int main() {
    constexpr uint64_t base=0x1100030000ULL;
    constexpr auto block=playback(base);
    static_assert(block.next==base+98304 && block.source==base);
    static_assert(block.destination==0xc0400a01c8ULL && block.transfersMinusOne==24575);
    static_assert((block.flags>>30)==3 && alignof(Block)==64);
    constexpr auto rx=capture(base);
    static_assert(rx.source==0xc0400a01c0ULL && rx.destination==base);
    static_assert(rx.next==block.next && rx.transfersMinusOne==24575);
    static_assert((rx.control&0xf0)==0x10 && rx.flags==block.flags);
    for (int32_t sample=-8388608;sample<=8388607;++sample) {
        const auto bits=std::bit_cast<uint32_t>(float(sample)/8388608.0f);
        assert(normalized(slot(sample)|0x55)==bits);
    }
    // 24 fractional bits. The nearest representable feedback is within half a step.
    constexpr auto target=1536000000ULL<<24;
    static_assert(feedback*50000000<=target+25000000 && feedback*50000000>=target-25000000);
    static_assert(((feedback*50000000+(1ULL<<23))>>24)/500==3072000);
    static_assert(slot(-8388608)==0x80000000 && slot(8388607)==0x7fffff00 && slot(-1)==0xffffff00);
    struct Port {
        uint32_t regs[64]{};
        uint32_t rd32(unsigned offset) { return regs[offset/4]; }
        void wr32(unsigned offset, uint32_t value) { regs[offset/4]=value; }
    } port;
    for (unsigned mask=0;mask<16;++mask) {
        for (unsigned i=0;i<4;++i) port.wr32(0x2c+0x40*i,(mask>>i)&1);
        assert(transmitters(port)==mask);
        assert(stereo(port) && transmitters(port)==1);
        assert(port.rd32(16)==16 && port.rd32(0x34)==5);
    }
    uint32_t index=0;
    for (unsigned i=0;i<frames;++i) {
        assert(position(base,base+i*8,index) && index==i);
        assert(position(base,base+i*8+4,index) && index==i);
    }
    assert(position(base,base+bytes,index) && !index);
    assert(!position(base,base-4,index) && !position(base,base+bytes+4,index));
    puts("PASS RP1 I2S clock, stereo slots, DMA block and ring boundaries");
}
