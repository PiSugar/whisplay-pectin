#include "pisugar3.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
using namespace pectin::pisugar3;

int main() {
    uint8_t regs[256]={3,15};
    std::memcpy(regs+0xf0,"www.pisugar.com",16);
    int missing=-1;
    auto read=[&](uint8_t reg,uint8_t &value) {
        value=regs[reg];
        return reg!=missing;
    };
    assert(identify(read));
    for (int index=0;index<256;++index) {
        if (index>1 && (index<0xf0 || index==0xff)) continue;
        missing=index;
        assert(!identify(read));
        missing=-1;
        regs[index]^=0xff;
        assert(!identify(read));
        regs[index]^=0xff;
    }
    Sample s{};
    assert(!sample(read,s));
    regs[0x22]=0x0f;
    regs[0x23]=0xa0;
    for (unsigned flags=0;flags<256;++flags) {
        regs[2]=flags;
        regs[0x2a]=flags%101;
        assert(sample(read,s));
        assert(s.millivolts==4000 && s.percent==flags%101);
        assert(s.external==bool(flags&128) && s.chargeEnabled==bool(flags&64));
        assert(s.charging()==((flags&192)==192 && s.percent<100));
    }
    auto last=s;
    regs[0x2a]=101;
    assert(!sample(read,s) && last==s);
    regs[0x2a]=0;
    missing=0x23;
    assert(!sample(read,s) && last==s);
    missing=-1;
    assert(!sample([&](uint8_t reg,uint8_t &value){
        if (reg==0x23) ++regs[0x22];
        return read(reg,value);
    },s) && last==s);
    puts("PASS PiSugar 3 identity, power flags and incomplete readings");
}
