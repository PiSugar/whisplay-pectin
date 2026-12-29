#include "gt911.hpp"
#include <cassert>
#include <cstring>
#include <cstdio>
#include <initializer_list>

using namespace pectin::gt911;
int main() {
    for (uint16_t x : {0,479}) for (uint16_t y : {0,639}) {
        const Point p{0,x,y};
        const auto portrait=location(p,0), landscape=location(p,90);
        assert(portrait.x==(x ? 65536 : 0) && portrait.y==(y ? 65536 : 0));
        assert(landscape.x==(y ? 65536 : 0) && landscape.y==(x ? 0 : 65536));
    }
    Frame f{};
    uint8_t packets[40]={1,0,0,0,0,0,0,0, 2,0xdf,1,0x7f,2};
    bool ack=false,fail=false;
    uint8_t status=0x82;
    auto transfer=[&](const uint8_t *tx,unsigned n,uint8_t *rx,unsigned len) {
        assert(tx[0]==0x81);
        if (!len) {
            assert(n==3 && tx[1]==0x4e && !tx[2] && !rx);
            ack=true;
        } else if (tx[1]==0x4e) {
            assert(n==2 && len==1);
            *rx=status;
        } else {
            assert(n==2 && tx[1]==0x4f && len==16);
            if (fail) return false;
            memcpy(rx,packets,len);
        }
        return true;
    };
    assert(read(transfer,f)==Result::ready && ack && f.count==2);
    assert(f.points[0].x==479 && f.points[0].y==639 && !f.points[1].x && !f.points[1].y);
    const auto last=f;
    status=0x80;
    assert(read(transfer,f)==Result::ready && !f.count);
    unsigned count=0;
    Pointer pointer{};
    auto emit=[&](Point p,bool range,bool down) {
        assert(p.id==1);
        assert(range==(count%4!=3) && down==(count%4<2));
        if (count%4) assert(p.x==42);
        ++count;
    };
    Frame reordered{{last.points[1],last.points[0]},2};
    reordered.points[1].x=42;
    for (bool second : {false,true}) {
        pointer.update(last,emit);
        pointer.update(reordered,emit);
        Frame remaining{{last.points[1]},unsigned(second)};
        pointer.update(remaining,emit);
        pointer.update(remaining,emit);
        pointer.update(f,emit);
        assert(!pointer.held && !pointer.waiting);
    }
    assert(count==8);
    assert(!pointer.beginWake(f,true) && !pointer.beginWake(last,false));
    assert(pointer.beginWake(last,true));
    pointer.update(last,emit);
    assert(!pointer.beginWake(reordered,true));
    pointer.update(reordered,emit);
    assert(!pointer.beginWake(last,false));
    pointer.update(last,emit);
    pointer.update(f,emit);
    assert(count==8 && !pointer.waiting && !pointer.held);
    pointer.update(last,emit);
    assert(!pointer.beginWake(reordered,true));
    pointer.update(reordered,emit);
    pointer.update(f,emit);
    assert(count==12 && !pointer.held && !pointer.waiting);
    ack=false;
    status=0;
    assert(read(transfer,f)==Result::idle && !ack);
    uint64_t elapsed=0;
    auto clock=[&]{return elapsed;};
    auto wait=[&](unsigned ms){elapsed+=ms*1000;};
    assert(readPending(transfer,f,clock,wait)==Result::idle && elapsed==20000 && !ack);
    elapsed=0;
    auto delayed=[&](unsigned ms){wait(ms); if (elapsed>=10000) status=0x82;};
    assert(readPending(transfer,f,clock,delayed)==Result::ready && elapsed==10000 && ack && f.count==2);
    elapsed=0;
    auto noAck=[&](const uint8_t *tx,unsigned n,uint8_t *rx,unsigned len) {
        return len && transfer(tx,n,rx,len);
    };
    assert(readPending(noAck,f,clock,wait)==Result::ioError && !elapsed);
    ack=false;
    status=0x86;
    assert(read(transfer,f)==Result::invalid && ack);
    ack=false;
    status=0x82;
    fail=true;
    assert(read(transfer,f)==Result::ioError && ack);
    packets[8]=1;
    assert(!f.decode(packets,2) && !f.count);
    packets[8]=2;
    packets[9]=0xe0;
    assert(!f.decode(packets,2) && !f.count);
    packets[9]=0xdf;
    for (unsigned i=2;i<5;++i) packets[8*i]=i+1;
    assert(f.decode(packets,5) && f.count==5);
    puts("PASS GT911 reports, display wake, releases, bounds and acknowledgements");
}
