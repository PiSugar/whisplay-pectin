#include "st7701p.hpp"
#include <cassert>
#include <cstdio>
#include <vector>
using namespace pectin::dsi;
struct Mock {
    std::vector<uint32_t> headers,words;
    bool idle=true, space=true;
    bool empty() { return idle; }
    bool payload(uint32_t v) { words.push_back(v); return space; }
    void submit(uint32_t h) { headers.push_back(h); }
};

int main() {
    Backlight light;
    assert(!light.highTime());
    light.off=false;
    assert(light.highTime()==2000);
    light.level=fullBrightness/4;
    assert(light.highTime()==500);
    light.off=true;
    assert(!light.highTime());
    light.off=false;
    assert(light.highTime()==500);
    light.level=0;
    assert(!light.highTime());
    int client, other;
    Picture picture{&client, 4};
    assert(!picture.consume(&other, 4) && !picture.consume(&client, 5));
    assert(!picture.consume(nullptr, 4) && !picture.consume(&client, 0));
    picture.invalidate(); // acquire for a second commit to the same surface
    assert(!picture.consume(&client, 4)); // still drawing
    picture = {&client, 4};
    assert(picture.consume(&client, 4));
    assert(!picture.consume(&client, 4)); // duplicate swap
    picture = {&client, 5};
    picture.invalidate(); // owner closed
    assert(!picture.consume(&client, 5));
    struct Registers {
        std::vector<uint32_t> writes;
        void wr32(unsigned reg,uint32_t value) {
            writes.push_back(reg);
            writes.push_back(value);
        }
    } dma;
    queueFrame(dma,0x1000120000ULL);
    queueFrame(dma,0x1100340000ULL);
    assert((dma.writes==std::vector<uint32_t>{0x14,1920,0x40,0x10,0x10,0x120000,
                                               0x14,1920,0x40,0x11,0x10,0x340000}));
    static_assert(desktopModes[0].w==1024 && desktopModes[0].h==768);
    static_assert(supportsDesktop(640,480) && !supportsDesktop(480,640));
    static_assert(!supportsDesktop(1024,480) && !supportsDesktop(1920,1080));
    for (const auto &mode:desktopModes) {
        assert(mode.w*width==mode.h*height);
        assert(mode.w<=2*height && mode.h<=2*width);
    }
    static_assert(area(width,height)==0x01df027f && byteCycles(line)==825);
    static_assert(laneHz==262500000 && refreshMilliHz==59273);
    static_assert(pattern(479,0)==0xffffff && pattern(0,0)==0xff0000);
    static_assert(pattern(479,639)==0x101010 && pattern(0,80)==0x00ff00);
    Mock m;
    unsigned elapsed=0;
    assert(initializePanel(m,[&](unsigned ms){elapsed+=ms;}));
    assert(elapsed==140 && m.headers.size()==35);
    assert(m.headers[0]==0x629 && m.words[0]==0x0177ff && m.words[1]==0x1300);
    assert(m.headers[2]==0x773a23 && m.headers[33]==0x1105 && m.headers[34]==0x2905);
    uint8_t data[18]{};
    assert(!packet(m,data,0) && !packet(m,data,18) && !packet(m,data,2,true));
    m.space=false;
    assert(!initializePanel(m,[](unsigned){assert(false);}));
    m.idle=false;
    assert(!packet(m,data,1) && m.headers.size()==35);
    puts("PASS RP1 DSI landscape bars, DCS and generic packets, FIFO failure");
}
