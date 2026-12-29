#pragma once
#include <stdint.h>

namespace pectin { struct IOMemoryDescriptor; }
namespace pectin::header { struct Controller; }
namespace pectin::dsi {
void test(header::Controller &, uint64_t base);
struct Front { uint64_t address; IOMemoryDescriptor *memory; };
bool desktop(Front &out,void (*frameStart)());
// Metal commits can each draw part of one CA framebuffer. Only its
// matching IOMFB desktop swap can consume a completed panel conversion.
// All transitions are serialized by the display's framebuffer lock.
struct Picture {
    void *task{};
    uint32_t surface{};
    void invalidate() { *this={}; }
    bool consume(void *owner, uint32_t sid) {
        if (!owner || owner != task || !sid || sid != surface) return false;
        invalidate();
        return true;
    }
};
struct Stats { uint32_t frames, underflows, errors; };
Stats stats();
void blank(bool off);
constexpr uint32_t fullBrightness=1u<<16;
// GPIO22 is active high. Use the 2 ms period of Whisplay's pwm-gpio overlay.
struct Backlight {
    static constexpr unsigned period=2000;
    uint32_t level=fullBrightness;
    bool off=true;
    unsigned highTime() const {
        return off ? 0 : (level*period+fullBrightness/2)/fullBrightness;
    }
};
bool setBrightness(uint32_t level);
uint32_t brightness();
uint32_t flip(uint64_t physical);
bool latched(uint32_t sequence);

constexpr unsigned width=480, height=640;
// RP1 DMA updates use a complete descriptor, including the unchanged
// XRGB8888 pitch. Writing the low word last commits the address.
template<class Registers>
void queueFrame(Registers &dma,uint64_t address) {
    dma.wr32(0x14,width*4);
    dma.wr32(0x40,uint32_t(address>>32));
    dma.wr32(0x10,uint32_t(address));
}

// The native login layout clips at 640x480. Offer a larger 4:3 desktop
// using the compositor's existing downscale pass, without retiming DSI.
struct DesktopMode { unsigned w,h; };
constexpr DesktopMode desktopModes[]={{1024,768},{height,width}};
constexpr bool supportsDesktop(unsigned w,unsigned h) {
    for (auto mode:desktopModes)
        if (w==mode.w && h==mode.h) return true;
    return false;
}

constexpr unsigned hsync=10, hback=30, hfront=30, vsync=4, vback=15, vfront=12;
constexpr unsigned line=width+hsync+hback+hfront;
constexpr unsigned byteCycles(unsigned pixels) { return pixels*3/2; }
constexpr uint32_t area(unsigned x,unsigned y) { return ((x-1)<<16)|(y-1); }

// Two RGB888 lanes, 22 MHz nominal. The nearest achievable lane rate
// with an even multiplier and 5..40 MHz PLL input is 262.5 MHz.
constexpr unsigned multiplier=42, divisor=8;
constexpr unsigned laneHz=50000000u*multiplier/divisor;
constexpr unsigned refreshMilliHz=uint64_t(laneHz)*1000/(12*line*(height+vsync+vback+vfront));
static_assert(laneHz>=250000000 && laneHz<270000000 && multiplier%2==0);

// Physical scan order. In landscape the white corner should be at top left.
constexpr uint32_t pattern(unsigned x,unsigned y) {
    constexpr uint32_t bars[]={0xff0000,0x00ff00,0x0000ff,0xffff00,0x00ffff,0xff00ff,0x808080,0x101010};
    if (x>=width-48 && y<48) return 0xffffff;
    return bars[y/(height/8)];
}

// The panel uses generic writes for its register pages, DCS for sleep/display.
template<class Host>
bool packet(Host &host,const uint8_t *p,unsigned n,bool dcs=false) {
    if (!n || n>17 || (dcs && n!=1) || !host.empty()) return false;
    uint32_t hdr=0;
    if (n<=2) {
        hdr=(dcs ? 0x05u : n==2 ? 0x23u : 0x13u) | (uint32_t(p[0])<<8);
        if (n==2) hdr|=uint32_t(p[1])<<16;
    } else {
        hdr=0x29u|(n<<8);
        for (unsigned i=0;i<n;i+=4) {
            uint32_t word=0;
            for (unsigned k=0;k<4 && i+k<n;++k) word|=uint32_t(p[i+k])<<(8*k);
            if (!host.payload(word)) return false;
        }
    }
    host.submit(hdr);
    return host.empty();
}
} // namespace pectin::dsi
