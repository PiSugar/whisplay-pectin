// Whisplay Plus desktop scanout and the opt-in static pattern test.
// RP1 register references and limits are recorded in docs/whisplay-plus.md.
#include "st7701p.hpp"
#include "edges.hpp"
#include "rp1.hpp"
#include "platform.hpp"
#include "io_sync.hpp"

namespace pectin::dsi {
namespace {
constexpr unsigned enable=1u<<11, sourceMask=31u<<5;
constexpr unsigned cfgControl=0xc4, cfgDivider=0xc8;
constexpr unsigned pixelControl=0x20, pixelDivider=0x24, pixelFraction=0x28;
constexpr unsigned phyStatus=0xb0, packetStatus=0x74;
platform::UncachedDmaRegion image;
constexpr unsigned frameStartFlag=4;
uint32_t sequence, underflows, errors;
void (*notifyFrame)();

struct Link {
    MmioRegion host, dma, cfg, video;
    unsigned sent=0;

    bool wait(unsigned reg, uint32_t mask, uint32_t expected, unsigned budget=30000) {
        return platform::wait_us_until(budget,20,[&] {
            const auto value=host.rd32(reg);
            return value!=UINT32_MAX && (value&mask)==expected;
        });
    }
    bool empty() { return wait(packetStatus,15,5); }
    bool payload(uint32_t word) {
        if (!wait(packetStatus,8,0)) return false;
        host.wr32(0x70,word);
        return true;
    }
    void submit(uint32_t hdr) { host.wr32(0x6c,hdr); ++sent; }

    void phyWrite(unsigned index,unsigned value) {
        // The falling test clock latches the address, the rising edge the data.
        host.wr32(0xb8,0x10000|index);
        host.wr32(0xb4,0);
        (void)host.rd32(0xb8);
        host.wr32(0xb8,value);
        host.wr32(0xb4,2);
    }

    bool lock() {
        host.wr32(0xa0,0);
        host.wr32(0xb4,2);
        host.wr32(0xb8,0);
        host.wr32(0xb4,3);
        kpi_IODelay(2);
        host.wr32(0xb4,2);
        kpi_IODelay(2);
        phyWrite(0x44,4<<1); // 250..269 Mbps
        phyWrite(0x19,0x30);
        phyWrite(0x17,divisor-1);
        phyWrite(0x18,0x80|((multiplier-1)>>5));
        phyWrite(0x18,(multiplier-1)&31);
        constexpr unsigned polarity[]={0x35,0x45,0x55,0x85,0x95};
        for (auto index:polarity) phyWrite(index,0);
        kpi_IODelay(2);
        host.wr32(0xa0,1);
        kpi_IODelay(2);
        host.wr32(0xa0,3);
        // D-PHY transition budgets in byte periods for this frequency band.
        host.wr32(0x98,(24u<<16)|48u);
        host.wr32(0x9c,(17u<<16)|38u);
        return wait(phyStatus,1,1,150000);
    }

    void configure() {
        constexpr unsigned escapeDiv=2, timeoutDiv=80;
        constexpr unsigned timeout=24*line*height/(7*timeoutDiv*2);
        constexpr unsigned lpBytes=((byteCycles(line)-4-17-38)/escapeDiv-24)/16;
        host.wr32(0xa4,1); // two lanes
        host.wr32(0x0c,0); // video VC
        host.wr32(0x30,0); // command VC
        host.wr32(0x10,5); // 24-bit RGB
        host.wr32(0x14,0);
        host.wr32(0x34,1); // command mode until the panel wakes
        host.wr32(0x38,0xbf02); // burst, LP commands and LP blanking
        host.wr32(0x68,0x010f7f00);
        host.wr32(0x2c,5); // EoTp and bus turnaround
        host.wr32(0x08,(timeoutDiv<<8)|escapeDiv);
        host.wr32(0x78,(timeout<<16)|0x40);
        host.wr32(0x8c,0xd00);
        host.wr32(0x18,lpBytes<<16);
        constexpr unsigned timing[]={width,0,0,byteCycles(hsync),byteCycles(hback),
                                     byteCycles(line),vsync,vback,vfront,height};
        for (unsigned i=0;i<10;++i) host.wr32(0x3c+4*i,timing[i]);
    }

    void stream(uint64_t address) {
        host.wr32(0x34,0);
        dma.wr32(0x18,area(width,height));
        dma.wr32(0x1c,area(hsync,vsync));
        dma.wr32(0x20,area(hsync+hback,vsync+vback));
        dma.wr32(0x24,area(hfront,vfront));
        constexpr unsigned rgb=23|(15<<5)|(7<<10);
        constexpr unsigned mask=0x3fc|(0x3fc<<10)|(0x3fc<<20);
        dma.wr32(0x28,rgb|(rgb<<15));
        dma.wr32(0x2c,mask);
        dma.wr32(0x30,mask);
        dma.wr32(0x34,3<<16);
        dma.wr32(0x0c,0x782b0);
        dma.wr32(8,0x7f);
        // Static frame repeats in hardware. No CPU refresh loop or DMA IRQ.
        dma.wr32(0,(63u<<17)|(448u<<3)|3);
        queueFrame(dma,address);
    }
};

Link link;
bool started=false;
struct IOWorkLoop;
struct IOEventSource;
struct IOTimerEventSource;
extern "C" {
IOWorkLoop *kpi_pwrbtn_IOWorkLoop_workLoop();
IOTimerEventSource *kpi_IOTimerEventSource_create(uint32_t,OSObject *,void (*)(OSObject *,IOTimerEventSource *));
IOReturn kpi_IOTimerEventSource_setTimeoutUS(IOTimerEventSource *,uint32_t);
IOReturn kpi_IOWorkLoop_addEventSource(IOWorkLoop *,IOEventSource *);
}
IOLock *lightLock;
IOTimerEventSource *lightTimer;
Backlight light;
bool high;

// Only the panel owns GPIO22. A pending timeout always rechecks the
// current blanking state before driving the pin or scheduling another edge.
void driveLight(bool first) {
    const unsigned on=light.highTime();
    high=on && (first || !high || on==Backlight::period);
    header::board->bank.set(whisplay::backlight,high);
    if (on && on<Backlight::period)
        kpi_IOTimerEventSource_setTimeoutUS(lightTimer,high ? on : Backlight::period-on);
}
void pulse(OSObject *,IOTimerEventSource *) {
    platform::ScopedIoLock guard(lightLock);
    driveLight(false);
}
void interrupt(OSObject *,void *,IOService *,int) {
    auto &dma=link.dma;
    kpi_IOSimpleLockLock(header::board->edgeLock);
    const auto flags=dma.rd32(8);
    dma.wr32(8,flags);
    if (flags&2) __atomic_add_fetch(&underflows,1u,__ATOMIC_RELAXED);
    if (flags&0x20) __atomic_add_fetch(&errors,1u,__ATOMIC_RELAXED);
    if (flags&frameStartFlag) __atomic_add_fetch(&sequence,1u,__ATOMIC_RELEASE);
    rp1::msi::acknowledge(47);
    kpi_IOSimpleLockUnlock(header::board->edgeLock);
    if (flags&frameStartFlag) notifyFrame();
}

// CAM0 and DISP0 are mutually exclusive and share RP1 source 47 and vector 7.
bool route(header::Controller &b) {
    auto *nub=b.irq.nub;
    if (!nub || !b.edgeLock || kpi_IOService_registerInterrupt(nub,7,
            reinterpret_cast<OSObject *>(nub),interrupt,nullptr)) return false;
    if (kpi_IOService_enableInterrupt(nub,7) ||
        !rp1::msi::route(47,7,rp1::msi::Trigger::level)) {
        kpi_IOService_disableInterrupt(nub,7);
        kpi_IOService_unregisterInterrupt(nub,7);
        return false;
    }
    link.dma.wr32(8,0x7f);
    link.dma.wr32(4,frameStartFlag);
    link.cfg.wr32(0x2c,2);
    return true;
}

void start(header::Controller &b,uint64_t base,bool bars) {
    auto report=[&](const char *key,uint32_t value) {
        kpi_IORegistryEntry_setPropU64(b.gpio.node,key,value,32);
    };
    auto stage=[&](const char *value) {
        kpi_IORegistryEntry_setPropStr(b.gpio.node,"DSI0Stage",value);
    };
    if (started) return;
    auto &pins=b.bank;
    auto &clocks=b.clocks;
    auto &video=link.video;
    auto &host=link.host;
    auto &dma=link.dma;
    stage("mapping");
    if (!host.map(base+0x11c000,4096) || !dma.map(base+0x118000,4096) ||
        !link.cfg.map(base+0x120000,4096) || !video.map(base+0x1c000,4096)) return;

    using namespace whisplay;
    const auto mode=link.cfg.rd32(4), cfg=clocks.rd32(cfgControl), pixel=video.rd32(pixelControl);
    const auto div=clocks.rd32(cfgDivider), whole=video.rd32(pixelDivider), frac=video.rd32(pixelFraction);
    stage("ownership");
    report("DSI0Mux",mode);
    report("DSI0PixelControl",pixel);
    report("DSI0ConfigControl",cfg);
    if (mode==UINT32_MAX || cfg==UINT32_MAX || (pixel&enable) || link.cfg.rd32(0x2c) ||
        !pins.available(lcdReset) || !pins.available(backlight)) return;
    stage("buffer");
    if (!image.alloc(width*height*4,65536)) return;
    if (image.phys>platform::pcie::dma_base-image.size_bytes) {
        image.release();
        return;
    }
    auto *pixels=image.as<uint32_t>();
    if (bars) for (unsigned y=0;y<height;++y)
        for (unsigned x=0;x<width;++x) pixels[y*width+x]=pattern(x,y);
    platform::dsb_sy();

    const auto rst=pins.save(lcdReset), led=pins.save(backlight);
    clocks.wr32(cfgControl,cfg&~enable);
    kpi_IODelay(5);
    clocks.wr32(cfgDivider,2); // 50 MHz oscillator / 2
    clocks.wr32(cfgControl,(cfg&~sourceMask)|enable);
    kpi_IODelay(10);
    link.cfg.wr32(4,0);
    auto restore=[&] {
        link.cfg.wr32(4,mode);
        clocks.wr32(cfgControl,cfg&~enable);
        kpi_IODelay(5);
        clocks.wr32(cfgDivider,div);
        clocks.wr32(cfgControl,cfg);
        image.release();
    };
    stage("host");
    const auto version=host.rd32(0);
    report("DSI0Version",version);
    report("DSI0Power",host.rd32(4));
    if (!version || version==UINT32_MAX || host.rd32(4) || (dma.rd32(0x3c)&0xf8f) ||
        dma.rd32(4)) {
        restore();
        return;
    }

    auto shutdown=[&] {
        report("DSI0PHY",host.rd32(phyStatus));
        report("DSI0FIFO",host.rd32(packetStatus));
        pins.restore(backlight,led);
        pins.restore(lcdReset,rst);
        video.wr32(pixelControl,pixel);
        kpi_IODelay(5);
        video.wr32(pixelDivider,whole);
        video.wr32(pixelFraction,frac);
        host.wr32(4,0);
        host.wr32(0xa0,0);
        restore();
    };
    pins.mux(backlight,5,RP1NoPull,true,false);
    pins.mux(lcdReset,5,RP1NoPull,true,false);
    stage("pll");
    link.configure();
    if (!link.lock()) return shutdown();
    host.wr32(0x94,3);
    host.wr32(4,1);
    // DPI consumes two pixels per three DSI byte clocks.
    video.wr32(pixelDivider,1);
    video.wr32(pixelFraction,0x80000000u);
    video.wr32(pixelControl,(pixel&~sourceMask)|(3u<<5)|enable);
    stage("lanes");
    if (!link.wait(phyStatus,0x91,0x91)) return shutdown();
    kpi_IOSleep(12);
    pins.set(lcdReset,true);
    kpi_IOSleep(25);
    stage("panel");
    const bool ready=initializePanel(link,[](unsigned ms){ kpi_IOSleep(ms); });
    report("DSI0Commands",link.sent);
    if (!ready) return shutdown();
    if (b.config.priority.valid) {
        MmioRegion rc;
        if (rc.map(platform::kPcie2RcBase,0x10000)) {
            report("DSI0PreviousQoS",rc.rd32(0x4168));
            report("DSI0QoSApplied",b.config.priority.apply(rc));
            report("DSI0QoS",rc.rd32(0x4168));
            report("DSI0AXI",rc.rd32(0x416c));
        }
    }
    stage("scanout");
    link.stream(platform::phys_to_rp1_dma(image.phys));
    kpi_IOSleep(60);
    const auto status=dma.rd32(0x3c), flags=dma.rd32(8);
    report("DSI0DMA",status);
    report("DSI0Flags",flags);
    report("DSI0PHY",host.rd32(phyStatus));
    report("DSI0Errors0",host.rd32(0xbc));
    report("DSI0Errors1",host.rd32(0xc0));
    if (!(status&0xf8f) || (flags&0x22)) {
        dma.wr32(0,dma.rd32(0)&~3u);
        // Never release storage while RP1 may still be fetching pixels.
        for (unsigned i=0;i<100;++i) {
            if (!(dma.rd32(0x3c)&0xf8f)) return shutdown();
            kpi_IOSleep(1);
        }
        return stage("drain");
    }
    if (bars) {
        pins.set(backlight,true);
        stage("pattern");
    } else {
        stage("interrupt");
        if (!route(b)) return; // Keep the running black buffer pinned.
        stage("desktop");
    }
    started=true;
}
} // namespace

void test(header::Controller &b,uint64_t base) { start(b,base,true); }

bool desktop(Front &out,void (*frameStart)()) {
    auto *b=header::board;
    if (!b || !b->gpio.node || !b->config.panelReady || b->config.dsiTest || !frameStart) return false;
    notifyFrame=frameStart;
    start(*b,rp1::base(),false);
    if (!started) return false;
    lightLock=kpi_IOLockAlloc();
    auto *loop=lightLock ? kpi_pwrbtn_IOWorkLoop_workLoop() : nullptr;
    auto *timer=loop ? kpi_IOTimerEventSource_create(0xffu,reinterpret_cast<OSObject *>(b->gpio.node),pulse) : nullptr;
    if (timer && !kpi_IOWorkLoop_addEventSource(loop,reinterpret_cast<IOEventSource *>(timer))) lightTimer=timer;
    out={image.phys,reinterpret_cast<IOMemoryDescriptor *>(image.desc)};
    return true;
}

Stats stats() {
    return {__atomic_load_n(&sequence,__ATOMIC_ACQUIRE),
            __atomic_load_n(&underflows,__ATOMIC_RELAXED),
            __atomic_load_n(&errors,__ATOMIC_RELAXED)};
}

void blank(bool off) {
    platform::ScopedIoLock guard(lightLock);
    light.off=off;
    driveLight(true);
}

bool setBrightness(uint32_t level) {
    if (!lightTimer || level>fullBrightness) return false;
    platform::ScopedIoLock guard(lightLock);
    if (level!=light.level) {
        light.level=level;
        driveLight(true);
    }
    if (header::board->whisplayDiagnostics)
        kpi_IORegistryEntry_setPropU64(header::board->gpio.node,"DSI0BacklightUS",light.highTime(),32);
    return true;
}

uint32_t brightness() {
    platform::ScopedIoLock guard(lightLock);
    return light.level;
}

uint32_t flip(uint64_t physical) {
    const uint64_t address=platform::phys_to_rp1_dma(physical);
    header::EdgeGuard guard;
    queueFrame(link.dma,address);
    // Discard a pre-commit edge before accepting a new frame boundary.
    link.dma.wr32(8,frameStartFlag);
    return __atomic_load_n(&sequence,__ATOMIC_ACQUIRE);
}

bool latched(uint32_t previous) {
    return __atomic_load_n(&sequence,__ATOMIC_ACQUIRE)!=previous;
}
} // namespace pectin::dsi
