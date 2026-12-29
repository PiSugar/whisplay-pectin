// Whisplay Plus playback and capture. Register and timing references in docs/whisplay-plus.md.
#include "whisplay_audio.hpp"
#include "rp1_pcm.hpp"
#include "../gpio/controller.hpp"
#include "platform.hpp"
#include "rp1.hpp"

namespace pectin::whisplay_audio {
namespace {
MmioRegion i2s, dma, pll;
IOLock *streamLock;
using Notify=void (*)(void *,uint64_t) noexcept;
constexpr unsigned enable=0x18, done=2, faults=0x3f7fe0;
struct Direction {
    unsigned number;
    platform::UncachedDmaRegion memory{};
    uint64_t bus{};
    Notify notify{};
    void *context{};
    bool running{};
    uint32_t errors{}, wraps{};
    unsigned base() const { return 0x100*(number+1); }
    uint32_t bit() const { return 1u<<number; }
    Block descriptor() const { return number ? capture(bus) : playback(bus); }
    bool allocate() {
        if (!memory.alloc(bytes+sizeof(Block),kHostPageSize)) return false;
        bus=platform::phys_to_rp1_dma(memory.phys);
        mem_zero(memory.as<void>(),bytes);
        return true;
    }
    void arm() {
        auto *block=reinterpret_cast<volatile Block *>(memory.uncached_va+bytes);
        block->flags=descriptor().flags;
        platform::dsb_sy();
        dma.wr32(base()+0x28,uint32_t(bus+bytes));
        dma.wr32(base()+0x2c,uint32_t((bus+bytes)>>32));
        dma.wr32(enable,bit()|(bit()<<8));
    }
    bool complete() {
        const auto flags=dma.rd32(base()+0x88);
        if (!flags) return false;
        dma.wr32(base()+0x98,flags);
        if (flags&faults) {
            errors=flags;
            dma.wr32(base()+0x90,0);
            return false;
        }
        if (!running || !(flags&done)) return false;
        arm();
        ++wraps;
        return true;
    }
    bool frame(uint32_t &out) const {
        const auto addr=base()+(number ? 8 : 0);
        const uint64_t high=dma.rd32(addr+4);
        return position(bus,(high<<32)|dma.rd32(addr),out);
    }
};
Direction tx{0}, rx{1};

void metric(const char *name,uint32_t value) {
    kpi_IORegistryEntry_setPropU64(header::board->gpio.node,name,value,32);
}
bool put(uint8_t reg,uint8_t value) { return header::codecRegister(reg,value,true); }
bool get(uint8_t reg,uint8_t &value) { return header::codecRegister(reg,value,false); }

bool configureCodec() {
    // I2S slave, external 512fs MCLK. Keep both data paths muted during bias setup.
    struct Setting { uint8_t reg, value; };
    constexpr Setting setup[]={
        {0xf3,0},{0,0x7e},{0xf3,0x38},{0x40,0x83},{0x20,0x83},
        // Analog microphones, normal I2S, both ADC channels muted until capture.
        {0x6d,0x16},{0x6e,0xaa},{0x6f,0x66},{0x70,0x99},
        // Differential inputs, +42 dB PGA on both microphones (14 x 3 dB).
        {0x72,0x1e},{0x73,0x1e},{0x21,0x1f},{0x22,0x7f},{0x23,0},
        {0x24,0x6d},{0x25,0x4d},{0x26,191},{0x27,191},{0x28,191},{0x2f,0xc0},
        {0x60,0x2a},{0x61,0xc9},{0x62,0x4f},{0x63,6},{0x6b,0},
        {0x10,0xc4},{1,8},{0xf1,0},{0x12,1},{0x13,1},{0x14,1},{0x15,1},
        {0x16,0x35},{0x17,9},{0x18,0x91},{0x19,0x28},{0x1a,1},{0x1b,1},{0x1c,0x11},
        // 48 kHz filter and clock dividers.
        {0xf0,0x13},{2,0},{4,3},{5,0x41},{6,4},{7,0xd0},{8,0x10},{9,0xd1},
        {10,0x80},{11,4},{12,1},{13,0},{15,0xc0},{0x11,0},{0x30,0xf4},
        {0x41,0x7f},{0x42,0x7f},{0x43,0x10},{0x45,3},{0x49,15},{0x4c,0xc0},
        // -18 dB analog output ceiling during board verification.
        {0x46,155},{0x47,155},{0,0},{3,0xc1},{0,1},{0x4d,2},
    };
    for (auto entry:setup) {
        if (put(entry.reg,entry.value)) continue;
        metric("ES8389FailedRegister",entry.reg);
        return false;
    }
    uint8_t value=0;
    return get(0x40,value) && value==0x83 && get(4,value) && value==3;
}

bool clocks() {
    auto &clk=header::board->clocks;
    if (pll.rd32(4)!=63 || clk.rd32(0xb4)&0x800) return false;
    pll.wr32(0,1);
    pll.wr32(8,feedback>>24);
    pll.wr32(12,feedback&0xffffff);
    pll.wr32(16,0x55000);
    pll.wr32(4,0);
    if (!platform::wait_us_until(10000,10,[]{return pll.rd32(0)==0x80000001u;})) {
        pll.wr32(4,63);
        return false;
    }
    clk.wr32(0xb8,20);
    clk.wr32(0xb4,0x820);
    return (clk.rd32(0xb4)&0xbe0)==0x820 && clk.rd32(0xb8)==20;
}

void interrupt(OSObject *,void *,IOService *,int) {
    const auto timestamp=kpi_mach_absolute_time();
    auto *lock=header::board->edgeLock;
    kpi_IOSimpleLockLock(lock);
    const auto output=tx.complete() ? tx.notify : nullptr;
    const auto input=rx.complete() ? rx.notify : nullptr;
    auto *outCtx=tx.context;
    auto *inCtx=rx.context;
    rp1::msi::acknowledge(40);
    kpi_IOSimpleLockUnlock(lock);
    if (output) output(outCtx,timestamp);
    if (input) input(inCtx,timestamp);
}
struct Guard {
    bool previous=kpi_ml_set_interrupts_enabled(false);
    Guard() { kpi_IOSimpleLockLock(header::board->edgeLock); }
    ~Guard() {
        kpi_IOSimpleLockUnlock(header::board->edgeLock);
        kpi_ml_set_interrupts_enabled(previous);
    }
};
}

bool detected() noexcept {
    auto *b=header::board;
    return b && b->gpio.node && b->config.whisplayAudio && b->edgeLock &&
           b->codecIdValid && b->codecId==0x8389;
}

bool prepare() noexcept {
    auto &b=*header::board;
    const auto base=rp1::base();
    metric("WhisplayAudioStage",1);
    if (!i2s.map(base+0xa0000,4096) || !dma.map(base+0x188000,4096) ||
        !pll.map(base+0x24000,4096) || i2s.rd32(0x1f4)!=0x092407fe ||
        i2s.rd32(0) || dma.rd32(8)!=0x3130332a || dma.rd32(enable) || dma.rd32(16)) return false;
    metric("WhisplayAudioStage",2);
    streamLock=kpi_IOLockAlloc();
    if (!streamLock || !tx.allocate() || !rx.allocate()) return false;
    if (!b.irq.route(header::kAudioVector,interrupt,nullptr)) return false;
    metric("WhisplayAudioStage",3);
    if (!clocks()) return false;
    metric("WhisplayAudioStage",4);
    for (unsigned pin=18;pin<=21;++pin) b.bank.mux(pin,2,RP1NoPull);
    if (!stereo(i2s)) return false;
    for (unsigned i=0;i<4;++i) i2s.wr32(0x28+0x40*i,0);
    i2s.wr32(0x30,5);
    i2s.wr32(0x48,7);
    i2s.wr32(0x28,1);
    i2s.wr32(0x200,0);
    i2s.wr32(0,1);
    i2s.wr32(12,1);
    if (!configureCodec()) return false;
    metric("WhisplayAudioStage",5);
    return true;
}

namespace {
bool bias() {
    uint8_t hp=0, rev=0;
    if (!get(0xff,rev) || !get(0x69,hp) || !put(0x69,hp|32) ||
        !put(0x61,0xd9) || !put(0x64,0x8f) || !put(0x10,0xe4) || !put(0,1) || !put(3,0xc3)) return false;
    if (!rev) {
        if (!put(0x4d,0)) return false;
        kpi_IOSleep(72);
    }
    return true;
}
constexpr uint32_t txMask=(1u<<17)|(1u<<8), rxMask=(1u<<16)|1u;

// Called with streamLock held. Leave the other stream's handshake and clocks alone.
bool finish(Direction &d) {
    const bool input=d.number!=0;
    const bool muted=put(input ? 0x20 : 0x40,0x83);
    {
        Guard guard;
        d.running=false;
        d.notify=nullptr;
        d.context=nullptr;
        dma.wr32(d.base()+0x90,0);
        dma.wr32(enable,d.bit()<<8);
    }
    const bool idle=platform::wait_us_until(10000,10,[&]{return !(dma.rd32(enable)&d.bit());});
    i2s.wr32(input ? 4 : 8,0);
    i2s.wr32(0x200,i2s.rd32(0x200)&~(input ? rxMask : txMask));
    i2s.wr32(input ? 0x1c4 : 0x1cc,1);
    if (input && idle) mem_zero(d.memory.as<void>(),bytes);
    return muted && idle;
}
bool begin(Direction &d,Notify wrap,void *engine) {
    platform::ScopedIoLock guard(streamLock);
    if ((dma.rd32(enable)&d.bit()) || d.running) return false;
    if (!tx.running && !rx.running && !bias()) return false;
    const bool input=d.number!=0;
    mem_zero(d.memory.as<void>(),bytes);
    const auto block=d.descriptor();
    mem_copy(reinterpret_cast<void *>(d.memory.uncached_va+bytes),&block,sizeof(block));
    i2s.wr32(input ? 0x14 : 0x18,1);
    dma.wr32(16,3);
    // RP1 CFG2 uses handshake 31 for RX and 32 for TX.
    dma.wr32(d.base()+0x20,(input ? (31u<<4) : (32u<<11))|15);
    dma.wr32(d.base()+0x24,input ? 2 : 1);
    dma.wr32(d.base()+0x98,~0u);
    dma.wr32(d.base()+0x80,done|faults);
    {
        Guard irq;
        d.notify=wrap;
        d.context=engine;
        d.running=true;
        d.errors=0;
        dma.wr32(d.base()+0x90,done|faults);
        d.arm();
    }
    i2s.wr32(0x200,i2s.rd32(0x200)|(input ? rxMask : txMask));
    i2s.wr32(input ? 4 : 8,1);
    if (put(input ? 0x20 : 0x40,0x80)) return true;
    finish(d);
    return false;
}
}

void report() noexcept {
    uint32_t tw,rw,te,re;
    {
        Guard guard;
        tw=tx.wraps; rw=rx.wraps; te=tx.errors; re=rx.errors;
    }
    metric("WhisplayDMAWraps",tw);
    metric("WhisplayDMAError",te);
    metric("WhisplayRXWraps",rw);
    metric("WhisplayRXError",re);
    metric("WhisplayDMAEnable",dma.rd32(enable));
}
bool start(Notify wrap,void *engine) noexcept { return begin(tx,wrap,engine); }
bool start_input(Notify wrap,void *engine) noexcept { return begin(rx,wrap,engine); }
bool stop() noexcept {
    platform::ScopedIoLock guard(streamLock);
    const bool ok=finish(tx);
    report();
    return ok;
}
bool stop_input() noexcept {
    platform::ScopedIoLock guard(streamLock);
    const bool ok=finish(rx);
    report();
    return ok;
}
bool frame(uint32_t &out) noexcept { return tx.frame(out); }
bool input_frame(uint32_t &out) noexcept { return rx.frame(out); }
void *input_buffer() noexcept { return rx.memory.as<void>(); }
void write(uint32_t index,const int32_t *samples) noexcept {
    auto *out=tx.memory.as<uint32_t>()+2*index;
    out[0]=slot(samples[0]);
    out[1]=slot(samples[1]);
}
}
