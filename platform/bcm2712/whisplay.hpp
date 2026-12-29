#pragma once
#include "firmware_tree.hpp"

namespace pectin::whisplay {
constexpr auto dsi = "/axi/pcie@1000120000/rp1/dsi@110000";
constexpr auto panel = "/axi/pcie@1000120000/rp1/dsi@110000/panel@0";
constexpr auto bus = "/axi/pcie@1000120000/rp1/i2c@88000";
constexpr auto touch = "/axi/pcie@1000120000/rp1/i2c@88000/touch@5d";
constexpr auto mux = "/axi/pcie@1000120000/rp1/gpio@d0000/rp1_i2c6_38_39";
constexpr auto codec = "/axi/pcie@1000120000/rp1/i2c@74000/whisplay@10";
constexpr auto i2s = "/axi/pcie@1000120000/rp1/i2s@a0000";
constexpr unsigned reset = 6, interrupt = 13;
constexpr uint32_t touchPins = (1u << reset) | (1u << interrupt);
constexpr uint32_t audioPins = 15u << 18;

inline bool ownsDisplay(firmware::Tree t) {
    using namespace firmware;
    return t.enabled(dsi) && text(t.get(dsi,"compatible"),"raspberrypi,rp1dsi") &&
        t.enabled(panel) && text(t.get(panel,"compatible"),"pisugar,st7701p-480x640") &&
        cells(t.get(panel,"reg"),{0u});
}

constexpr unsigned lcdReset=4, backlight=22;
constexpr uint32_t panelPins=(1u<<lcdReset)|(1u<<backlight);

inline bool testRequested(firmware::FdtValue args) {
    constexpr char flag[]="pectin_dsi_test=1";
    if (!args.bytes || !args.size || args.bytes[args.size-1]) return false;
    bool found=false;
    for (unsigned start=0,i=0;i<args.size;++i) {
        auto c=args.bytes[i];
        if (!c && i!=args.size-1) return false;
        if (c && c!=' ' && c!='\t' && c!='\n' && c!='\r') continue;
        if (i-start==sizeof(flag)-1) {
            unsigned j=0;
            while (j<i-start && args.bytes[start+j]==flag[j]) ++j;
            if (j==i-start) found=true;
        }
        start=i+1;
    }
    return found;
}

inline bool displayWiring(firmware::Tree t, uint32_t g, uint32_t clk, uint32_t osc) {
    using namespace firmware;
    constexpr auto output="/axi/pcie@1000120000/rp1/dsi@110000/ports/port/endpoint";
    constexpr auto input="/axi/pcie@1000120000/rp1/dsi@110000/panel@0/port/endpoint";
    return ownsDisplay(t) && !t.enabled("/axi/pcie@1000120000/rp1/csi@110000") && g && clk && osc &&
        cells(t.get(dsi,"reg"),{0xc0u,0x40118000u,0u,4096u,0xc0u,0x4011c000u,0u,4096u,
                                0xc0u,0x40120000u,0u,4096u}) &&
        cells(t.get(dsi,"clocks"),{clk,22u,clk,41u,clk,45u,osc,clk,3u}) &&
        cells(t.get(dsi,"assigned-clocks"),{clk,22u}) &&
        cells(t.get(dsi,"assigned-clock-rates"),{25000000u}) &&
        cells(t.get(panel,"reset-gpios"),{g,lcdReset,1u}) &&
        cells(t.get(panel,"ledc-gpios"),{g,backlight,0u}) &&
        t.ph(output) && t.ph(input) && cells(t.get(output,"remote-endpoint"),{t.ph(input)}) &&
        cells(t.get(input,"remote-endpoint"),{t.ph(output)}) &&
        cells(t.get(output,"data-lanes"),{0u,1u}) && !t.get(output,"lane-polarities").bytes;
}

inline bool touchWiring(firmware::Tree t, uint32_t gpio, uint32_t clock) {
    using namespace firmware;
    const auto pins = t.ph(mux);
    return pins && gpio && clock && t.enabled(bus) && t.enabled(touch) &&
        text(t.get(bus,"compatible"),"snps,designware-i2c") &&
        cells(t.get(bus,"reg"),{0xc0u,0x40088000u,0u,0x1000u}) &&
        cells(t.get(bus,"clocks"),{clock,12u}) && cells(t.get(bus,"interrupts"),{13u,4u}) &&
        cells(t.get(bus,"pinctrl-0"),{pins}) && text(t.get(mux,"function"),"i2c6") &&
        text(t.get(mux,"pins"),"gpio38\0gpio39") &&
        text(t.get(touch,"compatible"),"goodix,gt911") && cells(t.get(touch,"reg"),{0x5du}) &&
        cells(t.get(touch,"interrupt-parent"),{gpio}) && cells(t.get(touch,"interrupts"),{interrupt,2u}) &&
        cells(t.get(touch,"irq-gpios"),{gpio,interrupt,0u}) && cells(t.get(touch,"reset-gpios"),{gpio,reset,0u}) &&
        cells(t.get(touch,"touchscreen-size-x"),{480u}) && cells(t.get(touch,"touchscreen-size-y"),{640u}) &&
        t.get(touch,"touchscreen-inverted-x").bytes && t.get(touch,"touchscreen-inverted-y").bytes;
}

inline bool audioWiring(firmware::Tree t, uint32_t clk) {
    using namespace firmware;
    constexpr auto pins="/axi/pcie@1000120000/rp1/gpio@d0000/rp1_i2s0_18_21";
    constexpr auto dma="/axi/pcie@1000120000/rp1/dma@188000";
    constexpr auto mclk="/es8389-mclk";
    const auto controller=t.ph(dma);
    return clk && controller && t.ph(mclk) && t.ph(pins) &&
        t.enabled(mclk) && text(t.get(mclk,"compatible"),"fixed-clock") &&
        cells(t.get(mclk,"clock-frequency"),{24576000u}) &&
        cells(t.get(codec,"clocks"),{t.ph(mclk)}) && text(t.get(codec,"clock-names"),"mclk") &&
        cells(t.get(i2s,"reg"),{0xc0u,0x400a0000u,0u,4096u}) &&
        cells(t.get(i2s,"clocks"),{clk,21u}) && cells(t.get(i2s,"pinctrl-0"),{t.ph(pins)}) &&
        text(t.get(pins,"function"),"i2s0") && text(t.get(pins,"pins"),"gpio18\0gpio19\0gpio20\0gpio21") &&
        cells(t.get(i2s,"dmas"),{controller,32u,controller,31u}) && text(t.get(i2s,"dma-names"),"tx\0rx") &&
        cells(t.get(i2s,"dma-maxburst"),{4u}) &&
        t.enabled(dma) && text(t.get(dma,"compatible"),"snps,axi-dma-1.01a") &&
        cells(t.get(dma,"reg"),{0xc0u,0x40188000u,0u,4096u}) &&
        cells(t.get(dma,"interrupts"),{40u,4u}) && cells(t.get(dma,"dma-channels"),{8u}) &&
        cells(t.get(dma,"snps,dma-targets"),{64u}) && cells(t.get(dma,"snps,dma-masters"),{1u}) &&
        t.enabled("/sound") && text(t.get("/sound","compatible"),"pisugar,whisplay-soundcard") &&
        t.enabled(codec) && t.ph(codec) && cells(t.get("/sound","whisplay,es8389-codec"),{t.ph(codec)}) &&
        text(t.get(codec,"compatible"),"pisugar,whisplay") && cells(t.get(codec,"reg"),{0x10u}) &&
        t.enabled(i2s) && t.ph(i2s) && cells(t.get("/sound","i2s-controller"),{t.ph(i2s)}) &&
        text(t.get(i2s,"compatible"),"snps,designware-i2s");
}
} // namespace pectin::whisplay
