#include "header_config.hpp"
#include <cassert>
#include <fstream>
#include <vector>

using namespace pectin;
int main(int argc, char **argv) {
    assert(argc == 4);
    for (int i=1; i<argc; ++i) {
        std::ifstream f(argv[i],std::ios::binary);
        std::vector<uint8_t> data(std::istreambuf_iterator<char>{f},{});
        assert(!data.empty());
        firmware::Tree tree(data.data(),data.size());
        auto c=header::discover(tree,false);
        assert(c.valid);
        if (i==1) {
            assert(!c.priority.valid);
            assert(!c.display0 && !c.touchHz && !c.whisplayAudio);
            continue;
        }
        assert(c.display0 && c.panelReady && c.touchHz==100000 && c.whisplayAudio && c.panelRotation==90);
        assert(c.priority.valid && c.priority.map==0xbbaa9888);
        struct Mock {
            uint32_t words[0x4200/4]{};
            bool legacy;
            uint32_t rd32(unsigned offset) { return words[offset/4]; }
            void wr32(unsigned offset,uint32_t value) {
                if (legacy && offset==0x416c) value&=~(1u<<12);
                words[offset/4]=value;
            }
        };
        for (bool legacy : {false,true}) {
            Mock rc{};
            rc.legacy=legacy;
            rc.wr32(0x416c,0x800000bf);
            rc.wr32(0x40a0,0x40);
            assert(c.priority.apply(rc));
            assert(rc.rd32(0x416c)==(legacy ? 0x8000280fu : 0x8000383fu));
            assert(rc.rd32(0x40a0)==0x60 && rc.rd32(0xa20)==0x70000);
            assert(rc.rd32(0x4168)==0xbbaa9888 && rc.rd32(0x4164)==0xbbaa9888);
        }
        auto priorities=tree.get("/axi/pcie@1000120000","brcm,vdm-qos-map");
        data[priorities.bytes-data.data()]=16;
        assert(!rp1::Priority::discover(tree).valid);
        data[priorities.bytes-data.data()]=8;
        if (i==3) {
            assert(c.dsiTest);
            auto lanes=tree.get("/axi/pcie@1000120000/rp1/dsi@110000/ports/port/endpoint","data-lanes");
            assert(lanes.size==8);
            data[lanes.bytes-data.data()+7]=2;
            auto bad=header::discover(tree,false);
            assert(!bad.panelReady && !bad.dsiTest && bad.touchHz==100000);
            continue;
        }
        assert(!c.dsiTest);
        assert(whisplay::displayWiring(tree,tree.ph(header::gpio),tree.ph(header::clockPath),
                                       tree.ph("/clocks/clk_xosc")));
        const uint8_t args[]="root=x pectin_dsi_test=1 -v";
        assert(whisplay::testRequested({args,sizeof(args)}));
        assert(!whisplay::testRequested({args,sizeof(args)-1}));
        const uint8_t other[]="pectin_dsi_test=10 xpectin_dsi_test=1";
        assert(!whisplay::testRequested({other,sizeof(other)}));
        auto conflict=c;
        conflict.dsiTest=true;
        conflict.reserve(1u<<22);
        conflict.resolve();
        assert(!conflict.panelReady && !conflict.dsiTest && conflict.touchHz);
        const auto angle=tree.get(whisplay::panel,"rotation");
        auto &degrees=data[angle.bytes-data.data()+3];
        degrees=0;
        const auto portrait=header::discover(tree,false);
        assert(portrait.panelRotation==0 && portrait.touchHz==100000);
        degrees=45;
        assert(!header::discover(tree,false).touchHz);
        degrees=90;
        assert(!c.conflict && (c.reserved & whisplay::audioPins)==whisplay::audioPins);
        static_assert(header::source(header::kAudioVector)==40);
        auto rejectAudio=[&](const char *path,const char *key,unsigned offset) {
            auto value=tree.get(path,key);
            assert(value.size>offset);
            auto &byte=data[value.bytes-data.data()+offset];
            byte^=1;
            auto changed=header::discover(tree,false);
            assert(!changed.whisplayAudio && changed.panelReady && changed.touchHz);
            byte^=1;
        };
        rejectAudio("/es8389-mclk","clock-frequency",3);
        rejectAudio(whisplay::i2s,"dmas",7);
        rejectAudio(whisplay::i2s,"dmas",15);
        rejectAudio(whisplay::i2s,"pinctrl-0",3);
        rejectAudio("/axi/pcie@1000120000/rp1/dma@188000","interrupts",3);
        constexpr auto panelPins=(1u<<4)|(1u<<22)|whisplay::touchPins;
        assert((c.reserved & panelPins)==panelPins);
        c.reserve(1u<<13);
        c.resolve();
        assert(!c.touchHz && c.whisplayAudio);
        c.reserve(1u<<18);
        c.resolve();
        assert(!c.whisplayAudio);
        auto irq=tree.get(whisplay::touch,"interrupts");
        data[irq.bytes-data.data()+7]=1;
        c=header::discover(tree,false);
        assert(!c.touchHz && c.display0 && c.whisplayAudio);
    }
}
