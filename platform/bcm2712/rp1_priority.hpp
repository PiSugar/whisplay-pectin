#pragma once
#include "firmware_tree.hpp"

namespace pectin::rp1 {
// PCIe2 forwards RP1 priority messages to the BCM2712 AXI controller.
// See docs/whisplay-plus.md for the register and firmware references.
struct Priority {
    uint32_t map;
    bool valid;

    static Priority discover(firmware::Tree tree) {
        constexpr auto rc="/axi/pcie@1000120000";
        auto v=tree.get(rc,"brcm,vdm-qos-map");
        if (!tree.enabled(rc) || !firmware::text(tree.get(rc,"compatible"),"brcm,bcm2712-pcie") ||
            tree.get(rc,"brcm,fifo-qos-map").bytes || !v.bytes || v.size!=8) return {};
        uint32_t value=0;
        for (unsigned i=0;i<8;++i) {
            if (v.bytes[i]>15) return {};
            value|=uint32_t(v.bytes[i])<<(4*i);
        }
        return {value,true};
    }

    template<class Registers>
    bool apply(Registers &regs) const {
        if (!valid) return false;
        constexpr unsigned axi=0x416c, control=0x40a0, receive=0xa20;
        constexpr unsigned timingFix=1u<<12, enable=1u<<5, accept=7u<<16;
        const auto mode=regs.rd32(control), bus=regs.rd32(axi), rx=regs.rd32(receive);
        if (mode==UINT32_MAX || bus==UINT32_MAX || rx==UINT32_MAX) return false;
        // Disable dynamic updates while changing the two priority tables.
        regs.wr32(control,mode&~enable);
        regs.wr32(axi,(bus&~(1u<<7))|(1u<<13)|timingFix|(1u<<11));
        const auto active=regs.rd32(axi);
        // BCM2712 revisions without the timing fix can assign priority zero
        // with too many concurrent AXI requests. Preserve stricter limits.
        if (!(active&timingFix) && (active&63)>15)
            regs.wr32(axi,(active&~63u)|15u);
        regs.wr32(0x4168,map);
        regs.wr32(0x4164,map);
        regs.wr32(0xa0c,0);
        regs.wr32(receive,rx|accept);
        regs.wr32(control,mode|enable);
        return (regs.rd32(control)&enable) && (regs.rd32(receive)&accept)==accept &&
               regs.rd32(0x4168)==map && regs.rd32(0x4164)==map;
    }
};
}
