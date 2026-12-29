// The driver's start, with small stand-ins for the firmware, IOKit and IOUSBDeviceController.
#include "boot_device.hpp"
#include "dwc2.hpp"
#include "eth_rp1_macb.hpp"
#include "port.hpp"
#include "usb_device.hpp"
#include "vc_mailbox.hpp"
#include "vma2_kpi.hpp"
#include <cassert>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <sys/ucontext.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

using namespace pectin;
using Properties = std::map<std::string, std::string>;

namespace {
struct Fault {
    bool power, attach, start;
} fault;
struct Data {
    std::string bytes;
};
char nub, product, module, loop, source; // only their addresses count
std::map<const void *, Properties> registry;
const void *service, *parent;
bool listening, enabled; // the interrupt source
Properties seen;         // what IOUSBDeviceController found
bool ready;
alignas(16384) uint8_t registers[0x10000];
alignas(4096) uint8_t memory[usb::dwc2::memory_bytes + 4096];

template<class T> T *as(const void *p) { return static_cast<T *>(const_cast<void *>(p)); }

// The relay for interrupts lives in the hypervisor, which a test doesn't have: pretend that it agreed.
void hypervisor_call(int, siginfo_t *, void *context) {
    auto &state = static_cast<ucontext_t *>(context)->uc_mcontext->__ss;
    assert(*reinterpret_cast<uint32_t *>(__darwin_arm_thread_state64_get_pc(state)) == 0xd4000002);
    state.__x[0] = 0;
    __darwin_arm_thread_state64_set_pc_fptr(
        state, reinterpret_cast<void *>(__darwin_arm_thread_state64_get_pc(state) + 4));
}
} // namespace

namespace pectin::eth {
bool get_mac_address(uint8_t *address) noexcept {
    memcpy(address, "\x2c\xcf\x67\x01\x02\x03", 6);
    return true;
}
} // namespace pectin::eth
namespace pectin::bootdev {
bool usb_c_device() noexcept { return true; }
} // namespace pectin::bootdev
namespace pectin::mbox {
bool power_on(uint32_t device) noexcept { return device == 3 && !fault.power; }
} // namespace pectin::mbox

extern "C" {
task_t kpi_kernel_task;
const uint64_t kpi_vtable_OSMetaClass[kpi::kVtableSlotsOSMetaClass + 2]{};
IORegistryEntry *kpi_IOBSDRegistryEntryForDeviceTree(const char *path) {
    if (!strcmp(path, "/arm-io/usb-c")) return as<IORegistryEntry>(&nub);
    return !strcmp(path, "/product") ? as<IORegistryEntry>(&product) : nullptr;
}
void *kpi_OSMetaClassBase_metaCast(const void *object, const char *) { return const_cast<void *>(object); }
bool kpi_IORegistryEntry_setPropObj(void *entry, const char *key, OSObject *value) {
    registry[entry][key] = reinterpret_cast<Data *>(value)->bytes;
    return true;
}
bool kpi_IORegistryEntry_setPropStr(void *entry, const char *key, const char *value) {
    registry[entry][key] = value;
    return true;
}
void kpi_IORegistryEntry_removeProperty(void *entry, const char *key) { registry[entry].erase(key); }
OSObject *kpi_IORegistryEntry_copyProperty(const IORegistryEntry *entry, const char *key) {
    return reinterpret_cast<OSObject *>(new Data{registry[entry].at(key)});
}
void kpi_IORegistryEntry_setName(void *, const char *, const IORegistryPlane *) {}
OSData *kpi_OSData_withBytes(const void *bytes, unsigned length) {
    return reinterpret_cast<OSData *>(new Data{{static_cast<const char *>(bytes), length}});
}
const void *kpi_OSData_getBytesNoCopy(const OSData *data) {
    return reinterpret_cast<const Data *>(data)->bytes.data();
}
unsigned kpi_OSData_getLength(const OSData *data) {
    return static_cast<unsigned>(reinterpret_cast<const Data *>(data)->bytes.size());
}
void kpi_OSObject_release(const OSObject *object) {
    if (static_cast<const void *>(object) != &product) delete reinterpret_cast<const Data *>(object);
}
void *kpi_IOMallocData(size_t size) { return calloc(1, size); }
uintptr_t kpi_ml_io_map(uint64_t address, uint64_t length) {
    assert(address == usb::port::base && length == sizeof registers);
    return reinterpret_cast<uintptr_t>(registers);
}
IOBufferMemoryDescriptor *kpi_IOBufferMemoryDescriptor_inTaskWithPhysicalMask(void *, uint32_t, uint64_t, uint64_t) {
    return as<IOBufferMemoryDescriptor>(memory);
}
void *kpi_IOBufferMemoryDescriptor_getBytesNoCopy(IOBufferMemoryDescriptor *) { return memory; }
IOReturn kpi_IOGeneralMemoryDescriptor_prepare(IOMemoryDescriptor *, IODirection) { return 0; }
uint64_t kpi_IOGeneralMemoryDescriptor_getPhysicalSegment(IOMemoryDescriptor *, uint64_t, uint64_t *length, uint32_t) {
    if (length) *length = sizeof memory;
    return 0x3f000000;
}

void *kpi_IOWorkLoop_workLoop() { return &loop; }
IOReturn kpi_IOWorkLoop_addEventSource(void *, void *) { return listening = true, 0; }
void kpi_IOWorkLoop_removeEventSource(void *, void *) { listening = false; }
void *kpi_IOFilterInterruptEventSource_create(void *, void *, void *, void *provider, int) {
    assert(provider == &nub);
    return &source;
}
void kpi_IOInterruptEventSource_enable(void *) { enabled = true; }
void kpi_IOInterruptEventSource_disable(void *) { enabled = false; }

int kpi_OSKextLoadKextWithIdentifier(const char *) { return 0; }
extern const char kpi_gMetaClass_IOUSBDeviceController = 0;
uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *) { return 1096; }
void *kpi_OSMetaClass_preModLoad(const char *) { return &module; }
int kpi_OSMetaClass_postModLoad(void *) { return 0; }
void kpi_OSMetaClass_ctor(OSMetaClass *, const char *, const OSMetaClass *, unsigned) {}
void kpi_OSMetaClass_instanceConstructed(const OSMetaClass *) {}
extern const uint64_t kpi_vtable_IOUSBDeviceController[kpi::kVtableSlotsIOUSBDeviceController + 2]{};
void kpi_IOUSBDeviceController_ctor(void *, const OSMetaClass *) {}
bool kpi_IOService_init(IOService *self, OSDictionary *) { return service = self; }
bool kpi_IOService_attach(IOService *, IOService *provider) {
    if (fault.attach) return false;
    parent = provider;
    return true;
}
void kpi_IOService_detach(IOService *, IOService *provider) {
    assert(parent == provider);
    parent = nullptr;
}
// As in Apple's: the description comes from the provider, and the controller's own properties don't count.
bool kpi_IOUSBDeviceController_start(void *, IOService *provider) {
    assert(parent == provider);
    seen = registry[provider];
    return !fault.start;
}
void kpi_IOUSBDeviceController_readyForHost(void *) { ready = true; }
void pectin_darwin_iolog_tramp(const char *, const uint64_t *, size_t) {}

} // extern "C"

// Only needed once a computer is connected
#define NEVER(name) \
    extern "C" [[noreturn]] void never_##name() __asm__("_" #name); \
    void never_##name() { assert(!#name); }
NEVER(kpi_IODelay)
NEVER(kpi_IOSleep)
NEVER(kpi_IOMemoryDescriptor_readBytes)
NEVER(kpi_IOMemoryDescriptor_writeBytes)
NEVER(kpi_IOGeneralMemoryDescriptor_complete)
NEVER(kpi_IOBufferMemoryDescriptor_withOptions)
NEVER(kpi_IOService_changePowerStateTo)
NEVER(kpi_OSArray_getObject)
NEVER(kpi_IOUSBDeviceController_completeEndpointIO)
NEVER(kpi_IOUSBDeviceController_defaultPowerState)
NEVER(kpi_IOUSBDeviceController_handleUSBConnectionDone)
NEVER(kpi_IOUSBDeviceController_handleUSBReset)
NEVER(kpi_IOUSBDeviceController_handleUSBSoftDisconnect)
NEVER(kpi_IOUSBDeviceControlRequest_inputDataPacket)
NEVER(kpi_IOUSBDeviceControlRequest_inputSetupPacket)
NEVER(kpi_IOUSBDeviceControlRequest_processSetupPacket)
NEVER(kpi_IOUSBDeviceControlRequest_reset)
NEVER(kpi_IOUSBDeviceInterface_getAlternateSettingCount)
NEVER(kpi_IOUSBDeviceInterface_getPipeCountForAlternateSetting)
NEVER(kpi_IOUSBDeviceInterface_getPipeForAlternateSetting)
NEVER(kpi_IOUSBDevicePipe_getDirection)

static std::string number(uint32_t value) { return {reinterpret_cast<const char *>(&value), sizeof value}; }

int main() {
    struct sigaction action{};
    action.sa_sigaction = hypervisor_call;
    action.sa_flags = SA_SIGINFO;
    sigaction(SIGILL, &action, nullptr);
    auto write = [](uint32_t offset, uint32_t value) { memcpy(registers + offset, &value, sizeof value); };
    write(usb::dwc2::reg::id, 0x4f54280a); // as read on a Pi 500+
    write(usb::dwc2::reg::hardware2, 0x228ddd50);
    write(usb::dwc2::reg::hardware3, 0x0ff000e8);
    write(usb::dwc2::reg::hardware4, 0x1ff00020);
    const Properties before{{"name", "usb-c"}, {"compatible", "brcm,bcm2835-usb"}};
    registry[&nub] = before;
    registry[&product]["product-name"] = "Raspberry Pi 500+ (Rev 1.0)";

    // The driver starts once, so every case gets a process of its own.
    auto run = [](Fault next, auto check) {
        const pid_t child = fork();
        if (!child) {
            fault = next;
            usb::port::start();
            check();
            _exit(0);
        }
        int status = -1;
        assert(child > 0 && waitpid(child, &status, 0) == child && !status);
    };
    run({}, [&] {
        assert(parent == &nub && listening && enabled && ready);
        assert(seen.count("configuration-string")); // without it, Apple's class offers no function at all
        assert(seen.at("configuration-string") == std::string("ncmBringup", 11));
        assert(seen.at("vendor-id") == number(0x2e8a) && seen.at("product-id") == number(0x0013));
        assert(seen.at("product-version") == number(0x0300));
        assert(seen.at("manufacturer-string") == std::string("Raspberry Pi Ltd.", 18));
        assert(seen.at("product-string") == std::string("Raspberry Pi 500+", 18));
        assert(seen.at("device-mac-address").size() == 6 && seen.at("host-mac-address").size() == 6);
        assert(seen.at("device-mac-address") != seen.at("host-mac-address"));
        // The nub keeps what it had and gets nothing else. Our service doesn't repeat it.
        assert(seen.size() == before.size() + 8);
        for (const auto &[key, value] : before) assert(seen.at(key) == value);
        for (const auto &[key, value] : seen) assert(!registry[service].count(key));
    });
    // Nothing stays behind if the service doesn't start.
    auto clean = [&] { return registry[&nub] == before && !parent && !listening && !enabled && !ready; };
    run({.attach = true}, [&] { assert(clean() && seen.empty()); });
    run({.start = true}, [&] { assert(clean() && !seen.empty()); });
    run({.power = true}, [&] { assert(clean() && !service); });
    puts("PASS USB-C port description, start and clean-up");
}
