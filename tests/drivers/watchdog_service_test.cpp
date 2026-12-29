// What Apple's watchdogd sees of the service. It aborts on an unexpected answer, and the Pi would restart.
#include "watchdog_service.cpp"

#undef NDEBUG
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include <string>

using namespace pectin;
using namespace pectin::watchdog;

namespace {

uint64_t clock_us = 5000000, disk_us;
bool root = true, shutting_down, unmounting;
uint64_t yes, no, *entitlement = &yes;
unsigned freed;
std::string panicked;
jmp_buf after_panic;
IOService *published;

std::string panic_text(void (*run)()) {
    panicked.clear();
    if (!setjmp(after_panic)) run();
    return panicked;
}

IOReturn ask(uint32_t selector, IOExternalMethodArguments args = {}) {
    return call(nullptr, selector, &args, nullptr, nullptr, nullptr);
}

uint64_t number(uint32_t selector) {
    uint64_t value = 77;
    IOExternalMethodArguments args{};
    args.scalarOutput = &value;
    args.scalarOutputCount = 1;
    assert(ask(selector, args) == kIOReturnSuccess);
    return value;
}

IOReturn connect(uint32_t type, IOUserClient **client) { return watchdog::open(published, nullptr, nullptr, type, nullptr, client); }

}  // namespace

struct pectin::OSMetaClass {};
const OSMetaClass kpi_gMetaClass_IOService{}, kpi_gMetaClass_IOUserClient{};
const uint64_t kpi_vtable_OSMetaClass[kpi::kVtableSlotsOSMetaClass + 2]{};
const uint64_t kpi_vtable_IOService[kpi::kVtableSlotsIOService + 2]{};
extern const uint64_t kpi_vtable_IOUserClient[kpi::kVtableSlotsIOUserClient + 2] = {0, 0, 1};

extern "C" {
void *kpi_IOMallocData(size_t n) { return malloc(n); }
void kpi_IOFreeData(void *p, size_t) { ++freed; free(p); }
void *kpi_OSMetaClass_preModLoad(const char *) { return &yes; }
int kpi_OSMetaClass_postModLoad(void *) { return 0; }
void kpi_OSMetaClass_ctor(OSMetaClass *, const char *, const OSMetaClass *, unsigned) {}
void kpi_OSMetaClass_instanceConstructed(const OSMetaClass *) {}
void kpi_IOService_ctor(IOService *, const OSMetaClass *) {}
void kpi_IOUserClient_ctor(void *, const OSMetaClass *) {}
bool kpi_IOService_init(IOService *, OSDictionary *) { return true; }
bool kpi_IOUserClient_initWithTask4(void *, task_t, void *, uint32_t type, OSDictionary *) { return type == 1; }
bool kpi_IOService_attach(IOService *, IOService *) { return true; }
bool kpi_IOService_start(IOService *, IOService *) { return true; }
bool kpi_IOService_terminate(IOService *, IOOptionBits) { return true; }
IOService *kpi_IOService_getResourceService() { return reinterpret_cast<IOService *>(&yes); }
void kpi_IOService_registerService(IOService *node, IOOptionBits) { published = node; }
void kpi_IORegistryEntry_setName(void *, const char *name, const IORegistryPlane *) { assert(!strcmp(name, "IOWatchdog")); }
bool kpi_IORegistryEntry_setPropU64(void *, const char *key, uint64_t value, unsigned bits) {
    return assert(!published && !strcmp(key, "IOPMUPrimary") && value == 1 && bits == 32), true;
}
IOReturn kpi_IOUserClient_clientHasPrivilege(void *, const char *who) {
    return !strcmp(who, "root") && root ? kIOReturnSuccess : kIOReturnNotPrivileged;
}
OSObject *kpi_IOUserClient_copyClientEntitlement(task_t, const char *) { return reinterpret_cast<OSObject *>(entitlement); }
OSObject *kpi_OSBoolean_withBoolean(bool value) { return reinterpret_cast<OSObject *>(value ? &yes : &no); }
void kpi_OSObject_release(const OSObject *object) {
    if (object == reinterpret_cast<OSObject *>(&yes) || object == reinterpret_cast<OSObject *>(&no)) return;
    base_dtor = [](void *) {};
    client_delete(const_cast<OSObject *>(object));
}
void kpi_clock_get_uptime(uint64_t *time) { *time = clock_us * 1000; }
void pectin_darwin_iolog_tramp(const char *, const uint64_t *, size_t) {}
void kpi_absolutetime_to_nanoseconds(uint64_t time, uint64_t *ns) { *ns = time; }
bool kpi_IOPMRootDomainGetWillShutdown() { return shutting_down; }
bool kpi_vfs_shutdown_in_progress() { return unmounting; }
bool kpi_vfs_shutdown_finished() { return false; }
uint64_t kpi_vfs_last_completion_time() { return disk_us * 1000; }
void pectin_darwin_panic_tramp(const char *format, const uint64_t *args, size_t count) {
    char text[4096];
    if (count == 2) snprintf(text, sizeof text, format, static_cast<int>(args[0]), reinterpret_cast<const char *>(args[1]));
    else snprintf(text, sizeof text, format, args[0], args[1], reinterpret_cast<const char *>(args[2]));
    panicked = text;
    longjmp(after_panic, 1);
}
}

int main() {
    publish_service();
    assert(published);

    // Only watchdogd, and only one.
    IOUserClient *first = nullptr, *second = nullptr;
    assert(connect(0, &first) == kIOReturnBadArgument);
    root = false;
    assert(connect(1, &first) == kIOReturnNotPrivileged);
    root = true;
    entitlement = nullptr;
    assert(connect(1, &first) == kIOReturnNotPrivileged);
    entitlement = &no;
    assert(connect(1, &first) == kIOReturnNotPrivileged);
    entitlement = &yes;
    assert(connect(1, &first) == kIOReturnSuccess && first);
    assert(connect(1, &second) == kIOReturnExclusiveAccess && !second && freed == 1);
    // It can come back after it ended.
    client_close(first);
    assert(connect(1, &second) == kIOReturnSuccess && second);
    client_delete(first);
    assert(connected == second);

    // The calls it makes at startup.
    clock_us += 3600 * 1000000ull;
    enforce_checkins();
    assert(number(kIsEnabled) == 1 && ask(kCheckIn) == kIOReturnSuccess && number(kIsDefanged) == 0);
    uint8_t drivers[2] = {7, 7};
    IOExternalMethodArguments args{};
    args.structureOutput = drivers;
    args.structureOutputSize = 2;
    assert(ask(kWaitsForDrivers, args) == kIOReturnSuccess && !drivers[0] && !drivers[1]);
    assert(ask(kIsEnabled) == kIOReturnBadArgument && ask(kPanic) == kIOReturnBadArgument);
    assert(ask(6) == kIOReturnUnsupported && ask(10) == kIOReturnUnsupported);

    // Its reason ends up in the panic report, also without a terminator.
    assert(panic_text([] {
        static char reason[kReasonBytes];
        memset(reason, 'x', sizeof reason);
        IOExternalMethodArguments panic{};
        panic.structureInput = reason;
        panic.structureInputSize = sizeof reason;
        ask(kPanic, panic);
    }) == "userspace watchdog timeout: " + std::string(kReasonBytes, 'x'));

    // It stops checking in.
    clock_us += 90 * 1000000ull;
    enforce_checkins();
    clock_us += 5 * 1000000ull;
    assert(panic_text(enforce_checkins) ==
           "watchdog timeout: no checkins from watchdogd in 95 seconds (1 total checkins since monitoring last enabled)");
    // It exits when macOS shuts down.
    shutting_down = unmounting = true;
    disk_us = clock_us;
    enforce_checkins();
    clock_us += 121 * 1000000ull;
    assert(panic_text(enforce_checkins).ends_with("last enabled), shutdown in progress"));
    // Around sleep.
    shutting_down = unmounting = false;
    assert(ask(kDisable) == kIOReturnSuccess && number(kIsEnabled) == 0);
    enforce_checkins();
    assert(ask(kEnable) == kIOReturnSuccess && number(kIsEnabled) == 1);
    enforce_checkins();
    puts("[WATCHDOG-SERVICE-TEST] PASS");
}
