// GT911 on CAM/DISP0. GPIO interrupts schedule work on a private HID work loop.
// Never perform an I2C transaction or dispatch an event in the bank ISR.
#include "gt911_service.hpp"
#include "gt911.hpp"
#include "controller.hpp"
#include "power_plane.hpp"
#include "pwrbtn_kpi_slots.hpp"

namespace pectin::gt911 {
namespace {
struct IOWorkLoop;
struct IOEventSource;
struct IOTimerEventSource;
extern "C" {
extern const uint64_t kpi_pwrbtn_vtable_IOHIDEventService[];
extern const OSMetaClass kpi_pwrbtn_gMetaClass_IOHIDEventService;
void kpi_pwrbtn_IOHIDEventService_ctor(void *, const OSMetaClass *);
bool kpi_pwrbtn_IOHIDEventService_init(void *, OSDictionary *);
bool kpi_pwrbtn_IOHIDEventService_start(void *, IOService *);
bool kpi_pwrbtn_IOHIDEventService_handleStart(void *, IOService *);
IOWorkLoop *kpi_pwrbtn_IOWorkLoop_workLoop();
uint32_t kpi_OSMetaClass_getClassSize(const OSMetaClass *);
IOTimerEventSource *kpi_IOTimerEventSource_create(uint32_t, OSObject *, void (*)(OSObject *, IOTimerEventSource *));
IOReturn kpi_IOTimerEventSource_setTimeoutMS(IOTimerEventSource *, uint32_t);
IOReturn kpi_IOWorkLoop_addEventSource(IOWorkLoop *, IOEventSource *);
uint64_t kpi_mach_absolute_time();
void kpi_IOHIDEventService_dispatchDigitizerEvent(void *, uint64_t, uint32_t, uint32_t, bool, uint32_t,
    int32_t, int32_t, int32_t, int32_t, int32_t, int32_t, uint32_t);
}

CustomMetaClass meta;
IOService *service;
IOWorkLoop *loop;
IOTimerEventSource *timer;
Transfer bus;
Pointer pointer;
bool wakePending;
uint32_t wakes;
uint32_t interrupts, frames, timeouts, errors, invalid, dispatches;
uint64_t published;

void diagnostic(const char *key, uint32_t value) {
    kpi_IORegistryEntry_setPropU64(service,key,value,32);
}

void snapshot() {
    if (!header::board->whisplayDiagnostics) return;
    const auto now=now_usec();
    if (published && now-published<100000 && pointer.held) return;
    published=now;
    diagnostic("GT911Interrupts",__atomic_load_n(&interrupts,__ATOMIC_RELAXED));
    diagnostic("GT911Frames",frames);
    diagnostic("GT911Wakes",wakes);
    diagnostic("GT911Timeouts",timeouts);
    diagnostic("GT911IOErrors",errors);
    diagnostic("GT911Invalid",invalid);
    diagnostic("GT911Dispatches",dispatches);
    diagnostic("GT911ButtonDown",pointer.held);
}

OSObject *noFactory(const OSMetaClass *) { return nullptr; }
void permanent(void *) {}
const OSMetaClass *getMeta(const void *) { return meta.as_meta(); }
IOWorkLoop *getLoop(const void *) { return loop; }
uint32_t page(void *) { return 0x0d; } // Digitizers
uint32_t usage(void *) { return 0x04; } // Touch Screen
bool handleStart(void *self, IOService *provider) {
    return loop && kpi_pwrbtn_IOHIDEventService_handleStart(self,provider);
}

void receive(OSObject *, IOTimerEventSource *) {
    const bool woke=__atomic_exchange_n(&wakePending,false,__ATOMIC_ACQ_REL);
    Frame frame{};
    const auto result=readPending(bus,frame,now_usec,[](unsigned ms){ kpi_IOSleep(ms); });
    if (result!=Result::ready) {
        if (result==Result::idle) ++timeouts;
        else if (result==Result::ioError) ++errors;
        else ++invalid;
        snapshot();
        return;
    }
    ++frames;
    if (pointer.beginWake(frame,woke)) {
        ++wakes;
        if (auto *root=kpi_IOService_getPMRootDomain())
            kpi_IOPMrootDomain_requestUserActive(root,service,"GT911 touch");
    }
    const auto time=kpi_mach_absolute_time();
    pointer.update(frame,[time](Point p,bool inRange,bool down) {
        // IOHIDEventService uses 16.16 coordinates and type 2 (finger).
        ++dispatches;
        const auto xy=location(p,header::board->config.panelRotation);
        kpi_IOHIDEventService_dispatchDigitizerEvent(service,time,p.id,2,inRange,down ? 1u : 0u,
            xy.x,xy.y,0,0,0,0,0);
    });
    snapshot();
}
}

void notify(bool woke) {
    if (woke) __atomic_store_n(&wakePending,true,__ATOMIC_RELEASE);
    __atomic_fetch_add(&interrupts,1u,__ATOMIC_RELAXED);
    checkPending();
}

void checkPending() {
    if (timer) (void)kpi_IOTimerEventSource_setTimeoutMS(timer,1);
}

bool start(Transfer transfer) {
    constexpr auto family="com.apple.iokit.IOHIDFamily";
    constexpr auto name="PectinGT911";
    if (kpi_OSKextLoadKextWithIdentifier(family)) return false;
    const auto *parent=&kpi_pwrbtn_gMetaClass_IOHIDEventService;
    const uint32_t size=kpi_OSMetaClass_getClassSize(parent);
    if (!size || size>0x400) return false;
    void *load=kpi_OSMetaClass_preModLoad(family);
    if (!load) return false;
    const bool ok=meta.init(name,parent,size,noFactory);
    if (kpi_OSMetaClass_postModLoad(load) || !ok) return false;
    auto *slots=clone_vtable(kpi_pwrbtn_vtable_IOHIDEventService,kpi::kVtableSlotsIOHIDEventService);
    if (!slots) return false;
    set_vslot(slots,kpi::kSlotDtorD1,permanent);
    set_vslot(slots,kpi::kSlotDtorD0,permanent);
    set_vslot(slots,kpi::kSlotGetMetaClass,getMeta);
    set_vslot(slots,kpi::kSlotPwrGetWorkLoop,getLoop);
    set_vslot(slots,kpi::kSlotPwrHandleStart,handleStart);
    set_vslot(slots,kpi::kSlotPwrGetPrimaryUsagePage,page);
    set_vslot(slots,kpi::kSlotPwrGetPrimaryUsage,usage);
    loop=kpi_pwrbtn_IOWorkLoop_workLoop();
    if (!loop) return false;
    service=static_cast<IOService *>(kpi_IOMallocData(size));
    if (!service) return false;
    mem_zero(service,size);
    kpi_pwrbtn_IOHIDEventService_ctor(service,meta.as_meta());
    install_vptr(service,slots);
    kpi_OSMetaClass_instanceConstructed(meta.as_meta());
    if (!kpi_pwrbtn_IOHIDEventService_init(service,nullptr)) return false;
    bus=transfer;
    timer=kpi_IOTimerEventSource_create(0xffu,reinterpret_cast<OSObject *>(service),receive);
    if (!timer || kpi_IOWorkLoop_addEventSource(loop,reinterpret_cast<IOEventSource *>(timer))) return false;
    kpi_IORegistryEntry_setName(service,name,nullptr);
    kpi_IORegistryEntry_setPropStr(service,"IOClass",name);
    kpi_IORegistryEntry_setPropStr(service,"Product","Whisplay Plus Touchscreen");
    kpi_IORegistryEntry_setPropStr(service,"Manufacturer","PiSugar");
    kpi_IORegistryEntry_setPropStr(service,"Transport","I2C");
    if (header::board->whisplayDiagnostics) {
        const uint8_t config[]={0x80,0x47};
        uint8_t data[7]{};
        if (bus(config,2,data,sizeof(data))) {
            diagnostic("GT911Version",data[0]);
            diagnostic("GT911Width",data[1]|(data[2]<<8));
            diagnostic("GT911Height",data[3]|(data[4]<<8));
            diagnostic("GT911MaxContacts",data[5]&15);
            diagnostic("GT911Trigger",data[6]&3);
        } else ++errors;
        snapshot();
    }
    auto *provider=header::board->gpio.node;
    return provider && kpi_IOService_attach(service,provider) &&
           kpi_pwrbtn_IOHIDEventService_start(service,provider);
}
} // namespace pectin::gt911
