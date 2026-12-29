// PiSugar 3 exposes battery changes over I2C only. The work loop samples
// register values, while the RP1 controller handles transfers by interrupt.
#include "pisugar3.hpp"
#include "power_supply.hpp"
#include "../gpio/controller.hpp"

namespace pectin::pisugar3 {
namespace {
struct IOWorkLoop;
struct IOEventSource;
struct IOTimerEventSource;
extern "C" {
IOService *kpi_IOPMPowerSource_powerSource();
void kpi_IOPMPowerSource_updateStatus(IOService *);
void kpi_IOPMPowerSource_setVoltage(IOService *,unsigned);
void kpi_IOPMPowerSource_setCurrentCapacity(IOService *,unsigned);
void kpi_IOPMPowerSource_setMaxCapacity(IOService *,unsigned);
void kpi_IOPMPowerSource_setTimeRemaining(IOService *,int);
void kpi_IOPMPowerSource_setBatteryInstalled(IOService *,bool);
void kpi_IOPMPowerSource_setExternalConnected(IOService *,bool);
void kpi_IOPMPowerSource_setIsCharging(IOService *,bool);
void kpi_IOService_detach(IOService *,IOService *);
IOWorkLoop *kpi_pwrbtn_IOWorkLoop_workLoop();
IOTimerEventSource *kpi_IOTimerEventSource_create(uint32_t,OSObject *,void (*)(OSObject *,IOTimerEventSource *));
IOReturn kpi_IOTimerEventSource_setTimeoutMS(IOTimerEventSource *,uint32_t);
IOReturn kpi_IOWorkLoop_addEventSource(IOWorkLoop *,IOEventSource *);
IOReturn kpi_IOWorkLoop_removeEventSource(IOWorkLoop *,IOEventSource *);
}
constexpr unsigned interval=5000;
Reader readRegister;
Sample previous;
bool online;

void publish(IOService *source,const Sample &s) {
    kpi_IOPMPowerSource_setBatteryInstalled(source,true);
    kpi_IOPMPowerSource_setExternalConnected(source,s.external);
    // On arm64, powerd suppresses capacity increases without the raw
    // plug signal. Publish it before updateStatus notifies clients.
    kpi_IORegistryEntry_setPropBool(source,"AppleRawExternalConnected",s.external);
    kpi_IOPMPowerSource_setIsCharging(source,s.charging());
    kpi_IOPMPowerSource_setVoltage(source,s.millivolts);
    // The controller exposes only a percentage, never a design capacity.
    kpi_IOPMPowerSource_setMaxCapacity(source,100);
    kpi_IOPMPowerSource_setCurrentCapacity(source,s.percent);
    // With no TimeRemaining, 26B131 reports zero minutes after startup.
    // The MCU does not supply a time estimate or net battery current.
    kpi_IOPMPowerSource_setTimeRemaining(source,-1);
    kpi_IOPMPowerSource_updateStatus(source);
    previous=s;
    online=true;
}

void refresh(OSObject *owner,IOTimerEventSource *timer) {
    auto *source=reinterpret_cast<IOService *>(owner);
    Sample s;
    if ((online || identify(readRegister)) && sample(readRegister,s)) {
        if (!online || s!=previous) publish(source,s);
    } else if (online) {
        // Recheck identity before accepting another sample. A bus error
        // carries no information about charge or physical battery removal.
        online=false;
    }
    (void)kpi_IOTimerEventSource_setTimeoutMS(timer,interval);
}
}

void start(Reader read) {
    Sample s;
    if (!identify(read) || !sample(read,s)) return;
    auto *parent=header::board->i2c.node;
    auto *source=kpi_IOPMPowerSource_powerSource();
    if (!source) return;
    auto *owner=reinterpret_cast<OSObject *>(source);
    kpi_IORegistryEntry_setName(source,"PiSugar 3",nullptr);
    if (kpi_IOService_attach(source,parent)) {
        auto *loop=kpi_pwrbtn_IOWorkLoop_workLoop();
        auto *timer=loop ? kpi_IOTimerEventSource_create(0xffu,owner,refresh) : nullptr;
        auto *event=reinterpret_cast<IOEventSource *>(timer);
        if (timer && !kpi_IOWorkLoop_addEventSource(loop,event)) {
            readRegister=read;
            if (kpi_IOService_start(source,parent) &&
                !kpi_IOTimerEventSource_setTimeoutMS(timer,interval)) {
                publish(source,s);
                supply::publish_battery(source);
                return;
            }
            (void)kpi_IOWorkLoop_removeEventSource(loop,event);
        }
        if (timer) kpi_OSObject_release(reinterpret_cast<OSObject *>(timer));
        if (loop) kpi_OSObject_release(reinterpret_cast<OSObject *>(loop));
        kpi_IOService_detach(source,parent);
    }
    kpi_OSObject_release(owner);
}
}
