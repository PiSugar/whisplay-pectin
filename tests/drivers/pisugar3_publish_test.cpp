// Check both connection flags at the instant IOPMPowerSource notifies clients.
#include "pisugar3.cpp"
#include <cassert>
#include <cstring>
using namespace pectin;
namespace {
bool raw, external, charging;
unsigned capacity, notifications;
}
extern "C" {
bool kpi_IORegistryEntry_setPropBool(void *,const char *key,bool value) {
    assert(!strcmp(key,"AppleRawExternalConnected"));
    raw=value;
    return true;
}
void kpi_IOPMPowerSource_setBatteryInstalled(IOService *,bool) {}
void kpi_IOPMPowerSource_setMaxCapacity(IOService *,unsigned) {}
void kpi_IOPMPowerSource_setTimeRemaining(IOService *,int) {}
void kpi_IOPMPowerSource_setVoltage(IOService *,unsigned) {}
void kpi_IOPMPowerSource_setCurrentCapacity(IOService *,unsigned value) { capacity=value; }
void kpi_IOPMPowerSource_setExternalConnected(IOService *,bool value) { external=value; }
void kpi_IOPMPowerSource_setIsCharging(IOService *,bool value) { charging=value; }
void kpi_IOPMPowerSource_updateStatus(IOService *) {
    assert(raw==external);
    ++notifications;
}
}
int main() {
    pisugar3::publish(nullptr,{3580,50,false,false});
    assert(!raw && !charging);
    pisugar3::publish(nullptr,{3580,50,true,true});
    assert(raw && charging);
    pisugar3::publish(nullptr,{3850,82,true,true});
    assert(raw && charging && capacity==82);
    pisugar3::publish(nullptr,{4100,100,true,false});
    assert(raw && !charging);
    pisugar3::publish(nullptr,{3900,88,false,true});
    assert(!raw && !charging && notifications==5);
}
