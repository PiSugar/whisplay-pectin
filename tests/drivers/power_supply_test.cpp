// What macOS is told about the power supply, for a tree and with a small stand-in for IOKit.
#include "boot_device.hpp"
#include "power_supply.hpp"
#include "supply_tree.hpp"
#include "vma2_kpi.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

using namespace pectin;

namespace {
struct Object {
    std::string text;
    std::map<std::string, std::string> entries;
};
int objects;
bool attached;
unsigned allocations, registrations;
char nub, source; // only their addresses count
std::map<std::string, std::string> properties;
supply::Supply current;

template<class T> T *object(std::string text) {
    ++objects;
    return reinterpret_cast<T *>(new Object{std::move(text), {}});
}
} // namespace

const supply::Supply &bootdev::power_supply() noexcept { return current; }

extern "C" {
IORegistryEntry *kpi_IOBSDRegistryEntryForDeviceTree(const char *path) {
    return strcmp(path, "/arm-io/usb-c") ? nullptr : reinterpret_cast<IORegistryEntry *>(&nub);
}
void *kpi_OSMetaClassBase_metaCast(const void *object, const char *) { return const_cast<void *>(object); }
IOService *kpi_IOPMPowerSource_powerSource() { ++allocations; return reinterpret_cast<IOService *>(&source); }
OSDictionary *kpi_OSDictionary_withCapacity(unsigned) { return object<OSDictionary>({}); }
bool kpi_OSDictionary_setObject(OSDictionary *d, const char *key, const OSObject *value) {
    reinterpret_cast<Object *>(d)->entries[key] = reinterpret_cast<const Object *>(value)->text;
    return true;
}
OSObject *kpi_OSNumber_withNumber(uint64_t value, unsigned bits) {
    assert(bits == 32);
    return object<OSObject>(std::to_string(value));
}
OSObject *kpi_OSString_withCString(const char *text) { return object<OSObject>(text); }
OSData *kpi_OSData_withBytes(const void *bytes, unsigned size) {
    std::string text;
    for (unsigned i = 0; i < size; ++i) {
        char hex[3];
        snprintf(hex, sizeof hex, "%02x", static_cast<const uint8_t *>(bytes)[i]);
        text += hex;
    }
    return object<OSData>(text);
}
void kpi_OSObject_release(const OSObject *o) { --objects, delete reinterpret_cast<const Object *>(o); }
bool kpi_IORegistryEntry_setPropObj(void *entry, const char *key, OSObject *value) {
    assert(entry == &source);
    const auto *o = reinterpret_cast<const Object *>(value);
    properties[key] = o->text;
    for (const auto &[name, text] : o->entries) properties[name] = text;
    return true;
}
bool kpi_IORegistryEntry_setPropBool(void *entry, const char *key, bool value) {
    assert(entry == &source);
    properties[key] = value ? "yes" : "no";
    return true;
}
bool kpi_IOService_attach(IOService *, IOService *provider) {
    return attached = provider == reinterpret_cast<IOService *>(&nub);
}
void kpi_IOService_registerService(IOService *service, uint32_t) {
    assert(service == reinterpret_cast<IOService *>(&source));
    assert(properties.count("AdapterDetails") == (current.current != 0));
    ++registrations;
}
}

// Each pair of arguments is a tree and the expected properties, "none" if no adapter rating is available.
int main(int argc, char **argv) {
    // Each invocation models a board with or without a working PiSugar 3.
    const bool battery = argc > 1 && !strcmp(argv[1], "--battery");
    if (battery) { ++argv; --argc; }
    assert(argc > 2 && argc % 2);
    for (int i = 1; i < argc; i += 2) {
        auto *f = fopen(argv[i], "rb");
        assert(f);
        std::vector<uint8_t> bytes(1 << 20);
        const auto size = static_cast<uint32_t>(fread(bytes.data(), 1, bytes.size(), f));
        fclose(f);
        current = supply::read({bytes.data(), size});
        properties.clear();
        attached = false;
        allocations = registrations = 0;
        if (battery) {
            properties = {{"BatteryInstalled", "yes"}, {"ExternalConnected", "no"},
                          {"CurrentCapacity", "64"}, {"IsCharging", "no"}};
            supply::publish_battery(reinterpret_cast<IOService *>(&source));
        }
        supply::publish();
        assert(!objects);
        if (battery) {
            assert(!allocations && !attached && registrations == 1);
            assert(properties.at("BatteryInstalled") == "yes" && properties.at("ExternalConnected") == "no");
            assert(properties.at("CurrentCapacity") == "64" && properties.at("IsCharging") == "no");
        } else {
            assert(allocations == registrations && registrations == unsigned(attached));
            if (attached) assert(properties.at("BatteryInstalled") == "no" && properties.at("ExternalConnected") == "yes");
        }
        std::string got = properties.count("AdapterDetails") ? "" : "none";
        if (got.empty()) {
            for (const auto *key : {"Current", "AdapterVoltage", "Watts", "FamilyCode", "Manufacturer", "Name"})
                got += (got.empty() ? "" : "|") + (properties.count(key) ? properties[key] : "-");
            if (!battery) assert(!properties.count("IsCharging"));
            assert(properties.count("Pi5PowerDataObjects") == (current.objects.size != 0));
            for (const auto *key : {"Description", "AdapterID"}) assert(!properties.count(key));
        }
        if (got != argv[i + 1]) {
            fprintf(stderr, "%s: got %s, expected %s\n", argv[i], got.c_str(), argv[i + 1]);
            return 1;
        }
    }
    puts(battery ? "PASS PiSugar 3: one battery service with the reported adapter details"
                 : "PASS power supply: only what the supply and the bootloader report");
}
