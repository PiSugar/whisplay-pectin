// The panic log disk as macOS sees it, from the copy that stage 1 left in RAM.
#include "panic_log.cpp"

#undef NDEBUG
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace pectin;
using namespace pectin::panic_log;

struct pectin::OSMetaClass {};
struct Buffer { IODirection direction; std::vector<uint8_t> bytes; };

namespace {

alignas(16384) uint8_t ram[kBytes];
uint64_t record[2];
bool recorded = true;
std::string marked, logged;
IOService *published, *terminated;
unsigned slept, threads;
IOThreadFunc thread;
int token;

void put(uint32_t offset, uint32_t value) { memcpy(ram + offset, &value, sizeof value); }

void write_log(uint32_t offset, uint32_t length) {
    memset(ram, 0, sizeof ram);
    put(0, kMagic);
    put(kSections, offset);
    put(kSections + 4, length);
    memcpy(ram + kHeaderBytes, "panic(cpu 1)", 12);
}

void test_validity() {
    const auto check = [](uint32_t offset, uint32_t length) { return write_log(offset, length), valid(ram); };
    assert(check(kHeaderBytes, 12) && check(kHeaderBytes, kBytes - kHeaderBytes));
    assert(!check(kHeaderBytes, 0) && !check(kHeaderBytes, kBytes - kHeaderBytes + 1));
    assert(!check(kHeaderBytes - 1, 12) && !check(0, 12) && !check(kBytes + 1, 12) && !check(0xffffffffu, 2));
    write_log(kHeaderBytes, 12);
    put(kSections + 8, 0x1000), put(kSections + 12, kBytes - 0x1000);
    assert(valid(ram));
    put(kSections + 12, kBytes);
    assert(!valid(ram));
    put(kSections + 12, 0), put(kSections + 16, 7), put(kSections + 20, 1);
    assert(!valid(ram));
    write_log(kHeaderBytes, 12);
    put(0, kMagic ^ 1);
    assert(!valid(ram));
}

void test_progress() {
    Progress progress;
    assert(!progress.read(kBytes - 512, kBytes));       // a search for a partition map at the end
    assert(!progress.read(0, 4096) && !progress.read(0, 512) && !progress.read(8192, kBytes));
    assert(!progress.read(4096, 8192) && progress.read(8192, kBytes) && !progress.read(0, kBytes));
}

IOReturn read_disk(uint64_t block, uint64_t count, Buffer &buffer, IOReturn &status, uint64_t &bytes) {
    static IOReturn *status_out;
    static uint64_t *bytes_out;
    status_out = &status, bytes_out = &bytes;
    IOStorageCompletion completion{nullptr, [](void *, void *, IOReturn s, uint64_t b) { *status_out = s, *bytes_out = b; },
                                   nullptr};
    using Transfer = IOReturn (*)(void *, IOMemoryDescriptor *, uint64_t, uint64_t, IOStorageAttributes *,
                                  IOStorageCompletion *) noexcept;
    const auto call = reinterpret_cast<Transfer>(disk.methods[kpi::kSlotBlkDoAsyncReadWrite]);
    return call(node, reinterpret_cast<IOMemoryDescriptor *>(&buffer), block, count, nullptr, &completion);
}

void test_no_disk() {
    write_log(kHeaderBytes, 12);
    recorded = false;
    publish();
    recorded = true;
    publish();                                          // stage 1 found no log
    record[0] = reinterpret_cast<uintptr_t>(ram), record[1] = kBytes / 2;
    publish();
    assert(!published && !node && logged.empty());
    record[1] = kBytes;
    write_log(kHeaderBytes, 0);
    publish();
    assert(!published && !node);
}

void test_disk() {
    copy = nullptr;
    write_log(kHeaderBytes, 12);
    put(kChecksum, boot::firmware_crc32([](uint32_t offset) { return word(ram, kChecked + offset); }, kBytes - kChecked));
    logged.clear();
    publish();
    assert(published == node && marked == "EmbeddedDeviceTypePanicLog" && logged.find("matches") != std::string::npos);

    bool read_only = false;
    reinterpret_cast<IOReturn (*)(void *, bool *) noexcept>(disk.methods[kpi::kSlotBlkReportWriteProtection])(node, &read_only);
    assert(read_only);
    IOReturn status = 1;
    uint64_t bytes = 0;
    Buffer out{kIODirectionOut, std::vector<uint8_t>(512)}, in{kIODirectionIn, std::vector<uint8_t>(kBytes)};
    assert(read_disk(0, 1, out, status, bytes) == kIOReturnLockedWrite && status == 1);
    assert(read_disk(2048, 1, in, status, bytes) == kIOReturnBadArgument);
    assert(read_disk(1, 2048, in, status, bytes) == kIOReturnBadArgument);
    assert(read_disk(1, UINT64_MAX, in, status, bytes) == kIOReturnBadArgument && status == 1 && !threads);

    memset(ram, 0, sizeof ram);                         // the disk has its own copy
    assert(read_disk(0, 2048, in, status, bytes) == kIOReturnSuccess && !status && bytes == kBytes);
    assert(valid(in.bytes.data()) && !memcmp(in.bytes.data() + kHeaderBytes, "panic(cpu 1)", 12));
    assert(threads == 1 && !terminated);
    assert(read_disk(0, 2048, in, status, bytes) == kIOReturnSuccess && threads == 1);
    thread(nullptr);
    assert(slept == 5000 && terminated == node);
}

}  // namespace

const OSMetaClass kpi_gMetaClass_IOBlockStorageDevice{};
const uint64_t kpi_vtable_OSMetaClass[kpi::kVtableSlotsOSMetaClass + 2]{};
const uint64_t kpi_vtable_IOBlockStorageDevice[kpi::kVtableSlotsIOBlockStorageDevice + 2]{};

extern "C" {
void pectin_darwin_iolog_tramp(const char *format, const uint64_t *args, size_t count) {
    logged = format;
    if (count > 1) logged += reinterpret_cast<const char *>(args[1]);
}
void *kpi_IOMallocData(size_t bytes) { return malloc(bytes); }
void kpi_IOFreeData(void *p, size_t) { free(p); }
uintptr_t kpi_ml_io_map(uint64_t address, uint64_t) { return address; }
void *kpi_OSMetaClass_preModLoad(const char *) { return &token; }
int kpi_OSMetaClass_postModLoad(void *) { return 0; }
void kpi_OSMetaClass_ctor(OSMetaClass *, const char *, const OSMetaClass *, unsigned) {}
void kpi_OSMetaClass_instanceConstructed(const OSMetaClass *) {}
void kpi_IOBlockStorageDevice_ctor(void *, const OSMetaClass *) {}
bool kpi_IOBlockStorageDevice_init(void *, OSDictionary *) { return true; }
IOService *kpi_IOService_getResourceService() { return reinterpret_cast<IOService *>(&token); }
bool kpi_IOService_attach(IOService *, IOService *) { return true; }
bool kpi_IOService_start(IOService *, IOService *) { return true; }
void kpi_IOService_registerService(IOService *service, IOOptionBits) { published = service; }
bool kpi_IOService_terminate(IOService *service, IOOptionBits) { return terminated = service, true; }
void kpi_IORegistryEntry_setName(void *, const char *, const IORegistryPlane *) {}
bool kpi_IORegistryEntry_setPropBool(void *, const char *key, bool value) { return assert(value && !published), marked = key, true; }
bool kpi_IORegistryEntry_setPropObj(void *, const char *, OSObject *) { return true; }
IORegistryEntry *kpi_IOBSDRegistryEntryForDeviceTree(const char *) { return reinterpret_cast<IORegistryEntry *>(&token); }
OSObject *kpi_IORegistryEntry_copyProperty(const IORegistryEntry *, const char *name) {
    return recorded && !strcmp(name, "pectin-panic-log") ? reinterpret_cast<OSObject *>(record) : nullptr;
}
void *kpi_OSMetaClassBase_metaCast(const void *object, const char *) { return const_cast<void *>(object); }
const void *kpi_OSData_getBytesNoCopy(const OSData *data) { return data; }
unsigned kpi_OSData_getLength(const OSData *) { return sizeof record; }
OSDictionary *kpi_OSDictionary_withCapacity(unsigned) { return nullptr; }
bool kpi_OSDictionary_setObject(OSDictionary *, const char *, const OSObject *) { return true; }
OSObject *kpi_OSString_withCString(const char *) { return nullptr; }
void kpi_OSObject_release(const OSObject *) {}
IODirection kpi_IOMemoryDescriptor_getDirection(const IOMemoryDescriptor *memory) {
    return reinterpret_cast<const Buffer *>(memory)->direction;
}
IOByteCount kpi_IOMemoryDescriptor_writeBytes(IOMemoryDescriptor *memory, IOByteCount offset, const void *from, IOByteCount bytes) {
    memcpy(reinterpret_cast<Buffer *>(memory)->bytes.data() + offset, from, bytes);
    return bytes;
}
void *kpi_IOCreateThread(IOThreadFunc run, void *) { return ++threads, thread = run, &token; }
void kpi_IOExitThread() {}
void kpi_IOSleep(unsigned ms) { slept = ms; }
}

int main() {
    test_validity();
    test_progress();
    test_no_disk();
    test_disk();
    puts("PASS panic log: checks of the header, no disk without a log, read-only disk until it was read");
}
