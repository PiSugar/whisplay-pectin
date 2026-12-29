#include "panic_log.hpp"

#include "media.hpp"
#include "radio_boot_data.hpp"
#include "service_class.hpp"
#include "storage_props.hpp"

namespace pectin::panic_log {
namespace {

inline constexpr uint32_t kSector = 512, kInstanceBytes = 0x400;

ServiceClass<kInstanceBytes> disk{};
IOService *node;
uint8_t *copy;
Progress progress;

storage::Media describe(void *) noexcept {
    return {"", "Panic Log", "", "", kBytes / kSector, kSector, true, true, false};
}
IOReturn flush(void *) noexcept { return kIOReturnSuccess; }
IOReturn write_protected(void *, bool *out) noexcept {
    if (out) *out = true;
    return kIOReturnSuccess;
}
const OSMetaClass *meta(const void *) noexcept { return disk.type.as_meta(); }
OSObject *no_factory(const OSMetaClass *) noexcept { return nullptr; }
void no_dtor(void *) noexcept {}

/* DumpPanic is done with the disk. It would only be a disk that macOS can't mount. DumpPanic still asks
 * for the block size after reading, so not at once. */
void withdraw(void *) noexcept {
    kpi_IOSleep(5000);
    kpi_IOService_terminate(node, 0u);
    kpi_IOExitThread();
}

IOReturn transfer(void *, IOMemoryDescriptor *buffer, uint64_t block, uint64_t count, IOStorageAttributes *,
                  IOStorageCompletion *completion) noexcept {
    constexpr uint64_t blocks = kBytes / kSector;
    if (!buffer || !completion || !completion->action || !count || block >= blocks || count > blocks - block)
        return kIOReturnBadArgument;
    if ((kpi_IOMemoryDescriptor_getDirection(buffer) & kIODirectionInOut) != kIODirectionIn) return kIOReturnLockedWrite;
    const uint64_t begin = block * kSector, bytes = count * kSector;
    const uint64_t done = kpi_IOMemoryDescriptor_writeBytes(buffer, 0, copy + begin, bytes);
    complete_storage(completion, done == bytes ? kIOReturnSuccess : kIOReturnIOError, done);
    if (done == bytes && progress.read(begin, begin + bytes)) (void)kpi_IOCreateThread(withdraw, nullptr);
    return kIOReturnSuccess;
}

/* Where stage 1 put the log. 0 without one. */
uint64_t address() noexcept {
    IORegistryEntry *chosen = kpi_IOBSDRegistryEntryForDeviceTree("/chosen");
    if (!chosen) return 0;
    OSObject *property = kpi_IORegistryEntry_copyProperty(chosen, "pectin-panic-log");
    kpi_OSObject_release(reinterpret_cast<const OSObject *>(chosen));
    if (!property) return 0;
    uint64_t record[2]{};
    if (kpi_OSMetaClassBase_metaCast(property, "OSData")) {
        const auto *data = reinterpret_cast<const OSData *>(property);
        if (kpi_OSData_getLength(data) == sizeof record)
            mem_copy(record, kpi_OSData_getBytesNoCopy(data), sizeof record);
    }
    kpi_OSObject_release(property);
    return record[1] == kBytes ? record[0] : 0;
}

bool load() noexcept {
    const uint64_t from = address();
    MmioRegion memory;
    if (!from || !memory.map(from, kBytes)) return false;
    copy = static_cast<uint8_t *>(kpi_IOMallocData(kBytes));
    if (!copy) return false;
    const auto read = [&](uint32_t offset) { return memory.rd32(offset); };
    boot::copy_bytes(read, 0, copy, kBytes);
    if (!valid(copy)) {
        klog("[pectin:panic] the last panic left no complete log\n");
        kpi_IOFreeData(copy, kBytes);
        return false;
    }
    /* A damaged log still helps, so DumpPanic gets it anyway. */
    const uint32_t checksum = boot::firmware_crc32([](uint32_t offset) { return word(copy, kChecked + offset); },
                                                   kBytes - kChecked);
    klog("[pectin:panic] log of the last panic: %u bytes, checksum %s\n", word(copy, kSections + 4),
         checksum == word(copy, kChecksum) ? "matches" : "differs");
    return true;
}

bool define_class() noexcept {
    void *module = kpi_OSMetaClass_preModLoad("com.apple.driver.FairPlayIOKit");
    if (!module) return false;
    const bool named = disk.type.init("PectinPanicLog", &kpi_gMetaClass_IOBlockStorageDevice, kInstanceBytes, no_factory);
    if (kpi_OSMetaClass_postModLoad(module) != 0 || !named) return false;
    return disk.prepare(kpi_vtable_IOBlockStorageDevice, kpi::kVtableSlotsIOBlockStorageDevice, [](uint64_t *methods) {
        set_vslot(methods, kpi::kSlotDtorD1, no_dtor);
        set_vslot(methods, kpi::kSlotDtorD0, no_dtor);
        set_vslot(methods, kpi::kSlotGetMetaClass, meta);
        storage::BlockService<describe, flush>::install(methods);
        set_vslot(methods, kpi::kSlotBlkReportWriteProtection, write_protected);
        set_vslot(methods, kpi::kSlotBlkDoAsyncReadWrite, transfer);
    });
}

}  // namespace

void publish() noexcept {
    IOService *resources = kpi_IOService_getResourceService();
    if (node || !resources || !load()) return;
    node = define_class() ? disk.create(kpi_IOBlockStorageDevice_ctor) : nullptr;
    if (!node || !kpi_IOBlockStorageDevice_init(node, nullptr)) {
        klog("[pectin:panic] no disk for the log: macOS won't write a crash report\n");
        return;
    }
    kpi_IORegistryEntry_setName(node, "PectinPanicLog", nullptr);
    /* DumpPanic searches for this property. */
    kpi_IORegistryEntry_setPropBool(node, "EmbeddedDeviceTypePanicLog", true);
    storage_props::publish(node, {nullptr, "Panic Log", nullptr, nullptr, nullptr, nullptr, "Internal"});
    if (kpi_IOService_attach(node, resources) && kpi_IOService_start(node, resources))
        kpi_IOService_registerService(node, 0u);
}

}  // namespace pectin::panic_log
