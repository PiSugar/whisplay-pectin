#pragma once
/* After a panic, stage 1 keeps the log from /pram (kernel/image.py). macOS doesn't know that place, but
 * its DumpPanic also looks for a disk marked as a panic log and turns it into the usual crash report.
 * This shows the copy as such a disk. */

#include <stdint.h>

namespace pectin::panic_log {

inline constexpr uint32_t kBytes = 0x100000;        /* PANIC_SIZE in kernel/pack.py */
inline constexpr uint32_t kMagic = 0x46554e4b;
inline constexpr uint32_t kHeaderBytes = 0x331;
/* embedded_panic_header: the checksum covers everything after it. Then the log, the stackshot and the
 * other log, each with its offset and length. */
inline constexpr uint32_t kChecksum = 0x04, kChecked = 0x08, kSections = 0x14, kSectionCount = 3;

inline uint32_t word(const uint8_t *log, uint32_t offset) noexcept {
    uint32_t value;
    __builtin_memcpy(&value, log + offset, sizeof value);
    return value;
}

/* RAM holds anything after a cold start. The panic text is required, the other two are not. */
inline bool valid(const uint8_t *log) noexcept {
    if (word(log, 0) != kMagic) return false;
    for (uint32_t i = 0; i < kSectionCount; ++i) {
        const uint32_t offset = word(log, kSections + 8 * i), length = word(log, kSections + 8 * i + 4);
        if (!length && i) continue;
        if (!length || offset < kHeaderBytes || offset > kBytes || length > kBytes - offset) return false;
    }
    return true;
}

/* How far the disk has been read from its start. */
class Progress {
    uint64_t end_ = 0;

public:
    /* True once: for the read that completes the disk. */
    bool read(uint64_t begin, uint64_t end) noexcept {
        uint64_t reached = __atomic_load_n(&end_, __ATOMIC_RELAXED);
        while (begin <= reached && end > reached)
            if (__atomic_compare_exchange_n(&end_, &reached, end, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED))
                return end == kBytes;
        return false;
    }
};

/* After the startup disk has its number. Does nothing without a log. */
void publish() noexcept;

}  // namespace pectin::panic_log
