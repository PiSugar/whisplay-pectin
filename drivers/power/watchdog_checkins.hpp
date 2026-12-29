#pragma once
/* When macOS counts as frozen although the kernel still runs. watchdogd checks in every 10 seconds.
 * The limits are those of Apple's driver. */

#include <stdint.h>

namespace pectin::watchdog {

/* macOS on its way to a restart or to turning off. watchdogd has exited by then. */
struct Shutdown {
    bool started;           /* programs are being ended */
    bool disks;             /* and disks unmounted */
    uint64_t disk_us;       /* the last time a disk finished an operation */
};

/* Times are in microseconds. The interrupt reads while watchdogd's thread writes. */
class Checkins {
    static constexpr uint64_t kSecond = 1000000u;
    uint64_t last_ = 0, count_ = 0;     /* last_ 0: watchdogd hasn't started */
    uint64_t start_by_ = 0;
    bool enabled_ = true;

public:
    static constexpr uint64_t kLimit = 90u, kShutdownLimit = 181u, kDiskLimit = 121u, kUnmountLimit = 1200u;

    bool enabled() const noexcept { return __atomic_load_n(&enabled_, __ATOMIC_ACQUIRE); }
    uint64_t count() const noexcept { return __atomic_load_n(&count_, __ATOMIC_ACQUIRE); }

    void check_in(uint64_t now) noexcept {
        __atomic_fetch_add(&count_, 1u, __ATOMIC_ACQ_REL);
        __atomic_store_n(&last_, now, __ATOMIC_RELEASE);
    }

    /* Before the interrupt runs. */
    void start_by(uint64_t deadline) noexcept { start_by_ = deadline; }

    /* macOS didn't get as far as watchdogd in time. */
    bool never_started(uint64_t now) const noexcept {
        return start_by_ && now >= start_by_ && !__atomic_load_n(&last_, __ATOMIC_ACQUIRE);
    }

    void disable() noexcept { __atomic_store_n(&enabled_, false, __ATOMIC_RELEASE); }

    /* The 90 seconds start anew. */
    void enable(uint64_t now) noexcept {
        __atomic_store_n(&count_, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&last_, now, __ATOMIC_RELEASE);
        __atomic_store_n(&enabled_, true, __ATOMIC_RELEASE);
    }

    /* Seconds since the last check-in if that is too long, otherwise 0. */
    uint64_t overdue(uint64_t now, const Shutdown &shutdown) const noexcept {
        const uint64_t last = __atomic_load_n(&last_, __ATOMIC_ACQUIRE);
        if (!enabled() || !last || now <= last + kLimit * kSecond) return 0;
        const uint64_t seconds = (now - last) / kSecond;
        if (!shutdown.started) return seconds;
        if (!shutdown.disks) return seconds >= kShutdownLimit ? seconds : 0;
        const uint64_t idle = now > shutdown.disk_us ? (now - shutdown.disk_us) / kSecond : 0;
        return seconds > kUnmountLimit || idle >= kDiskLimit ? seconds : 0;
    }
};

}  // namespace pectin::watchdog
