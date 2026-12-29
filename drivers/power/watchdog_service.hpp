#pragma once
/* The service through which Apple's watchdogd restarts a Mac whose desktop or another important
 * part of macOS has stopped answering. */

#include <stdint.h>

namespace pectin::watchdog {

/* Call once the hardware watchdog's interrupt runs. launchd then starts watchdogd. */
void publish_service() noexcept;

/* The time in microseconds by which watchdogd has to check in for the first time. Set it before that
 * interrupt runs. */
void start_by(uint64_t deadline) noexcept;

/* From that interrupt. Whether that time has passed without a check-in. */
bool never_started() noexcept;

/* From that interrupt. Panics when watchdogd is overdue. */
void enforce_checkins() noexcept;

}  // namespace pectin::watchdog
