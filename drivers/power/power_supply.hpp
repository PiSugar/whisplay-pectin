#pragma once

namespace pectin {
struct IOService;

namespace supply {
// Called once during header discovery, only after the battery has started.
void publish_battery(IOService *source) noexcept;
// Publish a standalone adapter after root selection if there is no battery.
void publish() noexcept;
} // namespace supply
} // namespace pectin
