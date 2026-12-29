#pragma once

namespace pectin::supply {
// Shows the rating of the power supply in System Information. Does nothing if the bootloader doesn't report it.
void publish() noexcept;
}
