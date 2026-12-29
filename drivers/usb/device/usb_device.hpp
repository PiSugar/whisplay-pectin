#pragma once

namespace pectin::usb::port {
// Makes the Pi a USB network adapter for the computer at the other end of the USB-C cable. Does nothing unless
// config.txt switches the port on.
void start() noexcept;
}
