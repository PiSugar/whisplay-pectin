# PiSugar 3 power reporting

Experimental on macOS 26B131. Tested with PiSugar 3 firmware v1.3.4 on a Pi 5.
Use the PiSugar 3 default address on the 40-pin header with I²C1 enabled
(`dtparam=i2c_arm=on`). Power down before fitting the board.

The driver checks address 0x57 for board generation 3, application mode
0x0f and the vendor string at 0xf0. It reads registers without unlocking
writes. The MCU exposes no battery change interrupt on this connection.
An IOKit timer requests a sample every five seconds through the same
interrupt-driven controller and lock as the audio codec. A failed read
leaves the last published values in place until identification and
sampling succeed again. They can become stale if the board stops responding.

The [driver](../drivers/power/pisugar3.cpp) publishes an IOPMPowerSource.
The kernel header describes capacity in mAh, but the MCU supplies a
percentage at 0x2a. Pectin uses the normalized 0–100 convention described
by IOPSKeys.h for Current Capacity and Max Capacity. Clients interpreting
the raw values as mAh cannot infer physical capacity from them.
Voltage uses millivolts from 0x22–0x23. External power is bit 7 of 0x02.
Charging is an estimate based on external power, charge enable (bit 6)
and a level below 100%. The board does not confirm net cell current.
The output current cannot supply that measurement. Pectin leaves cycle count and
design capacity unspecified. Omitting TimeRemaining caused `pmset` to show
`0:00 remaining` after startup on 26B131. The driver sets it to −1
(unknown), following IOPSKeys.h and the time validity convention in
[Apple PowerManagement](https://github.com/apple-oss-distributions/PowerManagement/blob/main/pmconfigd/BatteryTimeRemaining.m)
(source SHA-256 `0fda510fe1f810471e4c50ec4ea4dceaad06f769b1c159c9ac73cb3c9f3460b5`). It does not change charge limits,
RTC alarms, watchdog settings or shutdown policy.

Check `ioreg -r -c IOPMPowerSource -l` for voltage, capacity and external
power. Compare with `pmset -g batt` to test whether macOS recognizes the
source and follows capacity increases. With a charged battery and work
saved, compare external power before and after disconnecting the charger
for two sampling intervals.
Reconnect it and repeat while playing audio. Check for DMA errors.

On arm64, [powerd](https://github.com/apple-oss-distributions/PowerManagement/blob/main/pmconfigd/BatteryTimeRemaining.m#L1587-L1592)
uses `AppleRawExternalConnected` to suppress percentage increases while
discharging. With only `ExternalConnected`, 26B131 displayed 51% while
the MCU and IORegistry reported 76–83%. Both properties now reflect the
same physical USB detection bit before each `updateStatus()` notification.
The raw connection stays true when charging is disabled or the battery
is full. The bootloader's adapter rating cannot track plug changes.

After this change on a 16 GB Pi 5, both IORegistry and `pmset` followed
the same sequence of 52%, 48%, 51%, 52% and 71% at five-second intervals.
These rapid changes reflect voltage under load. They do not measure
the amount of charge delivered in that time.

## USB-C adapter and battery

On a Pi 5 with PiSugar 3, registering a second `IOPMPowerSource` with
`BatteryInstalled=false` for the USB-C adapter crashed `powerd` on 26B131
and blocked login. The regression first appeared with
[USB-C supply reporting](https://github.com/Cosmo/pectin/commit/51d6aa4563395018c81d489d795c082ebdb7ba30).

Pectin attaches the bootloader's [adapter rating](usb-c.md) to the
battery service before registration. This keeps both sets of information
on one source. The rating describes the Pi's input at boot and cannot
tell whether the PiSugar charger is connected. Only the MCU updates
external power, charging and capacity. Without a reported rating the
battery still works. Without a working battery service the USB-C driver
continues to publish the standalone adapter when a rating is available.

## Pi 5 observations

On a 16 GB Pi 5 running 26B131 with Whisplay Plus and HDMI disconnected,
a cold boot reached the login window and desktop. IORegistry showed one
PiSugar 3 power source with a 3000 mA adapter rating. The voltage changed
from 3787 to 3707 mV while charging. The same `powerd` process stayed up
through login, touch input and six seconds of silent audio playback.

With the charger attached, the MCU reported 51% and 3589 mV before
reboot. After reboot the source registered under I²C1. Both
`system_profiler SPPowerDataType` and `pmset -g batt` reported charging.
Three samples five seconds apart gave 58%, 56% and 69% at 3647, 3634
and 3741 mV respectively. The driver passes through the MCU percentage.
It can change quickly with voltage and load. The system display may also
lag a register update. A six-second silent playback test completed with
27 DMA wraps, zero errors and the same boot session.
