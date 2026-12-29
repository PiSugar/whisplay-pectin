# Whisplay Plus on Raspberry Pi 5

Experimental, targeting macOS 27.2.1 (26B131). Use a Pi 5 with the
Whisplay Plus 40-pin header and the ribbon connected to **CAM/DISP0**.
Power down before changing connections. For LCD setup, leave HDMI disconnected
and have a USB keyboard and mouse available. At the login window, enter the
Pi account's short name in **Name**, then press Tab to reach the password
field. The installer uses name and password sign-in because the avatar picker
can crash SecurityAgent on this build. LCD desktop output is experimental.
Speaker output is experimental. Stereo microphone capture and simultaneous playback were verified on one Pi 5 running 26B131.

On an Apple silicon Mac, follow the [drive preparation guide](../tools/prepare/README.md).
For this board use the following command. Preparation erases the selected drive.

```sh
./pectin-prepare --whisplay-plus --uart-log verbose --uart-console debug
```

The installer compiles [the overlay](../platform/bcm2712/overlays/whisplay-plus.dts)
with Homebrew dtc, checks that it applies to both bundled Pi 5 trees, then
adds `dtoverlay=whisplay-plus` in the Pi 5 section of the staged BOOT/config.txt.
Other boards and the shared runtime keep their normal settings. Remove the line
before reconnecting a camera to CAM/DISP0. If the HAT EEPROM already loads the
same overlay, avoid a second explicit load.

The default mount is 90° counterclockwise, with the original top edge on the
left. This gives a 640×480 landscape coordinate system. Touch reports use
the same rotation after correcting both sensor axes. The physical raster stays
480×640. HDMI outputs keep their own timing. The direction follows the
Whisplay Plus CarPlay reference (`lyra_media.py`, SHA-256
`7e87322cab8b99f4dc145a7a6267920f790f4896b99bf6677e56d3261a9b7ea9`).

## Verification

Capture [UART10](uart.md) before power-on. The verbose log reports the raw
ES8389 ID registers at I²C1 address 0x10 and GT911 startup. Reads can fail on
an uninitialized codec. The driver never writes a codec setting to test presence.
A declaration in the firmware tree alone is insufficient to publish an audio device.

On the Pi, these read-only commands need no administrator privileges.

```sh
ioreg -r -c PectinRP1Peripheral -l
ioreg -r -c PectinGT911 -l
hidutil list
```

With verbose UART logging (`serial=3`), these commands also work over SSH.
The peripheral's `CodecIDRead` indicates whether both reads succeeded.
`CodecIDFDFE` combines FD as the high byte and FE as the low byte.
The GT911 service reads seven bytes starting at 0x8047 for configuration
version, dimensions, contact limit and trigger mode. It leaves flash unchanged.
Compare `GT911Interrupts`, `GT911Frames` and `GT911Dispatches` before and after
tapping. Dispatches count calls into HID, without recording coordinates.
One startup check for pending data can increment `GT911Timeouts` without
an interrupt. Invalid frames and I/O failures have separate counters.

During reset, INT stays low through address selection and the 50 ms sync
interval. Since INT can precede data readiness, the private work loop
rechecks idle status at 1 ms intervals for up to 20 ms after starting a read.
There is no periodic scan. Timing reference: Raspberry Pi Linux
[goodix.c](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/input/touchscreen/goodix.c)
(SHA-256 `37f2e4ccde0bb039165333a1fc86df801f1caf8e89c0f9490f4b9c6c94aaf9aa`).

On 26B131, HID reports one absolute pointer for the digitizer. The first
finger controls it until release. Other contacts cannot take over a drag.
Lift all fingers before the next tap. Multi-finger gestures are unsupported.
Apple's [IOHIDEventService implementation](https://github.com/apple-oss-distributions/IOHIDFamily/blob/main/IOHIDFamily/IOHIDEventService.cpp)
(SHA-256 `5c6cddaff56418f72af6b0bc5c75da04ea7e7dff7f3090a486fee10062833a54`)
forwards absolute button changes only in range. Sending proximity exit alone
left Quartz one mouse-up short on the Pi and turned USB motion into dragging.
Send button-up at the last position before leaving range. Check that
`GT911ButtonDown` returns to zero and USB clicks work after a tap and drag.

Display sleep and system sleep follow different paths. During display sleep
normal touch reports reach WindowServer. During system sleep EL2 masks
interrupts except registered wake sources. After GT911 identification and
HID startup, Pectin registers the GPIO bank 0 vector that carries INT.
Other watched GPIOs share this vector. Only a touch edge and a valid contact
trigger [requestUserActive](https://github.com/apple-oss-distributions/xnu/blob/main/iokit/IOKit/pwr_mgt/RootDomain.h)
on the HID work loop, following the power request used by
[IOHIDSystem](https://github.com/apple-oss-distributions/IOHIDFamily/blob/main/IOHIDSystem/IOHIDSystem.cpp).
Lift all fingers before tapping again. The waking contact is consumed to
prevent a click on an unseen target.

To test system wake, confirm an actual sleep entry in `pmset -g log`.
With diagnostics enabled, check that `GT911Wakes` increases once and
`GT911ButtonDown` stays zero. A quick tap after `pmset displaysleepnow`
can light the panel before the system sleeps and does not test EL2.

On a Pi 5 running 26B131, tapping and dragging increased both the GT911
frame count and the service's `EventCount` in `hidutil dump services -f text`.
The controller reported 480×640, falling-edge interrupts and a configured
contact limit of 10. This value alone does not justify rewriting the controller.
The driver decodes up to five contacts. After the release fix, USB and
touch clicks worked in Setup Assistant. Quartz reported eight downs, eight
ups and no held left button. The codec returned
0x8389 from FD/FE.

## Speaker output

Use the 40-pin connector for I²C1 and I²S0. GPIO18 provides the bit clock,
GPIO19 the word select and GPIO21 the data to the codec. GPIO20 belongs
to the same pin group and carries microphone input. The 24.576 MHz codec
clock is on the board. RP1 derives 3.072 MHz from its 50 MHz reference
for two 32-bit slots per frame. The engine accepts 24-bit stereo at
48 kHz and uses the macOS volume and mute controls.

The existing IOAudioFamily driver has a single output engine. A usable
HDMI audio sink at boot takes priority. With HDMI disconnected, look for
**Whisplay Plus** in System Settings → Sound → Output. The driver checks
the firmware wiring and the codec ID before configuring the hardware.
It uses RP1 AXI DMA channel 0, TX handshake 32, interrupt 40 and MIP0
vector 12. HDMI uses a separate Broadcom DMA engine. The driver
limits DAC gain to −18 dB. Start with system volume low.

On the Pi 5 with build 26B131, I²S0 started with all four stereo transmitters
enabled (mask 0x0f). They share the TX DMA handshake. Configuring only the
first pair left the other three running. DMA consumed 12,288 frames every
64.003 ms and a continuous tone sounded like separate beeps. The driver
now disables all transmitters before enabling SDO0 alone (mask 0x01).
With the same measured 3.072 MHz bit clock, the average DMA period was
256.012 ms for both silence and a 2-second tone. These period measurements used a diagnostic build. The DMA error count alone stayed zero in both cases.

On 26B131, a DJI Wireless Mic Rx connected over USB to a separate Mac
captured the speaker at the login window. AVAudioEngine delivered 288,000
samples at 48 kHz with continuous timestamps. A 2-second 650 Hz test
tone occupied 200 consecutive 10 ms windows. The steady section varied
by 0.64 dB and the strongest nearby spectral peak was about 648 Hz.
This checks continuity on one board. It does not establish absolute
frequency accuracy or channel separation. Unexpected restarts occurred
during testing, including one after correcting the transmitter mask.
The cause is unknown.

The microphone uses a second IOAudioFamily engine at 48 kHz with two
24-bit channels. Both ES8389 differential inputs use +42 dB analog gain
and 0 dB digital gain. This raises quiet speech by 9 dB over the previous
setting and reduces headroom for loud sounds by the same amount.
RP1 DMA channel 1 reads SDI0 through RX handshake 31.
The engines share clocks and have separate sample buffers. Opening input
starts the receive channel and unmutes the ADC. Closing input mutes the
ADC and clears the receive buffer after DMA stops. macOS controls access
through Privacy & Security → Microphone.

Both engines clone the original `IOAudioEngine` virtual table, including
its 16-byte ABI header. The returned pointer starts at the first method.
Cloning from that pointer again would skip two methods and read past
the table. Install the shared subclass methods on each copy before the
input and output callbacks.

To check duplex operation on 26B131, confirm both devices appear in
`system_profiler SPAudioDataType`. With the board selected for both,
capture five seconds in memory and play a quiet 650 Hz tone for two
seconds starting one second into the test. Compare both channels with
the quiet intervals, check sample timestamps and verify the two DMA
error counters and `WhisplayDMAEnable` are zero after the engines stop.

With the earlier +33 dB input gain on the reference Pi 5, macOS
selected Whisplay Plus Microphone as the
default input and Whisplay Plus as the default output. AVAudioEngine
captured 240,000 stereo frames in five seconds without timestamp gaps.
The 650 Hz component was approximately −38 and −39 dBFS on the two
channels during playback, below −83 dBFS in the quiet intervals.
Both DMA rings wrapped 21 times with zero errors and stopped after use.
This test verifies duplex operation, not physical channel separation.

The [audio driver](../drivers/audio/whisplay_audio.cpp) and
[DMA layout](../drivers/audio/rp1_pcm.hpp) use the following references.

- [RP1 peripherals](https://datasheets.raspberrypi.com/rp1/rp1-peripherals.pdf),
  sections on GPIO functions, memory map and I²S.
- [PiSugar ES8389](https://github.com/PiSugar/whisplay-plus/blob/b321fca74e035d51e106e407beed4845ead6c4f6/sound/es8389.c)
  and [board wiring](https://github.com/PiSugar/whisplay-plus/blob/b321fca74e035d51e106e407beed4845ead6c4f6/sound/whisplay-core.c)
  for the 512fs divider, slave format, DAC gain and bias requirements.
- Raspberry Pi Linux rpi-6.12.y [clock controller](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/clk/clk-rp1.c)
  (`52e48eca35f0127e689798a0e24143f455bcc068ea285015b0c0775424a0a96e`),
  [DesignWare I²S](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/sound/soc/dwc/dwc-i2s.c)
  (`a4e612580fbb6c4414b98c6daf5dffc937baa61d7de6a4542b2e4f7ce60ca9c6`)
  and [AXI DMA](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/dma/dw-axi-dmac/dw-axi-dmac-platform.c)
  (`fe83870a64537c64ce2c89a5770e7b73e77deb2fe60570a88033be079a50fe80`)
  for PLL feedback, FIFO settings, CFG2 and descriptor ownership.

## Desktop output

Install the matching kernel and signed PectinMetal bundle together. With
the overlay loaded, no HDMI EDID at startup and the diagnostic token absent,
Pectin uses a fixed 640×480 landscape raster. The 26B131 login window clipped
the name field at native size. The preferred desktop is therefore 1024×768,
scaled to 640×480 by V3D. Both dimensions use the same 5/8 scale. Text is
smaller. A native 640×480 option keeps the original pixel size. Changing the
desktop mode leaves the link timing and physical touch axes unchanged.

PectinMetal requests an
optional seventh framebuffer information word for mount rotation. Existing
six-word replies mean no rotation. V3D rotates the final composition into
a tightly packed 480×640 buffer. RP1 consumes it in panel order. This avoids
a CPU transpose and keeps the logical desktop axes aligned with touch.

CAM0 and DSI0 share RP1 source 47 and interrupt vector 7. The driver uses
the frame-start interrupt to wake buffer waiters and deliver VSync. The
backlight stays off until the first desktop flip. The LCD has no HVS cursor
plane. Advertising GPLite caused the pointer to disappear on motion.
The panel now requests composition of the cursor into the desktop by
disabling GPLite on its IOMFB service. Check cursor motion, wake and touch
independently. HDMI
with an EDID at startup keeps the usual HDMI path. Simultaneous HDMI and DSI
and HDMI hot-plug during a panel boot are not implemented.

On a Pi 5 with 26B131, the physical panel displayed the macOS login
interface in landscape. IORegistry reported Whisplay Plus connected via
DSI at 640×480 in the first native-size test. The scaled build reported
a 1024×768 canvas and `IOMFBSupportsGPLite = No`. The confirmed flip count
advanced without GPU page faults or timeouts. Check the live driver state over SSH with these commands.

```sh
ioreg -r -c PectinMobileFramebuffer -l -w0 | grep -E 'DisplayWidth|DisplayHeight|Transport|PectinDisplayConnected'
ioreg -r -c PectinV3DAccelerator -l -w0 | tr ',' '\n' | grep -E 'PectinDSI|PrimaryFlips|V3DJobTimeouts|V3DJobPageFaults'
```

The driver confirms a flip on the next buffer acquisition. An idle screen
can therefore have one more armed flip than confirmed flips.
Compare `PectinDSIFrames`, `PectinDSIUnderflows` and `PectinDSIDMAErrors`
before and after visible corruption. These count interrupt observations.
They cannot detect every PHY or panel fault.

### Backlight

On 26B131 the DSI panel retains the external display setting for BGRA
scanout. Control Center brightness is unavailable in this mode. Reporting
the panel as internal selected `w40a` on the 8 GB Pi 5. The original Metal
driver delivered no frames in that mode. Experimental GPU conversion
restored frame delivery but left login text missing. With the experimental
render target enabled, only six frames matched 1,110 swap requests and
the login screen stopped updating. Both experiments were rolled back.
A successful offline shader compile does not validate the login screen.

The panel framebuffer accepts 16.16 brightness values from zero to one through
SPLC selectors 66 and 67. Blanking keeps the requested level and forces
GPIO22 low until the display resumes.

GPIO22 has no direct PWM function on RP1. This test implementation uses
the 2 ms period of the [Whisplay Plus GPIO PWM overlay](https://github.com/PiSugar/whisplay-plus/blob/b321fca74e035d51e106e407beed4845ead6c4f6/overlay/whisplay-plus.dts#L35-L51).
It schedules GPIO edges on a dedicated IOKit work loop. Intermediate levels
can vary with scheduling latency. Full brightness and blanking require no
periodic timer. Using RP1 PIO would require firmware resource allocation
and a separate mailbox driver. With diagnostics enabled, `DSI0BacklightUS`
records the requested on-time at the last brightness write, not a measurement.

On the Pi, build the [backlight probe](../tests/pi/whisplay_backlight.c)
with `clang tests/pi/whisplay_backlight.c -framework IOKit -framework CoreFoundation -o /tmp/whisplay-backlight`.
Run `/tmp/whisplay-backlight` as the logged-in user. It requests 30% for
five seconds and restores the previous level. On 26B131 the framebuffer
returned 19661 at 30% and 65536 after restoring full brightness.

## DSI0 scanout test

For a landscape panel, append `pectin_dsi_test=1` on the existing line of
`BOOT/cmdline.txt`, preserving the root selector. Use the
[BOOT update procedure](runtime.md#maintaining-the-boot-volume) and reboot.
Remove the token and reboot to disable the test. It runs only with the
expected panel graph, clock sources, lane order and available pins. A camera
enabled on port 0 blocks it. The token stays in the firmware tree.

The test uses a single contiguous XRGB8888 buffer and RP1 DMA auto-repeat.
The physical raster is 480×640. With the panel top on the left, expect eight
vertical bars starting with red, green and blue, with a white square at top
left. This exercises the DSI link independently of WindowServer. It does
not install a virtual display or modify the HDMI mode. The static buffer
remains pinned for the life of the test boot. Only initial link setup and
failure cleanup have bounded waits, with no periodic CPU refresh.

```sh
ioreg -r -c PectinRP1GPIO -l -w0 | grep DSI0
```

`DSI0Stage` identifies the last step reached. Check `pll` for clock lock,
`lanes` for data lane stop state, `panel` for command FIFO readiness,
and `scanout` for DMA status. `pattern` means DMA was busy and the backlight
was enabled. Verify the image visually because FIFO completion cannot
confirm that the panel accepted the commands. On the Pi 5 running 26B131
the panel showed all eight bars with white at top left. Brief red flicker
at startup stopped once the pattern settled at the initial 71 Hz setting. The initial 60 ms sample
recorded no DSI host errors or DMA underflow. This sample does not
cover later frames.

## Hardware boundaries

- The panel and camera share CAM/DISP0. With the ST7701P declared there, the
  camera probe leaves port 0 alone. Port 1 remains available. The RP1 DMA path is separate
  from the HDMI display controller.
  Lowering the HDMI width limit cannot provide that transport.
- Touch uses I²C6 on GPIO38/39 and a falling edge on GPIO13. GPIO6 resets the
  GT911. A separate interrupt-driven bus avoids exposing camera control on the
  40-pin I²C1 interface. The driver checks the product ID before publishing an
  IOHIDEventService. Native digitizer reports retain contact IDs and panel
  coordinates. No pointer emulation or input injection utility is installed.
- The [audio profile](#speaker-output) targets ES8389 boards. Input gain is fixed.

## Interface references

The wiring, timings, register addresses and report layout come from PiSugar's
[Whisplay Plus](https://github.com/PiSugar/whisplay-plus/tree/b321fca74e035d51e106e407beed4845ead6c4f6)
(`display/dts/display.dtsi`, `sound/dts/sound.dtsi`, `sound/es8389.h`,
`sensors/sensors.dtsi`, `esp32p4/main/main.c`). The overlay and
[GT911 driver](../drivers/gpio/gt911.hpp) are independent implementations.
The Linux modules are not bundled. See also the Raspberry Pi
[DSI driver](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/gpu/drm/rp1/rp1-dsi/rp1_dsi.c)
(SHA-256 `e61ee45df970b75f4f71636e1187aabf871b85c9f2336ab4d02ecaa0671b29da`)
and Apple's [IOHIDEventService interface](https://github.com/apple-oss-distributions/IOHIDFamily/blob/main/IOHIDFamily/IOHIDEventService.h)
(SHA-256 `9f9e51072c66a315f68438872303fa8cf851fedb96988db0216324008390f620`).

The [panel implementation](../drivers/display/st7701p.hpp) uses register
settings from PiSugar's two-lane module sheet
(`doc/2.8TR+ST7701S MIPI 2Lane .txt`, SHA-256
`c06fa663f698b0978888cabd5dbf2268baa09f5b0446b6c94d8868d46a9e0d0e`).
The PiSugar [panel driver](https://github.com/PiSugar/whisplay-plus/blob/b321fca74e035d51e106e407beed4845ead6c4f6/display/driver/st7701p_pisugar.c)
specifies the RGB888 column mode, E5/E8 pulse tails 3C A0, generic writes,
reset delays and nominal 26.8 MHz timing used in the first test.

The initial 58/9 PLL setting produced visible bands and DMA underflows
on the desktop. Rewriting the stride before each address as in Raspberry
Pi Linux did not resolve them. The [RP1 implementation](../drivers/display/rp1_dsi.cpp)
now tests PiSugar's 22 MHz timing from `doc/测试参数.png` in the revision above
(SHA-256 `5342b0e4d30bb5305f3ff2bff91f9da047f8bf4eab06fb95b15144759aa8ebe7`).
The 50 MHz crystal and 42/8 PLL ratio give 262.5 Mbps per lane.
The byte clock divided by 1.5 gives 21.875 MHz at the DPI input.
With 550×671 total periods this reduces refresh to 59.273 Hz and cuts
memory traffic at the expense of motion smoothness. Register and timing references from Raspberry Pi Linux rpi-6.12.y
with SHA-256 digests follow.

- [Host and PHY](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/gpu/drm/rp1/rp1-dsi/rp1_dsi_dsi.c)
  `f6e00be05f2d4a17fbde15e541598cee1eef12af2d68b999242dd927da97ce9d`
- [DPI DMA](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/gpu/drm/rp1/rp1-dsi/rp1_dsi_dma.c)
  `07c45e204fa6749450ac21c5c8a32900af43d255f88d6bc4aa352e2f9987f3af`
- [Clock controller](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/clk/clk-rp1.c)
  `52e48eca35f0127e689798a0e24143f455bcc068ea285015b0c0775424a0a96e`

## RP1 priority during DSI scanout

At 59.273 Hz the Pi 5 still showed bands. In one startup sample the driver
observed 409 underflows across 8,184 frame interrupts and 897 error flags
for 897 flips. The error flag is separate from the underflow indication.
Counting both does not establish that they share a cause.

The [priority configuration](../platform/bcm2712/rp1_priority.hpp) uses
the eight priority levels from PCIe2's `brcm,vdm-qos-map` when starting
this panel. It leaves PCIe1, missing maps, FIFO mode and unrelated boots
alone. RP1 can request priority over PCIe using vendor-defined messages.
The bridge is shared, so this can also change latency for USB and Ethernet.
The two tables mirror the firmware map because the BCM2712 forwarding
errata limit dynamic priority selection. Check `DSI0PreviousQoS`,
`DSI0QoSApplied`, `DSI0QoS` and `DSI0AXI` on PectinRP1GPIO. Readback
confirms configuration only. Compare underflows and visible bands under load.

References include the PCIe endpoint section of the
[RP1 Peripherals manual](https://datasheets.raspberrypi.com/rp1/rp1-peripherals.pdf)
and the BCM2712 register definitions and errata in
[pcie-brcmstb.c](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/pci/controller/pcie-brcmstb.c)
(SHA-256 `ebede451e8383497cc57911a5611ec4b5672d109890967ff031ba0e614d7b4fb`).

On the Pi 5 at 59.273 Hz with the original bridge configuration, four
seconds of unchanged scanout produced 44 additional underflow observations
in 240 frame interrupts. The flip and DMA error counts stayed at 1,203.
With the bridge configured, the low table changed from zero to 0xbbaa9888
and both tables passed readback. The first 6,260 frame interrupts through
login and dragging produced zero underflows. The separate bit 5 counter
still matched all 1,595 flips. Its interpretation on this RP1 revision
needs further verification. Do not use it as a count of visible artifacts.

The operator confirmed stable output and normal mouse operation after
reboot. Through 10,472 frame interrupts and 2,562 flips there were no
underflow indications, GPU page faults or GPU timeouts. The 71 Hz mode
has not been retested with the priority map enabled.

## Finder hover and screen recording on 26B131

The Finder regression and the screen recording failure are separate tests.

- In Finder, open Applications in icon view with the sidebar and Dock
  visible. Move the pointer in and out of the toolbar view controls,
  Back button and Search without clicking. Previously the sidebar briefly darkened,
  sometimes together with the left end of the Dock. Watch a stationary
  icon and the wallpaper for comparison. The effect persisted with Reduce
  Transparency enabled. Restore the original preference after testing.
  During a 40-second sample with 972 additional flips and 2,403 frame
  interrupts, underflows, presentation failures, GPU timeouts and GPU page
  faults remained zero. These counters do not verify composited pixels.
  With [desktop swaps](runtime.md#desktop-compositing) controlling panel
  output, a Pi 5 sample recorded 273 additional Metal submissions, 196
  matching swaps and 196 flips. The operator confirmed stable hover,
  dragging and scrolling. Check that `PectinPrimaryFlipsArmed` advances
  with `PectinDSIMatches` during this test. `PectinDSICommits` can advance
  faster when more than one command buffer contributes to a frame.
- In the local Screenshot toolbar, record the full screen while reproducing
  the issue. A 1024×768 H.264 recording decoded on a separate Mac yielded
  constant limited-range Y=16, U=0, V=0 in every frame (163 frames).
  This produces solid green. Verify actual image content before using
  system recordings to distinguish compositing from scanout artifacts.
  The operator confirmed a normal full-screen still screenshot on the Pi.
  The recording path remains unverified from capture through encoding.
