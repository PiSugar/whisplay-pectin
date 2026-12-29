#pragma once

#include "hdmi_sink.hpp"

#include <stddef.h>
#include <stdint.h>

namespace pectin::hdmi_audio {

using hdmi_packets::LpcmRates;

struct StreamFormat {
    uint32_t hz;
    uint8_t channels, bits;

    constexpr bool operator==(const StreamFormat &) const = default;
};

bool enabled() noexcept;
// The port of the display at startup, with or without a monitor.
void select_port(uint32_t port, uint32_t hvs_version) noexcept;
void capture_boot_sink(const uint8_t *edid, size_t length, const char *monitor) noexcept;
const char *controller_compatible() noexcept;
const char *sink_name() noexcept;
// The connected monitor that takes sound, or 0. Each connection has its own number.
uint32_t connected_sink() noexcept;
// What the monitor lists and the video mode leaves room for. Fails without an active link.
bool offered_rates(LpcmRates &out) noexcept;
// Called after a monitor or video mode is ready, and after the monitor has gone.
void set_sink_callback(void (*cb)(void *) noexcept, void *ctx) noexcept;
// The display driver reports both ports. The link is down for a new video mode. The monitor stays.
void invalidate_link(uint32_t port) noexcept;
void remove_sink(uint32_t port) noexcept;
void reconnect_sink(uint32_t port, const uint8_t *edid, size_t length, const char *monitor) noexcept;
void register_device() noexcept;

// Sets up the port of the connected monitor. No stream may run.
bool prepare() noexcept;
void set_wrap_callback(void (*cb)(void *, uint64_t) noexcept, void *ctx) noexcept;
bool irq_active() noexcept;
bool start(const StreamFormat &format) noexcept;
// stop requires a settled packet. The engine asks only whether transport stopped.
bool stop() noexcept;
bool stop_transport() noexcept;
// Whether a monitor that takes sound is ready.
bool link_ok() noexcept;
bool link_clock_unchanged() noexcept;
bool dma_frame(uint32_t &frame) noexcept;
void log_transport_state(bool hdmi_active) noexcept;
// Takes 24-bit samples in the channel order of macOS, for the channels of the last start.
void write_frame(uint32_t frame, const int32_t *samples) noexcept;
void write_barrier() noexcept;

} // namespace pectin::hdmi_audio
