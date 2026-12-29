#include "hdmi_audio_bcm2712.hpp"
#include "hdmi_audio_format.hpp"
#include "audio_wire.hpp"
#include "generation_sample.hpp"
#include "stream_transaction.hpp"
#include "mai_positions.hpp"
#include "core_positions.hpp"
#include "record_loan.hpp"
#include "dma4_channel.hpp"
#include "bounded_sample.hpp"
#include "bcm2712_resources.hpp"
#include "boot_device.hpp"
#include "hdmi_dma_route.hpp"
#include "platform.hpp"
#include "hdmi_access.hpp"
#include "uart_log.hpp"

namespace pectin::hdmi_audio {
namespace {

namespace banks = bcm2712_resources;

// MAI offsets and active-low gate bits are separate from DT clock selectors.
struct PortRegisters {
    uint64_t hdmi, phy, rate_manager, packets;
    uint32_t mai_offset, clock_gate;
};
constexpr PortRegisters audio_port(const banks::HdmiResources &bank, uint32_t mai_offset,
                                   uint32_t gate) noexcept {
    return {bank.hdmi.base, bank.phy.base, bank.rm.base, bank.packet.base, mai_offset, gate};
}
constexpr PortRegisters kPorts[] = {
    audio_port(banks::hdmi0, 0x10, 1u << 3),
    audio_port(banks::hdmi1, 0x30, 1u << 4),
};
constexpr uint64_t kHdAudio = banks::hd.base;
constexpr uint64_t kDvpClock = banks::dvp_controller.base;
constexpr uint32_t kDvpGateReg = 0x08;
constexpr uint32_t kMaiCtl = 0x00, kMaiThr = 0x04, kMaiFmt = 0x08, kMaiData = 0x0c, kMaiSmp = 0x10;
constexpr uint32_t kChannelMap = 0xa4, kMaiConfig = 0xa8, kAudioPacket = 0xc0;
constexpr uint32_t kPacketConfig = 0xc4, kPacketStatus = 0xcc, kCrp = 0xd0;
constexpr uint32_t kCts0 = 0xd4, kCts1 = 0xd8, kScheduler = 0xe8;
constexpr uint32_t kHorizontalA = 0xec, kHorizontalB = 0xf0; // Active width and front porch, sync and back porch.
constexpr uint32_t kColorDepth = 0x18c;
constexpr uint32_t kPhyRef = 0x1c, kPhyPost = 0x28, kPhyVco = 0x2c;
constexpr uint32_t kRmOffset = 0x18;
struct MaiImages {
    uint32_t enable, reset, c0_thresholds;
    bool valid;
};
constexpr auto kMai = [] {
    MaiImages images{};
    images.valid = mai::pack_thresholds(28, 28, 16, 16, images.c0_thresholds);
    images.enable = mai::enable;
    images.reset = mai::reset | mai::errorf | mai::errore | mai::flush | mai::dlate;
    return images;
}();
static_assert(kMai.valid);
constexpr uint32_t kMaiEnable = kMai.enable;

constexpr uint32_t mai_running(uint32_t channels) noexcept {
    uint32_t count{};
    (void)mai::pack_raw_channel(channels, count);
    return mai::whole_sample | mai::channel_alignment | count | mai::enable;
}

// One bit per channel, and one nibble that sends each sample to the slot with the same number.
constexpr uint32_t channel_mask(uint32_t channels) noexcept { return (1u << channels) - 1; }
constexpr uint32_t channel_map(uint32_t channels) noexcept { return 0x76543210u & (~0u >> (32 - 4 * channels)); }
constexpr uint32_t kMaiChannels = 0x0c000000;
constexpr uint32_t kPacketChannels = 0x21002000;
constexpr uint32_t kStartRecovery = 0x01000000u;
constexpr uint32_t kEndRecovery = 0x02000000u;

constexpr uint32_t recovery_request(const PcmRate &rate) noexcept {
    return kStartRecovery | rate.n;
}

static_assert((kStartRecovery & audio_wire::max_parameter) == 0);
static_assert([] {
    for (const auto &rate : kPcmRates) {
        if (!rate.n || rate.n > audio_wire::max_parameter) return false;
        constexpr uint32_t links[] = {25'000'000, 25'200'000, 148'500'000, 600'000'000};
        for (auto link : links) {
            uint32_t cts{};
            if (!hdmi_packets::nearest_cts(link, rate.hz, rate.n, cts) ||
                !audio_wire::valid_recovery(link, rate.hz, rate.n, cts,
                                            audio_wire::Rounding::nearest_cts)) return false;
        }
    }
    return true;
}());

using AudioLocation = pectin::packet::Slot<4, 4>;
constexpr uint32_t kPacketEnable = pectin::packet::configuration_only_bit;
constexpr uint32_t kAudioSlotMask = AudioLocation::mask;
constexpr uint32_t kAudioSlotOffset = AudioLocation::byte_offset;
static_assert(sizeof(AudioInfoFrame) == pectin::packet::group_bytes);

constexpr uint32_t kDmaCs = dma4_channel::cs_offset, kDmaCb = dma4_channel::cb_offset;
constexpr uint32_t kDmaDebug = dma4_channel::debug_offset, kDmaTi = dma4_channel::ti_offset;
constexpr uint32_t kDmaSrc = dma4_channel::src_offset, kDmaSrcInfo = dma4_channel::srci_offset;
constexpr uint32_t kDmaLen = dma4_channel::len_offset, kDmaNext = dma4_channel::next_cb_offset;
constexpr uint32_t kDmaActive = dma4_channel::active_mask, kDmaError = dma4_channel::error_mask;
constexpr uint32_t kDmaOutstanding = dma4_channel::outstanding_transactions_mask;
constexpr uint32_t kDmaReset = 1u << 23;
constexpr uint32_t kDmaProtection = 3u << 8;
constexpr uint32_t kDmaRequestCsFlags = dma4_channel::persistent_policy(~0u);

struct PortRegions {
    MmioRegion hdmi, mai, packet, phy, rm;
};
MmioRegion g_hdmi, g_mai, g_packet, g_clock, g_dma, g_phy, g_rm;
// Pinned for the boot. In particular, a failed DMA reset can never release an active ring.
platform::UncachedDmaRegion g_buffer;
uint32_t g_hvs_version;
IOLock *g_sink_lock; // Each display reports its own monitor, from its own thread.
uint32_t g_sink_state;
uint32_t g_sink_port;
uint32_t g_dma_config, g_dma_request;
const char *g_controller_compatible;
uint8_t g_boot_edid[512];
size_t g_boot_edid_length;
char g_sink_name[32];
LpcmRates g_sink_rates;
uint8_t g_iec_rate = 2, g_word_length = 2;
uint8_t g_channels;
uint32_t g_running_rm, g_running_vco, g_running_sink_state;
restoration::RecordLoan<pectin::packet::words_per_group> g_packet_return;
bool g_quiesced, g_enable_only, g_armed;

constexpr uint32_t kSinkReady = 1u;
constexpr uint32_t kSinkInvalidated = 2u;
constexpr uint32_t kSinkFlags = kSinkReady | kSinkInvalidated;
constexpr uint32_t kSinkPortShift = 2;
constexpr uint32_t kSinkGenerationStep = 1u << (kSinkPortShift + 1);
bool g_owned, g_ungated, g_dma_stuck;
// The sound unit (MAI) still runs for a stream of ours. It stays on if the link goes first, and the
// setup of the next stream resets it.
bool g_mai_ours[2]; // By port

constexpr uint32_t sink_port(uint32_t state) noexcept { return state >> kSinkPortShift & 1u; }

// The registers are those of g_sink_port.
bool sink_ready(uint32_t state) noexcept {
    return (state & kSinkFlags) == kSinkReady && sink_port(state) == g_sink_port;
}

bool current_sink(uint32_t state) noexcept {
    return __atomic_load_n(&g_sink_state, __ATOMIC_ACQUIRE) == state;
}

bool same_stream_link() noexcept {
    return current_sink(g_running_sink_state);
}

// Defer MMIO until the sink generation matches.
struct Sample {
    const MmioRegion &region;
    uint32_t offset;
    uint32_t operator()() const noexcept { return region.rd32(offset); }
};

// The display driver finds monitors over DDC. The hot-plug bit can stay low with a picture on
// screen, so it does not count here either.
bool active_link(uint32_t state) noexcept {
    using generation_sample::observation;
    return sink_ready(state) && generation_sample::observe(state, current_sink,
        observation{Sample{g_hdmi, kScheduler}, [](uint32_t word) noexcept {
            return (word & pectin::scheduler::mode_active) != 0;
        }});
}

bool idle_dma(bool report_busy = false) noexcept {
    const auto cb = g_dma.rd32(kDmaCb);
    if (cb != 0 && !report_busy) return false;
    const auto cs = g_dma.rd32(kDmaCs);
    if (cb == 0 && (cs & (kDmaActive | kDmaOutstanding | kDmaError)) == 0) return true;
    if (report_busy) {
        const auto debug = g_dma.rd32(kDmaDebug);
        vlog("[pectin:audio] start rejected: DMA10 busy or faulted, CS=0x%08x CB=0x%08x DEBUG=0x%08x\n",
             cs, cb, debug);
    }
    return false;
}

// A changed sink cancels only work for that stream. DMA shutdown
// must observe the full drain/reset waits even after a disconnect.
enum class WaitScope { stream, shutdown };
using bounded_sample::outcome;
using bounded_sample::sampling_result;

sampling_result wait_bits(WaitScope scope, const MmioRegion &reg, uint32_t offset,
                          uint32_t mask, uint32_t expected, unsigned delay_us) noexcept {
    const auto current = [scope] { return scope == WaitScope::shutdown || same_stream_link(); };
    auto result = bounded_sample::run_while(100, bounded_sample::pause_policy::after_each_mismatch,
        [&] { return reg.rd32(offset); },
        [=](uint32_t value) { return (value & mask) == expected; },
        [=] {
            if (delay_us >= 1000) kpi_IOSleep(delay_us / 1000);
            else kpi_IODelay(delay_us);
        }, current);
    // The final timeout delay can itself span a notification.
    if (!current()) result.status = outcome::cancelled;
    return result;
}

bool enable_audio_clock() noexcept {
    const uint32_t gate = g_clock.rd32(kDvpGateReg);
    if (!same_stream_link()) return false;
    const uint32_t mask = kPorts[g_sink_port].clock_gate;
    g_ungated = (gate & mask) != 0; // Active low
    if (g_ungated) g_clock.wr32(kDvpGateReg, gate & ~mask);
    if (same_stream_link()) return true;
    g_ungated = false;
    return false;
}

void restore_audio_clock() noexcept {
    if (g_ungated && active_link(g_running_sink_state)) {
        const auto gate = g_clock.rd32(kDvpGateReg);
        if (same_stream_link()) g_clock.wr32(kDvpGateReg, gate | kPorts[g_sink_port].clock_gate);
    }
    g_ungated = false;
}

// All mutating paths hold the same lock as the mode setter. Notifications
// may still invalidate the generation between any two observations.
bool packet_link() noexcept {
    return active_link(g_running_sink_state) && link_clock_unchanged();
}

bool slot_config(bool enabled, uint32_t &config) noexcept {
    if (!same_stream_link()) return false;
    config = g_hdmi.rd32(kPacketConfig);
    return same_stream_link() && (config & kPacketEnable) &&
           bool(config & kAudioSlotMask) == enabled;
}

bool change_slot(bool before, bool after) noexcept {
    uint32_t config;
    if (!packet_link() || !slot_config(before, config)) return false;
    g_hdmi.wr32(kPacketConfig, after ? AudioLocation::enable(config) : AudioLocation::disable(config));
    return slot_config(after, config);
}

// Read the complete opaque record, including unused bytes. A control bit
// alone cannot distinguish an audio packet from the prior owner's data.
bool read_packet(bool enabled, AudioInfoFrame &info) noexcept {
    uint32_t config;
    if (!packet_link() || !slot_config(enabled, config)) return false;
    for (unsigned i = 0; i < pectin::packet::words_per_group; ++i) {
        if (!same_stream_link()) return false;
        info.words[i] = g_packet.rd32(kAudioSlotOffset + i * sizeof(uint32_t));
    }
    return slot_config(enabled, config) && packet_link();
}

bool expected_packet(AudioInfoFrame &info) noexcept {
    return read_packet(g_armed, info) &&
           g_packet_return.matches(g_running_sink_state, info.words, g_armed);
}

bool set_loan_enabled(bool enabled) noexcept {
    if (!change_slot(g_armed, enabled)) return false;
    g_armed = enabled;
    return g_packet_return.report_enabled(g_running_sink_state, enabled);
}

bool take_audio_slot() noexcept {
    if (!same_stream_link()) return false;
    const auto config = g_hdmi.rd32(kPacketConfig);
    const bool armed = (config & kAudioSlotMask) != 0;
    AudioInfoFrame before, parked;
    if (!(config & kPacketEnable) || !read_packet(armed, before) ||
        !change_slot(armed, false)) return false;
    const auto idle = wait_bits(WaitScope::stream, g_hdmi, kPacketStatus, kAudioSlotMask, 0, 1000);
    bool unchanged = read_packet(false, parked);
    for (unsigned i = 0; unchanged && i < pectin::packet::words_per_group; ++i)
        unchanged = before.words[i] == parked.words[i];
    if (!unchanged || idle.status != outcome::matched) {
        // Only undo the flag change if the packet is intact. Never rearm on retry.
        if (armed && !(unchanged && change_slot(false, true)) && same_stream_link()) {
            g_enable_only = g_packet_return.note_missing(g_running_sink_state);
        }
        return false;
    }
    return g_packet_return.capture(g_running_sink_state, parked.words, armed);
}

// Track only confirmed writes so a retry can detect a change of ownership.
bool write_packet(const AudioInfoFrame &info) noexcept {
    AudioInfoFrame observed;
    if (g_armed || !expected_packet(observed)) return false;
    for (unsigned i = 0; i < pectin::packet::words_per_group; ++i) {
        uint32_t config;
        if (!slot_config(false, config)) return false;
        const auto offset = kAudioSlotOffset + i * sizeof(uint32_t);
        g_packet.wr32(offset, info.words[i]);
        if (!same_stream_link() || g_packet.rd32(offset) != info.words[i] ||
            !same_stream_link() || !g_packet_return.report_word(g_running_sink_state, i, info.words[i]))
            return false;
    }
    return expected_packet(observed);
}

namespace transaction = pectin::audio::stream_transaction;
constexpr uint32_t kMaiBytes = kMaiSmp + sizeof(uint32_t);
constexpr uint32_t kAudioCoreBytes = 0x200;
constexpr transaction::Endpoints stream_registers{
    .divider = {0, kMaiSmp}, .control = {0, kMaiCtl}, .format = {0, kMaiFmt},
    .thresholds = {0, kMaiThr}, .config = {1, kMaiConfig}, .mapping = {1, kChannelMap},
    .packet = {1, kAudioPacket}, .recovery = {1, kCrp}, .cts0 = {1, kCts0}, .cts1 = {1, kCts1},
};

bool restore_audio_info_frame() noexcept {
    AudioInfoFrame original, observed;
    if (!g_packet_return.saved(g_running_sink_state, original.words)) return false;
    if (!g_quiesced) {
        // The slot can change owners without a generation change. Never disable a foreign packet.
        if (!g_owned || !expected_packet(observed) || !set_loan_enabled(false)) return false;
        const auto stopped = transaction::quiesce<kMaiBytes, kAudioCoreBytes, stream_registers>(
            g_mai, g_hdmi, same_stream_link, kMai.reset, kEndRecovery);
        // Retirement after the final store must not repeat the shutdown.
        if (stopped.step != 2) return false;
        g_mai_ours[g_sink_port] = false;
        g_quiesced = true;
    }
    if (!packet_link()) return false;
    // A retry may find the flag already restored. Do not disable it again.
    if (!g_armed) {
        uint32_t config;
        if (!slot_config(false, config)) return false;
        const auto idle = wait_bits(WaitScope::stream, g_hdmi, kPacketStatus, kAudioSlotMask, 0, 1000);
        if (idle.status == outcome::exhausted) {
            vlog("[pectin:audio] firmware audio InfoFrame restore timed out, status=0x%08x\n",
                 idle.sample);
            return false;
        }
        if (idle.status != outcome::matched || !write_packet(original)) return false;
        if (g_packet_return.original_enabled(g_running_sink_state) && !set_loan_enabled(true)) return false;
    }
    if (!expected_packet(observed) ||
        !g_packet_return.finish(g_running_sink_state, observed.words, g_armed)) return false;
    return true;
}

bool finish_packet_return() noexcept {
    if (!g_packet_return.pending()) return true;
    if (g_enable_only) {
        uint32_t config;
        if (packet_link() && slot_config(true, config))
            (void)g_packet_return.finish_missing(g_running_sink_state, true);
    } else {
        (void)restore_audio_info_frame();
    }
    (void)g_packet_return.retire_if_changed(__atomic_load_n(&g_sink_state, __ATOMIC_ACQUIRE));
    if (g_packet_return.pending()) return false;
    restore_audio_clock();
    return true;
}

bool enable_audio_info_frame(uint32_t channels) noexcept {
    const auto idle = wait_bits(WaitScope::stream, g_hdmi, kPacketStatus, kAudioSlotMask, 0, 1000);
    if (idle.status != outcome::matched || !write_packet(info_frame(channels)) ||
        !set_loan_enabled(true)) return false;
    const auto started = wait_bits(WaitScope::stream, g_hdmi, kPacketStatus, kAudioSlotMask, kAudioSlotMask, 1000);
    AudioInfoFrame observed;
    return started.status == outcome::matched && expected_packet(observed);
}

uint32_t mai_thresholds() noexcept {
    if (g_hvs_version == 0x54) return (0x10u << 23) | (0x10u << 15) | (0x1cu << 7) | 0x1cu;
    return kMai.c0_thresholds;
}

constexpr uint32_t resolve_dreq(uint32_t port, uint32_t hvs_version, uint32_t fdt_dreq) noexcept {
    // BCM2712 D0 silicon (HVS version 0x54) remaps HDMI0/HDMI1 MAI DREQs from
    // C0's 10/17 to 12/13. The bootloader normally supplies the D0 values with
    // overlays/bcm2712d0.dtbo. This covers a boot volume without that overlay.
    if (hvs_version == 0x54u) {
        if (port == 0u && fdt_dreq == 10u) return 12u;
        if (port == 1u && fdt_dreq == 17u) return 13u;
    }
    return fdt_dreq;
}

} // namespace

bool enabled() noexcept {
    int pi = 0, audio = 1;
    (void)kpi_PE_parse_boot_argn("pectin_hdmi_audio", &audio, sizeof(audio));
    return kpi_PE_parse_boot_argn("pectin_pi5", &pi, sizeof(pi)) && pi == 1 && audio != 0;
}

void select_port(uint32_t port, uint32_t hvs_version) noexcept {
    if (!enabled() || port >= sizeof(kPorts) / sizeof(kPorts[0])) return;
    if (hvs_version != 0x53 && hvs_version != 0x54) {
        klog("[pectin:audio] HVS revision 0x%x unsupported\n", hvs_version);
        return;
    }
    if (!g_sink_lock && !(g_sink_lock = kpi_IOLockAlloc())) return;
    g_sink_port = port;
    g_hvs_version = hvs_version;
}

static void (*g_sink_cb)(void *) noexcept = nullptr;
static void *g_sink_ctx = nullptr;
static uint32_t g_connection, g_connections;

// There is one output for both ports. It stays with its monitor until that one goes, and then moves here.
static struct {
    uint8_t edid[sizeof(g_boot_edid)];
    size_t length; // 0 without a second monitor that takes sound
    char name[sizeof(g_sink_name)];
} g_waiting;

namespace {
struct SinkGuard {
    SinkGuard() noexcept { kpi_IOLockLock(g_sink_lock); }
    ~SinkGuard() { kpi_IOLockUnlock(g_sink_lock); }
    SinkGuard(const SinkGuard &) = delete;
    SinkGuard &operator=(const SinkGuard &) = delete;
};
}

uint32_t connected_sink() noexcept { return __atomic_load_n(&g_connection, __ATOMIC_ACQUIRE); }

static void report_sink() noexcept {
    if (auto *cb = __atomic_load_n(&g_sink_cb, __ATOMIC_ACQUIRE)) cb(__atomic_load_n(&g_sink_ctx, __ATOMIC_RELAXED));
}

static void copy_name(char (&out)[sizeof(g_sink_name)], const char *name) noexcept {
    size_t n = 0;
    for (; n + 1 < sizeof(out) && name[n]; ++n) out[n] = name[n];
    out[n] = 0;
}

static bool takes_sound(uint32_t port, const LpcmRates &rates) noexcept {
    if (!(rates == LpcmRates{})) return true;
    klog("[pectin:audio] the monitor on HDMI%u takes no PCM sound\n", port);
    return false;
}

static void keep_sink(const uint8_t *edid, size_t length, const LpcmRates &rates, const char *monitor) noexcept {
    g_sink_rates = rates;
    mem_copy(g_boot_edid, edid, length);
    g_boot_edid_length = length;
    copy_name(g_sink_name, monitor);
}

static void connect_sink() noexcept {
    if (!++g_connections) ++g_connections;
    __atomic_store_n(&g_connection, g_connections, __ATOMIC_RELEASE);
}

void capture_boot_sink(const uint8_t *edid, size_t length, const char *monitor) noexcept {
    if (!g_hvs_version || length > sizeof(g_boot_edid)) return;
    const LpcmRates rates = hdmi_packets::lpcm_rates(edid, length);
    if (!takes_sound(g_sink_port, rates)) return;
    keep_sink(edid, length, rates, monitor);
    __atomic_store_n(&g_sink_state, g_sink_port << kSinkPortShift | kSinkReady, __ATOMIC_RELEASE);
    connect_sink();
}

const char *sink_name() noexcept { return g_sink_name[0] ? g_sink_name : "HDMI"; }
const char *controller_compatible() noexcept { return g_controller_compatible; }

void set_sink_callback(void (*cb)(void *) noexcept, void *ctx) noexcept {
    __atomic_store_n(&g_sink_ctx, ctx, __ATOMIC_RELAXED);
    __atomic_store_n(&g_sink_cb, cb, __ATOMIC_RELEASE);
}

// Whether the output belongs to the monitor on the other port.
static bool output_elsewhere(uint32_t port) noexcept {
    return connected_sink() && port != sink_port(__atomic_load_n(&g_sink_state, __ATOMIC_ACQUIRE));
}

static void invalidate_locked() noexcept {
    const uint32_t previous = __atomic_fetch_or(&g_sink_state, kSinkInvalidated, __ATOMIC_RELEASE);
    if (sink_ready(previous)) vlog("[pectin:audio] HDMI%u link down\n", sink_port(previous));
}

static void reconnect_locked(uint32_t port, const uint8_t *edid, size_t length, const char *monitor) noexcept;

static void remove_locked() noexcept {
    invalidate_locked();
    if (!__atomic_exchange_n(&g_connection, 0, __ATOMIC_ACQ_REL)) return;
    if (g_waiting.length) {
        const uint32_t other = sink_port(__atomic_load_n(&g_sink_state, __ATOMIC_ACQUIRE)) ^ 1u;
        reconnect_locked(other, g_waiting.edid, g_waiting.length, g_waiting.name);
        g_waiting.length = 0;
    } else {
        report_sink();
    }
}

static void wait_for_output(uint32_t port, const uint8_t *edid, size_t length, const char *monitor) noexcept {
    g_waiting.length = 0;
    if (!takes_sound(port, hdmi_packets::lpcm_rates(edid, length))) return;
    mem_copy(g_waiting.edid, edid, length);
    copy_name(g_waiting.name, monitor);
    g_waiting.length = length;
    vlog("[pectin:audio] HDMI%u link up, HDMI%u keeps the sound\n", port, port ^ 1u);
}

static void reconnect_locked(uint32_t port, const uint8_t *edid, size_t length, const char *monitor) noexcept {
    const uint32_t before = __atomic_load_n(&g_sink_state, __ATOMIC_ACQUIRE);
    bool same = connected_sink() && port == sink_port(before) && length == g_boot_edid_length;
    for (size_t i = 0; same && i < length; ++i) same = edid[i] == g_boot_edid[i];
    if (same && sink_ready(before)) return;
    if (!same) {
        if (!output_elsewhere(port)) remove_locked();
        if (output_elsewhere(port)) return wait_for_output(port, edid, length, monitor);
        const LpcmRates rates = hdmi_packets::lpcm_rates(edid, length);
        if (!takes_sound(port, rates)) return;
        keep_sink(edid, length, rates, monitor);
    }
    const uint32_t previous = __atomic_load_n(&g_sink_state, __ATOMIC_ACQUIRE);
    const uint32_t generation = (previous & ~(kSinkGenerationStep - 1)) + kSinkGenerationStep;
    __atomic_store_n(&g_sink_state, generation | port << kSinkPortShift | kSinkReady, __ATOMIC_RELEASE);
    vlog("[pectin:audio] HDMI%u link up, %s monitor\n", port, same ? "same" : "new");
    if (!same) connect_sink();
    report_sink();
}

void invalidate_link(uint32_t port) noexcept {
    if (!g_hvs_version) return;
    SinkGuard guard;
    // Every new video mode reports the monitor again.
    if (output_elsewhere(port)) g_waiting.length = 0;
    else invalidate_locked();
}

void remove_sink(uint32_t port) noexcept {
    if (!g_hvs_version) return;
    SinkGuard guard;
    if (output_elsewhere(port)) g_waiting.length = 0;
    else remove_locked();
}

void reconnect_sink(uint32_t port, const uint8_t *edid, size_t length, const char *monitor) noexcept {
    if (!g_hvs_version || port >= sizeof(kPorts) / sizeof(kPorts[0])) return; // No supported display hardware
    if (!edid || length == 0 || length > sizeof(g_boot_edid)) return remove_sink(port);
    SinkGuard guard;
    reconnect_locked(port, edid, length, monitor);
}

bool link_ok() noexcept {
    using generation_sample::observation;
    const uint32_t state = __atomic_load_n(&g_sink_state, __ATOMIC_ACQUIRE);
    return active_link(state) && generation_sample::observe(state, current_sink,
        observation{Sample{g_hdmi, kPacketConfig}, [](uint32_t word) noexcept { return (word & kPacketEnable) != 0; }});
}

bool link_clock_unchanged() noexcept {
    using generation_sample::observation;
    return generation_sample::observe(g_running_sink_state, current_sink,
        observation{Sample{g_rm, kRmOffset}, [](uint32_t word) noexcept { return word == g_running_rm; }},
        observation{Sample{g_phy, kPhyVco}, [](uint32_t word) noexcept { return word == g_running_vco; }});
}

static void (*g_wrap_cb)(void *, uint64_t) noexcept = nullptr;
static void *g_wrap_ctx = nullptr;
static bool g_dma_irq_enabled = false;
#ifndef PECTIN_HDMI_AUDIO_HOST_TEST
static IOService *g_dma_irq_nub = nullptr;
static constexpr unsigned kDma10IntId = 122u; /* BCM2712 DMA40 ch10 GIC SPI 90 */
static constexpr uint32_t kDmaInt = 1u << 2;

static int64_t dma10_relay(bool enable) noexcept {
    register uint64_t x0 __asm__("x0") = 0x77770008ULL;
    register uint64_t x1 __asm__("x1") = kDma10IntId;
    register uint64_t x2 __asm__("x2") = enable ? 1u : 0u;
    __asm__ volatile("hvc #0" : "+r"(x0) : "r"(x1), "r"(x2) : "memory");
    return static_cast<int64_t>(x0);
}

static void dma10_irq_handler(OSObject *, void *, IOService *, int) noexcept {
    const uint32_t cs = g_dma.rd32(kDmaCs);
    if ((cs & kDmaInt) != 0u) {
        g_dma.wr32(kDmaCs, (cs & ~kDmaError) | kDmaInt);
        const uint64_t ts = kpi_mach_absolute_time();
        if (auto *cb = __atomic_load_n(&g_wrap_cb, __ATOMIC_ACQUIRE)) {
            cb(__atomic_load_n(&g_wrap_ctx, __ATOMIC_RELAXED), ts);
        }
    }
}

static void setup_dma10_irq() noexcept {
    if (g_dma_irq_enabled) return;
    IORegistryEntry *entry = kpi_IOBSDRegistryEntryForDeviceTree("/arm-io/dma10");
    if (!entry) return;
    g_dma_irq_nub = static_cast<IOService *>(kpi_OSMetaClassBase_metaCast(entry, "IOService"));
    if (!g_dma_irq_nub) {
        kpi_OSObject_release(reinterpret_cast<const OSObject *>(entry));
        return;
    }
    auto *owner = reinterpret_cast<OSObject *>(g_dma_irq_nub);
    if (kpi_IOService_registerInterrupt(g_dma_irq_nub, 0, owner, dma10_irq_handler, nullptr) != kIOReturnSuccess) return;
    if (kpi_IOService_enableInterrupt(g_dma_irq_nub, 0) != kIOReturnSuccess || dma10_relay(true) != 0) {
        (void)kpi_IOService_unregisterInterrupt(g_dma_irq_nub, 0);
        return;
    }
    g_dma_irq_enabled = true;
    klog("[pectin:audio] DMA10 wrap interrupt enabled (GIC INTID=%u)\n", kDma10IntId);
}
#else
static void setup_dma10_irq() noexcept {}
#endif

void set_wrap_callback(void (*cb)(void *, uint64_t) noexcept, void *ctx) noexcept {
    __atomic_store_n(&g_wrap_ctx, ctx, __ATOMIC_RELAXED);
    __atomic_store_n(&g_wrap_cb, cb, __ATOMIC_RELEASE);
}

bool irq_active() noexcept { return g_dma_irq_enabled; }

static uint64_t ring_fifo() noexcept { return kHdAudio + kPorts[g_sink_port].mai_offset + kMaiData; }

// Fill the ring with silence and point the descriptor behind it at the part that these channels use.
static bool describe_ring() noexcept {
    DmaControlBlock block{};
    const uint64_t at = g_buffer.phys + kMaxDmaBytes;
    if (!dma_block(g_buffer.phys, at, ring_fifo(), g_dma_request, dma_bytes(g_channels), block, g_dma_irq_enabled))
        return false;
    mem_copy(reinterpret_cast<void *>(g_buffer.uncached_va + kMaxDmaBytes), &block, sizeof(block));
    constexpr int32_t silence[kMaxChannels]{};
    for (uint32_t i = 0; i < kRingFrames; ++i) write_frame(i, silence);
    write_barrier();
    return true;
}

bool prepare() noexcept {
    if (!g_hvs_version) return false;
    const uint32_t selected = sink_port(__atomic_load_n(&g_sink_state, __ATOMIC_ACQUIRE));
    uint32_t dma_request = 0;
    g_controller_compatible = bootdev::hdmi_audio_route(selected, dma_request);
    if (!g_controller_compatible) {
        klog("[pectin:audio] HDMI%u DMA40 route unavailable in firmware device tree\n", selected);
        return false;
    }
    static PortRegions mapped[2];
    const PortRegisters &port = kPorts[selected];
    PortRegions &regions = mapped[selected];
    if (!regions.rm.valid() &&
        !(regions.hdmi.map(port.hdmi, kAudioCoreBytes) && regions.mai.map(kHdAudio + port.mai_offset, kMaiBytes) &&
          regions.packet.map(port.packets, kAudioSlotOffset + sizeof(AudioInfoFrame)) &&
          regions.phy.map(port.phy, kPhyVco + sizeof(uint32_t)) &&
          regions.rm.map(port.rate_manager, kRmOffset + sizeof(uint32_t)))) return false;
    if ((!g_clock.valid() && !g_clock.map(kDvpClock, 0x0c)) ||
        (!g_dma.valid() &&
         !g_dma.map(hdmi_dma::registers.address, static_cast<uint32_t>(hdmi_dma::registers.size))) ||
        !idle_dma() ||
        (!g_buffer.valid() && !g_buffer.alloc(kMaxDmaBytes + sizeof(DmaControlBlock), kHostPageSize))) return false;
    g_hdmi = regions.hdmi;
    g_mai = regions.mai;
    g_packet = regions.packet;
    g_phy = regions.phy;
    g_rm = regions.rm;
    g_sink_port = selected;
    setup_dma10_irq();
    const uint32_t fdt_dreq = dma_request & 31u;
    const uint32_t dreq = resolve_dreq(g_sink_port, g_hvs_version, fdt_dreq);
    if (dreq != fdt_dreq) {
        klog("[pectin:audio] HDMI%u BCM2712 D0 silicon overriding C0 FDT DREQ %u -> %u\n",
             g_sink_port, fdt_dreq, dreq);
    }
    g_dma_request = dreq;
    g_channels = kMaxChannels; // Checks the ring at its largest size.
    if (!describe_ring()) return false;
    g_dma_config = kDmaProtection | (dma_request & kDmaRequestCsFlags);
    klog("[pectin:audio] HDMI%u %s: DMA10 DREQ=%u FIFO=0x%llx\n",
         g_sink_port, g_controller_compatible, dreq, static_cast<unsigned long long>(ring_fifo()));
    return true;
}

static bool stop_locked() noexcept;

namespace {
struct StreamStart {
    const PcmRate &rate;
    const StreamFormat &format;
    uint32_t cts, tmds;
    bool configured = false;

    bool current() const noexcept { return same_stream_link(); }
    bool link_matches() const noexcept {
        if (active_link(g_running_sink_state) && link_clock_unchanged()) return true;
        vlog("[pectin:audio] start rejected: HDMI%u link or clock changed before %s\n",
             g_sink_port, configured ? "DMA" : "MAI setup");
        return false;
    }
    bool program() noexcept {
        const transaction::Words settings{
            .divider = rate.mai_divider, .reset = kMai.reset, .run = mai_running(format.channels),
            .format = rate.mai_format(), .thresholds = mai_thresholds(),
            .config = kMaiChannels | channel_mask(format.channels), .mapping = channel_map(format.channels),
            .packet = kPacketChannels | channel_mask(format.channels), .recovery_n = recovery_request(rate), .cts = cts,
        };
        g_mai_ours[g_sink_port] = true;
        const auto result = transaction::setup<kMaiBytes, kAudioCoreBytes, stream_registers>(
            g_mai, g_hdmi, same_stream_link, settings);
        configured = result.status == operations::Status::complete;
        return configured;
    }
    bool verify_packet() const noexcept { return enable_audio_info_frame(format.channels); }
    bool publish() const noexcept {
        g_dma.wr32(kDmaCb, static_cast<uint32_t>((g_buffer.phys + kMaxDmaBytes) >> 5));
        return true;
    }
    bool enable() const noexcept {
        g_dma.wr32(kDmaCs, g_dma_config | kDmaActive);
        return true;
    }
    bool poll_active() const noexcept {
        const auto state = wait_bits(WaitScope::stream, g_dma, kDmaCs,
                                     kDmaError | kDmaActive, kDmaActive, 10);
        if (state.status == outcome::exhausted) {
            const auto cb = g_dma.rd32(kDmaCb);
            const auto debug = g_dma.rd32(kDmaDebug);
            vlog("[pectin:audio] start rejected: DMA10 did not start, CS=0x%08x CB=0x%08x DEBUG=0x%08x\n",
                 state.sample, cb, debug);
        }
        return state.status == outcome::matched;
    }
    void report() const noexcept {
        vlog("[pectin:audio] HDMI%u DMA channel 10 started, PCM=%u Hz %u ch %u bit TMDS=%u Hz\n",
             g_sink_port, rate.hz, format.channels, format.bits, tmds);
    }
    void cleanup() const noexcept { (void)stop_locked(); }
};
} // namespace

bool offered_rates(LpcmRates &out) noexcept {
    hdmi_access::Guard lock;
    const uint32_t state = __atomic_load_n(&g_sink_state, __ATOMIC_ACQUIRE);
    uint32_t mode[7];
    if (!lock || !active_link(state) ||
        !generation_sample::collect(state, current_sink, mode,
            Sample{g_rm, kRmOffset}, Sample{g_phy, kPhyRef}, Sample{g_phy, kPhyPost}, Sample{g_phy, kPhyVco},
            Sample{g_hdmi, kHorizontalA}, Sample{g_hdmi, kHorizontalB}, Sample{g_hdmi, kColorDepth})) return false;
    const auto &[rm, ref, post, vco, line_a, line_b, depth] = mode;
    out = fitting_rates(g_sink_rates, packets_per_second(tmds_clock(rm, vco, ref, post), line_a, line_b, depth));
    return true;
}

bool start(const StreamFormat &format) noexcept {
    hdmi_access::Guard lock;
    if (!lock) return false;
    const uint32_t sink_state = __atomic_load_n(&g_sink_state, __ATOMIC_ACQUIRE);
    if (g_owned || g_dma_stuck || !g_buffer.valid()) {
        vlog("[pectin:audio] start rejected: owned=%u dma_stuck=%u ring=%u\n",
             g_owned ? 1u : 0u, g_dma_stuck ? 1u : 0u, g_buffer.valid() ? 1u : 0u);
        return false;
    }
    // Resolve the previous loan before replacing its generation or saved bytes.
    if (!finish_packet_return()) return false;
    g_enable_only = g_quiesced = g_armed = false;
    if (!sink_ready(sink_state)) {
        vlog("[pectin:audio] start rejected: HDMI%u sink state=0x%x\n", g_sink_port, sink_state);
        return false;
    }
    uint32_t link[1];
    if (!generation_sample::collect(sink_state, current_sink, link, Sample{g_hdmi, kScheduler})) return false;
    if ((link[0] & pectin::scheduler::mode_active) == 0) {
        vlog("[pectin:audio] start rejected: inactive HDMI%u link, SCHED=0x%08x\n", g_sink_port, link[0]);
        return false;
    }

    uint32_t transmitter[8];
    if (!generation_sample::collect(sink_state, current_sink, transmitter,
            Sample{g_hdmi, kPacketConfig}, Sample{g_rm, kRmOffset},
            Sample{g_phy, kPhyRef}, Sample{g_phy, kPhyPost}, Sample{g_phy, kPhyVco},
            Sample{g_hdmi, kHorizontalA}, Sample{g_hdmi, kHorizontalB}, Sample{g_hdmi, kColorDepth})) return false;
    const auto &[config, rm, ref, post, vco, line_a, line_b, depth] = transmitter;
    const uint32_t tmds = tmds_clock(rm, vco, ref, post);
    if (!idle_dma(/*report_busy=*/true)) return false;
    if ((config & kPacketEnable) == 0) {
        vlog("[pectin:audio] start rejected: HDMI%u packet RAM disabled\n", g_sink_port);
        return false;
    }
    const PcmRate *rate = supported_format(g_sink_rates, format);
    if (!rate || !fits_link(format.channels, format.hz, packets_per_second(tmds, line_a, line_b, depth))) {
        vlog("[pectin:audio] start rejected: PCM %u Hz %u ch %u bit unavailable\n",
             format.hz, format.channels, format.bits);
        return false;
    }
    uint32_t cts = 0;
    if (!hdmi_packets::nearest_cts(tmds, rate->hz, rate->n, cts)) {
        vlog("[pectin:audio] start rejected: invalid HDMI%u clock for audio\n", g_sink_port);
        return false;
    }
    g_running_sink_state = sink_state;
    g_running_rm = rm;
    g_running_vco = vco;
    if (!active_link(g_running_sink_state) || !link_clock_unchanged()) {
        vlog("[pectin:audio] start rejected: HDMI%u link or clock changed during probe\n", g_sink_port);
        return false;
    }
    if (!enable_audio_clock()) return false;
    const uint32_t mai = g_mai.rd32(kMaiCtl);
    if ((mai & kMaiEnable) != 0 && !g_mai_ours[g_sink_port]) {
        vlog("[pectin:audio] start rejected: HDMI%u MAI already enabled, CTL=0x%08x\n", g_sink_port, mai);
        restore_audio_clock();
        return false;
    }
    if (!take_audio_slot()) {
        restore_audio_clock();
        return false;
    }
    g_owned = true;
    __atomic_store_n(&g_iec_rate, rate->iec_code, __ATOMIC_RELAXED);
    __atomic_store_n(&g_word_length, iec_word_length(format.bits), __ATOMIC_RELAXED);
    __atomic_store_n(&g_channels, format.channels, __ATOMIC_RELAXED);
    if (!describe_ring()) {
        (void)stop_locked();
        return false;
    }
    StreamStart stream{*rate, format, cts, tmds};
    return transaction::start(stream);
}

static bool stop_locked() noexcept {
    if (!g_owned) return finish_packet_return() && !g_dma_stuck;
    if (g_dma.rd32(kDmaCb) != 0 || !idle_dma()) {
        g_dma.wr32(kDmaCs, g_dma_config);
        (void)wait_bits(WaitScope::shutdown, g_dma, kDmaCs, kDmaOutstanding, 0, 10);
        g_dma.wr32(kDmaCs, kDmaProtection);
        g_dma.wr32(kDmaDebug, g_dma.rd32(kDmaDebug) | kDmaReset);
        const bool cb_cleared =
            wait_bits(WaitScope::shutdown, g_dma, kDmaCb, ~0u, 0, 10).status == outcome::matched;
        g_dma_stuck = !cb_cleared || !idle_dma();
    }
    const bool returned = finish_packet_return();
    g_owned = false;
    if (g_dma_stuck) vlog("[pectin:audio] DMA stop failed, keeping ring pinned\n");
    return returned && !g_dma_stuck;
}

bool stop() noexcept {
    hdmi_access::Guard lock;
    return lock && stop_locked();
}

bool stop_transport() noexcept {
    hdmi_access::Guard lock;
    if (!lock) return false;
    if (stop_locked()) return true;
    // The timer is already cancelled. Let the engine leave its running state
    // when the transport is down, even if a packet still needs a retry.
    // Without a link nothing plays, and the packet cannot be reached.
    if (g_dma_stuck || g_owned || !g_packet_return.pending() ||
        (!g_enable_only && !g_quiesced && active_link(g_running_sink_state))) return false;
    vlog("[pectin:audio] transport stopped, packet return pending\n");
    return true;
}

bool dma_frame(uint32_t &frame) noexcept {
    if ((g_dma.rd32(kDmaCs) & (kDmaActive | kDmaError)) != kDmaActive) return false;
    const uint32_t source = g_dma.rd32(kDmaSrc);
    const uint32_t info = g_dma.rd32(kDmaSrcInfo);
    const uint64_t pos = dma4_channel::source_address(source, info);
    if (pos < g_buffer.phys || pos > g_buffer.phys + dma_bytes(g_channels)) return false;
    // An end-of-descriptor read before reload still belongs to the old loop.
    const uint64_t index = (pos - g_buffer.phys) / (g_channels * sizeof(uint32_t));
    frame = index == kRingFrames ? kRingFrames - 1 : static_cast<uint32_t>(index);
    return true;
}

void log_transport_state(bool hdmi_active) noexcept {
    const uint32_t cs = g_dma.rd32(kDmaCs);
    const uint32_t cb = g_dma.rd32(kDmaCb);
    const uint32_t debug = g_dma.rd32(kDmaDebug);
    const uint32_t ti = g_dma.rd32(kDmaTi);
    const uint32_t src = g_dma.rd32(kDmaSrc);
    const uint32_t srci = g_dma.rd32(kDmaSrcInfo);
    const uint32_t length = g_dma.rd32(kDmaLen);
    const uint32_t next = g_dma.rd32(kDmaNext);
    // DMA belongs to the channel. The MAI snapshot belongs to this stream only.
    uint32_t stream[5];
    const bool read_mai = hdmi_active && active_link(g_running_sink_state) &&
        generation_sample::collect(g_running_sink_state, current_sink, stream,
            Sample{g_mai, kMaiCtl}, Sample{g_mai, kMaiThr}, Sample{g_mai, kMaiFmt},
            Sample{g_mai, kMaiSmp}, Sample{g_hdmi, kPacketStatus});
    vlog("[pectin:audio] DMA10 fault CS=%08x CB=%08x DEBUG=%08x TI=%08x SRC=%08x SRCI=%08x LEN=%08x NEXT=%08x\n",
         cs, cb, debug, ti, src, srci, length, next);
    if (!read_mai || !same_stream_link()) return;
    const auto &[ctl, threshold, format, divider, packets] = stream;
    vlog("[pectin:audio] HDMI%u fault MAI_CTL=%08x THR=%08x FMT=%08x SMP=%08x PACKET_STATUS=%08x\n", g_sink_port,
         ctl, threshold, format, divider, packets);
}

void write_frame(uint32_t frame, const int32_t *samples) noexcept {
    auto *ring = reinterpret_cast<volatile uint32_t *>(g_buffer.uncached_va);
    const uint8_t iec_rate = __atomic_load_n(&g_iec_rate, __ATOMIC_RELAXED);
    const uint8_t word_length = __atomic_load_n(&g_word_length, __ATOMIC_RELAXED);
    const uint32_t channels = __atomic_load_n(&g_channels, __ATOMIC_RELAXED);
    for (uint32_t channel = 0; channel < channels; ++channel) {
        const uint32_t slot = hdmi_slot(channel);
        ring[frame * channels + slot] = subframe(samples[channel], frame, slot, iec_rate, word_length);
    }
}

void write_barrier() noexcept {
    platform::dsb_sy();
}

} // namespace pectin::hdmi_audio
