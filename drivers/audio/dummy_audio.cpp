#include "dummy_audio.hpp"
#include "boot_device.hpp"
#include "ioaudio.hpp"
#include "uart_log.hpp"

// Drops the samples and runs on the system clock. Uses no sound hardware.
namespace pectin::dummy_audio {
namespace {

using namespace ioaudio;

constexpr char kName[] = "Dummy";
constexpr silent_clock::Ring kRing{48000, 12288};
constexpr AudioFormat kFormat{2, kLinearPcm, kSignedInt, 16, 16, 1, 1, 1, 0};
constexpr SampleRate kRate{kRing.hz, 0};
constexpr uint32_t kPcmBytes = kRing.frames * 2 * sizeof(int16_t);

struct Engine {
    IOBufferMemoryDescriptor *pcm;
    IOTimerEventSource *timer;
    SilentRun run;
    bool running;
};

constinit Classes g_classes{};

Engine &self(AudioEngine *engine) noexcept { return state_of<Engine>(engine); }

void tick(OSObject *target, IOTimerEventSource *timer) noexcept {
    auto *engine = reinterpret_cast<AudioEngine *>(target);
    Engine &e = self(engine);
    if (e.running) (void)kpi_IOTimerEventSource_setTimeoutMS(timer, e.run.tick(engine, kRing));
}

IOReturn start(AudioEngine *engine) noexcept {
    Engine &e = self(engine);
    uint64_t now = kpi_mach_absolute_time();
    kpi_IOAudioEngine_takeTimeStamp(engine, false, &now);
    e.run.begin(now);
    const IOReturn ret = kpi_IOTimerEventSource_setTimeoutMS(e.timer, kRing.ms_to_next_wrap(0));
    e.running = ret == kIOReturnSuccess;
    return ret;
}

IOReturn stop(AudioEngine *engine) noexcept {
    Engine &e = self(engine);
    e.running = false;
    kpi_IOTimerEventSource_cancelTimeout(e.timer);
    return kIOReturnSuccess;
}

uint32_t current_frame(AudioEngine *engine) noexcept {
    const Engine &e = self(engine);
    return e.running ? kRing.frame(e.run.ns()) : 0;
}

IOReturn format_changed(AudioEngine *, AudioStream *, const AudioFormat *, const SampleRate *) noexcept {
    return kIOReturnSuccess; // There is only one.
}
IOReturn format_changed_extended(AudioEngine *, AudioStream *, const AudioFormat *, const FormatExtension *,
                                 const SampleRate *) noexcept {
    return kIOReturnSuccess;
}
IOReturn clip(AudioEngine *, const void *, void *, uint32_t, uint32_t, const AudioFormat *, AudioStream *) noexcept {
    return kIOReturnSuccess;
}
IOReturn control_changed(OSObject *, AudioControl *, int32_t, int32_t) noexcept { return kIOReturnSuccess; }

void free_engine(AudioEngine *engine) noexcept {
    Engine &e = self(engine);
    remove_timer(engine, e.timer);
    auto *pcm = e.pcm;
    kpi_IOAudioEngine_free(engine);
    release(pcm);
}

bool init_engine(AudioEngine *engine, IOService *provider) noexcept {
    if (!kpi_IOAudioEngine_initHardware(engine, provider)) return false;
    Engine &e = self(engine);
    kpi_IOAudioEngine_setDescription(engine, kName);
    kpi_IOAudioEngine_setNumSampleFramesPerBuffer(engine, kRing.frames);
    kpi_IOAudioEngine_setSampleRate(engine, &kRate);
    e.pcm = kpi_IOBufferMemoryDescriptor_withOptions(kIODirectionInOut, kPcmBytes, kHostPageSize);
    void *pcm = e.pcm ? kpi_IOBufferMemoryDescriptor_getBytesNoCopy(e.pcm) : nullptr;
    auto *stream = pcm ? kpi_IOAudioStream_alloc(&kpi_gMetaClass_IOAudioStream) : nullptr;
    if (!stream) return false;
    mem_zero(pcm, kPcmBytes);
    bool ok = kpi_IOAudioStream_initWithAudioEngine(stream, engine, kDirectionOutput, 1, kName, nullptr);
    if (ok) {
        kpi_IOAudioStream_setSampleBuffer(stream, pcm, kPcmBytes);
        kpi_IOAudioStream_addAvailableFormat(stream, &kFormat, &kRate, &kRate, nullptr, 0);
        ok = kpi_IOAudioStream_setFormat(stream, &kFormat, false) == kIOReturnSuccess &&
             kpi_IOAudioEngine_addAudioStream(engine, stream) == kIOReturnSuccess &&
             add_controls(engine, control_changed, control_changed) &&
             add_timer(engine, tick, e.timer) == kIOReturnSuccess;
    }
    release(stream);
    return ok;
}

bool init_device(AudioDevice *device, IOService *provider) noexcept {
    if (!kpi_IOAudioDevice_initHardware(device, provider)) return false;
    kpi_IOAudioDevice_setDeviceName(device, kName);
    kpi_IOAudioDevice_setDeviceModelName(device, kName);
    // CoreAudio prefers any real output to a virtual one.
    kpi_IOAudioDevice_setDeviceTransportType(device, kVirtualTransport);
    return add_engine(g_classes, device) != nullptr;
}

bool make() noexcept {
    if (!make_classes<g_classes, Engine>("PectinDummyAudio", "PectinDummyAudioEngine")) return false;
    set_vslot(g_classes.device_vtable, kpi::kSlotAudioDeviceInitHardware, init_device);
    auto *engine = g_classes.engine_vtable;
    set_vslot(engine, kpi::kSlotFree, free_engine);
    set_vslot(engine, kpi::kSlotAudioEngineInitHardware, init_engine);
    set_vslot(engine, kpi::kSlotAudioCurrentFrame, current_frame);
    set_vslot(engine, kpi::kSlotAudioStartEngine, start);
    set_vslot(engine, kpi::kSlotAudioStopEngine, stop);
    set_vslot(engine, kpi::kSlotAudioFormat, format_changed);
    set_vslot(engine, kpi::kSlotAudioFormatExtended, format_changed_extended);
    set_vslot(engine, kpi::kSlotAudioClip, clip);
    return true;
}

} // namespace

void register_device() noexcept {
    static bool attempted = false;
    if (!bootdev::dummy_audio() || __atomic_exchange_n(&attempted, true, __ATOMIC_ACQ_REL)) return;
    const bool ok = make() && publish(g_classes, "PectinDummyAudio", nullptr);
    klog("[pectin:audio] Dummy output %s\n", ok ? "registered" : "failed");
}

} // namespace pectin::dummy_audio
