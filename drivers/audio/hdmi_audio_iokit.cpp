#include "hdmi_audio_bcm2712.hpp"
#include "hdmi_audio_format.hpp"
#include "hdmi_sink.hpp"
#include "ioaudio.hpp"
#include "uart_log.hpp"
#include "volume.hpp"
#include "whisplay_audio.hpp"
#include "rp1_pcm.hpp"

namespace pectin::hdmi_audio {
namespace {

using namespace ioaudio;

constexpr char kSpeakersKey[] = "IOAudioEngineOutputChannelLayout";
constexpr uint32_t kPcmBytes = kRingFrames * kMaxChannels * sizeof(int32_t);
constexpr uint32_t kPcmAllocation = (kPcmBytes + kHostPageSize - 1) & ~(kHostPageSize - 1);
// IOKit/IOReturn.h defines Offline as 0x2d7. Keep the existing shared
// alias out of this callback, since 0x2d9 means NotAttached.
constexpr IOReturn kPlaybackOffline = static_cast<IOReturn>(0xe00002d7u);
constexpr uint32_t kWatchdogIntervalMs = 4;
constexpr uint64_t kStallIntervalNs = 64000000;
constexpr uint32_t kThreadUninterruptible = 0;
constexpr LpcmRates kNoSinkRates{{{cta_rates::flag(48000)}}}; // 16-bit stereo

bool g_whisplay;
static_assert(kRingFrames == whisplay_audio::frames);
const char *output_name() { return g_whisplay ? "Whisplay Plus" : sink_name(); }
const char *output_model() { return g_whisplay ? "pisugar,whisplay-soundcard" : controller_compatible(); }
bool output_position(uint32_t &frame) {
    return g_whisplay ? whisplay_audio::frame(frame) : dma_frame(frame);
}
void output_frame(uint32_t frame, const int32_t *samples) {
    if (g_whisplay) whisplay_audio::write(frame, samples);
    else write_frame(frame, samples);
}

struct Engine {
    uint32_t sink; // The connection that it plays to
    AudioStream *stream;
    IOBufferMemoryDescriptor *pcm_desc;
    void *pcm;
    uint32_t running, frame;
    LpcmRates rates;
    StreamFormat format;
    uint32_t last_polled_frame;
    uint64_t last_progress, stall_interval;
    IOTimerEventSource *watchdog, *refresh;
    bool timer_armed, restart_after_fault;
    // The link goes for a moment when the video mode changes. The engine then runs on the system clock and
    // drops the samples, so apps keep playing.
    bool silent;
    SilentRun silence;
    // macOS remembers the volume of each output and sets it when the output appears.
    uint32_t volume, muted, applied_gain;
};

// The output exists while a monitor that takes sound is connected, as on a Mac. The display driver only
// reports changes. One thread acts on them, outside the locks of that driver.
struct Output {
    IOLock *lock;
    uint32_t changes, seen;
    uint32_t sink; // The connection that the output belongs to
    AudioDevice *device;
    AudioEngine *engine;
    bool leaving; // The previous engine still has the hardware.
};

constinit Classes g_classes{};
constinit Output g_output{};

Engine &self(AudioEngine *engine) noexcept { return state_of<Engine>(engine); }

// Another monitor belongs to the next engine.
bool own_link(const Engine &e) noexcept { return e.sink == connected_sink() && link_ok(); }
bool own_stream(const Engine &e) noexcept { return e.sink == connected_sink() && link_clock_unchanged(); }

bool follow_monitor(AudioEngine *engine) noexcept;

void on_sink_change(void *) noexcept {
    kpi_IOLockLock(g_output.lock);
    ++g_output.changes;
    kpi_IOLockWakeup(g_output.lock, &g_output.changes, true);
    kpi_IOLockUnlock(g_output.lock);
}

void release_timers(AudioEngine *engine) noexcept {
    Engine &e = self(engine);
    remove_timer(engine, e.refresh);
    remove_timer(engine, e.watchdog);
    e.timer_armed = false;
}

void stop_service(AudioEngine *engine, IOService *provider) noexcept {
    release_timers(engine);
    kpi_IOAudioEngine_stop(engine, provider);
    if (__atomic_exchange_n(&g_output.leaving, false, __ATOMIC_ACQ_REL)) on_sink_change(nullptr);
}

void free_engine(AudioEngine *engine) noexcept {
    release_timers(engine);
    auto *pcm = self(engine).pcm_desc;
    // Let IOAudioFamily release the IOAudioStream before discarding its PCM buffer.
    kpi_IOAudioEngine_free(engine);
    release(pcm);
}

// Samples of 20 and 24 bits fill the high bits of a 32-bit word.
constexpr AudioFormat audio_format(const StreamFormat &format) noexcept {
    const uint8_t width = format.bits == 16 ? 16 : 32;
    return {format.channels, kLinearPcm, kSignedInt, format.bits, width, 1, 1, 1, 0};
}

bool matches(const AudioFormat &format, const StreamFormat &stream) noexcept {
    const AudioFormat expected = audio_format(stream);
    return format.channels == expected.channels && format.format == expected.format &&
           format.representation == expected.representation && format.depth == expected.depth &&
           format.width == expected.width && format.alignment == expected.alignment &&
           format.byte_order == expected.byte_order && format.mixable == expected.mixable;
}

IOReturn format_changed(AudioEngine *engine, AudioStream *, const AudioFormat *format,
                        const SampleRate *rate) noexcept {
    Engine &e = self(engine);
    StreamFormat next = e.format;
    if (format) {
        next.channels = static_cast<uint8_t>(format->channels);
        next.bits = format->depth;
        if (!matches(*format, next)) return kIOReturnUnsupported;
    }
    if (rate) {
        if (rate->fraction != 0) return kIOReturnUnsupported;
        next.hz = rate->whole;
    }
    if (!supported_format(e.rates, next)) return kIOReturnUnsupported;
    if (next == e.format) return kIOReturnSuccess;
    // IOAudioFamily pauses the engine before changing its format.
    if (e.timer_armed) return kIOReturnBusy;
    e.format = next;
    return kIOReturnSuccess;
}

IOReturn format_changed_extended(AudioEngine *engine, AudioStream *stream, const AudioFormat *format,
                                 const FormatExtension *, const SampleRate *rate) noexcept {
    return format_changed(engine, stream, format, rate);
}

bool valid_buffer(const Engine &e, void *pcm, uint32_t first, uint32_t count,
                  const AudioFormat *format, AudioStream *stream) noexcept {
    return pcm == e.pcm && stream == e.stream && format && matches(*format, e.format) &&
           first < kRingFrames && count <= kRingFrames - first;
}

IOReturn clip(AudioEngine *engine, const void *mix, void *pcm, uint32_t first, uint32_t count,
              const AudioFormat *format, AudioStream *stream) noexcept {
    Engine &e = self(engine);
    if (!mix || !valid_buffer(e, pcm, first, count, format, stream)) return kIOReturnBadArgument;
    const auto *bits = static_cast<const uint8_t *>(mix);
    const uint32_t gain = __atomic_load_n(&e.muted, __ATOMIC_RELAXED) ? 0 : __atomic_load_n(&e.volume, __ATOMIC_RELAXED);
    for (uint32_t frame = first; frame < first + count; ++frame) {
        e.applied_gain = volume::approach(e.applied_gain, gain);
        int32_t samples[kMaxChannels]{};
        for (uint32_t channel = 0; channel < format->channels; ++channel) {
            const uint32_t index = frame * format->channels + channel;
            uint32_t word;
            mem_copy(&word, bits + index * sizeof(word), sizeof(word));
            const int32_t sample = volume::to_pcm(word, e.applied_gain, format->depth);
            samples[channel] = sample << (24 - format->depth);
            if (format->width == 16) static_cast<int16_t *>(pcm)[index] = static_cast<int16_t>(sample);
            else static_cast<int32_t *>(pcm)[index] = sample << (32 - format->depth);
        }
        if (!e.silent) output_frame(frame, samples);
    }
    write_barrier();
    return kIOReturnSuccess;
}

IOReturn erase(AudioEngine *engine, const void *mix, void *pcm, uint32_t first, uint32_t count,
               const AudioFormat *format, AudioStream *stream) noexcept {
    Engine &e = self(engine);
    if (!valid_buffer(e, pcm, first, count, format, stream)) return kIOReturnBadArgument;
    const IOReturn ret = kpi_IOAudioEngine_eraseOutputSamples(engine, mix, pcm, first, count, format, stream);
    if (ret != kIOReturnSuccess || e.silent) return ret;
    constexpr int32_t silence[kMaxChannels]{};
    for (uint32_t frame = first; frame < first + count; ++frame) output_frame(frame, silence);
    write_barrier();
    return kIOReturnSuccess;
}

void stop_failed_stream(AudioEngine *engine, const char *why, bool hdmi_active) noexcept {
    Engine &e = self(engine);
    __atomic_store_n(&e.running, 0, __ATOMIC_RELEASE);
    e.restart_after_fault = true;
    if (g_whisplay) whisplay_audio::report();
    else log_transport_state(hdmi_active);
    vlog("[pectin:audio] watchdog: %s, last frame=%u\n", why, e.last_polled_frame);
    // On the engine's work loop, use IOAudioFamily's stop path. It cancels
    // this timer via performAudioEngineStop, then updates state and notifies HAL.
    const IOReturn ret = kpi_IOAudioEngine_stopAudioEngine(engine);
    vlog("[pectin:audio] watchdog stopAudioEngine rc=0x%08x engine=%u\n",
         ret, kpi_IOAudioEngine_getState(engine));
}

bool select_format(AudioEngine *engine, const StreamFormat &format) noexcept {
    Engine &e = self(engine);
    e.format = format;
    const SampleRate rate{format.hz, 0};
    const AudioFormat stream = audio_format(format);
    kpi_IOAudioEngine_setSampleRate(engine, &rate);
    return kpi_IOAudioStream_setFormat(e.stream, &stream, false) == kIOReturnSuccess;
}

// Runs the engine on the clock that fits the link now, in another format if given. Pausing takes the
// clients offline, and CoreAudio starts them again after the resume. The app sees no error.
void restart_engine(AudioEngine *engine, const StreamFormat *format = nullptr) noexcept {
    const bool paused = kpi_IOAudioEngine_pauseAudioEngine(engine) == kIOReturnSuccess;
    if (format && !select_format(engine, *format)) klog("[pectin:audio] no format for the new video mode\n");
    (void)kpi_IOAudioEngine_resumeAudioEngine(engine);
    if (!paused) stop_failed_stream(engine, "HDMI link changed", own_link(self(engine)));
}

void silent_tick(AudioEngine *engine, IOTimerEventSource *timer) noexcept {
    Engine &e = self(engine);
    const silent_clock::Ring ring{e.format.hz, kRingFrames};
    const uint32_t wait_ms = e.silence.tick(engine, ring);
    if (follow_monitor(engine)) return;
    if (kpi_IOTimerEventSource_setTimeoutMS(timer, wait_ms) != kIOReturnSuccess)
        stop_failed_stream(engine, "could not rearm silent clock", false);
}

void on_dma_wrap(void *ctx, uint64_t ts) noexcept {
    auto *engine = static_cast<AudioEngine *>(ctx);
    if (!engine || __atomic_load_n(&self(engine).running, __ATOMIC_ACQUIRE) == 0) return;
    __atomic_store_n(&self(engine).last_progress, ts, __ATOMIC_RELAXED);
    kpi_IOAudioEngine_takeTimeStamp(engine, true, &ts);
}

void timer_tick(OSObject *target, IOTimerEventSource *timer) noexcept {
    auto *engine = reinterpret_cast<AudioEngine *>(target);
    Engine &e = self(engine);
    if (__atomic_load_n(&e.running, __ATOMIC_ACQUIRE) == 0) return;
    if (!g_whisplay && e.sink != connected_sink()) return; // The monitor has gone, and the output with it.
    if (e.silent) return silent_tick(engine, timer);
    if (!g_whisplay && !own_stream(e)) {
        if (!follow_monitor(engine)) restart_engine(engine);
        return;
    }
    const uint64_t now = kpi_mach_absolute_time();
    uint32_t frame = e.last_polled_frame;
    const bool advanced = output_position(frame) && frame != e.last_polled_frame;
    if (advanced) {
        __atomic_store_n(&e.last_progress, now, __ATOMIC_RELAXED);
        if (!(g_whisplay || irq_active()) && frame < e.last_polled_frame) {
            uint64_t elapsed = 0;
            kpi_nanoseconds_to_absolutetime(static_cast<uint64_t>(frame) * 1000000000ULL / e.format.hz, &elapsed);
            uint64_t timestamp = now >= elapsed ? now - elapsed : now;
            kpi_IOAudioEngine_takeTimeStamp(engine, true, &timestamp);
        }
        e.last_polled_frame = frame;
        __atomic_store_n(&e.frame, frame, __ATOMIC_RELAXED);
    }
    const uint64_t last_prog = __atomic_load_n(&e.last_progress, __ATOMIC_RELAXED);
    if (now > last_prog && now - last_prog >= e.stall_interval) {
        if (!g_whisplay && !own_link(e)) return restart_engine(engine);
        return stop_failed_stream(engine, "DMA position stalled", true);
    }
    const uint32_t interval_ms = (g_whisplay || irq_active()) ? 100u : kWatchdogIntervalMs;
    if (kpi_IOTimerEventSource_setTimeoutMS(timer, interval_ms) != kIOReturnSuccess) {
        stop_failed_stream(engine, "could not rearm watchdog", true);
    }
}

uint32_t current_frame(AudioEngine *engine) noexcept {
    const Engine &e = self(engine);
    uint32_t frame;
    if (__atomic_load_n(&e.running, __ATOMIC_ACQUIRE) != 0) {
        if (e.silent) return silent_clock::Ring{e.format.hz, kRingFrames}.frame(e.silence.ns());
        if (output_position(frame)) return frame;
    }
    return __atomic_load_n(&e.frame, __ATOMIC_RELAXED);
}

IOReturn start_client(AudioEngine *engine, AudioEngineUserClient *client) noexcept {
    const uint32_t state = kpi_IOAudioEngine_getState(engine);
    const IOReturn rc = kpi_IOAudioEngine_startClient(engine, client);
    vlog("[pectin:audio] startClient: engine=%u rc=0x%08x\n", state, rc);
    return rc;
}

IOReturn increment_active_clients(AudioEngine *engine) noexcept {
    Engine &e = self(engine);
    if (e.restart_after_fault && kpi_IOAudioEngine_getState(engine) != kEngineStopped) return kPlaybackOffline;
    IOReturn ret = kpi_IOAudioEngine_incrementActiveUserClients(engine);
    if (ret != kIOReturnSuccess || !e.restart_after_fault) return ret;
    // If any earlier clients are still online, the native increment does
    // not start a stopped engine. Restart here and roll back this client on failure.
    ret = kpi_IOAudioEngine_startAudioEngine(engine);
    if (ret != kIOReturnSuccess) (void)kpi_IOAudioEngine_decrementActiveUserClients(engine);
    return ret;
}

IOReturn start_engine(AudioEngine *engine) noexcept {
    Engine &e = self(engine);
    vlog("[pectin:audio] performAudioEngineStart: PCM=%u Hz %u ch %u bit timer=%u\n",
         e.format.hz, e.format.channels, e.format.bits, e.timer_armed ? 1u : 0u);
    if (e.timer_armed) return kIOReturnBusy;
    if (const IOReturn ret = add_timer(engine, timer_tick, e.watchdog); ret != kIOReturnSuccess) return ret;
    e.last_polled_frame = 0;
    __atomic_store_n(&e.frame, 0, __ATOMIC_RELAXED);
    mem_zero(e.pcm, kPcmBytes);
    if (g_whisplay) {
        if (!whisplay_audio::start(on_dma_wrap, engine)) return kPlaybackOffline;
    } else {
        set_wrap_callback(on_dma_wrap, engine);
        e.silent = !own_link(e) || !start(e.format);
        // The link may have gone in between. If it is still there, the start failed.
        if (e.silent && own_link(e)) {
            set_wrap_callback(nullptr, nullptr);
            return kPlaybackOffline;
        }
        if (e.silent) vlog("[pectin:audio] no HDMI link, playing silently\n");
    }
    uint64_t now = kpi_mach_absolute_time();
    kpi_IOAudioEngine_takeTimeStamp(engine, false, &now);
    e.last_progress = now;
    e.silence.begin(now);
    kpi_nanoseconds_to_absolutetime(kStallIntervalNs, &e.stall_interval);
    const uint32_t interval_ms = e.silent ? silent_clock::Ring{e.format.hz, kRingFrames}.ms_to_next_wrap(0)
                                 : (g_whisplay || irq_active()) ? 100u : kWatchdogIntervalMs;
    const IOReturn ret = kpi_IOTimerEventSource_setTimeoutMS(e.watchdog, interval_ms);
    if (ret != kIOReturnSuccess) {
        vlog("[pectin:audio] start rejected: could not arm DMA watchdog rc=0x%08x\n", ret);
        if (g_whisplay) (void)whisplay_audio::stop();
        else if (!e.silent) (void)stop();
        return ret;
    }
    e.timer_armed = true;
    e.restart_after_fault = false;
    __atomic_store_n(&e.running, 1, __ATOMIC_RELEASE);
    return kIOReturnSuccess;
}

IOReturn stop_engine(AudioEngine *engine) noexcept {
    Engine &e = self(engine);
    __atomic_store_n(&e.running, 0, __ATOMIC_RELEASE);
    if (e.timer_armed) {
        kpi_IOTimerEventSource_cancelTimeout(e.watchdog);
        e.timer_armed = false;
    }
    if (g_whisplay) return whisplay_audio::stop() ? kIOReturnSuccess : kIOReturnIOError;
    set_wrap_callback(nullptr, nullptr);
    const bool stopped = e.silent || stop_transport();
    // After an error, IOAudioFamily stops the engine again. It must not do that once the next one plays.
    return stopped || e.sink != connected_sink() ? kIOReturnSuccess : kIOReturnIOError;
}

IOReturn volume_changed(OSObject *target, AudioControl *, int32_t, int32_t level) noexcept {
    if (level < 0 || level > volume::kMaxLevel) return kIOReturnBadArgument;
    __atomic_store_n(&self(reinterpret_cast<AudioEngine *>(target)).volume, volume::gain(level), __ATOMIC_RELAXED);
    return kIOReturnSuccess;
}

IOReturn mute_changed(OSObject *target, AudioControl *, int32_t, int32_t muted) noexcept {
    __atomic_store_n(&self(reinterpret_cast<AudioEngine *>(target)).muted, muted != 0 ? 1u : 0u, __ATOMIC_RELAXED);
    return kIOReturnSuccess;
}

void add_formats(const Engine &e) noexcept {
    for (auto channels : hdmi_packets::kLpcmChannels)
        for (auto bits : hdmi_packets::kLpcmBits)
            for (const auto &rate : kPcmRates) {
                const StreamFormat format{rate.hz, channels, bits};
                if (!supported_format(e.rates, format)) continue;
                const AudioFormat available = audio_format(format);
                const SampleRate hz{rate.hz, 0};
                kpi_IOAudioStream_addAvailableFormat(e.stream, &available, &hz, &hz, nullptr, 0);
            }
}

// The speaker of each channel, as numbered in IOAudioTypes.h.
void publish_speakers(AudioEngine *engine) noexcept {
    Engine &e = self(engine);
    constexpr uint8_t labels[kMaxChannels] = {1, 2, 3, 4, 5, 6, 33, 34};
    uint32_t channels = 2;
    for (size_t c = 0; c < sizeof(hdmi_packets::kLpcmChannels); ++c)
        for (auto rates : e.rates.rates[c])
            if (rates) channels = hdmi_packets::kLpcmChannels[c];
    auto *list = kpi_OSArray_withCapacity(channels);
    if (!list) return;
    for (uint32_t channel = 0; channel < channels; ++channel) {
        auto *label = kpi_OSNumber_withNumber(labels[channel], 32);
        if (label) (void)kpi_OSArray_setObject(list, label);
        release(label);
    }
    (void)kpi_IORegistryEntry_setPropObj(engine, kSpeakersKey, reinterpret_cast<OSObject *>(list));
    release(list);
}

// Another video mode can change what fits. Runs on the engine's work loop, and does nothing without a link.
bool follow_monitor(AudioEngine *engine) noexcept {
    Engine &e = self(engine);
    LpcmRates rates;
    if (!e.stream || !own_link(e) || !offered_rates(rates)) return false;
    const bool restart = e.timer_armed && (e.silent || !own_stream(e));
    if (rates == e.rates) {
        if (restart) restart_engine(engine);
        return true;
    }
    kpi_IOAudioEngine_beginConfigurationChange(engine);
    e.rates = rates;
    kpi_IOAudioStream_clearAvailableFormats(e.stream);
    add_formats(e);
    publish_speakers(engine);
    if (!supported_format(rates, e.format)) {
        const StreamFormat format = default_format(rates);
        restart_engine(engine, &format);
    } else if (restart) {
        restart_engine(engine);
    }
    kpi_IOAudioEngine_completeConfigurationChange(engine);
    return true;
}

void refresh_output(OSObject *target, IOTimerEventSource *) noexcept {
    (void)follow_monitor(reinterpret_cast<AudioEngine *>(target));
}

bool engine_init_hardware(AudioEngine *engine, IOService *provider) noexcept {
    if (!kpi_IOAudioEngine_initHardware(engine, provider)) return false;
    Engine &e = self(engine);
    e.sink = g_output.sink;
    e.volume = e.applied_gain = volume::kUnity;
    if (g_whisplay) e.rates.rates[0][2] = cta_rates::flag(whisplay_audio::rate);
    else if (!offered_rates(e.rates)) e.rates = kNoSinkRates;
    kpi_IOAudioEngine_setDescription(engine, output_name());
    kpi_IOAudioEngine_setNumSampleFramesPerBuffer(engine, kRingFrames);
    // Give CoreAudio enough lead to stay ahead of the DMA read pointer and FIFO.
    kpi_IOAudioEngine_setSampleOffset(engine, kBlockFrames);
    e.pcm_desc = kpi_IOBufferMemoryDescriptor_withOptions(kIODirectionInOut, kPcmAllocation, kHostPageSize);
    if (!e.pcm_desc) return false;
    e.pcm = kpi_IOBufferMemoryDescriptor_getBytesNoCopy(e.pcm_desc);
    if (!e.pcm) return false;
    mem_zero(e.pcm, kPcmAllocation);
    auto *stream = kpi_IOAudioStream_alloc(&kpi_gMetaClass_IOAudioStream);
    if (!stream) return false;
    bool ok = kpi_IOAudioStream_initWithAudioEngine(stream, engine, kDirectionOutput, 1, output_name(), nullptr);
    if (ok) {
        e.stream = stream;
        kpi_IOAudioStream_setSampleBuffer(stream, e.pcm, kPcmBytes);
        add_formats(e);
        publish_speakers(engine);
        ok = select_format(engine, default_format(e.rates)) &&
             kpi_IOAudioEngine_addAudioStream(engine, stream) == kIOReturnSuccess && add_controls(engine, volume_changed, mute_changed) &&
             (g_whisplay || add_timer(engine, refresh_output, e.refresh) == kIOReturnSuccess);
    }
    if (!ok) e.stream = nullptr;
    release(stream);
    return ok;
}

// Input and output share clocks but have independent DMA positions and clients.
// Only the system input engine can unmute the ADC and start receive DMA.
namespace mic {
constexpr StreamFormat format{whisplay_audio::rate,2,24};
uint64_t *table;
uint32_t running;
void wrap(void *ctx,uint64_t timestamp) noexcept {
    if (__atomic_load_n(&running,__ATOMIC_ACQUIRE))
        kpi_IOAudioEngine_takeTimeStamp(static_cast<AudioEngine *>(ctx),true,&timestamp);
}
IOReturn start(AudioEngine *engine) noexcept {
    if (!whisplay_audio::start_input(wrap,engine)) return kPlaybackOffline;
    kpi_IOAudioEngine_takeTimeStamp(engine,false,nullptr);
    __atomic_store_n(&running,1u,__ATOMIC_RELEASE);
    return kIOReturnSuccess;
}
IOReturn stop(AudioEngine *) noexcept {
    if (!__atomic_exchange_n(&running,0u,__ATOMIC_ACQ_REL)) return kIOReturnSuccess;
    return whisplay_audio::stop_input() ? kIOReturnSuccess : kIOReturnIOError;
}
void shutdown(AudioEngine *engine,IOService *provider) noexcept {
    (void)stop(engine);
    kpi_IOAudioEngine_stop(engine,provider);
}
uint32_t position(AudioEngine *) noexcept {
    uint32_t frame=0;
    if (__atomic_load_n(&running,__ATOMIC_ACQUIRE)) (void)whisplay_audio::input_frame(frame);
    return frame;
}
IOReturn change(AudioEngine *,AudioStream *,const AudioFormat *f,const SampleRate *rate) noexcept {
    if ((f && !matches(*f,format)) || (rate && (rate->whole!=format.hz || rate->fraction)))
        return kIOReturnUnsupported;
    return kIOReturnSuccess;
}
IOReturn extended(AudioEngine *engine,AudioStream *stream,const AudioFormat *f,
                  const FormatExtension *,const SampleRate *rate) noexcept {
    return change(engine,stream,f,rate);
}
IOReturn convert(AudioEngine *,const void *src,void *dst,uint32_t first,uint32_t count,
                 const AudioFormat *f,AudioStream *) noexcept {
    if (!dst || src!=whisplay_audio::input_buffer() || !f || !matches(*f,format) ||
        first>=kRingFrames || count>kRingFrames-first) return kIOReturnBadArgument;
    const auto *samples=static_cast<const uint32_t *>(src)+first*2;
    auto *out=static_cast<uint32_t *>(dst);
    for (uint32_t i=0;i<count*2;++i) out[i]=whisplay_audio::normalized(samples[i]);
    return kIOReturnSuccess;
}
IOReturn convertVBR(AudioEngine *engine,const void *src,void *dst,uint32_t first,uint32_t &count,
                    const AudioFormat *f,AudioStream *stream) noexcept {
    return convert(engine,src,dst,first,count,f,stream);
}
bool init(AudioEngine *engine,IOService *provider) noexcept {
    if (!kpi_IOAudioEngine_initHardware(engine,provider)) return false;
    const SampleRate hz{format.hz,0};
    const auto f=audio_format(format);
    constexpr auto name="Whisplay Plus Microphone";
    kpi_IOAudioEngine_setDescription(engine,name);
    kpi_IOAudioEngine_setNumSampleFramesPerBuffer(engine,kRingFrames);
    kpi_IOAudioEngine_setSampleOffset(engine,kBlockFrames);
    kpi_IOAudioEngine_setSampleRate(engine,&hz);
    auto *stream=kpi_IOAudioStream_alloc(&kpi_gMetaClass_IOAudioStream);
    if (!stream) return false;
    constexpr uint32_t input=1;
    bool ok=kpi_IOAudioStream_initWithAudioEngine(stream,engine,input,1,name,nullptr);
    if (ok) {
        kpi_IOAudioStream_setSampleBuffer(stream,whisplay_audio::input_buffer(),whisplay_audio::bytes);
        kpi_IOAudioStream_addAvailableFormat(stream,&f,&hz,&hz,nullptr,0);
        ok=kpi_IOAudioStream_setFormat(stream,&f,false)==kIOReturnSuccess &&
           kpi_IOAudioEngine_addAudioStream(engine,stream)==kIOReturnSuccess;
    }
    release(stream);
    return ok;
}
bool make_table() {
    // clone_vtable expects the ABI header as well as the method slots.
    table=clone_vtable(kpi_vtable_IOAudioEngine,kpi::kVtableSlotsIOAudioEngine);
    if (!table) return false;
    set_engine_methods<g_classes>(table);
    set_vslot(table,kpi::kSlotStop,shutdown);
    set_vslot(table,kpi::kSlotAudioEngineInitHardware,init);
    set_vslot(table,kpi::kSlotAudioCurrentFrame,position);
    set_vslot(table,kpi::kSlotAudioStartEngine,start);
    set_vslot(table,kpi::kSlotAudioStopEngine,stop);
    set_vslot(table,kpi::kSlotAudioFormat,change);
    set_vslot(table,kpi::kSlotAudioFormatExtended,extended);
    set_vslot(table,kpi::kSlotAudioConvertInput,convert);
    set_vslot(table,kpi::kSlotAudioConvertInputVBR,convertVBR);
    return true;
}
} // namespace mic

bool device_init_hardware(AudioDevice *device, IOService *provider) noexcept {
    if (!kpi_IOAudioDevice_initHardware(device, provider)) return false;
    kpi_IOAudioDevice_setDeviceName(device, output_name());
    kpi_IOAudioDevice_setManufacturerName(device, g_whisplay ? "PiSugar" : "Broadcom");
    kpi_IOAudioDevice_setDeviceModelName(device, output_model());
    kpi_IOAudioDevice_setDeviceTransportType(device, g_whisplay ? 0x626c746e : kHdmiTransport);
    g_output.engine = add_engine(g_classes, device);
    return g_output.engine && (!g_whisplay || add_engine(g_classes, device, mic::table));
}

bool make() noexcept {
    if (!make_classes<g_classes, Engine>(g_whisplay ? "PectinWhisplayAudio" : "PectinBCM2712HDMIAudio",
                                         g_whisplay ? "PectinWhisplayAudioEngine" : "PectinBCM2712HDMIAudioEngine")) return false;
    if (g_whisplay && !mic::make_table()) return false;
    set_vslot(g_classes.device_vtable, kpi::kSlotAudioDeviceInitHardware, device_init_hardware);
    auto *engine = g_classes.engine_vtable;
    set_vslot(engine, kpi::kSlotFree, free_engine);
    set_vslot(engine, kpi::kSlotStop, stop_service);
    set_vslot(engine, kpi::kSlotAudioEngineInitHardware, engine_init_hardware);
    set_vslot(engine, kpi::kSlotAudioCurrentFrame, current_frame);
    set_vslot(engine, kpi::kSlotAudioStartEngine, start_engine);
    set_vslot(engine, kpi::kSlotAudioStartClient, start_client);
    set_vslot(engine, kpi::kSlotAudioIncrementClients, increment_active_clients);
    set_vslot(engine, kpi::kSlotAudioStopEngine, stop_engine);
    set_vslot(engine, kpi::kSlotAudioFormat, format_changed);
    set_vslot(engine, kpi::kSlotAudioFormatExtended, format_changed_extended);
    set_vslot(engine, kpi::kSlotAudioClip, clip);
    set_vslot(engine, kpi::kSlotAudioErase, erase);
    return true;
}

void follow_connection() noexcept {
    const uint32_t sink = connected_sink();
    if (g_output.device && g_output.sink != sink) {
        auto *device = g_output.device;
        g_output.device = nullptr;
        g_output.engine = nullptr;
        g_output.sink = 0;
        klog("[pectin:audio] HDMI output removed\n");
        // IOAudioFamily stops the engine and its clients. CoreAudio then moves apps to another output.
        __atomic_store_n(&g_output.leaving, true, __ATOMIC_RELEASE);
        kpi_IOService_terminate(reinterpret_cast<IOService *>(device), 0);
        release(device);
    }
    if (g_output.device) {
        (void)kpi_IOTimerEventSource_setTimeoutMS(self(g_output.engine).refresh, 1);
        return;
    }
    // The engine that leaves reports when it is done.
    if (!sink || g_output.sink == sink || __atomic_load_n(&g_output.leaving, __ATOMIC_ACQUIRE)) return;
    g_output.sink = sink;
    if (prepare()) g_output.device = publish(g_classes, "PectinBCM2712HDMIAudio", controller_compatible());
    klog("[pectin:audio] HDMI output for '%s' %s\n", output_name(), g_output.device ? "registered" : "failed");
}

void output_thread(void *) noexcept {
    for (;;) {
        kpi_IOLockLock(g_output.lock);
        while (g_output.seen == g_output.changes)
            (void)kpi_IOLockSleep(g_output.lock, &g_output.changes, kThreadUninterruptible);
        g_output.seen = g_output.changes;
        kpi_IOLockUnlock(g_output.lock);
        follow_connection();
    }
}

} // namespace

void register_device() noexcept {
    static bool attempted = false;
    if (__atomic_exchange_n(&attempted, true, __ATOMIC_ACQ_REL)) return;
    // An HDMI sink at startup takes priority. The panel codec has no monitor lifecycle.
    const bool hdmi = enabled();
    if ((!hdmi || !connected_sink()) && whisplay_audio::detected()) {
        g_whisplay = true;
        if (whisplay_audio::prepare() && make())
            g_output.device = publish(g_classes, "PectinWhisplayAudio", output_model());
        if (!g_output.device) klog("[pectin:audio] Whisplay Plus unavailable\n");
        return;
    }
    if (!hdmi) return;
    g_output.lock = kpi_IOLockAlloc();
    if (!g_output.lock || !make()) {
        klog("[pectin:audio] HDMI output unavailable\n");
        return;
    }
    set_sink_callback(on_sink_change, nullptr);
    follow_connection(); // The monitor that was there at startup
    if (!kpi_IOCreateThread(output_thread, nullptr)) klog("[pectin:audio] HDMI output stays as it is\n");
}

} // namespace pectin::hdmi_audio
