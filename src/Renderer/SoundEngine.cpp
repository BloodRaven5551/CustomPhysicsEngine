#include "Renderer/SoundEngine.h"

#include <algorithm>
#include <cmath>
#include <cstring>

// Enable stb_vorbis decoding inside miniaudio for .ogg alongside native .wav/.mp3/.flac
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wtype-limits"
#endif

#define STB_VORBIS_HEADER_ONLY
#include "../../third_party/stb_vorbis.c"

#define MINIAUDIO_IMPLEMENTATION
#define MA_NO_ENCODING
#define MA_NO_RESOURCE_MANAGER
#define MA_NO_NODE_GRAPH
#include "../../third_party/miniaudio.h"

#undef STB_VORBIS_HEADER_ONLY
#include "../../third_party/stb_vorbis.c"

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace
{
    constexpr float kTwoPi = 6.28318530717958647692f;

    float nextNoise(std::uint32_t& state)
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return (static_cast<float>(state & 0x00FFFFFFu) / 8388607.5f) - 1.0f;
    }

    void maAudioDataCallback(ma_device* pDevice, void* pOutput, const void* /*pInput*/, ma_uint32 frameCount)
    {
        auto* engine = static_cast<SoundEngine*>(pDevice->pUserData);
        auto* out = static_cast<float*>(pOutput);
        if (engine != nullptr && out != nullptr)
        {
            engine->mixFrames(out, static_cast<std::uint32_t>(frameCount));
        }
        else if (out != nullptr)
        {
            std::memset(out, 0, static_cast<std::size_t>(frameCount) * SoundEngine::kChannels * sizeof(float));
        }
    }

    std::vector<float> makeMonoToStereo(const std::vector<float>& mono)
    {
        std::vector<float> stereo(mono.size() * 2, 0.0f);
        for (std::size_t i = 0; i < mono.size(); ++i)
        {
            stereo[i * 2] = mono[i];
            stereo[i * 2 + 1] = mono[i];
        }
        return stereo;
    }
}

SoundEngine::SoundEngine()
{
    eventMinCooldown = {
        0.045f, // Impact
        0.080f, // Blast
        0.070f, // Shatter
        0.055f, // SliceSnap
        0.050f, // Thruster
        0.090f, // SteamSplash
        0.100f, // Portal
        0.060f  // Trigger
    };
    synthesizeDefaultClips();
}

SoundEngine::~SoundEngine()
{
    shutdown();
}

bool SoundEngine::init()
{
    if (initialized)
    {
        return audioDeviceActive;
    }
    initialized = true;

    ma_device_config cfg = ma_device_config_init(ma_device_type_playback);
    cfg.playback.format = ma_format_f32;
    cfg.playback.channels = kChannels;
    cfg.sampleRate = kSampleRate;
    cfg.dataCallback = maAudioDataCallback;
    cfg.pUserData = this;

    auto* device = new ma_device();
    if (ma_device_init(nullptr, &cfg, device) != MA_SUCCESS)
    {
        delete device;
        deviceHandle = nullptr;
        audioDeviceActive = false;
        return false;
    }

    if (ma_device_start(device) != MA_SUCCESS)
    {
        ma_device_uninit(device);
        delete device;
        deviceHandle = nullptr;
        audioDeviceActive = false;
        return false;
    }

    deviceHandle = device;
    audioDeviceActive = true;
    return true;
}

void SoundEngine::shutdown()
{
    if (deviceHandle != nullptr)
    {
        auto* device = static_cast<ma_device*>(deviceHandle);
        ma_device_stop(device);
        ma_device_uninit(device);
        delete device;
        deviceHandle = nullptr;
    }
    audioDeviceActive = false;
    initialized = false;
    std::lock_guard<std::mutex> lock(mixerMutex);
    for (ActiveVoice& v : voices)
    {
        v.active = false;
        v.samples = nullptr;
        v.ownedSamples.clear();
    }
}

void SoundEngine::synthesizeDefaultClips()
{
    std::lock_guard<std::mutex> lock(mixerMutex);
    for (std::size_t i = 0; i < kEventCount; ++i)
    {
        proceduralClips[i] = synthesizeEvent(static_cast<SoundEvent>(i), SoundMaterial::Default);
    }
}

SoundEngine::DecodedClip SoundEngine::synthesizeEvent(SoundEvent event, SoundMaterial material) const
{
    std::uint32_t rng = 0x517CC1B7u ^ (static_cast<std::uint32_t>(event) * 2654435761u) ^
                        (static_cast<std::uint32_t>(material) * 40503u);
    auto makeMono = [](float seconds)
    {
        const std::size_t n = static_cast<std::size_t>(std::max(1, static_cast<int>(seconds * kSampleRate)));
        return std::vector<float>(n, 0.0f);
    };

    std::vector<float> mono;
    switch (event)
    {
    case SoundEvent::Impact:
    {
        const float dur = (material == SoundMaterial::Metal) ? 0.34f
                        : (material == SoundMaterial::Glass) ? 0.24f
                        : (material == SoundMaterial::Heavy) ? 0.28f
                        : 0.16f;
        mono = makeMono(dur);
        float lp = 0.0f;
        for (std::size_t i = 0; i < mono.size(); ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(kSampleRate);
            const float n = nextNoise(rng);
            lp += (n - lp) * (material == SoundMaterial::Heavy ? 0.08f : 0.22f);
            float sample = 0.0f;
            if (material == SoundMaterial::Metal)
            {
                const float env = std::exp(-t * 10.5f);
                sample = (0.45f * std::sin(kTwoPi * 380.0f * t) +
                          0.32f * std::sin(kTwoPi * 612.0f * t) +
                          0.20f * std::sin(kTwoPi * 948.0f * t) +
                          0.18f * n * std::exp(-t * 55.0f)) * env;
            }
            else if (material == SoundMaterial::Glass)
            {
                const float env = std::exp(-t * 15.0f);
                sample = (0.35f * std::sin(kTwoPi * 1680.0f * t) +
                          0.28f * std::sin(kTwoPi * 2430.0f * t) +
                          0.20f * std::sin(kTwoPi * 3290.0f * t) +
                          0.24f * n * std::exp(-t * 65.0f)) * env;
            }
            else if (material == SoundMaterial::Heavy)
            {
                const float freq = 95.0f * std::exp(-t * 9.0f) + 36.0f;
                const float env = std::exp(-t * 11.0f);
                sample = (0.72f * std::sin(kTwoPi * freq * t) + 0.35f * lp) * env;
            }
            else
            {
                const float freq = 185.0f * std::exp(-t * 18.0f) + 64.0f;
                const float env = std::exp(-t * 22.0f);
                sample = (0.62f * std::sin(kTwoPi * freq * t) + 0.28f * lp) * env;
            }
            mono[i] = std::clamp(sample * 0.9f, -1.0f, 1.0f);
        }
        break;
    }
    case SoundEvent::Blast:
    {
        mono = makeMono(0.78f);
        float lp = 0.0f;
        float subPhase = 0.0f;
        for (std::size_t i = 0; i < mono.size(); ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(kSampleRate);
            const float n = nextNoise(rng);
            lp += (n - lp) * (0.14f * std::exp(-t * 2.5f) + 0.025f);
            const float subFreq = 110.0f * std::exp(-t * 6.5f) + 28.0f;
            subPhase += kTwoPi * subFreq / static_cast<float>(kSampleRate);
            const float punch = std::exp(-t * 32.0f) * n * 0.55f;
            const float boom = std::sin(subPhase) * std::exp(-t * 4.8f) * 0.78f;
            const float rumble = lp * std::exp(-t * 2.8f) * 0.85f;
            mono[i] = std::tanh((punch + boom + rumble) * 1.15f);
        }
        break;
    }
    case SoundEvent::Shatter:
    {
        mono = makeMono(0.42f);
        for (std::size_t i = 0; i < mono.size(); ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(kSampleRate);
            const float n = nextNoise(rng);
            float shards = 0.0f;
            // Staggered glassy crack impulses
            for (int k = 0; k < 6; ++k)
            {
                const float dt = t - static_cast<float>(k) * 0.032f;
                if (dt >= 0.0f)
                {
                    const float f = 1400.0f + static_cast<float>(k) * 430.0f;
                    shards += std::sin(kTwoPi * f * dt) * std::exp(-dt * (28.0f + k * 4.0f)) * 0.19f;
                }
            }
            const float crunch = n * std::exp(-t * 14.0f) * 0.42f;
            mono[i] = std::tanh(shards + crunch);
        }
        break;
    }
    case SoundEvent::SliceSnap:
    {
        mono = makeMono(0.24f);
        float phase = 0.0f;
        for (std::size_t i = 0; i < mono.size(); ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(kSampleRate);
            const float freq = 920.0f * std::exp(-t * 16.0f) + 190.0f;
            phase += kTwoPi * freq / static_cast<float>(kSampleRate);
            const float twang = std::sin(phase) * std::exp(-t * 14.0f) * 0.55f;
            const float whoosh = nextNoise(rng) * std::sin(std::min(t * 28.0f, 3.14159f)) * std::exp(-t * 18.0f) * 0.35f;
            mono[i] = std::clamp(twang + whoosh, -1.0f, 1.0f);
        }
        break;
    }
    case SoundEvent::Thruster:
    {
        mono = makeMono(0.45f);
        float lp = 0.0f;
        for (std::size_t i = 0; i < mono.size(); ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(kSampleRate);
            const float env = std::min(1.0f, t / 0.04f) * std::exp(-std::max(0.0f, t - 0.15f) * 6.5f);
            lp += (nextNoise(rng) - lp) * 0.12f;
            mono[i] = std::tanh((lp * 1.4f + 0.25f * std::sin(kTwoPi * 72.0f * t)) * env);
        }
        break;
    }
    case SoundEvent::SteamSplash:
    {
        mono = makeMono(0.48f);
        float lp = 0.0f;
        float prev = 0.0f;
        for (std::size_t i = 0; i < mono.size(); ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(kSampleRate);
            const float env = std::min(1.0f, t / 0.03f) * std::exp(-t * 5.2f);
            const float n = nextNoise(rng);
            lp += (n - lp) * 0.38f;
            const float hp = lp - prev;
            prev = lp;
            mono[i] = std::clamp(hp * 1.15f * env, -1.0f, 1.0f);
        }
        break;
    }
    case SoundEvent::Portal:
    {
        mono = makeMono(0.38f);
        float phase = 0.0f;
        for (std::size_t i = 0; i < mono.size(); ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(kSampleRate);
            const float freq = 340.0f + 560.0f * (1.0f - std::exp(-t * 9.0f));
            phase += kTwoPi * (freq + 45.0f * std::sin(kTwoPi * 18.0f * t)) / static_cast<float>(kSampleRate);
            const float env = std::min(1.0f, t / 0.015f) * std::exp(-t * 7.2f);
            mono[i] = std::clamp((std::sin(phase) * 0.55f + std::sin(phase * 1.5f) * 0.22f) * env, -1.0f, 1.0f);
        }
        break;
    }
    case SoundEvent::Trigger:
    default:
    {
        mono = makeMono(0.11f);
        for (std::size_t i = 0; i < mono.size(); ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(kSampleRate);
            const float env = std::min(1.0f, t / 0.006f) * std::exp(-t * 32.0f);
            mono[i] = std::clamp((0.55f * std::sin(kTwoPi * 880.0f * t) + 0.25f * std::sin(kTwoPi * 1320.0f * t)) * env, -1.0f, 1.0f);
        }
        break;
    }
    }

    DecodedClip clip;
    clip.sampleRate = kSampleRate;
    clip.samples = makeMonoToStereo(mono);
    return clip;
}

bool SoundEngine::decodeAudioFile(const std::string& path, DecodedClip& outClip, std::string* outError) const
{
    if (path.empty())
    {
        if (outError) *outError = "Empty audio path";
        return false;
    }

    ma_decoder_config decCfg = ma_decoder_config_init(ma_format_f32, kChannels, kSampleRate);
    ma_decoder decoder;
    if (ma_decoder_init_file(path.c_str(), &decCfg, &decoder) != MA_SUCCESS)
    {
        if (outError) *outError = "Unsupported or unreadable audio file";
        return false;
    }

    std::vector<float> pcm;
    constexpr ma_uint64 kChunkFrames = 4096;
    constexpr ma_uint64 kMaxFrames = static_cast<ma_uint64>(kSampleRate) * 20; // cap 20s per SFX
    std::vector<float> chunk(static_cast<std::size_t>(kChunkFrames) * kChannels);
    ma_uint64 totalFrames = 0;

    while (totalFrames < kMaxFrames)
    {
        ma_uint64 readFrames = 0;
        const ma_result res = ma_decoder_read_pcm_frames(&decoder, chunk.data(), kChunkFrames, &readFrames);
        if (readFrames > 0)
        {
            const std::size_t count = static_cast<std::size_t>(readFrames) * kChannels;
            pcm.insert(pcm.end(), chunk.begin(), chunk.begin() + static_cast<std::ptrdiff_t>(count));
            totalFrames += readFrames;
        }
        if (res != MA_SUCCESS || readFrames < kChunkFrames)
        {
            break;
        }
    }
    ma_decoder_uninit(&decoder);

    if (pcm.empty())
    {
        if (outError) *outError = "Audio file contained no samples";
        return false;
    }

    outClip.sampleRate = kSampleRate;
    outClip.samples = std::move(pcm);
    return true;
}

void SoundEngine::update(float deltaTime)
{
    if (deltaTime <= 0.0f)
    {
        return;
    }
    std::lock_guard<std::mutex> lock(mixerMutex);
    for (float& cd : eventCooldownRemaining)
    {
        cd = std::max(0.0f, cd - deltaTime);
    }
}

void SoundEngine::setEnabled(bool enabled)
{
    std::lock_guard<std::mutex> lock(mixerMutex);
    masterEnabled = enabled;
    if (!enabled)
    {
        thrusterTargetLevel = 0.0f;
        thrusterSmoothedLevel = 0.0f;
        for (ActiveVoice& v : voices)
        {
            v.active = false;
        }
    }
}

void SoundEngine::setMasterVolume(float volume)
{
    std::lock_guard<std::mutex> lock(mixerMutex);
    masterVolume = std::clamp(volume, 0.0f, 1.0f);
}

void SoundEngine::setEventMuted(SoundEvent event, bool muted)
{
    const std::size_t idx = static_cast<std::size_t>(event);
    if (idx < kEventCount)
    {
        std::lock_guard<std::mutex> lock(mixerMutex);
        eventMuted[idx] = muted;
        if (event == SoundEvent::Thruster && muted)
        {
            thrusterTargetLevel = 0.0f;
        }
    }
}

bool SoundEngine::isEventMuted(SoundEvent event) const
{
    const std::size_t idx = static_cast<std::size_t>(event);
    if (idx >= kEventCount)
    {
        return true;
    }
    std::lock_guard<std::mutex> lock(mixerMutex);
    return eventMuted[idx];
}

bool SoundEngine::loadCustomEventSound(SoundEvent event, const std::string& filePath, std::string* outError)
{
    const std::size_t idx = static_cast<std::size_t>(event);
    if (idx >= kEventCount)
    {
        if (outError) *outError = "Invalid sound slot";
        return false;
    }

    DecodedClip clip;
    if (!decodeAudioFile(filePath, clip, outError))
    {
        return false;
    }

    std::lock_guard<std::mutex> lock(mixerMutex);
    for (ActiveVoice& v : voices)
    {
        if (v.active && v.event == event)
        {
            v.active = false;
            v.samples = nullptr;
        }
    }
    customClips[idx] = std::move(clip);
    customEventPaths[idx] = filePath;
    return true;
}

void SoundEngine::resetEventSound(SoundEvent event)
{
    const std::size_t idx = static_cast<std::size_t>(event);
    if (idx >= kEventCount)
    {
        return;
    }
    std::lock_guard<std::mutex> lock(mixerMutex);
    for (ActiveVoice& v : voices)
    {
        if (v.active && v.event == event)
        {
            v.active = false;
            v.samples = nullptr;
        }
    }
    customClips[idx].samples.clear();
    customEventPaths[idx].clear();
}

const std::string& SoundEngine::getCustomEventPath(SoundEvent event) const
{
    static const std::string kEmpty;
    const std::size_t idx = static_cast<std::size_t>(event);
    return (idx < kEventCount) ? customEventPaths[idx] : kEmpty;
}

bool SoundEngine::hasCustomEventSound(SoundEvent event) const
{
    const std::size_t idx = static_cast<std::size_t>(event);
    return (idx < kEventCount) && !customClips[idx].samples.empty();
}

void SoundEngine::enqueueVoiceLocked(
    SoundEvent event,
    const std::vector<float>* sharedSamples,
    std::vector<float> transientSamples,
    const SoundPlayParams& params
)
{
    // Find free slot, or steal the oldest active voice
    std::size_t slot = 0;
    float oldestAge = -1.0f;
    for (std::size_t i = 0; i < kMaxVoices; ++i)
    {
        if (!voices[i].active)
        {
            slot = i;
            break;
        }
        if (voices[i].ageSeconds > oldestAge)
        {
            oldestAge = voices[i].ageSeconds;
            slot = i;
        }
    }

    const float pan = std::clamp(params.pan, -1.0f, 1.0f);
    const float angle = (pan + 1.0f) * 0.78539816339f; // [0 .. PI/2] equal-power pan
    ActiveVoice& v = voices[slot];
    v.active = true;
    v.event = event;
    v.samples = sharedSamples;
    v.ownedSamples = std::move(transientSamples);
    v.frameCursor = 0.0;
    v.volume = std::clamp(params.volume, 0.0f, 1.5f);
    v.pitch = std::clamp(params.pitch, 0.25f, 2.5f);
    v.gainL = std::cos(angle);
    v.gainR = std::sin(angle);
    v.ageSeconds = 0.0f;
}

void SoundEngine::play(SoundEvent event, const SoundPlayParams& params)
{
    const std::size_t idx = static_cast<std::size_t>(event);
    if (idx >= kEventCount || params.volume <= 0.01f)
    {
        return;
    }

    if (!masterEnabled || !audioDeviceActive)
    {
        return;
    }

    // Synthesize material-specific impact outside mixer lock when no custom override is active
    const bool useMaterialSynth = (event == SoundEvent::Impact &&
                                   params.material != SoundMaterial::Default &&
                                   customClips[idx].samples.empty());
    std::vector<float> transient;
    if (useMaterialSynth)
    {
        transient = synthesizeEvent(SoundEvent::Impact, params.material).samples;
    }

    std::lock_guard<std::mutex> lock(mixerMutex);
    if (!masterEnabled || eventMuted[idx])
    {
        return;
    }
    if (!params.bypassCooldown && eventCooldownRemaining[idx] > 0.0f)
    {
        return;
    }
    eventCooldownRemaining[idx] = eventMinCooldown[idx];

    if (useMaterialSynth)
    {
        enqueueVoiceLocked(event, nullptr, std::move(transient), params);
    }
    else
    {
        const DecodedClip& clip = !customClips[idx].samples.empty() ? customClips[idx] : proceduralClips[idx];
        if (!clip.samples.empty())
        {
            enqueueVoiceLocked(event, &clip.samples, {}, params);
        }
    }
}

void SoundEngine::playCustomFile(const std::string& filePath, SoundEvent fallbackEvent, const SoundPlayParams& params)
{
    if (filePath.empty())
    {
        play(fallbackEvent, params);
        return;
    }
    if (!masterEnabled || !audioDeviceActive || params.volume <= 0.01f)
    {
        return;
    }

    std::vector<float>* cachedPtr = nullptr;
    {
        std::lock_guard<std::mutex> lock(mixerMutex);
        auto it = extraClipsCache.find(filePath);
        if (it != extraClipsCache.end())
        {
            cachedPtr = &it->second.samples;
        }
    }

    if (cachedPtr == nullptr)
    {
        DecodedClip decoded;
        if (!decodeAudioFile(filePath, decoded, nullptr))
        {
            play(fallbackEvent, params);
            return;
        }
        std::lock_guard<std::mutex> lock(mixerMutex);
        auto& stored = extraClipsCache[filePath];
        stored = std::move(decoded);
        cachedPtr = &stored.samples;
    }

    const std::size_t idx = static_cast<std::size_t>(fallbackEvent);
    std::lock_guard<std::mutex> lock(mixerMutex);
    if (!masterEnabled || (idx < kEventCount && eventMuted[idx]))
    {
        return;
    }
    if (!params.bypassCooldown && idx < kEventCount && eventCooldownRemaining[idx] > 0.0f)
    {
        return;
    }
    if (idx < kEventCount)
    {
        eventCooldownRemaining[idx] = eventMinCooldown[idx];
    }
    enqueueVoiceLocked(fallbackEvent, cachedPtr, {}, params);
}

void SoundEngine::preview(SoundEvent event)
{
    SoundPlayParams p;
    p.volume = 0.85f;
    p.pitch = 1.0f;
    p.pan = 0.0f;
    p.bypassCooldown = true;
    play(event, p);
}

void SoundEngine::setThrusterLevel(float level, float pitch)
{
    std::lock_guard<std::mutex> lock(mixerMutex);
    thrusterTargetLevel = std::clamp(level, 0.0f, 1.0f);
    thrusterPitch = std::clamp(pitch, 0.35f, 1.8f);
}

void SoundEngine::stopAll()
{
    std::lock_guard<std::mutex> lock(mixerMutex);
    thrusterTargetLevel = 0.0f;
    thrusterSmoothedLevel = 0.0f;
    for (ActiveVoice& v : voices)
    {
        v.active = false;
        v.samples = nullptr;
        v.ownedSamples.clear();
    }
}

void SoundEngine::mixFrames(float* output, std::uint32_t frameCount)
{
    std::memset(output, 0, static_cast<std::size_t>(frameCount) * kChannels * sizeof(float));

    std::lock_guard<std::mutex> lock(mixerMutex);
    if (!masterEnabled || masterVolume <= 0.001f)
    {
        return;
    }

    const float dtFrame = 1.0f / static_cast<float>(kSampleRate);
    const bool thrusterOn = !eventMuted[static_cast<std::size_t>(SoundEvent::Thruster)];

    for (std::uint32_t f = 0; f < frameCount; ++f)
    {
        float sumL = 0.0f;
        float sumR = 0.0f;

        for (ActiveVoice& v : voices)
        {
            if (!v.active)
            {
                continue;
            }
            const std::vector<float>& buf = (v.samples != nullptr) ? *v.samples : v.ownedSamples;
            const std::size_t totalFrames = buf.size() / kChannels;
            const std::size_t i0 = static_cast<std::size_t>(v.frameCursor);
            if (i0 + 1 >= totalFrames)
            {
                v.active = false;
                v.samples = nullptr;
                v.ownedSamples.clear();
                continue;
            }
            const float frac = static_cast<float>(v.frameCursor - static_cast<double>(i0));
            const float sL = buf[i0 * 2] + (buf[(i0 + 1) * 2] - buf[i0 * 2]) * frac;
            const float sR = buf[i0 * 2 + 1] + (buf[(i0 + 1) * 2 + 1] - buf[i0 * 2 + 1]) * frac;
            sumL += sL * v.volume * v.gainL;
            sumR += sR * v.volume * v.gainR;
            v.frameCursor += static_cast<double>(v.pitch);
            v.ageSeconds += dtFrame;
        }

        // Continuous rocket thruster roar (smoothly faded to eliminate clicks)
        const float target = thrusterOn ? thrusterTargetLevel : 0.0f;
        thrusterSmoothedLevel += (target - thrusterSmoothedLevel) * 0.0018f;
        if (thrusterSmoothedLevel > 0.002f)
        {
            const float n = nextNoise(noiseRng);
            thrusterFilterState += (n - thrusterFilterState) * (0.045f + 0.085f * thrusterPitch);
            thrusterPhase += kTwoPi * (54.0f * thrusterPitch) * dtFrame;
            if (thrusterPhase > kTwoPi) thrusterPhase -= kTwoPi;
            const float roar = (thrusterFilterState * 0.95f + std::sin(thrusterPhase) * 0.14f) * thrusterSmoothedLevel * 0.36f;
            sumL += roar;
            sumR += roar;
        }

        // Soft limiter prevents harsh digital clipping during massive collapses/blasts
        output[f * 2] = std::tanh(sumL * masterVolume);
        output[f * 2 + 1] = std::tanh(sumR * masterVolume);
    }
}

const char* SoundEngine::getEventLabel(SoundEvent event)
{
    switch (event)
    {
    case SoundEvent::Impact: return "Impact";
    case SoundEvent::Blast: return "Blast";
    case SoundEvent::Shatter: return "Shatter";
    case SoundEvent::SliceSnap: return "Slice/Snap";
    case SoundEvent::Thruster: return "Thruster";
    case SoundEvent::SteamSplash: return "Steam/Splash";
    case SoundEvent::Portal: return "Portal";
    case SoundEvent::Trigger: return "Trigger";
    default: return "Unknown";
    }
}

const char* SoundEngine::getMaterialLabel(SoundMaterial material)
{
    switch (material)
    {
    case SoundMaterial::Metal: return "Metal";
    case SoundMaterial::Glass: return "Glass";
    case SoundMaterial::Heavy: return "Heavy";
    case SoundMaterial::Default:
    default: return "Default";
    }
}
