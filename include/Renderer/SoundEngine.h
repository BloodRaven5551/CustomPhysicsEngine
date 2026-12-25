#pragma once

#include <array>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

/**
 * @brief Built-in physics sound event slots.
 */
enum class SoundEvent : int
{
    Impact = 0,
    Blast = 1,
    Shatter = 2,
    SliceSnap = 3,
    Thruster = 4,
    SteamSplash = 5,
    Portal = 6,
    Trigger = 7,
    Count = 8
};

/**
 * @brief Impact synthesis tone preset for procedural collision SFX.
 */
enum class SoundMaterial : int
{
    Default = 0,
    Metal = 1,
    Glass = 2,
    Heavy = 3
};

struct SoundPlayParams
{
    float volume = 1.0f;    // 0..1 relative event volume
    float pitch = 1.0f;     // playback rate multiplier (0.25..2.5)
    float pan = 0.0f;       // stereo pan (-1 left .. +1 right)
    SoundMaterial material = SoundMaterial::Default;
    bool bypassCooldown = false;
};

/**
 * @brief Decoupled real-time audio engine powered by miniaudio + stb_vorbis.
 *
 * Supports:
 *   - 8 built-in procedural physics SFX synthesized in pure C++ (zero asset files)
 *   - Multi-format custom audio decoding (.wav, .mp3, .flac, .ogg)
 *   - Real-time stereo equal-power panning, pitch shifting, and soft tanh limiting
 *   - Anti-spam per-event cooldowns, voice cap, and safe headless silent fallback
 */
class SoundEngine
{
public:
    static constexpr int kSampleRate = 48000;
    static constexpr int kChannels = 2;
    static constexpr std::size_t kEventCount = static_cast<std::size_t>(SoundEvent::Count);
    static constexpr std::size_t kMaxVoices = 32;

private:
    struct DecodedClip
    {
        std::vector<float> samples; // interleaved stereo (kChannels == 2)
        int sampleRate = kSampleRate;
    };

    struct ActiveVoice
    {
        bool active = false;
        SoundEvent event = SoundEvent::Impact;
        const std::vector<float>* samples = nullptr; // owned by procedural or custom clip map
        std::vector<float> ownedSamples;             // used for transient synthesized impacts
        double frameCursor = 0.0;
        float volume = 1.0f;
        float pitch = 1.0f;
        float gainL = 1.0f;
        float gainR = 1.0f;
        float ageSeconds = 0.0f;
    };

    // Opaque pointer so miniaudio.h stays strictly confined to SoundEngine.cpp
    void* deviceHandle = nullptr;
    bool initialized = false;
    bool audioDeviceActive = false;

    bool masterEnabled = true;
    float masterVolume = 0.72f;
    std::array<bool, kEventCount> eventMuted{};
    std::array<float, kEventCount> eventCooldownRemaining{};
    std::array<float, kEventCount> eventMinCooldown{};
    std::array<std::string, kEventCount> customEventPaths{};
    std::array<DecodedClip, kEventCount> proceduralClips{};
    std::array<DecodedClip, kEventCount> customClips{};
    std::unordered_map<std::string, DecodedClip> extraClipsCache;

    // Continuous thruster rumble state (synthesized directly in audio callback)
    float thrusterTargetLevel = 0.0f;
    float thrusterSmoothedLevel = 0.0f;
    float thrusterPitch = 1.0f;
    float thrusterPhase = 0.0f;
    float thrusterFilterState = 0.0f;
    std::uint32_t noiseRng = 0x9E3779B9u;

    mutable std::mutex mixerMutex;
    std::array<ActiveVoice, kMaxVoices> voices{};

    void synthesizeDefaultClips();
    DecodedClip synthesizeEvent(SoundEvent event, SoundMaterial material) const;
    bool decodeAudioFile(const std::string& path, DecodedClip& outClip, std::string* outError = nullptr) const;
    void enqueueVoiceLocked(
        SoundEvent event,
        const std::vector<float>* sharedSamples,
        std::vector<float> transientSamples,
        const SoundPlayParams& params
    );

public:
    SoundEngine();
    ~SoundEngine();

    SoundEngine(const SoundEngine&) = delete;
    SoundEngine& operator=(const SoundEngine&) = delete;

    bool init();
    void shutdown();
    bool isDeviceActive() const { return audioDeviceActive; }

    void update(float deltaTime);

    void setEnabled(bool enabled);
    bool isEnabled() const { return masterEnabled; }

    void setMasterVolume(float volume);
    float getMasterVolume() const { return masterVolume; }

    void setEventMuted(SoundEvent event, bool muted);
    bool isEventMuted(SoundEvent event) const;

    bool loadCustomEventSound(SoundEvent event, const std::string& filePath, std::string* outError = nullptr);
    void resetEventSound(SoundEvent event);
    const std::string& getCustomEventPath(SoundEvent event) const;
    bool hasCustomEventSound(SoundEvent event) const;

    void play(SoundEvent event, const SoundPlayParams& params = {});
    void playCustomFile(const std::string& filePath, SoundEvent fallbackEvent, const SoundPlayParams& params = {});
    void preview(SoundEvent event);

    void setThrusterLevel(float level, float pitch = 1.0f);
    void stopAll();

    // Called internally by miniaudio data callback
    void mixFrames(float* output, std::uint32_t frameCount);

    static const char* getEventLabel(SoundEvent event);
    static const char* getMaterialLabel(SoundMaterial material);
};
