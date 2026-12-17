module;

#include "designated_init_only.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

export module stucanvas.sound;

export import stucanvas.graphics;

export namespace stucanvas::sound {

struct SoundHandle {
    std::uint32_t slot{0};
    std::uint32_t generation{0};
    std::shared_ptr<const void> owner{};

    [[nodiscard]] explicit operator bool() const noexcept { return slot != 0 && owner != nullptr; }
    friend bool operator==(const SoundHandle& a, const SoundHandle& b) noexcept {
        return a.slot == b.slot && a.generation == b.generation && a.owner == b.owner;
    }
};

struct SoundInfo {
    std::uint32_t sampleRate{0};
    std::uint32_t channels{0};
    std::uint64_t frameCount{0};
    double durationSeconds{0.0};
};

struct SoundFromMemoryDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SoundFromMemoryDesc> designatedInitOnly{};
    std::span<const std::uint8_t> encodedBytes{};
    std::string_view formatHint{};
};

struct SoundFromPcmDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SoundFromPcmDesc> designatedInitOnly{};
    std::span<const float> interleavedSamples{};
    std::uint32_t sampleRate{48000};
    std::uint32_t channels{2};
};

struct SoundPlayOptions {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SoundPlayOptions> designatedInitOnly{};
    float gain{1.0f};
    float pan{0.0f};                // [-1.0 = left, 0.0 = center, +1.0 = right]
    double playbackRate{1.0};       // f64 pitch/speed multiplier (> 0.0)
    double startOffsetSec{0.0};     // f64 seek offset into source audio
    bool loop{false};
    // Absolute seconds on the hub timeline. Omit to start at the next output sample.
    std::optional<double> atTimeSec{};
};

struct SoundHubConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SoundHubConfig> designatedInitOnly{};
    std::uint32_t outputSampleRate{48000};
    std::uint32_t outputChannels{2};
    float masterVolume{1.0f};
    bool enableSdlPlayback{true};
    double fallbackFrameStepSec{1.0 / 60.0};
};

class SoundHub {
public:
    explicit SoundHub(SoundHubConfig config = {});
    explicit SoundHub(stucanvas::graphics::GraphicsHub& graphicsHub, SoundHubConfig config = {});
    SoundHub(const SoundHub&) = delete;
    SoundHub& operator=(const SoundHub&) = delete;
    SoundHub(SoundHub&&) noexcept;
    SoundHub& operator=(SoundHub&&) noexcept;
    ~SoundHub();

    // Video encoding pulls PCM automatically. With SDL playback enabled,
    // presentation also pulls PCM; disable SDL playback for export with preview
    // so the same timeline is not advanced twice.
    void attachGraphicsHub(stucanvas::graphics::GraphicsHub& graphicsHub);
    void detachGraphicsHub();

    // Synchronous decoding into immutable, stateless SoundHandle assets.
    // Supports WAV, MP3, FLAC, OGG/Opus, AAC/M4A, MP4/MKV audio tracks, etc.
    [[nodiscard]] SoundHandle cmdCreateSound(std::string_view filePath);
    [[nodiscard]] SoundHandle cmdCreateSoundFromMemory(const SoundFromMemoryDesc& desc);
    [[nodiscard]] SoundHandle cmdCreateSoundFromPcm(const SoundFromPcmDesc& desc);

    [[nodiscard]] SoundInfo soundInfo(SoundHandle sound) const;
    void destroySound(SoundHandle sound);

    // Each synchronous call adds an independent voice. Absolute starts can be
    // scheduled in any order, but not after their first output sample was rendered.
    // The clock starts at zero and advances through silence; stopAll() does not reset it.
    void playSound(SoundHandle sound, const SoundPlayOptions& options = {});

    // Mutable immediate-mode controls
    void setMasterVolume(float volume) noexcept;
    [[nodiscard]] float masterVolume() const noexcept;
    void setSdlPlaybackEnabled(bool enabled) noexcept;
    [[nodiscard]] bool sdlPlaybackEnabled() const noexcept;
    void stopSound(SoundHandle sound);
    void stopAll();
    [[nodiscard]] std::size_t activeVoiceCount() const noexcept;

    // Immediate synchronous evaluation & advance over an f64 duration dtSec:
    // Renders interleaved Float32 PCM at outputSampleRate/outputChannels and advances active voices.
    [[nodiscard]] std::vector<float> renderStep(double dtSec);

private:
    struct Impl;
    std::shared_ptr<Impl> impl_{};
};

} // namespace stucanvas::sound
