module;

#include "designated_init_only.h"

#include <cstdint>
#include <functional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

export module stucanvas.timeline;

export namespace stucanvas::timeline {

struct FrameRate {
    std::int64_t numerator{60};
    std::int64_t denominator{1};

    FrameRate() = default;
    FrameRate(std::int64_t n, std::int64_t d);
    [[nodiscard]] double asDouble() const noexcept;
    friend bool operator==(const FrameRate& lhs, const FrameRate& rhs) noexcept {
        return lhs.numerator == rhs.numerator && lhs.denominator == rhs.denominator;
    }
};

struct FrameTime {
    std::int64_t frame{};
    friend constexpr bool operator==(FrameTime lhs, FrameTime rhs) noexcept {
        return lhs.frame == rhs.frame;
    }
};

enum class Easing : std::uint8_t { Linear, SmoothStep, EaseIn, EaseOut, EaseInOut };

[[nodiscard]] double applyEasing(double progress, Easing easing) noexcept;

struct Clip {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Clip> designatedInitOnly{};
    std::uint64_t id{};
    FrameTime start{};
    std::int64_t duration{1};
    std::uint32_t loopCount{1};
    bool reversed{};
    Easing easing{Easing::Linear};

    void validate() const;
    [[nodiscard]] bool activeAt(FrameTime time) const noexcept;
    [[nodiscard]] double progressAt(FrameTime time) const noexcept;
};

class Timeline {
public:
    explicit Timeline(FrameRate rate = {});
    [[nodiscard]] FrameRate frameRate() const noexcept { return rate_; }
    [[nodiscard]] FrameTime currentTime() const noexcept { return current_; }
    void setFrameRate(FrameRate rate);
    void seek(FrameTime time) noexcept;
    void advance(std::int64_t frames = 1);
    void addClip(Clip clip);
    [[nodiscard]] const Clip* findClip(std::uint64_t id) const noexcept;
    [[nodiscard]] std::vector<const Clip*> activeClips(FrameTime time) const;

private:
    FrameRate rate_;
    FrameTime current_{};
    std::unordered_map<std::uint64_t, Clip> clips_;
};

// =========================================================================
// Algebraic TimeSpan (orthogonal to geometry)
// =========================================================================

struct TimeSpan {
    double seconds{0.0};
    std::int64_t frames{0};

    [[nodiscard]] std::uint64_t toDurationFrames(double fps) const noexcept;
    [[nodiscard]] std::int64_t toOffsetFrames(double fps) const noexcept;
    [[nodiscard]] constexpr double toSeconds(double fps) const noexcept {
        return seconds + (fps > 0.0 ? (static_cast<double>(frames) / fps) : 0.0);
    }
    [[nodiscard]] constexpr double toMs(double fps) const noexcept { return toSeconds(fps) * 1000.0; }

    constexpr TimeSpan operator+(const TimeSpan& o) const noexcept { return {seconds + o.seconds, frames + o.frames}; }
    constexpr TimeSpan operator-(const TimeSpan& o) const noexcept { return {seconds - o.seconds, frames - o.frames}; }
    constexpr TimeSpan operator-() const noexcept { return {-seconds, -frames}; }
    constexpr bool operator==(const TimeSpan& o) const noexcept { return seconds == o.seconds && frames == o.frames; }
};

[[nodiscard]] constexpr TimeSpan Frames(std::int64_t f) noexcept { return TimeSpan{0.0, f}; }
[[nodiscard]] constexpr TimeSpan Sec(double s) noexcept { return TimeSpan{s, 0}; }
[[nodiscard]] constexpr TimeSpan Ms(double ms) noexcept { return TimeSpan{ms / 1000.0, 0}; }
[[nodiscard]] constexpr TimeSpan Bpm(double bpm, double beats) noexcept {
    return bpm > 0.0 ? Sec((60.0 / bpm) * beats) : TimeSpan{};
}
[[nodiscard]] constexpr TimeSpan Timecode(std::uint32_t min, std::uint32_t sec,
                                          std::uint32_t frames = 0, double fps = 60.0) noexcept {
    return Sec(static_cast<double>(min) * 60.0 + static_cast<double>(sec)) +
           (fps > 0.0 ? Frames(static_cast<std::int64_t>(frames)) : TimeSpan{});
}

namespace literals {
constexpr TimeSpan operator""_f(unsigned long long f) noexcept { return TimeSpan{0.0, static_cast<std::int64_t>(f)}; }
constexpr TimeSpan operator""_s(long double s) noexcept { return TimeSpan{static_cast<double>(s), 0}; }
constexpr TimeSpan operator""_s(unsigned long long s) noexcept { return TimeSpan{static_cast<double>(s), 0}; }
constexpr TimeSpan operator""_ms(long double ms) noexcept { return TimeSpan{static_cast<double>(ms) / 1000.0, 0}; }
constexpr TimeSpan operator""_beats(long double beats) noexcept { return Bpm(120.0, static_cast<double>(beats)); }
constexpr TimeSpan operator""_beats(unsigned long long beats) noexcept { return Bpm(120.0, static_cast<double>(beats)); }
} // namespace literals

// =========================================================================
// Rating interpolation & O(1) RatingTrack (aligned with StuCanvas rating.hpp)
// =========================================================================

enum class OutOfBoundsMode : std::uint8_t { Clamp = 0, Loop, PingPong, Extrapolate };

using RatingEvaluator = std::function<double(double t, double t0, double t1, double y0, double y1)>;

struct Keyframe {
    double time{0.0};
    double value{0.0};
    RatingEvaluator evaluator{nullptr};
};

class RatingTrack {
public:
    RatingTrack() = default;
    explicit RatingTrack(OutOfBoundsMode mode);
    RatingTrack(std::initializer_list<Keyframe> keyframes, OutOfBoundsMode mode = OutOfBoundsMode::Clamp);

    void setOutOfBoundsMode(OutOfBoundsMode mode) noexcept { oobMode_ = mode; }
    [[nodiscard]] OutOfBoundsMode outOfBoundsMode() const noexcept { return oobMode_; }

    RatingTrack& addKeyframe(double time, double value, RatingEvaluator evaluator = nullptr);
    void sortAndValidate();
    [[nodiscard]] double evaluate(double t) const noexcept;
    void clear() noexcept;

    [[nodiscard]] std::size_t size() const noexcept { return keyframes_.size(); }
    [[nodiscard]] bool empty() const noexcept { return keyframes_.empty(); }
    [[nodiscard]] const std::vector<Keyframe>& keyframes() const noexcept { return keyframes_; }

private:
    void buildGridCache() const;
    [[nodiscard]] std::size_t locateSegmentO1(double t) const noexcept;

    static constexpr std::size_t kBucketCount = 256;
    std::vector<Keyframe> keyframes_;
    OutOfBoundsMode oobMode_{OutOfBoundsMode::Clamp};
    mutable std::vector<std::uint32_t> bucketMap_;
    mutable double tMin_{0.0};
    mutable double tMax_{0.0};
    mutable double invBucketWidth_{0.0};
    mutable bool gridBuilt_{false};
};

namespace rating {
[[nodiscard]] double linear(double t, double t0, double t1, double y0, double y1) noexcept;
[[nodiscard]] double smooth(double t, double t0, double t1, double y0, double y1) noexcept;
[[nodiscard]] double easeIn(double t, double t0, double t1, double y0, double y1) noexcept;
[[nodiscard]] double easeOut(double t, double t0, double t1, double y0, double y1) noexcept;
[[nodiscard]] double easeInOut(double t, double t0, double t1, double y0, double y1) noexcept;
[[nodiscard]] double bounceOut(double t, double t0, double t1, double y0, double y1) noexcept;
[[nodiscard]] double bounceIn(double t, double t0, double t1, double y0, double y1) noexcept;
[[nodiscard]] double bounceInOut(double t, double t0, double t1, double y0, double y1) noexcept;
[[nodiscard]] double elasticOut(double t, double t0, double t1, double y0, double y1) noexcept;
[[nodiscard]] RatingEvaluator cubicBezier(double p1x, double p1y, double p2x, double p2y);
[[nodiscard]] RatingEvaluator steps(std::uint32_t stepsCount);
[[nodiscard]] RatingEvaluator powerIn(double power);
[[nodiscard]] RatingEvaluator backOut(double overshoot);
[[nodiscard]] RatingEvaluator spring(double mass = 1.0, double stiffness = 100.0, double damping = 10.0);
} // namespace rating

// =========================================================================
// Stateless Track Topology Engine (aligned with StuCanvas track.hpp)
// =========================================================================

enum class AlignMode : std::uint8_t { StartToTarget, EndToTarget };

struct TrackClip {
    std::uint32_t id{};
    std::uint64_t durationFrames{1};
    std::uint64_t startFrame{};
    std::uint64_t endFrame{};

    bool hasAnchor{false};
    std::uint32_t targetClipId{};
    AlignMode alignMode{AlignMode::StartToTarget};
    double targetRatio{1.0};
    std::int64_t offsetFrames{};

    bool isReversed{false};
    std::uint32_t loopCount{1};
    RatingEvaluator evaluator{nullptr};
    std::function<void(double progress)> action{nullptr};
    std::function<void(bool isActive)> activityHook{nullptr};

    [[nodiscard]] bool isActiveAt(std::uint64_t frame) const noexcept;
    [[nodiscard]] double rawProgressAt(std::uint64_t frame) const noexcept;
    [[nodiscard]] double progressAt(std::uint64_t frame) const;
};

class Track;

class ClipHandle {
public:
    constexpr ClipHandle() = default;
    constexpr ClipHandle(Track* track, std::uint32_t id) noexcept : track_(track), id_(id) {}

    constexpr operator std::uint32_t() const noexcept { return id_; }
    [[nodiscard]] constexpr std::uint32_t id() const noexcept { return id_; }
    [[nodiscard]] constexpr bool isValid() const noexcept { return track_ != nullptr; }

    ClipHandle onUpdate(std::function<void(double progress)> func) const;
    ClipHandle onUpdateRating(RatingEvaluator eval, std::function<void(double progress)> func) const;
    ClipHandle onActivity(std::function<void(bool isActive)> func) const;
    ClipHandle reverse(bool rev = true) const;
    ClipHandle loop(std::uint32_t count) const;
    ClipHandle ease(RatingEvaluator eval) const;

    ClipHandle after(std::uint32_t targetId, std::int64_t offsetFrames = 0) const;
    ClipHandle after(std::uint32_t targetId, TimeSpan offset) const;
    ClipHandle with(std::uint32_t targetId, std::int64_t offsetFrames = 0) const;
    ClipHandle with(std::uint32_t targetId, TimeSpan offset) const;
    ClipHandle before(std::uint32_t targetId, std::int64_t offsetFrames = 0) const;
    ClipHandle before(std::uint32_t targetId, TimeSpan offset) const;
    ClipHandle linkStart(std::uint32_t targetId, double targetRatio = 1.0, std::int64_t offsetFrames = 0) const;
    ClipHandle linkStart(std::uint32_t targetId, double targetRatio, TimeSpan offset) const;
    ClipHandle linkEnd(std::uint32_t targetId, double targetRatio = 1.0, std::int64_t offsetFrames = 0) const;
    ClipHandle linkEnd(std::uint32_t targetId, double targetRatio, TimeSpan offset) const;
    ClipHandle offset(std::int64_t offsetFrames) const;
    ClipHandle offset(TimeSpan offset) const;

private:
    Track* track_{nullptr};
    std::uint32_t id_{0};
};

class Track {
public:
    explicit Track(double fps = 60.0, double bpm = 120.0);

    [[nodiscard]] double fps() const noexcept { return fps_; }
    [[nodiscard]] double bpm() const noexcept { return bpm_; }
    void setBpm(double bpm) noexcept { bpm_ = (bpm > 0.0) ? bpm : 120.0; }
    [[nodiscard]] TimeSpan beats(double count) const noexcept { return Bpm(bpm_, count); }

    ClipHandle addClip(std::uint64_t durationFrames);
    ClipHandle addClip(TimeSpan duration);
    ClipHandle append(std::uint64_t durationFrames, std::function<void(double)> action = nullptr);
    ClipHandle append(TimeSpan duration, std::function<void(double)> action = nullptr);
    ClipHandle append(std::uint64_t durationFrames, RatingEvaluator eval, std::function<void(double)> action);
    ClipHandle append(TimeSpan duration, RatingEvaluator eval, std::function<void(double)> action);
    void appendTrack(const Track& subTrack, std::int64_t offsetFrames = 0);
    void appendTrack(const Track& subTrack, TimeSpan offset);

    void resolve();
    void evaluate(std::uint64_t frameIdx) const;
    [[nodiscard]] std::span<const std::uint32_t> activeClips(std::uint64_t frameIdx) const noexcept;
    [[nodiscard]] std::uint64_t maxFrames() const noexcept { return maxFrames_; }
    [[nodiscard]] std::size_t clipCount() const noexcept { return clips_.size(); }
    [[nodiscard]] const TrackClip& clip(std::uint32_t id) const;

private:
    friend class ClipHandle;
    void setActionCallback(std::uint32_t id, std::function<void(double)> func);
    void setActivityCallback(std::uint32_t id, std::function<void(bool)> func);
    void setEvaluator(std::uint32_t id, RatingEvaluator eval);
    void setReverse(std::uint32_t id, bool rev);
    void setLoop(std::uint32_t id, std::uint32_t count);
    void setOffset(std::uint32_t id, std::int64_t offsetFrames);
    void link(std::uint32_t linkerId, std::uint32_t targetId, AlignMode mode,
              double targetRatio, std::int64_t offsetFrames = 0);

    std::vector<TrackClip> clips_;
    std::uint64_t maxFrames_{0};
    double fps_{60.0};
    double bpm_{120.0};
    std::uint32_t tailClipId_{UINT32_MAX};
    std::vector<std::uint32_t> lutOffsets_;
    std::vector<std::uint32_t> lutEntries_;
    std::vector<std::uint32_t> activityClipIds_;
};

// =========================================================================
// Deterministic DependencyGraph
// =========================================================================

using NodeId = std::uint64_t;
struct DagNode { NodeId id{}; std::vector<NodeId> dependencies; bool dirty{true}; };

class DependencyGraph {
public:
    void reserve(std::size_t nodeCount);
    void addNode(NodeId id);
    void setDependencies(NodeId id, std::vector<NodeId> dependencies);
    [[nodiscard]] std::vector<NodeId> topologicalOrder() const;
    void markDirty(NodeId id);
    void evaluateDirty(const std::function<void(NodeId)>& evaluate, std::size_t concurrency = 0,
                       std::size_t parallelThreshold = 32);
    void markClean(NodeId id);
    [[nodiscard]] std::vector<NodeId> dirtyOrder() const;
    [[nodiscard]] const DagNode& at(NodeId id) const;

private:
    void requireNode(NodeId id) const;
    std::unordered_map<NodeId, DagNode> nodes_;
    std::unordered_map<NodeId, std::vector<NodeId>> dependents_;
};

// =========================================================================
// Structured Bilingual Diagnostics & Stacktrace (cpptrace)
// =========================================================================

enum class DiagnosticLanguage : std::uint8_t { Auto, English, Chinese };

[[nodiscard]] bool isChineseLocale() noexcept;
void setDiagnosticLanguage(DiagnosticLanguage lang) noexcept;
[[nodiscard]] DiagnosticLanguage diagnosticLanguage() noexcept;

class StuCanvasError : public std::runtime_error {
public:
    StuCanvasError(std::string formattedReport,
                   std::string subsystem,
                   std::string enTitle,
                   std::string zhTitle);

    [[nodiscard]] const std::string& subsystem() const noexcept { return subsystem_; }
    [[nodiscard]] const std::string& enTitle() const noexcept { return enTitle_; }
    [[nodiscard]] const std::string& zhTitle() const noexcept { return zhTitle_; }

private:
    std::string subsystem_;
    std::string enTitle_;
    std::string zhTitle_;
};

[[nodiscard]] std::string formatTracedError(
    std::string_view subsystem,
    std::string_view enTitle,
    std::string_view zhTitle,
    std::string_view enDetail,
    std::string_view zhDetail,
    std::string_view enHint = {},
    std::string_view zhHint = {},
    std::size_t skipFrames = 1,
    DiagnosticLanguage langOverride = DiagnosticLanguage::Auto);

[[noreturn]] void throwTracedError(
    std::string_view subsystem,
    std::string_view enTitle,
    std::string_view zhTitle,
    std::string_view enDetail,
    std::string_view zhDetail,
    std::string_view enHint = {},
    std::string_view zhHint = {},
    std::size_t skipFrames = 1);

void installTerminateHandler() noexcept;

} // namespace stucanvas::timeline
