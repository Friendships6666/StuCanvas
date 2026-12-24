module;

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <functional>
#include <iostream>
#include <limits>
#include <locale>
#include <numeric>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include <cpptrace/cpptrace.hpp>
#include <oneapi/tbb/parallel_for.h>
#include <oneapi/tbb/task_arena.h>

module stucanvas.timeline;

namespace stucanvas::timeline {

FrameRate::FrameRate(std::int64_t n, std::int64_t d) : numerator(n), denominator(d) {
    if (n <= 0 || d <= 0) throw std::invalid_argument("frame rate must be positive");
    const auto divisor = std::gcd(numerator, denominator);
    numerator /= divisor;
    denominator /= divisor;
}

double FrameRate::asDouble() const noexcept {
    return static_cast<double>(numerator) / static_cast<double>(denominator);
}

double applyEasing(double progress, Easing easing) noexcept {
    progress = std::clamp(progress, 0.0, 1.0);
    switch (easing) {
    case Easing::Linear: return progress;
    case Easing::SmoothStep: return progress * progress * (3.0 - 2.0 * progress);
    case Easing::EaseIn: return progress * progress;
    case Easing::EaseOut: return 1.0 - (1.0 - progress) * (1.0 - progress);
    case Easing::EaseInOut:
        return progress < 0.5 ? 2.0 * progress * progress
                              : 1.0 - 2.0 * (1.0 - progress) * (1.0 - progress);
    }
    return progress;
}

void Clip::validate() const {
    if (duration <= 0 || loopCount == 0)
        throw std::invalid_argument("clip duration and loop count must be positive");
    if (start.frame > std::numeric_limits<std::int64_t>::max() - duration)
        throw std::invalid_argument("clip end frame overflows");
}

bool Clip::activeAt(FrameTime time) const noexcept {
    return duration > 0 && time.frame >= start.frame &&
           static_cast<std::uint64_t>(time.frame) - static_cast<std::uint64_t>(start.frame) <
               static_cast<std::uint64_t>(duration);
}

double Clip::progressAt(FrameTime time) const noexcept {
    if (duration <= 1) return applyEasing(reversed ? 1.0 : 0.0, easing);
    const auto last = static_cast<std::uint64_t>(duration - 1);
    const auto local = time.frame <= start.frame ? std::uint64_t{0} :
        std::min(last, static_cast<std::uint64_t>(time.frame) - static_cast<std::uint64_t>(start.frame));
    double progress = static_cast<double>(local) / static_cast<double>(last);
    if (loopCount > 1 && local < last) {
        const double repeated = progress * static_cast<double>(loopCount);
        progress = repeated - std::floor(repeated);
    }
    if (reversed) progress = 1.0 - progress;
    return applyEasing(progress, easing);
}

Timeline::Timeline(FrameRate rate) : rate_(rate) {}

void Timeline::setFrameRate(FrameRate rate) { rate_ = rate; }
void Timeline::seek(FrameTime time) noexcept { current_ = time; }

void Timeline::advance(std::int64_t frames) {
    if ((frames > 0 && current_.frame > std::numeric_limits<std::int64_t>::max() - frames) ||
        (frames < 0 && current_.frame < std::numeric_limits<std::int64_t>::min() - frames)) {
        throw std::overflow_error("timeline frame overflow");
    }
    current_.frame += frames;
}

void Timeline::addClip(Clip clip) {
    clip.validate();
    if (!clips_.emplace(clip.id, std::move(clip)).second)
        throw std::invalid_argument("duplicate clip id");
}

const Clip* Timeline::findClip(std::uint64_t id) const noexcept {
    const auto it = clips_.find(id);
    return it == clips_.end() ? nullptr : &it->second;
}

std::vector<const Clip*> Timeline::activeClips(FrameTime time) const {
    std::vector<const Clip*> result;
    for (const auto& [id, clip] : clips_) {
        static_cast<void>(id);
        if (clip.activeAt(time)) result.push_back(&clip);
    }
    std::sort(result.begin(), result.end(), [](const Clip* a, const Clip* b) { return a->id < b->id; });
    return result;
}

// =========================================================================
// TimeSpan
// =========================================================================

std::uint64_t TimeSpan::toDurationFrames(double fps) const noexcept {
    const double total = static_cast<double>(frames) + seconds * fps;
    return static_cast<std::uint64_t>(std::max(1.0, std::round(total)));
}

std::int64_t TimeSpan::toOffsetFrames(double fps) const noexcept {
    return static_cast<std::int64_t>(std::round(static_cast<double>(frames) + seconds * fps));
}

// =========================================================================
// RatingTrack & rating::*
// =========================================================================

RatingTrack::RatingTrack(OutOfBoundsMode mode) : oobMode_(mode) {}

RatingTrack::RatingTrack(std::initializer_list<Keyframe> keyframes, OutOfBoundsMode mode)
    : keyframes_(keyframes), oobMode_(mode) {
    sortAndValidate();
}

void RatingTrack::buildGridCache() const {
    if (keyframes_.size() < 2) {
        gridBuilt_ = false;
        return;
    }
    tMin_ = keyframes_.front().time;
    tMax_ = keyframes_.back().time;
    const double span = tMax_ - tMin_;
    if (span < 1e-12) {
        gridBuilt_ = false;
        return;
    }
    invBucketWidth_ = static_cast<double>(kBucketCount) / span;
    bucketMap_.resize(kBucketCount + 1);
    std::size_t segIdx = 0;
    const std::size_t numSegs = keyframes_.size() - 1;
    for (std::size_t b = 0; b <= kBucketCount; ++b) {
        const double bt = tMin_ + (static_cast<double>(b) / static_cast<double>(kBucketCount)) * span;
        while (segIdx < numSegs - 1 && bt >= keyframes_[segIdx + 1].time) ++segIdx;
        bucketMap_[b] = static_cast<std::uint32_t>(segIdx);
    }
    gridBuilt_ = true;
}

std::size_t RatingTrack::locateSegmentO1(double t) const noexcept {
    if (!gridBuilt_ || keyframes_.size() < 2) return 0;
    const double bucketPos = (t - tMin_) * invBucketWidth_;
    std::size_t b = bucketPos > 0.0 ? static_cast<std::size_t>(bucketPos) : 0;
    if (b >= kBucketCount) b = kBucketCount - 1;
    std::size_t segIdx = bucketMap_[b];
    while (segIdx < keyframes_.size() - 2 && t >= keyframes_[segIdx + 1].time) ++segIdx;
    while (segIdx > 0 && t < keyframes_[segIdx].time) --segIdx;
    return segIdx;
}

RatingTrack& RatingTrack::addKeyframe(double time, double value, RatingEvaluator evaluator) {
    keyframes_.push_back(Keyframe{time, value, std::move(evaluator)});
    sortAndValidate();
    return *this;
}

void RatingTrack::sortAndValidate() {
    if (keyframes_.empty()) return;
    std::sort(keyframes_.begin(), keyframes_.end(),
              [](const Keyframe& a, const Keyframe& b) { return a.time < b.time; });
    buildGridCache();
}

double RatingTrack::evaluate(double t) const noexcept {
    if (keyframes_.empty()) return 0.0;
    if (keyframes_.size() == 1) return keyframes_.front().value;
    const double t0 = keyframes_.front().time;
    const double tLast = keyframes_.back().time;
    const double span = tLast - t0;

    if (t < t0 || t > tLast) {
        switch (oobMode_) {
        case OutOfBoundsMode::Clamp:
            return (t < t0) ? keyframes_.front().value : keyframes_.back().value;
        case OutOfBoundsMode::Loop: {
            if (span < 1e-12) return keyframes_.front().value;
            double rem = std::fmod(t - t0, span);
            if (rem < 0.0) rem += span;
            t = t0 + rem;
            break;
        }
        case OutOfBoundsMode::PingPong: {
            if (span < 1e-12) return keyframes_.front().value;
            const double count = std::floor((t - t0) / span);
            double rem = std::fmod(t - t0, span);
            if (rem < 0.0) rem += span;
            const bool isOdd = (static_cast<std::int64_t>(std::abs(count)) % 2 != 0);
            t = isOdd ? (tLast - rem) : (t0 + rem);
            break;
        }
        case OutOfBoundsMode::Extrapolate: {
            if (t < t0) {
                const auto& k0 = keyframes_[0];
                const auto& k1 = keyframes_[1];
                const double y0 = k0.value;
                const double y1 = k1.value;
                const double v1 = k0.evaluator ? k0.evaluator(k0.time + 1e-5, k0.time, k1.time, y0, y1)
                                               : (y0 + 1e-5 * (y1 - y0) / (k1.time - k0.time));
                return y0 + ((v1 - y0) / 1e-5) * (t - t0);
            } else {
                const std::size_t lastSeg = keyframes_.size() - 2;
                const auto& k0 = keyframes_[lastSeg];
                const auto& k1 = keyframes_[lastSeg + 1];
                const double y0 = k0.value;
                const double y1 = k1.value;
                const double vPrev = k0.evaluator ? k0.evaluator(k1.time - 1e-5, k0.time, k1.time, y0, y1)
                                                  : (y1 - 1e-5 * (y1 - y0) / (k1.time - k0.time));
                return y1 + ((y1 - vPrev) / 1e-5) * (t - tLast);
            }
        }
        }
    }

    const std::size_t segIdx = locateSegmentO1(t);
    const auto& k0 = keyframes_[segIdx];
    const auto& k1 = keyframes_[segIdx + 1];
    if (!k0.evaluator) return rating::linear(t, k0.time, k1.time, k0.value, k1.value);
    return k0.evaluator(t, k0.time, k1.time, k0.value, k1.value);
}

void RatingTrack::clear() noexcept {
    keyframes_.clear();
    bucketMap_.clear();
    gridBuilt_ = false;
}

namespace rating {

static double normalizedTau(double t, double t0, double t1) noexcept {
    const double dt = t1 - t0;
    if (std::abs(dt) < 1e-12) return 0.0;
    return std::clamp((t - t0) / dt, 0.0, 1.0);
}

double linear(double t, double t0, double t1, double y0, double y1) noexcept {
    if (std::abs(t1 - t0) < 1e-12) return y0;
    return y0 + normalizedTau(t, t0, t1) * (y1 - y0);
}

double smooth(double t, double t0, double t1, double y0, double y1) noexcept {
    if (std::abs(t1 - t0) < 1e-12) return y0;
    const double tau = normalizedTau(t, t0, t1);
    return y0 + (tau * tau * (3.0 - 2.0 * tau)) * (y1 - y0);
}

double easeIn(double t, double t0, double t1, double y0, double y1) noexcept {
    if (std::abs(t1 - t0) < 1e-12) return y0;
    const double tau = normalizedTau(t, t0, t1);
    return y0 + (tau * tau) * (y1 - y0);
}

double easeOut(double t, double t0, double t1, double y0, double y1) noexcept {
    if (std::abs(t1 - t0) < 1e-12) return y0;
    const double tau = normalizedTau(t, t0, t1);
    return y0 + (1.0 - (1.0 - tau) * (1.0 - tau)) * (y1 - y0);
}

double easeInOut(double t, double t0, double t1, double y0, double y1) noexcept {
    if (std::abs(t1 - t0) < 1e-12) return y0;
    const double tau = normalizedTau(t, t0, t1);
    const double alpha = (tau < 0.5) ? (2.0 * tau * tau) : (1.0 - std::pow(-2.0 * tau + 2.0, 2.0) / 2.0);
    return y0 + alpha * (y1 - y0);
}

double bounceOut(double t, double t0, double t1, double y0, double y1) noexcept {
    if (std::abs(t1 - t0) < 1e-12) return y0;
    double tau = normalizedTau(t, t0, t1);
    constexpr double n1 = 7.5625;
    constexpr double d1 = 2.75;
    double alpha = 0.0;
    if (tau < 1.0 / d1) {
        alpha = n1 * tau * tau;
    } else if (tau < 2.0 / d1) {
        tau -= 1.5 / d1;
        alpha = n1 * tau * tau + 0.75;
    } else if (tau < 2.5 / d1) {
        tau -= 2.25 / d1;
        alpha = n1 * tau * tau + 0.9375;
    } else {
        tau -= 2.625 / d1;
        alpha = n1 * tau * tau + 0.984375;
    }
    return y0 + alpha * (y1 - y0);
}

double bounceIn(double t, double t0, double t1, double y0, double y1) noexcept {
    if (std::abs(t1 - t0) < 1e-12) return y0;
    return y0 + (1.0 - bounceOut(t1 - (t - t0), t0, t1, 0.0, 1.0)) * (y1 - y0);
}

double bounceInOut(double t, double t0, double t1, double y0, double y1) noexcept {
    const double dt = t1 - t0;
    if (std::abs(dt) < 1e-12) return y0;
    const double tau = normalizedTau(t, t0, t1);
    const double alpha = (tau < 0.5)
        ? (1.0 - bounceOut(t1 - (2.0 * tau * dt), t0, t1, 0.0, 1.0)) * 0.5
        : (1.0 + bounceOut(t0 + ((2.0 * tau - 1.0) * dt), t0, t1, 0.0, 1.0)) * 0.5;
    return y0 + alpha * (y1 - y0);
}

double elasticOut(double t, double t0, double t1, double y0, double y1) noexcept {
    if (std::abs(t1 - t0) < 1e-12) return y0;
    const double tau = normalizedTau(t, t0, t1);
    if (tau == 0.0) return y0;
    if (tau == 1.0) return y1;
    constexpr double c4 = (2.0 * 3.14159265358979323846) / 3.0;
    const double alpha = std::pow(2.0, -10.0 * tau) * std::sin((tau * 10.0 - 0.75) * c4) + 1.0;
    return y0 + alpha * (y1 - y0);
}

RatingEvaluator cubicBezier(double p1x, double p1y, double p2x, double p2y) {
    return [p1x, p1y, p2x, p2y](double t, double t0, double t1, double y0, double y1) -> double {
        if (std::abs(t1 - t0) < 1e-12) return y0;
        const double tau = normalizedTau(t, t0, t1);
        double u = tau;
        for (int i = 0; i < 8; ++i) {
            const double oneMinusU = 1.0 - u;
            const double x = 3.0 * oneMinusU * oneMinusU * u * p1x + 3.0 * oneMinusU * u * u * p2x + u * u * u;
            const double dx = 3.0 * oneMinusU * oneMinusU * p1x + 6.0 * oneMinusU * u * (p2x - p1x) +
                              3.0 * u * u * (1.0 - p2x);
            if (std::abs(dx) < 1e-7) break;
            u = std::clamp(u - (x - tau) / dx, 0.0, 1.0);
        }
        const double oneMinusU = 1.0 - u;
        const double alpha = 3.0 * oneMinusU * oneMinusU * u * p1y + 3.0 * oneMinusU * u * u * p2y + u * u * u;
        return y0 + alpha * (y1 - y0);
    };
}

RatingEvaluator steps(std::uint32_t stepsCount) {
    return [stepsCount](double t, double t0, double t1, double y0, double y1) -> double {
        if (std::abs(t1 - t0) < 1e-12 || stepsCount == 0) return y0;
        const double tau = normalizedTau(t, t0, t1);
        const double alpha = std::floor(tau * static_cast<double>(stepsCount)) / static_cast<double>(stepsCount);
        return y0 + alpha * (y1 - y0);
    };
}

RatingEvaluator powerIn(double power) {
    return [power](double t, double t0, double t1, double y0, double y1) -> double {
        if (std::abs(t1 - t0) < 1e-12) return y0;
        return y0 + std::pow(normalizedTau(t, t0, t1), power) * (y1 - y0);
    };
}

RatingEvaluator backOut(double overshoot) {
    return [overshoot](double t, double t0, double t1, double y0, double y1) -> double {
        if (std::abs(t1 - t0) < 1e-12) return y0;
        const double tau = normalizedTau(t, t0, t1) - 1.0;
        const double c3 = overshoot + 1.0;
        const double alpha = 1.0 + c3 * tau * tau * tau + overshoot * tau * tau;
        return y0 + alpha * (y1 - y0);
    };
}

RatingEvaluator spring(double mass, double stiffness, double damping) {
    return [mass, stiffness, damping](double t, double t0, double t1, double y0, double y1) -> double {
        if (std::abs(t1 - t0) < 1e-12) return y0;
        const double tau = normalizedTau(t, t0, t1);
        const double w0 = std::sqrt(stiffness / mass);
        const double zeta = damping / (2.0 * std::sqrt(mass * stiffness));
        double alpha = 0.0;
        if (zeta < 1.0) {
            const double wd = w0 * std::sqrt(1.0 - zeta * zeta);
            alpha = 1.0 - std::exp(-zeta * w0 * tau) *
                              (std::cos(wd * tau) + (zeta * w0 / wd) * std::sin(wd * tau));
        } else {
            alpha = 1.0 - (1.0 + w0 * tau) * std::exp(-w0 * tau);
        }
        return y0 + alpha * (y1 - y0);
    };
}

} // namespace rating

// =========================================================================
// Track & ClipHandle
// =========================================================================

bool TrackClip::isActiveAt(std::uint64_t frame) const noexcept {
    return frame >= startFrame && frame <= endFrame;
}

double TrackClip::rawProgressAt(std::uint64_t frame) const noexcept {
    if (frame <= startFrame) return 0.0;
    if (frame >= endFrame) return 1.0;
    if (durationFrames <= 1) return 1.0;
    return static_cast<double>(frame - startFrame) / static_cast<double>(durationFrames - 1);
}

double TrackClip::progressAt(std::uint64_t frame) const {
    double p = rawProgressAt(frame);
    if (loopCount > 1) {
        if (p >= 1.0) {
            p = 1.0;
        } else {
            const double scaled = p * static_cast<double>(loopCount);
            p = scaled - std::floor(scaled);
        }
    }
    if (isReversed) p = 1.0 - p;
    if (evaluator) p = evaluator(p, 0.0, 1.0, 0.0, 1.0);
    return p;
}

ClipHandle ClipHandle::onUpdate(std::function<void(double progress)> func) const {
    if (track_) track_->setActionCallback(id_, std::move(func));
    return *this;
}

ClipHandle ClipHandle::onUpdateRating(RatingEvaluator eval, std::function<void(double progress)> func) const {
    if (track_) {
        track_->setEvaluator(id_, std::move(eval));
        track_->setActionCallback(id_, std::move(func));
    }
    return *this;
}

ClipHandle ClipHandle::onActivity(std::function<void(bool isActive)> func) const {
    if (track_) track_->setActivityCallback(id_, std::move(func));
    return *this;
}

ClipHandle ClipHandle::reverse(bool rev) const {
    if (track_) track_->setReverse(id_, rev);
    return *this;
}

ClipHandle ClipHandle::loop(std::uint32_t count) const {
    if (track_) track_->setLoop(id_, count);
    return *this;
}

ClipHandle ClipHandle::ease(RatingEvaluator eval) const {
    if (track_) track_->setEvaluator(id_, std::move(eval));
    return *this;
}

ClipHandle ClipHandle::after(std::uint32_t targetId, std::int64_t offsetFrames) const {
    return linkStart(targetId, 1.0, offsetFrames);
}

ClipHandle ClipHandle::after(std::uint32_t targetId, TimeSpan offsetVal) const {
    return linkStart(targetId, 1.0, offsetVal);
}

ClipHandle ClipHandle::with(std::uint32_t targetId, std::int64_t offsetFrames) const {
    return linkStart(targetId, 0.0, offsetFrames);
}

ClipHandle ClipHandle::with(std::uint32_t targetId, TimeSpan offsetVal) const {
    return linkStart(targetId, 0.0, offsetVal);
}

ClipHandle ClipHandle::before(std::uint32_t targetId, std::int64_t offsetFrames) const {
    return linkEnd(targetId, 0.0, offsetFrames);
}

ClipHandle ClipHandle::before(std::uint32_t targetId, TimeSpan offsetVal) const {
    return linkEnd(targetId, 0.0, offsetVal);
}

ClipHandle ClipHandle::linkStart(std::uint32_t targetId, double targetRatio, std::int64_t offsetFrames) const {
    if (track_) track_->link(id_, targetId, AlignMode::StartToTarget, targetRatio, offsetFrames);
    return *this;
}

ClipHandle ClipHandle::linkStart(std::uint32_t targetId, double targetRatio, TimeSpan offsetVal) const {
    if (track_) track_->link(id_, targetId, AlignMode::StartToTarget, targetRatio, offsetVal.toOffsetFrames(track_->fps()));
    return *this;
}

ClipHandle ClipHandle::linkEnd(std::uint32_t targetId, double targetRatio, std::int64_t offsetFrames) const {
    if (track_) track_->link(id_, targetId, AlignMode::EndToTarget, targetRatio, offsetFrames);
    return *this;
}

ClipHandle ClipHandle::linkEnd(std::uint32_t targetId, double targetRatio, TimeSpan offsetVal) const {
    if (track_) track_->link(id_, targetId, AlignMode::EndToTarget, targetRatio, offsetVal.toOffsetFrames(track_->fps()));
    return *this;
}

ClipHandle ClipHandle::offset(std::int64_t offsetFrames) const {
    if (track_) track_->setOffset(id_, offsetFrames);
    return *this;
}

ClipHandle ClipHandle::offset(TimeSpan offsetVal) const {
    if (track_) track_->setOffset(id_, offsetVal.toOffsetFrames(track_->fps()));
    return *this;
}

Track::Track(double fps, double bpm)
    : fps_((std::isfinite(fps) && fps > 0.0) ? fps : 60.0),
      bpm_((std::isfinite(bpm) && bpm > 0.0) ? bpm : 120.0) {}

ClipHandle Track::addClip(std::uint64_t durationFrames) {
    const auto newId = static_cast<std::uint32_t>(clips_.size());
    TrackClip clip;
    clip.id = newId;
    clip.durationFrames = std::max<std::uint64_t>(1, durationFrames);
    clips_.push_back(std::move(clip));
    return ClipHandle{this, newId};
}

ClipHandle Track::addClip(TimeSpan duration) {
    return addClip(duration.toDurationFrames(fps_));
}

ClipHandle Track::append(std::uint64_t durationFrames, std::function<void(double)> action) {
    auto clip = addClip(durationFrames);
    if (tailClipId_ != UINT32_MAX) clip.after(tailClipId_);
    if (action) clip.onUpdate(std::move(action));
    tailClipId_ = clip.id();
    return clip;
}

ClipHandle Track::append(TimeSpan duration, std::function<void(double)> action) {
    return append(duration.toDurationFrames(fps_), std::move(action));
}

ClipHandle Track::append(std::uint64_t durationFrames, RatingEvaluator eval, std::function<void(double)> action) {
    auto clip = append(durationFrames);
    clip.onUpdateRating(std::move(eval), std::move(action));
    return clip;
}

ClipHandle Track::append(TimeSpan duration, RatingEvaluator eval, std::function<void(double)> action) {
    return append(duration.toDurationFrames(fps_), std::move(eval), std::move(action));
}

void Track::appendTrack(const Track& subTrack, std::int64_t offsetFrames) {
    if (subTrack.clips_.empty()) return;
    if (subTrack.clips_.size() > UINT32_MAX - clips_.size()) {
        throw std::length_error("Track::appendTrack: too many clips");
    }
    const auto baseIdOffset = static_cast<std::uint32_t>(clips_.size());
    const std::uint32_t previousTail = tailClipId_;
    const auto clipCount = subTrack.clips_.size();
    clips_.reserve(clips_.size() + clipCount);
    for (std::size_t i = 0; i < clipCount; ++i) {
        TrackClip newClip = subTrack.clips_[i];
        newClip.id += baseIdOffset;
        if (newClip.hasAnchor) {
            newClip.targetClipId += baseIdOffset;
        } else if (previousTail != UINT32_MAX) {
            newClip.hasAnchor = true;
            newClip.targetClipId = previousTail;
            newClip.alignMode = AlignMode::StartToTarget;
            newClip.targetRatio = 1.0;
            newClip.offsetFrames += offsetFrames;
        }
        clips_.push_back(std::move(newClip));
    }
    tailClipId_ = static_cast<std::uint32_t>(clips_.size() - 1);
}

void Track::appendTrack(const Track& subTrack, TimeSpan offsetVal) {
    appendTrack(subTrack, offsetVal.toOffsetFrames(fps_));
}

void Track::setActionCallback(std::uint32_t id, std::function<void(double)> func) {
    if (id < clips_.size()) clips_[id].action = std::move(func);
}

void Track::setActivityCallback(std::uint32_t id, std::function<void(bool)> func) {
    if (id < clips_.size()) clips_[id].activityHook = std::move(func);
}

void Track::setEvaluator(std::uint32_t id, RatingEvaluator eval) {
    if (id < clips_.size()) clips_[id].evaluator = std::move(eval);
}

void Track::setReverse(std::uint32_t id, bool rev) {
    if (id < clips_.size()) clips_[id].isReversed = rev;
}

void Track::setLoop(std::uint32_t id, std::uint32_t count) {
    if (id < clips_.size()) clips_[id].loopCount = std::max(1u, count);
}

void Track::setOffset(std::uint32_t id, std::int64_t offsetFrames) {
    if (id < clips_.size()) clips_[id].offsetFrames = offsetFrames;
}

void Track::link(std::uint32_t linkerId, std::uint32_t targetId, AlignMode mode,
                 double targetRatio, std::int64_t offsetFrames) {
    if (linkerId < clips_.size() && targetId < clips_.size() && linkerId != targetId) {
        auto& linker = clips_[linkerId];
        linker.hasAnchor = true;
        linker.targetClipId = targetId;
        linker.alignMode = mode;
        linker.targetRatio = std::clamp(targetRatio, 0.0, 1.0);
        linker.offsetFrames = offsetFrames;
    }
}

void Track::resolve() {
    const std::size_t n = clips_.size();
    if (n == 0) {
        maxFrames_ = 0;
        lutOffsets_.clear();
        lutEntries_.clear();
        activityClipIds_.clear();
        return;
    }
    std::vector<std::uint32_t> inDegree(n, 0);
    std::vector<std::vector<std::uint32_t>> adj(n);
    for (std::size_t i = 0; i < n; ++i) {
        if (clips_[i].hasAnchor && clips_[i].targetClipId < n) {
            adj[clips_[i].targetClipId].push_back(static_cast<std::uint32_t>(i));
            ++inDegree[i];
        }
    }
    std::vector<std::uint32_t> topoOrder;
    topoOrder.reserve(n);
    for (std::size_t i = 0; i < n; ++i)
        if (inDegree[i] == 0) topoOrder.push_back(static_cast<std::uint32_t>(i));
    std::size_t head = 0;
    while (head < topoOrder.size()) {
        const std::uint32_t u = topoOrder[head++];
        for (const std::uint32_t v : adj[u])
            if (--inDegree[v] == 0) topoOrder.push_back(v);
    }
    if (topoOrder.size() != n)
        throw std::runtime_error("Track::resolve detected cycle between clips");

    std::vector<std::uint64_t> newStarts(n, 0);
    std::vector<std::uint64_t> newEnds(n, 0);
    std::uint64_t newMaxFrames = 0;
    for (const std::uint32_t idx : topoOrder) {
        const auto& clip = clips_[idx];
        std::uint64_t startF = 0;
        if (!clip.hasAnchor) {
            startF = (clip.offsetFrames > 0) ? static_cast<std::uint64_t>(clip.offsetFrames) : 0;
        } else {
            const auto& parent = clips_[clip.targetClipId];
            const std::uint64_t pStart = newStarts[clip.targetClipId];
            std::uint64_t anchorFrame = 0;
            if (clip.targetRatio >= 1.0) {
                anchorFrame = pStart + parent.durationFrames;
            } else if (clip.targetRatio <= 0.0) {
                anchorFrame = pStart;
            } else {
                const std::uint64_t span = (parent.durationFrames > 1) ? (parent.durationFrames - 1) : 0;
                anchorFrame = pStart + static_cast<std::uint64_t>(std::round(static_cast<double>(span) * clip.targetRatio));
            }
            if (clip.alignMode == AlignMode::StartToTarget) {
                const std::int64_t st = static_cast<std::int64_t>(anchorFrame) + clip.offsetFrames;
                startF = (st > 0) ? static_cast<std::uint64_t>(st) : 0;
            } else {
                const std::int64_t targetEnd = static_cast<std::int64_t>(anchorFrame) + clip.offsetFrames;
                startF = (targetEnd >= static_cast<std::int64_t>(clip.durationFrames))
                    ? static_cast<std::uint64_t>(targetEnd) - clip.durationFrames
                    : 0;
            }
        }
        const std::uint64_t endF = startF + clip.durationFrames - 1;
        newStarts[idx] = startF;
        newEnds[idx] = endF;
        newMaxFrames = std::max(newMaxFrames, endF + 1);
    }

    std::vector<std::vector<std::uint32_t>> tempBuckets(newMaxFrames);
    std::size_t totalEntries = 0;
    for (const std::uint32_t idx : topoOrder) {
        for (std::uint64_t f = newStarts[idx]; f <= newEnds[idx]; ++f) {
            tempBuckets[f].push_back(idx);
            ++totalEntries;
        }
    }
    std::vector<std::uint32_t> newLutOffsets(newMaxFrames + 1, 0);
    std::vector<std::uint32_t> newLutEntries(totalEntries, 0);
    std::uint32_t curOffset = 0;
    for (std::uint64_t f = 0; f < newMaxFrames; ++f) {
        newLutOffsets[f] = curOffset;
        for (const std::uint32_t clipId : tempBuckets[f]) newLutEntries[curOffset++] = clipId;
    }
    newLutOffsets[newMaxFrames] = curOffset;

    std::vector<std::uint32_t> newActivityClipIds;
    for (std::size_t i = 0; i < n; ++i)
        if (clips_[i].activityHook) newActivityClipIds.push_back(static_cast<std::uint32_t>(i));

    // Commit atomically (all allocations already succeeded).
    for (std::size_t i = 0; i < n; ++i) {
        clips_[i].startFrame = newStarts[i];
        clips_[i].endFrame = newEnds[i];
    }
    maxFrames_ = newMaxFrames;
    lutOffsets_ = std::move(newLutOffsets);
    lutEntries_ = std::move(newLutEntries);
    activityClipIds_ = std::move(newActivityClipIds);
}

void Track::evaluate(std::uint64_t frameIdx) const {
    if (frameIdx >= maxFrames_ || lutOffsets_.empty()) return;
    for (const std::uint32_t clipId : activityClipIds_) {
        const auto& clip = clips_[clipId];
        clip.activityHook(clip.isActiveAt(frameIdx));
    }
    const std::uint32_t startOffset = lutOffsets_[frameIdx];
    const std::uint32_t endOffset = lutOffsets_[frameIdx + 1];
    for (std::uint32_t off = startOffset; off < endOffset; ++off) {
        const auto& clip = clips_[lutEntries_[off]];
        if (!clip.action) continue;
        clip.action(clip.progressAt(frameIdx));
    }
}

std::span<const std::uint32_t> Track::activeClips(std::uint64_t frameIdx) const noexcept {
    if (frameIdx >= maxFrames_ || lutOffsets_.empty()) return {};
    const std::uint32_t startOffset = lutOffsets_[frameIdx];
    const std::uint32_t endOffset = lutOffsets_[frameIdx + 1];
    return std::span<const std::uint32_t>(&lutEntries_[startOffset], endOffset - startOffset);
}

const TrackClip& Track::clip(std::uint32_t id) const { return clips_.at(id); }

// =========================================================================
// DependencyGraph
// =========================================================================

void DependencyGraph::reserve(std::size_t nodeCount) {
    nodes_.reserve(nodeCount);
    dependents_.reserve(nodeCount);
}

void DependencyGraph::addNode(NodeId id) {
    if (id == 0 || !nodes_.emplace(id, DagNode{id, {}, true}).second)
        throw std::invalid_argument("node id must be nonzero and unique");
    dependents_.try_emplace(id);
}

void DependencyGraph::setDependencies(NodeId id, std::vector<NodeId> dependencies) {
    requireNode(id);
    std::unordered_set<NodeId> unique;
    for (const auto dependency : dependencies) {
        requireNode(dependency);
        if (dependency == id || !unique.insert(dependency).second)
            throw std::invalid_argument("self or duplicate dependency");
    }
    for (const auto dependency : nodes_.at(id).dependencies) {
        auto& children = dependents_.at(dependency);
        children.erase(std::remove(children.begin(), children.end(), id), children.end());
    }
    nodes_.at(id).dependencies = std::move(dependencies);
    for (const auto dependency : nodes_.at(id).dependencies) dependents_.at(dependency).push_back(id);
    markDirty(id);
}

std::vector<NodeId> DependencyGraph::topologicalOrder() const {
    std::unordered_map<NodeId, std::size_t> indegree;
    for (const auto& [id, current] : nodes_) indegree.emplace(id, current.dependencies.size());
    std::priority_queue<NodeId, std::vector<NodeId>, std::greater<>> ready;
    for (const auto& [id, degree] : indegree) if (degree == 0) ready.push(id);
    std::vector<NodeId> order;
    order.reserve(nodes_.size());
    while (!ready.empty()) {
        const auto current = ready.top(); ready.pop(); order.push_back(current);
        for (const auto child : dependents_.at(current)) if (--indegree.at(child) == 0) ready.push(child);
    }
    if (order.size() != nodes_.size()) throw std::logic_error("dependency graph contains a cycle");
    return order;
}

void DependencyGraph::markDirty(NodeId id) {
    requireNode(id);
    std::vector<NodeId> stack{id};
    std::unordered_set<NodeId> visited;
    while (!stack.empty()) {
        const auto current = stack.back(); stack.pop_back();
        if (!visited.insert(current).second) continue;
        nodes_.at(current).dirty = true;
        for (const auto child : dependents_.at(current)) stack.push_back(child);
    }
}

void DependencyGraph::evaluateDirty(const std::function<void(NodeId)>& evaluate, std::size_t concurrency,
                                    std::size_t parallelThreshold) {
    std::unordered_map<NodeId, std::size_t> indegree;
    for (const auto& [id, current] : nodes_) indegree.emplace(id, current.dependencies.size());
    std::priority_queue<NodeId, std::vector<NodeId>, std::greater<>> ready;
    for (const auto& [id, degree] : indegree) if (degree == 0) ready.push(id);
    oneapi::tbb::task_arena arena(static_cast<int>(concurrency));
    std::size_t visited = 0;
    while (!ready.empty()) {
        std::vector<NodeId> batch;
        while (!ready.empty()) { batch.push_back(ready.top()); ready.pop(); }
        const auto run = [&](std::size_t index) {
            const auto current = batch[index];
            if (nodes_.at(current).dirty) evaluate(current);
        };
        if (batch.size() >= parallelThreshold) {
            arena.execute([&] { oneapi::tbb::parallel_for(std::size_t{0}, batch.size(), run); });
        } else {
            for (std::size_t index = 0; index < batch.size(); ++index) run(index);
        }
        for (const auto current : batch) {
            ++visited;
            nodes_.at(current).dirty = false;
            for (const auto child : dependents_.at(current)) if (--indegree.at(child) == 0) ready.push(child);
        }
    }
    if (visited != nodes_.size()) throw std::logic_error("dependency graph contains a cycle");
}

void DependencyGraph::markClean(NodeId id) { requireNode(id); nodes_.at(id).dirty = false; }

std::vector<NodeId> DependencyGraph::dirtyOrder() const {
    std::vector<NodeId> dirty;
    for (const auto id : topologicalOrder()) if (nodes_.at(id).dirty) dirty.push_back(id);
    return dirty;
}

const DagNode& DependencyGraph::at(NodeId id) const { requireNode(id); return nodes_.at(id); }

void DependencyGraph::requireNode(NodeId id) const {
    if (!nodes_.contains(id)) throw std::out_of_range("unknown node id");
}

namespace {

std::atomic<DiagnosticLanguage> g_diagLang{DiagnosticLanguage::Auto};

bool localeStartsWithZh() noexcept {
    try {
        const std::string name = std::locale("").name();
        return name.size() >= 2 &&
               (name[0] == 'z' || name[0] == 'Z') &&
               (name[1] == 'h' || name[1] == 'H');
    } catch (...) {
        return false;
    }
}

// Compute terminal display column width for UTF-8 text (CJK wide chars count as 2)
std::size_t utf8DisplayWidth(std::string_view s) noexcept {
    std::size_t w = 0;
    std::size_t i = 0;
    while (i < s.size()) {
        const auto c = static_cast<unsigned char>(s[i]);
        std::uint32_t cp = 0;
        std::size_t bytes = 1;
        if (c < 0x80) {
            cp = c;
            bytes = 1;
        } else if ((c & 0xE0U) == 0xC0U && i + 1 < s.size()) {
            cp = static_cast<std::uint32_t>(((c & 0x1FU) << 6) | (static_cast<unsigned char>(s[i + 1]) & 0x3FU));
            bytes = 2;
        } else if ((c & 0xF0U) == 0xE0U && i + 2 < s.size()) {
            cp = static_cast<std::uint32_t>(((c & 0x0FU) << 12) |
                 ((static_cast<unsigned char>(s[i + 1]) & 0x3FU) << 6) |
                 (static_cast<unsigned char>(s[i + 2]) & 0x3FU));
            bytes = 3;
        } else if ((c & 0xF8U) == 0xF0U && i + 3 < s.size()) {
            cp = static_cast<std::uint32_t>(((c & 0x07U) << 18) |
                 ((static_cast<unsigned char>(s[i + 1]) & 0x3FU) << 12) |
                 ((static_cast<unsigned char>(s[i + 2]) & 0x3FU) << 6) |
                 (static_cast<unsigned char>(s[i + 3]) & 0x3FU));
            bytes = 4;
        }
        i += bytes;
        const bool isWide =
            (cp >= 0x1100 && cp <= 0x115F) ||
            (cp >= 0x2E80 && cp <= 0xA4CF) ||
            (cp >= 0xAC00 && cp <= 0xD7A3) ||
            (cp >= 0xF900 && cp <= 0xFAFF) ||
            (cp >= 0xFE10 && cp <= 0xFE6F) ||
            (cp >= 0xFF00 && cp <= 0xFF60) ||
            (cp >= 0x20000 && cp <= 0x3FFFD);
        w += isWide ? 2U : 1U;
    }
    return w;
}

std::vector<std::string> wrapUtf8Lines(std::string_view text, std::size_t maxCols) {
    std::vector<std::string> out;
    std::size_t start = 0;
    while (start <= text.size()) {
        const std::size_t nl = text.find('\n', start);
        const std::string_view rawLine =
            (nl == std::string_view::npos) ? text.substr(start) : text.substr(start, nl - start);

        if (rawLine.empty()) {
            out.emplace_back();
        } else {
            std::string cur;
            std::size_t curCols = 0;
            std::size_t i = 0;
            while (i < rawLine.size()) {
                const auto c = static_cast<unsigned char>(rawLine[i]);
                std::size_t bytes = 1;
                if ((c & 0xE0) == 0xC0) bytes = 2;
                else if ((c & 0xF0) == 0xE0) bytes = 3;
                else if ((c & 0xF8) == 0xF0) bytes = 4;
                bytes = std::min(bytes, rawLine.size() - i);
                const std::string_view ch = rawLine.substr(i, bytes);
                const std::size_t chW = utf8DisplayWidth(ch);
                if (curCols + chW > maxCols && !cur.empty()) {
                    out.push_back(std::move(cur));
                    cur.clear();
                    curCols = 0;
                }
                cur.append(ch);
                curCols += chW;
                i += bytes;
            }
            if (!cur.empty()) out.push_back(std::move(cur));
        }

        if (nl == std::string_view::npos) break;
        start = nl + 1;
    }
    return out;
}

void appendBoxBorder(std::string& out, const char* left, const char* fill, const char* right, std::size_t innerCols) {
    out.append(left);
    for (std::size_t i = 0; i < innerCols + 2; ++i) out.append(fill);
    out.append(right);
    out.push_back('\n');
}

void appendBoxLine(std::string& out, std::string_view line, std::size_t innerCols) {
    const std::size_t w = utf8DisplayWidth(line);
    out.append("║ ");
    out.append(line);
    if (innerCols > w) {
        out.append(innerCols - w, ' ');
    }
    out.append(" ║\n");
}

} // namespace

bool isChineseLocale() noexcept {
    return localeStartsWithZh();
}

void setDiagnosticLanguage(DiagnosticLanguage lang) noexcept {
    g_diagLang.store(lang, std::memory_order_relaxed);
}

DiagnosticLanguage diagnosticLanguage() noexcept {
    return g_diagLang.load(std::memory_order_relaxed);
}

StuCanvasError::StuCanvasError(std::string formattedReport,
                               std::string subsystem,
                               std::string enTitle,
                               std::string zhTitle)
    : std::runtime_error(std::move(formattedReport)),
      subsystem_(std::move(subsystem)),
      enTitle_(std::move(enTitle)),
      zhTitle_(std::move(zhTitle)) {}

std::string formatTracedError(
    std::string_view subsystem,
    std::string_view enTitle,
    std::string_view zhTitle,
    std::string_view enDetail,
    std::string_view zhDetail,
    std::string_view enHint,
    std::string_view zhHint,
    std::size_t skipFrames,
    DiagnosticLanguage langOverride) {
    const DiagnosticLanguage effLang =
        (langOverride != DiagnosticLanguage::Auto) ? langOverride : diagnosticLanguage();
    const bool useZh =
        (effLang == DiagnosticLanguage::Chinese) ||
        (effLang == DiagnosticLanguage::Auto && isChineseLocale());

    const std::string_view title = useZh && !zhTitle.empty() ? zhTitle : enTitle;
    const std::string_view detail = useZh && !zhDetail.empty() ? zhDetail : enDetail;
    const std::string_view hint = useZh && !zhHint.empty() ? zhHint : enHint;

    constexpr std::size_t kInnerCols = 84;
    std::vector<std::string> bodyLines;

    const std::string header = useZh
        ? ("[StuCanvas 错误诊断]  模块: " + std::string(subsystem))
        : ("[StuCanvas Error]  Subsystem: " + std::string(subsystem));

    const std::string summaryLabel = useZh ? "摘要 (Summary): " : "Summary: ";
    for (const auto& l : wrapUtf8Lines(summaryLabel + std::string(title), kInnerCols)) {
        bodyLines.push_back(l);
    }
    if (!detail.empty()) {
        const std::string detailLabel = useZh ? "详情 (Details): " : "Details: ";
        for (const auto& l : wrapUtf8Lines(detailLabel + std::string(detail), kInnerCols)) {
            bodyLines.push_back(l);
        }
    }
    if (!hint.empty()) {
        const std::string hintLabel = useZh ? "建议 (Hint)   : " : "Hint   : ";
        for (const auto& l : wrapUtf8Lines(hintLabel + std::string(hint), kInnerCols)) {
            bodyLines.push_back(l);
        }
    }

    const cpptrace::stacktrace trace = cpptrace::generate_trace(skipFrames, 16);
    std::vector<std::string> traceLines;
    traceLines.push_back(useZh ? "调用栈追踪 (Stack Trace):" : "Stack Trace:");
    for (std::size_t idx = 0; idx < trace.frames.size(); ++idx) {
        const auto& f = trace.frames[idx];
        std::ostringstream oss;
        oss << "  #" << idx << "  " << (f.symbol.empty() ? "<unknown>" : f.symbol);
        if (!f.filename.empty()) {
            oss << "  [" << f.filename;
            if (f.line.has_value()) {
                oss << ":" << f.line.value();
                if (f.column.has_value()) oss << ":" << f.column.value();
            }
            oss << "]";
        }
        for (const auto& l : wrapUtf8Lines(oss.str(), kInnerCols)) {
            traceLines.push_back(l);
        }
    }

    std::string box;
    box.reserve(2048);
    box.push_back('\n');
    appendBoxBorder(box, "╔", "═", "╗", kInnerCols);
    for (const auto& l : wrapUtf8Lines(header, kInnerCols)) {
        appendBoxLine(box, l, kInnerCols);
    }
    appendBoxBorder(box, "╠", "═", "╣", kInnerCols);
    for (const auto& l : bodyLines) {
        appendBoxLine(box, l, kInnerCols);
    }
    appendBoxBorder(box, "╠", "─", "╣", kInnerCols);
    for (const auto& l : traceLines) {
        appendBoxLine(box, l, kInnerCols);
    }
    appendBoxBorder(box, "╚", "═", "╝", kInnerCols);
    return box;
}

void throwTracedError(
    std::string_view subsystem,
    std::string_view enTitle,
    std::string_view zhTitle,
    std::string_view enDetail,
    std::string_view zhDetail,
    std::string_view enHint,
    std::string_view zhHint,
    std::size_t skipFrames) {
    std::string report = formatTracedError(
        subsystem, enTitle, zhTitle, enDetail, zhDetail, enHint, zhHint, skipFrames + 1);
    throw StuCanvasError(
        std::move(report), std::string(subsystem), std::string(enTitle), std::string(zhTitle));
}

void installTerminateHandler() noexcept {
    std::set_terminate([]() {
        const std::exception_ptr eptr = std::current_exception();
        if (eptr) {
            try {
                std::rethrow_exception(eptr);
            } catch (const StuCanvasError& e) {
                std::cerr << e.what() << std::flush;
            } catch (const std::exception& e) {
                std::cerr << formatTracedError(
                    "Runtime",
                    "Unhandled C++ exception",
                    "未捕获的 C++ 异常",
                    e.what(),
                    e.what(),
                    "Wrap call site in try/catch(const std::exception&) to handle gracefully.",
                    "请在调用处使用 try/catch(const std::exception&) 捕获并处理该异常。",
                    1) << std::flush;
            } catch (...) {
                std::cerr << formatTracedError(
                    "Runtime",
                    "Unhandled unknown exception",
                    "未捕获的未知异常",
                    "Non-std::exception thrown.",
                    "抛出了非 std::exception 类型异常。",
                    {}, {}, 1) << std::flush;
            }
        }
        std::abort();
    });
}

} // namespace stucanvas::timeline
