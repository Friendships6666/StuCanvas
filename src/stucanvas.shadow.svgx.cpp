module;

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#define XXH_INLINE_ALL
#define XXH_STATIC_LINKING_ONLY
#include <xxhash.h>

module stucanvas.shadow;

#include "stucanvas.shadow.internal.h"

namespace stucanvas::shadow::detail {

namespace {

using namespace stucanvas::svgx;

constexpr double kKappa = 0.5522847498307936;
constexpr std::size_t kMaxCachedSubtrees = 8192U;

struct SubtreeCacheEntry {
    SvgXNode node{};
    std::uint64_t lastUsedSeq{0};
};

struct ShadowSubtreeCache {
    std::mutex mutex;
    std::unordered_map<std::uint64_t, SubtreeCacheEntry> entries;
    std::uint64_t seq{0};
    std::uint64_t hits{0};
    std::uint64_t misses{0};

    std::optional<SvgXNode> find(std::uint64_t key) {
        std::lock_guard<std::mutex> lock(mutex);
        auto it = entries.find(key);
        if (it == entries.end()) {
            ++misses;
            return std::nullopt;
        }
        ++hits;
        it->second.lastUsedSeq = ++seq;
        return it->second.node;
    }

    void insert(std::uint64_t key, const SvgXNode& node) {
        std::lock_guard<std::mutex> lock(mutex);
        if (entries.size() >= kMaxCachedSubtrees) {
            // Evict older half to keep bounded memory without stalling
            const std::uint64_t cutoff = seq > (kMaxCachedSubtrees / 2) ? (seq - (kMaxCachedSubtrees / 2)) : 0;
            for (auto it = entries.begin(); it != entries.end();) {
                if (it->second.lastUsedSeq <= cutoff) {
                    it = entries.erase(it);
                } else {
                    ++it;
                }
            }
            if (entries.size() >= kMaxCachedSubtrees) {
                entries.clear();
            }
        }
        entries.insert_or_assign(key, SubtreeCacheEntry{node, ++seq});
    }

    ShadowCacheStats stats() {
        std::lock_guard<std::mutex> lock(mutex);
        return ShadowCacheStats{hits, misses, entries.size()};
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex);
        entries.clear();
        hits = 0;
        misses = 0;
        seq = 0;
    }
};

ShadowSubtreeCache& subtreeCache() {
    static ShadowSubtreeCache instance;
    return instance;
}

class Hasher64 {
public:
    Hasher64() { XXH64_reset(&state_, 0x534841444F575549ULL); }

    template <typename T>
    void addPod(const T& v) noexcept {
        XXH64_update(&state_, &v, sizeof(T));
    }

    void addDouble(double v) noexcept {
        const std::int64_t q = std::isfinite(v) ? static_cast<std::int64_t>(std::llround(v * 1000.0)) : 0;
        addPod(q);
    }

    void addString(std::string_view s) noexcept {
        const std::size_t sz = s.size();
        addPod(sz);
        if (sz > 0) XXH64_update(&state_, s.data(), sz);
    }

    void addLength(const Length& l, const ResolvedLengthContext& ctx) noexcept {
        addDouble(evalLengthPx(l, ctx));
    }

    void addPaint(const Paint& p) noexcept {
        addPod(p.value.index());
        std::visit(
            [&](const auto& v) {
                using T = std::decay_t<decltype(v)>;
                if constexpr (std::is_same_v<T, Color>) {
                    addPod(v.r); addPod(v.g); addPod(v.b); addPod(v.a);
                } else if constexpr (std::is_same_v<T, LinearGradient>) {
                    addDouble(v.angleDeg);
                    for (const auto& st : v.stops) {
                        addDouble(st.offset);
                        addPod(st.color.r); addPod(st.color.g); addPod(st.color.b); addPod(st.color.a);
                    }
                } else if constexpr (std::is_same_v<T, RadialGradient>) {
                    addDouble(v.centerXNorm); addDouble(v.centerYNorm); addDouble(v.radiusNorm);
                    for (const auto& st : v.stops) {
                        addDouble(st.offset);
                        addPod(st.color.r); addPod(st.color.g); addPod(st.color.b); addPod(st.color.a);
                    }
                } else if constexpr (std::is_same_v<T, ConicGradient>) {
                    addDouble(v.centerXNorm); addDouble(v.centerYNorm);
                    addDouble(v.startAngleDeg); addDouble(v.endAngleDeg);
                    for (const auto& st : v.stops) {
                        addDouble(st.offset);
                        addPod(st.color.r); addPod(st.color.g); addPod(st.color.b); addPod(st.color.a);
                    }
                } else if constexpr (std::is_same_v<T, PerlinNoiseSpec>) {
                    addPod(v.fractal); addDouble(v.baseFreqX); addDouble(v.baseFreqY);
                    addPod(v.numOctaves); addDouble(v.seed);
                } else if constexpr (std::is_same_v<T, SkSLShaderSpec>) {
                    addString(v.source);
                    for (float u : v.uniforms) addDouble(static_cast<double>(u));
                }
            },
            p.value);
    }

    [[nodiscard]] std::uint64_t digest() const noexcept { return XXH64_digest(&state_); }

private:
    XXH64_state_t state_{};
};

double evalWindowProgress(double timeSeconds, double startSeconds, double durationSeconds, Ease ease) noexcept {
    if (durationSeconds <= 1e-6) {
        return (timeSeconds >= startSeconds) ? 1.0 : 0.0;
    }
    const double raw = std::clamp((timeSeconds - startSeconds) / durationSeconds, 0.0, 1.0);
    return evalEase(ease, raw);
}

struct EvaluatedNodeAnim {
    StyleData effectiveStyle{};
    std::optional<ElementData::ClipRevealState> clipReveal{};
    std::optional<std::pair<double, stucanvas::modeling::SvgXWriteAnimationConfig>> writeAnim{};
    std::optional<ElementData::MorphAnimState> morphAnim{};
};

EvaluatedNodeAnim evaluateNodeAnimations(const ElementData& elem, const CompileConfig& config) {
    EvaluatedNodeAnim out{};
    out.effectiveStyle = elem.style;
    out.clipReveal = elem.clipRevealAnim;
    out.morphAnim = elem.morphAnim;

    // 1. Keyframes window
    if (elem.keyframesWindow.has_value()) {
        const auto& kw = *elem.keyframesWindow;
        const double p = evalWindowProgress(config.timeSeconds, kw.startSeconds, kw.durationSeconds, kw.ease);
        const Style sampled = kw.keyframes.sample(p);
        if (sampled.dataPtr()) {
            mergeStyleInto(out.effectiveStyle, *sampled.dataPtr());
        }
    }

    // 2. Enter animation window
    if (elem.enterAnim.has_value()) {
        const auto& ea = *elem.enterAnim;
        const double raw = (ea.durationSeconds > 1e-6)
                               ? std::clamp((config.timeSeconds - ea.startSeconds) / ea.durationSeconds, 0.0, 1.0)
                               : (config.timeSeconds >= ea.startSeconds ? 1.0 : 0.0);
        const double e = evalEase(ea.ease, raw);
        const double inv = 1.0 - e;
        auto addTx = [&](double dx) {
            const double base = (out.effectiveStyle.translateX && out.effectiveStyle.translateX->isFixedPx())
                                    ? out.effectiveStyle.translateX->value
                                    : 0.0;
            out.effectiveStyle.translateX = Length::px(base + dx);
        };
        auto addTy = [&](double dy) {
            const double base = (out.effectiveStyle.translateY && out.effectiveStyle.translateY->isFixedPx())
                                    ? out.effectiveStyle.translateY->value
                                    : 0.0;
            out.effectiveStyle.translateY = Length::px(base + dy);
        };
        auto mulOpacity = [&](double factor) {
            out.effectiveStyle.opacity = out.effectiveStyle.opacity.value_or(1.0) * std::clamp(factor, 0.0, 1.0);
        };

        switch (ea.kind) {
            case EnterKind::Fade:
                mulOpacity(e);
                break;
            case EnterKind::SlideUp:
                mulOpacity(raw * 1.4);
                addTy(ea.distancePx * inv);
                break;
            case EnterKind::SlideDown:
                mulOpacity(raw * 1.4);
                addTy(-ea.distancePx * inv);
                break;
            case EnterKind::SlideLeft:
                mulOpacity(raw * 1.4);
                addTx(ea.distancePx * inv);
                break;
            case EnterKind::SlideRight:
                mulOpacity(raw * 1.4);
                addTx(-ea.distancePx * inv);
                break;
            case EnterKind::ScalePop: {
                mulOpacity(raw * 2.0);
                const double s = ea.fromScale + (1.0 - ea.fromScale) * e;
                out.effectiveStyle.scaleX = out.effectiveStyle.scaleX.value_or(1.0) * s;
                out.effectiveStyle.scaleY = out.effectiveStyle.scaleY.value_or(1.0) * s;
                break;
            }
            case EnterKind::BlurIn:
                mulOpacity(e);
                if (ea.maxBlurPx * inv > 0.05) {
                    out.effectiveStyle.blur = Length::px(ea.maxBlurPx * inv);
                }
                break;
            case EnterKind::WipeRight:
                out.clipReveal = ElementData::ClipRevealState{std::clamp(e, 0.0, 1.0), RevealDirection::LeftToRight};
                break;
            case EnterKind::WipeDown:
                out.clipReveal = ElementData::ClipRevealState{std::clamp(e, 0.0, 1.0), RevealDirection::TopToBottom};
                break;
            case EnterKind::WipeCenter:
                out.clipReveal = ElementData::ClipRevealState{std::clamp(e, 0.0, 1.0), RevealDirection::CenterOut};
                break;
            case EnterKind::Write:
                out.writeAnim = std::make_pair(std::clamp(e, 0.0, 1.0), ea.writeConfig);
                break;
        }
    }

    // 3. Explicit write / writeWindow animation
    if (elem.writeAnim.has_value()) {
        const auto& wa = *elem.writeAnim;
        const double p = wa.useTimeWindow
                             ? evalWindowProgress(config.timeSeconds, wa.startSeconds, wa.durationSeconds, wa.ease)
                             : wa.directProgress01;
        out.writeAnim = std::make_pair(std::clamp(p, 0.0, 1.0), wa.config);
    }

    return out;
}

SvgXRect computeClipRevealRect(const LayoutRect& bounds, const ElementData::ClipRevealState& rev) noexcept {
    const double p = std::clamp(rev.progress01, 0.0, 1.0);
    switch (rev.direction) {
        case RevealDirection::LeftToRight:
            return SvgXRect{bounds.xPx, bounds.yPx, bounds.xPx + bounds.widthPx * p, bounds.bottomPx()};
        case RevealDirection::RightToLeft:
            return SvgXRect{bounds.rightPx() - bounds.widthPx * p, bounds.yPx, bounds.rightPx(), bounds.bottomPx()};
        case RevealDirection::TopToBottom:
            return SvgXRect{bounds.xPx, bounds.yPx, bounds.rightPx(), bounds.yPx + bounds.heightPx * p};
        case RevealDirection::BottomToTop:
            return SvgXRect{bounds.xPx, bounds.bottomPx() - bounds.heightPx * p, bounds.rightPx(), bounds.bottomPx()};
        case RevealDirection::CenterOut: {
            const double hw = bounds.widthPx * 0.5 * p;
            const double hh = bounds.heightPx * 0.5 * p;
            return SvgXRect{bounds.centerXPx() - hw, bounds.centerYPx() - hh, bounds.centerXPx() + hw, bounds.centerYPx() + hh};
        }
    }
    return SvgXRect{bounds.xPx, bounds.yPx, bounds.rightPx(), bounds.bottomPx()};
}

std::uint64_t computeNodeFingerprint(const SolvedNode& node,
                                     const EvaluatedNodeAnim& anim,
                                     const std::vector<std::uint64_t>& childHashes,
                                     const ResolvedLengthContext& wCtx,
                                     const ResolvedLengthContext& hCtx) noexcept {
    Hasher64 h;
    const ElementData& elem = *node.element;
    const StyleData& s = anim.effectiveStyle;

    h.addPod(elem.kind);
    h.addString(elem.id);
    h.addDouble(node.bounds.xPx);
    h.addDouble(node.bounds.yPx);
    h.addDouble(node.bounds.widthPx);
    h.addDouble(node.bounds.heightPx);
    h.addDouble(node.contentBounds.xPx);
    h.addDouble(node.contentBounds.yPx);
    h.addDouble(node.contentBounds.widthPx);
    h.addDouble(node.contentBounds.heightPx);
    h.addDouble(node.borderWidthPx);

    // Visual style fields
    h.addPod(s.visible.value_or(true));
    h.addDouble(s.opacity.value_or(1.0));
    h.addPod(s.blendMode.value_or(SvgXBlendMode::SrcOver));
    h.addPod(s.zIndex.value_or(0));
    h.addPod(s.overflow.value_or(Overflow::Visible));
    if (s.background) h.addPaint(*s.background);
    if (s.foreground) h.addPaint(*s.foreground);
    if (s.border) {
        h.addLength(s.border->width, wCtx);
        h.addPaint(s.border->paint);
        for (double d : s.border->dashArrayPx) h.addDouble(d);
    }
    if (s.radiusTopLeft) h.addLength(*s.radiusTopLeft, wCtx);
    if (s.radiusTopRight) h.addLength(*s.radiusTopRight, wCtx);
    if (s.radiusBottomRight) h.addLength(*s.radiusBottomRight, wCtx);
    if (s.radiusBottomLeft) h.addLength(*s.radiusBottomLeft, wCtx);
    if (s.shadow) {
        h.addLength(s.shadow->offsetX, wCtx);
        h.addLength(s.shadow->offsetY, hCtx);
        h.addLength(s.shadow->blur, wCtx);
        h.addPod(s.shadow->color.r); h.addPod(s.shadow->color.g);
        h.addPod(s.shadow->color.b); h.addPod(s.shadow->color.a);
    }
    if (s.blur) h.addLength(*s.blur, wCtx);
    if (s.backdropBlur) h.addLength(*s.backdropBlur, wCtx);
    if (s.filter) {
        h.addDouble(s.filter->blurPx); h.addDouble(s.filter->brightness);
        h.addDouble(s.filter->contrast); h.addDouble(s.filter->saturate);
        h.addDouble(s.filter->grayscale); h.addDouble(s.filter->sepia);
        h.addDouble(s.filter->invert); h.addDouble(s.filter->hueRotateDeg);
    }
    if (s.tint) {
        h.addPod(s.tint->enabled); h.addPod(s.tint->mode);
        h.addPod(s.tint->color.r); h.addPod(s.tint->color.g);
        h.addPod(s.tint->color.b); h.addPod(s.tint->color.a);
    }
    if (s.glow) { h.addDouble(s.glow->sigmaPx); h.addPod(s.glow->style); }
    if (s.morphology) { h.addPod(s.morphology->dilate); h.addDouble(s.morphology->radiusXPx); h.addDouble(s.morphology->radiusYPx); }
    if (s.sketchy) { h.addDouble(s.sketchy->segmentLengthPx); h.addDouble(s.sketchy->deviationPx); h.addPod(s.sketchy->seed); }
    if (s.trimPath) { h.addDouble(s.trimPath->startT); h.addDouble(s.trimPath->stopT); h.addPod(s.trimPath->inverted); }

    // Transform
    if (s.translateX) h.addLength(*s.translateX, wCtx);
    if (s.translateY) h.addLength(*s.translateY, hCtx);
    h.addDouble(s.scaleX.value_or(1.0));
    h.addDouble(s.scaleY.value_or(1.0));
    h.addDouble(s.rotateDeg.value_or(0.0));
    h.addDouble(s.skewXDeg.value_or(0.0));
    h.addDouble(s.skewYDeg.value_or(0.0));
    h.addDouble(s.originXNorm.value_or(0.5));
    h.addDouble(s.originYNorm.value_or(0.5));

    // Content-specific payload
    if (elem.kind == ElementKind::Text) {
        h.addDouble(node.textStyle.fontSizePx);
        h.addPod(node.textStyle.fontWeight);
        h.addPod(node.textStyle.fontSlant);
        h.addDouble(node.textStyle.lineHeight);
        h.addDouble(node.textStyle.letterSpacingPx);
        h.addPod(node.textStyle.textAlign);
        h.addPod(node.textStyle.maxLines);
        h.addPod(node.textStyle.textOverflow);
        h.addPod(node.textStyle.decoration);
        h.addPod(node.textStyle.color.r); h.addPod(node.textStyle.color.g);
        h.addPod(node.textStyle.color.b); h.addPod(node.textStyle.color.a);
        for (const auto& f : node.textStyle.fontFamilies) h.addString(f);
        if (node.textStyle.textFill) h.addPaint(*node.textStyle.textFill);
        if (node.textStyle.textStroke) {
            h.addLength(node.textStyle.textStroke->width, wCtx);
            h.addPaint(node.textStyle.textStroke->paint);
        }
        if (node.textStyle.textShadow) {
            h.addLength(node.textStyle.textShadow->blur, wCtx);
            h.addPod(node.textStyle.textShadow->color.r); h.addPod(node.textStyle.textShadow->color.g);
            h.addPod(node.textStyle.textShadow->color.b); h.addPod(node.textStyle.textShadow->color.a);
        }
        for (const auto& sp : elem.spans) {
            h.addString(sp.text);
            if (sp.color) { h.addPod(sp.color->r); h.addPod(sp.color->g); h.addPod(sp.color->b); h.addPod(sp.color->a); }
            if (sp.fontWeight) h.addPod(*sp.fontWeight);
            if (sp.fontSize) h.addLength(*sp.fontSize, wCtx);
        }
    } else if (elem.kind == ElementKind::Progress) {
        h.addDouble(elem.progressValue01);
    } else if (elem.kind == ElementKind::Canvas) {
        // Key by stable ElementData pointer so reused Canvas instances cache hit across frames
        const auto ptrVal = reinterpret_cast<std::uintptr_t>(node.element.get());
        h.addPod(ptrVal);
    } else if (elem.kind == ElementKind::Svg || elem.kind == ElementKind::Math || elem.kind == ElementKind::TypstBlock) {
        h.addString(elem.typstSource);
        const auto ptrVal = reinterpret_cast<std::uintptr_t>(node.resolvedSvg.get());
        h.addPod(ptrVal);
    } else if (elem.kind == ElementKind::Image) {
        h.addString(elem.imagePath);
        h.addPod(elem.imageBytes.size());
    }

    // Evaluated animation states
    if (anim.clipReveal) {
        h.addPod(static_cast<std::uint8_t>(1));
        h.addDouble(anim.clipReveal->progress01);
        h.addPod(anim.clipReveal->direction);
    }
    if (anim.writeAnim) {
        h.addPod(static_cast<std::uint8_t>(2));
        h.addDouble(anim.writeAnim->first);
        h.addDouble(anim.writeAnim->second.strokeRatio);
        h.addDouble(anim.writeAnim->second.lagRatio);
        h.addPod(anim.writeAnim->second.enableStrokeGlow);
    }
    if (anim.morphAnim) {
        h.addPod(static_cast<std::uint8_t>(3));
        h.addDouble(anim.morphAnim->progress01);
        const auto ptrVal = reinterpret_cast<std::uintptr_t>(anim.morphAnim->target.dataPtr().get());
        h.addPod(ptrVal);
    }

    for (std::uint64_t ch : childHashes) {
        h.addPod(ch);
    }
    return h.digest();
}

using ColorMatrix = std::array<float, 20>;

constexpr ColorMatrix identityColorMatrix() noexcept {
    return {
        1.f, 0.f, 0.f, 0.f, 0.f,
        0.f, 1.f, 0.f, 0.f, 0.f,
        0.f, 0.f, 1.f, 0.f, 0.f,
        0.f, 0.f, 0.f, 1.f, 0.f,
    };
}

ColorMatrix multiplyColorMatrix(const ColorMatrix& a, const ColorMatrix& b) noexcept {
    ColorMatrix out{};
    for (std::size_t row = 0; row < 4; ++row) {
        for (std::size_t col = 0; col < 4; ++col) {
            float sum = 0.f;
            for (std::size_t k = 0; k < 4; ++k) {
                sum += a[row * 5 + k] * b[k * 5 + col];
            }
            out[row * 5 + col] = sum;
        }
        float offset = a[row * 5 + 4];
        for (std::size_t k = 0; k < 4; ++k) {
            offset += a[row * 5 + k] * b[k * 5 + 4];
        }
        out[row * 5 + 4] = offset;
    }
    return out;
}

std::optional<ColorMatrix> buildCssFilterColorMatrix(const FilterSpec& f) noexcept {
    const bool hasMatrix = (std::abs(f.brightness - 1.0) > 1e-4) ||
                           (std::abs(f.contrast - 1.0) > 1e-4) ||
                           (std::abs(f.saturate - 1.0) > 1e-4) ||
                           (f.grayscale > 1e-4) ||
                           (f.sepia > 1e-4) ||
                           (f.invert > 1e-4) ||
                           (std::abs(f.hueRotateDeg) > 1e-4);
    if (!hasMatrix) return std::nullopt;

    ColorMatrix m = identityColorMatrix();

    // Grayscale
    if (f.grayscale > 1e-4) {
        const float g = static_cast<float>(std::clamp(f.grayscale, 0.0, 1.0));
        const float inv = 1.f - g;
        const ColorMatrix gm = {
            0.2126f * g + inv, 0.7152f * g, 0.0722f * g, 0.f, 0.f,
            0.2126f * g, 0.7152f * g + inv, 0.0722f * g, 0.f, 0.f,
            0.2126f * g, 0.7152f * g, 0.0722f * g + inv, 0.f, 0.f,
            0.f, 0.f, 0.f, 1.f, 0.f,
        };
        m = multiplyColorMatrix(gm, m);
    }

    // Sepia
    if (f.sepia > 1e-4) {
        const float s = static_cast<float>(std::clamp(f.sepia, 0.0, 1.0));
        const float inv = 1.f - s;
        const ColorMatrix sm = {
            0.393f * s + inv, 0.769f * s, 0.189f * s, 0.f, 0.f,
            0.349f * s, 0.686f * s + inv, 0.168f * s, 0.f, 0.f,
            0.272f * s, 0.534f * s, 0.131f * s + inv, 0.f, 0.f,
            0.f, 0.f, 0.f, 1.f, 0.f,
        };
        m = multiplyColorMatrix(sm, m);
    }

    // Saturate
    if (std::abs(f.saturate - 1.0) > 1e-4) {
        const float s = static_cast<float>(std::max(0.0, f.saturate));
        const float r = 0.2126f * (1.f - s);
        const float g = 0.7152f * (1.f - s);
        const float b = 0.0722f * (1.f - s);
        const ColorMatrix sat = {
            r + s, g, b, 0.f, 0.f,
            r, g + s, b, 0.f, 0.f,
            r, g, b + s, 0.f, 0.f,
            0.f, 0.f, 0.f, 1.f, 0.f,
        };
        m = multiplyColorMatrix(sat, m);
    }

    // Hue-rotate
    if (std::abs(f.hueRotateDeg) > 1e-4) {
        const double rad = f.hueRotateDeg * (std::numbers::pi / 180.0);
        const float c = static_cast<float>(std::cos(rad));
        const float sn = static_cast<float>(std::sin(rad));
        const ColorMatrix hm = {
            0.213f + c * 0.787f - sn * 0.213f, 0.715f - c * 0.715f - sn * 0.715f, 0.072f - c * 0.072f + sn * 0.928f, 0.f, 0.f,
            0.213f - c * 0.213f + sn * 0.143f, 0.715f + c * 0.285f + sn * 0.140f, 0.072f - c * 0.072f - sn * 0.283f, 0.f, 0.f,
            0.213f - c * 0.213f - sn * 0.787f, 0.715f - c * 0.715f + sn * 0.715f, 0.072f + c * 0.928f + sn * 0.072f, 0.f, 0.f,
            0.f, 0.f, 0.f, 1.f, 0.f,
        };
        m = multiplyColorMatrix(hm, m);
    }

    // Invert
    if (f.invert > 1e-4) {
        const float v = static_cast<float>(std::clamp(f.invert, 0.0, 1.0));
        const float s = 1.f - 2.f * v;
        const ColorMatrix im = {
            s, 0.f, 0.f, 0.f, v,
            0.f, s, 0.f, 0.f, v,
            0.f, 0.f, s, 0.f, v,
            0.f, 0.f, 0.f, 1.f, 0.f,
        };
        m = multiplyColorMatrix(im, m);
    }

    // Contrast
    if (std::abs(f.contrast - 1.0) > 1e-4) {
        const float c = static_cast<float>(std::max(0.0, f.contrast));
        const float t = 0.5f * (1.f - c);
        const ColorMatrix cm = {
            c, 0.f, 0.f, 0.f, t,
            0.f, c, 0.f, 0.f, t,
            0.f, 0.f, c, 0.f, t,
            0.f, 0.f, 0.f, 1.f, 0.f,
        };
        m = multiplyColorMatrix(cm, m);
    }

    // Brightness
    if (std::abs(f.brightness - 1.0) > 1e-4) {
        const float b = static_cast<float>(std::max(0.0, f.brightness));
        const ColorMatrix bm = {
            b, 0.f, 0.f, 0.f, 0.f,
            0.f, b, 0.f, 0.f, 0.f,
            0.f, 0.f, b, 0.f, 0.f,
            0.f, 0.f, 0.f, 1.f, 0.f,
        };
        m = multiplyColorMatrix(bm, m);
    }

    return m;
}

std::vector<SvgXPathSegment> buildRoundedRectSegments(double x,
                                                      double y,
                                                      double w,
                                                      double h,
                                                      double rTL,
                                                      double rTR,
                                                      double rBR,
                                                      double rBL) {
    if (w <= 0.0 || h <= 0.0) return {};

    rTL = std::max(0.0, rTL);
    rTR = std::max(0.0, rTR);
    rBR = std::max(0.0, rBR);
    rBL = std::max(0.0, rBL);

    const double scaleTop = (rTL + rTR > w && (rTL + rTR) > 0.0) ? (w / (rTL + rTR)) : 1.0;
    const double scaleBot = (rBL + rBR > w && (rBL + rBR) > 0.0) ? (w / (rBL + rBR)) : 1.0;
    const double scaleLeft = (rTL + rBL > h && (rTL + rBL) > 0.0) ? (h / (rTL + rBL)) : 1.0;
    const double scaleRight = (rTR + rBR > h && (rTR + rBR) > 0.0) ? (h / (rTR + rBR)) : 1.0;
    const double s = std::min({1.0, scaleTop, scaleBot, scaleLeft, scaleRight});
    rTL *= s;
    rTR *= s;
    rBR *= s;
    rBL *= s;

    const double x1 = x + w;
    const double y1 = y + h;

    if (rTL <= 1e-4 && rTR <= 1e-4 && rBR <= 1e-4 && rBL <= 1e-4) {
        return {
            SvgXPathSegment{SvgXPathVerb::MoveTo, x, y},
            SvgXPathSegment{SvgXPathVerb::LineTo, x1, y},
            SvgXPathSegment{SvgXPathVerb::LineTo, x1, y1},
            SvgXPathSegment{SvgXPathVerb::LineTo, x, y1},
            SvgXPathSegment{SvgXPathVerb::Close},
        };
    }

    std::vector<SvgXPathSegment> segs;
    segs.reserve(10);
    segs.push_back(SvgXPathSegment{SvgXPathVerb::MoveTo, x + rTL, y});
    segs.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, x1 - rTR, y});
    if (rTR > 1e-4) {
        segs.push_back(SvgXPathSegment{
            SvgXPathVerb::CubicTo,
            x1 - rTR * (1.0 - kKappa), y,
            x1, y + rTR * (1.0 - kKappa),
            x1, y + rTR,
        });
    }
    segs.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, x1, y1 - rBR});
    if (rBR > 1e-4) {
        segs.push_back(SvgXPathSegment{
            SvgXPathVerb::CubicTo,
            x1, y1 - rBR * (1.0 - kKappa),
            x1 - rBR * (1.0 - kKappa), y1,
            x1 - rBR, y1,
        });
    }
    segs.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, x + rBL, y1});
    if (rBL > 1e-4) {
        segs.push_back(SvgXPathSegment{
            SvgXPathVerb::CubicTo,
            x + rBL * (1.0 - kKappa), y1,
            x, y1 - rBL * (1.0 - kKappa),
            x, y1 - rBL,
        });
    }
    segs.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, x, y + rTL});
    if (rTL > 1e-4) {
        segs.push_back(SvgXPathSegment{
            SvgXPathVerb::CubicTo,
            x, y + rTL * (1.0 - kKappa),
            x + rTL * (1.0 - kKappa), y,
            x + rTL, y,
        });
    }
    segs.push_back(SvgXPathSegment{SvgXPathVerb::Close});
    return segs;
}

SvgXTransform buildNodeTransform(const StyleData& s,
                                 const LayoutRect& bounds,
                                 const ResolvedLengthContext& wCtx,
                                 const ResolvedLengthContext& hCtx) noexcept {
    const double tx = s.translateX ? evalLengthPx(*s.translateX, wCtx) : 0.0;
    const double ty = s.translateY ? evalLengthPx(*s.translateY, hCtx) : 0.0;
    const double sx = s.scaleX.value_or(1.0);
    const double sy = s.scaleY.value_or(1.0);
    const double deg = s.rotateDeg.value_or(0.0);
    const double skewX = s.skewXDeg.value_or(0.0);
    const double skewY = s.skewYDeg.value_or(0.0);

    if (tx == 0.0 && ty == 0.0 && sx == 1.0 && sy == 1.0 && deg == 0.0 && skewX == 0.0 && skewY == 0.0) {
        return SvgXTransform{};
    }

    const double ox = bounds.xPx + bounds.widthPx * s.originXNorm.value_or(0.5);
    const double oy = bounds.yPx + bounds.heightPx * s.originYNorm.value_or(0.5);
    const double rad = deg * (std::numbers::pi / 180.0);
    const double c = std::cos(rad);
    const double sn = std::sin(rad);
    const double tgx = std::tan(skewX * (std::numbers::pi / 180.0));
    const double tgy = std::tan(skewY * (std::numbers::pi / 180.0));

    // Linear part L = R(deg) * Skew(tgx, tgy) * S(sx, sy)
    const double l00 = (c - sn * tgy) * sx;
    const double l10 = (sn + c * tgy) * sx;
    const double l01 = (c * tgx - sn) * sy;
    const double l11 = (sn * tgx + c) * sy;

    const double f = (ox + tx) - (l00 * ox + l01 * oy);
    const double g = (oy + ty) - (l10 * ox + l11 * oy);

    return SvgXTransform{
        .sx = l00,
        .ky = l10,
        .kx = l01,
        .sy = l11,
        .tx = f,
        .ty = g,
    };
}

struct FitPlacement {
    double x{0.0};
    double y{0.0};
    double sx{1.0};
    double sy{1.0};
    bool needsClip{false};
};

FitPlacement computeFitPlacement(const LayoutRect& dst, double srcW, double srcH, ImageFit fit) noexcept {
    FitPlacement out{};
    if (srcW <= 0.0 || srcH <= 0.0 || dst.widthPx <= 0.0 || dst.heightPx <= 0.0) {
        out.x = dst.xPx;
        out.y = dst.yPx;
        return out;
    }

    switch (fit) {
        case ImageFit::Fill:
            out.sx = dst.widthPx / srcW;
            out.sy = dst.heightPx / srcH;
            out.x = dst.xPx;
            out.y = dst.yPx;
            break;
        case ImageFit::Contain: {
            const double scale = std::min(dst.widthPx / srcW, dst.heightPx / srcH);
            out.sx = scale;
            out.sy = scale;
            out.x = dst.xPx + (dst.widthPx - srcW * scale) * 0.5;
            out.y = dst.yPx + (dst.heightPx - srcH * scale) * 0.5;
            break;
        }
        case ImageFit::Cover: {
            const double scale = std::max(dst.widthPx / srcW, dst.heightPx / srcH);
            out.sx = scale;
            out.sy = scale;
            out.x = dst.xPx + (dst.widthPx - srcW * scale) * 0.5;
            out.y = dst.yPx + (dst.heightPx - srcH * scale) * 0.5;
            out.needsClip = true;
            break;
        }
        case ImageFit::None:
            out.sx = 1.0;
            out.sy = 1.0;
            out.x = dst.xPx + (dst.widthPx - srcW) * 0.5;
            out.y = dst.yPx + (dst.heightPx - srcH) * 0.5;
            out.needsClip = (srcW > dst.widthPx || srcH > dst.heightPx);
            break;
    }
    return out;
}

void applyPathFxToSkia(const StyleData& s, SvgXSkiaAttrs& skia) noexcept {
    if (s.glow.has_value() && s.glow->sigmaPx > 0.0) {
        skia.maskBlur = SvgXMaskBlur{
            .enabled = true,
            .style = s.glow->style,
            .sigma = s.glow->sigmaPx,
            .respectCTM = true,
        };
    }
    if (s.sketchy.has_value() && s.sketchy->segmentLengthPx > 0.0) {
        skia.discretePath = SvgXDiscretePathEffect{
            .enabled = true,
            .segLength = s.sketchy->segmentLengthPx,
            .deviation = s.sketchy->deviationPx,
            .seedAssist = s.sketchy->seed,
        };
    }
    if (s.trimPath.has_value()) {
        skia.trimPath = SvgXTrimPathEffect{
            .enabled = true,
            .startT = std::clamp(s.trimPath->startT, 0.0, 1.0),
            .stopT = std::clamp(s.trimPath->stopT, 0.0, 1.0),
            .inverted = s.trimPath->inverted,
            .strokeOnly = false,
        };
    }
}

std::pair<SvgXNode, std::uint64_t> compileSolvedNodeCached(const SolvedNode& node, const CompileConfig& config) {
    SvgXNode groupNode{};
    if (!node.element) {
        return {groupNode, 0ULL};
    }

    const ElementData& elem = *node.element;
    const EvaluatedNodeAnim anim = evaluateNodeAnimations(elem, config);
    const StyleData& s = anim.effectiveStyle;

    ResolvedLengthContext wCtx{
        .parentPx = node.bounds.widthPx,
        .fontSizePx = node.textStyle.fontSizePx,
        .rootFontSizePx = config.rootFontSizePx,
        .viewportWidthPx = config.widthPx,
        .viewportHeightPx = config.heightPx,
    };
    ResolvedLengthContext hCtx = wCtx;
    hCtx.parentPx = node.bounds.heightPx;

    // Compile children first (bottom-up Merkle hashing for O(1) incremental reuse!)
    std::vector<SvgXNode> compiledChildren;
    std::vector<std::uint64_t> childHashes;
    if (elem.kind == ElementKind::Container) {
        compiledChildren.reserve(node.children.size());
        childHashes.reserve(node.children.size());
        for (const auto& ch : node.children) {
            auto [chNode, chHash] = compileSolvedNodeCached(ch, config);
            compiledChildren.push_back(std::move(chNode));
            childHashes.push_back(chHash);
        }
    }

    const std::uint64_t fingerprint = computeNodeFingerprint(node, anim, childHashes, wCtx, hCtx);
    if (auto cached = subtreeCache().find(fingerprint); cached.has_value()) {
        return {std::move(*cached), fingerprint};
    }

    groupNode.id = elem.id;

    if (s.visible.has_value() && !*s.visible) {
        groupNode.payload = SvgXGroup{};
        subtreeCache().insert(fingerprint, groupNode);
        return {groupNode, fingerprint};
    }

    if (s.opacity.has_value() && *s.opacity <= 1e-4) {
        groupNode.payload = SvgXGroup{};
        subtreeCache().insert(fingerprint, groupNode);
        return {groupNode, fingerprint};
    }

    SvgXGroup grp{};
    grp.transform = buildNodeTransform(s, node.bounds, wCtx, hCtx);
    grp.opacity = s.opacity.value_or(1.0);
    if (s.blendMode.has_value()) {
        grp.blendMode = *s.blendMode;
    }
    grp.boundingBox = SvgXRect{
        node.bounds.xPx,
        node.bounds.yPx,
        node.bounds.rightPx(),
        node.bounds.bottomPx(),
    };
    grp.absBoundingBox = grp.boundingBox;

    if (s.zIndex.has_value()) {
        groupNode.skia.zIndex = *s.zIndex;
    }
    if (s.blur.has_value()) {
        const double sigma = std::max(0.0, evalLengthPx(*s.blur, wCtx));
        groupNode.skia.blurSigmaX = sigma;
        groupNode.skia.blurSigmaY = sigma;
    }
    if (s.backdropBlur.has_value()) {
        const double sigma = std::max(0.0, evalLengthPx(*s.backdropBlur, wCtx));
        groupNode.skia.backdropBlurSigmaX = sigma;
        groupNode.skia.backdropBlurSigmaY = sigma;
    }
    if (s.filter.has_value()) {
        if (s.filter->blurPx > 0.0) {
            const double sigma = s.filter->blurPx * 0.5;
            groupNode.skia.blurSigmaX = std::max(groupNode.skia.blurSigmaX, sigma);
            groupNode.skia.blurSigmaY = std::max(groupNode.skia.blurSigmaY, sigma);
        }
        if (auto cm = buildCssFilterColorMatrix(*s.filter); cm.has_value()) {
            groupNode.skia.colorMatrix = *cm;
        }
    }
    if (s.tint.has_value() && s.tint->enabled) {
        groupNode.skia.colorBlend = *s.tint;
    }
    if (s.morphology.has_value() && (s.morphology->radiusXPx > 0.0 || s.morphology->radiusYPx > 0.0)) {
        groupNode.skia.morphology = SvgXMorphology{
            .enabled = true,
            .dilate = s.morphology->dilate,
            .radiusX = std::max(0.0, s.morphology->radiusXPx),
            .radiusY = std::max(0.0, s.morphology->radiusYPx),
        };
    }

    const double rTL = s.radiusTopLeft ? std::max(0.0, evalLengthPx(*s.radiusTopLeft, wCtx)) : 0.0;
    const double rTR = s.radiusTopRight ? std::max(0.0, evalLengthPx(*s.radiusTopRight, wCtx)) : 0.0;
    const double rBR = s.radiusBottomRight ? std::max(0.0, evalLengthPx(*s.radiusBottomRight, wCtx)) : 0.0;
    const double rBL = s.radiusBottomLeft ? std::max(0.0, evalLengthPx(*s.radiusBottomLeft, wCtx)) : 0.0;
    const double maxCornerR = std::max({rTL, rTR, rBR, rBL});

    // If backdropBlur is active, clip the group to its rounded rect so backdrop blur stays inside the card!
    if (groupNode.skia.backdropBlurSigmaX > 0.0 || groupNode.skia.backdropBlurSigmaY > 0.0) {
        groupNode.skia.clipRRect = SvgXClipRRect{
            .enabled = true,
            .rect = grp.boundingBox,
            .rx = maxCornerR,
            .ry = maxCornerR,
            .antiAlias = true,
        };
    }

    const bool hasShadow = s.shadow.has_value() &&
                           (s.shadow->color.a > 0) &&
                           (evalLengthPx(s.shadow->blur, wCtx) > 0.0 ||
                            evalLengthPx(s.shadow->offsetX, wCtx) != 0.0 ||
                            evalLengthPx(s.shadow->offsetY, hCtx) != 0.0);
    const bool hasBg = s.background.has_value() && !s.background->isNone();
    const bool hasBorder = s.border.has_value() && !s.border->paint.isNone() && node.borderWidthPx > 0.0;
    const bool clipOverflow = s.overflow.value_or(Overflow::Visible) == Overflow::Hidden;

    // 1. Background & Drop Shadow
    if (hasBg || hasShadow) {
        SvgXPath bgPath{};
        bgPath.segments = buildRoundedRectSegments(
            node.bounds.xPx, node.bounds.yPx, node.bounds.widthPx, node.bounds.heightPx,
            rTL, rTR, rBR, rBL);
        SvgXNode bgNode{};
        if (hasBg) {
            bgPath.fill.present = true;
            bgPath.fill.opacity = 1.0;
            compilePaintInto(*s.background, node.bounds, bgPath.fill.paint, bgNode.skia);
        } else {
            bgPath.fill.present = true;
            bgPath.fill.paint.kind = SvgXPaintKind::Color;
            bgPath.fill.paint.color = SvgXColor{0, 0, 0, 0};
        }
        bgPath.boundingBox = grp.boundingBox;
        bgPath.absBoundingBox = grp.boundingBox;

        applyPathFxToSkia(s, bgNode.skia);
        if (hasShadow) {
            const double blurPx = std::max(0.0, evalLengthPx(s.shadow->blur, wCtx));
            const double sigma = blurPx * 0.5;
            bgNode.skia.dropShadow = SvgXDropShadow{
                .enabled = true,
                .shadowOnly = !hasBg,
                .dx = evalLengthPx(s.shadow->offsetX, wCtx),
                .dy = evalLengthPx(s.shadow->offsetY, hCtx),
                .sigmaX = sigma,
                .sigmaY = sigma,
                .color = s.shadow->color.toSvgX(),
            };
        }
        bgNode.payload = std::move(bgPath);
        grp.children.push_back(std::move(bgNode));
    }

    // 2. Inner content (optionally clipped to rounded rect)
    SvgXNode contentHolder{};
    SvgXGroup contentGrp{};
    if (clipOverflow) {
        contentHolder.skia.clipRRect = SvgXClipRRect{
            .enabled = true,
            .rect = grp.boundingBox,
            .rx = maxCornerR,
            .ry = maxCornerR,
            .antiAlias = true,
        };
    }

    auto& contentOut = clipOverflow ? contentGrp.children : grp.children;

    if (elem.kind == ElementKind::Text) {
        contentOut.push_back(compileParagraphToSvgX(elem.spans, node.textStyle, node.contentBounds, wCtx));
    } else if (elem.kind == ElementKind::Canvas) {
        if (elem.canvasDrawFn) {
            SvgXGroup canvasGrp{};
            elem.canvasDrawFn(node.contentBounds, canvasGrp);
            SvgXNode canvasNode{};
            applyPathFxToSkia(s, canvasNode.skia);
            canvasNode.payload = std::move(canvasGrp);
            contentOut.push_back(std::move(canvasNode));
        }
    } else if (elem.kind == ElementKind::Progress) {
        const double fillW = node.bounds.widthPx * std::clamp(elem.progressValue01, 0.0, 1.0);
        if (fillW > 0.0) {
            const Paint fg = s.foreground.value_or(Paint(Color{"#3B82F6"}));
            SvgXPath fgPath{};
            fgPath.segments = buildRoundedRectSegments(
                node.bounds.xPx, node.bounds.yPx, fillW, node.bounds.heightPx,
                rTL, rTR, rBR, rBL);
            SvgXNode fgNode{};
            fgPath.fill.present = true;
            fgPath.fill.opacity = 1.0;
            compilePaintInto(fg, LayoutRect{node.bounds.xPx, node.bounds.yPx, fillW, node.bounds.heightPx}, fgPath.fill.paint, fgNode.skia);
            fgNode.payload = std::move(fgPath);
            contentOut.push_back(std::move(fgNode));
        }
    } else if (elem.kind == ElementKind::Svg || elem.kind == ElementKind::Math || elem.kind == ElementKind::TypstBlock) {
        if (node.resolvedSvg && node.resolvedSvg->width > 0.0 && node.resolvedSvg->height > 0.0) {
            const auto fit = computeFitPlacement(
                node.contentBounds,
                node.resolvedSvg->width,
                node.resolvedSvg->height,
                s.imageFit.value_or(ImageFit::Contain));
            SvgXNode wrap{};
            SvgXGroup wrapGrp{};
            wrapGrp.transform = SvgXTransform{
                .sx = fit.sx,
                .ky = 0.0,
                .kx = 0.0,
                .sy = fit.sy,
                .tx = fit.x,
                .ty = fit.y,
            };
            wrapGrp.children.push_back(node.resolvedSvg->root);
            if (fit.needsClip) {
                wrap.skia.clipRRect = SvgXClipRRect{
                    .enabled = true,
                    .rect = SvgXRect{
                        node.contentBounds.xPx,
                        node.contentBounds.yPx,
                        node.contentBounds.rightPx(),
                        node.contentBounds.bottomPx(),
                    },
                    .rx = maxCornerR,
                    .ry = maxCornerR,
                    .antiAlias = true,
                };
            }
            wrap.payload = std::move(wrapGrp);
            contentOut.push_back(std::move(wrap));
        }
    } else if (elem.kind == ElementKind::Image) {
        ImageProbeResult probed = !elem.imageBytes.empty()
                                      ? probeImageBytes(elem.imageBytes, elem.imageKind)
                                      : probeImageFile(elem.imagePath);
        if (probed.valid) {
            const auto fit = computeFitPlacement(
                node.contentBounds,
                probed.widthPx,
                probed.heightPx,
                s.imageFit.value_or(ImageFit::Contain));

            SvgXImage img{};
            img.kind = probed.kind;
            img.visible = true;
            img.width = probed.widthPx * fit.sx;
            img.height = probed.heightPx * fit.sy;
            img.bytes = std::move(probed.bytes);

            SvgXNode imgNode{};
            if (s.samplingFilter.has_value()) {
                imgNode.skia.samplingFilter = *s.samplingFilter;
            }
            imgNode.payload = std::move(img);

            SvgXNode wrap{};
            SvgXGroup wrapGrp{};
            wrapGrp.transform = SvgXTransform{
                .sx = 1.0,
                .ky = 0.0,
                .kx = 0.0,
                .sy = 1.0,
                .tx = fit.x,
                .ty = fit.y,
            };
            wrapGrp.children.push_back(std::move(imgNode));
            if (fit.needsClip) {
                wrap.skia.clipRRect = SvgXClipRRect{
                    .enabled = true,
                    .rect = SvgXRect{
                        node.contentBounds.xPx,
                        node.contentBounds.yPx,
                        node.contentBounds.rightPx(),
                        node.contentBounds.bottomPx(),
                    },
                    .rx = maxCornerR,
                    .ry = maxCornerR,
                    .antiAlias = true,
                };
            }
            wrap.payload = std::move(wrapGrp);
            contentOut.push_back(std::move(wrap));
        }
    } else {
        for (auto& chNode : compiledChildren) {
            contentOut.push_back(std::move(chNode));
        }
    }

    if (clipOverflow) {
        contentHolder.payload = std::move(contentGrp);
        grp.children.push_back(std::move(contentHolder));
    }

    // 3. Border stroke (drawn on top, inset by half stroke width)
    if (hasBorder) {
        const double bw = node.borderWidthPx;
        const double half = bw * 0.5;
        const double bx = node.bounds.xPx + half;
        const double by = node.bounds.yPx + half;
        const double bwInner = std::max(0.0, node.bounds.widthPx - bw);
        const double bhInner = std::max(0.0, node.bounds.heightPx - bw);

        SvgXPath borderPath{};
        borderPath.segments = buildRoundedRectSegments(
            bx, by, bwInner, bhInner,
            std::max(0.0, rTL - half),
            std::max(0.0, rTR - half),
            std::max(0.0, rBR - half),
            std::max(0.0, rBL - half));
        SvgXNode borderNode{};
        borderPath.stroke.present = true;
        borderPath.stroke.width = bw;
        borderPath.stroke.opacity = 1.0;
        borderPath.stroke.dasharray = s.border->dashArrayPx;
        compilePaintInto(s.border->paint, node.bounds, borderPath.stroke.paint, borderNode.skia);
        applyPathFxToSkia(s, borderNode.skia);
        borderNode.payload = std::move(borderPath);
        grp.children.push_back(std::move(borderNode));
    }

    groupNode.payload = std::move(grp);

    // Apply Element-level Write Animation (reusing SvgX2d::write underneath!)
    if (anim.writeAnim.has_value() && anim.writeAnim->first < 0.9999) {
        SvgXDocument subDoc{};
        subDoc.width = config.widthPx;
        subDoc.height = config.heightPx;
        subDoc.root = std::move(groupNode);
        const stucanvas::modeling::SvgX2d written =
            stucanvas::modeling::SvgX2d(std::move(subDoc)).write(anim.writeAnim->first, anim.writeAnim->second);
        groupNode = written.document().root;
        groupNode.id = elem.id;
    }

    // Apply Element-level Morph Animation (reusing SvgX2d::morphTo underneath!)
    if (anim.morphAnim.has_value() && anim.morphAnim->progress01 > 1e-4 && anim.morphAnim->target.dataPtr()) {
        CompileConfig subCfg = config;
        subCfg.widthPx = std::max(1.0, node.bounds.widthPx);
        subCfg.heightPx = std::max(1.0, node.bounds.heightPx);
        SvgXDocument targetDoc = anim.morphAnim->target.toSvgXDocument(subCfg);
        // Offset targetDoc into this node's position
        SvgXNode shiftedTarget{};
        SvgXGroup shiftGrp{};
        shiftGrp.transform = SvgXTransform{.tx = node.bounds.xPx, .ty = node.bounds.yPx};
        shiftGrp.children.push_back(std::move(targetDoc.root));
        shiftedTarget.payload = std::move(shiftGrp);
        targetDoc.width = config.widthPx;
        targetDoc.height = config.heightPx;
        targetDoc.root = std::move(shiftedTarget);

        SvgXDocument srcDoc{};
        srcDoc.width = config.widthPx;
        srcDoc.height = config.heightPx;
        srcDoc.root = std::move(groupNode);

        auto morphCfg = anim.morphAnim->config;
        morphCfg.progress = anim.morphAnim->progress01;
        const stucanvas::modeling::SvgX2d morphed =
            stucanvas::modeling::SvgX2d(std::move(srcDoc)).morphTo(stucanvas::modeling::SvgX2d(std::move(targetDoc)), morphCfg);
        groupNode = morphed.document().root;
        groupNode.id = elem.id;
    }

    // Apply Element-level ClipReveal (wipe/curtain reveal)
    if (anim.clipReveal.has_value() && anim.clipReveal->progress01 < 0.9999) {
        SvgXNode revealWrap{};
        revealWrap.id = elem.id;
        revealWrap.skia.clipRRect = SvgXClipRRect{
            .enabled = true,
            .rect = computeClipRevealRect(node.bounds, *anim.clipReveal),
            .rx = maxCornerR,
            .ry = maxCornerR,
            .antiAlias = true,
        };
        SvgXGroup revealGrp{};
        revealGrp.children.push_back(std::move(groupNode));
        revealWrap.payload = std::move(revealGrp);
        groupNode = std::move(revealWrap);
    }

    subtreeCache().insert(fingerprint, groupNode);
    return {groupNode, fingerprint};
}

} // namespace

void compilePaintInto(const Paint& paint,
                      const LayoutRect& box,
                      SvgXPaint& outPaint,
                      SvgXSkiaAttrs& outSkia) {
    outPaint = SvgXPaint{};
    std::visit(
        [&](const auto& v) {
            using T = std::decay_t<decltype(v)>;
            if constexpr (std::is_same_v<T, std::monostate>) {
                outPaint.kind = SvgXPaintKind::None;
            } else if constexpr (std::is_same_v<T, Color>) {
                outPaint.kind = SvgXPaintKind::Color;
                outPaint.color = v.toSvgX();
            } else if constexpr (std::is_same_v<T, LinearGradient>) {
                outPaint.kind = SvgXPaintKind::LinearGradient;
                const double rad = v.angleDeg * (std::numbers::pi / 180.0);
                const double dx = std::sin(rad);
                const double dy = -std::cos(rad);
                const double halfLen = 0.5 * (std::abs(dx) * box.widthPx + std::abs(dy) * box.heightPx);
                const double cx = box.centerXPx();
                const double cy = box.centerYPx();
                outPaint.x1 = cx - dx * halfLen;
                outPaint.y1 = cy - dy * halfLen;
                outPaint.x2 = cx + dx * halfLen;
                outPaint.y2 = cy + dy * halfLen;
                outPaint.spread = SvgXSpreadMethod::Pad;
                outPaint.stops.reserve(v.stops.size());
                for (const auto& st : v.stops) {
                    outPaint.stops.push_back(SvgXGradientStop{
                        .offset = std::clamp(st.offset, 0.0, 1.0),
                        .color = st.color.toSvgX(),
                    });
                }
            } else if constexpr (std::is_same_v<T, RadialGradient>) {
                outPaint.kind = SvgXPaintKind::RadialGradient;
                outPaint.cx = box.xPx + v.centerXNorm * box.widthPx;
                outPaint.cy = box.yPx + v.centerYNorm * box.heightPx;
                outPaint.fx = outPaint.cx;
                outPaint.fy = outPaint.cy;
                outPaint.r = std::max(0.001, v.radiusNorm * std::max(box.widthPx, box.heightPx));
                outPaint.spread = SvgXSpreadMethod::Pad;
                outPaint.stops.reserve(v.stops.size());
                for (const auto& st : v.stops) {
                    outPaint.stops.push_back(SvgXGradientStop{
                        .offset = std::clamp(st.offset, 0.0, 1.0),
                        .color = st.color.toSvgX(),
                    });
                }
            } else if constexpr (std::is_same_v<T, ConicGradient>) {
                outPaint.kind = SvgXPaintKind::Color;
                outPaint.color = SvgXColor{255, 255, 255, 255};
                SvgXSweepGradient sweep{};
                sweep.enabled = true;
                sweep.cx = box.xPx + v.centerXNorm * box.widthPx;
                sweep.cy = box.yPx + v.centerYNorm * box.heightPx;
                sweep.startAngle = v.startAngleDeg;
                sweep.endAngle = v.endAngleDeg;
                sweep.tileMode = SvgXTileMode::Clamp;
                sweep.stops.reserve(v.stops.size());
                for (const auto& st : v.stops) {
                    sweep.stops.push_back(SvgXGradientStop{
                        .offset = std::clamp(st.offset, 0.0, 1.0),
                        .color = st.color.toSvgX(),
                    });
                }
                outSkia.customShader = std::move(sweep);
            } else if constexpr (std::is_same_v<T, PerlinNoiseSpec>) {
                outPaint.kind = SvgXPaintKind::Color;
                outPaint.color = SvgXColor{255, 255, 255, 255};
                SvgXPerlinNoise noise{};
                noise.enabled = true;
                noise.fractal = v.fractal;
                noise.baseFreqX = std::max(0.0, v.baseFreqX);
                noise.baseFreqY = std::max(0.0, v.baseFreqY);
                noise.numOctaves = std::max<std::int32_t>(1, v.numOctaves);
                noise.seed = v.seed;
                outSkia.customShader = noise;
            } else if constexpr (std::is_same_v<T, SkSLShaderSpec>) {
                outPaint.kind = SvgXPaintKind::Color;
                outPaint.color = SvgXColor{255, 255, 255, 255};
                SvgXSkiaAttrs::SvgXSkSLShader sksl{};
                sksl.source = v.source;
                sksl.uniforms = v.uniforms;
                outSkia.customShader = std::move(sksl);
            }
        },
        paint.value);
}

SvgXDocument compileShadowLayoutToSvgX(const ShadowLayoutData& layout) {
    SvgXDocument doc{};
    doc.width = layout.config.widthPx;
    doc.height = layout.config.heightPx;
    doc.root.payload = SvgXGroup{};

    auto& rootChildren = doc.root.asGroup().children;

    if (layout.config.includeBackgroundRect && layout.config.canvasBackground.a > 0) {
        SvgXPath bg{};
        bg.segments = buildRoundedRectSegments(0.0, 0.0, doc.width, doc.height, 0.0, 0.0, 0.0, 0.0);
        bg.fill.present = true;
        bg.fill.paint.kind = SvgXPaintKind::Color;
        bg.fill.paint.color = layout.config.canvasBackground.toSvgX();

        SvgXNode bgNode{};
        bgNode.id = "__shadow_canvas_bg__";
        bgNode.payload = std::move(bg);
        rootChildren.push_back(std::move(bgNode));
    }

    auto [rootNode, rootHash] = compileSolvedNodeCached(layout.root, layout.config);
    (void)rootHash;
    rootChildren.push_back(std::move(rootNode));
    return doc;
}

} // namespace stucanvas::shadow::detail

namespace stucanvas::shadow {

ShadowCacheStats shadowCacheStats() noexcept {
    return detail::subtreeCache().stats();
}

void clearShadowCache() noexcept {
    detail::subtreeCache().clear();
}

} // namespace stucanvas::shadow
