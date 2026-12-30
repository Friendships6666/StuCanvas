module;

#include "detail_reflect_hash.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

module stucanvas.shadow;

#include "stucanvas.shadow.internal.h"

namespace stucanvas::shadow::detail {

namespace {

constexpr double kUnconstrained = 1e9;

struct MeasureCacheKey {
    std::uintptr_t elemPtr{0};
    double wrapLimit{};
    std::array<std::uint64_t, 2> styleAndContext{};

    bool operator==(const MeasureCacheKey&) const = default;
};

struct LayoutKey {
    std::uintptr_t element;
    double originX, originY;
    std::optional<double> definiteW, definiteH;
    double availW, availH;
    std::array<std::uint64_t, 2> inherited;
    bool operator==(const LayoutKey&) const = default;
};

struct MeasureCache {
    std::unordered_map<MeasureCacheKey, TextMeasureResult, stucanvas::reflect::ReflectStdHash<MeasureCacheKey>> text;
    std::unordered_map<LayoutKey, SolvedNode, stucanvas::reflect::ReflectStdHash<LayoutKey>> layouts;
};

double clampDimension(double value,
                      std::optional<double> minVal,
                      std::optional<double> maxVal) noexcept {
    double out = std::max(0.0, std::isfinite(value) ? value : 0.0);
    if (maxVal.has_value()) {
        out = std::min(out, std::max(0.0, *maxVal));
    }
    if (minVal.has_value()) {
        out = std::max(out, std::max(0.0, *minVal));
    }
    return out;
}

ResolvedTextStyle resolveTextStyle(const StyleData& style,
                                   const ResolvedTextStyle& parent,
                                   const ResolvedLengthContext& ctx) {
    ResolvedTextStyle out = parent;
    if (style.fontFamilies.has_value() && !style.fontFamilies->empty()) {
        out.fontFamilies = *style.fontFamilies;
    }
    if (style.fontSize.has_value() && !style.fontSize->isAuto()) {
        ResolvedLengthContext fontCtx = ctx;
        fontCtx.parentPx = parent.fontSizePx;
        fontCtx.fontSizePx = parent.fontSizePx;
        out.fontSizePx = std::max(1.0, evalLengthPx(*style.fontSize, fontCtx));
    }
    if (style.fontWeight.has_value()) out.fontWeight = *style.fontWeight;
    if (style.fontSlant.has_value()) out.fontSlant = *style.fontSlant;
    if (style.lineHeight.has_value()) out.lineHeight = *style.lineHeight;
    if (style.letterSpacing.has_value() && !style.letterSpacing->isAuto()) {
        ResolvedLengthContext lsCtx = ctx;
        lsCtx.fontSizePx = out.fontSizePx;
        out.letterSpacingPx = evalLengthPx(*style.letterSpacing, lsCtx);
    }
    if (style.color.has_value()) out.color = *style.color;
    if (style.textAlign.has_value()) out.textAlign = *style.textAlign;
    if (style.maxLines.has_value()) out.maxLines = *style.maxLines;
    if (style.textOverflow.has_value()) out.textOverflow = *style.textOverflow;
    if (style.textDecoration.has_value()) out.decoration = *style.textDecoration;
    if (style.textFill.has_value()) out.textFill = *style.textFill;
    if (style.textStroke.has_value()) out.textStroke = *style.textStroke;
    if (style.textShadow.has_value()) out.textShadow = *style.textShadow;
    return out;
}

struct BoxEdgesPx {
    double top{0.0};
    double right{0.0};
    double bottom{0.0};
    double left{0.0};

    [[nodiscard]] double horizontal() const noexcept { return left + right; }
    [[nodiscard]] double vertical() const noexcept { return top + bottom; }
};

BoxEdgesPx resolvePadding(const StyleData& s, const ResolvedLengthContext& wCtx, const ResolvedLengthContext& hCtx) noexcept {
    BoxEdgesPx e{};
    if (s.paddingTop) e.top = std::max(0.0, evalLengthPx(*s.paddingTop, hCtx));
    if (s.paddingRight) e.right = std::max(0.0, evalLengthPx(*s.paddingRight, wCtx));
    if (s.paddingBottom) e.bottom = std::max(0.0, evalLengthPx(*s.paddingBottom, hCtx));
    if (s.paddingLeft) e.left = std::max(0.0, evalLengthPx(*s.paddingLeft, wCtx));
    return e;
}

BoxEdgesPx resolveMargin(const StyleData& s, const ResolvedLengthContext& wCtx, const ResolvedLengthContext& hCtx) noexcept {
    BoxEdgesPx e{};
    if (s.marginTop) e.top = evalLengthPx(*s.marginTop, hCtx);
    if (s.marginRight) e.right = evalLengthPx(*s.marginRight, wCtx);
    if (s.marginBottom) e.bottom = evalLengthPx(*s.marginBottom, hCtx);
    if (s.marginLeft) e.left = evalLengthPx(*s.marginLeft, wCtx);
    return e;
}

double resolveBorderWidth(const StyleData& s, const ResolvedLengthContext& wCtx) noexcept {
    if (!s.border.has_value() || s.border->paint.isNone()) return 0.0;
    return std::max(0.0, evalLengthPx(s.border->width, wCtx));
}

void offsetSubtree(SolvedNode& node, double dx, double dy) noexcept {
    node.bounds.xPx += dx;
    node.bounds.yPx += dy;
    node.contentBounds.xPx += dx;
    node.contentBounds.yPx += dy;
    for (auto& c : node.children) {
        offsetSubtree(c, dx, dy);
    }
}

std::string formatHexRgbaForTypst(Color c) {
    return std::format("#{:02x}{:02x}{:02x}{:02x}", c.r, c.g, c.b, c.a);
}

void collectOutlinePathsRecursive(const stucanvas::svgx::SvgXNode& node,
                                  std::vector<stucanvas::svgx::SvgXNode>& outPaths,
                                  double& minX,
                                  double& minY,
                                  double& maxX,
                                  double& maxY,
                                  bool& hasBounds) {
    if (const auto* grp = std::get_if<stucanvas::svgx::SvgXGroup>(&node.payload)) {
        for (const auto& child : grp->children) {
            collectOutlinePathsRecursive(child, outPaths, minX, minY, maxX, maxY, hasBounds);
        }
        return;
    }
    if (const auto* path = std::get_if<stucanvas::svgx::SvgXPath>(&node.payload)) {
        if (!path->visible || path->segments.empty()) {
            return;
        }
        const auto& bb = (path->absStrokeBoundingBox.maxX > path->absStrokeBoundingBox.minX ||
                          path->absStrokeBoundingBox.maxY > path->absStrokeBoundingBox.minY)
                             ? path->absStrokeBoundingBox
                             : path->absBoundingBox;
        if (bb.maxX > bb.minX || bb.maxY > bb.minY) {
            if (!hasBounds) {
                minX = bb.minX; minY = bb.minY; maxX = bb.maxX; maxY = bb.maxY;
                hasBounds = true;
            } else {
                minX = std::min(minX, bb.minX);
                minY = std::min(minY, bb.minY);
                maxX = std::max(maxX, bb.maxX);
                maxY = std::max(maxY, bb.maxY);
            }
        }
        outPaths.push_back(node);
    }
}

stucanvas::svgx::SvgXDocument extractTightOutlinesFromSvgX(const stucanvas::svgx::SvgXDocument& raw) {
    std::vector<stucanvas::svgx::SvgXNode> paths;
    double minX = 0.0, minY = 0.0, maxX = 0.0, maxY = 0.0;
    bool hasBounds = false;
    collectOutlinePathsRecursive(raw.root, paths, minX, minY, maxX, maxY, hasBounds);
    if (!hasBounds || paths.empty()) {
        return raw;
    }

    constexpr double kPad = 1.0;
    const double shiftX = -minX + kPad;
    const double shiftY = -minY + kPad;
    const double tightW = std::max(1.0, (maxX - minX) + 2.0 * kPad);
    const double tightH = std::max(1.0, (maxY - minY) + 2.0 * kPad);

    stucanvas::svgx::SvgXGroup rootGrp{};
    rootGrp.children.reserve(paths.size());
    for (auto& n : paths) {
        const auto m = n.absTransform;
        auto applyAffine = [&](double& x, double& y) {
            const double nx = m.sx * x + m.kx * y + m.tx + shiftX;
            const double ny = m.ky * x + m.sy * y + m.ty + shiftY;
            x = nx;
            y = ny;
        };
        if (auto* p = std::get_if<stucanvas::svgx::SvgXPath>(&n.payload)) {
            for (auto& seg : p->segments) {
                switch (seg.verb) {
                    case stucanvas::svgx::SvgXPathVerb::MoveTo:
                    case stucanvas::svgx::SvgXPathVerb::LineTo:
                        applyAffine(seg.x0, seg.y0);
                        break;
                    case stucanvas::svgx::SvgXPathVerb::QuadTo:
                    case stucanvas::svgx::SvgXPathVerb::ConicTo:
                        applyAffine(seg.x0, seg.y0);
                        applyAffine(seg.x1, seg.y1);
                        break;
                    case stucanvas::svgx::SvgXPathVerb::CubicTo:
                        applyAffine(seg.x0, seg.y0);
                        applyAffine(seg.x1, seg.y1);
                        applyAffine(seg.x2, seg.y2);
                        break;
                    case stucanvas::svgx::SvgXPathVerb::Close:
                        break;
                }
            }
            p->absBoundingBox.minX += shiftX;
            p->absBoundingBox.maxX += shiftX;
            p->absBoundingBox.minY += shiftY;
            p->absBoundingBox.maxY += shiftY;
            p->absStrokeBoundingBox.minX += shiftX;
            p->absStrokeBoundingBox.maxX += shiftX;
            p->absStrokeBoundingBox.minY += shiftY;
            p->absStrokeBoundingBox.maxY += shiftY;
            p->boundingBox = p->absBoundingBox;
            p->strokeBoundingBox = p->absStrokeBoundingBox;
        }
        n.absTransform = {};
        rootGrp.children.push_back(std::move(n));
    }

    stucanvas::svgx::SvgXDocument out{};
    out.width = tightW;
    out.height = tightH;
    out.root.id = "shadow-typst-math-outlines";
    out.root.payload = std::move(rootGrp);
    return out;
}

std::shared_ptr<stucanvas::svgx::SvgXDocument> resolveTypstMath(std::string_view typstMathExpr,
                                                                      double fontSizePx,
                                                                      Color color,
                                                                      bool inlineMode) {
    // Compile on a fixed 1:1 pt-to-px canvas so Typst never stretches or clips the formula,
    // then extractTightOutlinesFromSvgX crops tightly around the actual glyph outlines.
    constexpr double kCanvasW = 2048.0;
    constexpr double kCanvasH = 512.0;
    const double typstSizePt = std::max(8.0, fontSizePx);
    const std::string source = inlineMode
        ? std::format(
              "#set page(width: {:.0f}pt, height: {:.0f}pt, margin: 4pt, fill: none)\n"
              "#set text(fill: rgb(\"{}\"), size: {:.2f}pt)\n"
              "${}$\n",
              kCanvasW,
              kCanvasH,
              formatHexRgbaForTypst(color),
              typstSizePt,
              typstMathExpr)
        : std::format(
              "#set page(width: {:.0f}pt, height: {:.0f}pt, margin: 4pt, fill: none)\n"
              "#set text(fill: rgb(\"{}\"), size: {:.2f}pt)\n"
              "$ {} $\n",
              kCanvasW,
              kCanvasH,
              formatHexRgbaForTypst(color),
              typstSizePt,
              typstMathExpr);

    const auto rawDoc = stucanvas::svgx::createSVGXFromTypstString({
        .typstUtf8 = source,
        .targetCanvasRect = {.maxX = kCanvasW, .maxY = kCanvasH},
    });
    return std::make_shared<stucanvas::svgx::SvgXDocument>(extractTightOutlinesFromSvgX(rawDoc));
}

std::shared_ptr<stucanvas::svgx::SvgXDocument> resolveTypstElement(const ElementData& elem,
                                                                   const ResolvedTextStyle& ts,
                                                                   double availW,
                                                                   double availH) {
    if (elem.kind == ElementKind::Math) {
        return resolveTypstMath(elem.typstSource, ts.fontSizePx, ts.color, elem.mathInline);
    }

    const double maxX = (availW > 0.0 && availW < kUnconstrained * 0.5) ? availW : 0.0;
    const double maxY = (availH > 0.0 && availH < kUnconstrained * 0.5) ? availH : 0.0;
    auto doc = stucanvas::svgx::createSVGXFromTypstString({
        .typstUtf8 = elem.typstSource,
        .targetCanvasRect = {
            .maxX = maxX,
            .maxY = maxY,
        },
    });
    return std::make_shared<stucanvas::svgx::SvgXDocument>(std::move(doc));
}

// Forward declaration
SolvedNode layoutNode(const std::shared_ptr<const ElementData>& elem,
                      double originX,
                      double originY,
                      std::optional<double> definiteW,
                      std::optional<double> definiteH,
                      double availW,
                      double availH,
                      const ResolvedTextStyle& parentTextStyle,
                      const CompileConfig& config,
                      MeasureCache& measureCache);

void layoutAbsoluteChildren(const ElementData& elem,
                            SolvedNode& out,
                            double padW,
                            double padH,
                            const ResolvedLengthContext& wCtx,
                            const ResolvedLengthContext& hCtx,
                            const ResolvedTextStyle& ts,
                            const CompileConfig& config,
                            MeasureCache& measureCache) {
    ResolvedLengthContext absWCtx = wCtx;
    absWCtx.parentPx = padW;
    ResolvedLengthContext absHCtx = hCtx;
    absHCtx.parentPx = padH;

    for (const auto& childEl : elem.children) {
        if (!childEl.dataPtr()) continue;
        const auto& cs = childEl.dataPtr()->style;
        if (cs.position.value_or(PositionMode::Relative) != PositionMode::Absolute) {
            continue;
        }
        if (cs.display.value_or(Display::Flex) == Display::None) {
            continue;
        }

        const auto leftOpt = evalOptionalLengthPx(cs.insetLeft, absWCtx);
        const auto rightOpt = evalOptionalLengthPx(cs.insetRight, absWCtx);
        const auto topOpt = evalOptionalLengthPx(cs.insetTop, absHCtx);
        const auto bottomOpt = evalOptionalLengthPx(cs.insetBottom, absHCtx);

        std::optional<double> childDefW = evalOptionalLengthPx(cs.width, absWCtx);
        std::optional<double> childDefH = evalOptionalLengthPx(cs.height, absHCtx);
        if (!childDefW.has_value() && leftOpt.has_value() && rightOpt.has_value()) {
            childDefW = std::max(0.0, padW - *leftOpt - *rightOpt);
        }
        if (!childDefH.has_value() && topOpt.has_value() && bottomOpt.has_value()) {
            childDefH = std::max(0.0, padH - *topOpt - *bottomOpt);
        }

        SolvedNode childSolved = layoutNode(childEl.dataPtr(),
                                            0.0,
                                            0.0,
                                            childDefW,
                                            childDefH,
                                            padW,
                                            padH,
                                            ts,
                                            config,
                                            measureCache);

        double cx = out.bounds.xPx + out.borderWidthPx;
        double cy = out.bounds.yPx + out.borderWidthPx;
        if (leftOpt.has_value()) {
            cx += *leftOpt;
        } else if (rightOpt.has_value()) {
            cx += padW - *rightOpt - childSolved.bounds.widthPx;
        }
        if (topOpt.has_value()) {
            cy += *topOpt;
        } else if (bottomOpt.has_value()) {
            cy += padH - *bottomOpt - childSolved.bounds.heightPx;
        }
        offsetSubtree(childSolved, cx, cy);
        out.children.push_back(std::move(childSolved));
    }
}

SolvedNode solveNode(const std::shared_ptr<const ElementData>& elem,
                      double originX,
                      double originY,
                      std::optional<double> definiteW,
                      std::optional<double> definiteH,
                      double availW,
                      double availH,
                      const ResolvedTextStyle& parentTextStyle,
                      const CompileConfig& config,
                      MeasureCache& measureCache);

SolvedNode layoutNode(const std::shared_ptr<const ElementData>& elem,
                      double originX,
                      double originY,
                      std::optional<double> definiteW,
                      std::optional<double> definiteH,
                      double availW,
                      double availH,
                      const ResolvedTextStyle& parentTextStyle,
                      const CompileConfig& config,
                      MeasureCache& measureCache) {
    // A solve owns its config and immutable element tree. Reuse exact subproblems
    // reached through different flex probe paths, without merging different constraints.
    auto solve = [&] {
        return solveNode(elem, originX, originY, definiteW, definiteH, availW, availH,
                         parentTextStyle, config, measureCache);
    };
    if (!elem || elem->children.empty()) return solve();
    const LayoutKey key{reinterpret_cast<std::uintptr_t>(elem.get()), originX, originY,
                        definiteW, definiteH, availW, availH, measureStyleKey(parentTextStyle, {
                            .parentPx=availW, .fontSizePx=parentTextStyle.fontSizePx,
                            .rootFontSizePx=config.rootFontSizePx, .viewportWidthPx=config.widthPx,
                            .viewportHeightPx=config.heightPx})};
    if (auto it=measureCache.layouts.find(key); it!=measureCache.layouts.end()) return it->second;
    auto solved = solve();
    measureCache.layouts.emplace(key, solved);
    return solved;
}

SolvedNode solveNode(const std::shared_ptr<const ElementData>& elem,
                      double originX,
                      double originY,
                      std::optional<double> definiteW,
                      std::optional<double> definiteH,
                      double availW,
                      double availH,
                      const ResolvedTextStyle& parentTextStyle,
                      const CompileConfig& config,
                      MeasureCache& measureCache) {
    SolvedNode out{};
    out.element = elem;
    if (!elem) {
        return out;
    }

    const StyleData& s = elem->style;
    if (s.display.value_or(Display::Flex) == Display::None) {
        out.bounds = LayoutRect{originX, originY, 0.0, 0.0};
        out.contentBounds = out.bounds;
        return out;
    }

    const double safeAvailW = (std::isfinite(availW) && availW >= 0.0) ? availW : config.widthPx;
    const double safeAvailH = (std::isfinite(availH) && availH >= 0.0) ? availH : config.heightPx;

    ResolvedLengthContext baseCtx{
        .parentPx = safeAvailW,
        .fontSizePx = parentTextStyle.fontSizePx,
        .rootFontSizePx = config.rootFontSizePx,
        .viewportWidthPx = config.widthPx,
        .viewportHeightPx = config.heightPx,
    };

    out.textStyle = resolveTextStyle(s, parentTextStyle, baseCtx);

    ResolvedLengthContext wCtx = baseCtx;
    wCtx.parentPx = safeAvailW;
    wCtx.fontSizePx = out.textStyle.fontSizePx;

    ResolvedLengthContext hCtx = baseCtx;
    hCtx.parentPx = safeAvailH;
    hCtx.fontSizePx = out.textStyle.fontSizePx;

    const BoxEdgesPx pad = resolvePadding(s, wCtx, hCtx);
    const double borderW = resolveBorderWidth(s, wCtx);
    out.paddingTopPx = pad.top;
    out.paddingRightPx = pad.right;
    out.paddingBottomPx = pad.bottom;
    out.paddingLeftPx = pad.left;
    out.borderWidthPx = borderW;

    const double chromeW = pad.horizontal() + borderW * 2.0;
    const double chromeH = pad.vertical() + borderW * 2.0;

    const auto minW = evalOptionalLengthPx(s.minWidth, wCtx);
    const auto maxW = evalOptionalLengthPx(s.maxWidth, wCtx);
    const auto minH = evalOptionalLengthPx(s.minHeight, hCtx);
    const auto maxH = evalOptionalLengthPx(s.maxHeight, hCtx);

    std::optional<double> targetW = definiteW.has_value() ? definiteW : evalOptionalLengthPx(s.width, wCtx);
    std::optional<double> targetH = definiteH.has_value() ? definiteH : evalOptionalLengthPx(s.height, hCtx);

    if (targetW.has_value()) {
        targetW = clampDimension(*targetW, minW, maxW);
    }
    if (targetH.has_value()) {
        targetH = clampDimension(*targetH, minH, maxH);
    }

    if (s.aspectRatio.has_value() && *s.aspectRatio > 0.0) {
        if (targetW.has_value() && !targetH.has_value()) {
            targetH = clampDimension(*targetW / *s.aspectRatio, minH, maxH);
        } else if (!targetW.has_value() && targetH.has_value()) {
            targetW = clampDimension(*targetH * *s.aspectRatio, minW, maxW);
        }
    }

    const double contentAvailW = targetW.has_value()
                                     ? std::max(0.0, *targetW - chromeW)
                                     : std::max(0.0, (maxW.has_value() ? std::min(safeAvailW, *maxW) : safeAvailW) - chromeW);
    const double contentAvailH = targetH.has_value()
                                     ? std::max(0.0, *targetH - chromeH)
                                     : std::max(0.0, (maxH.has_value() ? std::min(safeAvailH, *maxH) : safeAvailH) - chromeH);

    double resolvedW = targetW.value_or(chromeW);
    double resolvedH = targetH.value_or(chromeH);

    // =====================================================================
    // Leaf Element Kinds: Text, Spacer, Progress, Svg, Image, Math/Typst
    // =====================================================================

    if (elem->kind == ElementKind::Text) {
        const double wrapLimit = (targetW.has_value() || maxW.has_value() || safeAvailW < kUnconstrained * 0.5)
                                     ? contentAvailW
                                     : kUnconstrained;
        const MeasureCacheKey cacheKey{
            .elemPtr = reinterpret_cast<std::uintptr_t>(elem.get()),
            .wrapLimit = wrapLimit,
            .styleAndContext = measureStyleKey(out.textStyle, wCtx),
        };
        TextMeasureResult measured{};
        if (auto it = measureCache.text.find(cacheKey); it != measureCache.text.end()) {
            measured = it->second;
        } else {
            measured = measureParagraphNative(elem->spans, out.textStyle, wrapLimit, wCtx);
            measureCache.text.emplace(cacheKey, measured);
        }
        out.intrinsicWidthPx = measured.maxIntrinsicWidthPx;
        out.intrinsicHeightPx = measured.heightPx;
        resolvedW = targetW.value_or(clampDimension(measured.widthPx + chromeW, minW, maxW));
        resolvedH = targetH.value_or(clampDimension(measured.heightPx + chromeH, minH, maxH));
        out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
        out.contentBounds = LayoutRect{
            originX + borderW + pad.left,
            originY + borderW + pad.top,
            std::max(0.0, resolvedW - chromeW),
            std::max(0.0, resolvedH - chromeH),
        };
        return out;
    }

    if (elem->kind == ElementKind::Canvas) {
        resolvedW = targetW.value_or(clampDimension(safeAvailW, minW, maxW));
        resolvedH = targetH.value_or(clampDimension(0.0, minH, maxH));
        out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
        out.contentBounds = LayoutRect{
            originX + borderW + pad.left,
            originY + borderW + pad.top,
            std::max(0.0, resolvedW - chromeW),
            std::max(0.0, resolvedH - chromeH),
        };
        return out;
    }

    if (elem->kind == ElementKind::Spacer) {
        resolvedW = targetW.value_or(clampDimension(0.0, minW, maxW));
        resolvedH = targetH.value_or(clampDimension(0.0, minH, maxH));
        out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
        out.contentBounds = out.bounds;
        return out;
    }

    if (elem->kind == ElementKind::Progress) {
        resolvedW = targetW.value_or(clampDimension(safeAvailW, minW, maxW));
        resolvedH = targetH.value_or(clampDimension(8.0, minH, maxH));
        out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
        out.contentBounds = LayoutRect{
            originX + borderW + pad.left,
            originY + borderW + pad.top,
            std::max(0.0, resolvedW - chromeW),
            std::max(0.0, resolvedH - chromeH),
        };
        return out;
    }

    if (elem->kind == ElementKind::Svg || elem->kind == ElementKind::Math || elem->kind == ElementKind::TypstBlock) {
        if (elem->kind == ElementKind::Svg) {
            out.resolvedSvg = elem->svgDoc;
        } else {
            out.resolvedSvg = resolveTypstElement(*elem, out.textStyle, contentAvailW, contentAvailH);
        }
        const double natW = (out.resolvedSvg && out.resolvedSvg->width > 0.0) ? out.resolvedSvg->width : 0.0;
        const double natH = (out.resolvedSvg && out.resolvedSvg->height > 0.0) ? out.resolvedSvg->height : 0.0;
        out.intrinsicWidthPx = natW;
        out.intrinsicHeightPx = natH;

        if (!targetW.has_value() && !targetH.has_value()) {
            resolvedW = clampDimension(natW + chromeW, minW, maxW);
            resolvedH = clampDimension(natH + chromeH, minH, maxH);
        } else if (targetW.has_value() && !targetH.has_value()) {
            const double cw = std::max(0.0, *targetW - chromeW);
            const double ch = (natW > 0.0) ? (cw * (natH / natW)) : 0.0;
            resolvedW = *targetW;
            resolvedH = clampDimension(ch + chromeH, minH, maxH);
        } else if (!targetW.has_value() && targetH.has_value()) {
            const double ch = std::max(0.0, *targetH - chromeH);
            const double cw = (natH > 0.0) ? (ch * (natW / natH)) : 0.0;
            resolvedW = clampDimension(cw + chromeW, minW, maxW);
            resolvedH = *targetH;
        } else {
            resolvedW = *targetW;
            resolvedH = *targetH;
        }

        out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
        out.contentBounds = LayoutRect{
            originX + borderW + pad.left,
            originY + borderW + pad.top,
            std::max(0.0, resolvedW - chromeW),
            std::max(0.0, resolvedH - chromeH),
        };
        return out;
    }

    if (elem->kind == ElementKind::Image) {
        auto probed = std::make_shared<ImageProbeResult>(!elem->imageBytes.empty()
                                                             ? probeImageBytes(elem->imageBytes, elem->imageKind)
                                                             : probeImageFile(elem->imagePath));
        out.resolvedImage = probed;
        out.intrinsicWidthPx = probed->widthPx;
        out.intrinsicHeightPx = probed->heightPx;
        const double natW = probed->widthPx;
        const double natH = probed->heightPx;

        if (!targetW.has_value() && !targetH.has_value()) {
            resolvedW = clampDimension(natW + chromeW, minW, maxW);
            resolvedH = clampDimension(natH + chromeH, minH, maxH);
        } else if (targetW.has_value() && !targetH.has_value()) {
            const double cw = std::max(0.0, *targetW - chromeW);
            const double ch = (natW > 0.0) ? (cw * (natH / natW)) : 0.0;
            resolvedW = *targetW;
            resolvedH = clampDimension(ch + chromeH, minH, maxH);
        } else if (!targetW.has_value() && targetH.has_value()) {
            const double ch = std::max(0.0, *targetH - chromeH);
            const double cw = (natH > 0.0) ? (ch * (natW / natH)) : 0.0;
            resolvedW = clampDimension(cw + chromeW, minW, maxW);
            resolvedH = *targetH;
        } else {
            resolvedW = *targetW;
            resolvedH = *targetH;
        }

        out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
        out.contentBounds = LayoutRect{
            originX + borderW + pad.left,
            originY + borderW + pad.top,
            std::max(0.0, resolvedW - chromeW),
            std::max(0.0, resolvedH - chromeH),
        };
        return out;
    }

    // =====================================================================
    // Container Kinds: Stack, Grid, Flex (Row/Column)
    // =====================================================================

    const Display displayMode = s.display.value_or(Display::Flex);

    // Collect in-flow children
    std::vector<std::shared_ptr<const ElementData>> flowChildren;
    flowChildren.reserve(elem->children.size());
    for (const auto& c : elem->children) {
        if (!c.dataPtr()) continue;
        const auto& cs = c.dataPtr()->style;
        if (cs.display.value_or(Display::Flex) == Display::None) continue;
        if (cs.position.value_or(PositionMode::Relative) == PositionMode::Absolute) continue;
        flowChildren.push_back(c.dataPtr());
    }

    ResolvedLengthContext childWCtx = wCtx;
    childWCtx.parentPx = contentAvailW;
    ResolvedLengthContext childHCtx = hCtx;
    childHCtx.parentPx = contentAvailH;

    // ---------------------------------------------------------------------
    // 1. Display::Stack (overlay)
    // ---------------------------------------------------------------------
    if (displayMode == Display::Stack) {
        std::vector<SolvedNode> measured;
        measured.reserve(flowChildren.size());
        double maxChildW = 0.0;
        double maxChildH = 0.0;

        for (const auto& ch : flowChildren) {
            const BoxEdgesPx cm = resolveMargin(ch->style, childWCtx, childHCtx);
            const Align al = (ch->style.alignSelf.has_value() && *ch->style.alignSelf != Align::Auto)
                                 ? *ch->style.alignSelf
                                 : s.align.value_or(Align::Stretch);
            std::optional<double> cw = evalOptionalLengthPx(ch->style.width, childWCtx);
            std::optional<double> chH = evalOptionalLengthPx(ch->style.height, childHCtx);
            if (al == Align::Stretch && targetW.has_value() && !cw.has_value()) {
                cw = std::max(0.0, contentAvailW - cm.horizontal());
            }
            if (al == Align::Stretch && targetH.has_value() && !chH.has_value()) {
                chH = std::max(0.0, contentAvailH - cm.vertical());
            }

            SolvedNode sn = layoutNode(ch,
                                       0.0,
                                       0.0,
                                       cw,
                                       chH,
                                       std::max(0.0, contentAvailW - cm.horizontal()),
                                       std::max(0.0, contentAvailH - cm.vertical()),
                                       out.textStyle,
                                       config,
                                       measureCache);
            maxChildW = std::max(maxChildW, sn.bounds.widthPx + cm.horizontal());
            maxChildH = std::max(maxChildH, sn.bounds.heightPx + cm.vertical());
            measured.push_back(std::move(sn));
        }

        resolvedW = targetW.value_or(clampDimension(maxChildW + chromeW, minW, maxW));
        resolvedH = targetH.value_or(clampDimension(maxChildH + chromeH, minH, maxH));
        out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
        out.contentBounds = LayoutRect{
            originX + borderW + pad.left,
            originY + borderW + pad.top,
            std::max(0.0, resolvedW - chromeW),
            std::max(0.0, resolvedH - chromeH),
        };

        for (std::size_t i = 0; i < measured.size(); ++i) {
            const auto& ch = flowChildren[i];
            const BoxEdgesPx cm = resolveMargin(ch->style, childWCtx, childHCtx);
            const Align al = (ch->style.alignSelf.has_value() && *ch->style.alignSelf != Align::Auto)
                                 ? *ch->style.alignSelf
                                 : s.align.value_or(Align::Stretch);
            double x = out.contentBounds.xPx + cm.left;
            double y = out.contentBounds.yPx + cm.top;
            if (al == Align::Center) {
                x = out.contentBounds.xPx + (out.contentBounds.widthPx - measured[i].bounds.widthPx) * 0.5;
                y = out.contentBounds.yPx + (out.contentBounds.heightPx - measured[i].bounds.heightPx) * 0.5;
            } else if (al == Align::End) {
                x = out.contentBounds.rightPx() - cm.right - measured[i].bounds.widthPx;
                y = out.contentBounds.bottomPx() - cm.bottom - measured[i].bounds.heightPx;
            }
            offsetSubtree(measured[i], x, y);
            out.children.push_back(std::move(measured[i]));
        }

        layoutAbsoluteChildren(*elem, out, resolvedW - borderW * 2.0, resolvedH - borderW * 2.0, wCtx, hCtx, out.textStyle, config, measureCache);
        return out;
    }

    // ---------------------------------------------------------------------
    // 1b. Display::Table (HTML auto-column aligned table)
    // ---------------------------------------------------------------------
    if (displayMode == Display::Table) {
        std::size_t numCols = 0;
        for (const auto& row : flowChildren) {
            numCols = std::max(numCols, row->children.size());
        }
        if (numCols == 0) {
            resolvedW = targetW.value_or(clampDimension(chromeW, minW, maxW));
            resolvedH = targetH.value_or(clampDimension(chromeH, minH, maxH));
            out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
            out.contentBounds = LayoutRect{originX + borderW + pad.left, originY + borderW + pad.top, std::max(0.0, resolvedW - chromeW), std::max(0.0, resolvedH - chromeH)};
            return out;
        }

        std::vector<double> colW(numCols, 0.0);
        for (const auto& row : flowChildren) {
            for (std::size_t c = 0; c < row->children.size(); ++c) {
                const auto& cellPtr = row->children[c].dataPtr();
                if (!cellPtr) continue;
                SolvedNode probe = layoutNode(cellPtr, 0.0, 0.0, std::nullopt, std::nullopt, contentAvailW, contentAvailH, out.textStyle, config, measureCache);
                colW[c] = std::max(colW[c], probe.bounds.widthPx);
            }
        }

        double sumColW = 0.0;
        for (double w : colW) sumColW += w;
        const double targetContentW = targetW.has_value() ? contentAvailW : std::min(contentAvailW, sumColW);
        if (sumColW > 0.0 && std::abs(targetContentW - sumColW) > 0.5) {
            const double ratio = targetContentW / sumColW;
            for (double& w : colW) w *= ratio;
            sumColW = targetContentW;
        }

        double curY = originY + borderW + pad.top;
        const double startX = originX + borderW + pad.left;
        std::vector<SolvedNode> solvedRows;
        solvedRows.reserve(flowChildren.size());

        for (const auto& row : flowChildren) {
            SolvedNode rowNode{};
            rowNode.element = row;
            rowNode.textStyle = resolveTextStyle(row->style, out.textStyle, wCtx);

            double rowH = 0.0;
            std::vector<SolvedNode> cells;
            cells.reserve(row->children.size());
            double cx = startX;
            for (std::size_t c = 0; c < row->children.size(); ++c) {
                const auto& cellPtr = row->children[c].dataPtr();
                if (!cellPtr) {
                    cx += colW[c];
                    continue;
                }
                SolvedNode cellSolved = layoutNode(cellPtr, cx, curY, colW[c], std::nullopt, colW[c], contentAvailH, rowNode.textStyle, config, measureCache);
                rowH = std::max(rowH, cellSolved.bounds.heightPx);
                cells.push_back(std::move(cellSolved));
                cx += colW[c];
            }
            for (auto& cell : cells) {
                cell.bounds.heightPx = rowH;
            }
            rowNode.bounds = LayoutRect{startX, curY, sumColW, rowH};
            rowNode.contentBounds = rowNode.bounds;
            rowNode.children = std::move(cells);
            solvedRows.push_back(std::move(rowNode));
            curY += rowH;
        }

        const double totalH = curY - (originY + borderW + pad.top);
        resolvedW = targetW.value_or(clampDimension(sumColW + chromeW, minW, maxW));
        resolvedH = targetH.value_or(clampDimension(totalH + chromeH, minH, maxH));
        out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
        out.contentBounds = LayoutRect{startX, originY + borderW + pad.top, std::max(0.0, resolvedW - chromeW), std::max(0.0, resolvedH - chromeH)};
        out.children = std::move(solvedRows);
        return out;
    }

    // ---------------------------------------------------------------------
    // 2. Display::Grid
    // ---------------------------------------------------------------------
    if (displayMode == Display::Grid) {
        const double colGapPx = s.columnGap ? std::max(0.0, evalLengthPx(*s.columnGap, childWCtx)) : 0.0;
        const double rowGapPx = s.rowGap ? std::max(0.0, evalLengthPx(*s.rowGap, childHCtx)) : 0.0;

        std::vector<TrackSize> colTracks = s.gridColumns.value_or(std::vector<TrackSize>{TrackSize::fraction(1.0)});
        if (colTracks.empty()) {
            colTracks.push_back(TrackSize::fraction(1.0));
        }
        const std::size_t numCols = colTracks.size();

        struct GridPlacement {
            std::size_t childIdx{0};
            std::size_t col{0};
            std::size_t row{0};
            std::size_t colSpan{1};
            std::size_t rowSpan{1};
        };

        std::vector<GridPlacement> placements;
        placements.reserve(flowChildren.size());
        std::vector<std::vector<bool>> occupied;
        auto ensureRow = [&](std::size_t r) {
            if (occupied.size() <= r) {
                occupied.resize(r + 1, std::vector<bool>(numCols, false));
            }
        };
        auto isFree = [&](std::size_t r, std::size_t c, std::size_t rs, std::size_t cs) {
            if (c + cs > numCols) return false;
            ensureRow(r + rs - 1);
            for (std::size_t rr = r; rr < r + rs; ++rr) {
                for (std::size_t cc = c; cc < c + cs; ++cc) {
                    if (occupied[rr][cc]) return false;
                }
            }
            return true;
        };
        auto markUsed = [&](std::size_t r, std::size_t c, std::size_t rs, std::size_t cs) {
            ensureRow(r + rs - 1);
            for (std::size_t rr = r; rr < r + rs; ++rr) {
                for (std::size_t cc = c; cc < c + cs; ++cc) {
                    occupied[rr][cc] = true;
                }
            }
        };

        std::size_t cursorRow = 0;
        std::size_t cursorCol = 0;
        for (std::size_t i = 0; i < flowChildren.size(); ++i) {
            const auto& cs = flowChildren[i]->style;
            const std::size_t cSpan = std::min<std::size_t>(
                numCols, static_cast<std::size_t>(std::max<std::int32_t>(1, cs.columnSpan.value_or(1))));
            const std::size_t rSpan = static_cast<std::size_t>(std::max<std::int32_t>(1, cs.rowSpan.value_or(1)));

            std::size_t placeC = 0;
            std::size_t placeR = 0;
            if (cs.gridColumn.has_value() || cs.gridRow.has_value()) {
                placeC = cs.gridColumn.has_value()
                             ? std::min<std::size_t>(numCols - cSpan, static_cast<std::size_t>(std::max<std::int32_t>(1, *cs.gridColumn) - 1))
                             : 0U;
                placeR = cs.gridRow.has_value()
                             ? static_cast<std::size_t>(std::max<std::int32_t>(1, *cs.gridRow) - 1)
                             : 0U;
                while (!isFree(placeR, placeC, rSpan, cSpan)) {
                    ++placeR;
                }
            } else {
                while (!isFree(cursorRow, cursorCol, rSpan, cSpan)) {
                    ++cursorCol;
                    if (cursorCol + cSpan > numCols) {
                        cursorCol = 0;
                        ++cursorRow;
                    }
                }
                placeR = cursorRow;
                placeC = cursorCol;
                cursorCol += cSpan;
                if (cursorCol >= numCols) {
                    cursorCol = 0;
                    ++cursorRow;
                }
            }
            markUsed(placeR, placeC, rSpan, cSpan);
            placements.push_back(GridPlacement{i, placeC, placeR, cSpan, rSpan});
        }

        const std::size_t numRows = std::max(occupied.size(), s.gridRows ? s.gridRows->size() : 0U);
        std::vector<TrackSize> rowTracks(numRows, TrackSize::autoTrack());
        if (s.gridRows.has_value()) {
            for (std::size_t r = 0; r < std::min(numRows, s.gridRows->size()); ++r) {
                rowTracks[r] = (*s.gridRows)[r];
            }
        }

        // Resolve column widths
        std::vector<double> colWidths(numCols, 0.0);
        double totalColGap = (numCols > 1) ? colGapPx * static_cast<double>(numCols - 1) : 0.0;
        double usedFixedW = totalColGap;
        double totalColFr = 0.0;

        for (std::size_t c = 0; c < numCols; ++c) {
            if (colTracks[c].kind == TrackSizeKind::Length) {
                colWidths[c] = std::max(0.0, evalLengthPx(colTracks[c].length, childWCtx));
                usedFixedW += colWidths[c];
            } else if (colTracks[c].kind == TrackSizeKind::Fr) {
                totalColFr += std::max(0.0, colTracks[c].fr);
            }
        }

        // Auto columns: measure intrinsic width of single-column items
        for (const auto& pl : placements) {
            if (pl.colSpan == 1 && colTracks[pl.col].kind == TrackSizeKind::Auto) {
                const auto& ch = flowChildren[pl.childIdx];
                const BoxEdgesPx cm = resolveMargin(ch->style, childWCtx, childHCtx);
                SolvedNode probe = layoutNode(ch, 0.0, 0.0, std::nullopt, std::nullopt, contentAvailW, contentAvailH, out.textStyle, config, measureCache);
                colWidths[pl.col] = std::max(colWidths[pl.col], probe.bounds.widthPx + cm.horizontal());
            }
        }
        for (std::size_t c = 0; c < numCols; ++c) {
            if (colTracks[c].kind == TrackSizeKind::Auto) {
                usedFixedW += colWidths[c];
            }
        }

        if (totalColFr > 0.0) {
            const double remW = std::max(0.0, contentAvailW - usedFixedW);
            for (std::size_t c = 0; c < numCols; ++c) {
                if (colTracks[c].kind == TrackSizeKind::Fr) {
                    colWidths[c] = remW * (std::max(0.0, colTracks[c].fr) / totalColFr);
                }
            }
        }

        auto spanWidth = [&](std::size_t col, std::size_t span) {
            double w = 0.0;
            for (std::size_t c = col; c < col + span && c < numCols; ++c) {
                w += colWidths[c];
            }
            if (span > 1) w += colGapPx * static_cast<double>(span - 1);
            return w;
        };

        // Measure items in their resolved column widths to determine Auto row heights
        std::vector<double> rowHeights(numRows, 0.0);
        double totalRowGap = (numRows > 1) ? rowGapPx * static_cast<double>(numRows - 1) : 0.0;
        double usedFixedH = totalRowGap;
        double totalRowFr = 0.0;

        for (std::size_t r = 0; r < numRows; ++r) {
            if (rowTracks[r].kind == TrackSizeKind::Length) {
                rowHeights[r] = std::max(0.0, evalLengthPx(rowTracks[r].length, childHCtx));
                usedFixedH += rowHeights[r];
            } else if (rowTracks[r].kind == TrackSizeKind::Fr) {
                totalRowFr += std::max(0.0, rowTracks[r].fr);
            }
        }

        std::vector<SolvedNode> itemPass(placements.size());
        for (std::size_t pi = 0; pi < placements.size(); ++pi) {
            const auto& pl = placements[pi];
            const auto& ch = flowChildren[pl.childIdx];
            const BoxEdgesPx cm = resolveMargin(ch->style, childWCtx, childHCtx);
            const double cellW = std::max(0.0, spanWidth(pl.col, pl.colSpan) - cm.horizontal());

            ResolvedLengthContext cellWCtx = childWCtx;
            cellWCtx.parentPx = cellW;
            std::optional<double> cw = evalOptionalLengthPx(ch->style.width, cellWCtx);
            if (!cw.has_value()) {
                cw = cellW; // Grid items stretch horizontally by default
            }

            itemPass[pi] = layoutNode(ch, 0.0, 0.0, cw, std::nullopt, cellW, contentAvailH, out.textStyle, config, measureCache);
            if (pl.rowSpan == 1 && pl.row < numRows && rowTracks[pl.row].kind == TrackSizeKind::Auto) {
                rowHeights[pl.row] = std::max(rowHeights[pl.row], itemPass[pi].bounds.heightPx + cm.vertical());
            }
        }

        for (std::size_t r = 0; r < numRows; ++r) {
            if (rowTracks[r].kind == TrackSizeKind::Auto) {
                usedFixedH += rowHeights[r];
            }
        }
        if (totalRowFr > 0.0 && targetH.has_value()) {
            const double remH = std::max(0.0, contentAvailH - usedFixedH);
            for (std::size_t r = 0; r < numRows; ++r) {
                if (rowTracks[r].kind == TrackSizeKind::Fr) {
                    rowHeights[r] = remH * (std::max(0.0, rowTracks[r].fr) / totalRowFr);
                }
            }
        }

        // Compute track offsets
        std::vector<double> colX(numCols, 0.0);
        double totalGridW = 0.0;
        for (std::size_t c = 0; c < numCols; ++c) {
            colX[c] = totalGridW;
            totalGridW += colWidths[c];
            if (c + 1 < numCols) totalGridW += colGapPx;
        }
        std::vector<double> rowY(numRows, 0.0);
        double totalGridH = 0.0;
        for (std::size_t r = 0; r < numRows; ++r) {
            rowY[r] = totalGridH;
            totalGridH += rowHeights[r];
            if (r + 1 < numRows) totalGridH += rowGapPx;
        }

        resolvedW = targetW.value_or(clampDimension(totalGridW + chromeW, minW, maxW));
        resolvedH = targetH.value_or(clampDimension(totalGridH + chromeH, minH, maxH));
        out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
        out.contentBounds = LayoutRect{
            originX + borderW + pad.left,
            originY + borderW + pad.top,
            std::max(0.0, resolvedW - chromeW),
            std::max(0.0, resolvedH - chromeH),
        };

        auto spanHeight = [&](std::size_t row, std::size_t span) {
            double h = 0.0;
            for (std::size_t r = row; r < row + span && r < numRows; ++r) {
                h += rowHeights[r];
            }
            if (span > 1) h += rowGapPx * static_cast<double>(span - 1);
            return h;
        };

        out.children.reserve(placements.size());
        for (std::size_t pi = 0; pi < placements.size(); ++pi) {
            const auto& pl = placements[pi];
            const auto& ch = flowChildren[pl.childIdx];
            const BoxEdgesPx cm = resolveMargin(ch->style, childWCtx, childHCtx);
            const double cellW = std::max(0.0, spanWidth(pl.col, pl.colSpan) - cm.horizontal());
            const double cellH = std::max(0.0, spanHeight(pl.row, pl.rowSpan) - cm.vertical());

            const Align al = (ch->style.alignSelf.has_value() && *ch->style.alignSelf != Align::Auto)
                                 ? *ch->style.alignSelf
                                 : s.align.value_or(Align::Stretch);

            ResolvedLengthContext cellWCtx = childWCtx;
            cellWCtx.parentPx = cellW;
            ResolvedLengthContext cellHCtx = childHCtx;
            cellHCtx.parentPx = cellH;

            std::optional<double> cw = evalOptionalLengthPx(ch->style.width, cellWCtx);
            std::optional<double> chH = evalOptionalLengthPx(ch->style.height, cellHCtx);
            if (!cw.has_value()) cw = cellW;
            if (!chH.has_value() && al == Align::Stretch) chH = cellH;

            SolvedNode finalItem = layoutNode(ch,
                                              out.contentBounds.xPx + colX[pl.col] + cm.left,
                                              out.contentBounds.yPx + rowY[pl.row] + cm.top,
                                              cw,
                                              chH,
                                              cellW,
                                              cellH,
                                              out.textStyle,
                                              config,
                                              measureCache);
            if (al == Align::Center) {
                offsetSubtree(finalItem, 0.0, (cellH - finalItem.bounds.heightPx) * 0.5);
            } else if (al == Align::End) {
                offsetSubtree(finalItem, 0.0, cellH - finalItem.bounds.heightPx);
            }
            out.children.push_back(std::move(finalItem));
        }

        layoutAbsoluteChildren(*elem, out, resolvedW - borderW * 2.0, resolvedH - borderW * 2.0, wCtx, hCtx, out.textStyle, config, measureCache);
        return out;
    }

    // ---------------------------------------------------------------------
    // 3. Display::Flex / Display::Block (Row, Column, Reverse, Wrap)
    // ---------------------------------------------------------------------
    const FlexDirection dir = (displayMode == Display::Block)
                                  ? FlexDirection::Column
                                  : s.flexDirection.value_or(FlexDirection::Column);
    const bool isRow = (dir == FlexDirection::Row || dir == FlexDirection::RowReverse);
    const bool isReverse = (dir == FlexDirection::RowReverse || dir == FlexDirection::ColumnReverse);
    const bool doWrap = s.flexWrap.value_or(false);

    const double mainGapPx = isRow
                                 ? (s.columnGap ? std::max(0.0, evalLengthPx(*s.columnGap, childWCtx)) : 0.0)
                                 : (s.rowGap ? std::max(0.0, evalLengthPx(*s.rowGap, childHCtx)) : 0.0);
    const double crossGapPx = isRow
                                  ? (s.rowGap ? std::max(0.0, evalLengthPx(*s.rowGap, childHCtx)) : 0.0)
                                  : (s.columnGap ? std::max(0.0, evalLengthPx(*s.columnGap, childWCtx)) : 0.0);

    const double mainAvail = isRow ? contentAvailW : contentAvailH;
    const double crossAvail = isRow ? contentAvailH : contentAvailW;
    const bool hasDefiniteMain = isRow ? targetW.has_value() : targetH.has_value();
    const bool hasDefiniteCross = isRow ? targetH.has_value() : targetW.has_value();

    struct FlexItem {
        std::shared_ptr<const ElementData> elem;
        BoxEdgesPx margin{};
        double baseMain{0.0};
        double hypCross{0.0};
        double finalMain{0.0};
        double grow{0.0};
        double shrink{1.0};
        double minMain{0.0};
        double maxMain{kUnconstrained};
        bool autoCross{true};
        bool hasCachedProbe{false};
        std::optional<double> probeDefW{};
        std::optional<double> probeDefH{};
        double probeAvailW{0.0};
        double probeAvailH{0.0};
        SolvedNode cachedProbe{};
    };

    std::vector<FlexItem> items;
    items.reserve(flowChildren.size());

    for (const auto& ch : flowChildren) {
        FlexItem fi{};
        fi.elem = ch;
        fi.margin = resolveMargin(ch->style, childWCtx, childHCtx);
        fi.grow = ch->style.flexGrow.value_or(0.0);
        fi.shrink = ch->style.flexShrink.value_or(1.0);

        const auto& mainCtx = isRow ? childWCtx : childHCtx;
        const auto& crossCtx = isRow ? childHCtx : childWCtx;

        const auto minMainOpt = evalOptionalLengthPx(isRow ? ch->style.minWidth : ch->style.minHeight, mainCtx);
        const auto maxMainOpt = evalOptionalLengthPx(isRow ? ch->style.maxWidth : ch->style.maxHeight, mainCtx);
        fi.minMain = minMainOpt.value_or(0.0);
        fi.maxMain = maxMainOpt.value_or(kUnconstrained);

        std::optional<double> explicitMain = evalOptionalLengthPx(ch->style.flexBasis, mainCtx);
        if (!explicitMain.has_value()) {
            explicitMain = evalOptionalLengthPx(isRow ? ch->style.width : ch->style.height, mainCtx);
        }
        std::optional<double> explicitCross = evalOptionalLengthPx(isRow ? ch->style.height : ch->style.width, crossCtx);
        fi.autoCross = !explicitCross.has_value();

        const double childAvailW = isRow
                                       ? (explicitMain.has_value() ? *explicitMain : std::max(0.0, contentAvailW - fi.margin.horizontal()))
                                       : (explicitCross.has_value() ? *explicitCross : std::max(0.0, contentAvailW - fi.margin.horizontal()));
        const double childAvailH = isRow
                                       ? (explicitCross.has_value() ? *explicitCross : std::max(0.0, contentAvailH - fi.margin.vertical()))
                                       : (explicitMain.has_value() ? *explicitMain : std::max(0.0, contentAvailH - fi.margin.vertical()));

        if (ch->kind == ElementKind::Spacer) {
            fi.baseMain = explicitMain.value_or(0.0);
            fi.hypCross = explicitCross.value_or(0.0);
        } else {
            const std::optional<double> pDefW = isRow ? explicitMain : explicitCross;
            const std::optional<double> pDefH = isRow ? explicitCross : explicitMain;
            fi.cachedProbe = layoutNode(ch,
                                        0.0,
                                        0.0,
                                        pDefW,
                                        pDefH,
                                        childAvailW,
                                        childAvailH,
                                        out.textStyle,
                                        config,
                                        measureCache);
            fi.probeDefW = pDefW;
            fi.probeDefH = pDefH;
            fi.probeAvailW = childAvailW;
            fi.probeAvailH = childAvailH;
            fi.hasCachedProbe = true;
            fi.baseMain = isRow ? fi.cachedProbe.bounds.widthPx : fi.cachedProbe.bounds.heightPx;
            fi.hypCross = isRow ? fi.cachedProbe.bounds.heightPx : fi.cachedProbe.bounds.widthPx;
        }
        fi.baseMain = std::clamp(fi.baseMain, fi.minMain, fi.maxMain);
        fi.finalMain = fi.baseMain;
        items.push_back(std::move(fi));
    }

    // Group items into flex lines (single line unless wrap is enabled)
    struct FlexLine {
        std::size_t startIdx{0};
        std::size_t endIdx{0};
        double lineMain{0.0};
        double lineCross{0.0};
    };

    std::vector<FlexLine> lines;
    if (!items.empty()) {
        std::size_t lineStart = 0;
        double curMain = 0.0;
        for (std::size_t i = 0; i < items.size(); ++i) {
            const double itemOuter = items[i].baseMain + (isRow ? items[i].margin.horizontal() : items[i].margin.vertical());
            const double needed = (i > lineStart ? mainGapPx : 0.0) + itemOuter;
            if (doWrap && i > lineStart && (curMain + needed > mainAvail + 0.5)) {
                lines.push_back(FlexLine{lineStart, i, curMain, 0.0});
                lineStart = i;
                curMain = itemOuter;
            } else {
                curMain += needed;
            }
        }
        lines.push_back(FlexLine{lineStart, items.size(), curMain, 0.0});
    }

    // Resolve flex grow / shrink per line
    double maxLineMain = 0.0;
    double totalLinesCross = 0.0;

    for (auto& line : lines) {
        const std::size_t count = line.endIdx - line.startIdx;
        const double lineGaps = (count > 1) ? mainGapPx * static_cast<double>(count - 1) : 0.0;
        double sumBaseOuter = lineGaps;
        double sumGrow = 0.0;
        double sumShrinkWeight = 0.0;
        for (std::size_t i = line.startIdx; i < line.endIdx; ++i) {
            const double marginMain = isRow ? items[i].margin.horizontal() : items[i].margin.vertical();
            sumBaseOuter += items[i].baseMain + marginMain;
            sumGrow += items[i].grow;
            sumShrinkWeight += items[i].shrink * std::max(1.0, items[i].baseMain);
        }

        const double freeSpace = mainAvail - sumBaseOuter;
        if (freeSpace > 0.0 && sumGrow > 0.0 && hasDefiniteMain) {
            for (std::size_t i = line.startIdx; i < line.endIdx; ++i) {
                if (items[i].grow > 0.0) {
                    items[i].finalMain = std::clamp(
                        items[i].baseMain + freeSpace * (items[i].grow / sumGrow),
                        items[i].minMain,
                        items[i].maxMain);
                }
            }
        } else if (freeSpace < 0.0 && sumShrinkWeight > 0.0 && hasDefiniteMain) {
            const double deficit = -freeSpace;
            for (std::size_t i = line.startIdx; i < line.endIdx; ++i) {
                if (items[i].shrink > 0.0) {
                    const double w = items[i].shrink * std::max(1.0, items[i].baseMain);
                    items[i].finalMain = std::clamp(
                        items[i].baseMain - deficit * (w / sumShrinkWeight),
                        items[i].minMain,
                        items[i].maxMain);
                }
            }
        }

        // Recompute line main and cross sizes
        double actualMain = lineGaps;
        double actualCross = 0.0;
        for (std::size_t i = line.startIdx; i < line.endIdx; ++i) {
            const double marginMain = isRow ? items[i].margin.horizontal() : items[i].margin.vertical();
            const double marginCross = isRow ? items[i].margin.vertical() : items[i].margin.horizontal();
            actualMain += items[i].finalMain + marginMain;

            // If main width changed on a Row item (e.g. wrapped text), re-measure height and keep the updated probe
            if (isRow && std::abs(items[i].finalMain - items[i].baseMain) > 0.5 && items[i].elem->kind != ElementKind::Spacer) {
                const std::optional<double> rDefH =
                    items[i].autoCross ? std::nullopt : std::optional<double>(items[i].hypCross);
                const double rAvailH = std::max(0.0, crossAvail - marginCross);
                items[i].cachedProbe = layoutNode(items[i].elem,
                                                  0.0,
                                                  0.0,
                                                  items[i].finalMain,
                                                  rDefH,
                                                  items[i].finalMain,
                                                  rAvailH,
                                                  out.textStyle,
                                                  config,
                                                  measureCache);
                items[i].probeDefW = items[i].finalMain;
                items[i].probeDefH = rDefH;
                items[i].probeAvailW = items[i].finalMain;
                items[i].probeAvailH = rAvailH;
                items[i].hasCachedProbe = true;
                items[i].hypCross = items[i].cachedProbe.bounds.heightPx;
            }
            actualCross = std::max(actualCross, items[i].hypCross + marginCross);
        }
        line.lineMain = actualMain;
        line.lineCross = actualCross;
        maxLineMain = std::max(maxLineMain, actualMain);
        totalLinesCross += actualCross;
    }
    if (lines.size() > 1) {
        totalLinesCross += crossGapPx * static_cast<double>(lines.size() - 1);
    }

    const double contentW = isRow ? maxLineMain : totalLinesCross;
    const double contentH = isRow ? totalLinesCross : maxLineMain;

    resolvedW = targetW.value_or(clampDimension(contentW + chromeW, minW, maxW));
    resolvedH = targetH.value_or(clampDimension(contentH + chromeH, minH, maxH));
    out.bounds = LayoutRect{originX, originY, resolvedW, resolvedH};
    out.contentBounds = LayoutRect{
        originX + borderW + pad.left,
        originY + borderW + pad.top,
        std::max(0.0, resolvedW - chromeW),
        std::max(0.0, resolvedH - chromeH),
    };

    const double finalMainBox = isRow ? out.contentBounds.widthPx : out.contentBounds.heightPx;
    const double finalCrossBox = isRow ? out.contentBounds.heightPx : out.contentBounds.widthPx;
    const Justify justifyMode = s.justify.value_or(Justify::Start);
    const Align defaultAlign = s.align.value_or(isRow ? Align::Center : Align::Stretch);

    // If single line and container has a definite cross size, line cross size equals container cross box
    if (lines.size() == 1 && (hasDefiniteCross || finalCrossBox > lines[0].lineCross)) {
        lines[0].lineCross = std::max(lines[0].lineCross, finalCrossBox);
    }

    double crossCursor = 0.0;
    out.children.reserve(items.size());

    for (const auto& line : lines) {
        const std::size_t count = line.endIdx - line.startIdx;
        const double extraMain = std::max(0.0, finalMainBox - line.lineMain);

        double mainStart = 0.0;
        double extraGap = 0.0;
        switch (justifyMode) {
            case Justify::Start:
                mainStart = 0.0;
                break;
            case Justify::Center:
                mainStart = extraMain * 0.5;
                break;
            case Justify::End:
                mainStart = extraMain;
                break;
            case Justify::SpaceBetween:
                if (count > 1) extraGap = extraMain / static_cast<double>(count - 1);
                break;
            case Justify::SpaceAround:
                if (count > 0) {
                    extraGap = extraMain / static_cast<double>(count);
                    mainStart = extraGap * 0.5;
                }
                break;
            case Justify::SpaceEvenly:
                if (count > 0) {
                    extraGap = extraMain / static_cast<double>(count + 1);
                    mainStart = extraGap;
                }
                break;
        }

        double mainCursor = mainStart;
        for (std::size_t offset = 0; offset < count; ++offset) {
            const std::size_t idx = isReverse ? (line.endIdx - 1 - offset) : (line.startIdx + offset);
            auto& fi = items[idx];

            const Align itemAlign = (fi.elem->style.alignSelf.has_value() && *fi.elem->style.alignSelf != Align::Auto)
                                        ? *fi.elem->style.alignSelf
                                        : defaultAlign;

            const double marginMainStart = isRow ? fi.margin.left : fi.margin.top;
            const double marginMainEnd = isRow ? fi.margin.right : fi.margin.bottom;
            const double marginCrossStart = isRow ? fi.margin.top : fi.margin.left;
            const double marginCrossEnd = isRow ? fi.margin.bottom : fi.margin.right;

            const double availCrossForChild = std::max(0.0, line.lineCross - marginCrossStart - marginCrossEnd);
            std::optional<double> childCrossDef;
            if (!fi.autoCross) {
                childCrossDef = fi.hypCross;
            } else if (itemAlign == Align::Stretch && fi.elem->kind != ElementKind::Spacer) {
                childCrossDef = availCrossForChild;
            }

            const std::optional<double> childW = isRow ? std::optional<double>(fi.finalMain) : childCrossDef;
            const std::optional<double> childH = isRow ? childCrossDef : std::optional<double>(fi.finalMain);
            const double finalAvailW = isRow ? fi.finalMain : availCrossForChild;
            const double finalAvailH = isRow ? availCrossForChild : fi.finalMain;

            // Available space also sets the percentage basis for font, padding and border.
            // Equal outer bounds alone do not imply equal content or line wrapping.
            const bool canReuseProbe = fi.hasCachedProbe &&
                fi.probeAvailW == finalAvailW && fi.probeAvailH == finalAvailH &&
                fi.probeDefW == childW && fi.probeDefH == childH;

            SolvedNode childSolved = canReuseProbe
                ? std::move(fi.cachedProbe)
                : layoutNode(fi.elem,
                             0.0,
                             0.0,
                             childW,
                             childH,
                             finalAvailW,
                             finalAvailH,
                             out.textStyle,
                             config,
                             measureCache);

            const double childCrossSize = isRow ? childSolved.bounds.heightPx : childSolved.bounds.widthPx;
            double crossPos = crossCursor + marginCrossStart;
            if (itemAlign == Align::Center) {
                crossPos = crossCursor + marginCrossStart + (availCrossForChild - childCrossSize) * 0.5;
            } else if (itemAlign == Align::End) {
                crossPos = crossCursor + line.lineCross - marginCrossEnd - childCrossSize;
            }

            const double mainPos = mainCursor + marginMainStart;
            const double absX = out.contentBounds.xPx + (isRow ? mainPos : crossPos);
            const double absY = out.contentBounds.yPx + (isRow ? crossPos : mainPos);

            offsetSubtree(childSolved, absX, absY);
            out.children.push_back(std::move(childSolved));

            mainCursor += marginMainStart + fi.finalMain + marginMainEnd + mainGapPx + extraGap;
        }
        crossCursor += line.lineCross + crossGapPx;
    }

    layoutAbsoluteChildren(*elem, out, resolvedW - borderW * 2.0, resolvedH - borderW * 2.0, wCtx, hCtx, out.textStyle, config, measureCache);
    return out;
}

} // namespace

std::shared_ptr<ShadowLayoutData> solveShadowTree(const Element& root, const CompileConfig& config) {
    auto out = std::make_shared<ShadowLayoutData>();
    out->config = config;
    out->config.widthPx = std::max(1.0, std::isfinite(config.widthPx) ? config.widthPx : 1280.0);
    out->config.heightPx = std::max(1.0, std::isfinite(config.heightPx) ? config.heightPx : 720.0);
    out->config.rootFontSizePx = std::max(1.0, std::isfinite(config.rootFontSizePx) ? config.rootFontSizePx : 16.0);

    ResolvedTextStyle rootText{};
    rootText.fontFamilies = {out->config.defaultFontFamily.empty() ? std::string("Sans") : out->config.defaultFontFamily};
    rootText.fontSizePx = out->config.rootFontSizePx;
    rootText.color = Color{250, 250, 250, 255};

    MeasureCache measureCache;
    out->root = layoutNode(root.dataPtr(),
                           0.0,
                           0.0,
                           std::nullopt,
                           std::nullopt,
                           out->config.widthPx,
                           out->config.heightPx,
                           rootText,
                           out->config,
                           measureCache);
    return out;
}

} // namespace stucanvas::shadow::detail

namespace stucanvas::shadow {

stucanvas::svgx::SvgXDocument compileTypstMathOutlines(std::string_view typstMathExpr,
                                                       double fontSizePx,
                                                       Color color,
                                                       bool inlineMode) {
    const auto doc = detail::resolveTypstMath(typstMathExpr, fontSizePx, color, inlineMode);
    return doc ? *doc : stucanvas::svgx::SvgXDocument{};
}

} // namespace stucanvas::shadow
