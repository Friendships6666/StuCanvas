module;

#include "detail_reflect_hash.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "include/core/SkColor.h"
#include "include/core/SkData.h"
#include "include/core/SkFont.h"
#include "include/core/SkFontMgr.h"
#include "include/core/SkFontStyle.h"
#include "include/core/SkImage.h"
#include "include/core/SkPaint.h"
#include "include/core/SkPath.h"
#include "include/core/SkPoint.h"
#include "include/core/SkRect.h"
#include "include/core/SkRefCnt.h"
#include "include/core/SkString.h"
#include "include/core/SkTextBlob.h"
#include "include/core/SkTypeface.h"
#include "include/ports/SkFontMgr_fontconfig.h"
#include "include/ports/SkFontScanner_FreeType.h"
#include "modules/skparagraph/include/FontCollection.h"
#include "modules/skparagraph/include/Paragraph.h"
#include "modules/skparagraph/include/ParagraphBuilder.h"
#include "modules/skparagraph/include/ParagraphPainter.h"
#include "modules/skparagraph/include/ParagraphStyle.h"
#include "modules/skparagraph/include/TextStyle.h"
#include "modules/skunicode/include/SkUnicode.h"
#include "modules/skunicode/include/SkUnicode_icu.h"

module stucanvas.shadow;

#include "stucanvas.shadow.internal.h"

namespace stucanvas::shadow::detail {

namespace {

using namespace stucanvas::svgx;

struct GlyphCacheKey {
    std::uint32_t typefaceId{0};
    std::uint32_t sizeBits{0};
    std::uint32_t scaleXBits{0};
    std::uint32_t skewXBits{0};
    std::uint16_t glyphId{0};
    bool embolden{};
    bool linearMetrics{};
    std::uint8_t hinting{};

    bool operator==(const GlyphCacheKey&) const = default;
};

using GlyphCacheKeyHash = stucanvas::reflect::ReflectStdHash<GlyphCacheKey>;

std::uint32_t floatBits(float v) noexcept {
    std::uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    return bits;
}

struct FontEngineSingleton {
    sk_sp<SkFontMgr> fontMgr;
    sk_sp<skia::textlayout::FontCollection> fontCollection;
    sk_sp<SkUnicode> unicode;

    std::mutex cacheMutex;
    std::unordered_map<GlyphCacheKey, std::shared_ptr<const std::vector<SvgXPathSegment>>, GlyphCacheKeyHash>
        glyphCache;

    FontEngineSingleton() {
        fontMgr = SkFontMgr_New_FontConfig(nullptr, SkFontScanner_Make_FreeType());
        fontCollection = sk_make_sp<skia::textlayout::FontCollection>();
        if (fontMgr) {
            fontCollection->setDefaultFontManager(fontMgr);
        }
        fontCollection->enableFontFallback();
        unicode = SkUnicodes::ICU::Make();
    }
};

FontEngineSingleton& fontEngine() {
    static FontEngineSingleton instance;
    return instance;
}

std::vector<SvgXPathSegment> skPathToSvgXSegments(const SkPath& path) {
    std::vector<SvgXPathSegment> segs;
    SkPath::Iter iter(path, false);
    SkPoint pts[4];
    for (;;) {
        const SkPath::Verb verb = iter.next(pts);
        if (verb == SkPath::kDone_Verb) {
            break;
        }
        SvgXPathSegment seg{};
        switch (verb) {
            case SkPath::kMove_Verb:
                seg.verb = SvgXPathVerb::MoveTo;
                seg.x0 = static_cast<double>(pts[0].x());
                seg.y0 = static_cast<double>(pts[0].y());
                segs.push_back(seg);
                break;
            case SkPath::kLine_Verb:
                seg.verb = SvgXPathVerb::LineTo;
                seg.x0 = static_cast<double>(pts[1].x());
                seg.y0 = static_cast<double>(pts[1].y());
                segs.push_back(seg);
                break;
            case SkPath::kQuad_Verb:
                seg.verb = SvgXPathVerb::QuadTo;
                seg.x0 = static_cast<double>(pts[1].x());
                seg.y0 = static_cast<double>(pts[1].y());
                seg.x1 = static_cast<double>(pts[2].x());
                seg.y1 = static_cast<double>(pts[2].y());
                segs.push_back(seg);
                break;
            case SkPath::kConic_Verb:
                seg.verb = SvgXPathVerb::ConicTo;
                seg.x0 = static_cast<double>(pts[1].x());
                seg.y0 = static_cast<double>(pts[1].y());
                seg.x1 = static_cast<double>(pts[2].x());
                seg.y1 = static_cast<double>(pts[2].y());
                seg.weight = static_cast<double>(iter.conicWeight());
                segs.push_back(seg);
                break;
            case SkPath::kCubic_Verb:
                seg.verb = SvgXPathVerb::CubicTo;
                seg.x0 = static_cast<double>(pts[1].x());
                seg.y0 = static_cast<double>(pts[1].y());
                seg.x1 = static_cast<double>(pts[2].x());
                seg.y1 = static_cast<double>(pts[2].y());
                seg.x2 = static_cast<double>(pts[3].x());
                seg.y2 = static_cast<double>(pts[3].y());
                segs.push_back(seg);
                break;
            case SkPath::kClose_Verb:
                seg.verb = SvgXPathVerb::Close;
                segs.push_back(seg);
                break;
            case SkPath::kDone_Verb:
                break;
        }
    }
    return segs;
}

std::shared_ptr<const std::vector<SvgXPathSegment>> getCachedGlyphSegments(const SkFont& font,
                                                                           SkGlyphID glyphId) {
    auto& engine = fontEngine();
    const SkTypeface* tf = font.getTypeface();
    const GlyphCacheKey key{
        .typefaceId = tf ? static_cast<std::uint32_t>(tf->uniqueID()) : 0U,
        .sizeBits = floatBits(font.getSize()),
        .scaleXBits = floatBits(font.getScaleX()),
        .skewXBits = floatBits(font.getSkewX()),
        .glyphId = glyphId,
        .embolden = font.isEmbolden(),
        .linearMetrics = font.isLinearMetrics(),
        .hinting = static_cast<std::uint8_t>(font.getHinting()),
    };

    {
        std::lock_guard<std::mutex> lock(engine.cacheMutex);
        auto it = engine.glyphCache.find(key);
        if (it != engine.glyphCache.end()) {
            return it->second;
        }
    }

    auto segs = std::make_shared<std::vector<SvgXPathSegment>>();
    if (auto optPath = font.getPath(glyphId); optPath.has_value() && !optPath->isEmpty()) {
        *segs = skPathToSvgXSegments(*optPath);
    }

    {
        std::lock_guard<std::mutex> lock(engine.cacheMutex);
        constexpr std::size_t kMaxCachedGlyphs = 16384U;
        if (engine.glyphCache.size() >= kMaxCachedGlyphs) {
            engine.glyphCache.clear();
        }
        auto [it, inserted] = engine.glyphCache.emplace(key, segs);
        return it->second;
    }
}

SkColor toSkColor(Color c) noexcept {
    return SkColorSetARGB(c.a, c.r, c.g, c.b);
}

SvgXColor fromSkColor(SkColor c) noexcept {
    return SvgXColor{
        static_cast<std::uint8_t>(SkColorGetR(c)),
        static_cast<std::uint8_t>(SkColorGetG(c)),
        static_cast<std::uint8_t>(SkColorGetB(c)),
        static_cast<std::uint8_t>(SkColorGetA(c)),
    };
}

SkFontStyle::Slant toSkSlant(FontSlant s) noexcept {
    switch (s) {
        case FontSlant::Upright: return SkFontStyle::kUpright_Slant;
        case FontSlant::Italic: return SkFontStyle::kItalic_Slant;
        case FontSlant::Oblique: return SkFontStyle::kOblique_Slant;
    }
    return SkFontStyle::kUpright_Slant;
}

skia::textlayout::TextAlign toSkTextAlign(TextAlign a) noexcept {
    switch (a) {
        case TextAlign::Left: return skia::textlayout::TextAlign::kLeft;
        case TextAlign::Center: return skia::textlayout::TextAlign::kCenter;
        case TextAlign::Right: return skia::textlayout::TextAlign::kRight;
        case TextAlign::Justify: return skia::textlayout::TextAlign::kJustify;
    }
    return skia::textlayout::TextAlign::kLeft;
}

skia::textlayout::TextDecoration toSkDecoration(TextDecoration d) noexcept {
    const std::uint8_t mask = static_cast<std::uint8_t>(d);
    int out = skia::textlayout::TextDecoration::kNoDecoration;
    if ((mask & static_cast<std::uint8_t>(TextDecoration::Underline)) != 0U) {
        out |= skia::textlayout::TextDecoration::kUnderline;
    }
    if ((mask & static_cast<std::uint8_t>(TextDecoration::LineThrough)) != 0U) {
        out |= skia::textlayout::TextDecoration::kLineThrough;
    }
    if ((mask & static_cast<std::uint8_t>(TextDecoration::Overline)) != 0U) {
        out |= skia::textlayout::TextDecoration::kOverline;
    }
    return static_cast<skia::textlayout::TextDecoration>(out);
}

std::unique_ptr<skia::textlayout::Paragraph> buildSkParagraph(const std::vector<TextSpanData>& spans,
                                                              const ResolvedTextStyle& baseStyle,
                                                              const ResolvedLengthContext& lenCtx) {
    auto& engine = fontEngine();
    if (!engine.fontCollection || !engine.unicode) {
        return nullptr;
    }

    skia::textlayout::ParagraphStyle pStyle;
    pStyle.setTextAlign(toSkTextAlign(baseStyle.textAlign));
    if (baseStyle.maxLines > 0) {
        pStyle.setMaxLines(baseStyle.maxLines);
        if (baseStyle.textOverflow == TextOverflow::Ellipsis) {
            pStyle.setEllipsis(SkString("\xE2\x80\xA6"));
        }
    }

    auto makeTextStyle = [&](const TextSpanData* span) {
        skia::textlayout::TextStyle ts;

        std::vector<SkString> families;
        if (span && span->fontFamily.has_value() && !span->fontFamily->empty()) {
            families.emplace_back(span->fontFamily->c_str());
        }
        for (const auto& fam : baseStyle.fontFamilies) {
            if (!fam.empty()) {
                families.emplace_back(fam.c_str());
            }
        }
        if (families.empty()) {
            families.emplace_back("Sans");
        }
        ts.setFontFamilies(std::move(families));

        const double fontSizePx = (span && span->fontSize.has_value())
                                      ? std::max(1.0, evalLengthPx(*span->fontSize, lenCtx))
                                      : std::max(1.0, baseStyle.fontSizePx);
        ts.setFontSize(static_cast<SkScalar>(fontSizePx));

        const FontWeight weight = (span && span->fontWeight.has_value()) ? *span->fontWeight : baseStyle.fontWeight;
        const FontSlant slant = (span && span->fontSlant.has_value()) ? *span->fontSlant : baseStyle.fontSlant;
        ts.setFontStyle(SkFontStyle(static_cast<int>(weight), SkFontStyle::kNormal_Width, toSkSlant(slant)));

        if (baseStyle.lineHeight > 0.0) {
            ts.setHeight(static_cast<SkScalar>(baseStyle.lineHeight));
            ts.setHeightOverride(true);
        }

        const double letterSpacingPx = (span && span->letterSpacing.has_value())
                                           ? evalLengthPx(*span->letterSpacing, lenCtx)
                                           : baseStyle.letterSpacingPx;
        if (letterSpacingPx != 0.0) {
            ts.setLetterSpacing(static_cast<SkScalar>(letterSpacingPx));
        }

        const Color fgColor = (span && span->color.has_value()) ? *span->color : baseStyle.color;
        SkPaint fgPaint;
        fgPaint.setAntiAlias(true);
        fgPaint.setColor(toSkColor(fgColor));
        ts.setForegroundColor(fgPaint);

        if (span && span->background.has_value() && span->background->a > 0) {
            SkPaint bgPaint;
            bgPaint.setColor(toSkColor(*span->background));
            ts.setBackgroundColor(bgPaint);
        }

        const TextDecoration deco = (span && span->decoration.has_value()) ? *span->decoration : baseStyle.decoration;
        if (deco != TextDecoration::None) {
            ts.setDecoration(toSkDecoration(deco));
            ts.setDecorationColor(toSkColor(fgColor));
        }

        return ts;
    };

    pStyle.setTextStyle(makeTextStyle(nullptr));

    auto builder = skia::textlayout::ParagraphBuilder::make(pStyle, engine.fontCollection, engine.unicode);
    if (!builder) {
        return nullptr;
    }

    for (const auto& span : spans) {
        builder->pushStyle(makeTextStyle(&span));
        builder->addText(span.text.data(), span.text.size());
        builder->pop();
    }

    return builder->Build();
}

void translateSegments(const std::vector<SvgXPathSegment>& src,
                       double dx,
                       double dy,
                       std::vector<SvgXPathSegment>& dst) {
    dst.reserve(dst.size() + src.size());
    for (const auto& s : src) {
        SvgXPathSegment t = s;
        switch (t.verb) {
            case SvgXPathVerb::MoveTo:
            case SvgXPathVerb::LineTo:
                t.x0 += dx;
                t.y0 += dy;
                break;
            case SvgXPathVerb::QuadTo:
            case SvgXPathVerb::ConicTo:
                t.x0 += dx;
                t.y0 += dy;
                t.x1 += dx;
                t.y1 += dy;
                break;
            case SvgXPathVerb::CubicTo:
                t.x0 += dx;
                t.y0 += dy;
                t.x1 += dx;
                t.y1 += dy;
                t.x2 += dx;
                t.y2 += dy;
                break;
            case SvgXPathVerb::Close:
                break;
        }
        dst.push_back(t);
    }
}

class SvgXParagraphPainter final : public skia::textlayout::ParagraphPainter {
public:
    explicit SvgXParagraphPainter(SvgXGroup& targetGroup,
                                  double baseX,
                                  double baseY,
                                  const LayoutRect& contentBox,
                                  const ResolvedTextStyle& textStyle,
                                  const ResolvedLengthContext& lenCtx)
        : target_(targetGroup),
          baseX_(baseX),
          baseY_(baseY),
          contentBox_(contentBox),
          textStyle_(textStyle),
          lenCtx_(lenCtx) {}

    void drawTextBlob(const sk_sp<SkTextBlob>& blob,
                      SkScalar x,
                      SkScalar y,
                      const SkPaintOrID& paintOrId) override {
        if (!blob) return;
        const SvgXColor color = extractColor(paintOrId);
        const bool hasCustomFill = textStyle_.textFill.has_value() && !textStyle_.textFill->isNone();
        const bool hasStroke = textStyle_.textStroke.has_value() && !textStyle_.textStroke->paint.isNone();
        if (!hasCustomFill && !hasStroke && color.a == 0) return;

        const double strokeW = hasStroke ? std::max(0.0, evalLengthPx(textStyle_.textStroke->width, lenCtx_)) : 0.0;

        SkTextBlob::Iter iter(*blob);
        SkTextBlob::Iter::ExperimentalRun run;
        while (iter.experimentalNext(&run)) {
            if (run.count <= 0 || !run.glyphs || !run.positions) continue;
            for (int i = 0; i < run.count; ++i) {
                const auto cached = getCachedGlyphSegments(run.font, run.glyphs[i]);
                if (!cached || cached->empty()) continue;

                const double gx = baseX_ + curTx_ + static_cast<double>(x) + static_cast<double>(run.positions[i].x());
                const double gy = baseY_ + curTy_ + static_cast<double>(y) + static_cast<double>(run.positions[i].y());

                SvgXPath p{};
                translateSegments(*cached, gx, gy, p.segments);

                SvgXNode n{};
                if (hasCustomFill) {
                    p.fill.present = true;
                    p.fill.opacity = 1.0;
                    compilePaintInto(*textStyle_.textFill, contentBox_, p.fill.paint, n.skia);
                } else if (color.a > 0) {
                    p.fill.present = true;
                    p.fill.paint.kind = SvgXPaintKind::Color;
                    p.fill.paint.color = color;
                    p.fill.opacity = 1.0;
                }

                if (hasStroke && strokeW > 0.0) {
                    p.stroke.present = true;
                    p.stroke.width = strokeW;
                    p.stroke.lineJoin = SvgXLineJoin::Round;
                    p.stroke.lineCap = SvgXLineCap::Round;
                    SvgXSkiaAttrs dummySkia{};
                    compilePaintInto(textStyle_.textStroke->paint, contentBox_, p.stroke.paint, dummySkia);
                }

                n.payload = std::move(p);
                target_.children.push_back(std::move(n));
            }
        }
    }

    void drawTextShadow(const sk_sp<SkTextBlob>&, SkScalar, SkScalar, SkColor, SkScalar) override {}

    void drawRect(const SkRect& rect, const SkPaintOrID& paintOrId) override {
        emitRect(rect, extractColor(paintOrId));
    }

    void drawFilledRect(const SkRect& rect, const DecorationStyle& decorStyle) override {
        emitRect(rect, fromSkColor(decorStyle.getColor()));
    }

    void drawPath(const SkPath& path, const DecorationStyle& decorStyle) override {
        auto segs = skPathToSvgXSegments(path);
        if (segs.empty()) return;
        SvgXPath p{};
        translateSegments(segs, baseX_ + curTx_, baseY_ + curTy_, p.segments);
        p.stroke.present = true;
        p.stroke.width = std::max(0.5, static_cast<double>(decorStyle.getStrokeWidth()));
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = fromSkColor(decorStyle.getColor());

        SvgXNode n{};
        n.payload = std::move(p);
        target_.children.push_back(std::move(n));
    }

    void drawLine(SkScalar x0, SkScalar y0, SkScalar x1, SkScalar y1, const DecorationStyle& decorStyle) override {
        const double ox = baseX_ + curTx_;
        const double oy = baseY_ + curTy_;
        SvgXPath p{};
        p.segments = {
            SvgXPathSegment{SvgXPathVerb::MoveTo, ox + static_cast<double>(x0), oy + static_cast<double>(y0)},
            SvgXPathSegment{SvgXPathVerb::LineTo, ox + static_cast<double>(x1), oy + static_cast<double>(y1)},
        };
        p.stroke.present = true;
        p.stroke.width = std::max(0.5, static_cast<double>(decorStyle.getStrokeWidth()));
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = fromSkColor(decorStyle.getColor());

        SvgXNode n{};
        n.payload = std::move(p);
        target_.children.push_back(std::move(n));
    }

    void clipRect(const SkRect&) override {}

    void translate(SkScalar dx, SkScalar dy) override {
        curTx_ += static_cast<double>(dx);
        curTy_ += static_cast<double>(dy);
    }

    void save() override {
        savedStack_.emplace_back(curTx_, curTy_);
    }

    void restore() override {
        if (!savedStack_.empty()) {
            curTx_ = savedStack_.back().first;
            curTy_ = savedStack_.back().second;
            savedStack_.pop_back();
        }
    }

private:
    static SvgXColor extractColor(const SkPaintOrID& paintOrId) noexcept {
        if (const auto* skPaint = std::get_if<SkPaint>(&paintOrId)) {
            return fromSkColor(skPaint->getColor());
        }
        return SvgXColor{255, 255, 255, 255};
    }

    void emitRect(const SkRect& rect, SvgXColor color) {
        if (color.a == 0 || rect.isEmpty()) return;
        const double x0 = baseX_ + curTx_ + static_cast<double>(rect.left());
        const double y0 = baseY_ + curTy_ + static_cast<double>(rect.top());
        const double x1 = baseX_ + curTx_ + static_cast<double>(rect.right());
        const double y1 = baseY_ + curTy_ + static_cast<double>(rect.bottom());

        SvgXPath p{};
        p.segments = {
            SvgXPathSegment{SvgXPathVerb::MoveTo, x0, y0},
            SvgXPathSegment{SvgXPathVerb::LineTo, x1, y0},
            SvgXPathSegment{SvgXPathVerb::LineTo, x1, y1},
            SvgXPathSegment{SvgXPathVerb::LineTo, x0, y1},
            SvgXPathSegment{SvgXPathVerb::Close},
        };
        p.fill.present = true;
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = color;

        SvgXNode n{};
        n.payload = std::move(p);
        target_.children.push_back(std::move(n));
    }

    SvgXGroup& target_;
    double baseX_{0.0};
    double baseY_{0.0};
    LayoutRect contentBox_{};
    const ResolvedTextStyle& textStyle_;
    const ResolvedLengthContext& lenCtx_;
    double curTx_{0.0};
    double curTy_{0.0};
    std::vector<std::pair<double, double>> savedStack_;
};

SvgXImageKind inferImageKind(std::string_view path) noexcept {
    auto endsWith = [&](std::string_view suffix) {
        if (path.size() < suffix.size()) return false;
        for (std::size_t i = 0; i < suffix.size(); ++i) {
            char a = path[path.size() - suffix.size() + i];
            char b = suffix[i];
            if (a >= 'A' && a <= 'Z') a = static_cast<char>(a - 'A' + 'a');
            if (a != b) return false;
        }
        return true;
    };
    if (endsWith(".jpg") || endsWith(".jpeg")) return SvgXImageKind::Jpeg;
    if (endsWith(".webp")) return SvgXImageKind::Webp;
    if (endsWith(".gif")) return SvgXImageKind::Gif;
    return SvgXImageKind::Png;
}

} // namespace

TextMeasureResult measureParagraphNative(const std::vector<TextSpanData>& spans,
                                         const ResolvedTextStyle& baseStyle,
                                         double maxWidthPx,
                                         const ResolvedLengthContext& lenCtx) {
    TextMeasureResult res{};
    auto paragraph = buildSkParagraph(spans, baseStyle, lenCtx);
    if (!paragraph) {
        return res;
    }

    const SkScalar layoutLimit = (std::isfinite(maxWidthPx) && maxWidthPx > 0.0)
                                     ? static_cast<SkScalar>(maxWidthPx)
                                     : std::numeric_limits<SkScalar>::infinity();
    paragraph->layout(layoutLimit);

    const double maxIntrinsic = static_cast<double>(paragraph->getMaxIntrinsicWidth());
    const double longestLine = static_cast<double>(paragraph->getLongestLine());
    const double height = static_cast<double>(paragraph->getHeight());

    res.maxIntrinsicWidthPx = std::isfinite(maxIntrinsic) ? std::ceil(maxIntrinsic) : 0.0;
    const double usedW = std::isfinite(longestLine) ? std::ceil(longestLine) : res.maxIntrinsicWidthPx;
    res.widthPx = (std::isfinite(maxWidthPx) && maxWidthPx > 0.0) ? std::min(usedW, maxWidthPx) : usedW;
    res.heightPx = std::isfinite(height) ? std::ceil(height) : 0.0;
    return res;
}

SvgXNode compileParagraphToSvgX(const std::vector<TextSpanData>& spans,
                                const ResolvedTextStyle& baseStyle,
                                const LayoutRect& contentBox,
                                const ResolvedLengthContext& lenCtx) {
    SvgXNode node{};
    SvgXText textPayload{};

    auto paragraph = buildSkParagraph(spans, baseStyle, lenCtx);
    if (paragraph) {
        const SkScalar layoutW = static_cast<SkScalar>(std::max(1.0, contentBox.widthPx));
        paragraph->layout(layoutW);
        SvgXParagraphPainter painter(textPayload.flattened, contentBox.xPx, contentBox.yPx, contentBox, baseStyle, lenCtx);
        paragraph->paint(&painter, 0.0f, 0.0f);
    }

    if (baseStyle.textShadow.has_value() && baseStyle.textShadow->color.a > 0) {
        const double blurPx = std::max(0.0, evalLengthPx(baseStyle.textShadow->blur, lenCtx));
        const double sigma = blurPx * 0.5;
        node.skia.dropShadow = SvgXDropShadow{
            .enabled = true,
            .shadowOnly = false,
            .dx = evalLengthPx(baseStyle.textShadow->offsetX, lenCtx),
            .dy = evalLengthPx(baseStyle.textShadow->offsetY, lenCtx),
            .sigmaX = sigma,
            .sigmaY = sigma,
            .color = baseStyle.textShadow->color.toSvgX(),
        };
    }

    textPayload.boundingBox = SvgXRect{
        contentBox.xPx,
        contentBox.yPx,
        contentBox.rightPx(),
        contentBox.bottomPx(),
    };
    textPayload.absBoundingBox = textPayload.boundingBox;
    node.payload = std::move(textPayload);
    return node;
}

ImageProbeResult probeImageBytes(const std::vector<std::uint8_t>& bytes, SvgXImageKind kind) {
    ImageProbeResult out{};
    out.kind = kind;
    if (bytes.empty()) {
        return out;
    }
    auto data = SkData::MakeWithCopy(bytes.data(), bytes.size());
    auto img = SkImages::DeferredFromEncodedData(std::move(data));
    if (!img) {
        return out;
    }
    out.widthPx = static_cast<double>(img->width());
    out.heightPx = static_cast<double>(img->height());
    out.bytes = bytes;
    out.valid = (out.widthPx > 0.0 && out.heightPx > 0.0);
    return out;
}

ImageProbeResult probeImageFile(std::string_view filePath) {
    ImageProbeResult out{};
    if (filePath.empty()) return out;
    std::ifstream ifs(std::string(filePath), std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) return out;
    const auto sz = ifs.tellg();
    if (sz <= 0) return out;
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(sz));
    ifs.seekg(0, std::ios::beg);
    if (!ifs.read(reinterpret_cast<char*>(bytes.data()), sz)) {
        return out;
    }
    return probeImageBytes(bytes, inferImageKind(filePath));
}

void clearGlyphCache() noexcept {
    auto& engine = fontEngine();
    std::unordered_map<GlyphCacheKey, std::shared_ptr<const std::vector<SvgXPathSegment>>, GlyphCacheKeyHash> dropped;
    {
        std::lock_guard<std::mutex> lock(engine.cacheMutex);
        dropped.swap(engine.glyphCache);
    }
}

} // namespace stucanvas::shadow::detail
