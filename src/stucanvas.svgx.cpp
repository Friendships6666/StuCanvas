module;

#include "svg_usvg_ffi.h"
#include "include/core/SkMatrix.h"
#include "include/core/SkPaint.h"
#include "include/core/SkPath.h"
#include "include/core/SkPathBuilder.h"
#include "include/core/SkPathMeasure.h"
#include "include/core/SkPathUtils.h"
#include "include/effects/SkDashPathEffect.h"
#include "include/pathops/SkPathOps.h"

#include <boost/unordered/unordered_flat_map.hpp>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

module stucanvas.svgx;

namespace stucanvas::svgx {

SvgXPaint::SvgXPaint() = default;
SvgXPaint::~SvgXPaint() = default;
SvgXPaint::SvgXPaint(const SvgXPaint&) = default;
SvgXPaint& SvgXPaint::operator=(const SvgXPaint&) = default;
SvgXPaint::SvgXPaint(SvgXPaint&&) noexcept = default;
SvgXPaint& SvgXPaint::operator=(SvgXPaint&&) noexcept = default;
bool SvgXPaint::operator==(const SvgXPaint&) const = default;

SvgXImage::SvgXImage() = default;
SvgXImage::~SvgXImage() = default;
SvgXImage::SvgXImage(const SvgXImage&) = default;
SvgXImage& SvgXImage::operator=(const SvgXImage&) = default;
SvgXImage::SvgXImage(SvgXImage&&) noexcept = default;
SvgXImage& SvgXImage::operator=(SvgXImage&&) noexcept = default;
bool SvgXImage::operator==(const SvgXImage&) const = default;

SvgXFilterPrimitive::SvgXFilterPrimitive() = default;
SvgXFilterPrimitive::~SvgXFilterPrimitive() = default;
SvgXFilterPrimitive::SvgXFilterPrimitive(const SvgXFilterPrimitive&) = default;
SvgXFilterPrimitive& SvgXFilterPrimitive::operator=(const SvgXFilterPrimitive&) = default;
SvgXFilterPrimitive::SvgXFilterPrimitive(SvgXFilterPrimitive&&) noexcept = default;
SvgXFilterPrimitive& SvgXFilterPrimitive::operator=(SvgXFilterPrimitive&&) noexcept = default;
bool SvgXFilterPrimitive::operator==(const SvgXFilterPrimitive&) const = default;

SvgXClipPath::SvgXClipPath() = default;
SvgXClipPath::~SvgXClipPath() = default;
SvgXClipPath::SvgXClipPath(const SvgXClipPath&) = default;
SvgXClipPath& SvgXClipPath::operator=(const SvgXClipPath&) = default;
SvgXClipPath::SvgXClipPath(SvgXClipPath&&) noexcept = default;
SvgXClipPath& SvgXClipPath::operator=(SvgXClipPath&&) noexcept = default;
bool SvgXClipPath::operator==(const SvgXClipPath&) const = default;

SvgXMask::SvgXMask() = default;
SvgXMask::~SvgXMask() = default;
SvgXMask::SvgXMask(const SvgXMask&) = default;
SvgXMask& SvgXMask::operator=(const SvgXMask&) = default;
SvgXMask::SvgXMask(SvgXMask&&) noexcept = default;
SvgXMask& SvgXMask::operator=(SvgXMask&&) noexcept = default;
bool SvgXMask::operator==(const SvgXMask&) const = default;

SvgXGroup::SvgXGroup() = default;
SvgXGroup::~SvgXGroup() = default;
SvgXGroup::SvgXGroup(const SvgXGroup&) = default;
SvgXGroup& SvgXGroup::operator=(const SvgXGroup&) = default;
SvgXGroup::SvgXGroup(SvgXGroup&&) noexcept = default;
SvgXGroup& SvgXGroup::operator=(SvgXGroup&&) noexcept = default;
bool SvgXGroup::operator==(const SvgXGroup&) const = default;

namespace {

struct SvgXDocGuard {
    ScSvgXDocument doc{};
    ~SvgXDocGuard() { sc_usvg_free_document(&doc); }
};

SvgXTransform toTransform(const ScSvgXTransform& t) noexcept {
    return SvgXTransform{t.sx, t.ky, t.kx, t.sy, t.tx, t.ty};
}

SvgXRect toRect(const ScSvgXRect& r) noexcept {
    return SvgXRect{r.min_x, r.min_y, r.max_x, r.max_y};
}

SvgXColor toColor(const ScSvgXColor& c) noexcept {
    return SvgXColor{c.r, c.g, c.b, c.a};
}

std::string toStr(const char* s) {
    return s ? std::string(s) : std::string{};
}

SvgXBlendMode toBlendMode(std::uint8_t b) noexcept {
    switch (b) {
    case 0: return SvgXBlendMode::SrcOver;
    case 1: return SvgXBlendMode::Multiply;
    case 2: return SvgXBlendMode::Screen;
    case 3: return SvgXBlendMode::Overlay;
    case 4: return SvgXBlendMode::Darken;
    case 5: return SvgXBlendMode::Lighten;
    case 6: return SvgXBlendMode::ColorDodge;
    case 7: return SvgXBlendMode::ColorBurn;
    case 8: return SvgXBlendMode::HardLight;
    case 9: return SvgXBlendMode::SoftLight;
    case 10: return SvgXBlendMode::Difference;
    case 11: return SvgXBlendMode::Exclusion;
    case 12: return SvgXBlendMode::Hue;
    case 13: return SvgXBlendMode::Saturation;
    case 14: return SvgXBlendMode::Color;
    case 15: return SvgXBlendMode::Luminosity;
    case 16: return SvgXBlendMode::Plus;
    default: return SvgXBlendMode::SrcOver;
    }
}

SvgXGroup toGroup(const ScSvgXGroup& g);
SvgXNode toNode(const ScSvgXNode& n);

SvgXDocument toDocument(const ScSvgXDocument& d) {
    SvgXDocument out;
    out.width = d.width;
    out.height = d.height;
    out.root = toNode(d.root);
    return out;
}

SvgXPaint toPaint(const ScSvgXPaint& p) {
    SvgXPaint out;
    out.kind = static_cast<SvgXPaintKind>(p.kind);
    out.color = toColor(p.color);
    out.opacity = p.opacity;
    out.id = toStr(p.id);
    out.x1 = p.x1;
    out.y1 = p.y1;
    out.x2 = p.x2;
    out.y2 = p.y2;
    out.cx = p.cx;
    out.cy = p.cy;
    out.r = p.r;
    out.fx = p.fx;
    out.fy = p.fy;
    out.fr = p.fr;
    out.patternRect = toRect(p.pattern_rect);
    if (p.pattern_root != nullptr) {
        out.patternRoot.push_back(toGroup(*p.pattern_root));
    }
    out.spread = static_cast<SvgXSpreadMethod>(p.spread);
    out.transform = toTransform(p.transform);
    if (p.stops != nullptr && p.stop_count > 0) {
        out.stops.reserve(p.stop_count);
        for (std::uint32_t i = 0; i < p.stop_count; ++i) {
            out.stops.push_back(SvgXGradientStop{p.stops[i].offset, toColor(p.stops[i].color)});
        }
    }
    return out;
}

SvgXFill toFill(const ScSvgXFill& f) {
    SvgXFill out;
    if (f.present != 0) {
        out.present = true;
        out.paint = toPaint(f.paint);
        out.opacity = f.opacity;
        out.rule = static_cast<SvgXFillRule>(f.rule);
    }
    return out;
}

SvgXStroke toStroke(const ScSvgXStroke& s) {
    SvgXStroke out;
    if (s.present != 0) {
        out.present = true;
        out.paint = toPaint(s.paint);
        out.width = s.width;
        out.miterLimit = s.miter_limit;
        out.lineCap = static_cast<SvgXLineCap>(s.line_cap);
        out.lineJoin = static_cast<SvgXLineJoin>(s.line_join);
        out.opacity = s.opacity;
        out.dashOffset = s.dash_offset;
        if (s.dasharray != nullptr && s.dasharray_count > 0) {
            out.dasharray.assign(s.dasharray, s.dasharray + s.dasharray_count);
        }
    }
    return out;
}

std::vector<SvgXPathSegment> toSegments(const ScSvgXPathSegment* segs, std::uint32_t count) {
    std::vector<SvgXPathSegment> out;
    if (segs != nullptr && count > 0) {
        out.reserve(count);
        for (std::uint32_t i = 0; i < count; ++i) {
            const auto& s = segs[i];
            out.push_back(SvgXPathSegment{
                static_cast<SvgXPathVerb>(s.verb), s.x0, s.y0, s.x1, s.y1, s.x2, s.y2});
        }
    }
    return out;
}

SvgXPath toPath(const ScSvgXPath& p) {
    SvgXPath out;
    out.segments = toSegments(p.segments, p.segment_count);
    out.fill = toFill(p.fill);
    out.stroke = toStroke(p.stroke);
    out.visible = (p.visible != 0);
    out.paintOrder = static_cast<SvgXPaintOrder>(p.paint_order);
    out.renderingMode = static_cast<SvgXShapeRendering>(p.rendering_mode);
    out.boundingBox = toRect(p.bounding_box);
    out.absBoundingBox = toRect(p.abs_bounding_box);
    out.strokeBoundingBox = toRect(p.stroke_bounding_box);
    out.absStrokeBoundingBox = toRect(p.abs_stroke_bounding_box);
    return out;
}

SvgXImage toImage(const ScSvgXImage& img) {
    SvgXImage out;
    out.kind = static_cast<SvgXImageKind>(img.kind);
    out.renderingMode = img.rendering_mode;
    out.visible = (img.visible != 0);
    out.width = img.width;
    out.height = img.height;
    if (img.bytes != nullptr && img.byte_count > 0) {
        out.bytes.assign(img.bytes, img.bytes + img.byte_count);
    }
    if (img.sub_svg != nullptr) {
        out.subSvg.push_back(toDocument(*img.sub_svg));
    }
    out.boundingBox = toRect(img.bounding_box);
    out.absBoundingBox = toRect(img.abs_bounding_box);
    return out;
}

SvgXFilterInput toFilterInput(const ScSvgXFilterInput& in) {
    return SvgXFilterInput{static_cast<SvgXFilterInputKind>(in.kind), toStr(in.reference)};
}

SvgXTransferFunction toTransferFn(const ScSvgXTransferFunction& tf) {
    SvgXTransferFunction out;
    out.kind = tf.kind;
    if (tf.values != nullptr && tf.value_count > 0) {
        out.values.assign(tf.values, tf.values + tf.value_count);
    }
    out.slope = tf.slope;
    out.intercept = tf.intercept;
    out.amplitude = tf.amplitude;
    out.exponent = tf.exponent;
    out.offset = tf.offset;
    return out;
}

SvgXFilterPrimitive toFilterPrimitive(const ScSvgXFilterPrimitive& p) {
    SvgXFilterPrimitive out;
    out.rect = toRect(p.rect);
    out.colorInterpolation = p.color_interpolation;
    out.result = toStr(p.result);
    out.kind = static_cast<SvgXFilterKind>(p.kind);
    out.input1 = toFilterInput(p.input1);
    out.input2 = toFilterInput(p.input2);
    if (p.merge_inputs != nullptr && p.merge_input_count > 0) {
        out.mergeInputs.reserve(p.merge_input_count);
        for (std::uint32_t i = 0; i < p.merge_input_count; ++i) {
            out.mergeInputs.push_back(toFilterInput(p.merge_inputs[i]));
        }
    }
    out.modeOrOp = p.mode_or_op;
    out.edgeMode = p.edge_mode;
    out.xChannel = p.x_channel;
    out.yChannel = p.y_channel;
    out.flag0 = (p.flag0 != 0);
    out.f0 = p.f0;
    out.f1 = p.f1;
    out.f2 = p.f2;
    out.f3 = p.f3;
    out.i0 = p.i0;
    out.i1 = p.i1;
    out.u0 = p.u0;
    out.u1 = p.u1;
    out.color = toColor(p.color);
    out.opacity = p.opacity;
    if (p.matrix_values != nullptr && p.matrix_value_count > 0) {
        out.matrixValues.assign(p.matrix_values, p.matrix_values + p.matrix_value_count);
    }
    out.funcR = toTransferFn(p.func_r);
    out.funcG = toTransferFn(p.func_g);
    out.funcB = toTransferFn(p.func_b);
    out.funcA = toTransferFn(p.func_a);
    out.lightSource = SvgXLightSource{
        p.light_source.kind,
        p.light_source.azimuth,
        p.light_source.elevation,
        p.light_source.x,
        p.light_source.y,
        p.light_source.z,
        p.light_source.points_at_x,
        p.light_source.points_at_y,
        p.light_source.points_at_z,
        p.light_source.specular_exponent,
        p.light_source.has_limiting_cone_angle != 0,
        p.light_source.limiting_cone_angle
    };
    if (p.filter_image_root != nullptr) {
        out.filterImageRoot.push_back(toGroup(*p.filter_image_root));
    }
    return out;
}

SvgXText toText(const ScSvgXText& t) {
    SvgXText out;
    out.renderingMode = t.rendering_mode;
    out.writingMode = t.writing_mode;
    if (t.dx && t.dx_count > 0) out.dx.assign(t.dx, t.dx + t.dx_count);
    if (t.dy && t.dy_count > 0) out.dy.assign(t.dy, t.dy + t.dy_count);
    if (t.rotate && t.rotate_count > 0) out.rotate.assign(t.rotate, t.rotate + t.rotate_count);
    if (t.chunks && t.chunk_count > 0) {
        out.chunks.reserve(t.chunk_count);
        for (std::uint32_t ci = 0; ci < t.chunk_count; ++ci) {
            const auto& c = t.chunks[ci];
            SvgXTextChunk chunk;
            chunk.hasX = (c.has_x != 0);
            chunk.hasY = (c.has_y != 0);
            chunk.x = c.x;
            chunk.y = c.y;
            chunk.anchor = c.anchor;
            chunk.flowKind = c.flow_kind;
            chunk.textPath.id = toStr(c.text_path.id);
            chunk.textPath.startOffset = c.text_path.start_offset;
            chunk.textPath.segments = toSegments(c.text_path.segments, c.text_path.segment_count);
            chunk.text = toStr(c.text);
            if (c.spans && c.span_count > 0) {
                chunk.spans.reserve(c.span_count);
                for (std::uint32_t si = 0; si < c.span_count; ++si) {
                    const auto& sp = c.spans[si];
                    SvgXTextSpan span;
                    span.start = sp.start;
                    span.end = sp.end;
                    span.fill = toFill(sp.fill);
                    span.stroke = toStroke(sp.stroke);
                    span.paintOrder = static_cast<SvgXPaintOrder>(sp.paint_order);
                    if (sp.font.families && sp.font.family_count > 0) {
                        span.font.families.reserve(sp.font.family_count);
                        for (std::uint32_t fi = 0; fi < sp.font.family_count; ++fi) {
                            span.font.families.push_back(toStr(sp.font.families[fi]));
                        }
                    }
                    span.font.style = sp.font.style;
                    span.font.stretch = sp.font.stretch;
                    span.font.weight = sp.font.weight;
                    if (sp.font.variations && sp.font.variation_count > 0) {
                        span.font.variations.reserve(sp.font.variation_count);
                        for (std::uint32_t vi = 0; vi < sp.font.variation_count; ++vi) {
                            const auto& v = sp.font.variations[vi];
                            span.font.variations.push_back(SvgXFontVariation{
                                {v.tag[0], v.tag[1], v.tag[2], v.tag[3]}, v.value});
                        }
                    }
                    span.fontSize = sp.font_size;
                    span.smallCaps = (sp.small_caps != 0);
                    span.applyKerning = (sp.apply_kerning != 0);
                    span.opticalSizing = sp.optical_sizing;
                    span.decoration.underline = SvgXTextDecorationStyle{
                        sp.decoration.underline.present != 0,
                        toFill(sp.decoration.underline.fill),
                        toStroke(sp.decoration.underline.stroke)};
                    span.decoration.overline = SvgXTextDecorationStyle{
                        sp.decoration.overline.present != 0,
                        toFill(sp.decoration.overline.fill),
                        toStroke(sp.decoration.overline.stroke)};
                    span.decoration.lineThrough = SvgXTextDecorationStyle{
                        sp.decoration.line_through.present != 0,
                        toFill(sp.decoration.line_through.fill),
                        toStroke(sp.decoration.line_through.stroke)};
                    span.dominantBaseline = sp.dominant_baseline;
                    span.alignmentBaseline = sp.alignment_baseline;
                    if (sp.baseline_shifts && sp.baseline_shift_count > 0) {
                        span.baselineShifts.reserve(sp.baseline_shift_count);
                        for (std::uint32_t bi = 0; bi < sp.baseline_shift_count; ++bi) {
                            span.baselineShifts.push_back(SvgXBaselineShift{
                                sp.baseline_shifts[bi].kind, sp.baseline_shifts[bi].value});
                        }
                    }
                    span.visible = (sp.visible != 0);
                    span.letterSpacing = sp.letter_spacing;
                    span.wordSpacing = sp.word_spacing;
                    span.hasTextLength = (sp.has_text_length != 0);
                    span.textLength = sp.text_length;
                    span.lengthAdjust = sp.length_adjust;
                    chunk.spans.push_back(std::move(span));
                }
            }
            out.chunks.push_back(std::move(chunk));
        }
    }
    out.boundingBox = toRect(t.bounding_box);
    out.absBoundingBox = toRect(t.abs_bounding_box);
    out.strokeBoundingBox = toRect(t.stroke_bounding_box);
    out.absStrokeBoundingBox = toRect(t.abs_stroke_bounding_box);
    out.flattened = toGroup(t.flattened);
    return out;
}

SvgXClipPath toClipPath(const ScSvgXClipPath& cp) {
    SvgXClipPath out;
    if (cp.present != 0) {
        out.present = true;
        out.id = toStr(cp.id);
        out.transform = toTransform(cp.transform);
        if (cp.nested_clip_path != nullptr) {
            out.nestedClipPath.push_back(toClipPath(*cp.nested_clip_path));
        }
        if (cp.root != nullptr) {
            out.root.push_back(toGroup(*cp.root));
        }
    }
    return out;
}

SvgXMask toMask(const ScSvgXMask& m) {
    SvgXMask out;
    if (m.present != 0) {
        out.present = true;
        out.id = toStr(m.id);
        out.kind = static_cast<SvgXMaskKind>(m.kind);
        out.rect = toRect(m.rect);
        if (m.nested_mask != nullptr) {
            out.nestedMask.push_back(toMask(*m.nested_mask));
        }
        if (m.root != nullptr) {
            out.root.push_back(toGroup(*m.root));
        }
    }
    return out;
}

SvgXNode toNode(const ScSvgXNode& n) {
    SvgXNode out;
    out.id = toStr(n.id);
    out.absTransform = toTransform(n.abs_transform);
    const auto k = static_cast<SvgXNodeKind>(n.kind);
    if (k == SvgXNodeKind::Group) {
        SvgXGroup g = toGroup(n.group);
        out.skia.blendMode = g.blendMode;
        out.skia.saveLayer = g.shouldIsolate;
        out.payload = std::move(g);
    } else if (k == SvgXNodeKind::Path) {
        SvgXPath p = toPath(n.path);
        out.skia.antiAlias = (p.renderingMode == SvgXShapeRendering::GeometricPrecision);
        out.payload = std::move(p);
    } else if (k == SvgXNodeKind::Image) {
        out.payload = toImage(n.image);
    } else if (k == SvgXNodeKind::Text) {
        out.payload = toText(n.text);
    }
    return out;
}

SvgXGroup toGroup(const ScSvgXGroup& g) {
    SvgXGroup out;
    out.transform = toTransform(g.transform);
    out.opacity = g.opacity;
    out.blendMode = toBlendMode(g.blend_mode);
    out.isolate = (g.isolate != 0);
    out.shouldIsolate = (g.should_isolate != 0);
    out.clipPath = toClipPath(g.clip_path);
    out.mask = toMask(g.mask);
    if (g.filters != nullptr && g.filter_count > 0) {
        out.filters.reserve(g.filter_count);
        for (std::uint32_t fi = 0; fi < g.filter_count; ++fi) {
            const auto& f = g.filters[fi];
            SvgXFilter filter;
            filter.id = toStr(f.id);
            filter.rect = toRect(f.rect);
            if (f.primitives != nullptr && f.primitive_count > 0) {
                filter.primitives.reserve(f.primitive_count);
                for (std::uint32_t pi = 0; pi < f.primitive_count; ++pi) {
                    filter.primitives.push_back(toFilterPrimitive(f.primitives[pi]));
                }
            }
            out.filters.push_back(std::move(filter));
        }
    }
    out.boundingBox = toRect(g.bounding_box);
    out.absBoundingBox = toRect(g.abs_bounding_box);
    out.strokeBoundingBox = toRect(g.stroke_bounding_box);
    out.absStrokeBoundingBox = toRect(g.abs_stroke_bounding_box);
    out.layerBoundingBox = toRect(g.layer_bounding_box);
    out.absLayerBoundingBox = toRect(g.abs_layer_bounding_box);
    if (g.children != nullptr && g.child_count > 0) {
        out.children.reserve(g.child_count);
        for (std::uint32_t i = 0; i < g.child_count; ++i) {
            out.children.push_back(toNode(g.children[i]));
        }
    }
    return out;
}

} // namespace

std::uint32_t usvgBackendVersion() noexcept {
    return sc_usvg_version();
}

SvgXDocument parseSvgX(std::string_view svgUtf8) {
    if (svgUtf8.empty()) throw std::invalid_argument("SVG input must not be empty");

    constexpr std::size_t kMaxCacheEntries = 256;
    constexpr std::size_t kMaxCacheStringBytes = 2U * 1024U * 1024U;
    struct SvHash {
        using is_transparent = void;
        std::size_t operator()(std::string_view sv) const noexcept {
            return std::hash<std::string_view>{}(sv);
        }
    };
    static std::mutex cacheMtx;
    static boost::unordered_flat_map<std::string, SvgXDocument, SvHash, std::equal_to<>> cacheMap;
    static std::deque<std::string> cacheOrder;

    if (svgUtf8.size() <= kMaxCacheStringBytes) {
        std::lock_guard<std::mutex> lock(cacheMtx);
        if (auto it = cacheMap.find(svgUtf8); it != cacheMap.end()) {
            return it->second;
        }
    }

    SvgXDocGuard guard;
    const int status = sc_usvg_parse_str(svgUtf8.data(), svgUtf8.size(), &guard.doc);
    if (status != 0) throw std::runtime_error("usvg failed to parse SVG document");
    SvgXDocument parsed = toDocument(guard.doc);

    if (svgUtf8.size() <= kMaxCacheStringBytes) {
        std::lock_guard<std::mutex> lock(cacheMtx);
        std::string key(svgUtf8);
        if (cacheMap.find(key) == cacheMap.end()) {
            if (cacheOrder.size() >= kMaxCacheEntries) {
                cacheMap.erase(cacheOrder.front());
                cacheOrder.pop_front();
            }
            cacheOrder.push_back(key);
            cacheMap.emplace(std::move(key), parsed);
        }
    }
    return parsed;
}

namespace {

struct TypstStringGuard {
    char* ptr{nullptr};
    std::size_t len{0};
    ~TypstStringGuard() {
        if (ptr != nullptr) {
            sc_typst_free_string(ptr, len);
        }
    }
    std::string toString() const {
        return ptr != nullptr ? std::string(ptr, len) : std::string{};
    }
};

bool looksLikeExistingFile(std::string_view input) {
    if (input.empty() || input.find('\n') != std::string_view::npos || input.find('\r') != std::string_view::npos) {
        return false;
    }
    std::error_code ec;
    return std::filesystem::is_regular_file(std::filesystem::path(input), ec);
}

std::string compileTypstStrImpl(std::string_view typstUtf8, std::string_view rootDir, int pageIndex) {
    if (typstUtf8.empty()) {
        throw std::invalid_argument("Typst source must not be empty");
    }
    TypstStringGuard svgGuard;
    TypstStringGuard errGuard;
    const int rc = sc_typst_compile_str_to_svg(
        typstUtf8.data(), typstUtf8.size(),
        rootDir.empty() ? nullptr : rootDir.data(), rootDir.size(),
        pageIndex,
        &svgGuard.ptr, &svgGuard.len,
        &errGuard.ptr, &errGuard.len);
    if (rc != 0) {
        throw std::runtime_error("Typst compilation failed: " + errGuard.toString());
    }
    return svgGuard.toString();
}

std::string compileTypstFileImpl(std::string_view filePath, int pageIndex) {
    if (filePath.empty()) {
        throw std::invalid_argument("Typst file path must not be empty");
    }
    TypstStringGuard svgGuard;
    TypstStringGuard errGuard;
    const int rc = sc_typst_compile_file_to_svg(
        filePath.data(), filePath.size(),
        pageIndex,
        &svgGuard.ptr, &svgGuard.len,
        &errGuard.ptr, &errGuard.len);
    if (rc != 0) {
        throw std::runtime_error("Typst file compilation failed: " + errGuard.toString());
    }
    return svgGuard.toString();
}

} // namespace

std::string compileTypstToSvgString(std::string_view typstSourceOrPath, int pageIndex) {
    if (looksLikeExistingFile(typstSourceOrPath)) {
        return compileTypstFileImpl(typstSourceOrPath, pageIndex);
    }
    return compileTypstStrImpl(typstSourceOrPath, {}, pageIndex);
}

namespace {

SvgXDocument fitSvgXToTargetRect(SvgXDocument doc, const SvgXRect& targetCanvasRect) {
    const double targetW = targetCanvasRect.maxX - targetCanvasRect.minX;
    const double targetH = targetCanvasRect.maxY - targetCanvasRect.minY;
    if (!std::isfinite(targetCanvasRect.minX) || !std::isfinite(targetCanvasRect.minY) ||
        !std::isfinite(targetCanvasRect.maxX) || !std::isfinite(targetCanvasRect.maxY) ||
        !(targetW > 0.0) || !(targetH > 0.0)) {
        throw std::invalid_argument("createSVGXFromTypst: targetCanvasRect must have positive finite width and height");
    }
    const double srcW = std::max(1e-6, doc.width);
    const double srcH = std::max(1e-6, doc.height);
    const double scale = std::min(targetW / srcW, targetH / srcH);
    const double fittedW = srcW * scale;
    const double fittedH = srcH * scale;
    const double tx = targetCanvasRect.minX + 0.5 * (targetW - fittedW);
    const double ty = targetCanvasRect.minY + 0.5 * (targetH - fittedH);
    SvgXGroup wrapper{};
    wrapper.transform = SvgXTransform{.sx = scale, .sy = scale, .tx = tx, .ty = ty};
    wrapper.children.push_back(std::move(doc.root));
    doc.width = std::max(targetCanvasRect.maxX, targetW);
    doc.height = std::max(targetCanvasRect.maxY, targetH);
    doc.root.payload = std::move(wrapper);
    return doc;
}

bool typstSourceMayDependOnExternalFiles(std::string_view src) noexcept {
    return src.find("import") != std::string_view::npos ||
           src.find("include") != std::string_view::npos ||
           src.find("image") != std::string_view::npos ||
           src.find("read(") != std::string_view::npos ||
           src.find("csv(") != std::string_view::npos ||
           src.find("json(") != std::string_view::npos ||
           src.find("yaml(") != std::string_view::npos ||
           src.find("toml(") != std::string_view::npos ||
           src.find("xml(") != std::string_view::npos;
}

class TypstSvgXCache {
public:
    static TypstSvgXCache& instance() {
        static TypstSvgXCache cache;
        return cache;
    }

    bool tryGet(const std::string& key, SvgXDocument& out) {
        std::lock_guard<std::mutex> lock(mu_);
        auto it = map_.find(key);
        if (it == map_.end()) {
            return false;
        }
        // Touch LRU order
        auto ordIt = std::find(order_.begin(), order_.end(), key);
        if (ordIt != order_.end()) {
            order_.erase(ordIt);
        }
        order_.push_back(key);
        out = it->second;
        return true;
    }

    void put(std::string key, const SvgXDocument& doc) {
        std::lock_guard<std::mutex> lock(mu_);
        if (auto it = map_.find(key); it != map_.end()) {
            it->second = doc;
            auto ordIt = std::find(order_.begin(), order_.end(), key);
            if (ordIt != order_.end()) {
                order_.erase(ordIt);
            }
            order_.push_back(std::move(key));
            return;
        }
        while (map_.size() >= kMaxEntries && !order_.empty()) {
            map_.erase(order_.front());
            order_.pop_front();
        }
        order_.push_back(key);
        map_.emplace(std::move(key), doc);
    }

private:
    static constexpr std::size_t kMaxEntries = 64;
    std::mutex mu_;
    std::deque<std::string> order_;
    std::unordered_map<std::string, SvgXDocument> map_;
};

std::string makeTypstStrCacheKey(std::string_view typstUtf8, std::string_view rootDir, int pageIndex) {
    std::string key;
    key.reserve(typstUtf8.size() + rootDir.size() + 32);
    key.append("S|");
    key.append(std::to_string(pageIndex));
    key.push_back('|');
    key.append(rootDir);
    key.push_back('|');
    key.append(typstUtf8);
    return key;
}

SvgXDocument getOrCompileTypstStringDoc(std::string_view typstUtf8,
                                        std::string_view rootDir,
                                        int pageIndex) {
    if (!typstSourceMayDependOnExternalFiles(typstUtf8)) {
        const std::string key = makeTypstStrCacheKey(typstUtf8, rootDir, pageIndex);
        SvgXDocument cached;
        if (TypstSvgXCache::instance().tryGet(key, cached)) {
            return cached;
        }
        SvgXDocument doc = parseSvgX(compileTypstStrImpl(typstUtf8, rootDir, pageIndex));
        TypstSvgXCache::instance().put(key, doc);
        return doc;
    }
    return parseSvgX(compileTypstStrImpl(typstUtf8, rootDir, pageIndex));
}

} // namespace

SvgXDocument createSVGXFromTypst(std::string_view typstSourceOrPath,
                                 const SvgXRect& targetCanvasRect,
                                 int pageIndex) {
    if (looksLikeExistingFile(typstSourceOrPath)) {
        return createSVGXFromTypstFile(typstSourceOrPath, targetCanvasRect, pageIndex);
    }
    return createSVGXFromTypstString(typstSourceOrPath, targetCanvasRect, {}, pageIndex);
}

SvgXDocument createSVGXFromTypstString(std::string_view typstUtf8,
                                       const SvgXRect& targetCanvasRect,
                                       std::string_view rootDir,
                                       int pageIndex) {
    return fitSvgXToTargetRect(getOrCompileTypstStringDoc(typstUtf8, rootDir, pageIndex), targetCanvasRect);
}

SvgXDocument createSVGXFromTypstFile(std::string_view filePath,
                                     const SvgXRect& targetCanvasRect,
                                     int pageIndex) {
    const std::string svgStr = compileTypstFileImpl(filePath, pageIndex);
    return fitSvgXToTargetRect(parseSvgX(svgStr), targetCanvasRect);
}

namespace {

template <class Fn>
void visitNodeTree(SvgXNode& node, const Fn& fn) {
    fn(node);
    if (auto* g = node.tryGroup()) {
        for (auto& child : g->children) visitNodeTree(child, fn);
    } else if (auto* t = node.tryText()) {
        for (auto& child : t->flattened.children) visitNodeTree(child, fn);
    }
}

template <class Fn>
void visitNodeTreeConst(const SvgXNode& node, const Fn& fn) {
    fn(node);
    if (const auto* g = node.tryGroup()) {
        for (const auto& child : g->children) visitNodeTreeConst(child, fn);
    } else if (const auto* t = node.tryText()) {
        for (const auto& child : t->flattened.children) visitNodeTreeConst(child, fn);
    }
}

} // namespace

std::size_t SvgXNode::nodeCount() const noexcept {
    std::size_t count = 1;
    if (const auto* g = tryGroup()) {
        for (const auto& child : g->children) count += child.nodeCount();
    } else if (const auto* t = tryText()) {
        for (const auto& child : t->flattened.children) count += child.nodeCount();
    }
    return count;
}

std::size_t SvgXNode::childCount() const noexcept {
    if (const auto* g = tryGroup()) return g->children.size();
    if (const auto* t = tryText()) return t->flattened.children.size();
    return 0;
}

SvgXNode* SvgXNode::findById(std::string_view targetId) noexcept {
    if (!targetId.empty() && id == targetId) return this;
    if (auto* g = tryGroup()) {
        for (auto& child : g->children) {
            if (auto* found = child.findById(targetId)) return found;
        }
    } else if (auto* t = tryText()) {
        for (auto& child : t->flattened.children) {
            if (auto* found = child.findById(targetId)) return found;
        }
    }
    return nullptr;
}

const SvgXNode* SvgXNode::findById(std::string_view targetId) const noexcept {
    return const_cast<SvgXNode*>(this)->findById(targetId);
}

std::vector<SvgXNode*> SvgXNode::findAllByKind(SvgXNodeKind targetKind) {
    std::vector<SvgXNode*> out;
    visitNodeTree(*this, [&](SvgXNode& n) {
        if (n.kind() == targetKind) out.push_back(&n);
    });
    return out;
}

std::vector<const SvgXNode*> SvgXNode::findAllByKind(SvgXNodeKind targetKind) const {
    std::vector<const SvgXNode*> out;
    visitNodeTreeConst(*this, [&](const SvgXNode& n) {
        if (n.kind() == targetKind) out.push_back(&n);
    });
    return out;
}

std::vector<SvgXNode*> SvgXNode::findByIdPrefix(std::string_view prefix) {
    std::vector<SvgXNode*> out;
    if (prefix.empty()) return out;
    visitNodeTree(*this, [&](SvgXNode& n) {
        if (n.id.starts_with(prefix)) out.push_back(&n);
    });
    return out;
}

std::vector<const SvgXNode*> SvgXNode::findByIdPrefix(std::string_view prefix) const {
    std::vector<const SvgXNode*> out;
    if (prefix.empty()) return out;
    visitNodeTreeConst(*this, [&](const SvgXNode& n) {
        if (n.id.starts_with(prefix)) out.push_back(&n);
    });
    return out;
}

std::optional<SvgXRect> SvgXNode::boundingBox() const noexcept {
    if (const auto* g = tryGroup()) return g->boundingBox;
    if (const auto* p = tryPath()) return p->boundingBox;
    if (const auto* im = tryImage()) return im->boundingBox;
    if (const auto* t = tryText()) return t->boundingBox;
    return std::nullopt;
}

std::optional<SvgXRect> SvgXNode::absBoundingBox() const noexcept {
    if (const auto* g = tryGroup()) return g->absBoundingBox;
    if (const auto* p = tryPath()) return p->absBoundingBox;
    if (const auto* im = tryImage()) return im->absBoundingBox;
    if (const auto* t = tryText()) return t->absBoundingBox;
    return std::nullopt;
}

double SvgXNode::opacity() const noexcept {
    if (const auto* g = tryGroup()) return g->opacity;
    if (const auto* p = tryPath()) return p->fill.present ? p->fill.opacity : p->stroke.opacity;
    if (const auto* t = tryText()) return t->flattened.opacity;
    return skia.alpha;
}

bool SvgXNode::isVisible() const noexcept {
    if (const auto* p = tryPath()) return p->visible;
    if (const auto* im = tryImage()) return im->visible;
    if (const auto* g = tryGroup()) return g->opacity > 0.0;
    return true;
}

const SvgXTransform& SvgXNode::transform() const noexcept {
    if (const auto* g = tryGroup()) return g->transform;
    if (const auto* t = tryText()) return t->flattened.transform;
    return absTransform;
}

const SvgXPaint* SvgXNode::fillPaint() const noexcept {
    if (const auto* p = tryPath()) return p->fill.present ? &p->fill.paint : nullptr;
    return nullptr;
}

const SvgXStroke* SvgXNode::stroke() const noexcept {
    if (const auto* p = tryPath()) return p->stroke.present ? &p->stroke : nullptr;
    return nullptr;
}

void SvgXNode::forEach(const std::function<void(SvgXNode&)>& visitor) {
    if (!visitor) return;
    visitNodeTree(*this, visitor);
}

void SvgXNode::forEach(const std::function<void(const SvgXNode&)>& visitor) const {
    if (!visitor) return;
    visitNodeTreeConst(*this, visitor);
}

SvgXNode& SvgXNode::setTransform(const SvgXTransform& t) noexcept {
    if (auto* g = tryGroup()) {
        g->transform = t;
    } else if (auto* txt = tryText()) {
        txt->flattened.transform = t;
    } else {
        absTransform = t;
    }
    return *this;
}

SvgXNode& SvgXNode::translate(double dx, double dy) noexcept {
    if (auto* g = tryGroup()) {
        g->transform.tx += dx;
        g->transform.ty += dy;
    } else if (auto* txt = tryText()) {
        txt->flattened.transform.tx += dx;
        txt->flattened.transform.ty += dy;
    } else {
        absTransform.tx += dx;
        absTransform.ty += dy;
    }
    return *this;
}

SvgXNode& SvgXNode::scale(double sx, double sy) noexcept {
    if (auto* g = tryGroup()) {
        g->transform.sx *= sx;
        g->transform.sy *= sy;
    } else if (auto* txt = tryText()) {
        txt->flattened.transform.sx *= sx;
        txt->flattened.transform.sy *= sy;
    } else {
        absTransform.sx *= sx;
        absTransform.sy *= sy;
    }
    return *this;
}

SvgXNode& SvgXNode::setOpacity(double value) noexcept {
    const double clamped = std::clamp(value, 0.0, 1.0);
    if (auto* g = tryGroup()) {
        g->opacity = clamped;
    } else if (auto* p = tryPath()) {
        p->fill.opacity = clamped;
        p->stroke.opacity = clamped;
    } else if (auto* t = tryText()) {
        t->flattened.opacity = clamped;
    }
    return *this;
}

SvgXNode& SvgXNode::setAlpha(double alpha) noexcept {
    skia.alpha = std::clamp(alpha, 0.0, 1.0);
    return *this;
}

SvgXNode& SvgXNode::setVisible(bool visible) noexcept {
    if (auto* p = tryPath()) {
        p->visible = visible;
    } else if (auto* im = tryImage()) {
        im->visible = visible;
    } else if (auto* g = tryGroup()) {
        g->opacity = visible ? (g->opacity > 0.0 ? g->opacity : 1.0) : 0.0;
    }
    return *this;
}

SvgXNode& SvgXNode::setTrimPath(double startT, double stopT, bool inverted) noexcept {
    const double s = std::clamp(startT, 0.0, 1.0);
    const double e = std::clamp(stopT, 0.0, 1.0);
    skia.trimPath.enabled = true;
    skia.trimPath.startT = s;
    skia.trimPath.stopT = e;
    skia.trimPath.inverted = inverted;
    if (auto* g = tryGroup()) {
        for (auto& child : g->children) child.setTrimPath(s, e, inverted);
    } else if (auto* t = tryText()) {
        for (auto& child : t->flattened.children) child.setTrimPath(s, e, inverted);
    }
    return *this;
}

SvgXNode& SvgXNode::clearTrimPath() noexcept {
    skia.trimPath.enabled = false;
    if (auto* g = tryGroup()) {
        for (auto& child : g->children) child.clearTrimPath();
    } else if (auto* t = tryText()) {
        for (auto& child : t->flattened.children) child.clearTrimPath();
    }
    return *this;
}

SvgXNode& SvgXNode::setFillColor(SvgXColor color) noexcept {
    visitNodeTree(*this, [&](SvgXNode& n) {
        if (auto* p = n.tryPath()) {
            p->fill.present = true;
            p->fill.paint.kind = SvgXPaintKind::Color;
            p->fill.paint.color = color;
        }
    });
    return *this;
}

SvgXNode& SvgXNode::setFillOpacity(double value) noexcept {
    const double clamped = std::clamp(value, 0.0, 1.0);
    visitNodeTree(*this, [&](SvgXNode& n) {
        if (auto* p = n.tryPath()) {
            p->fill.opacity = clamped;
        }
    });
    return *this;
}

SvgXNode& SvgXNode::setStrokeColor(SvgXColor color) noexcept {
    visitNodeTree(*this, [&](SvgXNode& n) {
        if (auto* p = n.tryPath()) {
            p->stroke.present = true;
            p->stroke.paint.kind = SvgXPaintKind::Color;
            p->stroke.paint.color = color;
        }
    });
    return *this;
}

SvgXNode& SvgXNode::setStrokeWidth(double width) noexcept {
    const double w = std::max(0.0, width);
    visitNodeTree(*this, [&](SvgXNode& n) {
        if (auto* p = n.tryPath()) {
            p->stroke.present = true;
            p->stroke.width = w;
        }
    });
    return *this;
}

SvgXNode& SvgXNode::setStrokeOpacity(double value) noexcept {
    const double clamped = std::clamp(value, 0.0, 1.0);
    visitNodeTree(*this, [&](SvgXNode& n) {
        if (auto* p = n.tryPath()) {
            p->stroke.opacity = clamped;
        }
    });
    return *this;
}

SvgXNode& SvgXNode::setDashArray(std::vector<double> dashes, double dashOffset) {
    visitNodeTree(*this, [&](SvgXNode& n) {
        if (auto* p = n.tryPath()) {
            p->stroke.present = true;
            p->stroke.dasharray = dashes;
            p->stroke.dashOffset = dashOffset;
        }
    });
    return *this;
}

SvgXNode& SvgXNode::appendChild(SvgXNode child) {
    if (auto* g = tryGroup()) {
        g->children.push_back(std::move(child));
        return g->children.back();
    }
    throw std::logic_error("SvgXNode::appendChild: node is not a Group");
}

bool SvgXNode::removeChildById(std::string_view targetId) noexcept {
    if (targetId.empty()) return false;
    if (auto* g = tryGroup()) {
        auto it = std::remove_if(g->children.begin(), g->children.end(), [&](const SvgXNode& c) {
            return c.id == targetId;
        });
        if (it != g->children.end()) {
            g->children.erase(it, g->children.end());
            return true;
        }
        for (auto& child : g->children) {
            if (child.removeChildById(targetId)) return true;
        }
    }
    return false;
}

SvgXNode& SvgXDocument::requireById(std::string_view id) {
    if (auto* n = findById(id)) return *n;
    throw std::out_of_range("SvgXDocument::requireById: node id not found: " + std::string(id));
}

const SvgXNode& SvgXDocument::requireById(std::string_view id) const {
    if (const auto* n = findById(id)) return *n;
    throw std::out_of_range("SvgXDocument::requireById: node id not found: " + std::string(id));
}

std::vector<std::string> SvgXDocument::allIds() const {
    std::vector<std::string> ids;
    root.forEach([&](const SvgXNode& n) {
        if (!n.id.empty()) ids.push_back(n.id);
    });
    return ids;
}

bool SvgXDocument::setNodeTransform(std::string_view id, const SvgXTransform& t) noexcept {
    if (auto* n = findById(id)) {
        n->setTransform(t);
        return true;
    }
    return false;
}

bool SvgXDocument::translateNode(std::string_view id, double dx, double dy) noexcept {
    if (auto* n = findById(id)) {
        n->translate(dx, dy);
        return true;
    }
    return false;
}

bool SvgXDocument::scaleNode(std::string_view id, double sx, double sy) noexcept {
    if (auto* n = findById(id)) {
        n->scale(sx, sy);
        return true;
    }
    return false;
}

bool SvgXDocument::setNodeOpacity(std::string_view id, double opacity) noexcept {
    if (auto* n = findById(id)) {
        n->setOpacity(opacity);
        return true;
    }
    return false;
}

bool SvgXDocument::setNodeAlpha(std::string_view id, double alpha) noexcept {
    if (auto* n = findById(id)) {
        n->setAlpha(alpha);
        return true;
    }
    return false;
}

bool SvgXDocument::setNodeVisible(std::string_view id, bool visible) noexcept {
    if (auto* n = findById(id)) {
        n->setVisible(visible);
        return true;
    }
    return false;
}

bool SvgXDocument::setNodeTrimPath(std::string_view id, double startT, double stopT, bool inverted) noexcept {
    if (auto* n = findById(id)) {
        n->setTrimPath(startT, stopT, inverted);
        return true;
    }
    return false;
}

bool SvgXDocument::setNodeFillColor(std::string_view id, SvgXColor color) noexcept {
    if (auto* n = findById(id)) {
        n->setFillColor(color);
        return true;
    }
    return false;
}

bool SvgXDocument::setNodeStrokeColor(std::string_view id, SvgXColor color) noexcept {
    if (auto* n = findById(id)) {
        n->setStrokeColor(color);
        return true;
    }
    return false;
}

bool SvgXDocument::setNodeStrokeWidth(std::string_view id, double strokeWidth) noexcept {
    if (auto* n = findById(id)) {
        n->setStrokeWidth(strokeWidth);
        return true;
    }
    return false;
}

bool SvgXDocument::appendToGroup(std::string_view groupId, SvgXNode child) {
    if (auto* n = findById(groupId); n && n->isGroup()) {
        n->appendChild(std::move(child));
        return true;
    }
    return false;
}

std::size_t countSvgXNodes(const SvgXNode& node) noexcept {
    return node.nodeCount();
}

SvgXNode* findSvgXNodeById(SvgXNode& node, std::string_view id) noexcept {
    return node.findById(id);
}

const SvgXNode* findSvgXNodeById(const SvgXNode& node, std::string_view id) noexcept {
    return node.findById(id);
}

void setSvgXNodeTransform(SvgXNode& node, const SvgXTransform& transform) noexcept {
    node.setTransform(transform);
}

void setSvgXNodeOpacity(SvgXNode& node, double opacity) noexcept {
    node.setOpacity(opacity);
}

void setSvgXNodeTrimPath(SvgXNode& node, double startT, double stopT, bool inverted) noexcept {
    node.setTrimPath(startT, stopT, inverted);
}

namespace {

double evalWriteEasing(SvgXWriteEasing easing, double t) noexcept {
    t = std::clamp(t, 0.0, 1.0);
    switch (easing) {
        case SvgXWriteEasing::Linear:
            return t;
        case SvgXWriteEasing::SmoothStep:
            return t * t * (3.0 - 2.0 * t);
        case SvgXWriteEasing::EaseInOutCubic:
            return (t < 0.5) ? (4.0 * t * t * t) : (1.0 - std::pow(-2.0 * t + 2.0, 3.0) * 0.5);
        case SvgXWriteEasing::EaseOutCubic: {
            const double inv = 1.0 - t;
            return 1.0 - inv * inv * inv;
        }
        case SvgXWriteEasing::EaseInOutQuad:
            return (t < 0.5) ? (2.0 * t * t) : (1.0 - std::pow(-2.0 * t + 2.0, 2.0) * 0.5);
    }
    return t;
}

std::size_t countWritePaths(const SvgXNode& node) noexcept {
    if (const auto* p = node.tryPath()) {
        return (p->visible && !p->segments.empty()) ? 1U : 0U;
    }
    std::size_t total = 0U;
    if (const auto* g = node.tryGroup()) {
        for (const auto& c : g->children) total += countWritePaths(c);
    } else if (const auto* t = node.tryText()) {
        for (const auto& c : t->flattened.children) total += countWritePaths(c);
    }
    return total;
}

void applyWriteToNode(SvgXNode& node,
                      double globalP,
                      const SvgXWriteAnimationConfig& cfg,
                      std::size_t totalPaths,
                      std::size_t& cursor) {
    if (auto* g = node.tryGroup()) {
        for (auto& c : g->children) {
            applyWriteToNode(c, globalP, cfg, totalPaths, cursor);
        }
        return;
    }
    if (auto* t = node.tryText()) {
        for (auto& c : t->flattened.children) {
            applyWriteToNode(c, globalP, cfg, totalPaths, cursor);
        }
        return;
    }
    auto* pathPtr = node.tryPath();
    if (pathPtr == nullptr || !pathPtr->visible || pathPtr->segments.empty()) {
        return;
    }

    const std::size_t idx = cursor++;
    double localT = globalP;
    if (totalPaths > 1U) {
        if (cfg.order == SvgXWriteOrder::Sequential) {
            localT = std::clamp(globalP * static_cast<double>(totalPaths) - static_cast<double>(idx), 0.0, 1.0);
        } else if (cfg.order == SvgXWriteOrder::Staggered) {
            const double lag = std::clamp(cfg.lagRatio, 0.0, 1.0);
            if (lag > 1e-6) {
                const double span = 1.0 / (1.0 + lag * static_cast<double>(totalPaths - 1U));
                const double start = static_cast<double>(idx) * lag * span;
                localT = std::clamp((globalP - start) / std::max(1e-6, span), 0.0, 1.0);
            }
        }
    }

    const double strokeRatio = std::clamp(cfg.strokeRatio, 0.01, 1.0);
    const double fillStart = std::clamp(cfg.fillStartRatio, 0.0, 0.999);
    const double strokeT = evalWriteEasing(cfg.strokeEasing, std::clamp(localT / strokeRatio, 0.0, 1.0));
    const double fillT = evalWriteEasing(cfg.fillEasing, std::clamp((localT - fillStart) / std::max(1e-4, 1.0 - fillStart), 0.0, 1.0));

    auto& path = *pathPtr;
    const bool wasStrokePresent = path.stroke.present &&
                                  path.stroke.paint.kind != SvgXPaintKind::None &&
                                  path.stroke.width > 0.0;
    bool synthesized = false;
    if (!wasStrokePresent && cfg.synthesizeStrokeIfMissing) {
        synthesized = true;
        path.stroke.present = true;
        path.stroke.width = cfg.synthesizedStrokeWidth;
        path.stroke.lineCap = cfg.strokeCap;
        path.stroke.lineJoin = cfg.strokeJoin;
        path.stroke.opacity = 1.0;
        if (cfg.inheritFillColorForSynthesizedStroke &&
            path.fill.present &&
            path.fill.paint.kind != SvgXPaintKind::None) {
            path.stroke.paint = path.fill.paint;
            path.stroke.opacity = path.fill.opacity;
        } else {
            path.stroke.paint = SvgXPaint{};
            path.stroke.paint.kind = SvgXPaintKind::Color;
            path.stroke.paint.color = cfg.synthesizedStrokeColor;
            path.stroke.paint.opacity = 1.0;
        }
    }

    if (path.stroke.present) {
        if (cfg.overrideStrokeColor.has_value()) {
            path.stroke.paint.kind = SvgXPaintKind::Color;
            path.stroke.paint.color = *cfg.overrideStrokeColor;
            path.stroke.paint.opacity = 1.0;
        }
        if (cfg.overrideStrokeWidth.has_value()) {
            path.stroke.width = *cfg.overrideStrokeWidth;
        }
        if (synthesized && cfg.fadeOutSynthesizedStrokeAfterFill) {
            path.stroke.opacity *= std::clamp(1.0 - fillT, 0.0, 1.0);
        }
        if (strokeT <= 1e-4 || path.stroke.opacity <= 1e-4) {
            path.stroke.present = false;
        } else if (strokeT < 0.9999) {
            node.skia.trimPath.enabled = true;
            node.skia.trimPath.startT = 0.0;
            node.skia.trimPath.stopT = strokeT;
            node.skia.trimPath.inverted = false;
            node.skia.trimPath.strokeOnly = true;
        } else {
            node.skia.trimPath.enabled = false;
        }
    }

    if (path.fill.present) {
        if (fillT <= 1e-4) {
            path.fill.present = false;
        } else {
            path.fill.opacity *= fillT;
        }
    }

    if (cfg.enableStrokeGlow && path.stroke.present && strokeT > 1e-4) {
        node.skia.dropShadow.enabled = true;
        node.skia.dropShadow.shadowOnly = false;
        node.skia.dropShadow.dx = 0.0;
        node.skia.dropShadow.dy = 0.0;
        node.skia.dropShadow.sigmaX = cfg.strokeGlowSigma;
        node.skia.dropShadow.sigmaY = cfg.strokeGlowSigma;
        node.skia.dropShadow.color = cfg.strokeGlowColor;
    }
}

} // namespace

SvgXDocument applySvgXWriteAnimation(const SvgXDocument& sourceDoc,
                                     double progress,
                                     const SvgXWriteAnimationConfig& config) {
    SvgXDocument out = sourceDoc;
    const std::size_t totalPaths = countWritePaths(out.root);
    double p = std::clamp(progress, 0.0, 1.0);
    if (config.reverse) {
        p = 1.0 - p;
    }
    std::size_t cursor = 0U;
    applyWriteToNode(out.root, p, config, totalPaths, cursor);
    return out;
}

namespace {

[[nodiscard]] SvgXTransform concatTransform(const SvgXTransform& a, const SvgXTransform& b) noexcept {
    return SvgXTransform{
        .sx = a.sx * b.sx + a.kx * b.ky,
        .ky = a.ky * b.sx + a.sy * b.ky,
        .kx = a.sx * b.kx + a.kx * b.sy,
        .sy = a.ky * b.kx + a.sy * b.sy,
        .tx = a.sx * b.tx + a.kx * b.ty + a.tx,
        .ty = a.ky * b.tx + a.sy * b.ty + a.ty,
    };
}

[[nodiscard]] std::array<double, 2> applyTransformF64(const SvgXTransform& t, double x, double y) noexcept {
    return {t.sx * x + t.kx * y + t.tx, t.ky * x + t.sy * y + t.ty};
}

[[nodiscard]] SkPath toSkPath(const SvgXPath& path,
                              const SvgXTransform& absTransform = SvgXTransform{},
                              std::array<double, 2> origin = {}) {
    const auto project = [&](double x, double y) {
        return applyTransformF64(absTransform, x - origin[0], y - origin[1]);
    };
    SkPathBuilder builder;
    builder.setFillType(path.fill.rule == SvgXFillRule::EvenOdd
                            ? SkPathFillType::kEvenOdd
                            : SkPathFillType::kWinding);
    for (const auto& seg : path.segments) {
        switch (seg.verb) {
        case SvgXPathVerb::MoveTo: {
            const auto p0 = project(seg.x0, seg.y0);
            builder.moveTo(static_cast<SkScalar>(p0[0]), static_cast<SkScalar>(p0[1]));
            break;
        }
        case SvgXPathVerb::LineTo: {
            const auto p0 = project(seg.x0, seg.y0);
            builder.lineTo(static_cast<SkScalar>(p0[0]), static_cast<SkScalar>(p0[1]));
            break;
        }
        case SvgXPathVerb::QuadTo: {
            const auto p0 = project(seg.x0, seg.y0);
            const auto p1 = project(seg.x1, seg.y1);
            builder.quadTo(static_cast<SkScalar>(p0[0]), static_cast<SkScalar>(p0[1]),
                           static_cast<SkScalar>(p1[0]), static_cast<SkScalar>(p1[1]));
            break;
        }
        case SvgXPathVerb::CubicTo: {
            const auto p0 = project(seg.x0, seg.y0);
            const auto p1 = project(seg.x1, seg.y1);
            const auto p2 = project(seg.x2, seg.y2);
            builder.cubicTo(static_cast<SkScalar>(p0[0]), static_cast<SkScalar>(p0[1]),
                            static_cast<SkScalar>(p1[0]), static_cast<SkScalar>(p1[1]),
                            static_cast<SkScalar>(p2[0]), static_cast<SkScalar>(p2[1]));
            break;
        }
        case SvgXPathVerb::ConicTo: {
            const auto p0 = project(seg.x0, seg.y0);
            const auto p1 = project(seg.x1, seg.y1);
            builder.conicTo(static_cast<SkScalar>(p0[0]), static_cast<SkScalar>(p0[1]),
                            static_cast<SkScalar>(p1[0]), static_cast<SkScalar>(p1[1]),
                            static_cast<SkScalar>(seg.weight));
            break;
        }
        case SvgXPathVerb::Close:
            builder.close();
            break;
        }
    }
    return builder.detach();
}

[[nodiscard]] SvgXRect fromSkRect(const SkRect& r) noexcept {
    if (r.isEmpty()) return SvgXRect{};
    return SvgXRect{
        .minX = static_cast<double>(r.left()),
        .minY = static_cast<double>(r.top()),
        .maxX = static_cast<double>(r.right()),
        .maxY = static_cast<double>(r.bottom()),
    };
}

[[nodiscard]] SvgXPath fromSkPath(const SkPath& skp,
                                const SvgXPath& styleTemplate,
                                const SvgXTransform& postTransform = SvgXTransform{}) {
    SvgXPath out = styleTemplate;
    out.segments.clear();
    out.fill.rule = (skp.getFillType() == SkPathFillType::kEvenOdd)
                        ? SvgXFillRule::EvenOdd
                        : SvgXFillRule::NonZero;
    SkPath::Iter iter(skp, false);
    SkPoint pts[4]{};
    for (SkPath::Verb verb = iter.next(pts); verb != SkPath::kDone_Verb; verb = iter.next(pts)) {
        switch (verb) {
        case SkPath::kMove_Verb: {
            const auto p0 = applyTransformF64(postTransform, static_cast<double>(pts[0].x()), static_cast<double>(pts[0].y()));
            out.segments.push_back(SvgXPathSegment{
                .verb = SvgXPathVerb::MoveTo,
                .x0 = p0[0],
                .y0 = p0[1],
            });
            break;
        }
        case SkPath::kLine_Verb: {
            const auto p0 = applyTransformF64(postTransform, static_cast<double>(pts[1].x()), static_cast<double>(pts[1].y()));
            out.segments.push_back(SvgXPathSegment{
                .verb = SvgXPathVerb::LineTo,
                .x0 = p0[0],
                .y0 = p0[1],
            });
            break;
        }
        case SkPath::kQuad_Verb: {
            const auto p0 = applyTransformF64(postTransform, static_cast<double>(pts[1].x()), static_cast<double>(pts[1].y()));
            const auto p1 = applyTransformF64(postTransform, static_cast<double>(pts[2].x()), static_cast<double>(pts[2].y()));
            out.segments.push_back(SvgXPathSegment{
                .verb = SvgXPathVerb::QuadTo,
                .x0 = p0[0],
                .y0 = p0[1],
                .x1 = p1[0],
                .y1 = p1[1],
            });
            break;
        }
        case SkPath::kConic_Verb: {
            const auto p0 = applyTransformF64(postTransform, static_cast<double>(pts[1].x()), static_cast<double>(pts[1].y()));
            const auto p1 = applyTransformF64(postTransform, static_cast<double>(pts[2].x()), static_cast<double>(pts[2].y()));
            out.segments.push_back(SvgXPathSegment{
                .verb = SvgXPathVerb::ConicTo,
                .x0 = p0[0],
                .y0 = p0[1],
                .x1 = p1[0],
                .y1 = p1[1],
                .weight = static_cast<double>(iter.conicWeight()),
            });
            break;
        }
        case SkPath::kCubic_Verb: {
            const auto p0 = applyTransformF64(postTransform, static_cast<double>(pts[1].x()), static_cast<double>(pts[1].y()));
            const auto p1 = applyTransformF64(postTransform, static_cast<double>(pts[2].x()), static_cast<double>(pts[2].y()));
            const auto p2 = applyTransformF64(postTransform, static_cast<double>(pts[3].x()), static_cast<double>(pts[3].y()));
            out.segments.push_back(SvgXPathSegment{
                .verb = SvgXPathVerb::CubicTo,
                .x0 = p0[0],
                .y0 = p0[1],
                .x1 = p1[0],
                .y1 = p1[1],
                .x2 = p2[0],
                .y2 = p2[1],
            });
            break;
        }
        case SkPath::kClose_Verb:
            out.segments.push_back(SvgXPathSegment{.verb = SvgXPathVerb::Close});
            break;
        case SkPath::kDone_Verb:
            break;
        }
    }
    const SvgXRect rawRect = fromSkRect(skp.computeTightBounds());
    const auto bMin = applyTransformF64(postTransform, rawRect.minX, rawRect.minY);
    const auto bMax = applyTransformF64(postTransform, rawRect.maxX, rawRect.maxY);
    const SvgXRect bbox{
        .minX = std::min(bMin[0], bMax[0]),
        .minY = std::min(bMin[1], bMax[1]),
        .maxX = std::max(bMin[0], bMax[0]),
        .maxY = std::max(bMin[1], bMax[1]),
    };
    out.boundingBox = bbox;
    out.absBoundingBox = bbox;
    out.strokeBoundingBox = bbox;
    out.absStrokeBoundingBox = bbox;
    return out;
}

struct CollectedPath {
    std::string id{};
    SkPath skPath{};
    SvgXPath styleTemplate{};
    SvgXSkiaAttrs skia{};
    SvgXTransform pathTransform{};
};

void collectPathsImpl(const SvgXNode& node,
                      const SvgXTransform& parentAbs,
                      std::vector<CollectedPath>& out) {
    if (const auto* grp = node.tryGroup()) {
        const SvgXTransform nextAbs = concatTransform(parentAbs, grp->transform);
        for (const auto& child : grp->children) {
            collectPathsImpl(child, nextAbs, out);
        }
        return;
    }
    if (const auto* path = node.tryPath()) {
        if (!path->visible || path->segments.empty()) return;
        SkPath skp = toSkPath(*path, parentAbs);
        CollectedPath item;
        item.id = node.id;
        item.skPath = std::move(skp);
        item.styleTemplate = *path;
        item.skia = node.skia;
        item.pathTransform = parentAbs;
        out.push_back(std::move(item));
        return;
    }
    if (const auto* txt = node.tryText()) {
        const SvgXTransform nextAbs = concatTransform(parentAbs, txt->flattened.transform);
        for (const auto& child : txt->flattened.children) {
            collectPathsImpl(child, nextAbs, out);
        }
    }
}

void accumBoundsF64(const SvgXNode& node,
                      const SvgXTransform& parentAbs,
                      SvgXRect& acc,
                      bool& hasAny) {
    if (const auto* grp = node.tryGroup()) {
        const SvgXTransform nextAbs = concatTransform(parentAbs, grp->transform);
        for (const auto& child : grp->children) accumBoundsF64(child, nextAbs, acc, hasAny);
        return;
    }
    if (const auto* path = node.tryPath()) {
        if (!path->visible || path->segments.empty()) return;
        auto pushPt = [&](double x, double y) {
            const auto p = applyTransformF64(parentAbs, x, y);
            if (!hasAny) {
                acc = SvgXRect{p[0], p[1], p[0], p[1]};
                hasAny = true;
            } else {
                acc.minX = std::min(acc.minX, p[0]);
                acc.minY = std::min(acc.minY, p[1]);
                acc.maxX = std::max(acc.maxX, p[0]);
                acc.maxY = std::max(acc.maxY, p[1]);
            }
        };
        for (const auto& seg : path->segments) {
            switch (seg.verb) {
            case SvgXPathVerb::MoveTo:
            case SvgXPathVerb::LineTo:
                pushPt(seg.x0, seg.y0);
                break;
            case SvgXPathVerb::QuadTo:
            case SvgXPathVerb::ConicTo:
                pushPt(seg.x0, seg.y0);
                pushPt(seg.x1, seg.y1);
                break;
            case SvgXPathVerb::CubicTo:
                pushPt(seg.x0, seg.y0);
                pushPt(seg.x1, seg.y1);
                pushPt(seg.x2, seg.y2);
                break;
            case SvgXPathVerb::Close:
                break;
            }
        }
        return;
    }
    if (const auto* txt = node.tryText()) {
        const SvgXTransform nextAbs = concatTransform(parentAbs, txt->flattened.transform);
        for (const auto& child : txt->flattened.children) accumBoundsF64(child, nextAbs, acc, hasAny);
    }
}

struct ExtremeWorldNormF64 {
    SvgXTransform forward{};
    SvgXTransform inverse{};
};

[[nodiscard]] ExtremeWorldNormF64 computeExtremeWorldNormF64(const SvgXDocument& docA,
                                                            const SvgXDocument* docB = nullptr) noexcept {
    SvgXRect b{};
    bool hasAny = false;
    accumBoundsF64(docA.root, SvgXTransform{}, b, hasAny);
    if (docB != nullptr) accumBoundsF64(docB->root, SvgXTransform{}, b, hasAny);
    if (!hasAny) return {};
    const double cx = 0.5 * (b.minX + b.maxX);
    const double cy = 0.5 * (b.minY + b.maxY);
    const double diag = std::hypot(b.maxX - b.minX, b.maxY - b.minY);
    const bool needsNorm = (std::abs(cx) > 1e4 || std::abs(cy) > 1e4 || diag > 1e4 || (diag > 0.0 && diag < 1e-1));
    if (!needsNorm) return {};
    const double scale = (diag > 1e-12) ? (1000.0 / diag) : 1.0;
    const double invScale = 1.0 / scale;
    return ExtremeWorldNormF64{
        .forward = SvgXTransform{.sx = scale, .sy = scale, .tx = -cx * scale, .ty = -cy * scale},
        .inverse = SvgXTransform{.sx = invScale, .sy = invScale, .tx = cx, .ty = cy},
    };
}

[[nodiscard]] std::vector<CollectedPath> collectDocumentPaths(const SvgXDocument& doc,
                                                              const SvgXTransform& preTransform = SvgXTransform{}) {
    std::vector<CollectedPath> out;
    collectPathsImpl(doc.root, preTransform, out);
    return out;
}

[[nodiscard]] SkPath unionAllPaths(const std::vector<CollectedPath>& paths) {
    if (paths.empty()) return SkPath{};
    SkOpBuilder builder;
    for (const auto& p : paths) {
        if (!p.skPath.isEmpty()) {
            builder.add(p.skPath, kUnion_SkPathOp);
        }
    }
    SkPath out;
    if (!builder.resolve(&out)) {
        return paths.front().skPath;
    }
    return out;
}

[[nodiscard]] SvgXPath makeDefaultNeutralPathStyle() {
    SvgXPath p;
    p.visible = true;
    p.fill.present = false;
    p.stroke.present = true;
    p.stroke.paint.kind = SvgXPaintKind::Color;
    p.stroke.paint.color = SvgXColor{20, 20, 20, 255};
    p.stroke.width = 1.5;
    p.stroke.lineCap = SvgXLineCap::Round;
    p.stroke.lineJoin = SvgXLineJoin::Round;
    return p;
}

[[nodiscard]] SvgXDocument wrapPathsInDocument(double width,
                                               double height,
                                               std::vector<SvgXNode> pathNodes) {
    SvgXDocument doc;
    doc.width = width;
    doc.height = height;
    SvgXGroup rootGrp;
    rootGrp.children = std::move(pathNodes);
    doc.root.payload = std::move(rootGrp);
    return doc;
}

template <typename WarpFn>
[[nodiscard]] SkPath subdivideAndWarpSkPath(const SkPath& input,
                                            std::uint32_t subdivisions,
                                            WarpFn&& warpFn) {
    const std::uint32_t sub = std::max<std::uint32_t>(1U, subdivisions);
    SkPathBuilder out;
    out.setFillType(input.getFillType());
    SkPathMeasure measure(input, false);
    do {
        const SkScalar len = measure.getLength();
        const bool isClosed = measure.isClosed();
        if (len <= 1e-6f) {
            SkPoint pt{};
            if (measure.getPosTan(0.0f, &pt, nullptr)) {
                const auto wp = warpFn(static_cast<double>(pt.x()), static_cast<double>(pt.y()));
                out.moveTo(static_cast<SkScalar>(wp[0]), static_cast<SkScalar>(wp[1]));
                if (isClosed) out.close();
            }
            continue;
        }
        // Estimate segment count scaled by subdivisions so curves & straight lines warp smoothly.
        const std::size_t steps = std::clamp<std::size_t>(
            static_cast<std::size_t>(sub) * 4U, 8U, 512U);
        for (std::size_t i = 0; i <= steps; ++i) {
            if (isClosed && i == steps) break;
            const SkScalar dist = (len * static_cast<SkScalar>(i)) / static_cast<SkScalar>(steps);
            SkPoint pt{};
            if (!measure.getPosTan(dist, &pt, nullptr)) continue;
            const auto wp = warpFn(static_cast<double>(pt.x()), static_cast<double>(pt.y()));
            if (i == 0) {
                out.moveTo(static_cast<SkScalar>(wp[0]), static_cast<SkScalar>(wp[1]));
            } else {
                out.lineTo(static_cast<SkScalar>(wp[0]), static_cast<SkScalar>(wp[1]));
            }
        }
        if (isClosed) {
            out.close();
        }
    } while (measure.nextContour());
    return out.detach();
}

template <typename WarpFn>
void warpNodeRecursive(SvgXNode& node,
                       const SvgXTransform& parentAbs,
                       std::uint32_t subdivisions,
                       WarpFn&& warpFn) {
    node.absTransform = SvgXTransform{};
    if (auto* grp = node.tryGroup()) {
        const SvgXTransform nextAbs = concatTransform(parentAbs, grp->transform);
        grp->transform = SvgXTransform{};
        for (auto& child : grp->children) {
            warpNodeRecursive(child, nextAbs, subdivisions, warpFn);
        }
        return;
    }
    if (auto* path = node.tryPath()) {
        if (path->segments.empty()) return;
        SkPath skp = toSkPath(*path, parentAbs);
        const SkPath warped = subdivideAndWarpSkPath(skp, subdivisions, warpFn);
        *path = fromSkPath(warped, *path);
        return;
    }
    if (auto* txt = node.tryText()) {
        const SvgXTransform nextAbs = concatTransform(parentAbs, txt->flattened.transform);
        txt->flattened.transform = SvgXTransform{};
        for (auto& child : txt->flattened.children) {
            warpNodeRecursive(child, nextAbs, subdivisions, warpFn);
        }
        return;
    }
    if (node.tryImage()) {
        node.absTransform = parentAbs;
    }
}

[[nodiscard]] SvgXRect computePathsBounds(const std::vector<CollectedPath>& paths) noexcept {
    if (paths.empty()) return SvgXRect{};
    bool hasAny = false;
    SvgXRect acc{};
    for (const auto& p : paths) {
        if (p.skPath.isEmpty()) continue;
        const SvgXRect r = fromSkRect(p.skPath.computeTightBounds());
        if (!hasAny) {
            acc = r;
            hasAny = true;
        } else {
            acc.minX = std::min(acc.minX, r.minX);
            acc.minY = std::min(acc.minY, r.minY);
            acc.maxX = std::max(acc.maxX, r.maxX);
            acc.maxY = std::max(acc.maxY, r.maxY);
        }
    }
    return acc;
}

[[nodiscard]] SvgXColor lerpColor(const SvgXColor& a, const SvgXColor& b, double t) noexcept {
    auto ch = [t](std::uint8_t u, std::uint8_t v) -> std::uint8_t {
        const double val = (1.0 - t) * static_cast<double>(u) + t * static_cast<double>(v);
        return static_cast<std::uint8_t>(std::clamp(std::lround(val), 0L, 255L));
    };
    return SvgXColor{ch(a.r, b.r), ch(a.g, b.g), ch(a.b, b.b), ch(a.a, b.a)};
}

[[nodiscard]] SvgXPath lerpPathStyle(const SvgXPath& a, const SvgXPath& b, double t) {
    SvgXPath out = (t < 0.5) ? a : b;
    out.visible = a.visible || b.visible;
    if (a.fill.present && b.fill.present) {
        out.fill.present = true;
        out.fill.opacity = (1.0 - t) * a.fill.opacity + t * b.fill.opacity;
        out.fill.paint.color = lerpColor(a.fill.paint.color, b.fill.paint.color, t);
    } else if (a.fill.present) {
        out.fill = a.fill;
        out.fill.opacity = a.fill.opacity * (1.0 - t);
    } else if (b.fill.present) {
        out.fill = b.fill;
        out.fill.opacity = b.fill.opacity * t;
    }
    if (a.stroke.present && b.stroke.present) {
        out.stroke.present = true;
        out.stroke.opacity = (1.0 - t) * a.stroke.opacity + t * b.stroke.opacity;
        out.stroke.width = (1.0 - t) * a.stroke.width + t * b.stroke.width;
        out.stroke.paint.color = lerpColor(a.stroke.paint.color, b.stroke.paint.color, t);
    } else if (a.stroke.present) {
        out.stroke = a.stroke;
        out.stroke.opacity = a.stroke.opacity * (1.0 - t);
    } else if (b.stroke.present) {
        out.stroke = b.stroke;
        out.stroke.opacity = b.stroke.opacity * t;
    }
    return out;
}

struct SampledContour {
    std::vector<std::array<double, 2>> pts;
    bool closed{false};
};

[[nodiscard]] std::vector<SampledContour> sampleSkPathContours(const SkPath& skp, std::size_t samplesPerContour) {
    std::vector<SampledContour> out;
    const std::size_t n = std::max<std::size_t>(4U, samplesPerContour);
    SkPathMeasure measure(skp, false);
    do {
        SampledContour c;
        c.closed = measure.isClosed();
        const SkScalar len = measure.getLength();
        c.pts.reserve(n);
        if (len <= 1e-6f) {
            SkPoint pt{};
            if (measure.getPosTan(0.0f, &pt, nullptr)) {
                for (std::size_t i = 0; i < n; ++i) {
                    c.pts.push_back({static_cast<double>(pt.x()), static_cast<double>(pt.y())});
                }
            }
        } else {
            for (std::size_t i = 0; i < n; ++i) {
                const double u = c.closed ? (static_cast<double>(i) / static_cast<double>(n))
                                          : (static_cast<double>(i) / static_cast<double>(n - 1U));
                SkPoint pt{};
                if (measure.getPosTan(static_cast<SkScalar>(u) * len, &pt, nullptr)) {
                    c.pts.push_back({static_cast<double>(pt.x()), static_cast<double>(pt.y())});
                }
            }
        }
        if (!c.pts.empty()) {
            out.push_back(std::move(c));
        }
    } while (measure.nextContour());
    return out;
}

[[nodiscard]] std::size_t bestCyclicShift(const std::vector<std::array<double, 2>>& a,
                                          const std::vector<std::array<double, 2>>& b) noexcept {
    const std::size_t n = std::min(a.size(), b.size());
    if (n == 0U) return 0U;
    std::size_t bestShift = 0U;
    double bestDist = std::numeric_limits<double>::infinity();
    for (std::size_t shift = 0; shift < n; ++shift) {
        double sum = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            const auto& pa = a[i];
            const auto& pb = b[(i + shift) % n];
            const double dx = pa[0] - pb[0];
            const double dy = pa[1] - pb[1];
            sum += dx * dx + dy * dy;
        }
        if (sum < bestDist) {
            bestDist = sum;
            bestShift = shift;
        }
    }
    return bestShift;
}

[[nodiscard]] SkPath buildSkPathFromContours(const std::vector<SampledContour>& contours, SkPathFillType fillType) {
    SkPathBuilder builder;
    builder.setFillType(fillType);
    for (const auto& c : contours) {
        if (c.pts.empty()) continue;
        builder.moveTo(static_cast<SkScalar>(c.pts[0][0]), static_cast<SkScalar>(c.pts[0][1]));
        for (std::size_t i = 1; i < c.pts.size(); ++i) {
            builder.lineTo(static_cast<SkScalar>(c.pts[i][0]), static_cast<SkScalar>(c.pts[i][1]));
        }
        if (c.closed) builder.close();
    }
    return builder.detach();
}

struct ShapeDescriptor {
    SvgXRect bbox{};
    double cx{0.0};
    double cy{0.0};
    double width{0.0};
    double height{0.0};
    double diag{1.0};
    std::size_t contourCount{0U};
    std::vector<std::array<double, 2>> normalizedPts{};
};

[[nodiscard]] ShapeDescriptor computeShapeDescriptor(const CollectedPath& cp, std::size_t samples) {
    ShapeDescriptor d;
    d.bbox = fromSkRect(cp.skPath.computeTightBounds());
    d.cx = 0.5 * (d.bbox.minX + d.bbox.maxX);
    d.cy = 0.5 * (d.bbox.minY + d.bbox.maxY);
    d.width = std::max(1e-6, d.bbox.maxX - d.bbox.minX);
    d.height = std::max(1e-6, d.bbox.maxY - d.bbox.minY);
    d.diag = std::max(1e-6, std::hypot(d.width, d.height));

    const auto contours = sampleSkPathContours(cp.skPath, std::max<std::size_t>(8U, samples));
    d.contourCount = contours.size();
    for (const auto& c : contours) {
        for (const auto& p : c.pts) {
            d.normalizedPts.push_back({(p[0] - d.cx) / d.diag, (p[1] - d.cy) / d.diag});
        }
    }
    return d;
}

[[nodiscard]] double computeShapeMatchCost(const CollectedPath& a,
                                           const ShapeDescriptor& da,
                                           const CollectedPath& b,
                                           const ShapeDescriptor& db,
                                           double sceneDiag) noexcept {
    if (!a.id.empty() && a.id == b.id) {
        return 0.0;
    }
    double shapeErr = 1.0;
    if (!da.normalizedPts.empty() && !db.normalizedPts.empty()) {
        const std::size_t n = std::min(da.normalizedPts.size(), db.normalizedPts.size());
        const std::size_t shift = (da.contourCount == 1U && db.contourCount == 1U)
                                      ? bestCyclicShift(da.normalizedPts, db.normalizedPts)
                                      : 0U;
        double sum = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            const auto& pa = da.normalizedPts[i];
            const auto& pb = db.normalizedPts[(i + shift) % n];
            sum += std::hypot(pa[0] - pb[0], pa[1] - pb[1]);
        }
        shapeErr = sum / static_cast<double>(n);
    }
    const double arA = da.width / da.height;
    const double arB = db.width / db.height;
    const double arPenalty = 0.15 * std::min(2.0, std::abs(std::log(std::max(1e-3, arA / arB))));
    const double subPenalty = 0.35 * static_cast<double>(
        da.contourCount > db.contourCount ? da.contourCount - db.contourCount : db.contourCount - da.contourCount);
    const double scalePenalty = 0.08 * std::min(2.0, std::abs(std::log(std::max(1e-3, da.diag / db.diag))));
    const double spatialTiebreak = 0.02 * (std::hypot(da.cx - db.cx, da.cy - db.cy) / std::max(1.0, sceneDiag));
    return shapeErr + arPenalty + subPenalty + scalePenalty + spatialTiebreak;
}

} // namespace

SvgXDocument applySvgXWarp(const SvgXDocument& sourceDoc, const SvgXWarpConfig& config) {
    SvgXDocument out = sourceDoc;
    const double t = config.progress;
    const auto collected = collectDocumentPaths(out);
    const SvgXRect bounds = computePathsBounds(collected);
    const double cx = config.autoCenter ? 0.5 * (bounds.minX + bounds.maxX) : config.centerX;
    const double cy = config.autoCenter ? 0.5 * (bounds.minY + bounds.maxY) : config.centerY;
    const double autoR = std::max(1.0, 0.5 * std::hypot(bounds.maxX - bounds.minX, bounds.maxY - bounds.minY));
    const double radius = (config.radius > 0.0) ? config.radius : autoR;

    auto warpFn = [&](double x, double y) -> std::array<double, 2> {
        if (config.kind == SvgXWarpKind::Custom && config.customFunc) {
            return config.customFunc(x, y, t);
        }
        const double dx = x - cx;
        const double dy = y - cy;
        const double dist = std::hypot(dx, dy);
        const double normR = dist / radius;
        switch (config.kind) {
        case SvgXWarpKind::Wave: {
            const double offset = config.amplitude * t * std::sin(config.frequency * x + config.phase);
            return {x, y + offset};
        }
        case SvgXWarpKind::Twist: {
            const double angle = config.amplitude * 0.02 * t * std::exp(-normR * 0.5) + config.phase * 0.0;
            const double c = std::cos(angle);
            const double s = std::sin(angle);
            return {cx + dx * c - dy * s, cy + dx * s + dy * c};
        }
        case SvgXWarpKind::Bulge: {
            const double factor = 1.0 + (config.amplitude * 0.02 * t) * std::exp(-normR * normR);
            return {cx + dx * factor, cy + dy * factor};
        }
        case SvgXWarpKind::Bend: {
            const double k = config.amplitude * 0.002 * t;
            return {x, y + k * dx * dx};
        }
        case SvgXWarpKind::Ripple: {
            if (dist <= 1e-6) return {x, y};
            const double dr = config.amplitude * t * std::sin(config.frequency * dist + config.phase);
            return {x + (dx / dist) * dr, y + (dy / dist) * dr};
        }
        case SvgXWarpKind::Custom:
            return {x, y};
        }
        return {x, y};
    };

    warpNodeRecursive(out.root, SvgXTransform{}, config.subdivisions, warpFn);
    return out;
}

SvgXDocument applySvgXLocalWarp(const SvgXDocument& sourceDoc, const SvgXLocalWarpConfig& config) {
    SvgXDocument out = sourceDoc;
    const double radius = std::max(1e-6, config.radius);
    const double t = config.progress;

    auto warpFn = [&](double x, double y) -> std::array<double, 2> {
        const double dx = x - config.centerX;
        const double dy = y - config.centerY;
        const double dist = std::hypot(dx, dy);
        if (dist >= radius) return {x, y};
        const double u = 1.0 - (dist / radius);
        const double falloff = u * u * (3.0 - 2.0 * u); // smoothstep

        if (config.kind == SvgXLocalWarpKind::Custom && config.customFunc) {
            return config.customFunc(x, y, falloff, t);
        }
        switch (config.kind) {
        case SvgXLocalWarpKind::Pull:
            return {x + config.dx * config.strength * falloff * t,
                    y + config.dy * config.strength * falloff * t};
        case SvgXLocalWarpKind::Bulge: {
            const double factor = 1.0 + config.strength * 0.5 * falloff * t;
            return {config.centerX + dx * factor, config.centerY + dy * factor};
        }
        case SvgXLocalWarpKind::Pinch: {
            const double factor = std::max(0.05, 1.0 - config.strength * 0.5 * falloff * t);
            return {config.centerX + dx * factor, config.centerY + dy * factor};
        }
        case SvgXLocalWarpKind::Twist: {
            const double angle = config.twistRadians * config.strength * falloff * t;
            const double c = std::cos(angle);
            const double s = std::sin(angle);
            return {config.centerX + dx * c - dy * s, config.centerY + dx * s + dy * c};
        }
        case SvgXLocalWarpKind::Wave: {
            const double offset = config.strength * 12.0 * falloff * t *
                                  std::sin(config.frequency * dist + config.phase);
            return {x, y + offset};
        }
        case SvgXLocalWarpKind::Custom:
            return {x, y};
        }
        return {x, y};
    };

    warpNodeRecursive(out.root, SvgXTransform{}, config.subdivisions, warpFn);
    return out;
}

SvgXDocument applySvgXBoolean(const SvgXDocument& docA,
                              const SvgXDocument& docB,
                              SvgXBooleanOp op) {
    const auto norm = computeExtremeWorldNormF64(docA, &docB);
    const auto pathsA = collectDocumentPaths(docA, norm.forward);
    const auto pathsB = collectDocumentPaths(docB, norm.forward);
    const SkPath combinedA = unionAllPaths(pathsA);
    const SkPath combinedB = unionAllPaths(pathsB);

    SkPathOp skOp = kUnion_SkPathOp;
    switch (op) {
    case SvgXBooleanOp::Union: skOp = kUnion_SkPathOp; break;
    case SvgXBooleanOp::Difference: skOp = kDifference_SkPathOp; break;
    case SvgXBooleanOp::Intersection: skOp = kIntersect_SkPathOp; break;
    case SvgXBooleanOp::Xor: skOp = kXOR_SkPathOp; break;
    case SvgXBooleanOp::ReverseDifference: skOp = kReverseDifference_SkPathOp; break;
    }

    SkPath result;
    if (!Op(combinedA, combinedB, skOp, &result)) {
        result = combinedA;
    }

    const SvgXPath styleTpl = !pathsA.empty()
                                  ? pathsA.front().styleTemplate
                                  : (!pathsB.empty() ? pathsB.front().styleTemplate : makeDefaultNeutralPathStyle());
    std::vector<SvgXNode> nodes;
    if (!result.isEmpty()) {
        SvgXNode n;
        n.payload = fromSkPath(result, styleTpl, norm.inverse);
        nodes.push_back(std::move(n));
    }
    return wrapPathsInDocument(std::max(docA.width, docB.width),
                               std::max(docA.height, docB.height),
                               std::move(nodes));
}

SvgXDocument applySvgXCutByDocument(const SvgXDocument& sourceDoc,
                                    const SvgXDocument& cutterDoc,
                                    SvgXCutSide side) {
    const auto norm = computeExtremeWorldNormF64(sourceDoc, &cutterDoc);
    const auto pathsA = collectDocumentPaths(sourceDoc, norm.forward);
    const auto pathsC = collectDocumentPaths(cutterDoc, norm.forward);
    const SkPath combinedA = unionAllPaths(pathsA);
    const SkPath combinedC = unionAllPaths(pathsC);
    const SvgXPath styleTpl = !pathsA.empty() ? pathsA.front().styleTemplate : makeDefaultNeutralPathStyle();

    std::vector<SvgXNode> nodes;
    if (side == SvgXCutSide::Left || side == SvgXCutSide::Both) {
        SkPath leftRes;
        if (Op(combinedA, combinedC, kIntersect_SkPathOp, &leftRes) && !leftRes.isEmpty()) {
            SvgXNode n;
            n.id = "cut_left";
            n.payload = fromSkPath(leftRes, styleTpl, norm.inverse);
            nodes.push_back(std::move(n));
        }
    }
    if (side == SvgXCutSide::Right || side == SvgXCutSide::Both) {
        SkPath rightRes;
        if (Op(combinedA, combinedC, kDifference_SkPathOp, &rightRes) && !rightRes.isEmpty()) {
            SvgXNode n;
            n.id = "cut_right";
            n.payload = fromSkPath(rightRes, styleTpl, norm.inverse);
            nodes.push_back(std::move(n));
        }
    }
    return wrapPathsInDocument(sourceDoc.width, sourceDoc.height, std::move(nodes));
}

SvgXDocument applySvgXCut(const SvgXDocument& sourceDoc, const SvgXCutConfig& config) {
    const double dx = config.x1 - config.x0;
    const double dy = config.y1 - config.y0;
    const double len = std::hypot(dx, dy);
    if (len <= 1e-9) {
        return sourceDoc;
    }
    const double tx = dx / len;
    const double ty = dy / len;
    const double nx = -ty; // left-hand normal
    const double ny = tx;
    const double ext = std::max(100.0, config.cutHalfExtent);
    const double mx = 0.5 * (config.x0 + config.x1);
    const double my = 0.5 * (config.y0 + config.y1);

    SvgXPath halfPlanePath = makeDefaultNeutralPathStyle();
    halfPlanePath.segments = {
        SvgXPathSegment{.verb = SvgXPathVerb::MoveTo, .x0 = mx - tx * ext, .y0 = my - ty * ext},
        SvgXPathSegment{.verb = SvgXPathVerb::LineTo, .x0 = mx + tx * ext, .y0 = my + ty * ext},
        SvgXPathSegment{.verb = SvgXPathVerb::LineTo, .x0 = mx + tx * ext + nx * ext, .y0 = my + ty * ext + ny * ext},
        SvgXPathSegment{.verb = SvgXPathVerb::LineTo, .x0 = mx - tx * ext + nx * ext, .y0 = my - ty * ext + ny * ext},
        SvgXPathSegment{.verb = SvgXPathVerb::Close},
    };

    SvgXDocument cutterDoc;
    cutterDoc.width = sourceDoc.width;
    cutterDoc.height = sourceDoc.height;
    SvgXNode cutterNode;
    cutterNode.payload = std::move(halfPlanePath);
    SvgXGroup grp;
    grp.children.push_back(std::move(cutterNode));
    cutterDoc.root.payload = std::move(grp);
    return applySvgXCutByDocument(sourceDoc, cutterDoc, config.side);
}

SvgXFlattenedContours extractSvgXContours(const SvgXDocument& doc,
                                            std::uint32_t curveSubdivisions,
                                            bool expandStrokes) {
    SvgXFlattenedContours out;
    out.width = doc.width;
    out.height = doc.height;
    const auto norm = computeExtremeWorldNormF64(doc);
    const auto paths = collectDocumentPaths(doc, norm.forward);
    const std::size_t sub = std::max<std::size_t>(4U, curveSubdivisions);

    for (const auto& cp : paths) {
        SkPath targetPath = cp.skPath;
        std::uint8_t effectiveFillRule = (cp.styleTemplate.fill.rule == SvgXFillRule::EvenOdd) ? 1U : 0U;
        if (expandStrokes) {
            const auto& fill = cp.styleTemplate.fill;
            const bool hasFill = fill.present && fill.paint.kind != SvgXPaintKind::None && fill.opacity > 0.0;
            if (!hasFill) {
                const auto& stroke = cp.styleTemplate.stroke;
                if (!stroke.present || stroke.paint.kind == SvgXPaintKind::None || !(stroke.opacity > 0.0)) continue;

                // Stroke in path space, then transform the outline. Under nonuniform scaling or
                // shear, stroking an already transformed centerline gives a different shape.
                const auto& t = cp.pathTransform;
                const double localScale = std::max({std::abs(t.sx), std::abs(t.kx), std::abs(t.ky), std::abs(t.sy)});
                if (!(localScale > 0.0) || !std::isfinite(localScale)) continue;
                const SkScalar strokeWidth = static_cast<SkScalar>(stroke.width * localScale);
                if (!(strokeWidth > 0.0f) || !std::isfinite(strokeWidth)) continue;
                const auto& first = cp.styleTemplate.segments.front();
                const std::array<double, 2> origin{first.x0, first.y0};
                const SkPath localPath = toSkPath(cp.styleTemplate,
                                                 SvgXTransform{.sx = localScale, .sy = localScale}, origin);
                const auto translation = applyTransformF64(t, origin[0], origin[1]);
                const auto outlineToWorld = SkMatrix::MakeAll(
                    static_cast<SkScalar>(t.sx / localScale), static_cast<SkScalar>(t.kx / localScale),
                    static_cast<SkScalar>(translation[0]),
                    static_cast<SkScalar>(t.ky / localScale), static_cast<SkScalar>(t.sy / localScale),
                    static_cast<SkScalar>(translation[1]), 0.0f, 0.0f, 1.0f);

                SkPaint strokePaint;
                strokePaint.setStyle(SkPaint::kStroke_Style);
                strokePaint.setStrokeWidth(strokeWidth);
                switch (stroke.lineCap) {
                case SvgXLineCap::Butt: strokePaint.setStrokeCap(SkPaint::kButt_Cap); break;
                case SvgXLineCap::Round: strokePaint.setStrokeCap(SkPaint::kRound_Cap); break;
                case SvgXLineCap::Square: strokePaint.setStrokeCap(SkPaint::kSquare_Cap); break;
                }
                switch (stroke.lineJoin) {
                case SvgXLineJoin::Miter:
                case SvgXLineJoin::MiterClip: strokePaint.setStrokeJoin(SkPaint::kMiter_Join); break;
                case SvgXLineJoin::Round: strokePaint.setStrokeJoin(SkPaint::kRound_Join); break;
                case SvgXLineJoin::Bevel: strokePaint.setStrokeJoin(SkPaint::kBevel_Join); break;
                }
                strokePaint.setStrokeMiter(static_cast<SkScalar>(stroke.miterLimit));
                if (!stroke.dasharray.empty()) {
                    std::vector<SkScalar> intervals;
                    intervals.reserve(stroke.dasharray.size());
                    for (const double interval : stroke.dasharray) {
                        intervals.push_back(static_cast<SkScalar>(interval * localScale));
                    }
                    if (intervals.size() % 2U != 0U) {
                        const auto oddCount = intervals.size();
                        for (std::size_t i = 0; i < oddCount; ++i) {
                            const auto interval = intervals[i];
                            intervals.push_back(interval);
                        }
                    }
                    strokePaint.setPathEffect(SkDashPathEffect::Make(
                        SkSpan<const SkScalar>(intervals.data(), intervals.size()),
                        static_cast<SkScalar>(stroke.dashOffset * localScale)));
                }
                SkPathBuilder strokeOut;
                if (!skpathutils::FillPathWithPaint(localPath, strokePaint, &strokeOut)) continue;
                targetPath = strokeOut.detach().makeTransform(outlineToWorld);
                effectiveFillRule = 0U;
            }
        }
        std::uint32_t ringsForPath = 0U;
        SkPathMeasure measure(targetPath, false);
        do {
            const SkScalar len = measure.getLength();
            const bool isClosed = measure.isClosed();
            std::vector<std::array<double, 2>> ring;
            if (len <= 1e-6f) continue;
            const std::size_t steps = std::clamp<std::size_t>(sub * 2U, 4U, 512U);
            ring.reserve(steps);
            for (std::size_t i = 0; i < steps; ++i) {
                const double u = isClosed ? (static_cast<double>(i) / static_cast<double>(steps))
                                          : (static_cast<double>(i) / static_cast<double>(steps - 1U));
                SkPoint pt{};
                if (measure.getPosTan(static_cast<SkScalar>(u) * len, &pt, nullptr)) {
                    const double rx = static_cast<double>(pt.x());
                    const double ry = static_cast<double>(pt.y());
                    const double wx = norm.inverse.sx * rx + norm.inverse.kx * ry + norm.inverse.tx;
                    const double wy = norm.inverse.ky * rx + norm.inverse.sy * ry + norm.inverse.ty;
                    ring.push_back({wx, wy});
                }
            }
            if (ring.size() >= 2U) {
                out.contours.push_back(std::move(ring));
                out.closed.push_back(isClosed);
                ++ringsForPath;
            }
        } while (measure.nextContour());
        if (ringsForPath > 0U) {
            out.pathRingCounts.push_back(ringsForPath);
            out.pathFillRules.push_back(effectiveFillRule);
        }
    }
    return out;
}

SvgXDocument createSvgXFromContours(const SvgXFlattenedContours& contours) {
    const SvgXPath neutralStyle = makeDefaultNeutralPathStyle();
    std::vector<SvgXNode> nodes;
    auto appendRing = [](SvgXPath& dst, const std::vector<std::array<double, 2>>& pts, bool isClosed) {
        if (pts.size() < 2U) return;
        dst.segments.push_back(SvgXPathSegment{.verb = SvgXPathVerb::MoveTo, .x0 = pts[0][0], .y0 = pts[0][1]});
        for (std::size_t k = 1; k < pts.size(); ++k) {
            dst.segments.push_back(SvgXPathSegment{.verb = SvgXPathVerb::LineTo, .x0 = pts[k][0], .y0 = pts[k][1]});
        }
        if (isClosed) {
            dst.segments.push_back(SvgXPathSegment{.verb = SvgXPathVerb::Close});
        }
    };

    if (!contours.pathRingCounts.empty()) {
        std::size_t cursor = 0;
        nodes.reserve(contours.pathRingCounts.size());
        for (std::size_t p = 0; p < contours.pathRingCounts.size(); ++p) {
            const std::uint32_t rCount = contours.pathRingCounts[p];
            SvgXPath path = neutralStyle;
            path.fill.rule = (p < contours.pathFillRules.size() && contours.pathFillRules[p] != 0U)
                                 ? SvgXFillRule::EvenOdd
                                 : SvgXFillRule::NonZero;
            for (std::uint32_t r = 0; r < rCount && cursor < contours.contours.size(); ++r, ++cursor) {
                const bool isClosed = (cursor < contours.closed.size()) ? contours.closed[cursor] : true;
                appendRing(path, contours.contours[cursor], isClosed);
            }
            if (!path.segments.empty()) {
                SvgXNode n;
                n.payload = std::move(path);
                nodes.push_back(std::move(n));
            }
        }
    } else {
        nodes.reserve(contours.contours.size());
        for (std::size_t i = 0; i < contours.contours.size(); ++i) {
            const auto& pts = contours.contours[i];
            if (pts.size() < 2U) continue;
            const bool isClosed = (i < contours.closed.size()) ? contours.closed[i] : true;
            SvgXPath path = neutralStyle;
            appendRing(path, pts, isClosed);
            SvgXNode n;
            n.payload = std::move(path);
            nodes.push_back(std::move(n));
        }
    }
    return wrapPathsInDocument(contours.width, contours.height, std::move(nodes));
}

SvgXDocument applySvgXMorph(const SvgXDocument& sourceDoc,
                            const SvgXDocument& targetDoc,
                            const SvgXMorphConfig& config) {
    const double t = std::clamp(config.progress, 0.0, 1.0);
    const auto pathsA = collectDocumentPaths(sourceDoc);
    const auto pathsB = collectDocumentPaths(targetDoc);
    const std::size_t count = std::max(pathsA.size(), pathsB.size());
    if (count == 0U) {
        return wrapPathsInDocument(std::max(sourceDoc.width, targetDoc.width),
                                   std::max(sourceDoc.height, targetDoc.height),
                                   {});
    }

    auto fallbackFrom = [&](const CollectedPath& ref) {
        const SvgXRect r = fromSkRect(ref.skPath.computeTightBounds());
        const SkScalar cx = static_cast<SkScalar>(0.5 * (r.minX + r.maxX));
        const SkScalar cy = static_cast<SkScalar>(0.5 * (r.minY + r.maxY));
        SkPathBuilder b;
        b.moveTo(cx, cy);
        b.lineTo(cx + 0.01f, cy);
        b.lineTo(cx, cy + 0.01f);
        b.close();
        CollectedPath p = ref;
        p.skPath = b.detach();
        p.styleTemplate.fill.opacity = 0.0;
        p.styleTemplate.stroke.opacity = 0.0;
        return p;
    };

    std::vector<SvgXNode> nodes;
    nodes.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        const CollectedPath pa = (i < pathsA.size()) ? pathsA[i] : fallbackFrom(pathsB[i]);
        const CollectedPath pb = (i < pathsB.size()) ? pathsB[i] : fallbackFrom(pathsA[i]);
        auto ca = sampleSkPathContours(pa.skPath, config.samplesPerPath);
        auto cb = sampleSkPathContours(pb.skPath, config.samplesPerPath);
        if (ca.empty() && cb.empty()) continue;
        auto makePointFallback = [](const SampledContour& ref) {
            SampledContour d;
            d.closed = ref.closed;
            if (!ref.pts.empty()) {
                double sx = 0.0, sy = 0.0;
                for (const auto& p : ref.pts) { sx += p[0]; sy += p[1]; }
                const double inv = 1.0 / static_cast<double>(ref.pts.size());
                d.pts.assign(ref.pts.size(), {sx * inv, sy * inv});
            }
            return d;
        };
        const std::size_t cCount = std::max(ca.size(), cb.size());
        std::vector<SampledContour> blended;
        blended.reserve(cCount);
        for (std::size_t c = 0; c < cCount; ++c) {
            const SampledContour sa = !ca.empty() ? ((c < ca.size()) ? ca[c] : ca.back())
                                                  : makePointFallback(cb[c]);
            const SampledContour sb = !cb.empty() ? ((c < cb.size()) ? cb[c] : cb.back())
                                                  : makePointFallback(ca[c]);
            const std::size_t n = std::min(sa.pts.size(), sb.pts.size());
            if (n == 0U) continue;
            const std::size_t shift = (sa.closed && sb.closed) ? bestCyclicShift(sa.pts, sb.pts) : 0U;
            SampledContour outC;
            outC.closed = sa.closed || sb.closed;
            outC.pts.reserve(n);
            for (std::size_t k = 0; k < n; ++k) {
                const auto& p0 = sa.pts[k];
                const auto& p1 = sb.pts[(k + shift) % n];
                outC.pts.push_back({(1.0 - t) * p0[0] + t * p1[0],
                                    (1.0 - t) * p0[1] + t * p1[1]});
            }
            blended.push_back(std::move(outC));
        }
        const SkPath blendedSk = buildSkPathFromContours(blended, pa.skPath.getFillType());
        const SvgXPath style = config.interpolateStyle
                                   ? lerpPathStyle(pa.styleTemplate, pb.styleTemplate, t)
                                   : pa.styleTemplate;
        SvgXNode n;
        n.payload = fromSkPath(blendedSk, style);
        nodes.push_back(std::move(n));
    }
    return wrapPathsInDocument(std::max(sourceDoc.width, targetDoc.width),
                               std::max(sourceDoc.height, targetDoc.height),
                               std::move(nodes));
}

SvgXDocument applySvgXFeatureMorph(const SvgXDocument& sourceDoc,
                                   const SvgXDocument& targetDoc,
                                   const SvgXFeatureMorphConfig& config) {
    const double t = std::clamp(config.progress, 0.0, 1.0);
    const auto pathsA = collectDocumentPaths(sourceDoc);
    const auto pathsB = collectDocumentPaths(targetDoc);

    const SvgXRect boundsA = computePathsBounds(pathsA);
    const SvgXRect boundsB = computePathsBounds(pathsB);
    const double sceneDiag = std::max(
        1.0, std::hypot(std::max(boundsA.maxX, boundsB.maxX) - std::min(boundsA.minX, boundsB.minX),
                        std::max(boundsA.maxY, boundsB.maxY) - std::min(boundsA.minY, boundsB.minY)));

    std::vector<ShapeDescriptor> descA;
    std::vector<ShapeDescriptor> descB;
    descA.reserve(pathsA.size());
    descB.reserve(pathsB.size());
    for (const auto& p : pathsA) descA.push_back(computeShapeDescriptor(p, config.samplesPerShape));
    for (const auto& p : pathsB) descB.push_back(computeShapeDescriptor(p, config.samplesPerShape));

    struct MatchCandidate {
        std::size_t ia{0};
        std::size_t ib{0};
        double cost{0.0};
    };
    std::vector<MatchCandidate> candidates;
    candidates.reserve(pathsA.size() * pathsB.size());
    for (std::size_t i = 0; i < pathsA.size(); ++i) {
        for (std::size_t j = 0; j < pathsB.size(); ++j) {
            const double cost = computeShapeMatchCost(pathsA[i], descA[i], pathsB[j], descB[j], sceneDiag);
            if (cost <= config.matchThreshold) {
                candidates.push_back({i, j, cost});
            }
        }
    }
    std::sort(candidates.begin(), candidates.end(), [](const MatchCandidate& x, const MatchCandidate& y) {
        return x.cost < y.cost;
    });

    std::vector<bool> usedA(pathsA.size(), false);
    std::vector<bool> usedB(pathsB.size(), false);
    std::vector<std::pair<std::size_t, std::size_t>> matchedPairs;
    for (const auto& cand : candidates) {
        if (!usedA[cand.ia] && !usedB[cand.ib]) {
            usedA[cand.ia] = true;
            usedB[cand.ib] = true;
            matchedPairs.emplace_back(cand.ia, cand.ib);
        }
    }

    auto transformPathAroundCenter = [](const SkPath& skp,
                                        double srcCx, double srcCy,
                                        double dstCx, double dstCy,
                                        double scaleX, double scaleY) -> SkPath {
        SkMatrix m;
        m.setTranslate(static_cast<SkScalar>(dstCx), static_cast<SkScalar>(dstCy));
        m.preScale(static_cast<SkScalar>(scaleX), static_cast<SkScalar>(scaleY));
        m.preTranslate(static_cast<SkScalar>(-srcCx), static_cast<SkScalar>(-srcCy));
        return skp.makeTransform(m);
    };

    std::vector<SvgXNode> nodes;
    // 1. Matched features: preserve shape via affine interpolation (translation + scale)
    for (const auto& [ia, ib] : matchedPairs) {
        const auto& pa = pathsA[ia];
        const auto& pb = pathsB[ib];
        const auto& da = descA[ia];
        const auto& db = descB[ib];
        const double curCx = (1.0 - t) * da.cx + t * db.cx;
        const double curCy = (1.0 - t) * da.cy + t * db.cy;
        const double sx = (1.0 - t) + t * (db.width / da.width);
        const double sy = (1.0 - t) + t * (db.height / da.height);

        SkPath morphedSk;
        if (config.preserveMatchedShape) {
            morphedSk = transformPathAroundCenter(pa.skPath, da.cx, da.cy, curCx, curCy, sx, sy);
        } else {
            const SkPath alignedA = transformPathAroundCenter(pa.skPath, da.cx, da.cy, curCx, curCy, sx, sy);
            const double invSx = da.width / db.width;
            const double invSy = da.height / db.height;
            const SkPath alignedB = transformPathAroundCenter(
                pb.skPath, db.cx, db.cy, curCx, curCy, (1.0 - t) * invSx + t, (1.0 - t) * invSy + t);
            auto ca = sampleSkPathContours(alignedA, config.samplesPerShape);
            auto cb = sampleSkPathContours(alignedB, config.samplesPerShape);
            const std::size_t cCount = std::min(ca.size(), cb.size());
            std::vector<SampledContour> blended;
            for (std::size_t c = 0; c < cCount; ++c) {
                const std::size_t n = std::min(ca[c].pts.size(), cb[c].pts.size());
                SampledContour sc;
                sc.closed = ca[c].closed || cb[c].closed;
                for (std::size_t k = 0; k < n; ++k) {
                    sc.pts.push_back({(1.0 - t) * ca[c].pts[k][0] + t * cb[c].pts[k][0],
                                      (1.0 - t) * ca[c].pts[k][1] + t * cb[c].pts[k][1]});
                }
                blended.push_back(std::move(sc));
            }
            morphedSk = buildSkPathFromContours(blended, pa.skPath.getFillType());
        }
        const SvgXPath style = config.interpolateStyle
                                   ? lerpPathStyle(pa.styleTemplate, pb.styleTemplate, t)
                                   : pa.styleTemplate;
        SvgXNode n;
        n.id = !pa.id.empty() ? pa.id : pb.id;
        n.payload = fromSkPath(morphedSk, style);
        nodes.push_back(std::move(n));
    }

    // 2. Unmatched source paths: smoothly fade & shrink out
    if (t < 1.0) {
        for (std::size_t i = 0; i < pathsA.size(); ++i) {
            if (usedA[i]) continue;
            const double s = 1.0 - 0.75 * t;
            const SkPath outSk = transformPathAroundCenter(
                pathsA[i].skPath, descA[i].cx, descA[i].cy, descA[i].cx, descA[i].cy, s, s);
            SvgXPath style = pathsA[i].styleTemplate;
            style.fill.opacity *= (1.0 - t);
            style.stroke.opacity *= (1.0 - t);
            SvgXNode n;
            n.id = pathsA[i].id;
            n.payload = fromSkPath(outSk, style);
            nodes.push_back(std::move(n));
        }
    }

    // 3. Unmatched target paths (e.g. '(', ')', '^2'): smoothly fade & grow in
    if (t > 0.0) {
        for (std::size_t j = 0; j < pathsB.size(); ++j) {
            if (usedB[j]) continue;
            const double s = 0.25 + 0.75 * t;
            const SkPath outSk = transformPathAroundCenter(
                pathsB[j].skPath, descB[j].cx, descB[j].cy, descB[j].cx, descB[j].cy, s, s);
            SvgXPath style = pathsB[j].styleTemplate;
            style.fill.opacity *= t;
            style.stroke.opacity *= t;
            SvgXNode n;
            n.id = pathsB[j].id;
            n.payload = fromSkPath(outSk, style);
            nodes.push_back(std::move(n));
        }
    }

    return wrapPathsInDocument(std::max(sourceDoc.width, targetDoc.width),
                               std::max(sourceDoc.height, targetDoc.height),
                               std::move(nodes));
}

} // namespace stucanvas::svgx
