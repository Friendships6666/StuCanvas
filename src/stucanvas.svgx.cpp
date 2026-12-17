module;

#include "svg_usvg_ffi.h"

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
#include <utility>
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

SvgXDocument createSVGXFromTypst(const SvgXFromTypstDesc& desc) {
    if (looksLikeExistingFile(desc.typstSourceOrPath)) {
        return createSVGXFromTypstFile({
            .filePath = desc.typstSourceOrPath,
            .targetCanvasRect = desc.targetCanvasRect,
            .pageIndex = desc.pageIndex,
        });
    }
    return createSVGXFromTypstString({
        .typstUtf8 = desc.typstSourceOrPath,
        .targetCanvasRect = desc.targetCanvasRect,
        .pageIndex = desc.pageIndex,
    });
}

SvgXDocument createSVGXFromTypstString(const SvgXFromTypstStringDesc& desc) {
    return fitSvgXToTargetRect(
        getOrCompileTypstStringDoc(desc.typstUtf8, desc.rootDir, desc.pageIndex), desc.targetCanvasRect);
}

SvgXDocument createSVGXFromTypstFile(const SvgXFromTypstFileDesc& desc) {
    const std::string svgStr = compileTypstFileImpl(desc.filePath, desc.pageIndex);
    return fitSvgXToTargetRect(parseSvgX(svgStr), desc.targetCanvasRect);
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

std::size_t SvgXGroup::childCount() const noexcept {
    return children.size();
}

SvgXNode* SvgXGroup::findChildById(std::string_view id) noexcept {
    return const_cast<SvgXNode*>(std::as_const(*this).findChildById(id));
}

const SvgXNode* SvgXGroup::findChildById(std::string_view id) const noexcept {
    const auto child = std::find_if(children.begin(), children.end(), [id](const auto& node) {
        return node.hasId(id);
    });
    return child == children.end() ? nullptr : &*child;
}

SvgXNode makeSvgXGroup(SvgXGroupDesc desc) {
    SvgXGroup group;
    group.children = std::move(desc.children);
    return {.id = std::move(desc.id), .payload = std::move(group)};
}

SvgXNode& SvgXGroup::appendChild(SvgXNode child) {
    children.push_back(std::move(child));
    return children.back();
}

SvgXNode& SvgXGroup::appendGroup(SvgXGroupDesc desc) {
    return appendChild(makeSvgXGroup(std::move(desc)));
}

SvgXNode& SvgXGroup::insertChild(std::size_t index, SvgXNode child) {
    if (index > children.size()) throw std::out_of_range("SvgXGroup::insertChild: invalid index");
    return *children.insert(children.begin() + static_cast<std::ptrdiff_t>(index), std::move(child));
}

SvgXNode SvgXGroup::extractChild(std::size_t index) {
    SvgXNode result = std::move(children.at(index));
    children.erase(children.begin() + static_cast<std::ptrdiff_t>(index));
    return result;
}

void SvgXGroup::moveChild(std::size_t fromIndex, std::size_t toIndex) {
    if (fromIndex >= children.size() || toIndex >= children.size()) {
        throw std::out_of_range("SvgXGroup::moveChild: invalid index");
    }
    auto from = children.begin() + static_cast<std::ptrdiff_t>(fromIndex);
    auto to = children.begin() + static_cast<std::ptrdiff_t>(toIndex);
    if (from < to) std::rotate(from, from + 1, to + 1);
    if (to < from) std::rotate(to, from, from + 1);
}

SvgXNode& SvgXNode::appendChild(SvgXNode child) {
    if (auto* g = tryGroup()) {
        return g->appendChild(std::move(child));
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

SvgXGroup* SvgXDocument::findGroupById(std::string_view id) noexcept {
    return const_cast<SvgXGroup*>(std::as_const(*this).findGroupById(id));
}

const SvgXGroup* SvgXDocument::findGroupById(std::string_view id) const noexcept {
    const auto* node = findById(id);
    return node ? node->tryGroup() : nullptr;
}

SvgXGroup& SvgXDocument::requireGroupById(std::string_view id) {
    return const_cast<SvgXGroup&>(std::as_const(*this).requireGroupById(id));
}

const SvgXGroup& SvgXDocument::requireGroupById(std::string_view id) const {
    if (const auto* group = requireById(id).tryGroup()) return *group;
    throw std::invalid_argument("SvgXDocument::requireGroupById: expected a group: " + std::string(id));
}

std::vector<std::string> SvgXDocument::allIds() const {
    std::vector<std::string> ids;
    root.forEach([&](const SvgXNode& n) {
        if (!n.id.empty()) ids.push_back(n.id);
    });
    return ids;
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

void setSvgXNodeOpacity(SvgXNode& node, double opacity) noexcept {
    node.setOpacity(opacity);
}

void setSvgXNodeTrimPath(SvgXNode& node, double startT, double stopT, bool inverted) noexcept {
    node.setTrimPath(startT, stopT, inverted);
}

} // namespace stucanvas::svgx
