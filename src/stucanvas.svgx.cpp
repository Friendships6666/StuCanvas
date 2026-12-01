module;

#include "svg_usvg_ffi.h"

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

SvgXImage::SvgXImage() = default;
SvgXImage::~SvgXImage() = default;
SvgXImage::SvgXImage(const SvgXImage&) = default;
SvgXImage& SvgXImage::operator=(const SvgXImage&) = default;
SvgXImage::SvgXImage(SvgXImage&&) noexcept = default;
SvgXImage& SvgXImage::operator=(SvgXImage&&) noexcept = default;

SvgXFilterPrimitive::SvgXFilterPrimitive() = default;
SvgXFilterPrimitive::~SvgXFilterPrimitive() = default;
SvgXFilterPrimitive::SvgXFilterPrimitive(const SvgXFilterPrimitive&) = default;
SvgXFilterPrimitive& SvgXFilterPrimitive::operator=(const SvgXFilterPrimitive&) = default;
SvgXFilterPrimitive::SvgXFilterPrimitive(SvgXFilterPrimitive&&) noexcept = default;
SvgXFilterPrimitive& SvgXFilterPrimitive::operator=(SvgXFilterPrimitive&&) noexcept = default;

SvgXClipPath::SvgXClipPath() = default;
SvgXClipPath::~SvgXClipPath() = default;
SvgXClipPath::SvgXClipPath(const SvgXClipPath&) = default;
SvgXClipPath& SvgXClipPath::operator=(const SvgXClipPath&) = default;
SvgXClipPath::SvgXClipPath(SvgXClipPath&&) noexcept = default;
SvgXClipPath& SvgXClipPath::operator=(SvgXClipPath&&) noexcept = default;

SvgXMask::SvgXMask() = default;
SvgXMask::~SvgXMask() = default;
SvgXMask::SvgXMask(const SvgXMask&) = default;
SvgXMask& SvgXMask::operator=(const SvgXMask&) = default;
SvgXMask::SvgXMask(SvgXMask&&) noexcept = default;
SvgXMask& SvgXMask::operator=(SvgXMask&&) noexcept = default;

SvgXGroup::SvgXGroup() = default;
SvgXGroup::~SvgXGroup() = default;
SvgXGroup::SvgXGroup(const SvgXGroup&) = default;
SvgXGroup& SvgXGroup::operator=(const SvgXGroup&) = default;
SvgXGroup::SvgXGroup(SvgXGroup&&) noexcept = default;
SvgXGroup& SvgXGroup::operator=(SvgXGroup&&) noexcept = default;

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
    static std::mutex cacheMtx;
    static std::unordered_map<std::string, SvgXDocument> cacheMap;
    static std::deque<std::string> cacheOrder;

    if (svgUtf8.size() <= kMaxCacheStringBytes) {
        std::lock_guard<std::mutex> lock(cacheMtx);
        if (auto it = cacheMap.find(std::string(svgUtf8)); it != cacheMap.end()) {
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

SvgXDocument createSVGXFromTypst(std::string_view typstSourceOrPath, int pageIndex) {
    const std::string svgStr = compileTypstToSvgString(typstSourceOrPath, pageIndex);
    return parseSvgX(svgStr);
}

SvgXDocument createSVGXFromTypstString(std::string_view typstUtf8,
                                       std::string_view rootDir,
                                       int pageIndex) {
    const std::string svgStr = compileTypstStrImpl(typstUtf8, rootDir, pageIndex);
    return parseSvgX(svgStr);
}

SvgXDocument createSVGXFromTypstFile(std::string_view filePath, int pageIndex) {
    const std::string svgStr = compileTypstFileImpl(filePath, pageIndex);
    return parseSvgX(svgStr);
}

std::size_t countSvgXNodes(const SvgXNode& node) noexcept {
    std::size_t count = 1;
    if (const auto* g = node.tryGroup()) {
        for (const auto& child : g->children) count += countSvgXNodes(child);
    } else if (const auto* t = node.tryText()) {
        for (const auto& child : t->flattened.children) count += countSvgXNodes(child);
    }
    return count;
}

SvgXNode* findSvgXNodeById(SvgXNode& node, std::string_view id) noexcept {
    if (!id.empty() && node.id == id) return &node;
    if (auto* g = node.tryGroup()) {
        for (auto& child : g->children) {
            if (auto* found = findSvgXNodeById(child, id)) return found;
        }
    } else if (auto* t = node.tryText()) {
        for (auto& child : t->flattened.children) {
            if (auto* found = findSvgXNodeById(child, id)) return found;
        }
    }
    return nullptr;
}

const SvgXNode* findSvgXNodeById(const SvgXNode& node, std::string_view id) noexcept {
    return findSvgXNodeById(const_cast<SvgXNode&>(node), id);
}

void setSvgXNodeTransform(SvgXNode& node, const SvgXTransform& transform) noexcept {
    if (auto* g = node.tryGroup()) {
        g->transform = transform;
    } else if (auto* t = node.tryText()) {
        t->flattened.transform = transform;
    }
}

void setSvgXNodeOpacity(SvgXNode& node, double opacity) noexcept {
    const double clamped = std::clamp(opacity, 0.0, 1.0);
    if (auto* g = node.tryGroup()) {
        g->opacity = clamped;
    } else if (auto* p = node.tryPath()) {
        p->fill.opacity = clamped;
        p->stroke.opacity = clamped;
    } else if (auto* t = node.tryText()) {
        t->flattened.opacity = clamped;
    }
}

void setSvgXNodeTrimPath(SvgXNode& node, double startT, double stopT, bool inverted) noexcept {
    const double s = std::clamp(startT, 0.0, 1.0);
    const double e = std::clamp(stopT, 0.0, 1.0);
    node.skia.trimPath.enabled = true;
    node.skia.trimPath.startT = s;
    node.skia.trimPath.stopT = e;
    node.skia.trimPath.inverted = inverted;
    if (auto* g = node.tryGroup()) {
        for (auto& child : g->children) {
            setSvgXNodeTrimPath(child, s, e, inverted);
        }
    } else if (auto* t = node.tryText()) {
        for (auto& child : t->flattened.children) {
            setSvgXNodeTrimPath(child, s, e, inverted);
        }
    }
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

SvgXWriteAnimationFactory::SvgXWriteAnimationFactory(SvgXDocument sourceDoc, SvgXWriteAnimationConfig config)
    : sourceDoc_(std::move(sourceDoc)),
      config_(std::move(config)),
      pathCount_(countWritePaths(sourceDoc_.root)) {}

SvgXDocument SvgXWriteAnimationFactory::sampleAt(double progress) const {
    SvgXDocument out = sourceDoc_;
    double p = std::clamp(progress, 0.0, 1.0);
    if (config_.reverse) {
        p = 1.0 - p;
    }
    std::size_t cursor = 0U;
    applyWriteToNode(out.root, p, config_, pathCount_, cursor);
    return out;
}

SvgXDocument applySvgXWriteAnimation(const SvgXDocument& sourceDoc,
                                     double progress,
                                     const SvgXWriteAnimationConfig& config) {
    SvgXWriteAnimationFactory factory(sourceDoc, config);
    return factory.sampleAt(progress);
}

} // namespace stucanvas::svgx
