#pragma once

#include <cstddef>
#include <cstdint>

extern "C" {

struct ScSvgXNode;
struct ScSvgXGroup;
struct ScSvgXDocument;

struct ScSvgXTransform {
    double sx;
    double ky;
    double kx;
    double sy;
    double tx;
    double ty;
};

struct ScSvgXRect {
    double min_x;
    double min_y;
    double max_x;
    double max_y;
};

struct ScSvgXColor {
    std::uint8_t r;
    std::uint8_t g;
    std::uint8_t b;
    std::uint8_t a;
};

struct ScSvgXGradientStop {
    double offset;
    ScSvgXColor color;
};

enum ScSvgXPaintKind : std::uint8_t {
    SC_SVGX_PAINT_NONE = 0,
    SC_SVGX_PAINT_COLOR = 1,
    SC_SVGX_PAINT_LINEAR_GRADIENT = 2,
    SC_SVGX_PAINT_RADIAL_GRADIENT = 3,
    SC_SVGX_PAINT_PATTERN = 4
};

enum ScSvgXSpreadMethod : std::uint8_t {
    SC_SVGX_SPREAD_PAD = 0,
    SC_SVGX_SPREAD_REFLECT = 1,
    SC_SVGX_SPREAD_REPEAT = 2
};

enum ScSvgXShapeRendering : std::uint8_t {
    SC_SVGX_SHAPE_OPTIMIZE_SPEED = 0,
    SC_SVGX_SHAPE_CRISP_EDGES = 1,
    SC_SVGX_SHAPE_GEOMETRIC_PRECISION = 2
};

struct ScSvgXPaint {
    std::uint8_t kind;
    ScSvgXColor color;
    double opacity;
    const char* id;
    double x1;
    double y1;
    double x2;
    double y2;
    double cx;
    double cy;
    double r;
    double fx;
    double fy;
    double fr;
    ScSvgXRect pattern_rect;
    const ScSvgXGroup* pattern_root;
    std::uint8_t spread;
    ScSvgXTransform transform;
    const ScSvgXGradientStop* stops;
    std::uint32_t stop_count;
};

struct ScSvgXFill {
    std::uint8_t present;
    ScSvgXPaint paint;
    double opacity;
    std::uint8_t rule; // 0 = NonZero, 1 = EvenOdd
};

struct ScSvgXStroke {
    std::uint8_t present;
    ScSvgXPaint paint;
    double width;
    double miter_limit;
    std::uint8_t line_cap;  // 0 = Butt, 1 = Round, 2 = Square
    std::uint8_t line_join; // 0 = Miter, 1 = MiterClip, 2 = Round, 3 = Bevel
    double opacity;
    double dash_offset;
    const double* dasharray;
    std::uint32_t dasharray_count;
};

enum ScSvgXPathVerb : std::uint8_t {
    SC_SVGX_VERB_MOVE_TO = 0,
    SC_SVGX_VERB_LINE_TO = 1,
    SC_SVGX_VERB_QUAD_TO = 2,
    SC_SVGX_VERB_CUBIC_TO = 3,
    SC_SVGX_VERB_CLOSE = 4
};

struct ScSvgXPathSegment {
    std::uint8_t verb;
    double x0;
    double y0;
    double x1;
    double y1;
    double x2;
    double y2;
};

struct ScSvgXPath {
    const ScSvgXPathSegment* segments;
    std::uint32_t segment_count;
    ScSvgXFill fill;
    ScSvgXStroke stroke;
    std::uint8_t visible;
    std::uint8_t paint_order;    // 0 = FillAndStroke, 1 = StrokeAndFill
    std::uint8_t rendering_mode; // ScSvgXShapeRendering
    ScSvgXRect bounding_box;
    ScSvgXRect abs_bounding_box;
    ScSvgXRect stroke_bounding_box;
    ScSvgXRect abs_stroke_bounding_box;
};

enum ScSvgXImageKind : std::uint8_t {
    SC_SVGX_IMAGE_PNG = 0,
    SC_SVGX_IMAGE_JPEG = 1,
    SC_SVGX_IMAGE_GIF = 2,
    SC_SVGX_IMAGE_WEBP = 3,
    SC_SVGX_IMAGE_SVG = 4
};

struct ScSvgXImage {
    std::uint8_t kind;           // ScSvgXImageKind
    std::uint8_t rendering_mode; // 0 = OptimizeQuality, 1 = OptimizeSpeed, 2 = Pixelated
    std::uint8_t visible;
    double width;
    double height;
    const std::uint8_t* bytes;
    std::uint32_t byte_count;
    const ScSvgXDocument* sub_svg; // populated when kind == SC_SVGX_IMAGE_SVG
    ScSvgXRect bounding_box;
    ScSvgXRect abs_bounding_box;
};

// =========================================================================
// SVG Filter Primitives (full usvg::filter coverage)
// =========================================================================

enum ScSvgXFilterInputKind : std::uint8_t {
    SC_SVGX_FILTER_INPUT_SOURCE_GRAPHIC = 0,
    SC_SVGX_FILTER_INPUT_SOURCE_ALPHA = 1,
    SC_SVGX_FILTER_INPUT_REFERENCE = 2
};

struct ScSvgXFilterInput {
    std::uint8_t kind;
    const char* reference;
};

enum ScSvgXFilterKind : std::uint8_t {
    SC_SVGX_FILTER_BLEND = 0,
    SC_SVGX_FILTER_COLOR_MATRIX = 1,
    SC_SVGX_FILTER_COMPONENT_TRANSFER = 2,
    SC_SVGX_FILTER_COMPOSITE = 3,
    SC_SVGX_FILTER_CONVOLVE_MATRIX = 4,
    SC_SVGX_FILTER_DISPLACEMENT_MAP = 5,
    SC_SVGX_FILTER_DROP_SHADOW = 6,
    SC_SVGX_FILTER_FLOOD = 7,
    SC_SVGX_FILTER_GAUSSIAN_BLUR = 8,
    SC_SVGX_FILTER_IMAGE = 9,
    SC_SVGX_FILTER_DIFFUSE_LIGHTING = 10,
    SC_SVGX_FILTER_SPECULAR_LIGHTING = 11,
    SC_SVGX_FILTER_MERGE = 12,
    SC_SVGX_FILTER_MORPHOLOGY = 13,
    SC_SVGX_FILTER_OFFSET = 14,
    SC_SVGX_FILTER_TILE = 15,
    SC_SVGX_FILTER_TURBULENCE = 16
};

struct ScSvgXTransferFunction {
    std::uint8_t kind; // 0=Identity, 1=Table, 2=Discrete, 3=Linear, 4=Gamma
    const double* values;
    std::uint32_t value_count;
    double slope;
    double intercept;
    double amplitude;
    double exponent;
    double offset;
};

struct ScSvgXLightSource {
    std::uint8_t kind; // 0=Distant, 1=Point, 2=Spot
    double azimuth;
    double elevation;
    double x;
    double y;
    double z;
    double points_at_x;
    double points_at_y;
    double points_at_z;
    double specular_exponent;
    std::uint8_t has_limiting_cone_angle;
    double limiting_cone_angle;
};

struct ScSvgXFilterPrimitive {
    ScSvgXRect rect;
    std::uint8_t color_interpolation; // 0=SRGB, 1=LinearRGB
    const char* result;
    std::uint8_t kind; // ScSvgXFilterKind

    ScSvgXFilterInput input1;
    ScSvgXFilterInput input2;
    const ScSvgXFilterInput* merge_inputs;
    std::uint32_t merge_input_count;

    // Blend / Composite / Morphology / ColorMatrix / Turbulence / EdgeMode / Channels
    std::uint8_t mode_or_op; // BlendMode, CompositeOperator, MorphologyOperator, ColorMatrixKind, TurbulenceKind
    std::uint8_t edge_mode;  // 0=None, 1=Duplicate, 2=Wrap
    std::uint8_t x_channel;  // 0=R, 1=G, 2=B, 3=A
    std::uint8_t y_channel;
    std::uint8_t flag0;      // preserve_alpha / stitch_tiles

    // Scalar parameters
    double f0; // std_dev_x / dx / scale / surface_scale / divisor / base_frequency_x / radius_x / saturate / hue_rotate / k1
    double f1; // std_dev_y / dy / diffuse_or_specular_constant / bias / base_frequency_y / radius_y / k2
    double f2; // specular_exponent / k3
    double f3; // k4
    std::int32_t i0; // num_octaves / target_x
    std::int32_t i1; // seed / target_y
    std::uint32_t u0; // convolve rows
    std::uint32_t u1; // convolve cols

    ScSvgXColor color;
    double opacity;

    const double* matrix_values;
    std::uint32_t matrix_value_count;

    ScSvgXTransferFunction func_r;
    ScSvgXTransferFunction func_g;
    ScSvgXTransferFunction func_b;
    ScSvgXTransferFunction func_a;

    ScSvgXLightSource light_source;
    const ScSvgXGroup* filter_image_root;
};

struct ScSvgXFilter {
    const char* id;
    ScSvgXRect rect;
    const ScSvgXFilterPrimitive* primitives;
    std::uint32_t primitive_count;
};

// =========================================================================
// SVG Text (full usvg::text coverage)
// =========================================================================

struct ScSvgXFontVariation {
    std::uint8_t tag[4];
    double value;
};

struct ScSvgXFont {
    const char* const* families;
    std::uint32_t family_count;
    std::uint8_t style;   // 0=Normal, 1=Italic, 2=Oblique
    std::uint8_t stretch; // 0..8 UltraCondensed..UltraExpanded
    std::uint16_t weight;
    const ScSvgXFontVariation* variations;
    std::uint32_t variation_count;
};

struct ScSvgXTextDecorationStyle {
    std::uint8_t present;
    ScSvgXFill fill;
    ScSvgXStroke stroke;
};

struct ScSvgXTextDecoration {
    ScSvgXTextDecorationStyle underline;
    ScSvgXTextDecorationStyle overline;
    ScSvgXTextDecorationStyle line_through;
};

struct ScSvgXBaselineShift {
    std::uint8_t kind; // 0=Baseline, 1=Subscript, 2=Superscript, 3=Number
    double value;
};

struct ScSvgXTextSpan {
    std::uint32_t start;
    std::uint32_t end;
    ScSvgXFill fill;
    ScSvgXStroke stroke;
    std::uint8_t paint_order;
    ScSvgXFont font;
    double font_size;
    std::uint8_t small_caps;
    std::uint8_t apply_kerning;
    std::uint8_t optical_sizing; // 0=Auto, 1=None
    ScSvgXTextDecoration decoration;
    std::uint8_t dominant_baseline;
    std::uint8_t alignment_baseline;
    const ScSvgXBaselineShift* baseline_shifts;
    std::uint32_t baseline_shift_count;
    std::uint8_t visible;
    double letter_spacing;
    double word_spacing;
    std::uint8_t has_text_length;
    double text_length;
    std::uint8_t length_adjust; // 0=Spacing, 1=SpacingAndGlyphs
};

struct ScSvgXTextPath {
    const char* id;
    double start_offset;
    const ScSvgXPathSegment* segments;
    std::uint32_t segment_count;
};

struct ScSvgXTextChunk {
    std::uint8_t has_x;
    std::uint8_t has_y;
    double x;
    double y;
    std::uint8_t anchor;    // 0=Start, 1=Middle, 2=End
    std::uint8_t flow_kind; // 0=Linear, 1=Path
    ScSvgXTextPath text_path;
    const char* text;
    const ScSvgXTextSpan* spans;
    std::uint32_t span_count;
};

// =========================================================================
// ClipPath, Mask, Group, Text, Node, Document
// =========================================================================

struct ScSvgXClipPath {
    std::uint8_t present;
    const char* id;
    ScSvgXTransform transform;
    const ScSvgXClipPath* nested_clip_path;
    const ScSvgXGroup* root;
};

struct ScSvgXMask {
    std::uint8_t present;
    const char* id;
    std::uint8_t kind; // 0 = Luminance, 1 = Alpha
    ScSvgXRect rect;
    const ScSvgXMask* nested_mask;
    const ScSvgXGroup* root;
};

struct ScSvgXGroup {
    ScSvgXTransform transform;
    double opacity;
    std::uint8_t blend_mode;
    std::uint8_t isolate;
    std::uint8_t should_isolate;
    ScSvgXClipPath clip_path;
    ScSvgXMask mask;
    const ScSvgXFilter* filters;
    std::uint32_t filter_count;
    ScSvgXRect bounding_box;
    ScSvgXRect abs_bounding_box;
    ScSvgXRect stroke_bounding_box;
    ScSvgXRect abs_stroke_bounding_box;
    ScSvgXRect layer_bounding_box;
    ScSvgXRect abs_layer_bounding_box;
    const ScSvgXNode* children;
    std::uint32_t child_count;
};

struct ScSvgXText {
    std::uint8_t rendering_mode; // 0=OptimizeSpeed, 1=OptimizeLegibility, 2=GeometricPrecision
    std::uint8_t writing_mode;   // 0=LeftToRight, 1=TopToBottom
    const double* dx;
    std::uint32_t dx_count;
    const double* dy;
    std::uint32_t dy_count;
    const double* rotate;
    std::uint32_t rotate_count;
    const ScSvgXTextChunk* chunks;
    std::uint32_t chunk_count;
    ScSvgXRect bounding_box;
    ScSvgXRect abs_bounding_box;
    ScSvgXRect stroke_bounding_box;
    ScSvgXRect abs_stroke_bounding_box;
    ScSvgXGroup flattened;
};

enum ScSvgXNodeKind : std::uint8_t {
    SC_SVGX_NODE_GROUP = 0,
    SC_SVGX_NODE_PATH = 1,
    SC_SVGX_NODE_IMAGE = 2,
    SC_SVGX_NODE_TEXT = 3
};

struct ScSvgXNode {
    const char* id;
    std::uint8_t kind;
    ScSvgXTransform abs_transform;
    ScSvgXGroup group;
    ScSvgXPath path;
    ScSvgXImage image;
    ScSvgXText text;
};

struct ScSvgXDocument {
    double width;
    double height;
    ScSvgXNode root;
    void* _internal;
};

std::uint32_t sc_usvg_version();
int sc_usvg_parse_str(const char* svg_utf8, std::size_t len, ScSvgXDocument* out_doc);
void sc_usvg_free_document(ScSvgXDocument* doc);

int sc_typst_compile_str_to_svg(
    const char* typst_utf8,
    std::size_t len,
    const char* root_dir,
    std::size_t root_dir_len,
    int page_index,
    char** out_svg_ptr,
    std::size_t* out_svg_len,
    char** out_err_ptr,
    std::size_t* out_err_len);

int sc_typst_compile_file_to_svg(
    const char* file_path,
    std::size_t file_path_len,
    int page_index,
    char** out_svg_ptr,
    std::size_t* out_svg_len,
    char** out_err_ptr,
    std::size_t* out_err_len);

void sc_typst_free_string(char* ptr, std::size_t len);

}
