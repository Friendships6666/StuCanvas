#![deny(unsafe_op_in_unsafe_fn)]

mod typst_world;

use std::ffi::{CStr, CString, c_char, c_void};
use std::path::Path;
use std::ptr;
use std::sync::{Arc, OnceLock};

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXTransform {
    pub sx: f64,
    pub ky: f64,
    pub kx: f64,
    pub sy: f64,
    pub tx: f64,
    pub ty: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXRect {
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXColor {
    pub r: u8,
    pub g: u8,
    pub b: u8,
    pub a: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXGradientStop {
    pub offset: f64,
    pub color: ScSvgXColor,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXPaint {
    pub kind: u8,
    pub color: ScSvgXColor,
    pub opacity: f64,
    pub id: *const c_char,
    pub x1: f64,
    pub y1: f64,
    pub x2: f64,
    pub y2: f64,
    pub cx: f64,
    pub cy: f64,
    pub r: f64,
    pub fx: f64,
    pub fy: f64,
    pub fr: f64,
    pub pattern_rect: ScSvgXRect,
    pub pattern_root: *const ScSvgXGroup,
    pub spread: u8,
    pub transform: ScSvgXTransform,
    pub stops: *const ScSvgXGradientStop,
    pub stop_count: u32,
}

impl Default for ScSvgXPaint {
    fn default() -> Self {
        Self {
            kind: 0,
            color: ScSvgXColor::default(),
            opacity: 1.0,
            id: ptr::null(),
            x1: 0.0,
            y1: 0.0,
            x2: 0.0,
            y2: 0.0,
            cx: 0.0,
            cy: 0.0,
            r: 0.0,
            fx: 0.0,
            fy: 0.0,
            fr: 0.0,
            pattern_rect: ScSvgXRect::default(),
            pattern_root: ptr::null(),
            spread: 0,
            transform: ScSvgXTransform::default(),
            stops: ptr::null(),
            stop_count: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXFill {
    pub present: u8,
    pub paint: ScSvgXPaint,
    pub opacity: f64,
    pub rule: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXStroke {
    pub present: u8,
    pub paint: ScSvgXPaint,
    pub width: f64,
    pub miter_limit: f64,
    pub line_cap: u8,
    pub line_join: u8,
    pub opacity: f64,
    pub dash_offset: f64,
    pub dasharray: *const f64,
    pub dasharray_count: u32,
}

impl Default for ScSvgXStroke {
    fn default() -> Self {
        Self {
            present: 0,
            paint: ScSvgXPaint::default(),
            width: 1.0,
            miter_limit: 4.0,
            line_cap: 0,
            line_join: 0,
            opacity: 1.0,
            dash_offset: 0.0,
            dasharray: ptr::null(),
            dasharray_count: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXPathSegment {
    pub verb: u8,
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
    pub x2: f64,
    pub y2: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXPath {
    pub segments: *const ScSvgXPathSegment,
    pub segment_count: u32,
    pub fill: ScSvgXFill,
    pub stroke: ScSvgXStroke,
    pub visible: u8,
    pub paint_order: u8,
    pub rendering_mode: u8,
    pub bounding_box: ScSvgXRect,
    pub abs_bounding_box: ScSvgXRect,
    pub stroke_bounding_box: ScSvgXRect,
    pub abs_stroke_bounding_box: ScSvgXRect,
}

impl Default for ScSvgXPath {
    fn default() -> Self {
        Self {
            segments: ptr::null(),
            segment_count: 0,
            fill: ScSvgXFill::default(),
            stroke: ScSvgXStroke::default(),
            visible: 1,
            paint_order: 0,
            rendering_mode: 2,
            bounding_box: ScSvgXRect::default(),
            abs_bounding_box: ScSvgXRect::default(),
            stroke_bounding_box: ScSvgXRect::default(),
            abs_stroke_bounding_box: ScSvgXRect::default(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXImage {
    pub kind: u8,
    pub rendering_mode: u8,
    pub visible: u8,
    pub width: f64,
    pub height: f64,
    pub bytes: *const u8,
    pub byte_count: u32,
    pub sub_svg: *const ScSvgXDocument,
    pub bounding_box: ScSvgXRect,
    pub abs_bounding_box: ScSvgXRect,
}

impl Default for ScSvgXImage {
    fn default() -> Self {
        Self {
            kind: 0,
            rendering_mode: 0,
            visible: 1,
            width: 0.0,
            height: 0.0,
            bytes: ptr::null(),
            byte_count: 0,
            sub_svg: ptr::null(),
            bounding_box: ScSvgXRect::default(),
            abs_bounding_box: ScSvgXRect::default(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXFilterInput {
    pub kind: u8,
    pub reference: *const c_char,
}

impl Default for ScSvgXFilterInput {
    fn default() -> Self {
        Self {
            kind: 0,
            reference: ptr::null(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXTransferFunction {
    pub kind: u8,
    pub values: *const f64,
    pub value_count: u32,
    pub slope: f64,
    pub intercept: f64,
    pub amplitude: f64,
    pub exponent: f64,
    pub offset: f64,
}

impl Default for ScSvgXTransferFunction {
    fn default() -> Self {
        Self {
            kind: 0,
            values: ptr::null(),
            value_count: 0,
            slope: 1.0,
            intercept: 0.0,
            amplitude: 1.0,
            exponent: 1.0,
            offset: 0.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXLightSource {
    pub kind: u8,
    pub azimuth: f64,
    pub elevation: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub points_at_x: f64,
    pub points_at_y: f64,
    pub points_at_z: f64,
    pub specular_exponent: f64,
    pub has_limiting_cone_angle: u8,
    pub limiting_cone_angle: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXFilterPrimitive {
    pub rect: ScSvgXRect,
    pub color_interpolation: u8,
    pub result: *const c_char,
    pub kind: u8,
    pub input1: ScSvgXFilterInput,
    pub input2: ScSvgXFilterInput,
    pub merge_inputs: *const ScSvgXFilterInput,
    pub merge_input_count: u32,
    pub mode_or_op: u8,
    pub edge_mode: u8,
    pub x_channel: u8,
    pub y_channel: u8,
    pub flag0: u8,
    pub f0: f64,
    pub f1: f64,
    pub f2: f64,
    pub f3: f64,
    pub i0: i32,
    pub i1: i32,
    pub u0: u32,
    pub u1: u32,
    pub color: ScSvgXColor,
    pub opacity: f64,
    pub matrix_values: *const f64,
    pub matrix_value_count: u32,
    pub func_r: ScSvgXTransferFunction,
    pub func_g: ScSvgXTransferFunction,
    pub func_b: ScSvgXTransferFunction,
    pub func_a: ScSvgXTransferFunction,
    pub light_source: ScSvgXLightSource,
    pub filter_image_root: *const ScSvgXGroup,
}

impl Default for ScSvgXFilterPrimitive {
    fn default() -> Self {
        Self {
            rect: ScSvgXRect::default(),
            color_interpolation: 0,
            result: ptr::null(),
            kind: 0,
            input1: ScSvgXFilterInput::default(),
            input2: ScSvgXFilterInput::default(),
            merge_inputs: ptr::null(),
            merge_input_count: 0,
            mode_or_op: 0,
            edge_mode: 0,
            x_channel: 0,
            y_channel: 0,
            flag0: 0,
            f0: 0.0,
            f1: 0.0,
            f2: 0.0,
            f3: 0.0,
            i0: 0,
            i1: 0,
            u0: 0,
            u1: 0,
            color: ScSvgXColor::default(),
            opacity: 1.0,
            matrix_values: ptr::null(),
            matrix_value_count: 0,
            func_r: ScSvgXTransferFunction::default(),
            func_g: ScSvgXTransferFunction::default(),
            func_b: ScSvgXTransferFunction::default(),
            func_a: ScSvgXTransferFunction::default(),
            light_source: ScSvgXLightSource::default(),
            filter_image_root: ptr::null(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXFilter {
    pub id: *const c_char,
    pub rect: ScSvgXRect,
    pub primitives: *const ScSvgXFilterPrimitive,
    pub primitive_count: u32,
}

impl Default for ScSvgXFilter {
    fn default() -> Self {
        Self {
            id: ptr::null(),
            rect: ScSvgXRect::default(),
            primitives: ptr::null(),
            primitive_count: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXFontVariation {
    pub tag: [u8; 4],
    pub value: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXFont {
    pub families: *const *const c_char,
    pub family_count: u32,
    pub style: u8,
    pub stretch: u8,
    pub weight: u16,
    pub variations: *const ScSvgXFontVariation,
    pub variation_count: u32,
}

impl Default for ScSvgXFont {
    fn default() -> Self {
        Self {
            families: ptr::null(),
            family_count: 0,
            style: 0,
            stretch: 4,
            weight: 400,
            variations: ptr::null(),
            variation_count: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXTextDecorationStyle {
    pub present: u8,
    pub fill: ScSvgXFill,
    pub stroke: ScSvgXStroke,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXTextDecoration {
    pub underline: ScSvgXTextDecorationStyle,
    pub overline: ScSvgXTextDecorationStyle,
    pub line_through: ScSvgXTextDecorationStyle,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct ScSvgXBaselineShift {
    pub kind: u8,
    pub value: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXTextSpan {
    pub start: u32,
    pub end: u32,
    pub fill: ScSvgXFill,
    pub stroke: ScSvgXStroke,
    pub paint_order: u8,
    pub font: ScSvgXFont,
    pub font_size: f64,
    pub small_caps: u8,
    pub apply_kerning: u8,
    pub optical_sizing: u8,
    pub decoration: ScSvgXTextDecoration,
    pub dominant_baseline: u8,
    pub alignment_baseline: u8,
    pub baseline_shifts: *const ScSvgXBaselineShift,
    pub baseline_shift_count: u32,
    pub visible: u8,
    pub letter_spacing: f64,
    pub word_spacing: f64,
    pub has_text_length: u8,
    pub text_length: f64,
    pub length_adjust: u8,
}

impl Default for ScSvgXTextSpan {
    fn default() -> Self {
        Self {
            start: 0,
            end: 0,
            fill: ScSvgXFill::default(),
            stroke: ScSvgXStroke::default(),
            paint_order: 0,
            font: ScSvgXFont::default(),
            font_size: 12.0,
            small_caps: 0,
            apply_kerning: 1,
            optical_sizing: 0,
            decoration: ScSvgXTextDecoration::default(),
            dominant_baseline: 0,
            alignment_baseline: 0,
            baseline_shifts: ptr::null(),
            baseline_shift_count: 0,
            visible: 1,
            letter_spacing: 0.0,
            word_spacing: 0.0,
            has_text_length: 0,
            text_length: 0.0,
            length_adjust: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXTextPath {
    pub id: *const c_char,
    pub start_offset: f64,
    pub segments: *const ScSvgXPathSegment,
    pub segment_count: u32,
}

impl Default for ScSvgXTextPath {
    fn default() -> Self {
        Self {
            id: ptr::null(),
            start_offset: 0.0,
            segments: ptr::null(),
            segment_count: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXTextChunk {
    pub has_x: u8,
    pub has_y: u8,
    pub x: f64,
    pub y: f64,
    pub anchor: u8,
    pub flow_kind: u8,
    pub text_path: ScSvgXTextPath,
    pub text: *const c_char,
    pub spans: *const ScSvgXTextSpan,
    pub span_count: u32,
}

impl Default for ScSvgXTextChunk {
    fn default() -> Self {
        Self {
            has_x: 0,
            has_y: 0,
            x: 0.0,
            y: 0.0,
            anchor: 0,
            flow_kind: 0,
            text_path: ScSvgXTextPath::default(),
            text: ptr::null(),
            spans: ptr::null(),
            span_count: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXClipPath {
    pub present: u8,
    pub id: *const c_char,
    pub transform: ScSvgXTransform,
    pub nested_clip_path: *const ScSvgXClipPath,
    pub root: *const ScSvgXGroup,
}

impl Default for ScSvgXClipPath {
    fn default() -> Self {
        Self {
            present: 0,
            id: ptr::null(),
            transform: ScSvgXTransform::default(),
            nested_clip_path: ptr::null(),
            root: ptr::null(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXMask {
    pub present: u8,
    pub id: *const c_char,
    pub kind: u8,
    pub rect: ScSvgXRect,
    pub nested_mask: *const ScSvgXMask,
    pub root: *const ScSvgXGroup,
}

impl Default for ScSvgXMask {
    fn default() -> Self {
        Self {
            present: 0,
            id: ptr::null(),
            kind: 0,
            rect: ScSvgXRect::default(),
            nested_mask: ptr::null(),
            root: ptr::null(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXGroup {
    pub transform: ScSvgXTransform,
    pub opacity: f64,
    pub blend_mode: u8,
    pub isolate: u8,
    pub should_isolate: u8,
    pub clip_path: ScSvgXClipPath,
    pub mask: ScSvgXMask,
    pub filters: *const ScSvgXFilter,
    pub filter_count: u32,
    pub bounding_box: ScSvgXRect,
    pub abs_bounding_box: ScSvgXRect,
    pub stroke_bounding_box: ScSvgXRect,
    pub abs_stroke_bounding_box: ScSvgXRect,
    pub layer_bounding_box: ScSvgXRect,
    pub abs_layer_bounding_box: ScSvgXRect,
    pub children: *const ScSvgXNode,
    pub child_count: u32,
}

impl Default for ScSvgXGroup {
    fn default() -> Self {
        Self {
            transform: ScSvgXTransform::default(),
            opacity: 1.0,
            blend_mode: 0,
            isolate: 0,
            should_isolate: 0,
            clip_path: ScSvgXClipPath::default(),
            mask: ScSvgXMask::default(),
            filters: ptr::null(),
            filter_count: 0,
            bounding_box: ScSvgXRect::default(),
            abs_bounding_box: ScSvgXRect::default(),
            stroke_bounding_box: ScSvgXRect::default(),
            abs_stroke_bounding_box: ScSvgXRect::default(),
            layer_bounding_box: ScSvgXRect::default(),
            abs_layer_bounding_box: ScSvgXRect::default(),
            children: ptr::null(),
            child_count: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXText {
    pub rendering_mode: u8,
    pub writing_mode: u8,
    pub dx: *const f64,
    pub dx_count: u32,
    pub dy: *const f64,
    pub dy_count: u32,
    pub rotate: *const f64,
    pub rotate_count: u32,
    pub chunks: *const ScSvgXTextChunk,
    pub chunk_count: u32,
    pub bounding_box: ScSvgXRect,
    pub abs_bounding_box: ScSvgXRect,
    pub stroke_bounding_box: ScSvgXRect,
    pub abs_stroke_bounding_box: ScSvgXRect,
    pub flattened: ScSvgXGroup,
}

impl Default for ScSvgXText {
    fn default() -> Self {
        Self {
            rendering_mode: 1,
            writing_mode: 0,
            dx: ptr::null(),
            dx_count: 0,
            dy: ptr::null(),
            dy_count: 0,
            rotate: ptr::null(),
            rotate_count: 0,
            chunks: ptr::null(),
            chunk_count: 0,
            bounding_box: ScSvgXRect::default(),
            abs_bounding_box: ScSvgXRect::default(),
            stroke_bounding_box: ScSvgXRect::default(),
            abs_stroke_bounding_box: ScSvgXRect::default(),
            flattened: ScSvgXGroup::default(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXNode {
    pub id: *const c_char,
    pub kind: u8,
    pub abs_transform: ScSvgXTransform,
    pub group: ScSvgXGroup,
    pub path: ScSvgXPath,
    pub image: ScSvgXImage,
    pub text: ScSvgXText,
}

impl Default for ScSvgXNode {
    fn default() -> Self {
        Self {
            id: ptr::null(),
            kind: 0,
            abs_transform: ScSvgXTransform::default(),
            group: ScSvgXGroup::default(),
            path: ScSvgXPath::default(),
            image: ScSvgXImage::default(),
            text: ScSvgXText::default(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ScSvgXDocument {
    pub width: f64,
    pub height: f64,
    pub root: ScSvgXNode,
    pub _internal: *mut c_void,
}

#[derive(Default)]
struct SvgXArena {
    strings: Vec<CString>,
    str_ptrs: Vec<Box<[*const c_char]>>,
    nodes: Vec<Box<[ScSvgXNode]>>,
    groups: Vec<Box<ScSvgXGroup>>,
    clip_paths: Vec<Box<ScSvgXClipPath>>,
    masks: Vec<Box<ScSvgXMask>>,
    docs: Vec<Box<ScSvgXDocument>>,
    filters: Vec<Box<[ScSvgXFilter]>>,
    filter_primitives: Vec<Box<[ScSvgXFilterPrimitive]>>,
    filter_inputs: Vec<Box<[ScSvgXFilterInput]>>,
    segments: Vec<Box<[ScSvgXPathSegment]>>,
    stops: Vec<Box<[ScSvgXGradientStop]>>,
    doubles: Vec<Box<[f64]>>,
    bytes: Vec<Box<[u8]>>,
    font_vars: Vec<Box<[ScSvgXFontVariation]>>,
    baseline_shifts: Vec<Box<[ScSvgXBaselineShift]>>,
    text_spans: Vec<Box<[ScSvgXTextSpan]>>,
    text_chunks: Vec<Box<[ScSvgXTextChunk]>>,
}

impl SvgXArena {
    fn alloc_str(&mut self, s: &str) -> *const c_char {
        if s.is_empty() {
            return ptr::null();
        }
        let cleaned = s.replace('\0', "");
        if let Ok(cstr) = CString::new(cleaned) {
            let p = cstr.as_ptr();
            self.strings.push(cstr);
            p
        } else {
            ptr::null()
        }
    }

    fn alloc_slice<T: Copy>(storage: &mut Vec<Box<[T]>>, slice: Vec<T>) -> (*const T, u32) {
        if slice.is_empty() {
            return (ptr::null(), 0);
        }
        let boxed = slice.into_boxed_slice();
        let len = boxed.len().min(u32::MAX as usize) as u32;
        let ptr = boxed.as_ptr();
        storage.push(boxed);
        (ptr, len)
    }

    fn alloc_f32_slice(&mut self, slice: &[f32]) -> (*const f64, u32) {
        let v: Vec<f64> = slice.iter().map(|&x| x as f64).collect();
        Self::alloc_slice(&mut self.doubles, v)
    }

    fn alloc_group(&mut self, group: ScSvgXGroup) -> *const ScSvgXGroup {
        let boxed = Box::new(group);
        let ptr: *const ScSvgXGroup = &*boxed;
        self.groups.push(boxed);
        ptr
    }

    fn alloc_clip_path(&mut self, cp: ScSvgXClipPath) -> *const ScSvgXClipPath {
        let boxed = Box::new(cp);
        let ptr: *const ScSvgXClipPath = &*boxed;
        self.clip_paths.push(boxed);
        ptr
    }

    fn alloc_mask(&mut self, m: ScSvgXMask) -> *const ScSvgXMask {
        let boxed = Box::new(m);
        let ptr: *const ScSvgXMask = &*boxed;
        self.masks.push(boxed);
        ptr
    }

    fn alloc_doc(&mut self, doc: ScSvgXDocument) -> *const ScSvgXDocument {
        let boxed = Box::new(doc);
        let ptr: *const ScSvgXDocument = &*boxed;
        self.docs.push(boxed);
        ptr
    }
}

fn convert_transform(t: usvg::Transform) -> ScSvgXTransform {
    ScSvgXTransform {
        sx: t.sx as f64,
        ky: t.ky as f64,
        kx: t.kx as f64,
        sy: t.sy as f64,
        tx: t.tx as f64,
        ty: t.ty as f64,
    }
}

fn convert_rect(r: usvg::Rect) -> ScSvgXRect {
    ScSvgXRect {
        min_x: r.left() as f64,
        min_y: r.top() as f64,
        max_x: r.right() as f64,
        max_y: r.bottom() as f64,
    }
}

fn convert_opt_rect(r: Option<usvg::Rect>) -> ScSvgXRect {
    r.map(convert_rect).unwrap_or_default()
}

fn convert_color(c: usvg::Color, opacity: f32) -> ScSvgXColor {
    let a = (opacity.clamp(0.0, 1.0) * 255.0).round() as u8;
    ScSvgXColor {
        r: c.red,
        g: c.green,
        b: c.blue,
        a,
    }
}

fn convert_spread(s: usvg::SpreadMethod) -> u8 {
    match s {
        usvg::SpreadMethod::Pad => 0,
        usvg::SpreadMethod::Reflect => 1,
        usvg::SpreadMethod::Repeat => 2,
    }
}

fn convert_blend_mode(b: usvg::BlendMode) -> u8 {
    match b {
        usvg::BlendMode::Normal => 0,
        usvg::BlendMode::Multiply => 1,
        usvg::BlendMode::Screen => 2,
        usvg::BlendMode::Overlay => 3,
        usvg::BlendMode::Darken => 4,
        usvg::BlendMode::Lighten => 5,
        usvg::BlendMode::ColorDodge => 6,
        usvg::BlendMode::ColorBurn => 7,
        usvg::BlendMode::HardLight => 8,
        usvg::BlendMode::SoftLight => 9,
        usvg::BlendMode::Difference => 10,
        usvg::BlendMode::Exclusion => 11,
        usvg::BlendMode::Hue => 12,
        usvg::BlendMode::Saturation => 13,
        usvg::BlendMode::Color => 14,
        usvg::BlendMode::Luminosity => 15,
        usvg::BlendMode::PlusLighter => 16,
    }
}

fn convert_stops(arena: &mut SvgXArena, stops: &[usvg::Stop]) -> (*const ScSvgXGradientStop, u32) {
    let converted: Vec<ScSvgXGradientStop> = stops
        .iter()
        .map(|s| ScSvgXGradientStop {
            offset: s.offset().get() as f64,
            color: convert_color(s.color(), s.opacity().get()),
        })
        .collect();
    SvgXArena::alloc_slice(&mut arena.stops, converted)
}

fn convert_paint(arena: &mut SvgXArena, paint: &usvg::Paint, opacity: f64) -> ScSvgXPaint {
    match paint {
        usvg::Paint::Color(c) => ScSvgXPaint {
            kind: 1,
            color: convert_color(*c, opacity as f32),
            opacity,
            ..Default::default()
        },
        usvg::Paint::LinearGradient(lg) => {
            let (stops, stop_count) = convert_stops(arena, lg.stops());
            ScSvgXPaint {
                kind: 2,
                opacity,
                id: arena.alloc_str(lg.id()),
                x1: lg.x1() as f64,
                y1: lg.y1() as f64,
                x2: lg.x2() as f64,
                y2: lg.y2() as f64,
                spread: convert_spread(lg.spread_method()),
                transform: convert_transform(lg.transform()),
                stops,
                stop_count,
                ..Default::default()
            }
        }
        usvg::Paint::RadialGradient(rg) => {
            let (stops, stop_count) = convert_stops(arena, rg.stops());
            ScSvgXPaint {
                kind: 3,
                opacity,
                id: arena.alloc_str(rg.id()),
                cx: rg.cx() as f64,
                cy: rg.cy() as f64,
                r: rg.r().get() as f64,
                fx: rg.fx() as f64,
                fy: rg.fy() as f64,
                fr: rg.fr().get() as f64,
                spread: convert_spread(rg.spread_method()),
                transform: convert_transform(rg.transform()),
                stops,
                stop_count,
                ..Default::default()
            }
        }
        usvg::Paint::Pattern(pat) => {
            let pat_group = convert_group(arena, pat.root());
            let pattern_root = arena.alloc_group(pat_group);
            ScSvgXPaint {
                kind: 4,
                opacity,
                id: arena.alloc_str(pat.id()),
                pattern_rect: convert_rect(pat.rect().to_rect()),
                pattern_root,
                transform: convert_transform(pat.transform()),
                ..Default::default()
            }
        }
    }
}

fn convert_fill(arena: &mut SvgXArena, fill: Option<&usvg::Fill>) -> ScSvgXFill {
    if let Some(f) = fill {
        let opacity = f.opacity().get() as f64;
        ScSvgXFill {
            present: 1,
            paint: convert_paint(arena, f.paint(), 1.0),
            opacity,
            rule: match f.rule() {
                usvg::FillRule::NonZero => 0,
                usvg::FillRule::EvenOdd => 1,
            },
        }
    } else {
        ScSvgXFill::default()
    }
}

fn convert_stroke(arena: &mut SvgXArena, stroke: Option<&usvg::Stroke>) -> ScSvgXStroke {
    if let Some(s) = stroke {
        let opacity = s.opacity().get() as f64;
        let (dasharray, dasharray_count) = if let Some(da) = s.dasharray() {
            arena.alloc_f32_slice(da)
        } else {
            (ptr::null(), 0)
        };
        ScSvgXStroke {
            present: 1,
            paint: convert_paint(arena, s.paint(), 1.0),
            width: s.width().get() as f64,
            miter_limit: s.miterlimit().get() as f64,
            line_cap: match s.linecap() {
                usvg::LineCap::Butt => 0,
                usvg::LineCap::Round => 1,
                usvg::LineCap::Square => 2,
            },
            line_join: match s.linejoin() {
                usvg::LineJoin::Miter => 0,
                usvg::LineJoin::MiterClip => 1,
                usvg::LineJoin::Round => 2,
                usvg::LineJoin::Bevel => 3,
            },
            opacity,
            dash_offset: s.dashoffset() as f64,
            dasharray,
            dasharray_count,
        }
    } else {
        ScSvgXStroke::default()
    }
}

fn convert_segments(arena: &mut SvgXArena, path: &usvg::tiny_skia_path::Path) -> (*const ScSvgXPathSegment, u32) {
    let segs: Vec<ScSvgXPathSegment> = path
        .segments()
        .map(|seg| match seg {
            usvg::tiny_skia_path::PathSegment::MoveTo(p) => ScSvgXPathSegment {
                verb: 0,
                x0: p.x as f64,
                y0: p.y as f64,
                ..Default::default()
            },
            usvg::tiny_skia_path::PathSegment::LineTo(p) => ScSvgXPathSegment {
                verb: 1,
                x0: p.x as f64,
                y0: p.y as f64,
                ..Default::default()
            },
            usvg::tiny_skia_path::PathSegment::QuadTo(p0, p1) => ScSvgXPathSegment {
                verb: 2,
                x0: p0.x as f64,
                y0: p0.y as f64,
                x1: p1.x as f64,
                y1: p1.y as f64,
                ..Default::default()
            },
            usvg::tiny_skia_path::PathSegment::CubicTo(p0, p1, p2) => ScSvgXPathSegment {
                verb: 3,
                x0: p0.x as f64,
                y0: p0.y as f64,
                x1: p1.x as f64,
                y1: p1.y as f64,
                x2: p2.x as f64,
                y2: p2.y as f64,
            },
            usvg::tiny_skia_path::PathSegment::Close => ScSvgXPathSegment {
                verb: 4,
                ..Default::default()
            },
        })
        .collect();
    SvgXArena::alloc_slice(&mut arena.segments, segs)
}

fn convert_path(arena: &mut SvgXArena, path: &usvg::Path) -> ScSvgXPath {
    let (segments, segment_count) = convert_segments(arena, path.data());
    ScSvgXPath {
        segments,
        segment_count,
        fill: convert_fill(arena, path.fill()),
        stroke: convert_stroke(arena, path.stroke()),
        visible: u8::from(path.is_visible()),
        paint_order: match path.paint_order() {
            usvg::PaintOrder::FillAndStroke => 0,
            usvg::PaintOrder::StrokeAndFill => 1,
        },
        rendering_mode: match path.rendering_mode() {
            usvg::ShapeRendering::OptimizeSpeed => 0,
            usvg::ShapeRendering::CrispEdges => 1,
            usvg::ShapeRendering::GeometricPrecision => 2,
        },
        bounding_box: convert_opt_rect(path.bounding_box()),
        abs_bounding_box: convert_opt_rect(path.abs_bounding_box()),
        stroke_bounding_box: convert_opt_rect(path.stroke_bounding_box()),
        abs_stroke_bounding_box: convert_opt_rect(path.abs_stroke_bounding_box()),
    }
}

fn convert_tree_to_doc(arena: &mut SvgXArena, tree: &usvg::Tree) -> ScSvgXDocument {
    let root_group = convert_group(arena, tree.root());
    let root_node = ScSvgXNode {
        id: arena.alloc_str(tree.root().id()),
        kind: 0,
        abs_transform: convert_transform(tree.root().abs_transform()),
        group: root_group,
        ..Default::default()
    };
    ScSvgXDocument {
        width: tree.size().width() as f64,
        height: tree.size().height() as f64,
        root: root_node,
        _internal: ptr::null_mut(),
    }
}

fn convert_image(arena: &mut SvgXArena, img: &usvg::Image) -> ScSvgXImage {
    let mut sub_svg = ptr::null();
    let (kind, raw_bytes): (u8, Vec<u8>) = match img.kind() {
        usvg::ImageKind::PNG(data) => (0, data.as_ref().clone()),
        usvg::ImageKind::JPEG(data) => (1, data.as_ref().clone()),
        usvg::ImageKind::GIF(data) => (2, data.as_ref().clone()),
        usvg::ImageKind::WEBP(data) => (3, data.as_ref().clone()),
        usvg::ImageKind::SVG(tree) => {
            let doc = convert_tree_to_doc(arena, tree);
            sub_svg = arena.alloc_doc(doc);
            (4, Vec::new())
        }
    };
    let (bytes, byte_count) = SvgXArena::alloc_slice(&mut arena.bytes, raw_bytes);
    ScSvgXImage {
        kind,
        rendering_mode: match img.rendering_mode() {
            usvg::ImageRendering::OptimizeQuality => 0,
            usvg::ImageRendering::OptimizeSpeed => 1,
            usvg::ImageRendering::Smooth => 0,
            usvg::ImageRendering::HighQuality => 0,
            usvg::ImageRendering::CrispEdges => 1,
            usvg::ImageRendering::Pixelated => 2,
        },
        visible: u8::from(img.is_visible()),
        width: img.size().width() as f64,
        height: img.size().height() as f64,
        bytes,
        byte_count,
        sub_svg,
        bounding_box: convert_rect(img.bounding_box()),
        abs_bounding_box: convert_rect(img.abs_bounding_box()),
    }
}

fn convert_filter_input(arena: &mut SvgXArena, input: &usvg::filter::Input) -> ScSvgXFilterInput {
    match input {
        usvg::filter::Input::SourceGraphic => ScSvgXFilterInput {
            kind: 0,
            reference: ptr::null(),
        },
        usvg::filter::Input::SourceAlpha => ScSvgXFilterInput {
            kind: 1,
            reference: ptr::null(),
        },
        usvg::filter::Input::Reference(s) => ScSvgXFilterInput {
            kind: 2,
            reference: arena.alloc_str(s),
        },
    }
}

fn convert_transfer_fn(arena: &mut SvgXArena, tf: &usvg::filter::TransferFunction) -> ScSvgXTransferFunction {
    match tf {
        usvg::filter::TransferFunction::Identity => ScSvgXTransferFunction {
            kind: 0,
            ..Default::default()
        },
        usvg::filter::TransferFunction::Table(vals) => {
            let (values, value_count) = arena.alloc_f32_slice(vals);
            ScSvgXTransferFunction {
                kind: 1,
                values,
                value_count,
                ..Default::default()
            }
        }
        usvg::filter::TransferFunction::Discrete(vals) => {
            let (values, value_count) = arena.alloc_f32_slice(vals);
            ScSvgXTransferFunction {
                kind: 2,
                values,
                value_count,
                ..Default::default()
            }
        }
        usvg::filter::TransferFunction::Linear { slope, intercept } => ScSvgXTransferFunction {
            kind: 3,
            slope: *slope as f64,
            intercept: *intercept as f64,
            ..Default::default()
        },
        usvg::filter::TransferFunction::Gamma {
            amplitude,
            exponent,
            offset,
        } => ScSvgXTransferFunction {
            kind: 4,
            amplitude: *amplitude as f64,
            exponent: *exponent as f64,
            offset: *offset as f64,
            ..Default::default()
        },
    }
}

fn convert_channel(ch: usvg::filter::ColorChannel) -> u8 {
    match ch {
        usvg::filter::ColorChannel::R => 0,
        usvg::filter::ColorChannel::G => 1,
        usvg::filter::ColorChannel::B => 2,
        usvg::filter::ColorChannel::A => 3,
    }
}

fn convert_light_source(ls: usvg::filter::LightSource) -> ScSvgXLightSource {
    match ls {
        usvg::filter::LightSource::DistantLight(d) => ScSvgXLightSource {
            kind: 0,
            azimuth: d.azimuth as f64,
            elevation: d.elevation as f64,
            ..Default::default()
        },
        usvg::filter::LightSource::PointLight(p) => ScSvgXLightSource {
            kind: 1,
            x: p.x as f64,
            y: p.y as f64,
            z: p.z as f64,
            ..Default::default()
        },
        usvg::filter::LightSource::SpotLight(s) => ScSvgXLightSource {
            kind: 2,
            x: s.x as f64,
            y: s.y as f64,
            z: s.z as f64,
            points_at_x: s.points_at_x as f64,
            points_at_y: s.points_at_y as f64,
            points_at_z: s.points_at_z as f64,
            specular_exponent: s.specular_exponent.get() as f64,
            has_limiting_cone_angle: u8::from(s.limiting_cone_angle.is_some()),
            limiting_cone_angle: s.limiting_cone_angle.unwrap_or(0.0) as f64,
            ..Default::default()
        },
    }
}

fn convert_filter_primitive(arena: &mut SvgXArena, prim: &usvg::filter::Primitive) -> ScSvgXFilterPrimitive {
    let mut out = ScSvgXFilterPrimitive {
        rect: convert_rect(prim.rect().to_rect()),
        color_interpolation: match prim.color_interpolation() {
            usvg::filter::ColorInterpolation::SRGB => 0,
            usvg::filter::ColorInterpolation::LinearRGB => 1,
        },
        result: arena.alloc_str(prim.result()),
        ..Default::default()
    };

    match prim.kind() {
        usvg::filter::Kind::Blend(b) => {
            out.kind = 0;
            out.input1 = convert_filter_input(arena, b.input1());
            out.input2 = convert_filter_input(arena, b.input2());
            out.mode_or_op = convert_blend_mode(b.mode());
        }
        usvg::filter::Kind::ColorMatrix(cm) => {
            out.kind = 1;
            out.input1 = convert_filter_input(arena, cm.input());
            match cm.kind() {
                usvg::filter::ColorMatrixKind::Matrix(vals) => {
                    out.mode_or_op = 0;
                    let (p, n) = arena.alloc_f32_slice(vals);
                    out.matrix_values = p;
                    out.matrix_value_count = n;
                }
                usvg::filter::ColorMatrixKind::Saturate(v) => {
                    out.mode_or_op = 1;
                    out.f0 = v.get() as f64;
                }
                usvg::filter::ColorMatrixKind::HueRotate(v) => {
                    out.mode_or_op = 2;
                    out.f0 = *v as f64;
                }
                usvg::filter::ColorMatrixKind::LuminanceToAlpha => {
                    out.mode_or_op = 3;
                }
            }
        }
        usvg::filter::Kind::ComponentTransfer(ct) => {
            out.kind = 2;
            out.input1 = convert_filter_input(arena, ct.input());
            out.func_r = convert_transfer_fn(arena, ct.func_r());
            out.func_g = convert_transfer_fn(arena, ct.func_g());
            out.func_b = convert_transfer_fn(arena, ct.func_b());
            out.func_a = convert_transfer_fn(arena, ct.func_a());
        }
        usvg::filter::Kind::Composite(c) => {
            out.kind = 3;
            out.input1 = convert_filter_input(arena, c.input1());
            out.input2 = convert_filter_input(arena, c.input2());
            match c.operator() {
                usvg::filter::CompositeOperator::Over => out.mode_or_op = 0,
                usvg::filter::CompositeOperator::In => out.mode_or_op = 1,
                usvg::filter::CompositeOperator::Out => out.mode_or_op = 2,
                usvg::filter::CompositeOperator::Atop => out.mode_or_op = 3,
                usvg::filter::CompositeOperator::Xor => out.mode_or_op = 4,
                usvg::filter::CompositeOperator::Lighter => out.mode_or_op = 5,
                usvg::filter::CompositeOperator::Arithmetic { k1, k2, k3, k4 } => {
                    out.mode_or_op = 6;
                    out.f0 = k1 as f64;
                    out.f1 = k2 as f64;
                    out.f2 = k3 as f64;
                    out.f3 = k4 as f64;
                }
            }
        }
        usvg::filter::Kind::ConvolveMatrix(cm) => {
            out.kind = 4;
            out.input1 = convert_filter_input(arena, cm.input());
            let m = cm.matrix();
            out.u0 = m.rows();
            out.u1 = m.columns();
            out.i0 = m.target_x() as i32;
            out.i1 = m.target_y() as i32;
            let (p, n) = arena.alloc_f32_slice(m.data());
            out.matrix_values = p;
            out.matrix_value_count = n;
            out.f0 = cm.divisor().get() as f64;
            out.f1 = cm.bias() as f64;
            out.edge_mode = match cm.edge_mode() {
                usvg::filter::EdgeMode::None => 0,
                usvg::filter::EdgeMode::Duplicate => 1,
                usvg::filter::EdgeMode::Wrap => 2,
            };
            out.flag0 = u8::from(cm.preserve_alpha());
        }
        usvg::filter::Kind::DisplacementMap(dm) => {
            out.kind = 5;
            out.input1 = convert_filter_input(arena, dm.input1());
            out.input2 = convert_filter_input(arena, dm.input2());
            out.f0 = dm.scale() as f64;
            out.x_channel = convert_channel(dm.x_channel_selector());
            out.y_channel = convert_channel(dm.y_channel_selector());
        }
        usvg::filter::Kind::DropShadow(ds) => {
            out.kind = 6;
            out.input1 = convert_filter_input(arena, ds.input());
            out.f0 = ds.std_dev_x().get() as f64;
            out.f1 = ds.std_dev_y().get() as f64;
            out.f2 = ds.dx() as f64;
            out.f3 = ds.dy() as f64;
            out.opacity = ds.opacity().get() as f64;
            out.color = convert_color(ds.color(), ds.opacity().get());
        }
        usvg::filter::Kind::Flood(fl) => {
            out.kind = 7;
            out.opacity = fl.opacity().get() as f64;
            out.color = convert_color(fl.color(), fl.opacity().get());
        }
        usvg::filter::Kind::GaussianBlur(gb) => {
            out.kind = 8;
            out.input1 = convert_filter_input(arena, gb.input());
            out.f0 = gb.std_dev_x().get() as f64;
            out.f1 = gb.std_dev_y().get() as f64;
        }
        usvg::filter::Kind::Image(im) => {
            out.kind = 9;
            let g = convert_group(arena, im.root());
            out.filter_image_root = arena.alloc_group(g);
        }
        usvg::filter::Kind::DiffuseLighting(dl) => {
            out.kind = 10;
            out.input1 = convert_filter_input(arena, dl.input());
            out.f0 = dl.surface_scale() as f64;
            out.f1 = dl.diffuse_constant() as f64;
            out.color = convert_color(dl.lighting_color(), 1.0);
            out.light_source = convert_light_source(dl.light_source());
        }
        usvg::filter::Kind::SpecularLighting(sl) => {
            out.kind = 11;
            out.input1 = convert_filter_input(arena, sl.input());
            out.f0 = sl.surface_scale() as f64;
            out.f1 = sl.specular_constant() as f64;
            out.f2 = sl.specular_exponent() as f64;
            out.color = convert_color(sl.lighting_color(), 1.0);
            out.light_source = convert_light_source(sl.light_source());
        }
        usvg::filter::Kind::Merge(m) => {
            out.kind = 12;
            let inputs: Vec<ScSvgXFilterInput> = m
                .inputs()
                .iter()
                .map(|i| convert_filter_input(arena, i))
                .collect();
            let (p, n) = SvgXArena::alloc_slice(&mut arena.filter_inputs, inputs);
            out.merge_inputs = p;
            out.merge_input_count = n;
        }
        usvg::filter::Kind::Morphology(mo) => {
            out.kind = 13;
            out.input1 = convert_filter_input(arena, mo.input());
            out.mode_or_op = match mo.operator() {
                usvg::filter::MorphologyOperator::Erode => 0,
                usvg::filter::MorphologyOperator::Dilate => 1,
            };
            out.f0 = mo.radius_x().get() as f64;
            out.f1 = mo.radius_y().get() as f64;
        }
        usvg::filter::Kind::Offset(of) => {
            out.kind = 14;
            out.input1 = convert_filter_input(arena, of.input());
            out.f0 = of.dx() as f64;
            out.f1 = of.dy() as f64;
        }
        usvg::filter::Kind::Tile(ti) => {
            out.kind = 15;
            out.input1 = convert_filter_input(arena, ti.input());
        }
        usvg::filter::Kind::Turbulence(tu) => {
            out.kind = 16;
            out.f0 = tu.base_frequency_x().get() as f64;
            out.f1 = tu.base_frequency_y().get() as f64;
            out.i0 = tu.num_octaves() as i32;
            out.i1 = tu.seed();
            out.flag0 = u8::from(tu.stitch_tiles());
            out.mode_or_op = match tu.kind() {
                usvg::filter::TurbulenceKind::FractalNoise => 0,
                usvg::filter::TurbulenceKind::Turbulence => 1,
            };
        }
    }
    out
}

fn convert_filters(arena: &mut SvgXArena, filters: &[std::sync::Arc<usvg::filter::Filter>]) -> (*const ScSvgXFilter, u32) {
    let converted: Vec<ScSvgXFilter> = filters
        .iter()
        .map(|f| {
            let prims: Vec<ScSvgXFilterPrimitive> = f
                .primitives()
                .iter()
                .map(|p| convert_filter_primitive(arena, p))
                .collect();
            let (primitives, primitive_count) = SvgXArena::alloc_slice(&mut arena.filter_primitives, prims);
            ScSvgXFilter {
                id: arena.alloc_str(f.id()),
                rect: convert_rect(f.rect().to_rect()),
                primitives,
                primitive_count,
            }
        })
        .collect();
    SvgXArena::alloc_slice(&mut arena.filters, converted)
}

fn convert_font(arena: &mut SvgXArena, font: &usvg::Font) -> ScSvgXFont {
    let fam_ptrs: Vec<*const c_char> = font
        .families()
        .iter()
        .map(|f| match f {
            usvg::FontFamily::Serif => arena.alloc_str("serif"),
            usvg::FontFamily::SansSerif => arena.alloc_str("sans-serif"),
            usvg::FontFamily::Cursive => arena.alloc_str("cursive"),
            usvg::FontFamily::Fantasy => arena.alloc_str("fantasy"),
            usvg::FontFamily::Monospace => arena.alloc_str("monospace"),
            usvg::FontFamily::Named(name) => arena.alloc_str(name),
        })
        .collect();
    let (families, family_count) = SvgXArena::alloc_slice(&mut arena.str_ptrs, fam_ptrs);

    let vars: Vec<ScSvgXFontVariation> = font
        .variations()
        .iter()
        .map(|v| ScSvgXFontVariation {
            tag: v.tag,
            value: v.value as f64,
        })
        .collect();
    let (variations, variation_count) = SvgXArena::alloc_slice(&mut arena.font_vars, vars);

    ScSvgXFont {
        families,
        family_count,
        style: match font.style() {
            usvg::FontStyle::Normal => 0,
            usvg::FontStyle::Italic => 1,
            usvg::FontStyle::Oblique => 2,
        },
        stretch: match font.stretch() {
            usvg::FontStretch::UltraCondensed => 0,
            usvg::FontStretch::ExtraCondensed => 1,
            usvg::FontStretch::Condensed => 2,
            usvg::FontStretch::SemiCondensed => 3,
            usvg::FontStretch::Normal => 4,
            usvg::FontStretch::SemiExpanded => 5,
            usvg::FontStretch::Expanded => 6,
            usvg::FontStretch::ExtraExpanded => 7,
            usvg::FontStretch::UltraExpanded => 8,
        },
        weight: font.weight(),
        variations,
        variation_count,
    }
}

fn convert_deco_style(
    arena: &mut SvgXArena,
    style: Option<&usvg::TextDecorationStyle>,
) -> ScSvgXTextDecorationStyle {
    if let Some(s) = style {
        ScSvgXTextDecorationStyle {
            present: 1,
            fill: convert_fill(arena, s.fill()),
            stroke: convert_stroke(arena, s.stroke()),
        }
    } else {
        ScSvgXTextDecorationStyle::default()
    }
}

fn convert_text(arena: &mut SvgXArena, t: &usvg::Text) -> ScSvgXText {
    let (dx, dx_count) = arena.alloc_f32_slice(t.dx());
    let (dy, dy_count) = arena.alloc_f32_slice(t.dy());
    let (rotate, rotate_count) = arena.alloc_f32_slice(t.rotate());

    let chunks_vec: Vec<ScSvgXTextChunk> = t
        .chunks()
        .iter()
        .map(|c| {
            let (flow_kind, text_path) = match c.text_flow() {
                usvg::TextFlow::Linear => (0, ScSvgXTextPath::default()),
                usvg::TextFlow::Path(tp) => {
                    let (segments, segment_count) = convert_segments(arena, tp.path());
                    (
                        1,
                        ScSvgXTextPath {
                            id: arena.alloc_str(tp.id()),
                            start_offset: tp.start_offset() as f64,
                            segments,
                            segment_count,
                        },
                    )
                }
            };

            let spans_vec: Vec<ScSvgXTextSpan> = c
                .spans()
                .iter()
                .map(|sp| {
                    let shifts_vec: Vec<ScSvgXBaselineShift> = sp
                        .baseline_shift()
                        .iter()
                        .map(|bs| match bs {
                            usvg::BaselineShift::Baseline => ScSvgXBaselineShift { kind: 0, value: 0.0 },
                            usvg::BaselineShift::Subscript => ScSvgXBaselineShift { kind: 1, value: 0.0 },
                            usvg::BaselineShift::Superscript => ScSvgXBaselineShift { kind: 2, value: 0.0 },
                            usvg::BaselineShift::Number(v) => ScSvgXBaselineShift {
                                kind: 3,
                                value: *v as f64,
                            },
                        })
                        .collect();
                    let (baseline_shifts, baseline_shift_count) =
                        SvgXArena::alloc_slice(&mut arena.baseline_shifts, shifts_vec);

                    ScSvgXTextSpan {
                        start: sp.start() as u32,
                        end: sp.end() as u32,
                        fill: convert_fill(arena, sp.fill()),
                        stroke: convert_stroke(arena, sp.stroke()),
                        paint_order: match sp.paint_order() {
                            usvg::PaintOrder::FillAndStroke => 0,
                            usvg::PaintOrder::StrokeAndFill => 1,
                        },
                        font: convert_font(arena, sp.font()),
                        font_size: sp.font_size().get() as f64,
                        small_caps: u8::from(sp.small_caps()),
                        apply_kerning: u8::from(sp.apply_kerning()),
                        optical_sizing: match sp.font_optical_sizing() {
                            usvg::FontOpticalSizing::Auto => 0,
                            usvg::FontOpticalSizing::None => 1,
                        },
                        decoration: ScSvgXTextDecoration {
                            underline: convert_deco_style(arena, sp.decoration().underline()),
                            overline: convert_deco_style(arena, sp.decoration().overline()),
                            line_through: convert_deco_style(arena, sp.decoration().line_through()),
                        },
                        dominant_baseline: sp.dominant_baseline() as u8,
                        alignment_baseline: sp.alignment_baseline() as u8,
                        baseline_shifts,
                        baseline_shift_count,
                        visible: u8::from(sp.is_visible()),
                        letter_spacing: sp.letter_spacing() as f64,
                        word_spacing: sp.word_spacing() as f64,
                        has_text_length: u8::from(sp.text_length().is_some()),
                        text_length: sp.text_length().unwrap_or(0.0) as f64,
                        length_adjust: match sp.length_adjust() {
                            usvg::LengthAdjust::Spacing => 0,
                            usvg::LengthAdjust::SpacingAndGlyphs => 1,
                        },
                    }
                })
                .collect();
            let (spans, span_count) = SvgXArena::alloc_slice(&mut arena.text_spans, spans_vec);

            ScSvgXTextChunk {
                has_x: u8::from(c.x().is_some()),
                has_y: u8::from(c.y().is_some()),
                x: c.x().unwrap_or(0.0) as f64,
                y: c.y().unwrap_or(0.0) as f64,
                anchor: match c.anchor() {
                    usvg::TextAnchor::Start => 0,
                    usvg::TextAnchor::Middle => 1,
                    usvg::TextAnchor::End => 2,
                },
                flow_kind,
                text_path,
                text: arena.alloc_str(c.text()),
                spans,
                span_count,
            }
        })
        .collect();
    let (chunks, chunk_count) = SvgXArena::alloc_slice(&mut arena.text_chunks, chunks_vec);

    ScSvgXText {
        rendering_mode: match t.rendering_mode() {
            usvg::TextRendering::OptimizeSpeed => 0,
            usvg::TextRendering::OptimizeLegibility => 1,
            usvg::TextRendering::GeometricPrecision => 2,
        },
        writing_mode: match t.writing_mode() {
            usvg::WritingMode::LeftToRight => 0,
            usvg::WritingMode::TopToBottom => 1,
        },
        dx,
        dx_count,
        dy,
        dy_count,
        rotate,
        rotate_count,
        chunks,
        chunk_count,
        bounding_box: convert_rect(t.bounding_box()),
        abs_bounding_box: convert_rect(t.abs_bounding_box()),
        stroke_bounding_box: convert_rect(t.stroke_bounding_box()),
        abs_stroke_bounding_box: convert_rect(t.abs_stroke_bounding_box()),
        flattened: convert_group(arena, t.flattened()),
    }
}

fn convert_clip_path(arena: &mut SvgXArena, cp: &usvg::ClipPath) -> ScSvgXClipPath {
    let nested_clip_path = if let Some(ncp) = cp.clip_path() {
        let converted = convert_clip_path(arena, ncp);
        arena.alloc_clip_path(converted)
    } else {
        ptr::null()
    };
    let cp_group = convert_group(arena, cp.root());
    let root = arena.alloc_group(cp_group);
    ScSvgXClipPath {
        present: 1,
        id: arena.alloc_str(cp.id()),
        transform: convert_transform(cp.transform()),
        nested_clip_path,
        root,
    }
}

fn convert_mask(arena: &mut SvgXArena, m: &usvg::Mask) -> ScSvgXMask {
    let nested_mask = if let Some(nm) = m.mask() {
        let converted = convert_mask(arena, nm);
        arena.alloc_mask(converted)
    } else {
        ptr::null()
    };
    let m_group = convert_group(arena, m.root());
    let root = arena.alloc_group(m_group);
    ScSvgXMask {
        present: 1,
        id: arena.alloc_str(m.id()),
        kind: match m.kind() {
            usvg::MaskType::Luminance => 0,
            usvg::MaskType::Alpha => 1,
        },
        rect: convert_rect(m.rect().to_rect()),
        nested_mask,
        root,
    }
}

fn convert_group(arena: &mut SvgXArena, group: &usvg::Group) -> ScSvgXGroup {
    let children_vec: Vec<ScSvgXNode> = group
        .children()
        .iter()
        .map(|child| convert_node(arena, child))
        .collect();
    let (children, child_count) = SvgXArena::alloc_slice(&mut arena.nodes, children_vec);

    let clip_path = if let Some(cp) = group.clip_path() {
        convert_clip_path(arena, cp)
    } else {
        ScSvgXClipPath::default()
    };

    let mask = if let Some(m) = group.mask() {
        convert_mask(arena, m)
    } else {
        ScSvgXMask::default()
    };

    let (filters, filter_count) = convert_filters(arena, group.filters());

    ScSvgXGroup {
        transform: convert_transform(group.transform()),
        opacity: group.opacity().get() as f64,
        blend_mode: convert_blend_mode(group.blend_mode()),
        isolate: u8::from(group.isolate()),
        should_isolate: u8::from(group.should_isolate()),
        clip_path,
        mask,
        filters,
        filter_count,
        bounding_box: convert_opt_rect(group.bounding_box()),
        abs_bounding_box: convert_opt_rect(group.abs_bounding_box()),
        stroke_bounding_box: convert_opt_rect(group.stroke_bounding_box()),
        abs_stroke_bounding_box: convert_opt_rect(group.abs_stroke_bounding_box()),
        layer_bounding_box: convert_opt_rect(group.layer_bounding_box().map(|r| r.to_rect())),
        abs_layer_bounding_box: convert_opt_rect(group.abs_layer_bounding_box().map(|r| r.to_rect())),
        children,
        child_count,
    }
}

fn convert_node(arena: &mut SvgXArena, node: &usvg::Node) -> ScSvgXNode {
    match node {
        usvg::Node::Group(g) => ScSvgXNode {
            id: arena.alloc_str(g.id()),
            kind: 0,
            abs_transform: convert_transform(g.abs_transform()),
            group: convert_group(arena, g),
            ..Default::default()
        },
        usvg::Node::Path(p) => ScSvgXNode {
            id: arena.alloc_str(p.id()),
            kind: 1,
            abs_transform: convert_transform(p.abs_transform()),
            path: convert_path(arena, p),
            ..Default::default()
        },
        usvg::Node::Image(img) => ScSvgXNode {
            id: arena.alloc_str(img.id()),
            kind: 2,
            abs_transform: convert_transform(img.abs_transform()),
            image: convert_image(arena, img),
            ..Default::default()
        },
        usvg::Node::Text(t) => ScSvgXNode {
            id: arena.alloc_str(t.id()),
            kind: 0,
            abs_transform: convert_transform(t.abs_transform()),
            group: convert_group(arena, t.flattened()),
            ..Default::default()
        },
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn stucanvas_backend_ffi_version() -> u32 {
    1
}

#[unsafe(no_mangle)]
pub extern "C" fn sc_usvg_version() -> u32 {
    2
}

/// Parses a UTF-8 SVG string into a nested `ScSvgXDocument` tree.
///
/// # Safety
/// `svg_utf8` must be valid for `len` bytes if `len > 0`, and `out_doc` must be non-null.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn sc_usvg_parse_str(
    svg_utf8: *const c_char,
    len: usize,
    out_doc: *mut ScSvgXDocument,
) -> i32 {
    if out_doc.is_null() || svg_utf8.is_null() {
        return 1;
    }
    let bytes = unsafe {
        if len == 0 {
            CStr::from_ptr(svg_utf8).to_bytes()
        } else {
            std::slice::from_raw_parts(svg_utf8 as *const u8, len)
        }
    };
    let Ok(svg_str) = std::str::from_utf8(bytes) else {
        return 2;
    };
    let mut opt = usvg::Options::default();
    static EMPTY_FONT_DB: OnceLock<Arc<usvg::fontdb::Database>> = OnceLock::new();
    static FONT_DB: OnceLock<Arc<usvg::fontdb::Database>> = OnceLock::new();
    let empty_db = EMPTY_FONT_DB.get_or_init(|| Arc::new(usvg::fontdb::Database::new()));
    opt.fontdb = Arc::clone(empty_db);
    let select_font = usvg::FontResolver::default_font_selector();
    opt.font_resolver.select_font = Box::new(move |font, db| {
        // Let parsed text trigger font loading, including text with an XML namespace prefix.
        if Arc::ptr_eq(db, empty_db) {
            *db = Arc::clone(FONT_DB.get_or_init(|| {
                let mut db = usvg::fontdb::Database::new();
                db.load_system_fonts();
                db.set_sans_serif_family("DejaVu Sans");
                db.set_serif_family("DejaVu Serif");
                db.set_monospace_family("DejaVu Sans Mono");
                Arc::new(db)
            }));
        }
        select_font(font, db)
    });
    let Ok(tree) = usvg::Tree::from_str(svg_str, &opt) else {
        return 3;
    };

    let mut arena = Box::new(SvgXArena::default());
    let mut doc = convert_tree_to_doc(&mut arena, &tree);
    doc._internal = Box::into_raw(arena) as *mut c_void;
    unsafe {
        *out_doc = doc;
    }
    0
}

/// Frees the Rust-owned arena inside `ScSvgXDocument`.
///
/// # Safety
/// `doc` must either be null or point to a `ScSvgXDocument` initialized by `sc_usvg_parse_str`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn sc_usvg_free_document(doc: *mut ScSvgXDocument) {
    if doc.is_null() {
        return;
    }
    unsafe {
        if !(*doc)._internal.is_null() {
            drop(Box::from_raw((*doc)._internal as *mut SvgXArena));
            (*doc)._internal = ptr::null_mut();
        }
    }
}

unsafe fn write_rust_string_out(
    s: String,
    out_ptr: *mut *mut c_char,
    out_len: *mut usize,
) {
    let bytes = s.into_bytes().into_boxed_slice();
    let len = bytes.len();
    let raw = Box::into_raw(bytes) as *mut c_char;
    unsafe {
        if !out_ptr.is_null() {
            *out_ptr = raw;
        }
        if !out_len.is_null() {
            *out_len = len;
        }
    }
}

/// Frees a buffer allocated by `sc_typst_compile_*`.
///
/// # Safety
/// `ptr` and `len` must match the values returned by `sc_typst_compile_*`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn sc_typst_free_string(ptr: *mut c_char, len: usize) {
    if ptr.is_null() {
        return;
    }
    unsafe {
        let slice = std::slice::from_raw_parts_mut(ptr as *mut u8, len);
        drop(Box::from_raw(slice as *mut [u8]));
    }
}

/// Compiles a Typst UTF-8 source string directly to an in-memory SVG string.
///
/// # Safety
/// Pointer arguments must be valid for their given lengths.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn sc_typst_compile_str_to_svg(
    typst_utf8: *const c_char,
    len: usize,
    root_dir: *const c_char,
    root_dir_len: usize,
    page_index: i32,
    out_svg_ptr: *mut *mut c_char,
    out_svg_len: *mut usize,
    out_err_ptr: *mut *mut c_char,
    out_err_len: *mut usize,
) -> i32 {
    if typst_utf8.is_null() || out_svg_ptr.is_null() || out_svg_len.is_null() {
        return 1;
    }
    let bytes = unsafe {
        if len == 0 {
            CStr::from_ptr(typst_utf8).to_bytes()
        } else {
            std::slice::from_raw_parts(typst_utf8 as *const u8, len)
        }
    };
    let Ok(src_str) = std::str::from_utf8(bytes) else {
        return 2;
    };
    let root_path = if !root_dir.is_null() && root_dir_len > 0 {
        let rbytes = unsafe { std::slice::from_raw_parts(root_dir as *const u8, root_dir_len) };
        std::str::from_utf8(rbytes).ok().map(Path::new)
    } else {
        None
    };

    let world = typst_world::StuCanvasTypstWorld::from_source(src_str.to_owned(), root_path);
    match typst_world::compile_world_to_svg(&world, page_index) {
        Ok(svg) => {
            unsafe { write_rust_string_out(svg, out_svg_ptr, out_svg_len); }
            0
        }
        Err(err) => {
            if !out_err_ptr.is_null() && !out_err_len.is_null() {
                unsafe { write_rust_string_out(err, out_err_ptr, out_err_len); }
            }
            3
        }
    }
}

/// Compiles a Typst `.typ` file directly to an in-memory SVG string.
///
/// # Safety
/// Pointer arguments must be valid for their given lengths.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn sc_typst_compile_file_to_svg(
    file_path: *const c_char,
    file_path_len: usize,
    page_index: i32,
    out_svg_ptr: *mut *mut c_char,
    out_svg_len: *mut usize,
    out_err_ptr: *mut *mut c_char,
    out_err_len: *mut usize,
) -> i32 {
    if file_path.is_null() || out_svg_ptr.is_null() || out_svg_len.is_null() {
        return 1;
    }
    let bytes = unsafe {
        if file_path_len == 0 {
            CStr::from_ptr(file_path).to_bytes()
        } else {
            std::slice::from_raw_parts(file_path as *const u8, file_path_len)
        }
    };
    let Ok(path_str) = std::str::from_utf8(bytes) else {
        return 2;
    };
    let world = match typst_world::StuCanvasTypstWorld::from_file(Path::new(path_str)) {
        Ok(w) => w,
        Err(err) => {
            if !out_err_ptr.is_null() && !out_err_len.is_null() {
                unsafe { write_rust_string_out(err, out_err_ptr, out_err_len); }
            }
            return 3;
        }
    };
    match typst_world::compile_world_to_svg(&world, page_index) {
        Ok(svg) => {
            unsafe { write_rust_string_out(svg, out_svg_ptr, out_svg_len); }
            0
        }
        Err(err) => {
            if !out_err_ptr.is_null() && !out_err_len.is_null() {
                unsafe { write_rust_string_out(err, out_err_ptr, out_err_len); }
            }
            4
        }
    }
}
