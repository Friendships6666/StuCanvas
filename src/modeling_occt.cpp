#include "modeling_occt.h"
#include "modeling_kernels.h"

#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <set>
#include <BRepCheck_Analyzer.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <TopoDS_Compound.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom2dAPI_PointsToBSpline.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_Array1OfPnt2d.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array2OfReal.hxx>
#include <sstream>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <map>
#include <mutex>
#include <new>
#include <vector>

namespace {

std::mutex g_shape_mutex;
std::vector<TopoDS_Shape> g_shapes(1);
std::vector<std::uint32_t> g_free_ids;

int store_shape(const TopoDS_Shape& shape, std::uint32_t* out_shape) {
    if (!out_shape || shape.IsNull()) return 1;
    std::lock_guard lock(g_shape_mutex);
    if (!g_free_ids.empty()) {
        const std::uint32_t id = g_free_ids.back();
        g_free_ids.pop_back();
        g_shapes[id] = shape;
        *out_shape = id;
        return 0;
    }
    if (g_shapes.size() > UINT32_MAX) return 2;
    g_shapes.push_back(shape);
    *out_shape = static_cast<std::uint32_t>(g_shapes.size() - 1);
    return 0;
}

// MakeSolid accepts open shells. Check closure separately and normalize
// orientation before publishing a solid to subsequent Boolean operations.
int store_sewn_shape(const TopoDS_Shape& shape, bool requireSolid, std::uint32_t* out) {
    if (shape.IsNull()) return 3;
    if (shape.ShapeType()!=TopAbs_SHELL || !BRep_Tool::IsClosed(shape))
        return requireSolid ? 3 : store_shape(shape,out);
    BRepBuilderAPI_MakeSolid builder(TopoDS::Shell(shape));
    if (!builder.IsDone()) return 3;
    auto solid=builder.Solid();
    if (!BRepLib::OrientClosedSolid(solid) || !BRepCheck_Analyzer(solid).IsValid()) return 3;
    return store_shape(solid,out);
}

bool load_shape(std::uint32_t id, TopoDS_Shape& shape) {
    std::lock_guard lock(g_shape_mutex);
    if (id == 0 || id >= g_shapes.size() || g_shapes[id].IsNull()) return false;
    shape = g_shapes[id];
    return true;
}

bool valid_finite(double value) { return std::isfinite(value); }
bool valid_positive(double value) { return std::isfinite(value) && value > 0.0; }
bool valid_non_negative(double value) { return std::isfinite(value) && value >= 0.0; }
bool valid_point(double x, double y, double z) {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

TopoDS_Wire circle_wire(const gp_Pnt& center, const gp_Dir& normal, double radius) {
    const gp_Circ circle(gp_Ax2(center, normal), radius);
    const TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(circle).Edge();
    return BRepBuilderAPI_MakeWire(edge).Wire();
}

int export_mesh(const std::vector<double>& positions,
                const std::vector<std::uint32_t>& indices,
                ScOcctMeshBuffer* out_mesh) {
    if (!out_mesh || positions.size() % 3 != 0 || indices.size() % 3 != 0) return 1;
    ScOcctMeshBuffer result{};
    result.vertex_count = positions.size() / 3;
    result.triangle_count = indices.size() / 3;
    if (!positions.empty()) {
        result.positions_xyz = new (std::nothrow) double[positions.size()];
        if (!result.positions_xyz) return 2;
        std::copy(positions.begin(), positions.end(), result.positions_xyz);
    }
    if (!indices.empty()) {
        result.triangle_indices = new (std::nothrow) std::uint32_t[indices.size()];
        if (!result.triangle_indices) {
            delete[] result.positions_xyz;
            return 2;
        }
        std::copy(indices.begin(), indices.end(), result.triangle_indices);
    }
    *out_mesh = result;
    return 0;
}

} // namespace

extern "C" int sc_occt_shape_box(double min_x, double min_y, double min_z,
                                  double max_x, double max_y, double max_z,
                                  std::uint32_t* out_shape) {
    if (!valid_point(min_x, min_y, min_z) || !valid_point(max_x, max_y, max_z) ||
        !(min_x < max_x && min_y < max_y && min_z < max_z)) {
        return 1;
    }
    try {
        const auto shape = BRepPrimAPI_MakeBox(gp_Pnt(min_x, min_y, min_z),
                                                gp_Pnt(max_x, max_y, max_z)).Shape();
        return store_shape(shape, out_shape);
    } catch (...) { return 2; }
}

extern "C" int sc_occt_shape_sphere(double x, double y, double z, double radius,
                                     std::uint32_t* out_shape) {
    if (!valid_point(x, y, z) || !valid_positive(radius)) return 1;
    try { return store_shape(BRepPrimAPI_MakeSphere(gp_Pnt(x, y, z), radius).Shape(), out_shape); }
    catch (...) { return 2; }
}

extern "C" int sc_occt_shape_cylinder(double x, double y, double z, double radius,
                                       double height, std::uint32_t* out_shape) {
    if (!valid_point(x, y, z) || !valid_positive(radius) || !valid_positive(height)) return 1;
    try {
        const gp_Ax2 axis(gp_Pnt(x, y, z), gp_Dir(0, 0, 1));
        return store_shape(BRepPrimAPI_MakeCylinder(axis, radius, height).Shape(), out_shape);
    } catch (...) { return 2; }
}

extern "C" int sc_occt_shape_cone(double x, double y, double z, double radius_a,
                                   double radius_b, double height, std::uint32_t* out_shape) {
    if (!valid_point(x, y, z) || !valid_non_negative(radius_a) ||
        !valid_non_negative(radius_b) || !(radius_a > 0.0 || radius_b > 0.0) ||
        !valid_positive(height)) {
        return 1;
    }
    try {
        const gp_Ax2 axis(gp_Pnt(x, y, z), gp_Dir(0, 0, 1));
        if (std::abs(radius_a - radius_b) <= 1e-12) {
            return store_shape(BRepPrimAPI_MakeCylinder(axis, radius_a, height).Shape(), out_shape);
        }
        return store_shape(BRepPrimAPI_MakeCone(axis, radius_a, radius_b, height).Shape(), out_shape);
    } catch (...) { return 2; }
}

extern "C" int sc_occt_shape_torus(double x, double y, double z, double major_radius,
                                    double minor_radius, std::uint32_t* out_shape) {
    if (!valid_point(x, y, z) || !valid_positive(major_radius) ||
        !valid_positive(minor_radius) || !(major_radius > minor_radius)) {
        return 1;
    }
    try {
        const gp_Ax2 axis(gp_Pnt(x, y, z), gp_Dir(0, 0, 1));
        return store_shape(BRepPrimAPI_MakeTorus(axis, major_radius, minor_radius).Shape(), out_shape);
    } catch (...) { return 2; }
}

extern "C" int sc_occt_shape_wedge(double dx, double dy, double dz, double ltx,
                                    std::uint32_t* out_shape) {
    if (!valid_positive(dx) || !valid_positive(dy) || !valid_positive(dz) ||
        !valid_non_negative(ltx) || ltx >= dx) {
        return 1;
    }
    try {
        return store_shape(BRepPrimAPI_MakeWedge(dx, dy, dz, ltx).Shape(), out_shape);
    } catch (...) { return 2; }
}

extern "C" int sc_occt_extrude_circle(double x, double y, double radius, double height,
                                       std::uint32_t* out_shape) {
    if (!valid_finite(x) || !valid_finite(y) || !valid_positive(radius) || !valid_positive(height)) return 1;
    try {
        const auto wire = circle_wire(gp_Pnt(x, y, 0), gp_Dir(0, 0, 1), radius);
        const auto face = BRepBuilderAPI_MakeFace(wire).Face();
        return store_shape(BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, height)).Shape(), out_shape);
    } catch (...) { return 2; }
}

extern "C" int sc_occt_extrude_rectangle(double min_x, double min_y, double max_x,
                                          double max_y, double height,
                                          std::uint32_t* out_shape) {
    if (!valid_finite(min_x) || !valid_finite(min_y) ||
        !valid_finite(max_x) || !valid_finite(max_y) ||
        !(min_x < max_x && min_y < max_y) || !valid_positive(height)) {
        return 1;
    }
    try {
        BRepBuilderAPI_MakePolygon polygon;
        polygon.Add(gp_Pnt(min_x, min_y, 0));
        polygon.Add(gp_Pnt(max_x, min_y, 0));
        polygon.Add(gp_Pnt(max_x, max_y, 0));
        polygon.Add(gp_Pnt(min_x, max_y, 0));
        polygon.Close();
        const auto face = BRepBuilderAPI_MakeFace(polygon.Wire()).Face();
        return store_shape(BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, height)).Shape(), out_shape);
    } catch (...) { return 2; }
}

extern "C" int sc_occt_revolve_circle(double x, double y, double radius, double angle_radians,
                                        std::uint32_t* out_shape) {
    constexpr double kTwoPi = 6.28318530717958647692;
    if (!valid_finite(x) || !valid_finite(y) || !valid_positive(radius) ||
        !valid_positive(angle_radians) || angle_radians > kTwoPi + 1e-9 || !(x - radius > 0.0)) {
        return 1;
    }
    try {
        const auto wire = circle_wire(gp_Pnt(x, 0, y), gp_Dir(0, -1, 0), radius);
        const auto face = BRepBuilderAPI_MakeFace(wire).Face();
        const gp_Ax1 axis(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
        return store_shape(BRepPrimAPI_MakeRevol(face, axis, std::min(angle_radians, kTwoPi)).Shape(), out_shape);
    } catch (...) { return 2; }
}

extern "C" int sc_occt_revolve_polygon(const double* xy, std::uint64_t count,
                               double radians, std::uint32_t* out) {
    constexpr double kTwoPi = 6.28318530717958647692;
    if (!out || !xy || count < 3 || !valid_positive(radians) || radians > kTwoPi + 1e-9) return 1;
    try {
        BRepBuilderAPI_MakePolygon polygon;
        for (std::uint64_t i = 0; i < count; ++i) {
            if (!valid_finite(xy[2 * i]) || !valid_finite(xy[2 * i + 1])) return 1;
            polygon.Add(gp_Pnt(xy[2 * i], 0, xy[2 * i + 1]));
        }
        polygon.Close();
        if (!polygon.IsDone()) return 2;
        const auto face = BRepBuilderAPI_MakeFace(polygon.Wire(), Standard_True).Face();
        const gp_Ax1 axis(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
        return store_shape(BRepPrimAPI_MakeRevol(face, axis, std::min(radians, kTwoPi)).Shape(), out);
    } catch (...) { return 3; }
}

extern "C" int sc_occt_revolve_rectangle(double min_x, double min_y, double max_x,
                                           double max_y, double angle_radians,
                                           std::uint32_t* out_shape) {
    constexpr double kTwoPi = 6.28318530717958647692;
    if (!valid_finite(min_x) || !valid_finite(min_y) ||
        !valid_finite(max_x) || !valid_finite(max_y) ||
        !(min_x < max_x && min_y < max_y) || min_x < 0.0 ||
        !valid_positive(angle_radians) || angle_radians > kTwoPi + 1e-9) {
        return 1;
    }
    // Same R-Z profile and positive Z axis as revolvePolygon and Manifold.
    const double profile[]{min_x,min_y, max_x,min_y, max_x,max_y, min_x,max_y};
    return sc_occt_revolve_polygon(profile,4,angle_radians,out_shape);
}

extern "C" int sc_occt_loft_circles(double x0, double y0, double z0, double r0,
                                      double x1, double y1, double z1, double r1,
                                      std::uint32_t* out_shape) {
    if (!valid_point(x0, y0, z0) || !valid_positive(r0) ||
        !valid_point(x1, y1, z1) || !valid_positive(r1) ||
        std::abs(z1 - z0) <= 1e-12) {
        return 1;
    }
    try {
        BRepOffsetAPI_ThruSections loft(Standard_True, Standard_False);
        loft.AddWire(circle_wire(gp_Pnt(x0, y0, z0), gp_Dir(0, 0, 1), r0));
        loft.AddWire(circle_wire(gp_Pnt(x1, y1, z1), gp_Dir(0, 0, 1), r1));
        loft.Build();
        if (!loft.IsDone()) return 2;
        return store_shape(loft.Shape(), out_shape);
    } catch (...) { return 3; }
}

extern "C" int sc_occt_loft_rectangles(double min_x0, double min_y0, double max_x0, double max_y0, double z0,
                                         double min_x1, double min_y1, double max_x1, double max_y1, double z1,
                                         std::uint32_t* out_shape) {
    if (!valid_finite(min_x0) || !valid_finite(min_y0) || !valid_finite(max_x0) || !valid_finite(max_y0) ||
        !valid_finite(min_x1) || !valid_finite(min_y1) || !valid_finite(max_x1) || !valid_finite(max_y1) ||
        !valid_finite(z0) || !valid_finite(z1) ||
        !(min_x0 < max_x0 && min_y0 < max_y0) || !(min_x1 < max_x1 && min_y1 < max_y1) ||
        std::abs(z1 - z0) <= 1e-12) {
        return 1;
    }
    try {
        auto make_rect_wire = [](double min_x, double min_y, double max_x, double max_y, double z) {
            BRepBuilderAPI_MakePolygon poly;
            poly.Add(gp_Pnt(min_x, min_y, z));
            poly.Add(gp_Pnt(max_x, min_y, z));
            poly.Add(gp_Pnt(max_x, max_y, z));
            poly.Add(gp_Pnt(min_x, max_y, z));
            poly.Close();
            return poly.Wire();
        };
        BRepOffsetAPI_ThruSections loft(Standard_True, Standard_False);
        loft.AddWire(make_rect_wire(min_x0, min_y0, max_x0, max_y0, z0));
        loft.AddWire(make_rect_wire(min_x1, min_y1, max_x1, max_y1, z1));
        loft.Build();
        if (!loft.IsDone()) return 2;
        return store_shape(loft.Shape(), out_shape);
    } catch (...) { return 3; }
}

extern "C" int sc_occt_sweep_circle(double x0, double y0, double z0, double x1, double y1,
                                     double z1, double radius, std::uint32_t* out_shape) {
    if (!valid_point(x0, y0, z0) || !valid_point(x1, y1, z1) || !valid_positive(radius)) return 1;
    try {
        const gp_Vec delta(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1));
        if (delta.Magnitude() <= 1e-12) return 1;
        const gp_Dir direction(delta);
        const auto profile = circle_wire(gp_Pnt(x0, y0, z0), direction, radius);
        const auto face = BRepBuilderAPI_MakeFace(profile).Face();
        const auto spine = BRepBuilderAPI_MakeWire(
            BRepBuilderAPI_MakeEdge(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Edge()).Wire();
        BRepOffsetAPI_MakePipe pipe(spine, face);
        pipe.Build();
        if (!pipe.IsDone()) return 2;
        return store_shape(pipe.Shape(), out_shape);
    } catch (...) { return 3; }
}

// The two-argument OCCT constructors build immediately. Configure the
// operation first to avoid a second build and mutation of shared operands.
static int boolean_result(const TopoDS_Shape& a, const TopoDS_Shape& b,
                          BOPAlgo_Operation operation, double tolerance, std::uint32_t* out) {
    TopTools_ListOfShape args,tools;
    args.Append(a);
    tools.Append(b);
    BRepAlgoAPI_BooleanOperation op;
    op.SetArguments(args);
    op.SetTools(tools);
    op.SetOperation(operation);
    op.SetNonDestructive(Standard_True);
    op.SetFuzzyValue(tolerance);
    op.Build();
    if (!op.IsDone() || op.HasErrors()) return 3;
    const auto& result=op.Shape();
    if (result.IsNull() || (result.ShapeType()==TopAbs_COMPOUND && !result.NbChildren())) {
        *out=0;
        return 0;
    }
    return store_shape(result,out);
}

extern "C" int sc_occt_boolean(std::uint32_t shape_a, std::uint32_t shape_b,
                                std::uint8_t operation, double fuzzy_tolerance,
                                std::uint32_t* out_shape) {
    if (!out_shape || operation > 2 || !valid_non_negative(fuzzy_tolerance)) return 1;
    try {
        TopoDS_Shape a, b;
        if (!load_shape(shape_a, a) || !load_shape(shape_b, b)) return 2;
        constexpr BOPAlgo_Operation ops[]{BOPAlgo_FUSE,BOPAlgo_CUT,BOPAlgo_COMMON};
        return boolean_result(a,b,ops[operation],fuzzy_tolerance,out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_fillet_all(std::uint32_t shape_id, double radius,
                                   std::uint32_t* out_shape) {
    if (!valid_positive(radius)) return 1;
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        BRepFilletAPI_MakeFillet op(shape);
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(shape,TopAbs_EDGE,edges);
        for (int i=1;i<=edges.Extent();++i) op.Add(radius,TopoDS::Edge(edges(i)));
        op.Build(); if (!op.IsDone()) return 3;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_fillet_selected(std::uint32_t shape_id, double radius,
                                        ScOcctEdgePredicate pred, void* user_data,
                                        std::uint32_t* out_shape) {
    if (!out_shape || !valid_positive(radius)) return 1;
    if (!pred) return sc_occt_fillet_all(shape_id, radius, out_shape);
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        TopTools_IndexedMapOfShape edgeMap;
        TopExp::MapShapes(shape, TopAbs_EDGE, edgeMap);
        BRepFilletAPI_MakeFillet op(shape);
        int count = 0;
        for (Standard_Integer i = 1; i <= edgeMap.Extent(); ++i) {
            const TopoDS_Edge& edge = TopoDS::Edge(edgeMap(i));
            BRepAdaptor_Curve curve(edge);
            const double u0 = curve.FirstParameter();
            const double u1 = curve.LastParameter();
            const gp_Pnt p0 = curve.Value(u0);
            const gp_Pnt pm = curve.Value(0.5 * (u0 + u1));
            const gp_Pnt p1 = curve.Value(u1);
            GProp_GProps props;
            BRepGProp::LinearProperties(edge, props);
            if (pred(static_cast<std::uint32_t>(i - 1),
                     p0.X(), p0.Y(), p0.Z(),
                     pm.X(), pm.Y(), pm.Z(),
                     p1.X(), p1.Y(), p1.Z(),
                     props.Mass(), user_data)) {
                op.Add(radius, edge);
                ++count;
            }
        }
        if (count == 0) return store_shape(shape, out_shape);
        op.Build(); if (!op.IsDone()) return 3;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_chamfer_all(std::uint32_t shape_id, double distance,
                                    std::uint32_t* out_shape) {
    if (!valid_positive(distance)) return 1;
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        BRepFilletAPI_MakeChamfer op(shape);
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(shape,TopAbs_EDGE,edges);
        for (int i=1;i<=edges.Extent();++i) op.Add(distance,TopoDS::Edge(edges(i)));
        op.Build(); if (!op.IsDone()) return 3;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_chamfer_selected(std::uint32_t shape_id, double distance,
                                         ScOcctEdgePredicate pred, void* user_data,
                                         std::uint32_t* out_shape) {
    if (!out_shape || !valid_positive(distance)) return 1;
    if (!pred) return sc_occt_chamfer_all(shape_id, distance, out_shape);
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        TopTools_IndexedMapOfShape edgeMap;
        TopExp::MapShapes(shape, TopAbs_EDGE, edgeMap);
        BRepFilletAPI_MakeChamfer op(shape);
        int count = 0;
        for (Standard_Integer i = 1; i <= edgeMap.Extent(); ++i) {
            const TopoDS_Edge& edge = TopoDS::Edge(edgeMap(i));
            BRepAdaptor_Curve curve(edge);
            const double u0 = curve.FirstParameter();
            const double u1 = curve.LastParameter();
            const gp_Pnt p0 = curve.Value(u0);
            const gp_Pnt pm = curve.Value(0.5 * (u0 + u1));
            const gp_Pnt p1 = curve.Value(u1);
            GProp_GProps props;
            BRepGProp::LinearProperties(edge, props);
            if (pred(static_cast<std::uint32_t>(i - 1),
                     p0.X(), p0.Y(), p0.Z(),
                     pm.X(), pm.Y(), pm.Z(),
                     p1.X(), p1.Y(), p1.Z(),
                     props.Mass(), user_data)) {
                op.Add(distance, edge);
                ++count;
            }
        }
        if (count == 0) return store_shape(shape, out_shape);
        op.Build(); if (!op.IsDone()) return 3;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_bevel_mesh_edges(std::uint32_t shape_id, const double* positions,
                             const std::uint32_t* edge_pairs, std::size_t edge_count,
                             double width, int segments, std::uint32_t* out_shape) {
    if (!out_shape || !valid_positive(width) || segments<1) return 1;
    *out_shape=0;
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id,shape)) return 2;
        // Remove diagonals of planar polygons, retaining edge endpoints for
        // matching the original mesh selection. Never bevel a triangulation seam.
        ShapeUpgrade_UnifySameDomain unify(shape,Standard_False,Standard_True);
        unify.Build();
        const auto& base=unify.Shape();
        if (base.IsNull()) return 3;
        using Point=std::array<double,3>;
        const auto key=[](Point a, Point b){return a<b ? std::pair{a,b} : std::pair{b,a};};
        std::set<std::pair<Point,Point>> selected;
        if (edge_pairs) {
            const auto point=[&](std::uint32_t i){
                const auto* p=positions+3ULL*i;
                return Point{p[0],p[1],p[2]};
            };
            for (std::size_t i=0;i<edge_count;++i)
                selected.insert(key(point(edge_pairs[2*i]),point(edge_pairs[2*i+1])));
        }
        TopTools_IndexedDataMapOfShapeListOfShape adj;
        TopExp::MapShapesAndAncestors(base,TopAbs_EDGE,TopAbs_FACE,adj);
        std::vector<TopoDS_Edge> edges;
        for (int i=1;i<=adj.Extent();++i) {
            if (adj(i).Extent()!=2) continue;
            const auto& edge=TopoDS::Edge(adj.FindKey(i));
            if (edge_pairs) {
                const auto a=BRep_Tool::Pnt(TopExp::FirstVertex(edge));
                const auto b=BRep_Tool::Pnt(TopExp::LastVertex(edge));
                if (!selected.contains(key({a.X(),a.Y(),a.Z()},{b.X(),b.Y(),b.Z()}))) continue;
            }
            edges.push_back(edge);
        }
        if (edges.empty()) return 0;
        const auto build=[&](auto& op){
            for (const auto& edge:edges) op.Add(width,edge);
            op.Build();
            if (!op.IsDone() || !BRepCheck_Analyzer(op.Shape()).IsValid()) return 3;
            return store_shape(op.Shape(),out_shape);
        };
        if (segments==1) {
            BRepFilletAPI_MakeChamfer op(base);
            return build(op);
        }
        BRepFilletAPI_MakeFillet op(base);
        return build(op);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_tessellate(std::uint32_t shape_id, double linear_tolerance,
                                   double angular_tolerance, ScOcctMeshBuffer* out_mesh) {
    if (!out_mesh || !valid_positive(linear_tolerance) || !valid_positive(angular_tolerance)) return 1;
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        // OCCT stores triangulations on the shape. Isolate this request from
        // other tolerances and concurrent readers of the same FBIP value.
        shape = BRepBuilderAPI_Copy(shape, Standard_True, Standard_False).Shape();
        BRepMesh_IncrementalMesh mesher(shape, linear_tolerance, Standard_False,
                                        angular_tolerance, Standard_True);
        if (!mesher.IsDone()) return 3;
        std::vector<double> positions;
        std::vector<std::uint32_t> indices;
        std::map<std::array<double, 3>, std::uint32_t> vertex_ids;
        for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) {
            const auto face = TopoDS::Face(it.Current()); TopLoc_Location location;
            const auto triangulation = BRep_Tool::Triangulation(face, location);
            if (triangulation.IsNull()) return 3;
            const auto transform = location.Transformation();
            std::vector<std::uint32_t> local(static_cast<std::size_t>(triangulation->NbNodes()) + 1);
            for (Standard_Integer i = 1; i <= triangulation->NbNodes(); ++i) {
                const auto p = triangulation->Node(i).Transformed(transform);
                const std::array<double, 3> key{p.X(), p.Y(), p.Z()};
                const auto [found, inserted] = vertex_ids.emplace(key, static_cast<std::uint32_t>(vertex_ids.size()));
                if (inserted) positions.insert(positions.end(), key.begin(), key.end());
                local[static_cast<std::size_t>(i)] = found->second;
            }
            const bool flipWinding = (face.Orientation() == TopAbs_REVERSED) != (transform.IsNegative() != Standard_False);
            for (Standard_Integer i = 1; i <= triangulation->NbTriangles(); ++i) {
                Standard_Integer a{}, b{}, c{}; triangulation->Triangle(i).Get(a, b, c);
                if (flipWinding) std::swap(b, c);
                const auto va = local[static_cast<std::size_t>(a)];
                const auto vb = local[static_cast<std::size_t>(b)];
                const auto vc = local[static_cast<std::size_t>(c)];
                if (va == vb || vb == vc || va == vc) continue;
                indices.insert(indices.end(), {va, vb, vc});
            }
        }
        return export_mesh(positions, indices, out_mesh);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_shape_stats(std::uint32_t shape_id, std::uint32_t* out_solids,
                                    std::uint32_t* out_shells, std::uint32_t* out_faces,
                                    std::uint32_t* out_edges) {
    TopoDS_Shape shape;
    if (!load_shape(shape_id, shape)) return 2;
    auto count_kind = [&](TopAbs_ShapeEnum kind) {
        TopTools_IndexedMapOfShape map;
        TopExp::MapShapes(shape, kind, map);
        return static_cast<std::uint32_t>(map.Extent());
    };
    if (out_solids) *out_solids = count_kind(TopAbs_SOLID);
    if (out_shells) *out_shells = count_kind(TopAbs_SHELL);
    if (out_faces) *out_faces = count_kind(TopAbs_FACE);
    if (out_edges) *out_edges = count_kind(TopAbs_EDGE);
    return 0;
}

extern "C" int sc_occt_bounds(std::uint32_t id, double* lo, double* hi) {
    if (!lo || !hi) return 1;
    try {
        TopoDS_Shape shape;
        if (!load_shape(id, shape)) return 2;
        Bnd_Box box;
        BRepBndLib::AddOptimal(shape, box, false, false);
        if (box.IsVoid()) {
            for (int i = 0; i < 3; ++i) lo[i] = hi[i] = 0.0;
        } else {
            box.Get(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
        }
        return 0;
    } catch (...) { return 3; }
}

extern "C" int sc_occt_measure_shape(std::uint32_t shape_id, double* out_volume, double* out_surface_area) {
    if (!out_volume || !out_surface_area) return 1;
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        GProp_GProps vprops;
        BRepGProp::VolumeProperties(shape, vprops, Standard_True);
        GProp_GProps sprops;
        BRepGProp::SurfaceProperties(shape, sprops);
        *out_volume = vprops.Mass();
        *out_surface_area = sprops.Mass();
        return 0;
    } catch (...) { return 3; }
}

extern "C" int sc_occt_draft_face(std::uint32_t shape_id, std::uint32_t face_index,
                                   double angle_radians, double neutral_z,
                                   std::uint32_t* out_shape) {
    if (!out_shape || !valid_finite(angle_radians) || angle_radians == 0.0 || !valid_finite(neutral_z)) return 1;
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        TopoDS_Face selected; std::uint32_t index = 0;
        for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next(), ++index) {
            if (index == face_index) {
                selected = TopoDS::Face(it.Current());
                break;
            }
        }
        if (selected.IsNull()) return 3;
        BRepOffsetAPI_DraftAngle op(shape);
        op.Add(selected, gp_Dir(0, 0, 1), angle_radians,
               gp_Pln(gp_Pnt(0, 0, neutral_z), gp_Dir(0, 0, 1)));
        if (!op.AddDone()) return 4;
        op.Build();
        if (!op.IsDone()) return 5;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 6; }
}

extern "C" int sc_occt_draft_selected(std::uint32_t shape_id,
                                       double px, double py, double pz,
                                       double dx, double dy, double dz,
                                       double angle_radians,
                                       ScOcctFacePredicate pred, void* user_data,
                                       std::uint32_t* out_shape) {
    if (!out_shape || !valid_point(px, py, pz) || !valid_point(dx, dy, dz) ||
        !valid_finite(angle_radians) || angle_radians == 0.0) return 1;
    const double dLen = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dLen <= 1e-12) return 1;
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        TopTools_IndexedMapOfShape faceMap;
        TopExp::MapShapes(shape, TopAbs_FACE, faceMap);
        BRepOffsetAPI_DraftAngle op(shape);
        const gp_Dir pullDir(dx / dLen, dy / dLen, dz / dLen);
        const gp_Pln neutralPln(gp_Pnt(px, py, pz), pullDir);
        int count = 0;
        for (Standard_Integer i = 1; i <= faceMap.Extent(); ++i) {
            const TopoDS_Face& face = TopoDS::Face(faceMap(i));
            GProp_GProps props;
            BRepGProp::SurfaceProperties(face, props);
            const gp_Pnt c = props.CentreOfMass();
            double uMin = 0.0, uMax = 0.0, vMin = 0.0, vMax = 0.0;
            BRepTools::UVBounds(face, uMin, uMax, vMin, vMax);
            BRepGProp_Face fprop(face);
            gp_Pnt pEval;
            gp_Vec n(0.0, 0.0, 1.0);
            fprop.Normal(0.5 * (uMin + uMax), 0.5 * (vMin + vMax), pEval, n);
            if (n.Magnitude() > 1e-12) n.Normalize();
            const bool selected = pred
                ? pred(static_cast<std::uint32_t>(i - 1),
                       c.X(), c.Y(), c.Z(),
                       n.X(), n.Y(), n.Z(),
                       props.Mass(), user_data) != 0
                : (std::abs(n.Dot(gp_Vec(pullDir))) < 0.1);
            if (selected) {
                op.Add(face, pullDir, angle_radians, neutralPln);
                if (!op.AddDone()) return 4;
                ++count;
            }
        }
        if (count == 0) return store_shape(shape, out_shape);
        op.Build();
        if (!op.IsDone()) return 5;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 6; }
}

extern "C" int sc_occt_rotate_around_axis(std::uint32_t shape_id,
                                           double px, double py, double pz,
                                           double dx, double dy, double dz,
                                           double angle_deg,
                                           std::uint32_t* out_shape) {
    if (!out_shape || !valid_point(px, py, pz) || !valid_point(dx, dy, dz) || !valid_finite(angle_deg)) return 1;
    const double dLen = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dLen <= 1e-12) return 1;
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        gp_Trsf trsf;
        trsf.SetRotation(gp_Ax1(gp_Pnt(px, py, pz), gp_Dir(dx / dLen, dy / dLen, dz / dLen)),
                         angle_deg * (3.14159265358979323846 / 180.0));
        return store_shape(shape.Moved(TopLoc_Location(trsf)), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_array_linear(std::uint32_t shape_id, std::uint32_t count,
                                    double sx, double sy, double sz,
                                    std::uint32_t* out_shape) {
    if (!out_shape || count == 0U || !valid_point(sx, sy, sz)) return 1;
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        TopoDS_Compound comp;
        BRep_Builder builder;
        builder.MakeCompound(comp);
        for (std::uint32_t k = 0; k < count; ++k) {
            gp_Trsf trsf;
            trsf.SetTranslation(gp_Vec(sx * k, sy * k, sz * k));
            builder.Add(comp, shape.Moved(TopLoc_Location(trsf)));
        }
        return store_shape(comp, out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_array_radial(std::uint32_t shape_id, std::uint32_t count,
                                    double px, double py, double pz,
                                    double dx, double dy, double dz,
                                    double total_angle_rad,
                                    std::uint32_t* out_shape) {
    if (!out_shape || count == 0U || !valid_point(px, py, pz) || !valid_point(dx, dy, dz) || !valid_finite(total_angle_rad)) return 1;
    const double dLen = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dLen <= 1e-12) return 1;
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        const gp_Ax1 ax(gp_Pnt(px, py, pz), gp_Dir(dx / dLen, dy / dLen, dz / dLen));
        TopoDS_Compound comp;
        BRep_Builder builder;
        builder.MakeCompound(comp);
        for (std::uint32_t k = 0; k < count; ++k) {
            const double ang = total_angle_rad * static_cast<double>(k) / static_cast<double>(count);
            gp_Trsf trsf;
            trsf.SetRotation(ax, ang);
            builder.Add(comp, shape.Moved(TopLoc_Location(trsf)));
        }
        return store_shape(comp, out_shape);
    } catch (...) { return 4; }
}

// A straight line in cylindrical UV space has constant pitch, including
// fractional turns. Keep its start vertex for exact section placement.
static TopoDS_Edge helix_edge(const gp_Ax3& axis,double radius,double pitch,double length) {
    const double angle=6.28318530717958647692*(length/pitch);
    if (!valid_positive(angle)) return {};
    Handle(Geom_CylindricalSurface) cyl=new Geom_CylindricalSurface(axis,radius);
    Handle(Geom2d_Line) line=new Geom2d_Line(gp_Pnt2d(0,0),gp_Dir2d(angle,length));
    auto edge=BRepBuilderAPI_MakeEdge(line,cyl,0.0,std::hypot(angle,length)).Edge();
    if (!BRepLib::BuildCurve3d(edge,1e-7)) return {};
    return edge;
}

extern "C" int sc_occt_helical_sweep(double px, double py, double pz,
                                     double dx, double dy, double dz,
                                     const double* profile_rz, std::uint64_t point_count,
                                     double pitch, double length,
                                     std::uint32_t* out_shape) {
    if (!out_shape || !profile_rz || point_count < 3 || !valid_point(px, py, pz) ||
        !valid_point(dx, dy, dz) || !valid_positive(pitch) || !valid_positive(length)) return 1;
    const double dLen = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dLen <= 1e-12) return 1;
    try {
        const gp_Dir w(dx / dLen, dy / dLen, dz / dLen);
        const gp_Ax3 ax3(gp_Pnt(px, py, pz), w);

        // Compute mean radius for the guiding cylindrical helix
        double meanR = 0.0;
        for (std::uint64_t i = 0; i < point_count; ++i) {
            meanR += profile_rz[i * 2 + 0];
        }
        meanR /= static_cast<double>(point_count);
        if (!valid_positive(meanR)) return 1;

        const auto helixEdge=helix_edge(ax3,meanR,pitch,length);
        if (helixEdge.IsNull()) return 3;
        TopoDS_Wire spineWire = BRepBuilderAPI_MakeWire(helixEdge).Wire();

        // Build closed profile wire in the local X-Z plane of ax3 (r along XDir, z along Direction)
        const gp_Vec xDir(ax3.XDirection());
        const gp_Vec zDir(ax3.Direction());
        const gp_Pnt origin(px, py, pz);
        BRepBuilderAPI_MakePolygon poly;
        for (std::uint64_t i = 0; i < point_count; ++i) {
            const double r = profile_rz[i * 2 + 0];
            const double z = profile_rz[i * 2 + 1];
            if (!valid_finite(r) || !valid_finite(z)) return 1;
            const gp_Pnt pt = origin.Translated(xDir * r + zDir * z);
            poly.Add(pt);
        }
        poly.Close();
        if (!poly.IsDone()) return 2;

        BRepOffsetAPI_MakePipeShell pipe(spineWire);
        pipe.SetMode(gp_Dir(w)); // Frenet/binormal locked to helix axis -> no twisting of thread profile!
        // The requested R-Z section is axial, not normal to the helix.
        pipe.Add(poly.Wire(),TopExp::FirstVertex(helixEdge),Standard_False,Standard_False);
        pipe.Build();
        if (!pipe.IsDone() || !pipe.MakeSolid()) return 3;
        return store_shape(pipe.Shape(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_compound(const std::uint32_t* shapes, std::uint64_t count,
                                std::uint32_t* out_shape) {
    if (!out_shape || (!shapes && count > 0)) return 1;
    try {
        TopoDS_Compound comp;
        BRep_Builder builder;
        builder.MakeCompound(comp);
        for (std::uint64_t i = 0; i < count; ++i) {
            TopoDS_Shape s;
            if (!load_shape(shapes[i], s)) return 2;
            builder.Add(comp, s);
        }
        return store_shape(comp, out_shape);
    } catch (...) { return 3; }
}

extern "C" int sc_occt_shell_face(std::uint32_t shape_id, std::uint32_t face_index,
                                    double thickness, std::uint32_t* out_shape) {
    if (!out_shape || !valid_positive(thickness)) return 1;
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        TopoDS_Face selected;
        std::uint32_t index = 0;
        for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next(), ++index) {
            if (index == face_index) {
                selected = TopoDS::Face(it.Current());
                break;
            }
        }
        if (selected.IsNull()) return 3;
        TopTools_ListOfShape closing_faces;
        closing_faces.Append(selected);
        BRepOffsetAPI_MakeThickSolid op;
        op.MakeThickSolidByJoin(shape, closing_faces, -thickness, 1e-4);
        if (!op.IsDone()) return 4;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 5; }
}

extern "C" int sc_occt_shell_selected(std::uint32_t shape_id, double thickness,
                                       ScOcctFacePredicate pred, void* user_data,
                                       std::uint32_t* out_shape) {
    if (!out_shape || !valid_positive(thickness)) return 1;
    if (!pred) return sc_occt_shell_face(shape_id, 0U, thickness, out_shape);
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        TopTools_IndexedMapOfShape faceMap;
        TopExp::MapShapes(shape, TopAbs_FACE, faceMap);
        TopTools_ListOfShape closing_faces;
        for (Standard_Integer i = 1; i <= faceMap.Extent(); ++i) {
            const TopoDS_Face& face = TopoDS::Face(faceMap(i));
            GProp_GProps props;
            BRepGProp::SurfaceProperties(face, props);
            const gp_Pnt c = props.CentreOfMass();
            double uMin = 0.0, uMax = 0.0, vMin = 0.0, vMax = 0.0;
            BRepTools::UVBounds(face, uMin, uMax, vMin, vMax);
            BRepGProp_Face fprop(face);
            gp_Pnt pEval;
            gp_Vec n(0.0, 0.0, 1.0);
            fprop.Normal(0.5 * (uMin + uMax), 0.5 * (vMin + vMax), pEval, n);
            if (n.Magnitude() > 1e-12) n.Normalize();
            if (pred(static_cast<std::uint32_t>(i - 1),
                     c.X(), c.Y(), c.Z(),
                     n.X(), n.Y(), n.Z(),
                     props.Mass(), user_data)) {
                closing_faces.Append(face);
            }
        }
        if (closing_faces.IsEmpty()) return store_shape(shape, out_shape);
        BRepOffsetAPI_MakeThickSolid op;
        op.MakeThickSolidByJoin(shape, closing_faces, -thickness, 1e-4);
        if (!op.IsDone()) return 4;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 5; }
}

extern "C" int sc_occt_transform(std::uint32_t shape_id, double tx, double ty, double tz,
                                   double rx_deg, double ry_deg, double rz_deg,
                                   double uniform_scale, std::uint32_t* out_shape) {
    if (!out_shape || !valid_point(tx, ty, tz) || !valid_point(rx_deg, ry_deg, rz_deg) ||
        !valid_positive(uniform_scale)) {
        return 1;
    }
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        constexpr double deg_to_rad = 3.14159265358979323846 / 180.0;
        gp_Trsf trsf;
        gp_Quaternion quat;
        quat.SetEulerAngles(gp_Extrinsic_XYZ, rx_deg * deg_to_rad, ry_deg * deg_to_rad, rz_deg * deg_to_rad);
        trsf.SetRotation(quat);
        if (std::abs(uniform_scale - 1.0) <= 1e-12) {
            trsf.SetTranslationPart(gp_Vec(tx, ty, tz));
            return store_shape(shape.Moved(TopLoc_Location(trsf)), out_shape);
        }
        trsf.SetScaleFactor(uniform_scale);
        trsf.SetTranslationPart(gp_Vec(tx, ty, tz));
        BRepBuilderAPI_Transform op(shape, trsf, Standard_True);
        if (!op.IsDone()) return 3;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_mirror(std::uint32_t shape_id, double px, double py, double pz,
                                double nx, double ny, double nz, std::uint32_t* out_shape) {
    if (!out_shape || !valid_point(px, py, pz) || !valid_point(nx, ny, nz) ||
        std::hypot(nx, ny, nz) <= 1e-12) {
        return 1;
    }
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        gp_Trsf trsf;
        trsf.SetMirror(gp_Ax2(gp_Pnt(px, py, pz), gp_Dir(nx, ny, nz)));
        BRepBuilderAPI_Transform op(shape, trsf, Standard_True);
        if (!op.IsDone()) return 3;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_pipe_bspline(const double* points_xyz, std::uint64_t point_count,
                                    double radius, std::uint32_t* out_shape) {
    if (!out_shape || !points_xyz || point_count < 2 || !valid_positive(radius)) return 1;
    try {
        TColgp_Array1OfPnt pts(1, static_cast<Standard_Integer>(point_count));
        for (std::uint64_t i = 0; i < point_count; ++i) {
            const double x = points_xyz[i * 3 + 0];
            const double y = points_xyz[i * 3 + 1];
            const double z = points_xyz[i * 3 + 2];
            if (!valid_point(x, y, z)) return 1;
            pts.SetValue(static_cast<Standard_Integer>(i + 1), gp_Pnt(x, y, z));
        }
        GeomAPI_PointsToBSpline splineBuilder(pts);
        if (!splineBuilder.IsDone()) return 2;
        Handle(Geom_BSplineCurve) curve = splineBuilder.Curve();
        gp_Pnt p0;
        gp_Vec d1;
        curve->D1(curve->FirstParameter(), p0, d1);
        if (d1.Magnitude() <= 1e-12) return 2;

        TopoDS_Edge spineEdge = BRepBuilderAPI_MakeEdge(curve).Edge();
        TopoDS_Wire spineWire = BRepBuilderAPI_MakeWire(spineEdge).Wire();
        gp_Circ circ(gp_Ax2(p0, gp_Dir(d1)), radius);
        TopoDS_Face profile = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(circ).Edge()).Wire()).Face();

        BRepOffsetAPI_MakePipe pipe(spineWire, profile, GeomFill_IsDiscreteTrihedron);
        pipe.Build();
        if (!pipe.IsDone()) return 3;
        return store_shape(pipe.Shape(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_offset_shape(std::uint32_t shape_id, double offset, std::uint32_t* out_shape) {
    if (!out_shape || !valid_finite(offset)) return 1;
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        if (std::abs(offset) <= 1e-12) {
            return store_shape(shape, out_shape);
        }
        BRepOffsetAPI_MakeOffsetShape op;
        op.PerformByJoin(shape, offset, 1e-4, BRepOffset_Skin, Standard_False, Standard_False, GeomAbs_Arc);
        if (!op.IsDone()) return 3;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_slice_plane(std::uint32_t shape_id, double px, double py, double pz,
                                     double nx, double ny, double nz, std::uint32_t* out_shape) {
    if (!out_shape || !valid_point(px, py, pz) || !valid_point(nx, ny, nz) ||
        std::hypot(nx, ny, nz) <= 1e-12) {
        return 1;
    }
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        const gp_Dir nDir(nx, ny, nz);
        const gp_Pnt pt(px, py, pz);
        Bnd_Box bbox;
        BRepBndLib::AddOptimal(shape, bbox, false, false);
        double extent = 1e4;
        gp_Pnt planeAnchor = pt;
        if (!bbox.IsVoid()) {
            double x0, y0, z0, x1, y1, z1;
            bbox.Get(x0, y0, z0, x1, y1, z1);
            const gp_Pnt center(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1));
            const double diag = std::hypot(x1 - x0, y1 - y0, z1 - z0);
            extent = std::max(1e4, diag * 10.0);
            const gp_Vec toC(pt, center);
            const double dist = toC.Dot(gp_Vec(nDir));
            planeAnchor = center.Translated(gp_Vec(nDir) * (-dist));
        }
        const gp_Pnt posRef = planeAnchor.Translated(gp_Vec(nDir) * (extent * 0.1));
        TopoDS_Face plnFace = BRepBuilderAPI_MakeFace(gp_Pln(planeAnchor, nDir), -extent, extent, -extent, extent).Face();
        TopoDS_Solid halfSpace = BRepPrimAPI_MakeHalfSpace(plnFace, posRef).Solid();
        // Mesh3d::slice keeps the half-space pointed to by the normal.
        return boolean_result(shape,halfSpace,BOPAlgo_COMMON,0.0,out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_extrude_polygon2(const double* xy_points, std::uint64_t point_count,
                                        double height, std::uint8_t centered,
                                        std::uint32_t* out_shape) {
    if (!xy_points || point_count < 3 || !valid_positive(height) || !out_shape) return 1;
    try {
        const double z0 = centered ? (-0.5 * height) : 0.0;
        BRepBuilderAPI_MakePolygon poly;
        for (std::uint64_t i = 0; i < point_count; ++i) {
            if (!valid_finite(xy_points[i * 2 + 0]) || !valid_finite(xy_points[i * 2 + 1])) return 1;
            poly.Add(gp_Pnt(xy_points[i * 2 + 0], xy_points[i * 2 + 1], z0));
        }
        poly.Close();
        if (!poly.IsDone()) return 2;
        TopoDS_Face face = BRepBuilderAPI_MakeFace(poly.Wire(), Standard_True).Face();
        if (face.IsNull()) return 3;
        TopoDS_Shape prism = BRepPrimAPI_MakePrism(face, gp_Vec(0.0, 0.0, height)).Shape();
        return store_shape(prism, out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_from_mesh(const double* positions_xyz, std::uint64_t vertex_count,
                                 const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
                                 double tolerance, std::uint32_t* out_shape) {
    if (!positions_xyz || vertex_count < 3 || !triangle_indices || triangle_count == 0 ||
        !valid_non_negative(tolerance) || !out_shape) {
        return 1;
    }
    for (std::uint64_t i = 0; i < vertex_count * 3U; ++i) {
        if (!valid_finite(positions_xyz[i])) return 1;
    }
    try {
        const double tol = tolerance > 0.0 ? tolerance : 1e-4;
        BRepBuilderAPI_Sewing sew(tol);
        for (std::uint64_t t = 0; t < triangle_count; ++t) {
            const std::uint32_t i0 = triangle_indices[t * 3 + 0];
            const std::uint32_t i1 = triangle_indices[t * 3 + 1];
            const std::uint32_t i2 = triangle_indices[t * 3 + 2];
            if (i0 >= vertex_count || i1 >= vertex_count || i2 >= vertex_count) return 2;
            const gp_Pnt p0(positions_xyz[i0 * 3 + 0], positions_xyz[i0 * 3 + 1], positions_xyz[i0 * 3 + 2]);
            const gp_Pnt p1(positions_xyz[i1 * 3 + 0], positions_xyz[i1 * 3 + 1], positions_xyz[i1 * 3 + 2]);
            const gp_Pnt p2(positions_xyz[i2 * 3 + 0], positions_xyz[i2 * 3 + 1], positions_xyz[i2 * 3 + 2]);
            if (p0.SquareDistance(p1) < 1e-18 || p1.SquareDistance(p2) < 1e-18 || p2.SquareDistance(p0) < 1e-18) {
                continue;
            }
            BRepBuilderAPI_MakePolygon poly(p0, p1, p2, Standard_True);
            if (!poly.IsDone()) continue;
            TopoDS_Face f = BRepBuilderAPI_MakeFace(poly.Wire(), Standard_True).Face();
            if (!f.IsNull()) sew.Add(f);
        }
        sew.Perform();
        return store_sewn_shape(sew.SewedShape(),false,out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_make_planar_face(const double* outer_xyz, std::uint64_t outer_count,
                                        const double* holes_xyz, const std::uint32_t* hole_counts,
                                        std::uint64_t hole_num, std::uint32_t* out_shape) {
    if (!outer_xyz || outer_count < 3 || !out_shape) return 1;
    try {
        BRepBuilderAPI_MakePolygon outerPoly;
        for (std::uint64_t i = 0; i < outer_count; ++i) {
            const double x = outer_xyz[i * 3 + 0];
            const double y = outer_xyz[i * 3 + 1];
            const double z = outer_xyz[i * 3 + 2];
            if (!valid_point(x, y, z)) return 1;
            outerPoly.Add(gp_Pnt(x, y, z));
        }
        outerPoly.Close();
        if (!outerPoly.IsDone()) return 2;

        BRepBuilderAPI_MakeFace mkFace(outerPoly.Wire(), Standard_True);
        if (!mkFace.IsDone()) return 3;

        auto loopNewellNormal = [](const double* pts, std::uint64_t n) -> gp_Vec {
            double nx = 0.0, ny = 0.0, nz = 0.0;
            for (std::uint64_t i = 0; i < n; ++i) {
                const std::uint64_t j = (i + 1U) % n;
                const double ax = pts[i * 3 + 0], ay = pts[i * 3 + 1], az = pts[i * 3 + 2];
                const double bx = pts[j * 3 + 0], by = pts[j * 3 + 1], bz = pts[j * 3 + 2];
                nx += (ay - by) * (az + bz);
                ny += (az - bz) * (ax + bx);
                nz += (ax - bx) * (ay + by);
            }
            return gp_Vec(nx, ny, nz);
        };
        const gp_Vec outerNormal = loopNewellNormal(outer_xyz, outer_count);

        if (hole_num > 0 && hole_counts && holes_xyz) {
            std::uint64_t offset = 0;
            for (std::uint64_t h = 0; h < hole_num; ++h) {
                const std::uint32_t hc = hole_counts[h];
                if (hc < 3) return 1;
                BRepBuilderAPI_MakePolygon holePoly;
                for (std::uint32_t j = 0; j < hc; ++j) {
                    const double x = holes_xyz[(offset + j) * 3 + 0];
                    const double y = holes_xyz[(offset + j) * 3 + 1];
                    const double z = holes_xyz[(offset + j) * 3 + 2];
                    if (!valid_point(x, y, z)) return 1;
                    holePoly.Add(gp_Pnt(x, y, z));
                }
                const gp_Vec holeNormal = loopNewellNormal(holes_xyz + offset * 3U, hc);
                offset += hc;
                holePoly.Close();
                if (!holePoly.IsDone()) return 2;
                TopoDS_Wire holeWire = holePoly.Wire();
                if (outerNormal.Dot(holeNormal) > 0.0) {
                    holeWire.Reverse();
                }
                mkFace.Add(holeWire);
            }
        }
        if (!mkFace.IsDone() || mkFace.Face().IsNull()) return 3;
        return store_shape(mkFace.Face(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_make_nurbs_face(std::uint32_t u_count, std::uint32_t v_count,
                                       std::uint32_t u_degree, std::uint32_t v_degree,
                                       const double* control_pts_xyz, const double* weights,
                                       std::uint32_t* out_shape) {
    if (u_count < 2 || v_count < 2 || !control_pts_xyz || !out_shape ||
        u_degree < 1 || u_degree >= u_count || v_degree < 1 || v_degree >= v_count) return 1;
    try {
        const Standard_Integer nU = static_cast<Standard_Integer>(u_count);
        const Standard_Integer nV = static_cast<Standard_Integer>(v_count);
        const Standard_Integer degU = static_cast<Standard_Integer>(u_degree);
        const Standard_Integer degV = static_cast<Standard_Integer>(v_degree);

        TColgp_Array2OfPnt poles(1, nU, 1, nV);
        for (Standard_Integer u = 0; u < nU; ++u) {
            for (Standard_Integer v = 0; v < nV; ++v) {
                const std::size_t idx = (static_cast<std::size_t>(u) * static_cast<std::size_t>(v_count) +
                                         static_cast<std::size_t>(v)) * 3U;
                const double x = control_pts_xyz[idx + 0];
                const double y = control_pts_xyz[idx + 1];
                const double z = control_pts_xyz[idx + 2];
                if (!valid_point(x, y, z)) return 1;
                poles.SetValue(u + 1, v + 1, gp_Pnt(x, y, z));
            }
        }

        // Clamped uniform knot vectors for arbitrary degree & pole count
        auto buildClampedKnots = [](Standard_Integer nPoles, Standard_Integer deg,
                                    TColStd_Array1OfReal& knots, TColStd_Array1OfInteger& mults) {
            const Standard_Integer nInterior = nPoles - deg - 1;
            const Standard_Integer nKnots = nInterior + 2;
            knots.Resize(1, nKnots, Standard_False);
            mults.Resize(1, nKnots, Standard_False);
            knots.SetValue(1, 0.0);
            mults.SetValue(1, deg + 1);
            for (Standard_Integer i = 1; i <= nInterior; ++i) {
                knots.SetValue(i + 1, static_cast<double>(i) / static_cast<double>(nInterior + 1));
                mults.SetValue(i + 1, 1);
            }
            knots.SetValue(nKnots, 1.0);
            mults.SetValue(nKnots, deg + 1);
        };

        TColStd_Array1OfReal uKnots(1, 2), vKnots(1, 2);
        TColStd_Array1OfInteger uMults(1, 2), vMults(1, 2);
        buildClampedKnots(nU, degU, uKnots, uMults);
        buildClampedKnots(nV, degV, vKnots, vMults);

        Handle(Geom_BSplineSurface) surf;
        if (weights != nullptr) {
            TColStd_Array2OfReal wArr(1, nU, 1, nV);
            for (Standard_Integer u = 0; u < nU; ++u) {
                for (Standard_Integer v = 0; v < nV; ++v) {
                    const double w = weights[static_cast<std::size_t>(u) * static_cast<std::size_t>(v_count) +
                                             static_cast<std::size_t>(v)];
                    if (!valid_positive(w)) return 1;
                    wArr.SetValue(u + 1, v + 1, w);
                }
            }
            surf = new Geom_BSplineSurface(poles, wArr, uKnots, vKnots, uMults, vMults, degU, degV);
        } else {
            surf = new Geom_BSplineSurface(poles, uKnots, vKnots, uMults, vMults, degU, degV);
        }
        BRepBuilderAPI_MakeFace mkFace(surf, 1e-6);
        if (!mkFace.IsDone() || mkFace.Face().IsNull()) return 3;
        return store_shape(mkFace.Face(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_sew_shapes(const std::uint32_t* shapes, std::uint64_t count,
                                  double tolerance, std::uint8_t make_solid,
                                  std::uint32_t* out_shape) {
    if (!shapes || count == 0 || !valid_non_negative(tolerance) || !out_shape) return 1;
    try {
        if (count == 1 && !make_solid) {
            TopoDS_Shape single;
            if (!load_shape(shapes[0], single)) return 2;
            return store_shape(single, out_shape);
        }
        const double tol = tolerance > 0.0 ? tolerance : 1e-4;
        BRepBuilderAPI_Sewing sew(tol);
        for (std::uint64_t i = 0; i < count; ++i) {
            TopoDS_Shape s;
            if (!load_shape(shapes[i], s)) return 2;
            sew.Add(s);
        }
        sew.Perform();
        return make_solid ? store_sewn_shape(sew.SewedShape(),true,out_shape)
                          : store_shape(sew.SewedShape(),out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_from_brep_string(const char* brep_ascii, std::uint64_t byte_len,
                                        std::uint32_t* out_shape) {
    if (!brep_ascii || byte_len == 0 || !out_shape) return 1;
    try {
        std::istringstream iss(std::string(brep_ascii, static_cast<std::size_t>(byte_len)));
        TopoDS_Shape shape;
        BRep_Builder builder;
        BRepTools::Read(shape, iss, builder);
        if (shape.IsNull()) return 3;
        return store_shape(shape, out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_shape_screw(double length, double major_radius, double minor_radius,
                                   double pitch, std::uint8_t centered, std::uint32_t* out_shape) {
    if (!valid_positive(length) || !valid_positive(major_radius) || !valid_positive(minor_radius) ||
        !(major_radius > minor_radius) || !valid_positive(pitch) || !out_shape) {
        return 1;
    }
    try {
        const double z0 = centered ? (-0.5 * length) : 0.0;
        const gp_Ax2 baseAx(gp_Pnt(0.0, 0.0, z0), gp_Dir(0.0, 0.0, 1.0));
        // Sweep the same trapezoidal polar section as Mesh3d::screw.
        // A straight spine gives planar end caps. Its auxiliary helix controls
        // only rotation, so neither cap can extend past the requested length.
        const auto guide=helix_edge(gp_Ax3(baseAx),major_radius,pitch,length);
        if (guide.IsNull()) return 3;
        const auto axis=BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,z0),gp_Pnt(0,0,z0+length)).Edge();
        constexpr double tau=6.28318530717958647692;
        BRepBuilderAPI_MakeWire section;
        const auto flank=[&](double start,double end,double r0,double r1) {
            constexpr int intervals=32;
            Handle(TColgp_HArray1OfPnt) points=new TColgp_HArray1OfPnt(1,intervals+1);
            for (int i=0;i<=intervals;++i) {
                const double t=double(i)/intervals;
                const double theta=tau*(start+t*(end-start)),r=r0+t*(r1-r0);
                points->SetValue(i+1,gp_Pnt(r*std::cos(theta),r*std::sin(theta),z0));
            }
            GeomAPI_Interpolate curve(points,Standard_False,1e-9);
            curve.Perform();
            if (!curve.IsDone()) return false;
            section.Add(BRepBuilderAPI_MakeEdge(curve.Curve()).Edge());
            return section.IsDone();
        };
        section.Add(BRepBuilderAPI_MakeEdge(gp_Circ(baseAx,major_radius),0,0.16*tau).Edge());
        if (!flank(0.16,0.48,major_radius,minor_radius)) return 3;
        section.Add(BRepBuilderAPI_MakeEdge(gp_Circ(baseAx,minor_radius),0.48*tau,0.68*tau).Edge());
        if (!flank(0.68,1,minor_radius,major_radius)) return 3;
        BRepOffsetAPI_MakePipeShell pipe(BRepBuilderAPI_MakeWire(axis).Wire());
        pipe.SetMode(BRepBuilderAPI_MakeWire(guide).Wire(),Standard_True);
        pipe.SetTolerance(1e-6,1e-6,1e-5);
        pipe.SetMaxSegments(static_cast<int>(std::clamp(std::ceil(16*length/pitch),100.0,4096.0)));
        pipe.Add(section.Wire(),TopExp::FirstVertex(axis),Standard_False,Standard_False);
        pipe.Build();
        if (!pipe.IsDone() || !pipe.MakeSolid() || !BRepCheck_Analyzer(pipe.Shape()).IsValid()) return 3;
        return store_shape(pipe.Shape(),out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_tangent_plane_at_point(std::uint32_t shape_id, double px, double py, double pz,
                                              double* out_px, double* out_py, double* out_pz,
                                              double* out_nx, double* out_ny, double* out_nz) {
    if (!valid_point(px, py, pz) || !out_px || !out_py || !out_pz || !out_nx || !out_ny || !out_nz) return 1;
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        const gp_Pnt query(px, py, pz);
        TopoDS_Shape vtx = BRepBuilderAPI_MakeVertex(query).Vertex();
        BRepExtrema_DistShapeShape dist(vtx, shape);
        if (!dist.IsDone() || dist.NbSolution() == 0) return 3;

        const gp_Pnt closest = dist.PointOnShape2(1);
        *out_px = closest.X();
        *out_py = closest.Y();
        *out_pz = closest.Z();

        gp_Vec normal(0.0, 0.0, 1.0);
        if (dist.SupportTypeShape2(1) == BRepExtrema_IsInFace) {
            const TopoDS_Face face = TopoDS::Face(dist.SupportOnShape2(1));
            double u = 0.0, v = 0.0;
            dist.ParOnFaceS2(1, u, v);
            BRepGProp_Face prop(face);
            gp_Pnt pEval;
            prop.Normal(u, v, pEval, normal);
        } else {
            double bestD2 = 1e300;
            for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
                const TopoDS_Face face = TopoDS::Face(exp.Current());
                BRepExtrema_DistShapeShape fdist(BRepBuilderAPI_MakeVertex(closest).Vertex(), face);
                if (fdist.IsDone() && fdist.NbSolution() > 0 && fdist.Value() < bestD2) {
                    bestD2 = fdist.Value();
                    double u = 0.0, v = 0.0;
                    if (fdist.SupportTypeShape2(1) == BRepExtrema_IsInFace) {
                        fdist.ParOnFaceS2(1, u, v);
                    } else {
                        GeomAPI_ProjectPointOnSurf proj(closest, BRep_Tool::Surface(face));
                        if (proj.NbPoints() > 0) {
                            proj.LowerDistanceParameters(u, v);
                        }
                    }
                    BRepGProp_Face prop(face);
                    gp_Pnt pEval;
                    prop.Normal(u, v, pEval, normal);
                }
            }
        }
        if (normal.Magnitude() < 1e-12) normal = gp_Vec(0.0, 0.0, 1.0);
        normal.Normalize();
        *out_nx = normal.X();
        *out_ny = normal.Y();
        *out_nz = normal.Z();
        return 0;
    } catch (...) { return 4; }
}

extern "C" int sc_occt_export_brep(std::uint32_t shape_id, const char* file_path) {
    if (!file_path || file_path[0] == '\0') return 1;
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        return BRepTools::Write(shape, file_path) ? 0 : 3;
    } catch (...) { return 4; }
}

extern "C" int sc_occt_import_brep(const char* file_path, std::uint32_t* out_shape) {
    if (!out_shape || !file_path || file_path[0] == '\0') return 1;
    try {
        TopoDS_Shape shape;
        BRep_Builder builder;
        if (!BRepTools::Read(shape, file_path, builder) || shape.IsNull()) return 2;
        return store_shape(shape, out_shape);
    } catch (...) { return 3; }
}

extern "C" int sc_occt_export_step(std::uint32_t shape_id, const char* file_path) {
    if (!file_path || file_path[0] == '\0') return 1;
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        STEPControl_Writer writer;
        if (writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone) return 3;
        return (writer.Write(file_path) == IFSelect_RetDone) ? 0 : 4;
    } catch (...) { return 5; }
}

extern "C" int sc_occt_import_step(const char* file_path, std::uint32_t* out_shape) {
    if (!out_shape || !file_path || file_path[0] == '\0') return 1;
    try {
        STEPControl_Reader reader;
        if (reader.ReadFile(file_path) != IFSelect_RetDone) return 2;
        const Standard_Integer transferred = reader.TransferRoots();
        if (transferred <= 0) return 3;
        TopoDS_Shape shape = reader.OneShape();
        if (shape.IsNull()) return 4;
        return store_shape(shape, out_shape);
    } catch (...) { return 5; }
}

extern "C" void sc_occt_release_shape(std::uint32_t shape_id) {
    std::lock_guard lock(g_shape_mutex);
    if (shape_id != 0 && shape_id < g_shapes.size() && !g_shapes[shape_id].IsNull()) {
        g_shapes[shape_id].Nullify();
        g_free_ids.push_back(shape_id);
    }
}

extern "C" int sc_occt_parametric_curve_2d(
    double (*eval_x)(double t, void* user),
    double (*eval_y)(double t, void* user),
    void* user,
    double t_min, double t_max,
    std::uint32_t sample_count, double deflection,
    ScPointListBuffer* out_points_xyz) {
    if (!eval_x || !eval_y || !out_points_xyz || t_max <= t_min || deflection <= 0.0) return 1;
    *out_points_xyz = ScPointListBuffer{};
    try {
        const int n = static_cast<int>(std::clamp<std::uint32_t>(sample_count, 8U, 4096U));
        TColgp_Array1OfPnt2d pts(1, n);
        for (int i = 0; i < n; ++i) {
            const double alpha = static_cast<double>(i) / static_cast<double>(n - 1);
            const double t = t_min + alpha * (t_max - t_min);
            const double x = eval_x(t, user);
            const double y = eval_y(t, user);
            if (!std::isfinite(x) || !std::isfinite(y)) return 2;
            pts.SetValue(i + 1, gp_Pnt2d(x, y));
        }
        Geom2dAPI_PointsToBSpline fit(pts, 3, 8, GeomAbs_C2, std::min(1e-3, deflection * 0.25));
        if (!fit.IsDone() || fit.Curve().IsNull()) return 3;
        Geom2dAdaptor_Curve adaptor(fit.Curve());
        GCPnts_QuasiUniformDeflection discretizer(adaptor, deflection);
        if (!discretizer.IsDone() || discretizer.NbPoints() < 2) return 3;
        const int outN = discretizer.NbPoints();
        double* buf = new (std::nothrow) double[static_cast<std::size_t>(outN) * 3];
        if (!buf) return 4;
        for (int i = 1; i <= outN; ++i) {
            const gp_Pnt2d p = adaptor.Value(discretizer.Parameter(i));
            buf[static_cast<std::size_t>(i - 1) * 3 + 0] = p.X();
            buf[static_cast<std::size_t>(i - 1) * 3 + 1] = p.Y();
            buf[static_cast<std::size_t>(i - 1) * 3 + 2] = 0.0;
        }
        out_points_xyz->coords = buf;
        out_points_xyz->count = static_cast<std::uint64_t>(outN);
        return 0;
    } catch (...) {
        delete[] out_points_xyz->coords;
        *out_points_xyz = ScPointListBuffer{};
        return 4;
    }
}

extern "C" int sc_occt_parametric_surface_mesh3(
    double (*eval_x)(double u, double v, void* user),
    double (*eval_y)(double u, double v, void* user),
    double (*eval_z)(double u, double v, void* user),
    void* user,
    double u_min, double u_max,
    double v_min, double v_max,
    std::uint32_t u_samples, std::uint32_t v_samples,
    double deflection,
    ScOcctMeshBuffer* out_mesh) {
    if (!eval_x || !eval_y || !eval_z || !out_mesh ||
        u_max <= u_min || v_max <= v_min || deflection <= 0.0) {
        return 1;
    }
    *out_mesh = ScOcctMeshBuffer{};
    try {
        const int nu = static_cast<int>(std::clamp<std::uint32_t>(u_samples, 4U, 256U));
        const int nv = static_cast<int>(std::clamp<std::uint32_t>(v_samples, 4U, 256U));
        TColgp_Array2OfPnt grid(1, nu, 1, nv);
        for (int iu = 0; iu < nu; ++iu) {
            const double au = static_cast<double>(iu) / static_cast<double>(nu - 1);
            const double u = u_min + au * (u_max - u_min);
            for (int iv = 0; iv < nv; ++iv) {
                const double av = static_cast<double>(iv) / static_cast<double>(nv - 1);
                const double v = v_min + av * (v_max - v_min);
                const double x = eval_x(u, v, user);
                const double y = eval_y(u, v, user);
                const double z = eval_z(u, v, user);
                if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return 2;
                grid.SetValue(iu + 1, iv + 1, gp_Pnt(x, y, z));
            }
        }
        GeomAPI_PointsToBSplineSurface fit(grid, 3, 8, GeomAbs_C2, std::min(1e-3, deflection * 0.25));
        if (!fit.IsDone() || fit.Surface().IsNull()) return 3;
        TopoDS_Face face = BRepBuilderAPI_MakeFace(fit.Surface(), 1e-6).Face();
        if (face.IsNull()) return 3;
        std::uint32_t shapeId = 0;
        const int st = store_shape(face, &shapeId);
        if (st != 0) return st;
        const int tessSt = sc_occt_tessellate(shapeId, deflection, 0.25, out_mesh);
        sc_occt_release_shape(shapeId);
        return tessSt;
    } catch (...) {
        sc_occt_release_mesh(out_mesh);
        return 4;
    }
}

extern "C" void sc_occt_release_mesh(ScOcctMeshBuffer* mesh) {
    if (!mesh) return;
    delete[] mesh->positions_xyz; delete[] mesh->triangle_indices;
    *mesh = ScOcctMeshBuffer{};
}

extern "C" void sc_occt_release_points(ScPointListBuffer* buf) {
    if (!buf) return;
    delete[] buf->coords;
    *buf = ScPointListBuffer{};
}
