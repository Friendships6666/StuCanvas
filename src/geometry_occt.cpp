#include "geometry_occt.h"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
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
    if (!valid_point(x, y, z) || !valid_positive(radius_a) ||
        !valid_non_negative(radius_b) || !valid_positive(height)) {
        return 1;
    }
    try {
        const gp_Ax2 axis(gp_Pnt(x, y, z), gp_Dir(0, 0, 1));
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
    if (!valid_finite(x) || !valid_finite(y) || !valid_positive(radius) ||
        !valid_positive(angle_radians) || !(x - radius > 0.0)) {
        return 1;
    }
    try {
        const auto wire = circle_wire(gp_Pnt(x, y, 0), gp_Dir(0, 0, 1), radius);
        const auto face = BRepBuilderAPI_MakeFace(wire).Face();
        const gp_Ax1 axis(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0));
        return store_shape(BRepPrimAPI_MakeRevol(face, axis, angle_radians).Shape(), out_shape);
    } catch (...) { return 2; }
}

extern "C" int sc_occt_revolve_rectangle(double min_x, double min_y, double max_x,
                                           double max_y, double angle_radians,
                                           std::uint32_t* out_shape) {
    if (!valid_finite(min_x) || !valid_finite(min_y) ||
        !valid_finite(max_x) || !valid_finite(max_y) ||
        !(min_x < max_x && min_y < max_y) || !(min_x > 0.0) ||
        !valid_positive(angle_radians)) {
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
        const gp_Ax1 axis(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0));
        return store_shape(BRepPrimAPI_MakeRevol(face, axis, angle_radians).Shape(), out_shape);
    } catch (...) { return 2; }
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

extern "C" int sc_occt_boolean(std::uint32_t shape_a, std::uint32_t shape_b,
                                std::uint8_t operation, double fuzzy_tolerance,
                                std::uint32_t* out_shape) {
    if (operation > 2 || !valid_non_negative(fuzzy_tolerance)) return 1;
    try {
        TopoDS_Shape a, b;
        if (!load_shape(shape_a, a) || !load_shape(shape_b, b)) return 2;
        TopoDS_Shape result;
        if (operation == 0) {
            BRepAlgoAPI_Fuse op(a, b);
            op.SetFuzzyValue(fuzzy_tolerance);
            op.Build();
            if (!op.IsDone()) return 3;
            result = op.Shape();
        } else if (operation == 1) {
            BRepAlgoAPI_Cut op(a, b);
            op.SetFuzzyValue(fuzzy_tolerance);
            op.Build();
            if (!op.IsDone()) return 3;
            result = op.Shape();
        } else {
            BRepAlgoAPI_Common op(a, b);
            op.SetFuzzyValue(fuzzy_tolerance);
            op.Build();
            if (!op.IsDone()) return 3;
            result = op.Shape();
        }
        return store_shape(result, out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_fillet_all(std::uint32_t shape_id, double radius,
                                   std::uint32_t* out_shape) {
    if (!valid_positive(radius)) return 1;
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        BRepFilletAPI_MakeFillet op(shape);
        for (TopExp_Explorer it(shape, TopAbs_EDGE); it.More(); it.Next())
            op.Add(radius, TopoDS::Edge(it.Current()));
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
        for (TopExp_Explorer it(shape, TopAbs_EDGE); it.More(); it.Next())
            op.Add(distance, TopoDS::Edge(it.Current()));
        op.Build(); if (!op.IsDone()) return 3;
        return store_shape(op.Shape(), out_shape);
    } catch (...) { return 4; }
}

extern "C" int sc_occt_tessellate(std::uint32_t shape_id, double linear_tolerance,
                                   double angular_tolerance, ScOcctMeshBuffer* out_mesh) {
    if (!out_mesh || !valid_positive(linear_tolerance) || !valid_positive(angular_tolerance)) return 1;
    try {
        TopoDS_Shape shape; if (!load_shape(shape_id, shape)) return 2;
        BRepMesh_IncrementalMesh mesher(shape, linear_tolerance, Standard_False,
                                        angular_tolerance, Standard_True);
        if (!mesher.IsDone()) return 3;
        std::vector<double> positions;
        std::vector<std::uint32_t> indices;
        std::map<std::array<double, 3>, std::uint32_t> vertex_ids;
        for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) {
            const auto face = TopoDS::Face(it.Current()); TopLoc_Location location;
            const auto triangulation = BRep_Tool::Triangulation(face, location);
            if (triangulation.IsNull()) continue;
            const auto transform = location.Transformation();
            std::vector<std::uint32_t> local(static_cast<std::size_t>(triangulation->NbNodes()) + 1);
            for (Standard_Integer i = 1; i <= triangulation->NbNodes(); ++i) {
                const auto p = triangulation->Node(i).Transformed(transform);
                const std::array<double, 3> key{p.X(), p.Y(), p.Z()};
                const auto [found, inserted] = vertex_ids.emplace(key, static_cast<std::uint32_t>(vertex_ids.size()));
                if (inserted) positions.insert(positions.end(), key.begin(), key.end());
                local[static_cast<std::size_t>(i)] = found->second;
            }
            for (Standard_Integer i = 1; i <= triangulation->NbTriangles(); ++i) {
                Standard_Integer a{}, b{}, c{}; triangulation->Triangle(i).Get(a, b, c);
                if (face.Orientation() == TopAbs_REVERSED) std::swap(b, c);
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

extern "C" int sc_occt_measure_shape(std::uint32_t shape_id, double* out_volume, double* out_surface_area) {
    if (!out_volume || !out_surface_area) return 1;
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        GProp_GProps vprops;
        BRepGProp::VolumeProperties(shape, vprops);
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
        quat.SetEulerAngles(gp_Intrinsic_XYZ, rx_deg * deg_to_rad, ry_deg * deg_to_rad, rz_deg * deg_to_rad);
        trsf.SetRotation(quat);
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
        (nx == 0.0 && ny == 0.0 && nz == 0.0)) {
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

extern "C" int sc_occt_export_brep(std::uint32_t shape_id, const char* file_path) {
    if (!file_path || file_path[0] == '\0') return 1;
    try {
        TopoDS_Shape shape;
        if (!load_shape(shape_id, shape)) return 2;
        return BRepTools::Write(shape, file_path) ? 0 : 3;
    } catch (...) { return 4; }
}

extern "C" void sc_occt_release_shape(std::uint32_t shape_id) {
    std::lock_guard lock(g_shape_mutex);
    if (shape_id != 0 && shape_id < g_shapes.size() && !g_shapes[shape_id].IsNull()) {
        g_shapes[shape_id].Nullify();
        g_free_ids.push_back(shape_id);
    }
}

extern "C" void sc_occt_release_mesh(ScOcctMeshBuffer* mesh) {
    if (!mesh) return;
    delete[] mesh->positions_xyz; delete[] mesh->triangle_indices;
    *mesh = ScOcctMeshBuffer{};
}
