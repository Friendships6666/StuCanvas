#include "storm_fea_geometry.h"
#include <CGAL/Exact_predicates_exact_constructions_kernel.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Intersections_3/Tetrahedron_3_Tetrahedron_3.h>
#include <CGAL/box_intersection_d.h>
#include <CGAL/centroid.h>
#include <verdict.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace stucanvas::detail {
namespace {
using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Exact = CGAL::Exact_predicates_exact_constructions_kernel;
using Box = CGAL::Box_intersection_d::Box_with_info_d<double,3,std::size_t>;

K::Tetrahedron_3 cell(TetView mesh, std::size_t i) {
    const auto point = [&](unsigned j) {
        const auto* p=mesh.xyz+3ULL*mesh.indices[4*i+j];
        return K::Point_3(p[0],p[1],p[2]);
    };
    return {point(0),point(1),point(2),point(3)};
}

std::vector<Box> bounds(TetView mesh) {
    std::vector<Box> boxes;
    boxes.reserve(mesh.count);
    for (std::size_t i=0;i<mesh.count;++i) boxes.emplace_back(cell(mesh,i).bbox(),i);
    return boxes;
}

// CGAL's closed intersection includes a shared face. Contract only the
// predicate operands about their centroids by a relative 1e-12, in exact
// arithmetic. The solver coordinates and physical clearance are unchanged.
Exact::Tetrahedron_3 interior(const K::Tetrahedron_3& t) {
    const auto exact=CGAL::Cartesian_converter<K,Exact>{}(t);
    const auto center=CGAL::centroid(exact);
    const auto p=[&](int i){ return exact[i]+(center-exact[i])*1e-12; };
    return {p(0),p(1),p(2),p(3)};
}

// Reject boundary-only contact before constructing exact contracted cells.
bool separatedByFace(const K::Tetrahedron_3& a, const K::Tetrahedron_3& b) {
    for (int i=0;i<4;++i) {
        const auto side=[&](const K::Point_3& p) {
            return CGAL::orientation(a[(i+1)%4],a[(i+2)%4],a[(i+3)%4],p);
        };
        const auto inside=side(a[i]);
        if (side(b[0])!=inside && side(b[1])!=inside &&
            side(b[2])!=inside && side(b[3])!=inside) return true;
    }
    return false;
}

bool overlaps(const K::Tetrahedron_3& a, const K::Tetrahedron_3& b) {
    return !separatedByFace(a,b) && !separatedByFace(b,a) &&
           CGAL::do_intersect(a,b) && CGAL::do_intersect(interior(a),interior(b));
}
}

bool validSolidJacobian(const double (*points)[3], unsigned nodes) {
    const bool tet = nodes == 4 || nodes == 10;
    if (!tet && nodes != 8 && nodes != 20) return false;
    for (unsigned i=0; i<nodes; ++i)
        for (unsigned k=0; k<3; ++k)
            if (!std::isfinite(points[i][k])) return false;
    const double j = tet ? verdict::tet_scaled_jacobian(4,points)
                         : verdict::hex_scaled_jacobian(8,points);
    if (!(j > 1e-10) || !std::isfinite(j)) return false;
    if (nodes <= 8) return true;

    // Verdict expects bottom, vertical, top edges. CalculiX writes bottom,
    // top, vertical. Keep the solver connectivity untouched.
    double local[20][3];
    for (unsigned i=0; i<nodes; ++i) {
        const auto src = (i < 12) ? i : (i < 16 ? i+4 : i-4);
        for (unsigned k=0; k<3; ++k)
            local[i][k] = points[src][k] - points[0][k];
    }
    const double quality = tet ? verdict::tet_distortion(10,local)
                               : verdict::hex_distortion(20,local);
    return std::isfinite(quality) && quality > 1e-10;
}

void orientAndCheckTets(const double* xyz, std::uint32_t* indices, std::size_t count, const char* part) {
    std::vector<std::array<std::uint32_t,4>> unique(count);
    for (std::size_t i=0;i<count;++i) {
        auto* ids=indices+4*i;
        const auto t=cell({xyz,indices,count},i);
        const auto sign=t.orientation();
        if (sign==CGAL::NEGATIVE) std::swap(ids[2],ids[3]);
        double p[4][3];
        for (unsigned k=0;k<4;++k) std::copy_n(xyz+3ULL*ids[k],3,p[k]);
        // Guard only extreme distortion. This is not a mesh convergence criterion.
        if (sign==CGAL::COPLANAR || !validSolidJacobian(p,4) || !(verdict::tet_shape(4,p)>1e-6))
            throw std::invalid_argument(std::string("FEA: singular or severely distorted tet ")+
                std::to_string(i)+" in "+part);
        std::copy_n(ids,4,unique[i].begin());
        std::sort(unique[i].begin(),unique[i].end());
    }
    std::sort(unique.begin(),unique.end());
    if (std::adjacent_find(unique.begin(),unique.end())!=unique.end())
        throw std::invalid_argument(std::string("FEA: duplicate tetrahedron in ")+part);
}

void checkInternalOverlap(TetView mesh, const char* part) {
    if (mesh.count < 2) return;
    auto boxes = bounds(mesh);
    CGAL::box_self_intersection_d(boxes.begin(),boxes.end(),
        [&](const Box& x,const Box& y) {
            if (overlaps(cell(mesh,x.info()),cell(mesh,y.info())))
                throw std::invalid_argument(std::string("FEA: overlapping tetrahedra in ")+part+
                    " at local indices "+std::to_string(x.info())+" and "+std::to_string(y.info()));
        },std::ptrdiff_t{10},CGAL::Box_intersection_d::HALF_OPEN);
}

void checkContactOverlap(TetView a, TetView b, const char* partA, const char* partB) {
    auto left=bounds(a), right=bounds(b);
    CGAL::box_intersection_d(left.begin(),left.end(),right.begin(),right.end(),
        [&](const Box& x,const Box& y) {
            const auto ta=cell(a,x.info()), tb=cell(b,y.info());
            if (overlaps(ta,tb))
                throw std::invalid_argument(std::string("FEA: initial penetration between ")+
                    partA+" tet "+std::to_string(x.info())+" and "+partB+" tet "+std::to_string(y.info()));
        },std::ptrdiff_t{10},CGAL::Box_intersection_d::HALF_OPEN);
}

void computeFaceCentroidAndNormal(const double* a, const double* b, const double* c,
                                  const double* dOpt, double outCentroid[3], double outNormal[3]) {
    const K::Point_3 p0(a[0], a[1], a[2]);
    const K::Point_3 p1(b[0], b[1], b[2]);
    const K::Point_3 p2(c[0], c[1], c[2]);
    K::Point_3 cent;
    K::Vector_3 nrm;
    if (dOpt != nullptr) {
        const K::Point_3 p3(dOpt[0], dOpt[1], dOpt[2]);
        cent = CGAL::centroid(p0, p1, p2, p3);
        // Exact Newell / diagonal cross-product normal for cyclic quad (p0, p1, p2, p3).
        nrm = CGAL::cross_product(p2 - p0, p3 - p1);
    } else {
        cent = CGAL::centroid(p0, p1, p2);
        nrm = CGAL::cross_product(p1 - p0, p2 - p0);
    }
    const double lenSq = nrm.squared_length();
    const double len = std::sqrt(lenSq);
    if (!(len > 0.0) || !std::isfinite(len) ||
        !std::isfinite(cent.x()) || !std::isfinite(cent.y()) || !std::isfinite(cent.z())) {
        throw std::invalid_argument("FEA: degenerate loaded face");
    }
    outCentroid[0] = cent.x();
    outCentroid[1] = cent.y();
    outCentroid[2] = cent.z();
    outNormal[0] = nrm.x() / len;
    outNormal[1] = nrm.y() / len;
    outNormal[2] = nrm.z() / len;
}
}
