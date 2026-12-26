#include <cassert>
#include <cmath>
#include <limits>
#include <stdexcept>

import stucanvas;

using namespace stucanvas::modeling;

namespace {
template <class Part> void checkPlacement() {
    const Point3d dims{.x = 4, .y = 2, .z = 1};
    const auto original = Part::box(dims, false);
    const auto moved = original.rotate({.z = 90}).placeAt({.x = 5, .y = -2}).withMaterial(7);
    assert(std::abs(original.center().x - 2) < 1e-6);
    assert(std::abs(moved.center().x - 5) < 1e-6);
    assert(std::abs(moved.center().y + 2) < 1e-6);
    assert(std::abs(moved.size().x - 2) < 1e-6);
    assert(std::abs(moved.bounds().maximum.y) < 1e-6);
    assert(moved.art().materialId == 7);
    assert(std::abs(moved.placeAt().center().x) < 1e-6);
    assert(Part{}.bounds().size().x == 0);
    for (double r : {0.0, -1.0, 0.5, std::numeric_limits<double>::quiet_NaN()}) {
        try {
            (void)Part::roundedBox(dims, r);
            assert(false);
        } catch (const std::invalid_argument &) {
        }
    }
    try {
        (void)original.placeAt({.x = std::numeric_limits<double>::infinity()});
        assert(false);
    } catch (const std::invalid_argument &) {
    }
}
} // namespace

int main() {
    const Point2d ring[]{{.x = 1, .y = 0}, {.x = 1, .y = 2}, {.x = 2, .y = 2}, {.x = 2, .y = 0}, {.x = 1, .y = 0}};
    for (double angle : {90., 360.}) {
        const auto body = Brep3d::revolvePolygon(ring, angle);
        const auto turned = Mesh3d::revolvePolygon(ring, angle, 96);
        assert(turned.isManifold());
        assert(std::abs(body.measure().volume - 6 * std::acos(-1.) * angle / 360) < 1e-5);
        assert(std::abs(body.measure().volume - turned.volume()) < 0.03);
        assert(std::abs(turned.size().z - 2) < 1e-6);
        assert(std::abs(body.center().y - turned.center().y) < 1e-5);
    }
    const Point2d bad[]{{.x = -1}, {.x = 1}, {.y = 1}};
    try {
        (void)Brep3d::revolvePolygon(bad);
        assert(false);
    } catch (const std::invalid_argument &) {
    }
    try {
        (void)Mesh3d::revolvePolygon(ring, 361);
        assert(false);
    } catch (const std::invalid_argument &) {
    }
    checkPlacement<Mesh3d>();
    checkPlacement<Brep3d>();
    const Point3d dims{.x = 4, .y = 2, .z = 1};
    const auto cad = Brep3d::roundedBox(dims, 0.2).inspect();
    assert(cad.topology.solids == 1 && cad.topology.faces > 6);
    assert(cad.metrics.volume > 7 && cad.metrics.volume < 8);
    const auto mesh = Mesh3d::roundedBox(dims, 0.2).translate({.z = 2});
    const auto report = mesh.inspect();
    assert(report.triangles > 12 && report.vertices == mesh.vertexCount());
    assert(report.validation.closed && report.metrics.has_value());
    assert(std::abs(report.metrics->volume - cad.metrics.volume) < 0.05);
    assert(!mesh.pendingTransform().isIdentity());
    assert(!Mesh3d{}.inspect().metrics);
    assert(Brep3d{}.inspect().topology.faces == 0);
    const auto a = SvgX2d::fromSvg(
        R"(<svg xmlns="http://www.w3.org/2000/svg" width="50" height="50"><rect width="20" height="20" fill="red"/></svg>)");
    const auto b = a.translate({.x = 10});
    const auto info = a.inspect();
    assert(info.closedContours == 1 && info.points >= 4);
    assert(std::abs(a.placeAt().center().x) < 1e-6);
    assert(std::abs(a.unite(b).size().x - 30) < 1e-6);
    assert(std::abs(a.intersect(b).size().x - 10) < 1e-6);
    assert(std::abs(a.subtract(b).size().x - 10) < 1e-6);
    assert(std::abs(a.size().x - 20) < 1e-6);
}
