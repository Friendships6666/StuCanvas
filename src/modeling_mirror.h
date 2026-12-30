#pragma once

namespace stucanvas::modeling {
namespace {
Mat4d makePlaneMirrorMat(const Plane3d& plane) noexcept {
    const double len = std::hypot(plane.normal.x,plane.normal.y,plane.normal.z);
    const double nx = (len > 1e-12) ? (plane.normal.x / len) : 1.0;
    const double ny = (len > 1e-12) ? (plane.normal.y / len) : 0.0;
    const double nz = (len > 1e-12) ? (plane.normal.z / len) : 0.0;
    const double d = nx * plane.origin.x + ny * plane.origin.y + nz * plane.origin.z;

    Mat4d mirrorRowMajor = Mat4d::identity();
    mirrorRowMajor.rows[0] = 1.0 - 2.0 * nx * nx; mirrorRowMajor.rows[1] = -2.0 * nx * ny;      mirrorRowMajor.rows[2]  = -2.0 * nx * nz;      mirrorRowMajor.rows[3]  = 2.0 * d * nx;
    mirrorRowMajor.rows[4] = -2.0 * ny * nx;      mirrorRowMajor.rows[5] = 1.0 - 2.0 * ny * ny; mirrorRowMajor.rows[6]  = -2.0 * ny * nz;      mirrorRowMajor.rows[7]  = 2.0 * d * ny;
    mirrorRowMajor.rows[8] = -2.0 * nz * nx;      mirrorRowMajor.rows[9] = -2.0 * nz * ny;      mirrorRowMajor.rows[10] = 1.0 - 2.0 * nz * nz; mirrorRowMajor.rows[11] = 2.0 * d * nz;
    return mirrorRowMajor;
}

}
}
