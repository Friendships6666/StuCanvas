module;

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cstring>

module stucanvas.algebra;

namespace stucanvas::algebra {

namespace {

using EigenMat4ColMajorF64 = Eigen::Matrix<double, 4, 4, Eigen::ColMajor>;
using EigenVec3F64 = Eigen::Vector3d;

EigenMat4ColMajorF64 toEigenColMajor(const Mat4F64ColMajor& matColMajor) noexcept {
    return Eigen::Map<const EigenMat4ColMajorF64>(matColMajor.colMajorData.data());
}

Mat4F64ColMajor fromEigenColMajor(const EigenMat4ColMajorF64& eigenMatColMajor) noexcept {
    Mat4F64ColMajor out{};
    std::memcpy(out.colMajorData.data(), eigenMatColMajor.data(), sizeof(double) * 16U);
    return out;
}

} // namespace

Mat4F64ColMajor mat4F64ColMajorIdentity() noexcept {
    return fromEigenColMajor(EigenMat4ColMajorF64::Identity());
}

Mat4F64ColMajor mat4F64ColMajorMul(const Mat4F64ColMajor& lhsColMajor,
                                   const Mat4F64ColMajor& rhsColMajor) noexcept {
    const EigenMat4ColMajorF64 prod = toEigenColMajor(lhsColMajor) * toEigenColMajor(rhsColMajor);
    return fromEigenColMajor(prod);
}

Vec3F64 mat4F64ColMajorTransformPoint(const Mat4F64ColMajor& matColMajor,
                                      Vec3F64 point) noexcept {
    const Eigen::Vector4d v = toEigenColMajor(matColMajor) *
                              Eigen::Vector4d(point.x, point.y, point.z, 1.0);
    return Vec3F64{v.x(), v.y(), v.z()};
}

Mat4F64ColMajor mat4F64ColMajorTranslation(Vec3F64 translation) noexcept {
    EigenMat4ColMajorF64 m = EigenMat4ColMajorF64::Identity();
    m.block<3, 1>(0, 3) = EigenVec3F64(translation.x, translation.y, translation.z);
    return fromEigenColMajor(m);
}

Mat4F64ColMajor mat4F64ColMajorScale(Vec3F64 scale) noexcept {
    EigenMat4ColMajorF64 m = EigenMat4ColMajorF64::Identity();
    m(0, 0) = scale.x;
    m(1, 1) = scale.y;
    m(2, 2) = scale.z;
    return fromEigenColMajor(m);
}

Mat4F64ColMajor mat4F64ColMajorRotationX(double radians) noexcept {
    EigenMat4ColMajorF64 m = EigenMat4ColMajorF64::Identity();
    m.block<3, 3>(0, 0) = Eigen::AngleAxisd(radians, EigenVec3F64::UnitX()).toRotationMatrix();
    return fromEigenColMajor(m);
}

Mat4F64ColMajor mat4F64ColMajorRotationY(double radians) noexcept {
    EigenMat4ColMajorF64 m = EigenMat4ColMajorF64::Identity();
    m.block<3, 3>(0, 0) = Eigen::AngleAxisd(radians, EigenVec3F64::UnitY()).toRotationMatrix();
    return fromEigenColMajor(m);
}

Mat4F64ColMajor mat4F64ColMajorRotationZ(double radians) noexcept {
    EigenMat4ColMajorF64 m = EigenMat4ColMajorF64::Identity();
    m.block<3, 3>(0, 0) = Eigen::AngleAxisd(radians, EigenVec3F64::UnitZ()).toRotationMatrix();
    return fromEigenColMajor(m);
}

Mat4F64ColMajor mat4F64ColMajorInverse(const Mat4F64ColMajor& matColMajor) noexcept {
    return fromEigenColMajor(toEigenColMajor(matColMajor).inverse());
}

} // namespace stucanvas::algebra
