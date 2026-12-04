module;

#include <array>
#include <cstddef>

export module stucanvas.algebra;

export namespace stucanvas::algebra {

/// 3D vector in 64-bit floating-point precision (f64).
struct Vec3F64 {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

/// 4x4 column-major matrix in 64-bit floating-point precision (f64).
/// Storage layout: colMajorData[col * 4 + row]; translation occupies indices 12, 13, 14.
struct Mat4F64ColMajor {
    std::array<double, 16> colMajorData{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };

    [[nodiscard]] constexpr double atRowCol(std::size_t row, std::size_t col) const noexcept {
        if (row >= 4U || col >= 4U) return 0.0;
        return colMajorData[col * 4U + row];
    }
};

[[nodiscard]] Mat4F64ColMajor mat4F64ColMajorIdentity() noexcept;
[[nodiscard]] Mat4F64ColMajor mat4F64ColMajorMul(const Mat4F64ColMajor& lhsColMajor,
                                                 const Mat4F64ColMajor& rhsColMajor) noexcept;
[[nodiscard]] Vec3F64 mat4F64ColMajorTransformPoint(const Mat4F64ColMajor& matColMajor,
                                                    Vec3F64 point) noexcept;
[[nodiscard]] Mat4F64ColMajor mat4F64ColMajorTranslation(Vec3F64 translation) noexcept;
[[nodiscard]] Mat4F64ColMajor mat4F64ColMajorScale(Vec3F64 scale) noexcept;
[[nodiscard]] Mat4F64ColMajor mat4F64ColMajorRotationX(double radians) noexcept;
[[nodiscard]] Mat4F64ColMajor mat4F64ColMajorRotationY(double radians) noexcept;
[[nodiscard]] Mat4F64ColMajor mat4F64ColMajorRotationZ(double radians) noexcept;
[[nodiscard]] Mat4F64ColMajor mat4F64ColMajorInverse(const Mat4F64ColMajor& matColMajor) noexcept;

[[nodiscard]] inline Mat4F64ColMajor operator*(const Mat4F64ColMajor& lhsColMajor,
                                               const Mat4F64ColMajor& rhsColMajor) noexcept {
    return mat4F64ColMajorMul(lhsColMajor, rhsColMajor);
}

} // namespace stucanvas::algebra
