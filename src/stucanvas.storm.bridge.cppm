module;

#include <array>
#include <cstdint>
#include <string>
#include <vector>

export module stucanvas.storm.bridge;

import stucanvas.modeling;

import stucanvas.storm;

export namespace stucanvas::storm {

// ============================================================================
// Decoupled Bridge: stucanvas.modeling <-> stucanvas.storm
// Keeps stucanvas.storm and stucanvas.modeling 100% mutually independent.
// ============================================================================

[[nodiscard]] Shape3DDesc makeShapeFromMesh(const stucanvas::modeling::Mesh3d& mesh,
                                            Shape3DKind kind = Shape3DKind::ConvexHull,
                                            double convexRadiusMeters = 0.02);

[[nodiscard]] Shape3DDesc makeShapeFromBrep(const stucanvas::modeling::Brep3d& brep,
                                            Shape3DKind kind = Shape3DKind::ConvexHull,
                                            double deflectionMeters = 0.05,
                                            double convexRadiusMeters = 0.02);

[[nodiscard]] RigidBody3DDesc makeRigidBodyFromMesh(const stucanvas::modeling::Mesh3d& mesh,
                                                    BodyMotionType motionType = BodyMotionType::Dynamic,
                                                    Shape3DKind kind = Shape3DKind::ConvexHull,
                                                    std::array<double, 3> positionMeters = {0.0, 0.0, 0.0},
                                                    double massKg = 1.0,
                                                    double friction = 0.5,
                                                    double restitution = 0.2);

[[nodiscard]] SoftBody3DDesc makeSoftBodyFromMesh(const stucanvas::modeling::Mesh3d& mesh,
                                                  std::array<double, 3> positionMeters = {0.0, 0.0, 0.0},
                                                  std::vector<double> vertexInvMasses = {},
                                                  double compliance = 1e-4,
                                                  double bendCompliance = 1e-3);

[[nodiscard]] stucanvas::modeling::Mat4d bodyStateToMat4d(const BodyState3D& state) noexcept;

[[nodiscard]] stucanvas::modeling::Mesh3d applyBodyState(stucanvas::modeling::Mesh3d mesh,
                                                         const BodyState3D& state);

[[nodiscard]] stucanvas::modeling::Mesh3d meshFromSoftBodyState(const SoftBodyState3D& state);

[[nodiscard]] stucanvas::modeling::Volume3d volumeFromFluidGrid(
    const FluidVoxelGrid& grid,
    stucanvas::modeling::VolumeFieldKind kind = stucanvas::modeling::VolumeFieldKind::Fog);



// CGAL 3D Tetrahedral Volume Meshing directly from watertight Mesh3d or OCCT Brep3d CAD solids
[[nodiscard]] TetMesh3D tetMeshFromMesh(const stucanvas::modeling::Mesh3d& mesh,
                                        double cellSizeMeters = 0.05,
                                        double facetSizeMeters = 0.0);

[[nodiscard]] TetMesh3D tetMeshFromBrep(const stucanvas::modeling::Brep3d& brep,
                                        double cellSizeMeters = 0.05,
                                        double surfaceDeflectionMeters = 0.015);

// Renderer-agnostic scientific colormap enum (zero coupling to Vector/Vortex/Shadow)
enum class FieldColormap : std::uint8_t {
    Turbo = 0,
    Plasma = 1,
    Blackbody = 2,
    Diverging = 3,
};

// Extract deformed surface Mesh3d (renderer-agnostic: pass to Vortex, Vector, or any custom renderer)
[[nodiscard]] stucanvas::modeling::Mesh3d deformedMeshFromFea(const FeaResult3D& result,
                                                              double deformationScale = 1.0);

// Pure per-node Von Mises stress colors (renderer-agnostic)
struct StressFieldColorData {
    std::size_t nodeCount{0};
    double minVonMisesPa{0.0};
    double maxVonMisesPa{0.0};
    std::vector<std::array<float, 4>> nodeColorsRgba{};
};

[[nodiscard]] StressFieldColorData stressFieldColors(
    const FeaResult3D& result,
    FieldColormap colormap = FieldColormap::Turbo);

// Deformed Mesh3d with per-vertex RGBA stress colors (renderer-agnostic)
[[nodiscard]] stucanvas::modeling::Mesh3d stressColoredMeshFromFea(
    const FeaResult3D& result,
    double deformationScale = 1.0,
    FieldColormap colormap = FieldColormap::Turbo);

// 2D CFD Velocity / Vorticity / Pressure / Temperature Field -> Renderer-agnostic Color Data & Colored Mesh3d
enum class VelocityFieldVizMode : std::uint8_t {
    Speed = 0,
    Vorticity = 1,
    Pressure = 2,
    Temperature = 3,
};

struct VelocityFieldColorData {
    std::uint32_t nx{0};
    std::uint32_t ny{0};
    double dxMeters{0.0};
    double minScalar{0.0};
    double maxScalar{0.0};
    std::vector<std::array<float, 4>> cellColorsRgba{};
};

[[nodiscard]] VelocityFieldColorData velocityFieldColors(
    const VelocityField2D& field,
    VelocityFieldVizMode mode = VelocityFieldVizMode::Speed);

[[nodiscard]] stucanvas::modeling::Mesh3d meshFromVelocityField(
    const VelocityField2D& field,
    VelocityFieldVizMode mode = VelocityFieldVizMode::Speed,
    double zOffsetMeters = 0.0);

// 3D Liquid WCSPH Frame -> Renderer-agnostic Color Data & Colored Droplet Mesh3d
enum class LiquidVizMode : std::uint8_t {
    Speed = 0,
    Temperature = 1,
    Density = 2,
    Vorticity = 3,
};

struct LiquidColorData {
    std::size_t particleCount{0};
    double minScalar{0.0};
    double maxScalar{0.0};
    std::vector<std::array<float, 4>> particleColorsRgba{};
};

[[nodiscard]] LiquidColorData liquidFrameColors(
    const LiquidFrame3D& frame,
    LiquidVizMode mode = LiquidVizMode::Speed);

[[nodiscard]] stucanvas::modeling::Mesh3d meshFromLiquidFrame(
    const LiquidFrame3D& frame,
    LiquidVizMode mode = LiquidVizMode::Speed,
    double dropletRadiusMeters = 0.026);

// Humanoid Character Frame (Skeleton / Skinned Mesh / Cosserat Rod Hair) -> Renderer-agnostic Mesh3d
[[nodiscard]] stucanvas::modeling::Mesh3d skeletonMeshFromCharacterFrame(
    const CharacterFrame3D& frame,
    const std::vector<std::int32_t>& boneParents,
    double boneRadiusMeters = 0.022);

[[nodiscard]] stucanvas::modeling::Mesh3d skinnedMeshFromCharacterFrame(
    const CharacterFrame3D& frame);

[[nodiscard]] stucanvas::modeling::Mesh3d hairMeshFromCharacterFrame(
    const CharacterFrame3D& frame,
    double strandRadiusMeters = 0.0055);

// 3D Vehicle Frame (Jolt VehicleConstraint) -> Renderer-agnostic Mesh3d (chassis & 4 wheels)
[[nodiscard]] stucanvas::modeling::Mesh3d vehicleChassisMeshFromFrame(
    const VehicleFrame3D& frame,
    std::array<double, 3> halfExtentsMeters = {0.94, 0.30, 2.15});

[[nodiscard]] stucanvas::modeling::Mesh3d vehicleWheelsMeshFromFrame(
    const VehicleFrame3D& frame,
    double wheelRadiusMeters = 0.34,
    double wheelWidthMeters = 0.26);

} // namespace stucanvas::storm
