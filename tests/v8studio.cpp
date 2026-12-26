#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>
#include <tuple>
#include <variant>
#include <vector>

import stucanvas;

using namespace stucanvas::art;
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;

int main(int argc, char **argv) {
  std::string outPng = argc > 1 ? argv[1] : "v8_2k.png";
  using Clock = std::chrono::steady_clock;
  const auto tModel0 = Clock::now();

  // --- 1. Materials (OpenPBR) ---
  ArtStore art;
  const auto floorMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
      .baseColor = {0.022f, 0.029f, 0.044f, 1.0f},
      .metallic = 0.05f,
      .roughness = 0.48f,
      .clearCoat = 0.15f,
      .clearCoatRoughness = 0.18f,
  }));
  const auto castAlumMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
      .baseColor = {0.72f, 0.74f, 0.77f, 1.0f},
      .metallic = 0.92f,
      .roughness = 0.32f,
  }));
  const auto darkIronMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
      .baseColor = {0.058f, 0.069f, 0.085f, 1.0f},
      .metallic = 0.85f,
      .roughness = 0.42f,
  }));
  const auto redCoverMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
      .baseColor = {0.60f, 0.012f, 0.006f, 1.0f},
      .metallic = 0.35f,
      .roughness = 0.20f,
      .clearCoat = 0.65f,
      .clearCoatRoughness = 0.08f,
  }));
  const auto chromeMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
      .baseColor = {0.92f, 0.93f, 0.96f, 1.0f},
      .metallic = 1.0f,
      .roughness = 0.08f,
  }));
  const auto titaniumMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
      .baseColor = {0.76f, 0.65f, 0.50f, 1.0f},
      .metallic = 1.0f,
      .roughness = 0.18f,
  }));
  const auto rubberMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
      .baseColor = {0.009f, 0.011f, 0.013f, 1.0f},
      .metallic = 0.0f,
      .roughness = 0.75f,
  }));
  const auto goldBoltMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
      .baseColor = {0.92f, 0.72f, 0.26f, 1.0f},
      .metallic = 1.0f,
      .roughness = 0.16f,
  }));

  // --- 2. V8 Engine FBIP Modeling (Y-up, crankshaft along X, banks at +/-45
  // deg in YZ) ---
  std::vector<DrawItem> items;
  auto push = [&](Mesh3d m) { items.push_back({.geometry = std::move(m)}); };

  // Studio floor
  push(Mesh3d::box({140.0, 0.10, 140.0}, true)
           .translate({0.0, -0.05, 0.0})
           .withMaterial(floorMat));

  // Oil pan + cooling fins
  push(Mesh3d::box({0.56, 0.10, 0.26}, true)
           .translate({0.0, 0.06, 0.0})
           .withMaterial(darkIronMat));
  push(Mesh3d::box({0.52, 0.015, 0.28}, true)
           .arrayLinear(4, {0.0, 0.022, 0.0})
           .translate({0.0, 0.025, 0.0})
           .withMaterial(darkIronMat));

  // Lower crankcase + main bearing saddle
  push(Mesh3d::box({0.54, 0.14, 0.24}, true)
           .translate({0.0, 0.18, 0.0})
           .withMaterial(castAlumMat));
  push(Mesh3d::cylinder(0.055, 0.62, 48, true)
           .rotate({0.0, 90.0, 0.0})
           .translate({0.0, 0.18, 0.0})
           .withMaterial(chromeMat));

  // Left & Right 90-degree V cylinder banks (4 cylinders per bank, real boolean
  // bores)
  for (int side : {-1, 1}) {
    const double s = static_cast<double>(side);
    const double bankRotX =
        s * 45.0; // tilts +Y toward +Z (side=+1) or -Z (side=-1)
    const double xStagger = (side == 1) ? 0.014 : -0.014;

    // Cylinder bank block with 4 boolean-subtracted cylinder bores
    Mesh3d bank = Mesh3d::box({0.50, 0.22, 0.16}, true);
    for (int i = 0; i < 4; ++i) {
      const double cx = -0.1725 + static_cast<double>(i) * 0.115;
      bank = std::move(bank).subtract(Mesh3d::cylinder(0.043, 0.26, 36, true)
                                          .rotate({90.0, 0.0, 0.0})
                                          .translate({cx, 0.02, 0.0}));
    }
    push(std::move(bank)
             .translate({0.0, 0.13, 0.0})
             .rotate({bankRotX, 0.0, 0.0})
             .translate({xStagger, 0.19, s * 0.04})
             .withMaterial(castAlumMat));

    // Cylinder head
    push(Mesh3d::box({0.51, 0.075, 0.185}, true)
             .translate({0.0, 0.275, 0.0})
             .rotate({bankRotX, 0.0, 0.0})
             .translate({xStagger, 0.19, s * 0.04})
             .withMaterial(castAlumMat));
  }
  // Component dimensions below are millimetres.
  using M = Mesh3d;
  using P = Point3d;
  using Mat = std::uint32_t;
  constexpr double tau = 6.283185307179586;
  auto part = [&](M m, Mat finish, P pos, P rot = P{}) {
    push(std::move(m).rotate(rot).translate(pos).scale(.001).withMaterial(
        finish));
  };
  const P axial{0, 90, 0}, up{-90, 0, 0};
  auto disc = [&](Mat mat, double x, double y, double z, double r, double h,
                  int n = 64) {
    part(M::cylinder(r, h, n, true), mat, {x, y, z}, axial);
  };
  auto bolt = [&](double x, double y, double z, double r) {
    disc(darkIronMat, x, y, z, r * 1.32, 2);
    disc(chromeMat, x + 2, y, z, r * 1.2, 2);
    disc(titaniumMat, x + 5, y, z, r, 6, 6);
    disc(rubberMat, x + 8.1, y, z, r * .51, .4, 6);
  };
  // Project the six subdivided faces onto a box with a rolling-ball fillet.
  auto box = [](P size, double radius) {
    std::vector<P> vertices;
    std::vector<Mat> indices;
    double h[] = {size.x / 2, size.y / 2, size.z / 2};
    constexpr Mat n = 14;
    for (int axis = 0; axis < 3; axis++)
      for (double sign : {-1., 1.}) {
        int u = (axis + 1) % 3, v = (axis + 2) % 3;
        auto coord = [&](Mat i, int k) {
          return i < n / 2 ? -h[k] + radius * i / 6
                           : h[k] - radius * (n - 1 - i) / 6;
        };
        for (Mat j = 0; j < n; j++)
          for (Mat i = 0; i < n; i++) {
            double p[3], q[3], d[3], len = 0;
            p[axis] = sign * h[axis];
            p[u] = sign * coord(i, u);
            p[v] = coord(j, v);
            for (int k = 0; k < 3; k++) {
              q[k] = std::clamp(p[k], radius - h[k], h[k] - radius);
              d[k] = p[k] - q[k];
              len += d[k] * d[k];
            }
            for (int k = 0; k < 3; k++)
              p[k] = q[k] + radius * d[k] / sqrt(len);
            Mat a = static_cast<Mat>(vertices.size());
            vertices.push_back({p[0], p[1], p[2]});
            if (i + 1 < n && j + 1 < n)
              indices.insert(indices.end(),
                             {a, a + 1, a + n, a + n, a + 1, a + n + 1});
          }
      }
    return M::fromRaw(vertices, indices);
  };
  // Turn a closed radial profile about Z.
  auto turned = [](std::vector<Point2d> profile) {
    std::vector<P> vertices;
    std::vector<Mat> indices;
    constexpr Mat n = 96;
    for (auto p : profile)
      for (Mat j = 0; j < n; j++) {
        double a = tau * j / n;
        vertices.push_back({p.x * cos(a), p.x * sin(a), p.y});
      }
    for (Mat k = 0; k < vertices.size(); k += n)
      for (Mat j = 0; j < n; j++) {
        Mat l = (k + n) % static_cast<Mat>(vertices.size()), b = (j + 1) % n;
        indices.insert(indices.end(),
                       {k + j, k + b, l + j, l + j, k + b, l + b});
      }
    return M::fromRaw(vertices, indices);
  };
  part(box({554, 17, 289}, 4), castAlumMat, {0, 112, 0});
  part(box({520, 88, 225}, 10), darkIronMat, {0, 392, 0});
  for (double s : {-1., 1.}) {
    const double dx = 14 * s;
    auto bank = [&](M m, Mat mat, double x, double y, double z) {
      part(std::move(m).translate({x, y, z * s}), mat, {dx, 190, 40 * s},
           {45 * s, 0, 0});
    };
    for (int j = 0; j < 3; j++)
      bank(box({516, 5, 190}, 2), j == 1 ? rubberMat : castAlumMat, 0,
           238 + 5 * j, 0);
    bank(box({513, 8, 188}, 3), rubberMat, 0, 313, 0);
    bank(box({514, 10, 190}, 4), redCoverMat, 0, 321, 0);
    bank(box({496, 70, 163}, 16), redCoverMat, 0, 350, 0);
    bank(box({465, 10, 108}, 4), darkIronMat, 0, 385, 0);
    for (int j = -3; j <= 3; j++)
      bank(box({448, 5, 5}, 2), castAlumMat, 0, 391, j * 14);
    for (double edge : {-69., 69.})
      for (int j = -2; j <= 2; j++) {
        double x = j * 110;
        bank(M::cylinder(10, 7, 32, true).rotate(up), darkIronMat, x, 383,
             edge);
        bank(M::cylinder(7, 6, 6, true).rotate(up), chromeMat, x, 389, edge);
        bank(M::cylinder(4, 1, 6, true).rotate(up), rubberMat, x, 392, edge);
      }
    for (int j = -2; j <= 2; j++) {
      bank(box({12, 175, 14}, 4), castAlumMat, 112 * j, 154, 81);
      bank(M::cylinder(13, 12, 32, true), darkIronMat, j * 111, 211, 89);
      bank(M::cylinder(9, 15, 6, true), chromeMat, j * 111, 211, 92);
      part(M::cylinder(7, 9, 6, true), chromeMat, {j * 115., 105, 132 * s}, up);
    }
    for (int j = 0; j < 5; j++)
      part(box({510, 5, 9}, 2), castAlumMat, {0, 138. + j * 15, 119 * s});
    for (int i = 0; i < 4; i++) {
      double x = 115 * i - 172.5 + dx, z = s * 61;
      bank(box({83, 59, 14}, 6), titaniumMat, x - dx, 275, 95);
      for (double u : {-33., 33.})
        bank(M::cylinder(6, 12, 6, true), chromeMat, x - dx + u, 275, 106);
      // Four primary tubes in two rows at each collector.
      double yy = 163 - 39 * (i % 2), zz = s * (286 + 43 * (i / 2));
      double level = 203 - 44 * i, lane = s * (347 + 14 * i);
      std::vector<P> spine{{x, 330, s * 320}};
      auto bend = [&](P a, P b, P c) {
        auto start = spine.back();
        for (int j = 1; j <= 10; j++) {
          double t = j * .1, u = 1 - t;
          auto eval = [&](double P::*axis) {
            return u * u * u * (start.*axis) + 3 * t * u * u * (a.*axis) +
                   3 * t * t * u * (b.*axis) + t * t * t * (c.*axis);
          };
          spine.push_back({eval(&P::x), eval(&P::y), eval(&P::z)});
        }
      };
      bend({x, 236, s * 414}, {x + 12, level, s * (353 + 14 * i)},
           {x - 95, level, lane});
      bend({x - 156, level, lane}, {-278, yy, zz}, {-340, yy, zz});
      part(M::pipe(spine, 19, 48), titaniumMat, {});
      bank(M::cylinder(24, 23, 48, true), darkIronMat, x - dx, 275, 113);
      bank(M::torus(22, 2, 40), chromeMat, x - dx, 275, 125);
      // Injection bodies, trumpets, fuel line and harness.
      for (auto [y, r, h, mat] :
           std::vector<std::tuple<double, double, double, Mat>>{
               {453, 41, 43, castAlumMat},
               {477, 36, 9, darkIronMat},
               {488, 32, 17, redCoverMat},
               {500, 36, 8, titaniumMat},
               {504, 28, 2, rubberMat}})
        part(M::cylinder(r, h, 64, true), mat, {x, y, z}, up);
      part(turned({{30, 0},
                   {30, 37},
                   {31, 47},
                   {34, 56},
                   {39, 63},
                   {45, 67},
                   {46, 69},
                   {45, 71},
                   {42, 72},
                   {37, 70},
                   {32, 66},
                   {28, 60},
                   {25, 52},
                   {24, 42},
                   {24, 0}}),
           chromeMat, {x, 504, z}, up);
      part(M::torus(31, 2, 48), darkIronMat, {x, 513, z}, up);
      part(M::cylinder(12, 55, 16, true), goldBoltMat, {x, 463, s * 106});
      part(M::pipe(std::vector<P>{{x, 472, s * 118},
                                  {x, 496, s * 136},
                                  {x - 24, 502, s * 165},
                                  {x - 36, 475, s * 190},
                                  {x - 36, 451, s * 205}},
                   5, 16),
           rubberMat, {});
      disc(chromeMat, x, 466, s * 128, 15, 17);
    }
    // Oil filler with knurled perimeter and recessed centre.
    if (s > 0) {
      for (auto [r, y, h, mat] :
           std::vector<std::tuple<double, double, double, Mat>>{
               {35, 394, 9, castAlumMat},
               {32, 402, 10, rubberMat},
               {28, 410, 10, titaniumMat},
               {23, 415, 2, darkIronMat}})
        bank(M::cylinder(r, h, 64, true).rotate(up), mat, 158, y, 0);
      for (int j = 0; j < 24; j++)
        bank(M::cylinder(2.5, 9, 12, true).rotate(up), titaniumMat,
             158 + 28 * cos(j * tau / 24), 409, 28 * sin(j * tau / 24));
      bank(box({35, 6, 6}, 2), titaniumMat, 158, 418, 0);
    }
    // Fuel return and end fittings.
    part(M::pipe(std::vector<P>{{dx + 240, 466, s * 128},
                                {275, 466, s * 128},
                                {278, 474, s * 82},
                                {276, 453, s * 48},
                                {255, 396, s * 43}},
                 7, 24),
         rubberMat, {});
    disc(titaniumMat, dx + 248, 466, s * 128, 10, 10, 6);
    for (int j = 0; j < 4; j++) {
      double y = 275 + j * 25, z = s * (105 + j * 25);
      disc(darkIronMat, 331, y, z, 15, 12);
      bolt(337, y, z, 8);
    }
    for (int j = 0; j < 3; j++) {
      double y = 382 + j * 21, z = s * (344 - j * 21);
      bolt(260 + dx, y, z, 6);
    }
    disc(redCoverMat, dx, 466, s * 128, 11, 463);
    disc(goldBoltMat, dx + 235, 466, s * 128, 13, 14, 6);
    disc(darkIronMat, dx + 244, 466, s * 128, 8, 6);
    disc(titaniumMat, -364, 142, s * 308, 56, 100);
    for (int i = 0; i < 3; i++)
      disc(chromeMat, -326 - i * 35, 142, s * 308, 59, 6);
  }
  // Front drive and bearing housings
  part(box({56, 265, 276}, 19), darkIronMat, {292, 213, 0});
  for (double s : {-1., 1.}) {
    part(box({49, 315, 123}, 20), castAlumMat, {289, 301, s * 111},
         {s * 45, 0, 0});
    part(box({14, 305, 105}, 6), darkIronMat, {316, 301, s * 111},
         {s * 45, 0, 0});
    for (int i = 0; i < 4; i++)
      bolt(322, 124 + 42 * i, 112 * s, 7);
    for (int j = 0; j < 2; j++)
      bolt(323, 307 + j * 31, s * (140 + j * 31), 6);
    for (int j = -1; j <= 1; j++)
      for (int k : {-1, 1})
        bolt(268 + s * 14, 384 + j * 37 - k * 46, s * (233 + j * 37 + k * 46),
             6);
  }
  auto wheel = [&](double y, double z, double r, int count) {
    disc(castAlumMat, 304, y, z, r + 7, 61);
    disc(darkIronMat, 350, y, z, r, 34, 96);
    for (int i : {334, 366})
      disc(titaniumMat, i, y, z, r + 2, 3, 96);
    disc(darkIronMat, 368, y, z, r - 3, 3, 96);
    part(M::torus(r - 6, 1.5, 64), chromeMat, {370, y, z}, axial);
    disc(titaniumMat, 372, y, z, r * .38, 9);
    disc(darkIronMat, 377, y, z, r * .32, 4);
    bolt(379, y, z, r * .21);
    for (int j = 0; j < count; j++) {
      double a = tau * j / count;
      double dy = r * .625 * cos(a), dz = r * .625 * sin(a);
      disc(castAlumMat, 370, y + dy, z + dz, r * .165, 1);
      disc(rubberMat, 370.6, y + dy, z + dz, r * .144, 1);
      if (j % 2 == 0)
        bolt(370, y + dy, z + dz, r * .092);
    }
  };
  // Secondary water pump drive, behind the main belt.
  for (int i = 0; i < 4; i++) {
    std::vector<P> loop;
    for (int j = 0; j <= 100; j++) {
      double a = tau * j / 100;
      loop.push_back({319. + i * 3, (cos(a) > 0 ? 314. : 171.) + 57 * cos(a),
                      57 * sin(a)});
    }
    part(M::pipe(loop, 2.4, 12), rubberMat, {});
  }
  wheel(171, 0, 74, 12);
  wheel(314, 0, 54, 8);
  for (double s : {-1., 1.}) {
    wheel(387, 178 * s, 62, 10);
    wheel(244, 154 * s, 31, 0);
  }
  // Outer common tangents, sampled as the support envelope of the sheaves.
  std::vector<P> belt;
  for (int j = 0; j <= 360; j++) {
    double a = tau * j / 360, u = cos(a), v = sin(a), best = -1000;
    P point;
    for (auto c : std::vector<P>{{74, 171, 0},
                                 {62, 387, 178},
                                 {62, 387, -178},
                                 {31, 244, 154},
                                 {31, 244, -154}}) {
      double d = c.y * u + c.z * v + c.x;
      if (d > best) {
        best = d;
        point = {0, c.y + (c.x + 2) * u, c.z + (c.x + 2) * v};
      }
    }
    belt.push_back(point);
  }
  for (int i = 0; i < 9; i++)
    part(M::pipe(belt, 2.6, 10), rubberMat, {338. + 3 * i, 0, 0});
  // Rear flywheel with 6 boolean weight-reduction holes + ring gear
  Mesh3d flywheel =
      Mesh3d::cylinder(0.155, 0.036, 64, true).rotate({0.0, 90.0, 0.0});
  for (int i = 0; i < 6; ++i) {
    const double a = static_cast<double>(i) * (3.14159265358979323846 / 3.0);
    flywheel = std::move(flywheel).subtract(
        Mesh3d::cylinder(0.026, 0.06, 24, true)
            .rotate({0.0, 90.0, 0.0})
            .translate({0.0, 0.088 * std::cos(a), 0.088 * std::sin(a)}));
  }
  push(std::move(flywheel)
           .translate({-0.31, 0.18, 0.0})
           .withMaterial(darkIronMat));
  push(Mesh3d::torus(0.158, 0.010, 48)
           .rotate({0.0, 90.0, 0.0})
           .translate({-0.31, 0.18, 0.0})
           .withMaterial(chromeMat));

  const auto tModel1 = Clock::now();
  const double modelingMs =
      std::chrono::duration<double, std::milli>(tModel1 - tModel0).count();

  std::size_t totalVerts = 0, totalTris = 0;
  for (const auto &it : items) {
    if (const auto *m = std::get_if<Mesh3d>(&it.geometry)) {
      totalVerts += m->vertexCount();
      totalTris += m->triangleCount();
    }
  }

  // --- 3. Studio Lighting & Camera ---
  SceneSettings3D sceneSettings{};
  sceneSettings.environment = SceneEnvironment3D{
      .kind = EnvironmentKind::Procedural,
      .zenithColorLinearRgb = {0.14f, 0.16f, 0.21f},
      .environmentIntensityScale = 0.28f,
  };
  sceneSettings.lights = {
      SceneLight3D{
          .id = 1U,
          .kind = LightKind::Area,
          .positionMeters = {1.5, 1.8, 1.6},
          .travelDirection = {-0.55, -0.60, -0.58},
          .colorLinearRgb = {1.0f, 0.96f, 0.90f},
          .intensityInSelectedUnit = 26.0,
          .areaSizeXyMeters = {1.6f, 1.6f},
      },
      SceneLight3D{
          .id = 2U,
          .kind = LightKind::Area,
          .positionMeters = {-1.8, 1.4, -1.4},
          .travelDirection = {0.65, -0.45, 0.55},
          .colorLinearRgb = {0.64f, 0.82f, 1.0f},
          .intensityInSelectedUnit = 20.0,
          .areaSizeXyMeters = {1.8f, 1.8f},
      },
      SceneLight3D{
          .id = 3U,
          .kind = LightKind::Area,
          .positionMeters = {0.1, 2.3, 0.1},
          .travelDirection = {-0.04, -0.99, -0.04},
          .colorLinearRgb = {1.0f, 0.99f, 0.97f},
          .intensityInSelectedUnit = 16.0,
          .areaSizeXyMeters = {1.5f, 1.5f},
      },
  };

  const DrawRequest req{
      .width = argc > 2 ? 960U : 2560U,
      .height = argc > 2 ? 540U : 1440U,
      .art = &art,
      .items = items,
      .camera =
          {
              .eyePositionMeters = {1.36, 1.17, 1.46},
              .targetPositionMeters = {0.0, 0.245, 0.0},
              .upDirection = {0.0, 1.0, 0.0},
              .verticalFovDegrees = 22.8,
              .exposureOffsetEv = 0.10,
          },
      .rayTraceSamplesPerPixelOverride = argc > 2 ? 12U : 256U,
      .rayTraceMaxTotalBouncesOverride = 8,
      .rayTraceDenoiseEnabledOverride = true,
      .sceneSettings = sceneSettings,
  };

  GraphicsHub hub;
  const auto tCold0 = Clock::now();
  const GpuImageHandle img1 = hub.cmdDraw(req);
  hub.exportPng(img1, outPng);
  const auto tCold1 = Clock::now();
  const double renderColdMs =
      std::chrono::duration<double, std::milli>(tCold1 - tCold0).count();

  std::cout << items.size() << " parts " << totalVerts << " vertices "
            << totalTris << " triangles, modeling " << modelingMs
            << " ms, rendering " << renderColdMs << " ms\n";
}
