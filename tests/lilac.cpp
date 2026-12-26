// Silver dragon. Coordinates follow the turnaround sheet: +x right, +y down, +z forward.
// Build: ninja -C build-clang-dev stucanvas_lilac
// Run: build-clang-dev/stucanvas_lilac output/lilac 2048 64
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>
import stucanvas;
using namespace stucanvas::modeling;
using namespace stucanvas::art;
using namespace stucanvas::graphics;
namespace {
constexpr double pi = std::numbers::pi, tau = 2 * pi, scale = .00345;
using U = std::uint32_t;
struct P {
    double x = 0, y = 0, z = 0, w = 0, d = 0;
    P operator+(P b) const { return {x + b.x, y + b.y, z + b.z, w + b.w, d + b.d}; }
    P operator-(P b) const { return *this + b * (-1); }
    P operator*(double t) const { return {x * t, y * t, z * t, w * t, d * t}; }
    P unit() const { return *this * (1 / std::max(1e-12, std::hypot(x, y, z))); }
    P cross(P b) const { return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x}; }
};
P mix(P a, P b, double t) { return a + (b - a) * t; }
using Path = std::vector<P>;
P at(const Path &c, double t) {
    double a = std::clamp(t, 0., .99999999) * double(c.size() - 1);
    size_t i = size_t(a);
    double f = a - double(i);
    auto p = c[i], q = c[i + 1], h = (q - c[i ? i - 1 : 0]) * .5,
         k = (c[std::min(i + 2, c.size() - 1)] - p) * .5;
    return p + h * f + ((q - p) * 3 - h * 2 - k) * (f * f) + ((p - q) * 2 + h + k) * (f * f * f);
}
struct Part {
    std::string name;
    float r, g, b, m, rough, glow;
    Path points, normals;
    std::vector<std::array<U, 3>> faces;
    void tri(U a, U b0, U c) {
        auto n = (points[b0] - points[a]).cross(points[c] - points[a]);
        if (std::hypot(n.x, n.y, n.z) < 1e-11)
            return;
        faces.push_back({a, b0, c});
        for (auto i : {a, b0, c})
            normals[i] = normals[i] + n;
    }
};
std::vector<Part> parts;
int mat(std::string name, float r, float g, float b, float m = 0, float rough = .45f, float glow = 0) {
    parts.push_back({name, r, g, b, m, rough, glow, {}, {}, {}});
    return int(parts.size() - 1);
}
const int skin = mat("porcelain", 1, 1, 1), palmSkin = mat("hands", 1, 1, 1),
          rose = mat("rose", .76f, .29f, .29f), lip = mat("lips", .21f, .047f, .064f),
          white = mat("pearl", .945f, .91f, 1, .05f, .36f), silk = mat("silk", .77f, .7f, .945f, .09f, .32f),
          iris = mat("amethyst", .25f, .065f, .57f, .22f, .21f),
          violet = mat("lilac", .45f, .31f, .7f, .17f, .38f), shade = mat("lining", .22f, .135f, .405f, .12f),
          ink = mat("lash", .012f, .004f, .016f, 0, .66f), brow = mat("brow", .17f, .074f, .17f),
          silver = mat("silver", .68f, .64f, .8f, .86f, .24f),
          gold = mat("champagne", .99f, .644f, .34f, .83f, .23f),
          dark = mat("gunmetal", .19f, .125f, .27f, .68f, .23f),
          gem = mat("jewel", .34f, .045f, .65f, .42f, .15f, .19f),
          light = mat("spark", .98f, .94f, 1, 0, .2f, 1.7f),
          ice = mat("glacier", .43f, .55f, 1, .24f, .22f, .45f),
          hair = mat("moonhair", .86f, .81f, .98f, .15f, .34f),
          mid = mat("wisteria", .61f, .52f, .805f, .16f, .36f),
          low = mat("lowlights", .36f, .275f, .55f, .22f, .34f),
          wing = mat("membrane", .48f, .365f, .71f, .15f, .43f);
template <class F> void grid(int id, int nx, int ny, F fn, bool loop = true, bool flip = false) {
    auto &a = parts[size_t(id)];
    U start = U(a.points.size()), stride = U(nx + !loop);
    for (int j = 0; j <= ny; j++)
        for (U i = 0; i < stride; i++) {
            P p = fn(double(i) / nx, double(j) / ny);
            a.points.push_back({p.x, -p.y, p.z});
            a.normals.push_back({});
        }
    for (int j = 0; j < ny; j++)
        for (U i = 0; i < U(nx); i++) {
            U l = start + U(j) * stride + i, r = start + U(j) * stride + (i + 1) % stride;
            if (flip)
                std::swap(l, r);
            a.tri(l, l + stride, r);
            a.tri(r, l + stride, r + stride);
        }
}
void oval(int id, P c, double x, double y, double z, int n = 24) {
    grid(id, n, n / 2, [=](double u, double v) {
        return c + P{x * sin(tau * u) * sin(pi * v), -y * cos(pi * v), z * cos(tau * u) * sin(pi * v)};
    });
}
void bead(int id, P c, double r) { oval(id, c, r, r, r, 12); }
template <class F> void wire(int id, F f, double r, int n = 36, int sides = 8, P ref = {0, 0, 1}) {
    grid(id, sides, n, [&](double u, double v) {
        P p = f(v), dir = (f(std::min(1., v + .0001)) - f(std::max(0., v - .0001))).unit();
        P x = dir.cross(ref).unit(), z = x.cross(dir).unit();
        return p + (x * sin(tau * u) + z * cos(tau * u)) * (r > 0 ? r : std::max(.008, p.w));
    });
}
void line(int id, const Path &p, double r = 0, int sides = 9) {
    wire(id, [&](double t) { return at(p, t); }, r, int(p.size()) * 6, sides);
}
void ring(int id, P c, double rx, double rz, double r) {
    wire(id, [=](double t) { return c + P{rx * sin(t * tau), 0, rz * cos(t * tau)}; }, r, 80, 10, {0, 1, 0});
}
void loft(int id, const Path &c, int folds = 0) {
    grid(id, 80, int(c.size()) * 5, [&](double u, double v) {
        auto p = at(c, v);
        double a = tau * u, b = folds ? 1 + .038 * cos(a * folds + v * 3) : 1;
        return p + P{sin(a) * p.w * b, 0, cos(a) * p.d * b};
    });
}
void stone(P c, double r, int id = gem) {
    oval(gold, c, r * .76, r * 1.32, r * .45, 8);
    oval(id, c + P{0, 0, .34 * r}, r * .6, r * 1.1, r * .45, 8);
}
void flower(P c, double r, double tilt = 0) {
    auto pos = [&](double x, double y, double z) {
        return c + P{x * cos(tilt) + z * sin(tilt), y, z * cos(tilt) - x * sin(tilt)} * r;
    };
    oval(dark, c, .84 * r, .84 * r, .35 * r);
    for (int j = 0; j < 6; j++) {
        auto petal = [&](double t) {
            double a = j * pi / 3 + 1.54 * t - .34, rr = .13 + .78 * sin(pi * t);
            return pos(rr * sin(a), rr * cos(a), .34 + .19 * cos(4.7 * t));
        };
        wire(dark, petal, r * .155, 22);
        wire(white, [&](double t) { return petal(t) + P{0, 0, r * .08}; }, r * .116, 22);
    }
    bead(gold, pos(0, 0, .56), r * .226);
    bead(gem, pos(0, 0, .715), r * .136);
}
void pendant(P c, double h) {
    for (int i = 0; i < 7; i++)
        bead(i % 2 ? gold : silver, c + P{0, h * i / 10, 0}, .78);
    line(dark, {c, c + P{0, h * .65, 0}}, .34);
    stone(c + P{0, .36 * h, 1}, 2.1);
    loft(silver, {c + P{0, h * .64, 0, .85, .85}, c + P{0, h, 0, 2.3, 2.3}, c + P{0, h + 1, 0, 0, 0}});
    ring(gold, c + P{0, h - .8, 0}, 2.2, 2.2, .45);
}
// The two maps use the same local projected coordinates as the facial sculpture.
const int complexion = mat("complexion", 1, 1, 1, 0, .58f), cornea = mat("cornea", 1, 1, 1, 0, .32f);
double bell(double x, double w) { return exp(-x * x / (w * w)); }
double ease(double a, double b, double x) {
    double t = std::clamp((x - a) / (b - a), 0., 1.);
    return t * t * (3 - 2 * t);
}
double lid(double t, bool lower = false) {
    const double arc = pow(std::max(0., sin(pi * t)), .77);
    return 83.56 - 2.02 * t + arc * (lower ? 3.36 : -1.94);
}
P facePaint(double x, double y) {
    double a = std::abs(x);
    auto tint = [&](double xc, double yc, double rx, double ry) {
        return bell(a - xc, rx) * bell(y - yc, ry);
    };
    P c = {255, 222, 209};
    c = mix(c, {255, 244, 230}, .49 * tint(0, 88, 17, 16));
    c = mix(c, {253, 141, 153}, .57 * tint(16, 89.2, 7.5, 3.5));
    c = mix(c, {246, 133, 122}, .29 * tint(0, 91, 2.7, 2.8));
    c = mix(c, {255, 249, 240}, .8 * tint(0, 90.25, 1.05, 1.12));
    c = mix(c, {192, 121, 148}, .37 * tint(14, 79, 9, 3));
    c = mix(c, {215, 134, 123}, .26 * tint(0, 92.9, 1.2, .43));
    c = mix(c, {244, 145, 149}, .45 * tint(0, 98.72, 3.5, .94));
    c = mix(c, {255, 239, 222}, .9 * tint(.3, 99.23, 1.64, .24));
    return c;
}
P glassPaint(double x, double y) {
    double a = std::abs(x), t = std::clamp((a - 6.2) / 14.7, 0., 1.);
    double depth = y - lid(t);
    P c = mix({170, 151, 195}, {255, 251, 252}, ease(0, 2.6, depth));
    double dx = (a - 13.64) / 4.05, dy = (y - 82.65) / 4.31, r = hypot(dx, dy), phi = atan2(dx, dy);
    double rays = .43 * sin(63 * phi + 9 * r) + .24 * sin(113 * phi - 4 * r) + .33 * sin(41 * phi + 2 * r);
    P color = mix({36, 18, 68}, {125, 74, 198}, ease(-.49, .37, dy));
    color = mix(color, {237, 211, 255}, ease(.25, .88, dy));
    color = mix(color, {114, 131, 252}, .51 * bell(r - .8, .14) * bell(dy - .36, .42));
    color = color + P{64, 62, 65} * (rays * bell(r - .64, .235) * ease(-.28, .5, dy));
    color = mix(color, {44, 22, 72}, .85 * ease(.825, .998, r));
    color = mix(color, {74, 36, 128}, .63 * bell(r - .39, .1));
    color = mix(color, {30, 15, 49}, 1 - ease(.89, 1.07, hypot(dx / .209, (dy + .042) / .326)));
    color = mix(color, {245, 228, 255}, .57 * bell(r - .697, .039) * ease(.32, .86, dy));
    color = mix(color, {33, 19, 58}, .82 * (1 - ease(0, 1.72, depth)));
    return mix(c, color, 1 - ease(.978, 1.02, r));
}
U paintMap(ArtStore &art, bool eyes) {
    constexpr U n = 1536;
    std::vector<std::uint8_t> data;
    data.reserve(n * n * 4);
    for (U j = 0; j < n; ++j)
        for (U i = 0; i < n; ++i) {
            double x = 72 * ((i + .5) / n - .5), y = 40 + 72 * (j + .5) / n;
            P c = eyes ? glassPaint(x, y) : facePaint(x, y);
            for (double channel : {c.x, c.y, c.z, 255.})
                data.push_back(std::uint8_t(std::clamp(channel, 0., 255.)));
        }
    return art.addTextureRgba8({.width = n,
                                .height = n,
                                .rgba = std::move(data),
                                .wrapU = TextureWrap::ClampToEdge,
                                .wrapV = TextureWrap::ClampToEdge});
}
double faceZ(double x, double y) {
    double s = std::clamp((y - 84) / 25., 0., 1.), a = std::abs(x), w = 29.4 * (1 - .25 * s * s);
    double skull = 30.3 - .74 * s - 4.85 * s * s * s - 3.2 * pow(std::max(0., (74 - y) / 15), 2) -
                   .212 * x * x / w - .28 * pow(x / w, 4) * w;
    double bridge = 1.32 * bell(x, 1.56) * bell(y - 90.6, 1.83) + .59 * bell(x, 2.15) * bell(y - 87, 4.2);
    double cheek = .72 * bell(a - 13, 7) * bell(y - 90, 4.8) - .62 * bell(a - 13, 7) * bell(y - 81.6, 3.3);
    double lips =
        bell(x, 3.6) * (.34 * bell(y - 98, .42) + .52 * bell(y - 99.16, .65) - .18 * bell(y - 98.43, .22));
    return skull + bridge + cheek + lips;
}
void face() {
    // Width and depth are independent at the temples, cheekbones, jaw and chin.
    Path cr = {{0, 38, -3, .1, .1},           {0, 45, -3, 19, 21},           {0, 56, -2, 26.5, 28},
               {0, 70, -2, 28, 31},           {0, 78, -1, 27.6, 30},         {0, 84, 0, 26.48, 29},
               {0, 88, 1.8, 24.9, 27.9},      {0, 92, 4.1, 22.35, 25.2},     {0, 95, 6.8, 19.72, 22.94},
               {0, 98, 9.6, 16.46, 19.9},     {0, 101, 12.25, 13.06, 16.98}, {0, 104, 14.8, 8.72, 13.45},
               {0, 106.5, 17.35, 4.56, 9.55}, {0, 107.95, 20.36, 1.52, 5.2}, {0, 108.34, 22.96, .03, .04}};
    grid(complexion, 512, 320, [&](double u, double v) {
        auto p = at(cr, v);
        double a = tau * u, x = p.w * sin(a), c = cos(a), z = p.z + p.d * c;
        // A rounded cross-section joins the frontal relief to the sides tangentially.
        if (c <= 0)
            return P{x, p.y, z};
        double seam = .52 + .475 * ease(86, 101, p.y);
        double roll = std::max(0., 1 - c / seam);
        double falloff = faceZ(p.w, p.y) - p.z;
        double depth = faceZ(x, p.y) - falloff * roll * roll * roll;
        // Blend toward an oval jaw before the last chin rings, retaining the modeled lips.
        double lower = faceZ(x, p.y) - (faceZ(p.w, p.y) - p.z) * (1 - c);
        depth += (lower - depth) * .87 * ease(87, 104, p.y);
        double f = ease(54, 69, p.y) * (1 - ease(101, 108.34, p.y));
        return P{x, p.y, z + f * (depth - z)};
    });
    for (double s : {-1., 1.}) {
        auto eye = [&](double x, double y, double dz = 0.) { return P{x * s, y, faceZ(x, y) + dz}; };
        auto shell = [&](double x, double y, double d = 0.) {
            double t = (x - 6.2) / 14.7;
            return eye(x, y, d + .19 + .72 * sin(t * pi) * bell(y - 82.4, 3.65));
        };
        grid(
            cornea, 116, 56,
            [&](double u, double v) { return shell(6.2 + 14.7 * u, lid(u) * (1 - v) + lid(u, true) * v); },
            false, s < 0);
        for (auto spot : Path{{13.64 - s * 1.76, 81.97, 0, .485, .49},
                              {13.64 + s * 2.23, 83.45, 0, .28, .34},
                              {13.64 - s * 2.13, 84.29, 0, .23, .2},
                              {13.64 + s * .6, 85.19, 0, .24, .19}}) {
            oval(light, shell(spot.x, spot.y, .115), spot.w, spot.d, .125, 28);
        }
        // Tapered liner, thickest near the outer canthus, with individual lashes.
        grid(
            ink, 88, 8,
            [&](double t, double v) {
                double b = pow(sin(pi * t * .91), .67) * (1.29 + .69 * t);
                return shell(6.2 + 14.7 * t, lid(t) + (.21 - v) * b, .22 - .14 * v + .16 * sin(v * pi));
            },
            false, s > 0);
        wire(
            ink, [&](double t) { return shell(6.2 + 14.7 * t, lid(t), .24) + P{0, 0, 0, .034 + .24 * t}; }, 0,
            90);
        line(ink, {shell(18.5, 80.13, .45) + P{0, 0, 0, .28}, shell(20.14, 80.63, .47) + P{0, 0, 0, .62},
                   shell(21.42, 80.76, .37) + P{0, 0, 0, .42}, shell(23.72, 80.1, .33) + P{0, 0, 0, .01}});
        for (int j = 0; j < 5; ++j) {
            double t = .76 + .055 * j, x = 6.2 + 14.7 * t, y = lid(t);
            P p = shell(x, y - .48, .31);
            line(ink, {p + P{0, 0, 0, .25 + j * .053}, p + P{s * (.34 + j * .2), -.28, 0, .21},
                       p + P{s * (.81 + j * .54), -1.38 + .26 * j, .26, .012}});
        }
        wire(
            brow,
            [&](double t) {
                return shell(6.2 + 14.7 * t, lid(t, true), .08) + P{0, 0, 0, .024 + .16 * pow(t, 3)};
            },
            0, 76);
        wire(
            rose,
            [&](double t) {
                return eye(6.2 + 14.7 * t, lid(t, true) + .45, .13) + P{0, 0, 0, .088 * sin(pi * t)};
            },
            0, 76);
        for (double t : {.81, .87, .93})
            line(brow, {shell(6.2 + 14.7 * t, lid(t, true), .17) + P{0, 0, 0, .105},
                        shell(6.8 + 14.7 * t, lid(t, true) + .55, .11) + P{0, 0, 0, .014}});
        line(brow, {eye(5.7, 73.3, .19) + P{0, 0, 0, .06}, eye(13.7, 72.04, .25) + P{0, 0, 0, .319},
                    eye(21, 72.92, .24) + P{0, 0, 0, .016}});
        wire(
            brow,
            [&](double t) {
                return eye(7 + 12.8 * t, lid(.06 + .87 * t) - 1.93, .16) + P{0, 0, 0, .105 * sin(pi * t)};
            },
            0, 52);
        for (int i = 0; i < 5; i++)
            line(rose, {eye(15 + i * .88, 89.68, .12) + P{0, 0, 0, .028},
                        eye(15.68 + i * .88, 88.59, .13) + P{0, 0, 0, .056}});
        line(lip, {eye(0, 98.48, .108) + P{0, 0, 0, .044}, eye(.99, 98.39, .12) + P{0, 0, 0, .123},
                   eye(2.5, 98.51, .065) + P{0, 0, 0, .085}, eye(3.05, 98.46, -.02) + P{0, 0, 0, .013}});

        line(rose, {eye(9, 86.16, .044) + P{0, 0, 0, .019}, eye(12.8, 86.76, .09) + P{0, 0, 0, .087},
                    eye(15.4, 86.1, .06) + P{0, 0, 0, .015}});
        // Projecting ears
        line(skin, {{s * 22.5, 88, 1, 5.25}, {s * 34, 85, 12, 3.76}, {s * 48.8, 82, 14, .12}}, 0, 20);
        line(rose, {{s * 28, 88, 12, 2.9}, {s * 34, 85.2, 15.1, 1.74}, {s * 46, 82.2, 14.86, .03}});
        line(skin, {{s * 27, 83, 12, 1.44}, {s * 35, 82, 15, 1.15}, {s * 48.8, 82, 14, .08}});
        bead(gold, {s * 33, 89.2, 14}, 1.4);
    }
    oval(light, {0, 90.2, faceZ(0, 90.2) + .038}, .45, .37, .064, 30);
}
void lock(int id, const Path &c, bool detail = true) {
    auto point = [&](double u, double v) {
        P p = at(c, v), t = (at(c, v + .001) - at(c, v - .001)).unit();
        P x = t.cross({0, 0, 1}).unit(), z = x.cross(t).unit();
        double a = tau * u + .19 * sin(5 * v), b = std::max(.012, p.w);
        return p + x * (b * sin(a)) + z * (b * cos(a) * .47 * (1 + .058 * cos(a * 9 + v * 5)));
    };
    grid(id, detail ? 54 : 26, int(c.size()) * (detail ? 16 : 9), point);
    if (detail)
        for (int i : {-1, 0, 1})
            wire(
                i == 0 ? white : mid,
                [&](double t) {
                    double v = .05 + .92 * t;
                    auto p = point(i * .131 + .029 * sin(v * 5), v);
                    p.w = .022 + std::min(.26, at(c, v).w * .035) * sin(pi * t);
                    return p;
                },
                0, 44, 6);
}
void mane() {
    oval(mid, {0, 65, -7}, 32.5, 36.7, 34, 96);
    for (double s : {-1., 1.}) {
        for (int j = 0; j < 6; j++) {
            double b = j * 1.6;
            lock(j % 3 == 2 ? mid : hair, {{s * .21, 37, 18, .1},
                                           {s * 6, 32.5 + b * .45, 16 - b, 3.12},
                                           {s * 17, 36.8 + b * .68, 8 - b, 4.91},
                                           {s * 26, 45 + b, 6 - b, 5.57},
                                           {s * 31, 66 + b, 4 - b, 4.43},
                                           {s * 34, 89 + b, 2 - b, .08}});
        }
        for (int k = 0; k < 10; k++) {
            double f = (k + .5) / 10., x = s * (1 + f * 34), len = 219 + 25 * cos(f * 5) + 9 * sin(k * 3.1),
                   z = -57 + 38 * f * f;
            lock(k % 3 == 0 ? mid : hair,
                 {{x * .27, 36, -6, 2},
                  {x, 51, z * .66, 9},
                  {x * 1.02, 90, z * .76, 10},
                  {x * 1.22, 133, z, 11},
                  {x * 1.6 + s * 6, 170, z - 14, 12},
                  {x * 1.56 - s * 5, len - 10, z - 25, 7},
                  {x * 1.62 + s * 6, len, z - 19, .03}},
                 false);
        }
        for (int k = 0; k < 7; k++) {
            double z = -27 + 6 * k, h = 151 + 10 * k, sway = 6 * sin(k * 4.);
            lock(k % 2 ? mid : hair, {{s * 4, 35, 2, 1},
                                      {s * 24, 44, 3, 7},
                                      {s * (29 + .54 * k), 71, z * .46, 6},
                                      {s * (30 + .46 * k), 105, z, 7},
                                      {s * (48 + sway), 131, z - 17, 6},
                                      {s * (63 + sway), h, z - 28, 3},
                                      {s * (57 + sway), h + 15, z - 25, .03}});
        }
        lock(hair, {{s * 1, 39, 18, 1},
                    {s * 17, 47, 26, 7},
                    {s * 26.8, 71, 20, 5.9},
                    {s * 24.6, 94, 19, 4.45},
                    {s * 19, 116, 22, 3.04},
                    {s * 27, 143, 28, 2.1},
                    {s * 21, 154, 30, .04}});
        // Temple wisps follow the cheek, passing in front of the longer sidelocks.
        lock(white, {{s * 3, 40, 19, 1},
                     {s * 17, 49, 29, 4.9},
                     {s * 23.8, 69, 28, 4},
                     {s * 24.15, 82, 23, 2.45},
                     {s * 21.2, 89, 25, 1.75},
                     {s * 14.9, 94.4, 26, .028}});
        lock(hair, {{s * 1, 39, 19, 1},
                    {s * 10, 48, 30, 6.8},
                    {s * 15.1, 61, 32, 6.4},
                    {s * 18.4, 72, 29, 3.8},
                    {s * 21.5, 79.5, 26, .02}});
        lock(hair, {{s * 1, 41, 22, 1},
                    {s * 5, 51, 34, 6.5},
                    {s * 8.2, 66, 34, 5.9},
                    {s * 9.6, 73.6, 33, 1.96},
                    {s * (s < 0 ? 13 : 12), s < 0 ? 78. : 76., 31, .04}});
        lock(white, {{s * 6, 43, 26, .5},
                     {s * 15, 55, 33, 2.31},
                     {s * 16, 69, 33, 1.3},
                     {s * 18, 75, 31, .77},
                     {s * 20, 79.4, 28, .012}});
        lock(hair, {{s * 9, 44, 23, .34},
                    {s * 21, 53, 28, 3.2},
                    {s * 26.3, 69, 25, 2.2},
                    {s * 26, 84, 23, 1.25},
                    {s * 18.7, 96.2, 22, .03}});
        for (int j = 0; j < 3; ++j) {
            double k = j * .84;
            line(j % 2 ? white : mid, {{s * (2 + k), 39, 24, .025},
                                       {s * (12 + k), 51, 34, .142},
                                       {s * (17 + k), 68, 33, .11},
                                       {s * (18 + k), 76, 29, .081},
                                       {s * (22 + k), 81 - k, 26, .014}});
            line(j % 3 ? white : low, {{s * (19 + k), 55, 28, .035},
                                       {s * (23 + k), 68, 29, .103},
                                       {s * (25 + k), 81, 25, .145},
                                       {s * (23 + k), 89, 26, .084},
                                       {s * (16 + k * 2), 94 - k, 26, .008}});
        }
        line(white, {{s * 18, 50, 25, .045},
                     {s * 30, 68, 23, .4},
                     {s * 31, 85, 22, .32},
                     {s * 25, 100, 22, .19},
                     {s * 26, 111, 22, .01}});
        for (int k = 0; k < 4; k++) {
            double h = 111 + k * 19.;
            line(k % 2 ? white : mid, {{s * 24, 55, 4, .36},
                                       {s * 36, 84, -3, .82},
                                       {s * (44 + k * 6), h, -8, .35},
                                       {s * (55 + k * 6), h + 4, -6, .19},
                                       {s * (59 + k * 6), h - 3, -6, .02}});
        }
        for (int i = 0; i < 5; i++) {
            double k = i, x = 12 + k * 5;
            lock(i % 2 ? hair : mid,
                 {{s * 8, 43, -26, 1},
                  {s * x, 77, -57 + k * 6, 4},
                  {s * (x - 7), 124, -72 + k * 5, 7},
                  {s * (x + 12), 161, -85 + k * 6, 7},
                  {s * (x - 6), 190, -90 + k * 7, 5},
                  {s * (x + 3), 208 + 4 * k, -76 + k * 6, 3},
                  {s * (x - 8), 221 + 5 * k, -68 + k * 5, .08}},
                 false);
        }
        line(white, {{s * 15, 45, 30, .13},
                     {s * 26, 71, 27, .42},
                     {s * 29, 93, 18, .41},
                     {s * 21, 124, 30, .55},
                     {s * 26, 145, 33, .18},
                     {s * 23, 151, 34, .025}});
        // Fine secondary curls tracing the silhouette, behind the cheek pieces.
        for (int j = 0; j < 3; j++) {
            double k = j;
            lock(j == 1 ? white : hair, {{s * 29, 73, -.8, 1},
                                         {s * (31 + k), 94, 2 - k, 2.3},
                                         {s * (37 + k * 2), 108 + 7 * k, 1 - k, 1.31},
                                         {s * (45 + 2 * k), 111 + 7 * k, -3, .57},
                                         {s * (49 + 2 * k), 106 + 7 * k, -3, .02}});
            line(white, {{s * 26, 71, 24, .07},
                         {s * (27 + k), 89, 21, .14},
                         {s * (20 + k), 110, 23, .26},
                         {s * (22 + k), 126, 26, .14},
                         {s * (23 + k), 135, 28, .012}});
        }
        Path horn = {{s * 24, 55, 4, 8},
                     {s * 33, 42, 1, 7.5},
                     {s * 30, 28, -3, 5.1},
                     {s * 28, 18, -5, 2.82},
                     {s * 32, 8.6, 0, .04}};
        for (int j = 0; j < 12; ++j)
            wire(
                j % 3 ? white : silk,
                [&](double t) {
                    auto p = at(horn, (j + t) / 12.);
                    p.w *= 1 + .16 * pow(1 - t, 3);
                    return p;
                },
                0, 9, 26);
        for (int j = 0; j < 10; j++) {
            double t = j / 12.;
            P a = at(horn, t), dir = (at(horn, t + .01) - at(horn, t - .01)).unit(),
              x = dir.cross({0, 0, 1}).unit();
            wire(
                j < 2 ? gold : silver,
                [&](double u) { return a + (x * cos(tau * u) + P{0, 0, 1} * sin(tau * u)) * a.w * 1.08; },
                .24, 28, 6, dir);
        }
    }
    lock(
        hair,
        {{0, 40, 24, 1}, {-3.6, 54, 34.6, 5.72}, {-4, 69, 36, 5.4}, {-2.1, 78, 35, 2.7}, {3.7, 85, 33, .01}});
    lock(white,
         {{0, 40, 24, 1}, {1.2, 52, 35, 4.83}, {2, 66, 36, 4.75}, {4.9, 75, 35, 2.31}, {8.8, 79, 33, .02}});
    lock(hair, {{0, 41, 25, .65},
                {-2, 56, 36, 4.24},
                {-.3, 71, 38, 3.62},
                {2.5, 79, 36, 2.1},
                {6.48, 84.6, 33, .025}});
    lock(white, {{1, 47, 33, .1},
                 {4, 58, 38, 1.42},
                 {5.2, 70, 39, 1.51},
                 {2.4, 80, 38, .91},
                 {-3.7, 86.1, 33, .017}});
    for (int k = 0; k < 3; k++) {
        double d = k * .82;
        line(k % 2 ? white : mid, {{-2 + d, 43, 29, .01},
                                   {-5 + d, 57, 39, .068},
                                   {-4 + d, 72, 40, .06},
                                   {d, 81, 37, .046},
                                   {4 + d, 85 - d, 33, .01}});
    }
    line(hair, {{0, 43, 19, 1.4},
                {-4, 30, 21, 1.57},
                {-2, 22, 19, 1.38},
                {5, 18, 18, 1},
                {11, 20, 17, .6},
                {13, 24, 17, .03}});
    flower({32, 70, 23}, 8.25, .35);
    pendant({34, 77, 24}, 31);
    line(silver, {{34, 76, 24}, {34, 97, 24}}, .27);
}
// Implicit surfaces in sheet coordinates. Store linear ramps across the zero set
// so that the narrow features survive extraction on a finite voxel grid.
double dot(P a, P b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
double fuse(double a, double b, double k) {
    double h = std::max(k - std::abs(a - b), 0.);
    return std::min(a, b) - h * h / (4 * k);
}
double ell(P p, P r) {
    P q{p.x / r.x, p.y / r.y, p.z / r.z};
    return (sqrt(dot(q, q)) - 1) * std::min({r.x, r.y, r.z});
}
double bone(P p, P a, P b) {
    P ab = b - a;
    double t = std::clamp(dot(p - a, ab) / dot(ab, ab), 0., 1.);
    P q = p - mix(a, b, t);
    return sqrt(dot(q, q)) - a.w - (b.w - a.w) * t;
}
template <class Field, class Transform>
void sculpt(int id, P lo, P hi, double step, Field field, Transform place) {
    auto count = [&](double x) { return U(std::ceil(x / step)); };
    auto surface =
        Volume3d::fromField(
            count(hi.x - lo.x), count(hi.y - lo.y), count(hi.z - lo.z), {lo.x, lo.y, lo.z},
            {hi.x, hi.y, hi.z},
            [&](Point3d p) { return float(std::clamp(.5 - field(P{p.x, p.y, p.z}) / (4 * step), 0., 1.)); })
            .toMesh(.5);
    auto &part = parts[size_t(id)];
    const auto &vs = surface.rawPositions();
    auto &indices = surface.indices();
    U start = U(part.points.size());
    auto convert = [&](P p) {
        auto q = place(p);
        return P{q.x, -q.y, q.z};
    };
    for (size_t i = 0; i < vs.size(); i += 3) {
        P p{vs[i], vs[i + 1], vs[i + 2]};
        auto grad = [&](P d) { return field(p + d) - field(p - d); };
        double h = step * .48;
        P g{grad({h, 0, 0}), grad({0, h, 0}), grad({0, 0, h})};
        p = p - g.unit() * field(p);
        part.points.push_back(convert(p));
        part.normals.push_back((convert(p + g) - convert(p)).unit());
    }
    for (size_t i = 0; i < indices.size(); i += 3) {
        U a = start + indices[i], b = start + indices[i + 1], c = start + indices[i + 2];
        auto n = (part.points[b] - part.points[a]).cross(part.points[c] - part.points[a]);
        if (dot(n, part.normals[a]) < 0)
            std::swap(b, c);
        part.faces.push_back({a, b, c});
    }
}
void shoulders() {
    sculpt(
        skin, {-51, 90, -20}, {51, 168, 21}, .43,
        [](P p) {
            p.x = std::abs(p.x);
            double d = bone(p, {0, 101, 0, 9.15}, {0, 121, 0, 10.1});
            d = fuse(d, ell(p - P{0, 140, 0}, {29, 22, 15.2}), 6);
            d = fuse(d, bone(p, {9, 128, 0, 7}, {29, 133, 0, 10.45}), 5.8);
            d = fuse(d, bone(p, {29, 134, 0, 10.75}, {36, 156, 1, 9.05}), 3.6);
            // Clavicle ridge, deltoid and the hollow in front of the shoulder.
            double y = p.y - 126.9 + .115 * (p.x - 20);
            d += ease(2, 8, p.z) * bell(p.x - 24, 8) *
                 (.48 * bell(y + 2, 2.5) - .56 * bell(y, 1.42) + .44 * bell(y - 8, 3.7));
            return d;
        },
        [](P p) { return p; });
}
const int nail = mat("petal", .966f, .474f, .552f, .07f, .24f),
          edge = mat("free_edge", 1, .819f, .828f, .04f, .3f),
          crease = mat("crease", .64f, .342f, .282f, 0, .59f);
constexpr double ca = .91354546, sa = .40673664;
P wristFrame(P p, double s) {
    double k = .924;
    return {s * (75 + k * (ca * p.x + sa * p.y)), 256 + k * (-sa * p.x + ca * p.y), 36 + k * p.z};
}
P wristLocal(P p) {
    double x = std::abs(p.x) - 75, y = p.y - 256;
    return P{ca * x - sa * y, sa * x + ca * y, p.z - 36} * (1 / .924);
}
// MCP, proximal, distal and tip centers. The outer fingers curl toward the palm.
using Digit = std::array<P, 4>;
const std::array<Digit, 5> fingers = {{{{{-5.16, 16.8, 1.46, 2.13},
                                         {-6.08, 24, 1.66, 1.82},
                                         {-6.18, 28.74, 1.21, 1.54},
                                         {-6.37, 32.74, .1, 1.35}}},
                                       {{{-1.35, 17.4, 1.86, 2.24},
                                         {-1.53, 25.76, 1.77, 1.88},
                                         {-1.67, 31.12, .75, 1.6},
                                         {-1.94, 35.12, -.64, 1.37}}},
                                       {{{2.56, 16.9, 1.5, 2.09},
                                         {3.08, 24.42, 1.12, 1.76},
                                         {3.22, 29.62, -.23, 1.49},
                                         {2.69, 33.33, -2.69, 1.27}}},
                                       {{{6.04, 15.26, .66, 1.84},
                                         {7.08, 21.08, .19, 1.56},
                                         {7.21, 25.24, -1.64, 1.39},
                                         {6.72, 28.16, -3.79, 1.14}}},
                                       {{{-4, 6, -.38, 3.5},
                                         {-7.61, 11.2, -.86, 2.65},
                                         {-10.7, 15.6, -.59, 2.02},
                                         {-12.78, 20.96, -1.48, 1.59}}}}};
double handField(P p) {
    double d = ell(p - P{0, 10.5, 0}, {7.53, 10.85, 3.73});
    d = fuse(d, ell(p - P{.14, 14.92, .74}, {7.85, 5.48, 3.15}), 1.26);
    d = fuse(d, ell(p - P{0, 1, -.18}, {5.2, 7.9, 3.95}), 2.38);
    d = fuse(d, ell(p - P{-3.13, 8, -1.26}, {4.3, 7.73, 3.62}), 1.55);
    for (size_t i = 0; i < 5; i++) {
        const auto &f = fingers[i];
        if (p.x < std::min(f[3].x, f[0].x) - 5 || p.x > std::max(f[0].x, f[3].x) + 5)
            continue;
        double limb = bone(p, f[0], f[1]);
        limb = fuse(limb, bone(p, f[1], f[2]), .17);
        limb = fuse(limb, bone(p, f[2], f[3]), .16);
        if (i != 4)
            limb += .046 * bell(p.y - f[1].y - 1.03, .67) + .047 * bell(p.y - f[2].y - .8, .54);
        d = fuse(d, limb, i == 4 ? 1.55 : 1.21);
        if (i != 4 && p.z > 1.6)
            d -= .24 * bell(p.x - f[0].x * (.56 + p.y * .026), .84) * bell(p.y - 12, 5.8) *
                 ease(1.6, 3.2, p.z);
    }
    return d;
}
void hand(double s) {
    auto place = [&](P p) { return wristFrame(p, s); };
    sculpt(palmSkin, {-16, -8, -8}, {12, 39, 8}, .167, handField, place);
    for (size_t j = 0; j < 5; j++) {
        const auto &f = fingers[j];
        auto tangent = (f[3] - f[2]).unit();
        P side = tangent.cross({0, 0, 1}).unit(), normal = side.cross(tangent).unit();
        double radius = f[3].w;
        // Project the nail bed and the skin folds back onto the same implicit surface.
        auto trace = [&](P p, double lift) {
            double a = 0, b = 3.3;
            for (int k = 0; k < 13; ++k) {
                double m = (a + b) * .5;
                if (handField(p + normal * m) < 0)
                    a = m;
                else
                    b = m;
            }
            return place(p + normal * (a + lift));
        };
        auto plate = [&](double u, double v) {
            double a = (u - .5) * 2, b = 1 - a * a;
            double y = -1.58 + .35 * a * a + v * (2.03 - .68 * a * a);
            return trace(f[3] + (side * (a * .62 * (1 - .12 * v)) + tangent * y) * radius,
                         .033 + .055 * b * sin(pi * v));
        };
        grid(nail, 28, 28, plate, false, s < 0);
        // Rounded cuticle and translucent-looking nail crescent.
        grid(
            edge, 22, 4,
            [&](double u, double v) {
                auto q = plate(.16 + .68 * u, .015 + .101 * sin(pi * u) * v);
                q.z += .012;
                return q;
            },
            false, s < 0);
        wire(
            crease,
            [&](double t) {
                auto q = plate(t, .001);
                q.w = .026 * sin(pi * t);
                return q;
            },
            0., 32);
        if (j == 2 && s > 0) {
            auto axis = (f[1] - f[0]).unit(), across = axis.cross({0, 0, 1}).unit(),
                 up = across.cross(axis).unit();
            auto c = mix(f[0], f[1], .55);
            for (double a : {-.29, .29})
                wire(a < 0 ? silver : gold,
                     [&](double t) {
                         return place(c + axis * (a + .21 * sin(tau * t)) +
                                      (up * cos(tau * t) + across * sin(tau * t)) * 1.903);
                     },
                     .156, 64, 12, {sa * s, ca, 0});
            auto mount = place(c + up * 1.94);
            flower(mount, 1.15, .06);
            stone(mount + P{0, 0, .63}, .43);
        }
        grid(
            edge, 24, 4,
            [&](double u, double v) {
                auto q = plate(u, .887 + .113 * v);
                q.z += .018;
                return q;
            },
            false, s < 0);
        for (int k = 1; k < 3; k++) {
            wire(
                crease,
                [&](double u) {
                    double a = 2 * u - 1;
                    P q =
                        trace(f[size_t(k)] + side * (a * radius * .54) + tangent * (.18 * a * a - .21), .008);
                    q.w = .038 * sin(pi * u);
                    return q;
                },
                0., 24, 6);
        }
    }
    // Layered silver cuff and inset amethyst.
    for (double t : {-1.85, 1.85})
        wire(gold, [&](double u) { return place({5.88 * sin(tau * u), t, 4.95 * cos(tau * u)}); }, .32, 64, 9,
             {sa * s, ca, 0});
    grid(
        silver, 80, 14,
        [&](double u, double v) {
            return place({(5.86 + .19 * sin(pi * v)) * sin(tau * u), 3.7 * v - 1.85,
                          (4.91 + .19 * sin(pi * v)) * cos(tau * u)});
        },
        true, s < 0);
    stone(place({0, 0, 5}), 2.04);
    for (double sign : {-1., 1.})
        for (int k = 1; k < 5; k++)
            bead(white, place({sign * (1.1 + k * .88), 0, 5.23 * sqrt(1 - pow((1.1 + k * .88) / 6.19, 2))}),
                 .47);
}
// Projected color and roughness maps. Hands use their own local coordinates
// so the nail folds and knuckles retain detail even in a macro view.
U skinMap(ArtStore &art, bool palm, bool rough) {
    const U width = palm ? 768 : 640, height = palm ? 1088 : 2560;
    std::vector<std::uint8_t> data;
    data.reserve(width * height * 4);
    U state = 817991;
    auto random = [&]() {
        state = state * 1664525U + 1013904223U;
        return double(state >> 8) / 16777216.;
    };
    for (U j = 0; j < height; j++)
        for (U i = 0; i < width; i++) {
            double x = (i + .5) / width * (palm ? 32 : 110) - (palm ? 17 : 0);
            double y = (j + .5) / height * (palm ? 48 : 460) + (palm ? -8 : 74);
            double micro = (random() + random() + random() - 1.5),
                   grain = .37 * sin(5 * x + sin(3 * y)) * sin(4 * y) + micro;
            auto dab = [&](double a, double b, double r, double h) {
                return bell(x - a, r) * bell(y - b, h);
            };
            double warm = 0.;
            P c{255, 221, 207};
            if (palm) {
                warm = .13 * dab(-6, 9, 3, 5) + .11 * dab(4, 5, 3, 4);
                for (const auto &f : fingers) {
                    warm += .23 * dab(f[0].x, f[0].y, 1.92, 1.96) + .32 * dab(f[1].x, f[1].y, 1.66, 1.51) +
                            .21 * dab(f[2].x, f[2].y, 1.49, 1.08) + .35 * dab(f[3].x, f[3].y, 1.8, 2.5);
                }
                c = mix(c, {161, 189, 209},
                        .092 * bell(x - 1.34 * sin(.42 * y) - .16 * y, .31) * bell(y - 6, 7));
            } else {
                warm = .3 * dab(34, 130, 9, 8) + .2 * dab(19, 353, 10, 14) + .21 * dab(74, 255, 8, 9) +
                       .14 * dab(54, 216, 12, 20) + .29 * dab(37, 84, 11, 5) + .16 * dab(15, 496, 7, 10);
                c = mix(c, {255, 236, 222}, .52 * dab(17, 401, 6, 42) + .44 * dab(28, 143, 6, 10));
            }
            c = mix(c, {250, 133, 131}, warm) + P{1.4, 3.7, 3.55} * grain;
            if (rough) {
                double value = 130 + grain * 15 - 14 * warm;
                c = {value, value, value};
            }
            for (double v : {c.x, c.y, c.z, 255.})
                data.push_back(std::uint8_t(std::clamp(v, 0., 255.)));
        }
    return art.addTextureRgba8({.width = width,
                                .height = height,
                                .rgba = std::move(data),
                                .wrapU = TextureWrap::ClampToEdge,
                                .wrapV = TextureWrap::ClampToEdge});
}

void costume() {
    shoulders();
    Path body = {{0, 111, 1, 10.8, 11.5}, {0, 117, 1, 13, 13}, {0, 126, 2, 24, 16}, {0, 139, 4, 26, 20},
                 {0, 152, 6, 30, 24},     {0, 165, 4, 27, 21}, {0, 183, 0, 21, 17}, {0, 206, 0, 26, 19},
                 {0, 229, 0, 34, 23},     {0, 255, 0, 36, 24}};
    // Tailored princess seams, fine tension folds at the waist.
    auto bodice = [&](double a, double v) {
        P p = at(body, v);
        double side = std::abs(sin(a));
        double tension = bell(p.y - 189, 20) * pow(side, 1.9);
        double ripple = .23 * tension * sin(.62 * p.y + 3.6 * cos(a));
        double form = 1.32 * bell(side - .43, .31) * bell(p.y - 153, 12) * ease(0, .5, cos(a));
        return p + P{sin(a) * (p.w + ripple), 0, cos(a) * (p.d + form + ripple)};
    };
    grid(white, 184, 170, [&](double u, double v) { return bodice(tau * u, v); });
    for (double sign : {-1., 1.})
        for (int k = 0; k < 2; k++) {
            wire(
                k ? silver : silk,
                [&](double t) {
                    double v = .309 + .565 * t;
                    return bodice(sign * (.824 + .08 * cos(6 * t) + .052 * k), v);
                },
                k ? .28 : .58, 94);
        }
    loft(mid,
         {{0, 110.3, 1, 11.45, 11.91}, {0, 116, 1, 12.82, 14}, {0, 125, 2, 25, 17}, {0, 132, 3, 20, 19}});
    ring(silver, {0, 110.3, 1}, 11.55, 12.1, .51);
    stone({0, 123, 20}, 4);
    for (double s : {-1., 1.}) {
        line(silver, {{s * .9, 121, 19}, {s * 2, 113, 14}, {s * 9, 111.1, 9.4}, {s * 11.57, 110.5, 3}}, .57);
        line(dark, {{s * .9, 121, 19}, {s * 3, 114, 14}, {s * 9, 112, 9.8}}, .27);
        line(silver, {{0, 122, 20}, {s * 7, 123, 19}, {s * 13, 129, 18}, {s * 21, 130, 12}}, .68);
        line(silver, {{0, 126, 21}, {s * 4, 128, 22}, {0, 133, 24}, {s * 2, 128, 22}, {0, 126, 21}}, .42);
        for (int k = 0; k < 5; k++)
            bead(white, {s * (6 + k * 2.), 131 + k * 1.24, 22}, .71);
    }
    stone({0, 131, 23}, 2.2);
    for (int i = 0; i < 9; i++) {
        P p = at(body, .37 + .047 * i);
        p.z += p.d;
        stone(p, 1.53, i % 3 ? silver : gem);
        if (i < 8) {
            auto q = at(body, .37 + .047 * (i + 1));
            q.z += q.d;
            line(silver, {p, q}, .33);
        }
        for (double s : {-1., 1.})
            line(silver, {p, p + P{4 * s, -3, -.16}, p + P{3 * s, 0, 0}, p + P{0, 2, 0}}, .4);
    }
    for (double s : {-1., 1.}) {
        for (int k : {0, 1})
            line(k ? gold : silver,
                 {{0, 127. + k * 2, 20}, {s * 13, 136. + k * 2, 21}, {s * 26, 126. + k * 2, 11}}, .62);

        Path arm = {{s * 35, 153, 1, 9.4},   {s * 41, 179, 1, 8.65},  {s * 48, 198, 3, 7.04},
                    {s * 55, 212, 10, 8.09}, {s * 64, 231, 21, 6.83}, {s * 71, 247, 32, 5.02},
                    {s * 75, 256, 36, 4.08}};
        grid(skin, 68, 90, [&](double u, double t) {
            P q = at(arm, t), dir = (at(arm, t + .001) - at(arm, t - .001)).unit();
            P x = dir.cross({0, 0, 1}).unit(), z = x.cross(dir);
            return q + x * (q.w * sin(tau * u) * (1 + .145 * t)) + z * (q.w * cos(tau * u) * (.98 - .08 * t));
        });
        for (int i = 0; i < 3; i++) {
            double y = 149 + i * 3.;
            line(i == 1 ? white : silver,
                 {{s * (34.7 + .83 * i), y, 1}, {s * (35.57 + .83 * i), y + 3.13, 1}}, 10.59, 64);
        }
        flower({s * 36, 153, 12}, 5.2);
        // Bell sleeves and hanging embroidered panels
        auto sleeve = [&](double u, double v) {
            double a = u * tau, r = 10 + 17 * v * v, b = pow(v, 2) * (.5 - .5 * cos(a));
            r *= 1 + .075 * cos(a * 8 + v * 4);
            return P{s * (37 + 27 * v + sin(a) * r + 15 * b), 158 + 66 * v + 211 * b + 7 * v * sin(a * 3),
                     4 + 12 * v + cos(a) * r - 52 * b - 13 * ease(225, 270, 158 + 66 * v + 211 * b)};
        };
        grid(silk, 104, 50, sleeve, true, s < 0);
        for (double v : {.976, 1.})
            wire(v == 1 ? silver : white, [&](double u) { return sleeve(u, v); }, 1, 170);
        for (double u : {.19, .28, .39, .52, .67, .81})
            wire(white, [&](double v) { return sleeve(u, v); }, .55, 72);
        hand(s);
        double x = s < 0 ? -15 : 13, z = s < 0 ? 22 : -9;
        loft(skin, {{s * 15, 247, 0, 18, 18},
                    {s * 17, 285, 3, 16.7, 18},
                    {s * 18.3, 326, z, 13.72, 14.38},
                    {s * 18.85, 343, z + .18, 11.95, 12.58},
                    {s * 19, 353, z + .13, 11.55, 12.32},
                    {s * 19, 365, z - .47, 11.45, 12.1},
                    {s * 19, 379, z - 1.28, 12.1, 12.64},
                    {x, 402, z - 2, 13.5, 14},
                    {x, 438, z, 10.34, 10.7},
                    {x, 460, z, 8.5, 8.85},
                    {x, 486, z, 7.08, 7.3},
                    {x, 505, z, 7.1, 8},
                    {x, 526, z, 8, 9}});
        for (int j : {0, 1}) {
            double y = j ? 505 : 479;
            ring(silver, {x, y, z}, 8.2, 8.5, 1.66);
            for (double offset : {-1.35, 1.35})
                ring(gold, {x, y + offset, z}, 8.67, 9.06, .37);
            stone({x, y, z + 9}, 2.79);
            for (int k = -2; k <= 2; k++)
                if (k != 0) {
                    double a = .49 * k;
                    bead(white, {x + 9.8 * sin(a), y, z + 10 * cos(a)}, .83);
                }
        }
        for (double side : {-1., 1.})
            wire(
                silver,
                [&](double t) {
                    double a = side * (1.22 - .8 * sin(pi * t));
                    return P{x + 8.5 * sin(a), 479 + 26 * t, z + 8.85 * cos(a)};
                },
                .32);
        stone({x, 492, z + 8.81}, 1.54);
        loft(white, {{x, 510, z, 7.8, 9},
                     {x, 524, z + 2, 9, 11},
                     {x, 537, z + 11, 11.4, 21},
                     {x, 544, z + 14, 10, 19},
                     {x, 545, z + 13, .1, .1}});
        ring(silver, {x, 543, z + 12}, 10.5, 19, .93);
        flower({x, 533, z + 30}, 5);
    }
    // An asymmetric opening, with its two edges meeting in the upper skirt.
    auto dress = [](double u, double v) {
        double b = ease(.205, .37, v) * (.33 - .20 * pow(v, 2)),
               a = -.655 + .56 * pow(v, 1.23) + b + u * (tau - 2 * b);
        double r = 34 + 16 * v + 78 * v * v * v,
               fold = (.046 + .069 * v) * cos(a * 13 + v * 3) + .041 * sin(a * 21 - 4 * v);
        double z = cos(a) * (27 + 23 * v + 74 * v * v) * (1 + fold) - v * v * 26 +
                   11.7 * bell(v - .276, .116) * bell(sin(a) + .44, .45) * ease(0, .5, cos(a));
        return P{sin(a) * r * (1 + fold) - 4 * v,
                 226 + 316 * v + v * v * (3 * sin(7 * a) + 2 * cos(13 * a)) -
                     43 * b * pow(std::max(0., cos(a)), 8),
                 z};
    };
    grid(white, 240, 110, dress, false);
    for (double v : {.954, .985, 1.})
        wire(v == 1 ? silver : silk, [&](double u) { return dress(u, v); }, v == .954 ? 1.8 : 1.06, 344, 8,
             {0, 1, 0});
    for (double u : {0., 1.})
        wire(silver, [&](double t) { return dress(u, t); }, .9, 104);
    for (int j = 0; j < 2; j++)
        wire(j ? gold : silver,
             [&](double u) {
                 double a = tau * u;
                 return P{35.2 * sin(a), 223 + j * 3. + 2.4 * cos(2 * a), 30.4 * cos(a)};
             },
             .76, 100, 8, {0, 1, 0});
    for (int i = 0; i < 50; i++) {
        wire(
            silver, [&](double t) { return dress((i + t) / 50., .965 - .021 * pow(sin(pi * t), 2)); }, .43,
            16);
        bead(gold, dress((i + .5) / 50., .944), 1.02);
    }
    for (double s : {-1., 1.}) {
        auto panel = [&](double u, double t) {
            double a = (s > 0 ? .185 : .908) + .055 * u + s * .015 * t;
            auto p = dress(a, t);
            double scallop = sin(t * 29) * u;
            return p + P{s * (4 + 7 * u + 7 * scallop), -5 * u - 20 * t * t * u,
                         10 + 5 * cos(pi * u) + 5 * sin(t * 29 + u * 4)};
        };
        grid(silk, 30, 136, panel, false);
        for (double u : {0., 1.})
            wire(silver, [&](double t) { return panel(u, t); }, .86, 154);
        P a{s * 29, 229, 29};
        flower(a, 10, s * .31);
        pendant(a + P{4 * s, 8, 1}, 45);
    }
    for (int j = 0; j < 2; j++)
        wire(
            j ? silver : gold,
            [&](double t) { return P{-29 + 58 * t, 228 + (18 + j * 4) * sin(pi * t), 30 + 6 * sin(pi * t)}; },
            .65);
    pendant({8, 248, 36}, 29);
    for (auto p : Path{{12, 461, 78, 6}, {29, 488, 88, 8}, {55, 512, 105, 9}, {-53, 497, 98, 7}}) {
        p.z = 0;
        double best = 999;
        for (int k = 0; k <= 600; k++) {
            auto q = dress(k / 600., (p.y - 226) / 316);
            if (q.z > 0 && std::abs(q.x - p.x) < best) {
                best = std::abs(q.x - p.x);
                p.z = q.z + 2;
            }
        }
        flower(p, p.w);
    }
}
void wings() {
    for (double s : {-1., 1.}) {
        Path spine = {{19, 137, -24},  {52, 157, -40},  {83, 179, -52},
                      {119, 215, -63}, {139, 256, -71}, {144, 292, -73}};
        Path tips = {{38, 285, -38},  {66, 256, -48},  {84, 246, -55},
                     {104, 250, -61}, {123, 266, -68}, {144, 292, -73}};
        auto rib = [&](int i, double t) {
            auto a = at(spine, i / 5.), b = tips[size_t(i)];
            auto p = mix(a, b, t) + P{-sin(t * pi) * (10 - i * 1.55), -sin(t * pi) * 9, 6 * sin(t * pi)};
            p.x *= s;
            return p;
        };
        for (int i = 0; i < 5; i++) {
            auto membrane = [&](double u, double t) {
                auto p = mix(rib(i, t), rib(i + 1, t), u);
                auto a = at(spine, (i + u) / 5.);
                a.x *= s;
                return p + (a - mix(rib(i, 0), rib(i + 1, 0), u)) * (1 - t) +
                       P{0, -(16 + i) * t * pow(sin(pi * u), .68), -6 * sin(pi * u) * sin(pi * t)};
            };
            grid(i % 2 ? wing : mid, 24, 36, membrane, false, s < 0);
            wire(dark, [&](double u) { return membrane(u, 1); }, .75);
            wire(silver, [&](double t) { return rib(i, t) + P{0, 0, 0, 2.36 - 1.85 * t}; }, 0);
            for (int j = 1; j < 6; j++)
                wire(silk, [&](double t) { return membrane(j / 6., t); }, .147);
        }
        wire(
            dark,
            [&](double t) {
                auto p = at(spine, t);
                p.x *= s;
                p.w = 4.6 * (1 - t) + .2;
                return p;
            },
            0, 72, 14);
        wire(
            silver,
            [&](double t) {
                auto p = at(spine, t);
                p.x *= s;
                return p + P{0, -1.5 * (1 - t), 3 * (1 - t), 2 * (1 - t)};
            },
            0, 72);
    }
}
void dragonTail() {
    Path c = {{0, 238, -15, 14},   {45, 263, -52, 19},    {88, 311, -72, 21},   {107, 375, -79, 19},
              {88, 427, -102, 15}, {21, 457, -121, 12},   {-73, 472, -116, 10}, {-136, 499, -85, 7},
              {-144, 525, -46, 5}, {-126, 533, -26, 3.4}, {-119, 520, -17, .04}};
    auto tail = [&](double u, double v, double extra = 0.) {
        auto p = at(c, v), t = (at(c, v + .001) - at(c, v - .001)).unit(), x = t.cross({0, 0, 1}).unit(),
             z = x.cross(t).unit();
        return p + (x * sin(tau * u) + z * cos(tau * u)) * (p.w + extra);
    };
    grid(low, 56, 170, [&](double u, double v) { return tail(u, v); });
    for (int i = 0; i < 60; i++)
        for (int j = 0; j < 13; j++) {
            double t = i / 62., a = (j + .5 * (i % 2)) / 13.;
            grid((i + j) % 4 ? hair : silk, 8, 6,
                 [&](double u, double v) {
                     double k = sin(u * pi);
                     return tail(a + (u - .5) * .082, t + (.4 * k + v * (.97 + .54 * k)) / 62.,
                                 .15 + 1.35 * k * v);
                 },
                 false);
        }
    for (int i = 0; i < 32; i++) {
        double t = i / 35.;
        auto a = tail(.25, t), b = tail(.25, t + .021);
        b = b + (b - at(c, t + .021)) * .39;
        a.w = 4.3 * (1 - t);
        b.w = .04;
        line(hair, {a, b});
    }
}
void exportMesh(std::filesystem::path dir) {
    std::ofstream obj(dir / "Lilac.obj"), mtl(dir / "Lilac.mtl");
    obj << "mtllib Lilac.mtl\n";
    U off = 1;
    for (auto &a : parts) {
        if (a.points.empty())
            continue;
        obj << "o " << a.name << "\nusemtl " << a.name << '\n';
        mtl << "newmtl " << a.name << "\nKd " << a.r << " " << a.g << " " << a.b << "\nPm " << a.m << "\nPr "
            << a.rough << "\n";
        for (auto p : a.points)
            obj << "v " << p.x * scale << " " << (545 + p.y) * scale << " " << p.z * scale << '\n';
        for (auto n : a.normals) {
            auto p = n.unit();
            obj << "vn " << p.x << " " << p.y << " " << p.z << '\n';
        }
        for (auto tri : a.faces) {
            obj << "f";
            for (auto i : tri)
                obj << " " << i + off << "//" << i + off;
            obj << '\n';
        }
        off += U(a.points.size());
    }
}
} // namespace
int main(int argc, char **argv) {
    std::filesystem::path dir = argc > 1 ? argv[1] : "output/lilac";
    std::filesystem::create_directories(dir);
    U h = argc > 2 ? U(std::stoul(argv[2])) : 960, spp = argc > 3 ? U(std::stoul(argv[3])) : 6;
    std::string mode = argc > 4 ? argv[4] : "front";
    bool detail = mode == "face" || mode == "angle";
    bool close = mode == "portrait" || detail;
    double angle = mode == "back"    ? pi + .12
                   : mode == "side"  ? 1.38
                   : mode == "angle" ? .46
                   : close           ? .019
                                     : .04;
    bool handView = mode == "hand" || mode == "left";
    bool upper = mode == "upper";
    if (handView)
        angle = mode == "hand" ? .044 : -.19;
    if (upper)
        angle = .075;
    face();
    mane();
    costume();
    wings();
    dragonTail();
    if (mode == "front")
        exportMesh(dir);
    int base = mat("obsidian", .038f, .028f, .076f, .33f, .26f);
    loft(base, {{0, 545, -28, 168, 168},
                {0, 546, -28, 168, 168},
                {0, 550, -28, 170, 170},
                {0, 558, -28, 164, 164},
                {0, 559, -28, 163, 163}});
    grid(
        base, 128, 2,
        [](double u, double v) { return P{168 * v * sin(tau * u), 545, -28 + 168 * v * cos(tau * u)}; }, true,
        true);
    for (double y : {546., 553.})
        ring(gold, {0, y, -28}, 169, 169, .83);
    ring(silver, {0, 544.6, -28}, 154, 154, .65);
    ArtStore art;
    double target = mode == "face" ? 79 : detail ? 72 : close ? 96 : 281, dist = close ? 3 : 7;
    if (handView) {
        target = 271;
        dist = 1.7;
    }
    if (upper) {
        target = 167;
        dist = 4;
    }
    double focusX = handView ? (mode == "hand" ? 79 : -74) * scale : 0.;
    double sx = sin(angle), cz = cos(angle);
    DrawRequest req{
        .width = close ? h * 4 / 5 : h * 2 / 3,
        .height = h,
        .art = &art,
        .camera = {.eyePositionMeters = {focusX + dist * sx,
                                         -target * scale + (close || handView || upper ? 0 : .35), dist * cz},
                   .targetPositionMeters = {focusX, -target * scale, 0},
                   .upDirection = {0, 1, 0},
                   .verticalFovDegrees = handView         ? 6.49
                                         : upper          ? 15.9
                                         : mode == "face" ? 7.86
                                         : detail         ? 9.63
                                         : close          ? 12.18
                                                          : 17.3},
        .rayTraceSamplesPerPixelOverride = spp,
        .rayTraceMaxTotalBouncesOverride = 4,
        .rayTraceDenoiseEnabledOverride = spp >= 24};
    size_t count = 0;
    for (auto &a : parts) {
        if (a.faces.empty())
            continue;
        bool mapped = a.name == "complexion" || a.name == "cornea";
        bool palm = a.name == "hands", bodySkin = palm || a.name == "porcelain";
        bool tissue = bodySkin || a.name == "complexion";
        U map = bodySkin ? skinMap(art, palm, false) : mapped ? paintMap(art, a.name == "cornea") : 0;
        U roughMap = bodySkin ? skinMap(art, palm, true) : 0;
        auto id = art.addOpenPbrMaterial({.baseColor = {a.r, a.g, a.b, 1},
                                          .metallic = a.m,
                                          .specularWeight = a.name == "cornea" ? .075f
                                                            : a.name == "lash" ? .09f
                                                                               : .5f,
                                          .roughness = bodySkin ? 1.f : a.rough,
                                          .coatWeight = a.name == "petal" ? .55f : 0.f,
                                          .coatRoughness = .21f,
                                          .subsurfaceWeight = tissue ? .086f : 0.f,
                                          .subsurfaceColor = {1, .66f, .53f},
                                          .subsurfaceRadius = .00082f,
                                          .subsurfaceRadiusScale = {1, .49f, .28f},
                                          .emissionLuminance = a.glow,
                                          .emissionColor = {a.r, a.g, a.b},
                                          .doubleSided = true,
                                          .baseColorMapId = map,
                                          .roughnessMapId = roughMap});
        MeshBuilder builder;
        std::vector<float> normals;
        for (auto p : a.points) {
            Point2d uv{p.x / 72 + .5, (-p.y - 40) / 72};
            if (bodySkin)
                uv = {std::abs(p.x) / 110, (-p.y - 74) / 460};
            if (palm) {
                P q = wristLocal({p.x, -p.y, p.z});
                uv = {(q.x + 17) / 32, (q.y + 8) / 48};
            }
            builder.addVertex({p.x * scale, p.y * scale, p.z * scale}, uv);
        }
        for (auto n : a.normals) {
            auto p = n.unit();
            normals.insert(normals.end(), {float(p.x), float(p.y), float(p.z)});
        }
        for (auto t : a.faces)
            builder.addTriangle(t[0], t[1], t[2]);
        req.items.push_back(
            {.geometry = builder.build().withMaterial(id), .customNormals = std::move(normals)});
        count += a.faces.size();
    }
    std::cerr << "Triangles " << count << "\n";
    std::vector<std::uint8_t> pixels;
    for (int y = 0; y < 1024; y++)
        for (int x = 0; x < 1024; x++) {
            double a = (x - 512.) / 245, b = (y - 510.) / 370, f = exp(-a * a - b * b);
            for (double col : {14 + 44 * f, 18 + 63 * f, 37 + 80 * f, 255.})
                pixels.push_back(std::uint8_t(col));
        }
    auto tex = art.addTextureRgba8({.width = 1024, .height = 1024, .rgba = std::move(pixels)});
    auto bg = art.addOpenPbrMaterial(
        {.baseWeight = 0, .specularWeight = 0, .emissionLuminance = 1, .emissiveMapId = tex});
    MeshBuilder plane;
    for (double i : {-1., 1.})
        for (double j : {-1., 1.})
            plane.addVertex({2 * i * cz - 1.65 * sx, -target * scale + 2 * j, -2 * i * sx - 1.65 * cz},
                            {.5 + .5 * i, .5 + .5 * j});
    plane.addQuad(0, 2, 3, 1);
    req.items.push_back({.geometry = plane.build().withMaterial(bg)});
    req.sceneSettings.environment.environmentIntensityScale = close ? .66f : .49f;
    req.sceneSettings.lights = {{.id = 1,
                                 .kind = LightKind::Area,
                                 .positionMeters = {-1.28, .65, 1.86},
                                 .travelDirection = {.5, -.55, -.76},
                                 .colorLinearRgb = {1, .86f, .79f},
                                 .intensityInSelectedUnit = 46,
                                 .areaSizeXyMeters = {1.6f, 1.65f}},
                                {.id = 2,
                                 .kind = LightKind::Area,
                                 .positionMeters = {1.53, -.61, 1.32},
                                 .travelDirection = {-.7, -.12, -.7},
                                 .colorLinearRgb = {.61f, .73f, 1},
                                 .intensityInSelectedUnit = 19,
                                 .areaSizeXyMeters = {1.3f, 2}},
                                {.id = 3,
                                 .kind = LightKind::Area,
                                 .positionMeters = {.73, .15, -1.18},
                                 .travelDirection = {-.4, -.6, .8},
                                 .colorLinearRgb = {.81f, .69f, 1},
                                 .intensityInSelectedUnit = 47,
                                 .areaSizeXyMeters = {1, 2},
                                 .visibleToCamera = false}};
    if (handView || upper) {
        req.sceneSettings.lights[0].intensityInSelectedUnit = 58;
        if (handView) {
            req.sceneSettings.lights[0].positionMeters = {-1.35, -.48, 1.36};
            req.sceneSettings.lights[0].travelDirection = {.78, -.16, -.62};
            req.sceneSettings.lights[0].areaSizeXyMeters = {.74f, 1.3f};
            req.sceneSettings.lights[0].intensityInSelectedUnit = 33;
        }
        req.sceneSettings.lights[1].intensityInSelectedUnit = 24;
        req.sceneSettings.lights[2].intensityInSelectedUnit = 51;
    }
    if (close) {
        req.sceneSettings.lights[0].intensityInSelectedUnit = 61;
        req.sceneSettings.lights[1].intensityInSelectedUnit = 23;
        req.sceneSettings.lights[2].intensityInSelectedUnit = 62;
        req.sceneSettings.lights.push_back({.id = 4,
                                            .kind = LightKind::Area,
                                            .positionMeters = {0, .12, 1.34},
                                            .travelDirection = {0, -.25, -1},
                                            .colorLinearRgb = {1, .87f, .85f},
                                            .intensityInSelectedUnit = 6.5,
                                            .areaSizeXyMeters = {1.1f, .65f},
                                            .visibleToCamera = false});
    }
    GraphicsHub hub({.enableValidation = true});
    hub.exportPng(hub.cmdDraw(req), (dir / (mode + ".png")).string());
}
