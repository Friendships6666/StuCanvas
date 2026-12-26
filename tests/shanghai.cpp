#include <algorithm>
#include <array>
#include <cairo/cairo.h>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
import stucanvas;
using namespace stucanvas::modeling;
using namespace stucanvas::art;
using namespace stucanvas::graphics;
namespace {
using namespace std;
using U = uint32_t;
constexpr double pi = 3.141592653589793;
mt19937 gen(101);
double rnd() { return double(gen()) / gen.max(); }
double randr(double a, double b) { return a + rnd() * (b - a); }
ArtStore art;
vector<DrawItem> items;
struct Tex {
    double w, h;
    int W, H;
    cairo_surface_t *surf;
    cairo_t *c;
    Tex(double x, double y, U col, double s = 3) : w(x), h(y), W(int(ceil(x * s))), H(int(ceil(y * s))) {
        surf = cairo_image_surface_create(CAIRO_FORMAT_RGB24, W, H);
        c = cairo_create(surf);
        cairo_scale(c, W / x, H / y);
        rect(0, 0, x, y, col);
    }
    ~Tex() {
        cairo_destroy(c);
        cairo_surface_destroy(surf);
    }
    void paint(U col, double a = 1) {
        cairo_set_source_rgba(c, (col >> 16) / 255., (col >> 8 & 255) / 255., (col & 255) / 255., a);
    }
    void rect(double x, double y, double dx, double dy, U col, double a = 1) {
        paint(col, a);
        cairo_rectangle(c, x, y, dx, dy);
        cairo_fill(c);
    }
    void line(double x, double y, double X, double Y, double d, U col, double a = 1) {
        paint(col, a);
        cairo_set_line_width(c, d);
        cairo_move_to(c, x, y);
        cairo_line_to(c, X, Y);
        cairo_stroke(c);
    }
    void glow(double x, double y, double r, U col, double a = 1, double ratio = 1) {
        cairo_save(c);
        cairo_translate(c, x, y);
        cairo_scale(c, r, ratio * r);
        auto p = cairo_pattern_create_radial(0, 0, 0, 0, 0, 1);
        for (double t : {0., .12, .32, .65, 1.})
            cairo_pattern_add_color_stop_rgba(p, t, (col >> 16) / 255., (col >> 8 & 255) / 255.,
                                              (col & 255) / 255., a * pow(1 - t, 3));
        cairo_set_source(c, p);
        cairo_rectangle(c, -1, -1, 2, 2);
        cairo_fill(c);
        cairo_pattern_destroy(p);
        cairo_restore(c);
    }
    void text(string str, double x, double y, double dx, double dy, U color, U halo) {
        cairo_save(c);
        cairo_select_font_face(c, "Noto Sans CJK SC", CAIRO_FONT_SLANT_NORMAL, CAIRO_FONT_WEIGHT_BOLD);
        cairo_set_font_size(c, 48);
        cairo_text_extents_t b;
        cairo_text_extents(c, str.c_str(), &b);
        cairo_translate(c, x, y);
        cairo_scale(c, dx / b.width, dy / b.height);
        cairo_move_to(c, -b.x_bearing, -b.y_bearing);
        cairo_text_path(c, str.c_str());
        for (double i : {36., 20., 10., 5., 2.}) {
            paint(halo, 0.075 + 0.55 / i);
            cairo_set_line_width(c, i);
            cairo_stroke_preserve(c);
        }
        paint(color);
        cairo_fill(c);
        cairo_restore(c);
    }
    U mat(float shine = 0, float diffuse = 0, float emission = 1, bool glass = false) {
        cairo_surface_flush(surf);
        auto data = reinterpret_cast<U *>(cairo_image_surface_get_data(surf));
        vector<uint8_t> p;
        p.reserve(size_t(W * H * 4));
        for (int i = 0; i < W * H; ++i) {
            U k = data[i];
            for (int n : {16, 8, 0})
                p.push_back(uint8_t(k >> n));
            p.push_back(255);
        }
        U id = art.addTextureRgba8({.width = U(W),
                                    .height = U(H),
                                    .rgba = std::move(p),
                                    .wrapU = TextureWrap::ClampToEdge,
                                    .wrapV = TextureWrap::ClampToEdge});
        return art.addOpenPbrMaterial({.baseColor = {.34f, .39f, .47f, 1},
                                       .baseWeight = diffuse,
                                       .specularWeight = shine,
                                       .roughness = glass ? .048f : .29f,
                                       .ior = glass ? 1.59f : 1.5f,
                                       .coatWeight = glass ? .45f : 0.f,
                                       .coatRoughness = .11f,
                                       .emissionLuminance = emission,
                                       .emissiveMapId = id});
    }
};
struct P {
    double x, y, z;
};
double sy = std::sqrt(1.01);
P pos(double x, double y, double z) { return {x - 456, (510 - y) * sy + z * .1, z}; }
struct Geo {
    vector<double> v;
    vector<U> f;
    vector<float> uv;
    void vertex(P p, double u, double t) {
        v.insert(v.end(), {p.x, p.y, p.z});
        uv.insert(uv.end(), {float(u), float(t)});
    }
    void quad(P a, P b, P c, P d, double l = 0, double t = 0, double r = 1, double bot = 1) {
        U k = U(v.size() / 3);
        vertex(a, l, t);
        vertex(b, l, bot);
        vertex(c, r, bot);
        vertex(d, r, t);
        f.insert(f.end(), {k, k + 1, k + 2, k, k + 2, k + 3});
    }
    void panel(double x, double y, double z, double w, double h) {
        quad(pos(x, y, z), pos(x, y + h, z), pos(x + w, y + h, z), pos(x + w, y, z));
    }
    void send(U id) {
        if (v.empty())
            return;
        items.push_back({.geometry = Mesh3d::fromRaw(std::move(v), std::move(f)).withMaterial(id),
                         .customUvs = std::move(uv)});
        v.clear();
        f.clear();
        uv.clear();
    }
};
void panel(Tex &t, double x, double y, double z, float shine = 0) {
    Geo g;
    g.panel(x, y, z, t.w, t.h);
    g.send(t.mat(shine));
}
U mix(U a, U b, double t) {
    U col = 0;
    for (int i : {16, 8, 0})
        col |= U(clamp((a >> i & 255) * (1 - t) + (b >> i & 255) * t, 0., 255.)) << i;
    return col;
}
// Quadrants of the night atlas, with a small guard band at the borders.
enum class Surface { Skyline, Concrete, Offices, Metal };
struct Atlas {
    cairo_surface_t *image;
    int size, stride;
    const U *pixels;
    Atlas() {
        auto path = filesystem::path(__FILE__).parent_path() / "assets/shanghai/night.png";
        image = cairo_image_surface_create_from_png(path.c_str());
        if (cairo_surface_status(image) != CAIRO_STATUS_SUCCESS) {
            cairo_surface_destroy(image);
            throw runtime_error("Cannot load " + path.string());
        }
        size = cairo_image_surface_get_width(image) / 2;
        stride = cairo_image_surface_get_stride(image) / 4;
        pixels = reinterpret_cast<const U *>(cairo_image_surface_get_data(image));
    }
    ~Atlas() { cairo_surface_destroy(image); }
    U sample(Surface surface, double u, double v) const {
        auto mirror = [](double q) { return abs(q - 2 * floor((q + 1) * .5)); };
        double x = 3 + mirror(u) * (size - 7), y = 3 + mirror(v) * (size - 7);
        int i = int(x), j = int(y);
        auto p = pixels + (int(surface) % 2) * size + i + stride * ((int(surface) / 2) * size + j);
        return mix(mix(p[0], p[1], x - i), mix(p[stride], p[stride + 1], x - i), y - j);
    }
};
const Atlas &nightAtlas() {
    static const Atlas atlas;
    return atlas;
}
template <class F> void mapSurface(Tex &t, F shader) {
    const auto &atlas = nightAtlas();
    cairo_surface_flush(t.surf);
    auto data = reinterpret_cast<U *>(cairo_image_surface_get_data(t.surf));
    for (int j = 0; j < t.H; j++)
        for (int i = 0; i < t.W; i++) {
            U &px = data[j * t.W + i];
            px = shader(atlas, px, (i + .5) * t.w / t.W, (j + .5) * t.h / t.H);
        }
    cairo_surface_mark_dirty(t.surf);
}
void relief(Tex &t, Surface surface, double scale, double strength, double offset = 0) {
    mapSurface(t, [=](const Atlas &a, U px, double x, double y) {
        double u = x / scale + offset, v = y / scale + offset * .57;
        auto gray = [&](double s) { return double((a.sample(surface, s, v) >> 8) & 255); };
        double value = gray(u), slope = value - gray(u + .002);
        double k = 1 + strength * ((value - (surface == Surface::Metal ? 152 : 149)) * .006 + slope * .006);
        U result = 0;
        for (int bit : {16, 8, 0})
            result |= U(clamp(((px >> bit) & 255) * k, 0., 255.)) << bit;
        return result;
    });
}
void mirrorCity(Tex &t) {
    mapSurface(t, [](const Atlas &a, U px, double x, double y) {
        double row = floor((y - 4) / 21), v = (y - 4) / 21 - row;
        double q = x / 25 - row * .5;
        double col = floor(q - .5 * v);
        bool inverted = q - col > 1 - .5 * v;
        double angle = (x - 450) * pi / 450;
        double variation = sin(col * 37 + row * 13 + (inverted ? 5 : 0));
        double u = .68 + .245 * sin(angle * 2.15 + .17) + .019 * variation;
        double h = (y - 82) / 142 + .075 * sin(angle * 3) + .041 * variation + .055 * cos(col * 7 + row);
        U city = a.sample(Surface::Skyline, u, h);
        double mask = clamp((y - 66) / 60, 0., 1.) * clamp((233 - y) / 34, 0., 1.);
        double weight = mask * (.13 + .07 * variation);
        U result = 0;
        for (int bit : {16, 8, 0}) {
            double c = (px >> bit) & 255;
            double spec = max(0., double((city >> bit) & 255) - 18.);
            result |= U(min(255., c + spec * weight * (1 - c / 255.))) << bit;
        }
        return result;
    });
}
// Align photographed window rows to the floor slabs. Vary the crop per storey.
void glazing(Tex &t, double floorH, double start, double amount) {
    mapSurface(t, [=](const Atlas &a, U px, double x, double y) {
        if (y < start)
            return px;
        double f = (y - 1) / floorH, r = floor(f);
        double u = x / (floorH * 13) + sin(r * 34) * .45;
        double v = .066 + (f - r + fmod(7 * r, 11.)) * .079;
        return mix(px, a.sample(Surface::Offices, u, v), amount);
    });
}

U lamp() {
    double p = rnd();
    return p < .38 ? 0xffcc83 : p < .56 ? 0xffebbe : p < .82 ? 0xbeedff : p < .96 ? 0x73a9cd : 0xff804c;
}
U solid(U color) {
    Tex t(2, 2, color);
    return t.mat();
}
void city() {
    Tex sky(760, 1010, 0x082740, 2);
    sky.glow(440, 310, 780, 0x185276, .89);
    sky.glow(325, 510, 550, 0x968487, .75, 1.2);
    sky.glow(495, 170, 95, 0x538bab, .3);
    for (int i = 0; i < 3400; i++) {
        double x = rnd() * 760, y = 165 + pow(rnd(), .56) * 330 + 15 * sin(x / 40);
        sky.glow(x, y, randr(.9, 5), lamp(), randr(.1, .7));
    }
    for (int layer = 0; layer < 6; layer++) {
        for (double x = -20; x < 760;) {
            double w = randr(6, 17) + layer * 3, y = 210 + layer * 45 + rnd() * 115 + 20 * cos(x * .03 + layer);
            U a = mix(0x234560, 0x10253b, .14 * layer + rnd() * .23);
            sky.rect(x, y, w, 350, a, .33);
            sky.rect(x, y, w * .26, 350, 0x04162b, .06);
            double d = 1.6 + layer * .45;
            for (double j = y + 2; j < y + 155; j += d) {
                double prob = rnd() * .38;
                for (double k = x + 1; k < x + w - 1; k += d * .7)
                    if (rnd() < prob)
                        sky.rect(k, j, d * .45, d * .41, lamp(), randr(.04, .28) + layer * .02);
            }
            if (rnd() < .47)
                sky.rect(x, y, w, 1, lamp(), .3);
            if (rnd() < .16)
                sky.glow(x, y, 5, 0xff493a, .75);
            x += w * .88;
        }
    }
    sky.glow(280, 390, 620, 0x3b5d80, .55);
    panel(sky, 76, 5, -3600);
    // Orthographic view down onto the river, with streaks from the quay.
    Tex water(780, 260, 0x041324, 3);
    for (int i = 0; i < 62000; i++) {
        double x = rnd() * 780, y = rnd() * 260;
        double br = .055 + .8 * exp(-pow((x - 57 - randr(-15, 15)) / 25, 2) - pow((y - 139) / 37, 2));
        water.rect(x, y, randr(.2, 10), randr(.13, .9), rnd() < .8 ? 0xa0cac3 : 0x154a7c, rnd() * br * .48);
    }
    for (int j = 0; j < 2; j++) {
        double x = j ? 36 : 67, y = j ? 173 : 118;
        for (int i = 0; i < 2400; i++)
            water.rect(x + randr(-40, 40) + randr(-13, 13), y + rnd() * 54, randr(.2, 6), .6,
                       j ? 0x9567ff : 0xffebb3, rnd() * .19);
    }
    {
        auto saved = gen;

        // Broken reflections and twin propeller wakes.
        for (int j = 0; j < 2; j++) {
            double bx = j ? 36 : 64, by = j ? 197 : 144;
            for (int i = 0; i < 6200; i++) {
                double d = pow(rnd(), 1.7), y = by + d * 54, u = randr(-1, 1),
                       x = bx + (26 + 11 * d) * u + sin(y * .39) * 4;
                water.rect(x, y, randr(.3, 6), randr(.18, .65),
                           j ? (i % 4 ? 0x4154ff : 0xc755ff) : (i % 4 ? 0x64a99e : 0xffedc4),
                           pow(rnd(), 2) * (.38 - .29 * d));
            }
            for (int i = 0; i < 1500; i++) {
                double u = rnd() * 67;
                water.rect(bx + 21 + u, by - 5 + u * .27 + sin(u * .3) + randr(-1, 1) * (1 + u * .08),
                           rnd() * 3, .37, 0x8ecbc4, rnd() * .32 * (1 - u / 72));
            }
        }

        gen = saved;
    }
    Geo g;
    g.quad(pos(66, 740, -1330), pos(66, 1010, 431), pos(254, 1010, 431), pos(254, 740, -1330), 0, 0, .245, 1);
    g.send(water.mat(.025f));
    for (int j = 0; j < 2; j++) {
        Tex boat(85, 32, 0x092334, 4);
        for (int i = 0; i < 3; ++i) {
            double l = 4 + i * 7;
            boat.rect(l, 23 - 8 * i, 85 - 2 * l, 2, j ? 0x8178ff : 0xeffff3);
            for (double x = l; x < 84 - l; x += 4)
                boat.rect(x, 26 - 8 * i, 2, 3, lamp(), rnd());
        }
        {
            auto saved = gen;

            for (int k = 0; k < 3; k++)
                for (int i = 4; i < 84; i += 2) {
                    boat.rect(i, 5 + k * 8, .32, 2, 0xe9ffff, .69);
                    boat.rect(i, 9 + k * 8, 1, .46, 0xffd689, rnd());
                }
            boat.rect(18, 2, 42, 3, 0x596765);
            boat.rect(20, 1, 37, .7, 0xfff3d7);
            boat.glow(75, 19, 6, 0xff5228);
            boat.glow(8, 19, 5, 0x37ffff);

            gen = saved;
        }
        boat.glow(42, 19, 48, j ? 0x6943ff : 0xb8fff0, .4, .59);
        double bx = j ? 50 : 85, by = j ? 904 : 847, bz = j ? 480 : -45;
        Geo hull;
        hull.quad(pos(bx, by, bz), pos(bx + 5, by + 31, bz), pos(bx + 62, by + 43, bz + 13),
                  pos(bx + 68, by + 9, bz + 13), 0, 0, .8, 1);
        hull.quad(pos(bx + 68, by + 9, bz + 13), pos(bx + 62, by + 43, bz + 13), pos(bx + 81, by + 36, bz),
                  pos(bx + 85, by + 4, bz), .8, 0, 1, 1);
        hull.send(boat.mat());
    }
}
// Curtain wall under varying office and mechanical-floor lighting
void offices(Tex &t, double pitch, double level, double occupancy, U glass) {
    t.rect(0, 0, t.w, t.h, glass);
    for (double x = 0; x < t.w; x += pitch) {
        t.rect(x, 0, pitch, t.h, rnd() < .52 ? 0x00020d : 0x629bad, randr(.025, .175));
        t.rect(x, 0, .4, t.h, 0xa2bdc8, .15);
    }
    for (double y = 1; y < t.h; y += level) {
        U light = lamp();
        double br = rnd(), run = 0;
        t.rect(0, y, t.w, level * .2, 0x010714, .39);
        t.rect(0, y, t.w, .42, 0x8fabbb, .13);
        for (double x = .5; x < t.w; x += pitch) {
            if (rnd() < .25) {
                run = rnd();
                light = lamp();
            }
            double b = (run < occupancy && br > .2) ? randr(.28, .94) * br : randr(.002, .093);
            if (rnd() < .12)
                b *= .09;
            t.rect(x, y + level * .25, pitch - .65, level * .59, light, b * .75);
            t.rect(x, y + level * .29, pitch - .7, level * .2, light, b);
            if (b > .25) {
                {
                    auto saved = gen;

                    // Blind slats, ceiling lights, desks and partitions.
                    double blind = randr(0, .35) * level;
                    t.rect(x, y + level * .22, pitch - .48, blind, 0x142330, .39);
                    for (double v = 0; v < blind; v += .62)
                        t.rect(x, y + level * .22 + v, pitch - .55, .18, light, .42);
                    t.rect(x + .3, y + level * .31, pitch * .57, .39, 0xffffeb, .85);
                    t.rect(x + .16, y + level * .57, pitch * .32, level * .14, 0x06111a, .7);
                    if (rnd() < .28)
                        t.rect(x + .25, y + level * .59, pitch * .24, .47, 0x9ddeff, .91);
                    if (rnd() < .32)
                        t.rect(x + .27, y + level * .29, .52, level * .55, 0x161e27, .83);

                    gen = saved;
                }
                t.rect(x + pitch * .45, y + level * .25, .38, level * .6, 0x061229, .5);
                t.rect(x, y + level * .68, pitch * rnd(), level * .18, 0x152328, .7);
            }
        }
    }
}
// Rooms span adjacent panes. Draw the interior first, then glazing and exterior frames.
void suites(Tex &t, double pitch, double level, double start, double occupancy, U glass) {
    auto saved = gen;
    for (double y = 1; y < t.h; y += level) {
        if (y < start)
            continue;
        bool plant = int((y - 1) / level) % 13 == 8;
        double top = y + level * .18, h = level * .73;
        double active = occupancy * randr(.32, 1.68);
        t.rect(0, y, t.w, level, glass, .74);
        for (double x = 0; x < t.w;) {
            int bays = int(randr(2, 8));
            double w = pitch * bays;
            bool meeting = bays >= 4 && rnd() < .31;
            U c = rnd() < .48 ? 0xffdfa3 : (rnd() < .52 ? 0xeafaff : 0x95cee4);
            if (rnd() < .14)
                c = 0xffae69;
            double power = rnd() < active ? randr(.47, 1.) : randr(.018, .12);
            if (plant)
                power *= .22;
            t.rect(x, top, w, h, c, .39 * power);
            t.rect(x, top, w, h * .28, c, .59 * power);
            t.rect(x, top + h * .28, w, h * .045, 0x172c37, .49);
            t.rect(x, top + h * .74, w, h * .26, 0x07151d, .68);
            for (int i = 0; i < bays; i++) {
                double u = x + i * pitch;
                if (power > .31) {
                    double d = randr(.3, .87) * pitch;
                    t.glow(u + d, top + .25 * h, 1.18 * pitch, c, power * .62, 1.4);
                    t.rect(u + .55, top + h * .1, pitch * randr(.38, .8), .56, 0xfffefa, power);
                    if (i % 2 == 0)
                        t.line(u + .24, top + h * .28, u + pitch * .48, top, .36, 0xfff9dc, power * .8);
                    // Recessed door frames, desks, monitors, chair backs and task lamps
                    if (meeting) {
                        t.rect(u, top + .7 * h, pitch, .55, 0x091825, .88);
                        t.rect(u + pitch * .31, top + .61 * h, pitch * .4, .38 * h, 0x101826, .8);
                        if (i == 1 || i == 2) {
                            t.rect(u, top + .31 * h, pitch, h * .27, 0x0c2939, .81);
                            t.rect(u, top + .34 * h, pitch, h * .2, 0x91cdff, power * .64);
                        }
                    } else if (i == 0 || rnd() < .2) {
                        t.rect(u + .3, top + .27 * h, pitch * .76, h * .71, 0x102234, .57);
                        t.rect(u + .58, top + .31 * h, pitch * .55, h * .61, c, power * .6);
                    } else {
                        double desk = top + randr(.64, .79) * h;
                        t.rect(u, desk, pitch, .44, 0x0b1922, .88);
                        t.rect(u + d - 1, desk - h * .19, 1.83, h * .16, 0x091520, .86);
                        if (rnd() < .42)
                            t.rect(u + d - .82, desk - h * .18, 1.39, h * .115, 0xacf3ff, .89);
                        t.rect(u + randr(.15, .54) * pitch, desk - .37, 1.6, 1.96, 0x09151c, .83);
                        if (rnd() < .24) {
                            t.glow(u + .8, desk - .87, 2.8, 0xffc268, .94);
                            t.rect(u + .36, desk - 1, .86, .46, 0xfffcd9);
                        }
                    }
                    if (rnd() < (meeting ? .11 : .33)) {
                        double drop = h * randr(.22, .92);
                        t.rect(u, top, pitch, drop, 0x202b31, .65);
                        for (double v = .3; v < drop; v += .67)
                            t.rect(u, top + v, pitch, .21, c, .65 * power);
                    }
                } else if (rnd() < .14) {
                    t.rect(u + .61, top + h * .6, 1.1, .46, 0x99dfff, randr(.27, .88));
                }
                if (plant)
                    for (double v = .3; v < h; v += .78)
                        t.rect(u, top + v, pitch, .38, 0x000b18, .79);
                t.rect(u, top, pitch, h, 0x00142a, randr(.03, .28));
                t.rect(u, top, .43, h, 0x03101a, .88);
                t.rect(u + .42, top, .23, h, 0x9ec0cf, .32);
            }
            if (power > .63)
                t.glow(x + w * .5, top + h * .37, w * .94, c, .28, .63);
            x += w;
        }
        t.rect(0, y, t.w, level * .13, 0x020913, .56);
        t.rect(0, top - .38, t.w, .38, 0x63869c, .45);
        t.rect(0, top + h, t.w, .34, 0xa4bbbf, .27);
    }
    glazing(t, level, start, .30);
    gen = saved;
}

void block(double x, double y, double z, double w, double h, double side, double floorH, U glass, double occ,
           double fog, int style = 0) {
    Tex t(w, h, glass, w > 70 ? 3 : 1.6);
    offices(t, floorH * .48, floorH, occ, glass);
    if (fog < .35 && floorH >= 6)
        suites(t, floorH * .48, floorH, 0, occ + .09, glass);
    double d = w - side;
    auto state = gen;
    // Rooftop lift housings, aerials, marker lights, louvres
    Geo roof, caps, vents, beacon;
    for (int j = 0; j < int(w / 11); ++j) {
        double rx = x + randr(.1, .85) * w, height = randr(2, 8);
        double span = randr(2, 8), top = y - height, frontZ = z - 2 - j;
        roof.panel(rx, top, frontZ, span, height + 1);
        double edge = rx + span;
        caps.quad(pos(rx + 2, top - .8, frontZ - 8), pos(rx, top, frontZ), pos(edge, top, frontZ),
                  pos(edge + 2, top - .8, frontZ - 8));
        vents.quad(pos(edge, top, frontZ), pos(edge, y + 1, frontZ), pos(edge + 2, y + .2, frontZ - 8),
                   pos(edge + 2, top - .8, frontZ - 8));
        for (double yy = top + .9; yy < y - 1; yy += .85)
            vents.panel(rx + .4, yy, frontZ + .1, span - .8, .36);
        if (rnd() < .15) {
            roof.panel(rx + 1, top - 10, frontZ, .46, 11);
            caps.panel(rx - .1, top - 6, frontZ + .2, 2.6, .35);
            if (j % 2 == 0)
                beacon.panel(rx + .8, top - 10.4, frontZ + .2, .9, .95);
        }
    }
    roof.send(solid(mix(0x173347, 0x305372, fog)));
    caps.send(solid(mix(0x436172, 0x305372, fog)));
    vents.send(solid(mix(0x061421, 0x305372, fog)));
    beacon.send(solid(mix(0xff5139, 0x745163, fog)));
    for (int i = 0; i < 16; i++) {
        double wx = randr(0, d), wy = randr(4, h);
        t.rect(wx, wy, randr(.35, 4), randr(7, 62), lamp(), randr(.016, .073));
    }
    for (int i = 0; i < 8; ++i) {
        double wy = floor(randr(0, h) / floorH) * floorH;
        if (rnd() < .36)
            t.rect(0, wy, w, floorH * .7, 0x061320, .83);
        else
            t.rect(0, wy, d, 1, lamp(), rnd() * .26);
    }
    gen = state;
    if (style == 1 || style == 2) {
        for (double i = 1; i < w; i += style == 1 ? 3 : 5) {
            t.rect(i, 0, .8, h, style == 1 ? 0x57829a : 0xdad3b7, randr(.15, .36));
        }
    }
    if (style == 3)
        for (double i = 1; i < 100; i += 3)
            t.rect(0, i, w, 1, 0xefd09b, .25);
    t.rect(d, 0, side, h, 0x030916, .39);
    t.rect(0, 0, w, 3, 0x142031);
    t.rect(0, 0, w, .6, 0x76a0ad, .5);
    if (rnd() < .64) {
        t.rect(0, 2, w, 1, lamp(), .62);
        t.glow(2, 2, 5, 0xff542b);
    }
    t.rect(0, 0, w, h, 0x345169, fog);
    t.glow(w * .48, 0, w * 1.4, 0x7890a7, .12, 2);
    Geo g;
    double dz = side * .135;
    g.quad(pos(x, y, z), pos(x, y + h, z), pos(x + d, y + dz + h, z + 10 * dz), pos(x + d, y + dz, z + 10 * dz),
           0, 0, d / w, 1);
    g.quad(pos(x + d, y + dz, z + 10 * dz), pos(x + d, y + dz + h, z + 10 * dz),
           pos(x + w, y + h - dz, z - 10 * dz), pos(x + w, y - dz, z - 10 * dz), d / w, 0, 1, 1);
    g.send(t.mat(.28f, .19f, .95f));
    g.quad(pos(x + side, y - 2 * dz, z - 20 * dz), pos(x, y, z), pos(x + d, y + dz, z + 10 * dz),
           pos(x + w, y - dz, z - 10 * dz));
    g.send(solid(mix(0x0b1824, 0x34506a, fog)));
    // Recessed penthouses with alternating lantern crowns and stepped terraces.
    int kind = int(x * 11 + y * 7) % 5;
    if (w > 46 && kind != 0) {
        Geo terrace, fascia, louvers;
        int levels = kind == 1 ? 3 : kind == 2 ? 2 : 1;
        double base = y - dz * .6;
        for (int n = 0; n < levels; n++) {
            double left = x + w * (.12 + .09 * n), width = w * (.74 - .18 * n);
            double depth = z - 12 - 6 * n, hi = (kind == 4 ? 1.9 : 1.15) * floorH;
            double top = base - hi;
            fascia.panel(left, top, depth, width, hi + 1);
            terrace.quad(pos(left + 4, top - 1.7, depth - 17), pos(left, top, depth),
                         pos(left + width, top, depth), pos(left + width + 4, top - 1.7, depth - 17));
            fascia.quad(pos(left + width, top, depth), pos(left + width, base + 1, depth),
                        pos(left + width + 4, base - .7, depth - 17),
                        pos(left + width + 4, top - 1.7, depth - 17));
            for (double i = 1; i < width - 1; i += 2.5)
                louvers.panel(left + i, top + 1, depth + .3, .53, hi - 1.4);
            terrace.panel(left - .3, top, depth + .6, width + .6, .56);
            base = top;
        }
        fascia.send(solid(mix(0x071425, 0x36506a, fog)));
        terrace.send(solid(mix(0x435966, 0x29485d, fog)));
        louvers.send(solid(mix(kind == 4 ? 0xf4ba76 : 0x57748a, 0x29465e, fog)));
    }
    if (fog < .37) {
        Geo fins, sills;
        auto face = [&](double u, double v, double projection) {
            double f = u <= d ? u / d : 1 - 2 * (u - d) / side;
            return pos(x + u, y + v + dz * f, z + 10 * dz * f + projection);
        };
        for (double u = 0; u < w; u += floorH * (kind == 2 ? .48 : .96)) {
            double p = kind == 2 ? 1.7 : .85;
            fins.quad(face(u, 0, 0), face(u, h, 0), face(u + .28, h, p), face(u + .28, 0, p));
        }
        for (double v = floorH; v < h; v += floorH) {
            double p = int(v / floorH) % 6 == 0 ? 2.8 : .81;
            for (auto [l, r] : {pair{0., d}, pair{d, w}}) {
                sills.quad(face(l, v, 0), face(l, v + .35, p), face(r, v + .35, p), face(r, v, 0));
                fins.quad(face(l, v + .35, p), face(l, v + .56, p), face(r, v + .56, p), face(r, v + .35, p));
            }
        }
        fins.send(solid(mix(0x0c1c2a, 0x354958, fog)));
        sills.send(solid(mix(0x365164, 0x243e52, fog)));
    }
}
void background() {
    city();
    for (int j = 0; j < 3; j++)
        for (double x = 44; x < 832;) {
            double w = randr(32, 80), y = randr(342, 466) + 88 * j;
            block(x, y, -2700 + 500 * j, w, 735 - y, w * randr(.17, .36), randr(4, 7), 0x071c2f, .29,
                  .65 - j * .16, int(rnd() * 4));
            x += w * .94;
        }
    // Slender gold-lit stepped building and a distant cable-stayed bridge
    block(462, 488, -1580, 80, 224, 14, 7, 0x54402c, .5, .35, 3);
    block(480, 262, -1650, 61, 244, 10, 6, 0x112136, .19, .35, 1);
    Geo cables;
    for (double x : {113., 610.}) {
        for (double s : {-1., 1.})
            for (int i = 0; i < 14; ++i) {
                double y = 368 + i * 4, xx = x + s * (126 - i * 6);
                cables.quad(pos(x, y, -1470), pos(x, y + .56, -1470), pos(xx, 478, -1470),
                            pos(xx, 477.4, -1470));
            }
        Tex leg(32, 135, 0x223952);
        for (int i : {1, 20}) {
            leg.rect(i, 2, 8, 112, 0x837763);
            leg.rect(i + 1, 2, 3, 110, 0xf9dd98);
            leg.glow(i + 5, 40, 26, 0xffcb77, .32, 4);
        }
        for (int j = 0; j < 2; j++) {
            double a = x + (j ? 5 : -14);
            Geo pylon;
            pylon.quad(pos(a, 347, -1460), pos(a - 3, 479, -1460), pos(a + 12, 479, -1460),
                       pos(a + 7, 347, -1460), j ? .64 : .03, 0, j ? .93 : .31, 1);
            pylon.send(leg.mat());
        }
    }
    cables.panel(65, 477, -1472, 790, 2);
    cables.send(solid(0x485569));
    for (int i = 0; i < 16; i++) {
        double x = 57 + i * 51, y = randr(465, 659);
        block(x, y, -1320 + i * 11, randr(49, 86), 835 - y, 16, randr(6, 9), 0x071828, .3, .18 + randr(0, .15),
              int(4 * rnd()));
    }
    block(100, 663, -650, 131, 188, 32, 11, 0x071721, .44, .09);
    block(338, 485, -805, 108, 304, 17, 8, 0x102333, .5, .26);
    block(650, 477, -775, 102, 385, 31, 9, 0x061827, .22, .23);
    block(749, 656, -611, 82, 278, 16, 10, 0x111626, .48, .15);
}
// Vertical ruled curtain with a gently curved front and return on the east.
void front(Tex &t, double x, double y, double z, double bend, double pitch, double start, double level,
           U metal = 0x365463) {
    Geo g;
    auto p = [&](double u, double v) {
        double a = 2 * u - 1;
        return pos(x + u * t.w, y + v * t.h - bend * a * a, z - bend * 10 * a * a);
    };
    for (int i = 0; i < 60; i++) {
        double u = i / 60., r = (i + 1) / 60.;
        g.quad(p(u, 0), p(u, 1), p(r, 1), p(r, 0), u, 0, r, 1);
    }
    g.send(t.mat(.42f, .16f, .95f));
    // Projecting aluminium fins follow the curved skin.
    if (pitch > 0 && level > 0) {
        Geo edge, shade;
        for (double dx = pitch; dx < t.w; dx += pitch) {
            P a = p(dx / t.w, start / t.h), b = p(dx / t.w, 1);
            P c = b, d = a;
            c.z += 1.4;
            d.z += 1.4;
            c.x += .26;
            d.x += .26;
            shade.quad(a, b, c, d);
            P e = c, f = d;
            e.x += .19;
            f.x += .19;
            edge.quad(d, c, e, f);
        }
        // Steel spandrels and the upper and lower reveals of the window bays.
        for (double v = 1 + level * ceil((start - 1) / level); level > 0 && v < t.h; v += level) {
            for (int i = 0; i < 60; i++) {
                double left = i / 60., right = (i + 1) / 60.;
                P a = p(left, v / t.h), b = p(right, v / t.h), c = a, d = b;
                c.z += 1.44;
                d.z += 1.44;
                edge.quad(a, c, d, b);
                P e = c, f = d;
                e.y -= .56;
                f.y -= .56;
                shade.quad(c, e, f, d);
                e.z -= 1.44;
                f.z -= 1.44;
                e.y -= .38;
                f.y -= .38;
                shade.quad(c, e, f, d);
            }
        }
        shade.send(solid(0x091823));
        edge.send(solid(metal));
    }
    auto end = [&](double u) {
        auto a = p(u, 0);
        a.z -= 50;
        return a;
    };
    g.quad(end(0), p(0, 0), p(1, 0), end(1));
    for (int i = 0; i < 60; i++) {
        double u = i / 60., r = (i + 1) / 60.;
        g.quad(p(u, 0), p(r, 0), p(1, 0), p(1, 0));
    }
    g.send(solid(0x102730));
}
// Light from neighboring signs broken into vertically offset curtain-wall reflections.
void spill(Tex &t, double x, double y, double pitch, double radius, U color, double strength) {
    auto saved = gen;
    t.glow(x, y, radius, color, strength * .58, 1.38);
    for (double u = 0; u < t.w; u += pitch) {
        double k = 1 - abs(u - x) / radius;
        if (k <= 0)
            continue;
        double v = y + randr(-7, 7) + sin(u * .14) * 6;
        t.glow(u + pitch * .5, v, pitch * .91, color, strength * k * randr(.38, 1.), randr(6, 16));
        for (int i = 0; i < 5; i++)
            t.rect(u + .6, v + randr(-16, 16), pitch * randr(.14, .76), randr(.4, 2.3), color,
                   k * strength * rnd());
    }
    gen = saved;
}

void buildings() {
    // Tall blue ribbed glass slab
    Tex slab(118, 508, 0x072841);
    offices(slab, 3.3, 6, .033, 0x05203b);
    suites(slab, 3.3, 6, 154, .16, 0x05203b);
    for (double i = 0; i < 118; i += 3.2) {
        slab.rect(i, 0, .92, 508, 0x57829a, randr(.14, .44));
        slab.rect(i + 1, 0, 1., 508, 0x0c233e, .7);
    }
    slab.rect(61, 0, 27, 508, 0x051c2f, .88);
    for (int i = 0; i < 75; i++)
        slab.rect(64, i * 7, 21, 1, 0x41627b, .27);
    slab.rect(0, 0, 118, 508, 0x14314f, .58);
    slab.rect(0, 117, 118, 33, 0x0c2339, .5);
    for (int i = 0; i < 29; i++)
        slab.rect(i * 4, 149, 3.6, 4, lamp(), randr(.28, .9));
    for (double i : {52., 101.}) {
        slab.glow(i, 10, 36, 0x71cdff, .7);
        slab.text("IFC", i - 10, 6, 19, 7, 0xffffff, 0x9ae6ff);
    }
    {
        auto saved = gen;

        for (int i = 0; i < 72; i++) {
            double v = i * 7;
            slab.rect(76, v, 6, .63, 0x829cb8, .34);
            slab.rect(83, v, 1.2, 5.7, 0x010e24, .67);
            if (rnd() < .19)
                slab.rect(68, v, randr(2, 7), 1.42, 0xfdd3a0, rnd() * .52);
        }
        for (int j = 0; j < 112; j++)
            slab.rect(rnd() * 116, randr(20, 430), randr(.3, 2.1), randr(9, 87), 0x5783a6, rnd() * .13);

        gen = saved;
    }
    spill(slab, 40, 151, 3.3, 76, 0xffc483, .32);
    front(slab, 505, 164, -1030, 1, 3.3, 154, 6);
    Tex ribs(57, 130, 0x102d46);
    for (int i = 0; i < 19; i++)
        ribs.rect(i * 3, 0, .75, 130, 0x315479, .65);
    ribs.glow(39, 6, 36, 0x498ace, .55);
    ribs.text("SH", 34, 4, 17, 6, 0xffffff, 0xb2d9ff);
    panel(ribs, 515, 161, -1010);
    Tex crown(45, 20, 0x28353a);
    for (int i = 0; i < 11; i++)
        crown.rect(4 * i, 1, 1.8, 18, 0xffce84, .55);
    crown.glow(18, 18, 37, 0xffd29c, .56);
    panel(crown, 481, 262, -1610);
    Tex strips(40, 69, 0x413c35);
    for (int i = 0; i < 9; i++)
        strips.rect(i * 4.7, 0, 1.95, 68, 0xe1c395, .76);
    panel(strips, 465, 488, -1200);
    Tex spire(69, 16, 0x5b4c39);
    spire.glow(33, 12, 54, 0xffeeb9, 1, .53);
    for (int i = 0; i < 15; i++)
        spire.rect(3 + i * 4.3, 2, 1.6, 11, 0xffedbd, .67);
    Geo marquee;
    marquee.quad(pos(372, 636, -404), pos(387, 652, -388), pos(429, 652, -388), pos(444, 636, -404));
    marquee.send(spire.mat());
    block(475, 568, -893, 94, 201, 19, 8, 0x12212a, .4, .15);
    block(556, 577, -874, 82, 180, 12, 7, 0x11283a, .32, .16);
    Tex bank(132, 380, 0x153344);
    offices(bank, 4, 10, .32, 0x0d2332);
    suites(bank, 4, 10, 28, .43, 0x0d2332);
    for (double x = 0; x < 132; x += 4)
        bank.rect(x, 4, 1.5, 23, 0xffe9c7, randr(.24, .8));
    bank.glow(75, 16, 42, 0x2392ff, .94);
    bank.text("金茂", 56, 9, 32, 11, 0xffffff, 0x219aff);
    spill(bank, 75, 28, 4, 61, 0x43bcff, .85);
    spill(bank, 13, 111, 4, 43, 0xff5321, .65);
    front(bank, 661, 613, -560, 3, 4, 28, 10);
    // Bronze Aurora Tower
    Tex au(209, 370, 0x211b16, 4);
    offices(au, 5.3, 13, .32, 0x0b2120);
    suites(au, 5.3, 13, 90, .46, 0x0b2120);
    au.rect(0, 0, 209, 93, 0x755324, .49);
    for (int i = 0; i < 2000; ++i)
        au.rect(rnd() * 209, rnd() * 92, randr(.3, 3), randr(.3, 1), 0xffc568, rnd() * .26);
    for (double x = 0; x < 205; x += 9)
        au.rect(x, 0, 1.1, 369, 0xfcdc9d, .14);
    au.rect(125, 0, 18, 365, 0xe0ac5d, .12);
    au.rect(156, 0, 53, 370, 0x021328, .49);
    au.glow(85, 59, 115, 0xed2114, .49, .84);
    au.text("震 旦", 62, 16, 45, 27, 0xffa49b, 0xff321c);
    au.text("AURORA", 47, 50, 75, 23, 0xffc6c3, 0xff2516);
    au.rect(44, 80, 81, 2, 0xff3024, .8);
    for (int j = 0; j < 38; ++j) {
        double y = 170 + j * 4;
        au.rect(146, y, 63, 2.75, 0x428dc2, .54);
        au.rect(146, y, 63, .9, 0xd5f5ff, .66);
    }
    au.glow(183, 216, 60, 0x59c6ff, .36, 1.7);
    for (int j = 0; j < 40; ++j)
        au.rect(152, 188 + j * 3, 42, 1, 0xce6471, .25);
    au.rect(135, 153, 16, 132, 0x051121, .45);
    {
        auto saved = gen;

        // LED facade with separate louvers, pixel seams and broken reflections.
        for (int n = 0; n < 260; n++) {
            double x = randr(0, 209), y = randr(84, 338);
            au.rect(x, y, randr(.27, 2.4), randr(.8, 16), lamp(), randr(.04, .33));
        }
        for (int i = 0; i < 80; i++) {
            double x = 146 + i * .8;
            au.rect(x, 170, .21, 152, 0x061c38, .68);
            au.rect(x, 206 + sin(i * .12) * 21, .63, 29, 0xff988c, .33);
            au.rect(x, 282 - cos(i * .15) * 17, .61, 13, 0xd1faff, .63);
        }
        for (int i = 0; i < 23; i++)
            au.rect(0, 3 + i * 3.5, 208, .33, 0x24212b, .44);

        gen = saved;
    }
    spill(au, 81, 91, 5.3, 74, 0xff3217, .86);
    spill(au, 146, 220, 5.3, 43, 0x6ddaff, .73);
    front(au, 548, 691, -305, 9, 5.3, 92, 13, 0x695641);
    Tex core(43, 267, 0x292c33);
    for (double i = 0; i < 43; i += 3)
        core.rect(i, 0, 2, 268, 0x8b8169, rnd() * .2);
    for (int j = 0; j < 4; j++)
        core.rect(0, 87 + j * 42, 30, 15, 0x051427, .69);
    for (int j = 0; j < 4; j++) {
        double yy = 87 + j * 42;
        for (int k = 0; k < 9; k++) {
            core.rect(k * 3.27, yy, .52, 15, 0x000a10, .94);
            core.rect(k * 3.27 + .6, yy, .36, 15, 0x547181, .6);
        }
        for (int k = 0; k < 12; k++)
            core.rect(0, yy + 1.2 * k, 30, .34, 0x647d82, .44);
        core.glow(6 + (j * 13) % 19, yy + 3, 9, 0xffab57, .55);
        core.rect(5 + (j * 13) % 19, yy + 2, 1.6, .52, 0xffddac);
        core.rect(0, yy + 15, 42, .55, 0x070f1c, .74);
    }
    core.glow(11, 0, 72, 0xff3417, .83);
    core.glow(42, 152, 59, 0x57bcff, .42, 2);
    relief(core, Surface::Metal, 56, .76);
    panel(core, 627, 775, -252);
    // Citi and Mirae offices
    Tex ci(263, 378, 0x163049, 4);
    offices(ci, 5, 12, .48, 0x103047);
    suites(ci, 5, 12, 60, .57, 0x103047);
    for (int i = 0; i < 130; i++) {
        double x = i * 2.1;
        ci.rect(x, 0, 1.9, 63, mix(0x167fcc, 0xfffded, x / 263), randr(.31, .89));
    }
    for (int i = 0; i < 160; ++i)
        ci.line(rnd() * 263, 0, rnd() * 263, 63, .55, 0xfff9ee, rnd() * .19);
    ci.rect(0, 0, 263, 64, 0x092538, .58);
    ci.glow(95, 28, 52, 0xff282a, .85);
    ci.text("citi", 75, 17, 40, 25, 0xffffff, 0xb9dcff);
    ci.paint(0xff4733);
    cairo_arc(ci.c, 97, 26, 16, 3.6, 5.9);
    cairo_set_line_width(ci.c, 3);
    cairo_stroke(ci.c);
    ci.text("花旗集团", 161, 14, 94, 25, 0xffffff, 0xf0ffff);
    for (int i = 0; i < 27; i++)
        ci.rect(241, 67 + i * 12, 22, 2, 0x91c9ff, .66);
    spill(ci, 242, 79, 5, 44, 0x7bdcff, .77);
    front(ci, 308, 666, -180, 8, 5, 64, 12);
    Tex mi(207, 335, 0x123441, 4);
    offices(mi, 5.4, 12.3, .57, 0x0a2025);
    suites(mi, 5.4, 12.3, 90, .64, 0x0a2025);
    mi.rect(0, 0, 207, 91, 0x322e28, .82);
    for (double x = 1; x < 207; x += 5.8)
        mi.rect(x, 5, 2, 90, 0xfff6ce, randr(.31, .86));
    mi.rect(0, 0, 207, 4, 0x65dffe, .58);
    mi.glow(126, 44, 105, 0x12a2ff, .88, .72);
    mi.text("未来资产", 77, 32, 91, 19, 0xffffff, 0x1689ff);
    mi.rect(0, 106, 100, 219, 0x001829, .56);
    for (int i = 0; i < 20; i++)
        mi.rect(i * 5, 116, 1, 210, 0x197bd3, .4);
    spill(mi, 34, 126, 5.4, 58, 0xffdf8a, .82);
    spill(mi, 128, 94, 5.4, 72, 0x53caff, .58);
    spill(mi, 204, 137, 5.4, 42, 0xff5037, .48);
    spill(mi, 13, 222, 5.4, 63, 0xc453ff, .48);
    front(mi, 333, 729, -65, 7, 5.4, 94, 12.3);
    Tex wedge(100, 55, 0x9d914c);
    offices(wedge, 4, 9, .83, 0xc9bf7b);
    wedge.glow(58, 24, 60, 0xfffee2, .72);
    Geo g;
    g.quad(pos(325, 835, 15), pos(325, 884, 15), pos(360, 846, 15), pos(360, 799, 15), 0, 0, .36, 1);
    g.quad(pos(360, 799, 15), pos(360, 846, 15), pos(424, 831, 15), pos(424, 786, 15), .36, 0, 1, 1);
    g.send(wedge.mat());
}
// Surface of revolution about the tower's vertical axis.
using Profile = vector<pair<double, double>>;
void turn(double x, double z, Profile profile, U id, double arc = pi) {
    Geo g;
    double top = profile.front().first, bottom = profile.back().first;
    for (size_t j = 1; j < profile.size(); j++) {
        auto [a, r] = profile[j - 1];
        auto [b, R] = profile[j];
        auto point = [&](double u, double y, double radius) {
            double phi = (2 * u - 1) * arc;
            auto p = pos(x + radius * sin(phi), y, z);
            p.z += radius * cos(phi);
            return p;
        };
        for (int i = 0; i < 160; i++) {
            double u = i / 160., v = (i + 1) / 160.;
            g.quad(point(u, a, r), point(u, b, R), point(v, b, R), point(v, a, r), u,
                   (a - top) / (bottom - top), v, (b - top) / (bottom - top));
        }
    }
    g.send(id);
}
void shaft(double x, double y, double z, double r, double end, U id) { turn(x, z, {{y, r}, {end, r}}, id); }
void tower() {
    // three legs and the enclosed service decks
    for (int i : {0, 1, 2}) {
        double x = i == 0   ? 239
                   : i == 1 ? 215
                            : 302,
               z = i == 0   ? 490
                   : i == 1 ? 635
                            : 729,
               r = i == 2   ? 30
                   : i == 1 ? 28
                            : 16;
        Tex wall(180, 530, 0x222035, 3);
        for (int j = 0; j < 360; j++) {
            double k = j * .5;
            double a = (k - 90) * pi / 90;
            double light = pow(max(0., cos(a + (i == 1 ? -1.12 : .68))), 2);
            wall.rect(k, 0, .7, 530, 0x645f69, light * .44 + rnd() * .05);
            wall.rect(k, 0, .7, 530, 0x070c20, .45 * pow(abs(sin(a)), 1.5));
        }
        for (int j = 0; j < 26; j++) {
            wall.rect(0, j * 21, 180, .65, 0x080d19, .21);
            wall.rect(0, j * 21 + 1, 180, .46, 0xe6dae9, .15);
        }
        for (int j = 0; j < 4; j++) {
            double h = 125 + 143 * j;
            wall.glow(i == 1 ? 100 : 42, h - 48, 34, 0xcf00ff, 1, 5.8);
            wall.glow(i == 1 ? 99 : 46, h - 13, 25, 0xff35ff, 1, 4.8);
        }
        for (int j = 0; j < 1800; j++)
            wall.rect(rnd() * 180, rnd() * 530, .24, .9, 0x00081b, .2);
        {
            auto saved = gen;

            for (int j = 0; j < 26; j++)
                for (int k = 0; k < 15; k++) {
                    double u = k * 12. + (j % 2) * 6, v = j * 21;
                    wall.rect(u, v, .33, 21, 0x0a1420, .5);
                    wall.rect(u + .32, v, .3, 21, 0xc1bee6, .18);
                    for (double dx : {1., 10.})
                        for (double dy : {1.25, 19.6})
                            wall.rect(u + dx, v + dy, .62, .6, 0x15132e, .62);
                    wall.rect(u, v, 12, 21, rnd() < .5 ? 0x000020 : 0x797581, rnd() * .082);
                }
            for (int j = 0; j < 3; j++) {
                double v = 126 + 145 * j;
                wall.glow(i == 1 ? 101 : 49, v - 8, 21, 0xf43dff, .93, 4.2);
                wall.rect(124, v - 25, 1.9, 43, 0x06101a, .75);
                for (int n = 0; n < 9; n++)
                    wall.rect(124, v - 24 + n * 4.9, 1, .72, 0xf7a267, .7);
            }

            gen = saved;
        }
        if (i == 2)
            wall.glow(59, 48, 52, 0x978da0, .42, 3);
        if (i == 1)
            wall.glow(105, 260, 22, 0xe414ff, .93, 30);
        // Contact shadow below the sphere and spill from the observation decks.
        wall.glow(90, 0, 86, 0x0d091d, .70, .58);
        for (int j = 0; j < 3; j++) {
            double deckY = (688 + j * 143 - (i == 2 ? 546 : 532)) * 530 / (i == 2 ? 504 : 518);
            wall.glow(i == 1 ? 107 : 55, deckY + 18, 28, 0x170825, .74, 1.55);
            wall.glow(i == 1 ? 106 : 53, deckY - 21, 23, 0xff79ee, .54, .86);
        }
        relief(wall, Surface::Concrete, 105, .84, i * .31);
        if (i == 2) {
            turn(x, z, {{546, .1}, {547, 12}, {550, 22}, {555, 28}, {561, 30}, {1050, 30}},
                 wall.mat(.14f, .48f, .92f));
        } else
            shaft(x, 532, z, r, 1050, wall.mat(.14f, .48f, .92f));
    }
    for (int i = 0; i < 3; i++) {
        double y = 688 + i * 143;
        Tex orb(290, 90, 0x41075d);
        orb.glow(139, 82, 89, 0xff94ff, 1);
        orb.glow(137, 6, 49, 0xd91aff, .96);
        for (int j = 0; j < 70; ++j)
            orb.rect(j * 4.2, 0, .46, 90, 0x381150, .45);
        Profile pr;
        for (int j = -18; j <= 18; j++) {
            double a = j * pi / 36;
            pr.emplace_back(y + 46 * sin(a), max(.1, 51 * cos(a)));
        }
        turn(274, 606, pr, orb.mat(.17f));
        Tex deck(570, 39, 0x1e1231);
        for (int j = 0; j < 90; j++) {
            double x = 6.4 * j;
            deck.rect(x, 14, 6, 12, rnd() < .08 ? 0x933337 : 0x080e20);
            deck.rect(x, 15, .7, 10, 0x55326c);
            deck.rect(x, 0, 2, 3, 0xd85af8, rnd());
        }
        {
            auto saved = gen;

            for (int j = 0; j < 150; j++) {
                double u = j * 3.8;
                deck.rect(u, 3, .6, 8, 0xc175f5, .49);
                deck.rect(u, 14, .73, 15, 0x8b6984, .4);
                deck.rect(u, 13, 2.5, .55, 0xffced3, rnd());
                deck.rect(u, 29, 3.1, 1, 0xeb73ef, rnd() * .55);
            }

            gen = saved;
        }
        deck.glow(242, 4, 60, 0xb93ced, .6);
        deck.glow(245, 35, 60, 0xa71dfc, .5);
        glazing(deck, 12, 14, .25);
        relief(deck, Surface::Metal, 56, .74);
        turn(261, 661, {{y - 20, 52}, {y - 17, 54}, {y + 15, 54}, {y + 19, 52}}, deck.mat(.17f));
    }
}
void pearl() {
    constexpr double x = 272, z = 640, R = 142, cy = 432;
    Tex mast(225, 331, 0x061228, 4);
    for (int j = 0; j < 220; j++) {
        double k = randr(0, 225);
        mast.rect(k, 0, randr(.4, 3.5), 331, rnd() < .56 ? 0x24577a : 0x00010a, rnd() * .53);
    }
    for (int j = 0; j < 20; j++)
        for (int i = 0; i < 10; i++) {
            double u = i * 22.5, v = j * 10;
            mast.line(u, v, u + 22, v + 14, 1.5, 0x1d3f57, .88);
            mast.line(u, v + 14, u + 22, v, 1.7, 0x172337);
            mast.rect(u, 0, 2.6, 203, 0x23445e, .075);
            mast.rect(u, v, 22, 1.3, 0x03142b, .62);
        }
    for (int i = 0; i < 8; i++) {
        double u = i * 28 + 3;
        mast.glow(u, 216, 31, 0x02bfff, .64, 4.5);
        mast.glow(u, 210, 16, 0x66ffff, .95, 2.4);
        mast.rect(u, 36, 2, 167, 0xa1e0ff, .33);
        mast.glow(u, 292, 27, 0x039bff, .48, 2.6);
    }
    mast.glow(111, 209, 61, 0x37dcff, .89, 1.9);
    for (double u : {93., 110., 127.}) {
        mast.glow(u, 206, 17, 0x35cfff, .94, 3.2);
        mast.glow(u, 213, 10, 0xb9faff, .85, 2.6);
    }
    mast.rect(0, 222, 225, 8, 0x51cffe);
    mast.rect(0, 225, 225, 2, 0xeefcff, .8);
    mast.glow(113, 220, 90, 0x00bbff, .43, .8);
    relief(mast, Surface::Metal, 81, .89);
    turn(x, z, {{-25, 30}, {186, 30}, {197, 35}, {199, 51}, {203, 46}, {206, 29}, {293, 35}, {306, 43}},
         mast.mat(.12f));
    Tex top(330, 62, 0x008bdf);
    top.glow(157, 54, 107, 0x11eaff, 1, .7);
    top.rect(0, 57, 330, 5, 0x32d2ff);
    turn(x, z, {{-30, 63}, {11, 48}, {25, 39}, {33, 27}}, top.mat(.16f));
    // Graded luminous lower shell, illuminated from the column junction.
    Tex bowl(880, 83, 0x9615ba, 4);
    for (int j = 0; j < 880; j++) {
        double k = .5 + .5 * cos((j - 428) * pi / 175);
        bowl.rect(j, 0, 1, 83, 0xff47fa, .26 * k);
    }
    bowl.glow(416, 62, 248, 0xea33ff, 1, .47);
    bowl.glow(425, 53, 126, 0xffaaff, 1, .6);
    for (int i = 0; i < 100; i++)
        bowl.rect(i * 8.8, 0, .7, 83, 0x3b0861, .32);
    Profile low;
    for (int i = 0; i <= 44; i++) {
        double y = 506 + i * 1.55;
        low.emplace_back(y, sqrt(R * R - (y - cy) * (y - cy)));
    }
    relief(bowl, Surface::Metal, 124, .46);
    turn(x, z, low, bowl.mat(.16f, .31f));
    Geo ribs;
    for (int i = -36; i < 36; i++) {
        double a = i * pi / 72;
        auto rib = [&](int k, double offset) {
            auto [y, r] = low[size_t(k)];
            P pt = pos(x + (r + .24) * sin(a + offset), y, z);
            pt.z += (r + .24) * cos(a + offset);
            return pt;
        };
        for (int k = 0; k < 42; k++)
            ribs.quad(rib(k, 0), rib(k + 1, 0), rib(k + 1, .003), rib(k, .003));
    }
    ribs.send(solid(0x96309b));
    Tex rim(840, 32, 0x201633, 4);
    rim.rect(0, 1, 840, 10, 0x975b9e, .98);
    rim.rect(0, 11, 840, 3, 0x52295c);
    rim.rect(0, 29, 840, 2, 0x943596);
    for (int i = 0; i < 170; i++) {
        double u = i * 4.95;
        rim.rect(u, 16, 4.3, 9, rnd() < .2 ? lamp() : 0x0b0b1e, randr(.11, .48));
        rim.rect(u, 2, 1.2, 9, 0xc88cff, .24);
    }
    {
        auto saved = gen;

        for (double u = 0; u < 840; u += 5) {
            rim.rect(u, 13, .48, 16, 0x0b0e1f, .9);
            rim.rect(u + .5, 15, 3.9, .53, 0x8db2df, .45);
            if (rnd() < .41) {
                U bulb = lamp();
                rim.rect(u + .5, 16, 3.7, 7, bulb, .36);
                rim.rect(u + 1, 16, 2.65, .75, 0xffecd2, .91);
                rim.rect(u + .76, 21.2, 2.1, 2, 0x0d111e, .8);
            }
            rim.rect(u, 1, 4, 1.4, 0xecc4ff, rnd());
        }
        for (double v : {.4, 9., 13., 27., 29.})
            rim.rect(0, v, 840, .58, 0xb799be, .57);

        gen = saved;
    }
    glazing(rim, 14, 14, .36);
    relief(rim, Surface::Metal, 85, .61);
    rim.glow(390, 8, 87, 0xe76bff, .81, .26);
    turn(x, z, {{498, 128}, {503, 132}, {512, 129}, {513, 124}, {525, 121}, {528, 113}, {531, 108}},
         rim.mat(.52f, .22f));
    // Dark faceted glazing, reflected city bands, and diagonal trusses.
    constexpr int N = 36;
    constexpr double W = 900;
    Tex orb(W, 226, 0x0f1527, 5);
    orb.glow(484, 144, 328, 0x9c2448, .48, .32);
    orb.glow(396, 154, 137, 0x6f1647, .6, .41);
    orb.glow(541, 126, 123, 0xff2557, .55, .36);
    orb.glow(439, 152, 32, 0xf94a95, .62);
    for (int j = 0; j < 1350; j++) {
        double k = randr(0, W), y = randr(78, 224);
        orb.rect(k, y, rnd() * 14, rnd() * 7, rnd() < .5 ? 0x05a5d5 : 0xe2404e, rnd() * .076);
    }
    for (int i = 0; i < 220; i++) {
        double u = rnd() * W;
        orb.rect(u, randr(132, 164), randr(.2, 12), randr(23, 51), 0x070919, randr(.06, .42));
        orb.rect(u, randr(165, 203), randr(.5, 2), randr(1, 6), lamp(), rnd() * .51);
        for (int j = 0; j < 12; j++) {
            double k = randr(0, W), v = randr(174, 211);
            orb.rect(k, v, randr(.35, 2.4), randr(.4, 1.8), lamp(), pow(rnd(), 5) * .88);
        }
    }
    {
        auto saved = gen;

        // Mirrored skyline on the glazing, foreshortened and curved with the sphere.
        for (double u = 193; u < 713;) {
            double w = randr(3, 18), dy = randr(6, 48), base = 177 + 9 * sin(u * .038) + 6 * sin(u * .1);
            U hue = lamp();
            for (double v = 0; v < dy; v += 1.45) {
                double k = u + sin(u * .06) * v * .094;
                orb.rect(k, base - v, w, 1.58, 0x020812, .23);
                for (double m = .45; m < w - 1; m += 1.55)
                    if (rnd() < .28)
                        orb.rect(k + m, base - v, .98, .63, hue, randr(.06, .47));
            }
            if (rnd() < .25)
                orb.glow(u, base - dy, 4, 0xff5930, .74);
            u += w + .4;
        }
        for (int i = 0; i < 1900; i++) {
            double u = randr(220, 680), v = randr(13, 215);
            orb.rect(u, v, randr(.18, 1.2), randr(.4, 2), 0x81c4ef, rnd() * .17);
        }
        for (int row = 1; row < 11; row++) {
            double y = 4 + row * 21;
            for (double offset : {-1.6, 1.5})
                orb.rect(0, y + offset, W, .39, 0xb1a2ad, .26);
            for (double u = 0; u < W; u += 6.25) {
                orb.rect(u, y, .42, 21, 0x050d1e, .52);
                orb.rect(u + .48, y, .26, 21, 0x84b7df, .31);
                orb.rect(u + .9, y + 2, 4.9, 17, rnd() < .55 ? 0x040a1a : 0x4b627b, rnd() * .16);
                if (row > 6 && rnd() < .33)
                    orb.rect(u + 1, y + 4, 3, .74, 0xff9066, rnd() * .9);
            }
        }

        gen = saved;
    }
    mirrorCity(orb);
    for (int row = 0; row < 11; row++) {
        double y = 4 + row * 21;
        orb.rect(0, y - 1.3, W, 2.2, 0x221b39, .52);
        for (int j = -1; j <= N; ++j) {
            double u = (j + (row % 2) * .5) * 25;
            for (double s : {-1., 1.}) {
                orb.line(u, y, u + s * 12.5, y + 21, 1.35, 0x03071b, .9);
                orb.line(u, y, u + s * 12.5, y + 21, .59, 0xcfa4c6, .37);
            }
            orb.line(u, y, u + 25, y, .46, 0xbeb0c1, .49);
            orb.paint(0x041326, randr(.02, .49));
            cairo_move_to(orb.c, u, y);
            cairo_line_to(orb.c, u + 12.5, y + 21);
            cairo_line_to(orb.c, u + 25, y);
            cairo_fill(orb.c);
        }
    }
    for (int row = 0; row < 11; row++)
        for (int j = 0; j < N; j++) {
            double u = (j + (row % 2) * .5) * 25, y = 4 + row * 21;
            double r = randr(4, 8) * (1 + .18 * cos(j * 12.43 + row * 7.1));
            orb.glow(u, y, r * 2.3, 0xff68bd, .40);
            orb.glow(u, y, r, 0xff96d6, .85);
            orb.rect(u - 1.05, y - 1.1, 2.1, 2.2, 0xfffaff);
        }
    // Independent vertices per pane give each triangle a planar specular normal.
    Geo panes;
    auto node = [&](double u, double v) {
        double y = 290.5 + v * 209.95 / 226, a = 2 * pi * (u / W - .5);
        double r = sqrt(R * R - (y - cy) * (y - cy));
        P p = pos(x + r * sin(a), y, z);
        p.z += r * cos(a);
        panes.vertex(p, u / W, v / 226);
    };
    for (int band = -1; band < 11; band++) {
        double upper = max(0., 4. + 21 * band), bottom = min(226., 25. + 21 * band);
        for (int j = 0; j < N; j++) {
            double u = 25. * j;
            // Use a half-bay offset for odd levels. The seam is behind the tower.
            double a = u + ((band + 2) % 2) * 12.5, b = u + ((band + 3) % 2) * 12.5;
            U k = U(panes.v.size() / 3);
            node(a, upper);
            node(b, bottom);
            node(b + 25, bottom);
            node(a + 25, upper);
            if (a > b)
                panes.f.insert(panes.f.end(), {k, k + 1, k + 2, k, k + 2, k + 3});
            else
                panes.f.insert(panes.f.end(), {k, k + 1, k + 3, k + 1, k + 2, k + 3});
        }
    }
    panes.send(orb.mat(1, .035f, .88f, true));
    // LED nodes mounted slightly above the glass.
    Geo lights;
    for (int row = 0; row < 11; ++row) {
        double y = 290.5 + (4 + row * 21) * 209.95 / 226;
        double r = sqrt(R * R - (y - cy) * (y - cy));
        for (int j = -9; j <= 9; ++j) {
            double a = (j + (row % 2) * .5) * pi / 18;
            if (abs(a) > 1.55)
                continue;
            double X = x + (r + 1.1) * sin(a), Z = z + (r + 1.1) * cos(a), Y = y + .1 * (Z - z) / sy;
            double size = randr(1.2, 1.93);
            lights.panel(X - size * .5, Y - size * .5, Z + .2, size, size);
        }
    }
    lights.send(art.addOpenPbrMaterial(
        {.baseWeight = 0, .specularWeight = 0, .emissionLuminance = 5, .emissionColor = {1, .56f, .84f}}));
}

// Six-sided struts and separate polished edges, batched by finish.
void beam(Geo &g, P a, P b, double radius) {
    double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
    double l = hypot(dx, dy, dz), d = hypot(dx, dy);
    if (d < 1e-8)
        return;
    auto vertex = [&](P p, int i) {
        double u = radius * cos(i * pi / 3), v = radius * sin(i * pi / 3);
        return P{p.x - u * dy / d - v * dx * dz / (l * d), p.y + u * dx / d - v * dy * dz / (l * d),
                 p.z + v * d / l};
    };
    for (int i = 0; i < 6; i++)
        g.quad(vertex(a, i), vertex(b, i), vertex(b, i + 1), vertex(a, i + 1));
}
void fixtures() {
    Geo iron, steel, light, cyan, gold;
    auto polar = [](double r, double a, double y) {
        P p = pos(272 + r * sin(a), y, 640);
        p.z += r * cos(a);
        return p;
    };
    auto ring = [&](Geo &g, double r, double y, double radius) {
        for (int i = -96; i < 96; i++)
            beam(g, polar(r, pi * i / 192, y), polar(r, pi * (i + 1) / 192, y), radius);
    };
    for (double y : {494., 497., 513., 525.})
        ring(steel, y < 500 ? 130. : y < 520 ? 126. : 121., y, .45);
    for (int i = -80; i <= 80; i++) {
        double a = i * pi / 160;
        beam(iron, polar(130, a, 493), polar(130, a, 498), .29);
        if (i % 4 == 0)
            beam(light, polar(130, a, 495.8), polar(130, a + .005, 495.8), .45);
    }
    for (int i = -16; i < 16; i++) {
        double a = i * pi / 32;
        for (int j = 0; j < 11; j++) {
            double y = 32 + j * 14;
            beam(iron, polar(31, a, y), polar(31, a, y + 14), .66);
            beam(steel, polar(31, a, y), polar(31, a + pi / 32, y + 14), .25);
            if (i % 2 == 0)
                beam(iron, polar(31, a + pi / 32, y), polar(31, a, y + 14), .44);
        }
        beam(cyan, polar(44, a, 191), polar(44, a, 199), .3);
        beam(iron, polar(33, a, 207), polar(49, a, 200), .65);
    }
    for (int j = 0; j < 12; j++)
        ring(iron, 31, 32 + j * 14, .63);
    ring(cyan, 44, 191, .42);
    ring(steel, 49, 199, .94);
    for (int j = 0; j < 3; j++) {
        ring(steel, 36 + j * 2, 286 + j * 3, .77);
    }
    auto sphere = [&](double col, double row, double lift) {
        double y = 290.5 + (4 + row * 21) * 209.95 / 226;
        double r = sqrt(142 * 142 - (y - 432) * (y - 432));
        return polar(r + lift, col * pi / 18, y);
    };
    for (int j = 1; j < 11; j++)
        for (int i = -9; i <= 9; i++) {
            double a = i + (j % 2) * .5;
            for (double side : {-.5, .5})
                for (int k = 0; k < 10; k++) {
                    double u = k * .1, v = (k + 1) * .1;
                    beam(steel, sphere(a + side * u, j + u, .72), sphere(a + side * v, j + v, .72), .165);
                }
            P center = sphere(a, j, .95);
            beam(iron, {center.x - 1.74, center.y, center.z}, {center.x + 1.74, center.y, center.z}, .93);
            beam(light, {center.x - .63, center.y, center.z + 1.42},
                 {center.x + .63, center.y, center.z + 1.42}, .65);
        }
    for (int j = 0; j < 3; j++) {
        double y = 688 + j * 143;
        for (int i = 0; i < 20; i++) {
            double x = 237 + 2.25 * i;
            beam(steel, pos(x, y - 19, 702), pos(x, y - 14, 702), .2);
            if (i % 3 == 0)
                gold.panel(x, y + 2, 708, .88, 1.35);
        }
        beam(steel, pos(237, y - 19, 702), pos(280, y - 19, 702), .32);
    }
    iron.send(solid(0x112033));
    steel.send(solid(0x514554));
    light.send(solid(0xffddff));
    cyan.send(solid(0x5feaff));
    gold.send(solid(0xffb866));
}

// Secondary rays see the opposite riverbank beyond the orthographic camera
// and the two lateral banks outside the frustum.
void riverbank() {
    Tex t(950, 345, 0x071426, 2);
    mapSurface(t, [](const Atlas &a, U, double x, double y) {
        return a.sample(Surface::Skyline, .41 + .56 * x / 950, y / 345);
    });
    Geo g;
    g.quad({-2400, 920, 2480}, {-2400, -1180, 2480}, {1900, -1180, 2480}, {1900, 920, 2480});
    for (double x : {-1090., 920.})
        g.quad({x, 550, -1130}, {x, -670, -1130}, {x, -670, 2480}, {x, 550, 2480});
    g.send(t.mat(0, 0, 2.65f));
}
void haze() {
    VolumeMaterialNode m{};
    m.kind = VolumeKind::Heterogeneous;
    m.scatteringColorLinearRgb = {.50f, .68f, .82f, 1};
    m.absorptionColorLinearRgb = {.47f, .26f, .12f};
    m.densityPerMeter = .000106f;
    m.henyeyGreensteinG = .30f;
    m.rayleighPhaseMixWeight = .18f;
    m.multiScatterBoostFactor = 0;
    constexpr int n = 36;
    vector<float> field;
    for (int k = 0; k < n; k++)
        for (int j = 0; j < n; j++)
            for (int i = 0; i < n; i++) {
                double y = -960 + 1600. * j / (n - 1);
                double density = .19 + .68 * exp(-pow((y + 225) / 382, 2));
                field.push_back(float(
                    density * (.85 + .12 * sin(i * .48 + k * .73) + .13 * cos(j * .65 - k * .27 + i * .52))));
            }
    auto fog =
        Volume3d::grid(n, n, n, {-640, -960, -3580}, {640, 640, 570}, VolumeFieldKind::Fog, std::move(field))
            .withMaterial(art.addVolumeMaterial(m));
    items.push_back({.geometry = fog});
}

void scene() {
    if (std::getenv("SHANGHAI_NO_BANK") == nullptr)
        riverbank();
    if (std::getenv("SHANGHAI_NO_HAZE") == nullptr)
        haze();
    background();
    buildings();
    tower();
    pearl();
    fixtures();
}
} // namespace
// Separable box filters approximate diffusion through a mist filter at three scales.
using RGB = array<float, 3>;
vector<RGB> blur(vector<RGB> a, int w, int h, int radius) {
    vector<RGB> b(a.size());
    for (int pass = 0; pass < 4; pass++) {
        int len = pass % 2 ? h : w, rows = pass % 2 ? w : h, stride = pass % 2 ? w : 1;
        for (int i = 0; i < rows; i++) {
            int start = i * (pass % 2 ? 1 : w);
            auto idx = [&](int j) { return size_t(start + stride * clamp(j, 0, len - 1)); };
            RGB sum{};
            for (int j = -radius; j <= radius; j++)
                for (size_t k = 0; k < 3; k++)
                    sum[k] += a[idx(j)][k];
            for (int j = 0; j < len; j++)
                for (size_t k = 0; k < 3; k++) {
                    b[idx(j)][k] = sum[k] / float(2 * radius + 1);
                    sum[k] += a[idx(j + radius + 1)][k] - a[idx(j - radius)][k];
                }
        }
        a.swap(b);
    }
    return a;
}
void lens(vector<uint8_t> &px, int w, int h) {
    size_t n = size_t(w * h);
    vector<RGB> base(n), hot(n);
    double scale = w / 750.;
    for (size_t i = 0; i < n; i++) {
        for (size_t k = 0; k < 3; k++) {
            float v = px[4 * i + k] / 255.f;
            base[i][k] = v;
            hot[i][k] = v * v * v * v;
        }
    }
    auto soft = blur(base, w, h, 1);
    auto local = blur(hot, w, h, std::max(1, int(scale)));
    auto halo = blur(hot, w, h, int(2 * scale));
    auto mist = blur(hot, w, h, int(11 * scale));
    auto air = blur(hot, w, h, int(42 * scale));
    for (size_t i = 0; i < n; i++) {
        double x = double(i % size_t(w)) / w, y = double(i / size_t(w)) / h;
        double vignette = 1 - .18 * (pow(x - .5, 2) + pow(y - .5, 2));
        double grain = (rnd() + rnd() + rnd() - 1.5) * .009;
        for (size_t k = 0; k < 3; k++) {
            // Smooth low-contrast Monte Carlo grain while keeping bright mullions crisp.
            double contrast = abs(base[i][k] - soft[i][k]);
            double smoothing = .31 + .49 * exp(-contrast * contrast * 630.);
            double v = base[i][k] * (1 - smoothing) + soft[i][k] * smoothing;
            v += .15 * local[i][k] + .16 * hot[i][k] + .37 * halo[i][k] + .66 * mist[i][k] + .74 * air[i][k];
            v = v * vignette + .017 + grain;
            if (v > .84)
                v = .84 + .16 * (1 - exp(-6.25 * (v - .84)));
            px[i * 4 + k] = uint8_t(255 * clamp(v, 0., 1.));
        }
    }
}
int main(int argc, char **argv) {
    scene();
    bool full = argc > 1;
    DrawRequest req{.width = full ? 2304u : 750u,
                    .height = full ? 3072u : 1000u,
                    .art = &art,
                    .items = std::move(items),
                    .camera = {.projection = CameraProjection::Orthographic,
                               .eyePositionMeters = {0, 200, 2000},
                               .targetPositionMeters = {0, 0, 0},
                               .upDirection = {0, 1, 0},
                               .farClipPlaneMeters = 10000,
                               .orthographicViewHeightMeters = 1000},
                    .rayTraceSamplesPerPixelOverride = full ? 128u : 14u,
                    .rayTraceMaxTotalBouncesOverride = 5,
                    .rayTraceDenoiseEnabledOverride = false};
    req.sceneSettings.environment.environmentIntensityScale = .005f;
    req.sceneSettings.integrator.bounces.maxVolumeScatterBounces = 2;
    GraphicsHub hub({.enableValidation = true});
    auto im = hub.cmdDraw(req);
    auto pixels = hub.readbackRgba(im);
    lens(pixels, int(req.width), int(req.height));
    hub.exportRgbaToPng(req.width, req.height, pixels.data(), full ? argv[1] : "/tmp/sh.png");
    std::cout << req.items.size() << " batches\n";
}
