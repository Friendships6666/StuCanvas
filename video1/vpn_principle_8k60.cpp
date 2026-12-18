#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::svgx;
using stucanvas::geometry::Point2d;
using stucanvas::geometry::Rectangle2d;
using stucanvas::geometry::SvgX2d;
using stucanvas::geometry::SvgXAlign;
using namespace stucanvas::graphics;

constexpr std::uint32_t kWidth = 7680;
constexpr std::uint32_t kHeight = 4320;
constexpr std::uint32_t kFps = 60;
constexpr double kDurationSec = 20.0;
constexpr std::uint32_t kTotalFrames = static_cast<std::uint32_t>(kFps * kDurationSec);
constexpr double kScale8K = 4.0;

struct Vec2 {
    double x{0.0};
    double y{0.0};
};

double clamp01(double x) {
    return std::clamp(x, 0.0, 1.0);
}

double window01(double e0, double e1, double x) {
    return clamp01((x - e0) / std::max(1e-9, e1 - e0));
}

double cubicBezier(double x1, double y1, double x2, double y2, double x) {
    const double target = clamp01(x);
    if (target <= 0.0) return 0.0;
    if (target >= 1.0) return 1.0;

    auto sampleX = [&](double t) {
        const double u = 1.0 - t;
        return 3.0 * u * u * t * x1 + 3.0 * u * t * t * x2 + t * t * t;
    };
    auto sampleY = [&](double t) {
        const double u = 1.0 - t;
        return 3.0 * u * u * t * y1 + 3.0 * u * t * t * y2 + t * t * t;
    };

    double lo = 0.0;
    double hi = 1.0;
    for (int i = 0; i < 16; ++i) {
        const double t = 0.5 * (lo + hi);
        if (sampleX(t) < target) {
            lo = t;
        } else {
            hi = t;
        }
    }
    return sampleY(0.5 * (lo + hi));
}

double bezierExpoOut(double e0, double e1, double x) {
    return cubicBezier(0.16, 1.0, 0.30, 1.0, window01(e0, e1, x));
}

double bezierBackOut(double e0, double e1, double x) {
    return cubicBezier(0.34, 1.56, 0.64, 1.0, window01(e0, e1, x));
}

double bezierQuartInOut(double e0, double e1, double x) {
    return cubicBezier(0.76, 0.0, 0.24, 1.0, window01(e0, e1, x));
}

double bezierSmooth(double e0, double e1, double x) {
    return cubicBezier(0.45, 0.05, 0.55, 0.95, window01(e0, e1, x));
}

SvgXNode makeRect(double x, double y, double w, double h,
                  SvgXColor fillCol, bool hasFill,
                  SvgXColor strokeCol = {}, double strokeW = 0.0,
                  double cornerRadius = 0.0, double alpha = 1.0) {
    SvgXNode n{};
    SvgXPath p{};
    p.segments = {
        {SvgXPathVerb::MoveTo, x, y},
        {SvgXPathVerb::LineTo, x + w, y},
        {SvgXPathVerb::LineTo, x + w, y + h},
        {SvgXPathVerb::LineTo, x, y + h},
        {SvgXPathVerb::Close},
    };
    p.fill.present = hasFill;
    if (hasFill) {
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = fillCol;
    }
    if (strokeW > 0.0) {
        p.stroke.present = true;
        p.stroke.width = strokeW;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = strokeCol;
    }
    n.skia.cornerRadius = cornerRadius;
    n.skia.alpha = clamp01(alpha);
    n.payload = std::move(p);
    return n;
}

SvgXNode makeLine(Vec2 a, Vec2 b, SvgXColor strokeCol, double strokeW,
                  double alpha = 1.0, std::vector<double> dash = {}) {
    SvgXNode n{};
    SvgXPath p{};
    p.segments = {
        {SvgXPathVerb::MoveTo, a.x, a.y},
        {SvgXPathVerb::LineTo, b.x, b.y},
    };
    p.stroke.present = true;
    p.stroke.width = strokeW;
    p.stroke.lineCap = SvgXLineCap::Round;
    p.stroke.paint.kind = SvgXPaintKind::Color;
    p.stroke.paint.color = strokeCol;
    p.stroke.dasharray = std::move(dash);
    n.skia.alpha = clamp01(alpha);
    n.payload = std::move(p);
    return n;
}

std::string readTextFile(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("Failed to open SVG asset: " + path);
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

std::string replaceAll(std::string s, const std::string& from, const std::string& to) {
    std::size_t pos = 0;
    while ((pos = s.find(from, pos)) != std::string::npos) {
        s.replace(pos, from.size(), to);
        pos += to.size();
    }
    return s;
}

SvgX2d loadIconSvg(const std::string& path, const std::string& hexColor) {
    std::string xml = readTextFile(path);
    xml = replaceAll(std::move(xml), "currentColor", hexColor);
    return SvgX2d::fromSvg(xml);
}

SvgX2d compileLabel(const std::string& text, const std::string& hexColor, double ptSize = 11.0) {
    const std::string src =
        "#set page(width: auto, height: auto, margin: 2pt, fill: none)\n"
        "#set text(fill: rgb(\"" + hexColor + "\"), size: " + std::to_string(ptSize) + "pt, weight: \"bold\")\n" +
        text + "\n";
    SvgXDocument doc = createSVGXFromTypstString({
        .typstUtf8 = src,
        .targetCanvasRect = {.maxX = 420.0, .maxY = 36.0},
    });
    return SvgX2d(std::move(doc));
}

SvgXNode placeCentered(const SvgX2d& svg, double cx, double cy, double targetW, double targetH, double alpha) {
    const Rectangle2d box{{cx - 0.5 * targetW, cy - 0.5 * targetH}, {cx + 0.5 * targetW, cy + 0.5 * targetH}};
    SvgXNode n = svg.fitInto(box, SvgXAlign::Center, true).document().root;
    n.skia.alpha = clamp01(alpha);
    return n;
}

SvgXNode placeLabel(const SvgX2d& lbl, double cx, double y, double alpha) {
    SvgXNode n = lbl.placeAt(Point2d{cx, y}, SvgXAlign::TopCenter).document().root;
    n.skia.alpha = clamp01(alpha);
    return n;
}

} // namespace

int main(int argc, char** argv) {
    const std::string outPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/video1/vpn_principle_8k60.mp4");

    bool previewMode = false;
    double previewTimeSec = 13.0;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--preview") {
            previewMode = true;
            if (i + 1 < argc) {
                previewTimeSec = std::stod(argv[++i]);
            }
        }
    }

    const std::string dir = "/home/friendships666/StuCanvas-Reborn/video1/vpn_assets/";
    const SvgX2d icoLaptop = loadIconSvg(dir + "laptop.svg", "#e2e8f0");
    const SvgX2d icoRouter = loadIconSvg(dir + "router.svg", "#34d399");
    const SvgX2d icoServer = loadIconSvg(dir + "server.svg", "#a78bfa");
    const SvgX2d icoGlobe = loadIconSvg(dir + "globe.svg", "#64748b");
    const SvgX2d icoEyeRed = loadIconSvg(dir + "eye.svg", "#f87171");
    const SvgX2d icoEyeDim = loadIconSvg(dir + "eye.svg", "#64748b");
    const SvgX2d icoLock = loadIconSvg(dir + "lock.svg", "#34d399");
    const SvgX2d icoShield = loadIconSvg(dir + "shield.svg", "#34d399");
    const SvgX2d icoKey = loadIconSvg(dir + "key.svg", "#fbbf24");

    // Brief English annotations only
    const SvgX2d lblClient = compileLabel("CLIENT", "#e2e8f0", 11.0);
    const SvgX2d lblIsp = compileLabel("ISP / PUBLIC NET", "#94a3b8", 10.0);
    const SvgX2d lblSniffer = compileLabel("SNIFFER", "#f87171", 10.0);
    const SvgX2d lblVpnSrv = compileLabel("VPN SERVER", "#34d399", 11.0);
    const SvgX2d lblTarget = compileLabel("TARGET", "#c4b5fd", 11.0);
    const SvgX2d lblPlain = compileLabel("PLAINTEXT", "#fbbf24", 9.5);
    const SvgX2d lblExposed = compileLabel("EXPOSED", "#f87171", 9.5);
    const SvgX2d lblKeyEx = compileLabel("KEY EXCHANGE", "#fbbf24", 9.5);
    const SvgX2d lblEncap = compileLabel("ENCAPSULATION", "#38bdf8", 10.5);
    const SvgX2d lblTunnel = compileLabel("ENCRYPTED TUNNEL", "#34d399", 10.5);
    const SvgX2d lblCipher = compileLabel("CIPHERTEXT", "#34d399", 9.5);
    const SvgX2d lblBlocked = compileLabel("BLOCKED", "#64748b", 9.5);
    const SvgX2d lblDecap = compileLabel("DECAPSULATION", "#a78bfa", 10.5);

    // Key X positions in 1920x1080 logical space
    constexpr double kClientX = 220.0;
    constexpr double kIspX = 800.0;
    constexpr double kVpnX = 1360.0;
    constexpr double kTargetX = 1710.0;
    constexpr double kWireY = 470.0;

    auto renderFrame = [&](double tSec) -> SvgXDocument {
        const double fadeIn = bezierExpoOut(0.0, 1.1, tSec);
        const double fadeOut = 1.0 - bezierSmooth(18.6, 20.0, tSec);
        const double masterAlpha = fadeIn * fadeOut;

        // Phase 1: Plaintext exposure (0.4s .. 5.2s)
        const double p1Alpha = bezierSmooth(0.6, 1.2, tSec) * (1.0 - bezierSmooth(4.6, 5.4, tSec));
        const double p1Travel = bezierQuartInOut(1.0, 4.8, tSec);
        const double p1Inspect = bezierSmooth(2.1, 2.7, tSec) * (1.0 - bezierSmooth(3.7, 4.3, tSec));

        // Phase 2: Key Exchange + Encapsulation + Tunnel Formation (4.8s .. 11.2s)
        const double keyAlpha = bezierSmooth(4.8, 5.4, tSec) * (1.0 - bezierSmooth(7.4, 8.0, tSec));
        const double keyTravel = bezierQuartInOut(5.0, 7.6, tSec);
        const double tunnelGrow = bezierQuartInOut(6.2, 8.6, tSec);

        // Encapsulation diagram at bottom center (6.8s .. 11.8s)
        const double encapBoxAlpha = bezierExpoOut(6.8, 7.6, tSec) * (1.0 - bezierSmooth(11.0, 11.8, tSec));
        const double encapWrapT = bezierBackOut(7.8, 9.8, tSec);

        // Phase 3: Encrypted packets streaming through tunnel (10.5s .. 16.5s)
        const double streamAlpha = bezierSmooth(10.5, 11.2, tSec) * (1.0 - bezierSmooth(16.0, 16.7, tSec));

        // Phase 4: Decapsulation & delivery to Target (15.8s .. 19.2s)
        const double decapAlpha = bezierExpoOut(15.6, 16.4, tSec) * (1.0 - bezierSmooth(18.6, 19.6, tSec));
        const double decapT = bezierQuartInOut(16.2, 18.4, tSec);

        SvgXDocument logical{};
        logical.width = 1920.0;
        logical.height = 1080.0;
        logical.root.payload = SvgXGroup{};
        auto& ch = logical.root.asGroup().children;

        // Backdrop
        ch.push_back(makeRect(0.0, 0.0, 1920.0, 1080.0, {9, 13, 24, 255}, true));

        // Base network wires
        ch.push_back(makeLine({kClientX + 70.0, kWireY}, {kVpnX - 70.0, kWireY}, {51, 65, 85, 200}, 4.0, masterAlpha));
        ch.push_back(makeLine({kVpnX + 70.0, kWireY}, {kTargetX - 70.0, kWireY}, {51, 65, 85, 200}, 4.0, masterAlpha));

        // Encrypted Tunnel Sheath (grows smoothly from Client -> VPN Server)
        if (tunnelGrow > 0.005) {
            const double tunStartX = kClientX + 74.0;
            const double tunMaxW = (kVpnX - 74.0) - tunStartX;
            const double tunW = tunMaxW * tunnelGrow;
            ch.push_back(makeRect(
                tunStartX, kWireY - 46.0, tunW, 92.0,
                {16, 185, 129, 28}, true, {52, 211, 153, 220}, 2.6, 46.0, masterAlpha));
            if (tunnelGrow > 0.45) {
                ch.push_back(placeLabel(lblTunnel, kIspX, kWireY + 62.0, masterAlpha * bezierSmooth(0.45, 0.9, tunnelGrow)));
            }
        }

        // ISP / Public Net cloud/globe & Sniffer Eye above wire
        ch.push_back(makeRect(kIspX - 104.0, kWireY - 265.0, 208.0, 130.0,
                              {15, 23, 42, 255}, true, {71, 85, 105, 180}, 1.5, 14.0, masterAlpha));
        ch.push_back(placeCentered(icoGlobe, kIspX - 42.0, kWireY - 212.0, 44.0, 44.0, masterAlpha * 0.85));
        const bool snifferBlocked = (tunnelGrow > 0.75);
        ch.push_back(placeCentered(snifferBlocked ? icoEyeDim : icoEyeRed,
                                   kIspX + 40.0, kWireY - 212.0, 44.0, 44.0, masterAlpha));
        ch.push_back(placeLabel(snifferBlocked ? lblBlocked : lblSniffer, kIspX + 40.0, kWireY - 170.0, masterAlpha));
        ch.push_back(placeLabel(lblIsp, kIspX, kWireY - 300.0, masterAlpha));

        // Sniffer inspection beam
        if (p1Inspect > 0.01) {
            ch.push_back(makeLine({kIspX + 34.0, kWireY - 135.0}, {kIspX, kWireY - 16.0},
                                  {248, 113, 113, 210}, 2.5, masterAlpha * p1Inspect, {8.0, 8.0}));
            ch.push_back(placeLabel(lblExposed, kIspX, kWireY + 56.0, masterAlpha * p1Inspect));
        } else if (snifferBlocked && streamAlpha > 0.05) {
            // Sniffer beam bounces off tunnel wall
            ch.push_back(makeLine({kIspX + 34.0, kWireY - 135.0}, {kIspX + 10.0, kWireY - 50.0},
                                  {100, 116, 139, 170}, 2.0, masterAlpha * streamAlpha * 0.8, {6.0, 8.0}));
        }

        // Topology Nodes: CLIENT, VPN SERVER, TARGET
        auto drawNodeCard = [&](double cx, double cy, const SvgX2d& icon, const SvgX2d& label, SvgXColor border) {
            ch.push_back(makeRect(cx - 72.0, cy - 72.0, 144.0, 144.0,
                                  {16, 23, 40, 255}, true, border, 2.2, 18.0, masterAlpha));
            ch.push_back(placeCentered(icon, cx, cy, 68.0, 68.0, masterAlpha));
            ch.push_back(placeLabel(label, cx, cy + 90.0, masterAlpha));
        };

        drawNodeCard(kClientX, kWireY, icoLaptop, lblClient, {148, 163, 184, 210});
        drawNodeCard(kVpnX, kWireY, icoRouter, lblVpnSrv,
                     tunnelGrow > 0.5 ? SvgXColor{52, 211, 153, 220} : SvgXColor{100, 116, 139, 180});
        drawNodeCard(kTargetX, kWireY, icoServer, lblTarget, {167, 139, 250, 210});

        // Shield badge on VPN Server once tunnel active
        if (tunnelGrow > 0.5) {
            ch.push_back(placeCentered(icoShield, kVpnX + 48.0, kWireY - 48.0, 34.0, 34.0,
                                       masterAlpha * bezierSmooth(0.5, 1.0, tunnelGrow)));
        }

        // Phase 1 Packet: Plaintext exposed
        if (p1Alpha > 0.005) {
            const double px = (kClientX + 90.0) + p1Travel * ((kTargetX - 90.0) - (kClientX + 90.0));
            const SvgXColor pktCol = (p1Inspect > 0.2) ? SvgXColor{248, 113, 113, 255} : SvgXColor{251, 191, 36, 255};
            ch.push_back(makeRect(px - 62.0, kWireY - 24.0, 124.0, 48.0,
                                  {30, 41, 59, 255}, true, pktCol, 2.4, 8.0, masterAlpha * p1Alpha));
            ch.push_back(placeLabel(lblPlain, px, kWireY - 12.0, masterAlpha * p1Alpha));
        }

        // Phase 2 Key Exchange
        if (keyAlpha > 0.005) {
            const double kx1 = (kClientX + 90.0) + keyTravel * ((kVpnX - 90.0) - (kClientX + 90.0));
            const double kx2 = (kVpnX - 90.0) - keyTravel * ((kVpnX - 90.0) - (kClientX + 90.0));
            ch.push_back(placeCentered(icoKey, kx1, kWireY - 36.0, 36.0, 36.0, masterAlpha * keyAlpha));
            ch.push_back(placeCentered(icoKey, kx2, kWireY + 36.0, 36.0, 36.0, masterAlpha * keyAlpha));
            ch.push_back(placeLabel(lblKeyEx, kIspX, kWireY - 64.0, masterAlpha * keyAlpha));
        }

        // Phase 2 Bottom Stage: Encapsulation (Inner Packet wrapped inside Encrypted Outer Packet)
        if (encapBoxAlpha > 0.005) {
            constexpr double bx = 560.0;
            constexpr double by = 710.0;
            constexpr double bw = 800.0;
            constexpr double bh = 240.0;
            ch.push_back(makeRect(bx, by, bw, bh, {14, 20, 36, 255}, true, {56, 189, 248, 170}, 1.8, 14.0, masterAlpha * encapBoxAlpha));
            ch.push_back(placeLabel(lblEncap, 960.0, by + 18.0, masterAlpha * encapBoxAlpha));

            // Outer encrypted capsule closes around inner plaintext packet
            const double outerW = 460.0 - 60.0 * clamp01(encapWrapT);
            const double outerH = 96.0;
            ch.push_back(makeRect(960.0 - 0.5 * outerW, by + 94.0, outerW, outerH,
                                  {16, 185, 129, 32}, true, {52, 211, 153, 230}, 2.6, 14.0,
                                  masterAlpha * encapBoxAlpha * clamp01(encapWrapT * 1.4)));

            // Inner plaintext packet shrinks slightly inside outer wrapper
            const double innerScale = 1.0 - 0.25 * clamp01(encapWrapT);
            const double iw = 230.0 * innerScale;
            const double ih = 58.0 * innerScale;
            ch.push_back(makeRect(960.0 - 0.5 * iw - 35.0 * clamp01(encapWrapT), by + 142.0 - 0.5 * ih, iw, ih,
                                  {30, 41, 59, 255}, true, {251, 191, 36, 220}, 2.0, 8.0,
                                  masterAlpha * encapBoxAlpha));
            ch.push_back(placeLabel(lblPlain, 960.0 - 35.0 * clamp01(encapWrapT), by + 130.0, masterAlpha * encapBoxAlpha));

            if (encapWrapT > 0.35) {
                ch.push_back(placeCentered(icoLock, 960.0 + 125.0, by + 142.0, 38.0, 38.0,
                                           masterAlpha * encapBoxAlpha * bezierSmooth(0.35, 0.85, encapWrapT)));
            }
        }

        // Phase 3: Encrypted Ciphertext Packets streaming through Tunnel
        if (streamAlpha > 0.005) {
            for (int k = 0; k < 3; ++k) {
                const double t0 = 10.6 + static_cast<double>(k) * 1.15;
                const double prog = bezierQuartInOut(t0, t0 + 3.1, tSec);
                const double pAlpha = bezierSmooth(t0, t0 + 0.3, tSec) * (1.0 - bezierSmooth(t0 + 2.8, t0 + 3.1, tSec));
                if (pAlpha <= 0.01) continue;
                const double px = (kClientX + 95.0) + prog * ((kVpnX - 95.0) - (kClientX + 95.0));
                ch.push_back(makeRect(px - 88.0, kWireY - 24.0, 176.0, 48.0,
                                      {13, 42, 42, 255}, true, {52, 211, 153, 240}, 2.4, 10.0,
                                      masterAlpha * streamAlpha * pAlpha));
                ch.push_back(placeCentered(icoLock, px - 62.0, kWireY, 22.0, 22.0, masterAlpha * streamAlpha * pAlpha));
                ch.push_back(placeLabel(lblCipher, px + 14.0, kWireY - 7.0, masterAlpha * streamAlpha * pAlpha));
            }
        }

        // Phase 4: Decapsulation at VPN Server & Delivery to Target
        if (decapAlpha > 0.005) {
            ch.push_back(placeLabel(lblDecap, kVpnX, kWireY - 110.0, masterAlpha * decapAlpha));
            const double px = (kVpnX + 86.0) + decapT * ((kTargetX - 86.0) - (kVpnX + 86.0));
            ch.push_back(makeRect(px - 58.0, kWireY - 22.0, 116.0, 44.0,
                                  {30, 41, 59, 255}, true, {167, 139, 250, 240}, 2.2, 8.0,
                                  masterAlpha * decapAlpha));
            ch.push_back(placeLabel(lblPlain, px, kWireY - 12.0, masterAlpha * decapAlpha));
        }

        // Scale cleanly from 1920x1080 logical units to native 7680x4320 (8K)
        const SvgX2d scaled = SvgX2d(std::move(logical)).transform(
            {.sx = kScale8K, .sy = kScale8K, .tx = 0.0, .ty = 0.0}, "", true);
        SvgXDocument outDoc = scaled.document();
        outDoc.width = static_cast<double>(kWidth);
        outDoc.height = static_cast<double>(kHeight);
        return outDoc;
    };

    GraphicsHub hub;
    if (previewMode) {
        const GpuImageHandle img = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .items = { {.geometry = SvgX2d(renderFrame(previewTimeSec))} },
        });
        hub.exportPng(img, outPath);
        hub.submitAndReclaim();
        std::cout << "Exported 8K VPN preview PNG at t=" << previewTimeSec << "s to: " << outPath << '\n';
        return 0;
    }

    const VideoEncoder encoder = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 65000000,
        .gopSize = kFps,
        .codec = VideoCodecKind::HEVC,
    });

    for (std::uint32_t f = 0; f < kTotalFrames; ++f) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);
        const GpuImageHandle img = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .items = { {.geometry = SvgX2d(renderFrame(tSec))} },
        });
        hub.cmdEncodeVideoFrame(encoder, img, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
        if (f % kFps == 0U) {
            std::cerr << "Frame " << f << " / " << kTotalFrames << '\n';
        }
    }

    std::cout << "Rendered 8K60 VPN Principle video (" << kTotalFrames
              << " frames @ " << kFps << " fps) to: " << outPath << '\n';
    return 0;
}
