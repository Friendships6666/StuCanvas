#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <sstream>
#include <string>

import stucanvas;

namespace fs = std::filesystem;

namespace {

constexpr std::uint32_t kWidth = 2560;
constexpr std::uint32_t kHeight = 1440;
constexpr std::uint32_t kFps = 30;
constexpr std::uint32_t kDurationSec = 60;
constexpr std::uint64_t kTotalFrames = static_cast<std::uint64_t>(kFps) * kDurationSec; // 1800 frames

double wrapMod(double val, double period) noexcept {
    double r = std::fmod(val, period);
    if (r < 0.0) {
        r += period;
    }
    return r;
}

void appendWheel(std::ostringstream& os, double cx, double cy, double r, double angleDeg) {
    // Tire + rim
    os << "<g transform='translate(" << cx << "," << cy << ")'>\n"
       << "  <circle cx='0' cy='0' r='" << r << "' fill='none' stroke='#1e293b' stroke-width='22'/>\n"
       << "  <circle cx='0' cy='0' r='" << (r - 11.0) << "' fill='none' stroke='#cbd5e1' stroke-width='7'/>\n"
       << "  <g transform='rotate(" << angleDeg << ")'>\n";
    for (int i = 0; i < 8; ++i) {
        const double a = static_cast<double>(i) * (std::numbers::pi / 4.0);
        const double x2 = (r - 14.0) * std::cos(a);
        const double y2 = (r - 14.0) * std::sin(a);
        os << "    <line x1='0' y1='0' x2='" << x2 << "' y2='" << y2
           << "' stroke='#94a3b8' stroke-width='3.5'/>\n";
    }
    // Reflector on one spoke
    os << "    <rect x='" << (r * 0.48) << "' y='-6' width='22' height='12' rx='4' fill='#f59e0b'/>\n"
       << "  </g>\n"
       << "  <circle cx='0' cy='0' r='14' fill='#475569' stroke='#e2e8f0' stroke-width='4'/>\n"
       << "</g>\n";
}

void solveTwoLinkLeg(double hipX, double hipY,
                     double footX, double footY,
                     double l1, double l2,
                     double& kneeX, double& kneeY) noexcept {
    const double dx = footX - hipX;
    const double dy = footY - hipY;
    double dist = std::hypot(dx, dy);
    const double maxReach = l1 + l2 - 1e-3;
    const double minReach = std::abs(l1 - l2) + 1e-3;
    if (dist > maxReach) dist = maxReach;
    if (dist < minReach) dist = minReach;

    const double baseAngle = std::atan2(dy, dx);
    const double cosAlpha = std::clamp(
        (l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist), -1.0, 1.0);
    const double alpha = std::acos(cosAlpha);
    // Bend knee forward (+x is forward)
    const double kneeAngle = baseAngle - alpha;
    kneeX = hipX + l1 * std::cos(kneeAngle);
    kneeY = hipY + l1 * std::sin(kneeAngle);
}

std::string buildPelicanFrameSvg(std::uint64_t frameIdx) {
    const double t = static_cast<double>(frameIdx) / static_cast<double>(kFps);
    const double speedPxPerSec = 420.0;
    const double travel = t * speedPxPerSec;

    const double wheelR = 138.0;
    const double wheelCirc = 2.0 * std::numbers::pi * wheelR;
    const double wheelAngleDeg = (travel / wheelCirc) * 360.0;

    // Pedaling cadence synced with travel
    const double pedalRad = (travel / wheelCirc) * 2.0 * std::numbers::pi * 1.15;
    const double pedalDeg = pedalRad * (180.0 / std::numbers::pi);
    const double bodyBob = 7.5 * std::sin(pedalRad * 2.0);
    const double wingFlap = 5.0 * std::sin(t * 2.8);
    const double scarfWave = 10.0 * std::sin(t * 7.5);
    const double beakBob = 2.5 * std::sin(t * 3.6);

    // Subtle day progression across 60 seconds
    const double dayFrac = std::clamp(t / static_cast<double>(kDurationSec), 0.0, 1.0);
    const double sunX = 480.0 + 1500.0 * dayFrac;
    const double sunY = 260.0 - 95.0 * std::sin(dayFrac * std::numbers::pi);

    std::ostringstream os;
    os << std::fixed << std::setprecision(2);
    os << "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 2560 1440'>\n"
       << "<defs>\n"
       << "  <linearGradient id='skyGrad' x1='0%' y1='0%' x2='0%' y2='100%'>\n"
       << "    <stop offset='0%' stop-color='#38bdf8'/>\n"
       << "    <stop offset='55%' stop-color='#bae6fd'/>\n"
       << "    <stop offset='100%' stop-color='#fef3c7'/>\n"
       << "  </linearGradient>\n"
       << "  <linearGradient id='seaGrad' x1='0%' y1='0%' x2='0%' y2='100%'>\n"
       << "    <stop offset='0%' stop-color='#0284c7'/>\n"
       << "    <stop offset='100%' stop-color='#0369a1'/>\n"
       << "  </linearGradient>\n"
       << "  <linearGradient id='roadGrad' x1='0%' y1='0%' x2='0%' y2='100%'>\n"
       << "    <stop offset='0%' stop-color='#475569'/>\n"
       << "    <stop offset='100%' stop-color='#334155'/>\n"
       << "  </linearGradient>\n"
       << "  <linearGradient id='beakGrad' x1='0%' y1='0%' x2='100%' y2='60%'>\n"
       << "    <stop offset='0%' stop-color='#fb923c'/>\n"
       << "    <stop offset='75%' stop-color='#f59e0b'/>\n"
       << "    <stop offset='100%' stop-color='#ef4444'/>\n"
       << "  </linearGradient>\n"
       << "</defs>\n";

    // 1. Sky + Sun
    os << "<rect width='2560' height='1440' fill='url(#skyGrad)'/>\n"
       << "<circle cx='" << sunX << "' cy='" << sunY << "' r='145' fill='#fde047' fill-opacity='0.28'/>\n"
       << "<circle cx='" << sunX << "' cy='" << sunY << "' r='90' fill='#fef08a'/>\n";

    // 2. Drifting Clouds (slow parallax)
    for (int i = 0; i < 6; ++i) {
        const double cx = 2900.0 - wrapMod(travel * 0.08 + static_cast<double>(i) * 520.0, 3200.0);
        const double cy = 170.0 + static_cast<double>((i % 3) * 85);
        const double sc = 0.85 + 0.18 * static_cast<double>(i % 3);
        os << "<g transform='translate(" << cx << "," << cy << ") scale(" << sc << ")' opacity='0.90'>\n"
           << "  <ellipse cx='0' cy='0' rx='110' ry='42' fill='#ffffff'/>\n"
           << "  <circle cx='-48' cy='-20' r='44' fill='#ffffff'/>\n"
           << "  <circle cx='28' cy='-28' r='52' fill='#ffffff'/>\n"
           << "  <circle cx='78' cy='-8' r='34' fill='#ffffff'/>\n"
           << "</g>\n";
    }

    // 3. Distant Coastal Hills (slow-mid parallax)
    const double hillShift = wrapMod(travel * 0.16, 2560.0);
    for (int rep = 0; rep < 2; ++rep) {
        const double ox = static_cast<double>(rep) * 2560.0 - hillShift;
        os << "<path d='M " << ox << " 890 Q " << (ox + 420) << " 700 " << (ox + 920)
           << " 840 T " << (ox + 1850) << " 820 T " << (ox + 2560)
           << " 890 L " << (ox + 2560) << " 980 L " << ox << " 980 Z' fill='#86efac' opacity='0.75'/>\n";
    }

    // 4. Ocean Strip + Shimmer
    os << "<rect x='0' y='880' width='2560' height='120' fill='url(#seaGrad)'/>\n";
    for (int i = 0; i < 14; ++i) {
        const double wx = 2700.0 - wrapMod(travel * 0.25 + static_cast<double>(i) * 210.0, 2900.0);
        const double wy = 915.0 + static_cast<double>((i % 3) * 24);
        os << "<rect x='" << wx << "' y='" << wy << "' width='85' height='5' rx='2.5' fill='#bae6fd' opacity='0.45'/>\n";
    }

    // 5. Coastal Trees / Palm Silhouettes & Boardwalk Posts (mid parallax)
    for (int i = 0; i < 8; ++i) {
        const double tx = 2750.0 - wrapMod(travel * 0.45 + static_cast<double>(i) * 380.0, 3040.0);
        os << "<g transform='translate(" << tx << ",990)'>\n"
           << "  <path d='M -8 0 Q 6 -95 -4 -185 L 10 -185 Q 20 -95 8 0 Z' fill='#78350f'/>\n"
           << "  <ellipse cx='-36' cy='-192' rx='56' ry='20' transform='rotate(-22 -36 -192)' fill='#16a34a'/>\n"
           << "  <ellipse cx='42' cy='-188' rx='58' ry='20' transform='rotate(20 42 -188)' fill='#15803d'/>\n"
           << "  <ellipse cx='4' cy='-215' rx='52' ry='22' fill='#22c55e'/>\n"
           << "</g>\n";
    }

    // 6. Grass Verge + Curb + Road (1:1 ground parallax)
    os << "<rect x='0' y='985' width='2560' height='65' fill='#4ade80'/>\n"
       << "<rect x='0' y='1045' width='2560' height='24' fill='#cbd5e1'/>\n"
       << "<rect x='0' y='1069' width='2560' height='371' fill='url(#roadGrad)'/>\n";

    // Dashed road center line
    for (int i = 0; i < 12; ++i) {
        const double dx = 2750.0 - wrapMod(travel + static_cast<double>(i) * 260.0, 3120.0);
        os << "<rect x='" << dx << "' y='1245' width='135' height='18' rx='9' fill='#facc15'/>\n";
    }

    // Milestone signposts every ~15s (every 6300 px)
    for (int m = 0; m < 4; ++m) {
        const double distSince = travel - static_cast<double>(m) * 4200.0;
        const double sx = 2700.0 - wrapMod(distSince, 4200.0);
        if (sx > -120.0 && sx < 2680.0) {
            os << "<g transform='translate(" << sx << ",1050)'>\n"
               << "  <rect x='-6' y='-115' width='12' height='115' fill='#64748b'/>\n"
               << "  <rect x='-48' y='-155' width='96' height='46' rx='8' fill='#ffffff' stroke='#0f172a' stroke-width='4'/>\n"
               << "  <circle cx='0' cy='-132' r='10' fill='#ef4444'/>\n"
               << "</g>\n";
        }
    }

    // 7. Ground Shadow under Bicycle
    os << "<ellipse cx='1280' cy='1168' rx='360' ry='26' fill='#0f172a' opacity='0.35'/>\n";

    // 8. Bicycle + Pelican Assembly (centered at x=1280, ground contact y=1160)
    const double rearWheelX = 1045.0;
    const double frontWheelX = 1525.0;
    const double wheelY = 1022.0;

    // Crank / bottom bracket
    const double bbX = 1235.0;
    const double bbY = 1018.0;
    const double crankLen = 58.0;

    const double farPedalX = bbX + crankLen * std::cos(pedalRad + std::numbers::pi);
    const double farPedalY = bbY + crankLen * std::sin(pedalRad + std::numbers::pi);
    const double nearPedalX = bbX + crankLen * std::cos(pedalRad);
    const double nearPedalY = bbY + crankLen * std::sin(pedalRad);

    // Seat & Handlebar coordinates
    const double seatX = 1150.0;
    const double seatY = 825.0 + bodyBob * 0.45;
    const double headTubeTopX = 1442.0;
    const double headTubeTopY = 815.0;
    const double handleGripX = 1405.0;
    const double handleGripY = 765.0;

    // Pelican hip & shoulder
    const double hipX = 1168.0;
    const double hipY = 795.0 + bodyBob;
    const double shoulderX = 1255.0;
    const double shoulderY = 735.0 + bodyBob;

    // Solve 2-link leg IK
    double farKneeX = 0.0, farKneeY = 0.0;
    double nearKneeX = 0.0, nearKneeY = 0.0;
    solveTwoLinkLeg(hipX, hipY, farPedalX, farPedalY, 138.0, 138.0, farKneeX, farKneeY);
    solveTwoLinkLeg(hipX, hipY, nearPedalX, nearPedalY, 138.0, 138.0, nearKneeX, nearKneeY);

    // Far leg (behind frame)
    os << "<g>\n"
       << "  <line x1='" << hipX << "' y1='" << hipY << "' x2='" << farKneeX << "' y2='" << farKneeY
       << "' stroke='#ea580c' stroke-width='16' stroke-linecap='round'/>\n"
       << "  <line x1='" << farKneeX << "' y1='" << farKneeY << "' x2='" << farPedalX << "' y2='" << farPedalY
       << "' stroke='#ea580c' stroke-width='14' stroke-linecap='round'/>\n"
       << "  <ellipse cx='" << (farPedalX + 10.0) << "' cy='" << (farPedalY + 4.0)
       << "' rx='24' ry='10' fill='#c2410c'/>\n"
       << "</g>\n";

    // Wheels
    appendWheel(os, rearWheelX, wheelY, wheelR, wheelAngleDeg);
    appendWheel(os, frontWheelX, wheelY, wheelR, wheelAngleDeg);

    // Bicycle Frame (bright coral-red cruiser frame)
    os << "<g stroke-linecap='round' stroke-linejoin='round'>\n"
       // Rear triangle
       << "  <line x1='" << rearWheelX << "' y1='" << wheelY << "' x2='" << bbX << "' y2='" << bbY
       << "' stroke='#e11d48' stroke-width='13'/>\n"
       << "  <line x1='" << rearWheelX << "' y1='" << wheelY << "' x2='1172' y2='865' stroke='#e11d48' stroke-width='11'/>\n"
       // Seat tube & down tube & top tube
       << "  <line x1='" << bbX << "' y1='" << bbY << "' x2='1162' y2='842' stroke='#f43f5e' stroke-width='15'/>\n"
       << "  <line x1='" << bbX << "' y1='" << bbY << "' x2='" << headTubeTopX << "' y2='852' stroke='#f43f5e' stroke-width='16'/>\n"
       << "  <line x1='1170' y1='865' x2='" << headTubeTopX << "' y2='" << headTubeTopY
       << "' stroke='#f43f5e' stroke-width='14'/>\n"
       // Front fork + stem + handlebar
       << "  <line x1='" << headTubeTopX << "' y1='" << headTubeTopY << "' x2='" << frontWheelX << "' y2='" << wheelY
       << "' stroke='#be123c' stroke-width='15'/>\n"
       << "  <line x1='" << headTubeTopX << "' y1='" << headTubeTopY << "' x2='1428' y2='765' stroke='#cbd5e1' stroke-width='12'/>\n"
       << "  <path d='M 1428 765 Q 1408 755 " << handleGripX << " " << handleGripY
       << "' fill='none' stroke='#1e293b' stroke-width='14'/>\n"
       // Seatpost + saddle
       << "  <line x1='1162' y1='842' x2='" << seatX << "' y2='" << seatY << "' stroke='#cbd5e1' stroke-width='11'/>\n"
       << "  <ellipse cx='" << (seatX - 4.0) << "' cy='" << (seatY - 4.0) << "' rx='42' ry='13' fill='#451a03'/>\n"
       << "</g>\n";

    // Chainring + Crank
    os << "<g>\n"
       << "  <circle cx='" << bbX << "' cy='" << bbY << "' r='36' fill='#94a3b8' stroke='#475569' stroke-width='6'/>\n"
       << "  <circle cx='" << bbX << "' cy='" << bbY << "' r='14' fill='#334155'/>\n"
       << "  <g transform='translate(" << bbX << "," << bbY << ") rotate(" << pedalDeg << ")'>\n"
       << "    <line x1='0' y1='0' x2='" << crankLen << "' y2='0' stroke='#e2e8f0' stroke-width='10' stroke-linecap='round'/>\n"
       << "  </g>\n"
       << "</g>\n";

    // Pelican Body, Tail, Scarf, Neck, Head & Iconic Beak
    os << "<g transform='translate(0," << bodyBob << ")'>\n"
       // Wind-blown teal scarf
       << "  <path d='M 1270 675 Q 1185 " << (655.0 + scarfWave) << " 1095 " << (685.0 - scarfWave * 0.7)
       << " Q 1155 " << (710.0 + scarfWave * 0.5) << " 1265 700 Z' fill='#14b8a6'/>\n"
       // Tail feathers
       << "  <path d='M 1095 775 L 1018 740 L 1045 785 L 1012 802 L 1095 812 Z' fill='#e2e8f0' stroke='#94a3b8' stroke-width='3'/>\n"
       // Main white/cream plumage torso
       << "  <ellipse cx='1195' cy='762' rx='112' ry='78' transform='rotate(-14 1195 762)' fill='#ffffff' stroke='#cbd5e1' stroke-width='4'/>\n"
       // Neck curve
       << "  <path d='M 1255 730 Q 1308 665 1302 585 Q 1296 530 1335 518' fill='none' stroke='#ffffff' stroke-width='54' stroke-linecap='round'/>\n"
       // Head
       << "  <circle cx='1345' cy='522' r='48' fill='#ffffff' stroke='#cbd5e1' stroke-width='3'/>\n"
       // Crest feathers
       << "  <path d='M 1318 482 Q 1285 452 1265 468 Q 1295 486 1312 496 Z' fill='#f8fafc' stroke='#cbd5e1' stroke-width='2'/>\n"
       // Iconic Pelican Beak + Gular Pouch
       << "  <g transform='translate(1380,520) rotate(" << beakBob << ")'>\n"
       << "    <path d='M 0 -16 L 195 4 Q 208 8 192 18 L 0 10 Z' fill='url(#beakGrad)' stroke='#c2410c' stroke-width='3'/>\n"
       << "    <path d='M 0 10 L 182 14 Q 145 78 65 72 Q 12 66 0 22 Z' fill='#fde047' stroke='#d97706' stroke-width='3'/>\n"
       << "  </g>\n"
       // Eye + highlight
       << "  <circle cx='1355' cy='510' r='11' fill='#0f172a'/>\n"
       << "  <circle cx='1359' cy='506' r='3.5' fill='#ffffff'/>\n"
       // Layered Wing (reaching toward handlebars + gentle flap)
       << "  <g transform='translate(" << shoulderX << "," << (shoulderY - bodyBob) << ") rotate(" << wingFlap << ")'>\n"
       << "    <path d='M -45 -10 Q 55 -35 150 28 Q 75 68 -30 48 Q -65 25 -45 -10 Z' fill='#f1f5f9' stroke='#94a3b8' stroke-width='3.5'/>\n"
       << "    <path d='M -15 8 Q 62 -4 125 26' fill='none' stroke='#cbd5e1' stroke-width='4' stroke-linecap='round'/>\n"
       << "  </g>\n"
       << "</g>\n";

    // Near leg (in front of frame)
    os << "<g>\n"
       << "  <line x1='" << hipX << "' y1='" << hipY << "' x2='" << nearKneeX << "' y2='" << nearKneeY
       << "' stroke='#f97316' stroke-width='17' stroke-linecap='round'/>\n"
       << "  <line x1='" << nearKneeX << "' y1='" << nearKneeY << "' x2='" << nearPedalX << "' y2='" << nearPedalY
       << "' stroke='#f97316' stroke-width='15' stroke-linecap='round'/>\n"
       << "  <ellipse cx='" << (nearPedalX + 12.0) << "' cy='" << (nearPedalY + 4.0)
       << "' rx='26' ry='11' fill='#ea580c' stroke='#9a3412' stroke-width='2.5'/>\n"
       << "</g>\n";

    os << "</svg>\n";
    return os.str();
}

} // namespace

int main() {
    using namespace stucanvas::graphics;
    using namespace stucanvas::svgx;

    fs::create_directories("export");
    const std::string outputPath = "export/pelican_bicycle_2k_60s.mp4";

    GraphicsHubConfig cfg{};
    cfg.enableValidation = false; // High-throughput 2K 60s video export
    cfg.enableShaderBinaryCache = true;
    GraphicsHub hub(cfg);

    if (!hub.hardwareVideoEncodeActive()) {
        std::cerr << "Hardware Vulkan video encode is not active on this GPU.\n";
        return 1;
    }

    const VideoEncoderHandle enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outputPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 16000000, // 16 Mbps for crisp 2K60s vector animation
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    std::cout << "Rendering " << kTotalFrames << " frames (" << kWidth << "x" << kHeight
              << " @ " << kFps << " fps, 60s) -> " << outputPath << "...\n";

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        const SvgXDocument doc = parseSvgX(buildPelicanFrameSvg(f));
        const GpuImageHandle frameImg = hub.renderSvgX(kWidth, kHeight, doc);
        hub.encodeVideoFrame(enc, frameImg, static_cast<std::int64_t>(f));
        static_cast<void>(hub.submitAndReclaim());

        if (f == 150) {
            hub.exportPng(frameImg, "export/pelican_preview_t05.png");
        } else if (f == 900) {
            hub.exportPng(frameImg, "export/pelican_preview_t30.png");
        }

        if ((f + 1) % 300 == 0) {
            std::cout << "  progress: " << (f + 1) << " / " << kTotalFrames << " frames\n";
        }
    }

    hub.finishVideoEncoder(enc);
    const std::uint64_t encodedCount = hub.encodedVideoFrameCount(enc);
    hub.waitIdle();

    std::cout << "Done! Encoded " << encodedCount << " frames to " << outputPath
              << " (" << fs::file_size(outputPath) << " bytes)\n";
    return 0;
}
