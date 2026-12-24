import std;
import stucanvas;

namespace {

using namespace stucanvas::modeling;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;
using namespace stucanvas::sound;

constexpr std::uint32_t kWidth = 1280;
constexpr std::uint32_t kHeight = 720;
constexpr std::uint32_t kFps = 60;
constexpr std::uint64_t kTotalFrames = 720; // 12.0 seconds @ 60fps
constexpr double kPi = 3.14159265358979323846;

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }

double easeOutCubic(double t) {
    const double u = 1.0 - clamp01(t);
    return 1.0 - u * u * u;
}

GpuImageHandle renderTypstLayer(GraphicsHub& hub,
                                GeoArtDag& dag,
                                const std::string& typstSrc,
                                std::uint32_t w,
                                std::uint32_t h) {
    SvgXDocument doc = createSVGXFromTypst({
        .typstSourceOrPath = typstSrc,
        .targetCanvasRect = {.maxX = static_cast<double>(w), .maxY = static_cast<double>(h)},
    });
    doc.width = static_cast<double>(w);
    doc.height = static_cast<double>(h);
    const std::uint32_t node = dag.createSvgX(std::move(doc));
    return hub.cmdDraw(DrawRequest{
        .width = w,
        .height = h,
        .dag = &dag,
        .items = {{.nodeId = node}},
    });
}

std::string makeHeaderTypst() {
    return R"(#set page(width: 1280pt, height: 84pt, margin: (x: 36pt, y: 14pt), fill: none)
#set text(font: ("HarmonyOS Sans SC", "Noto Sans CJK SC"), fill: rgb("#f8fafc"))
#grid(columns: (auto, 1fr, auto), align: horizon, gutter: 16pt,
  box(inset: (x: 14pt, y: 6pt), radius: 8pt, fill: rgb("#0ea5e928"), stroke: 1.5pt + rgb("#38bdf8"))[
    #text(size: 16pt, weight: "bold", fill: rgb("#7dd3fc"))[● STUCANVAS.SOUND 2D 音画同步验证]
  ],
  text(size: 16pt, weight: "medium", fill: rgb("#94a3b8"))[  无状态立即模式 · f64 亚帧时间分辨率 · 多格式解码混音],
  box(inset: (x: 14pt, y: 6pt), radius: 8pt, fill: rgb("#0f172acc"), stroke: 1pt + rgb("#334155"))[
    #text(size: 14pt, weight: "bold", fill: rgb("#34d399"))[1280×720 @ 60 FPS | 48 kHz AAC]
  ]
)
)";
}

std::string makeStageBannerTypst(int stageIdx) {
    struct StageDesc {
        const char* badge;
        const char* title;
        const char* detail;
        const char* accent;
    };
    constexpr StageDesc stages[4] = {
        {
            "STAGE 1 · 0.0s - 3.0s",
            "激光扫描节拍门 & 连续调用 2 次叠加验证",
            "0.5s / 1.0s: bell.oga (×1)   |   1.5s: bell.oga (连续调用 ×2 叠加)   |   2.0s: shutter (×1)   |   2.5s: shutter (×2 + 4.17ms 亚帧偏移)",
            "#38bdf8",
        },
        {
            "STAGE 2 · 3.0s - 6.0s",
            "左右声道物理碰撞定位 (Stereo Panning Sync)",
            "3.20s 撞击左侧音箱板: audio-channel-front-left.oga (pan = -1.0)   |   4.60s 撞击右侧音箱板: audio-channel-front-right.oga (pan = +1.0)",
            "#f59e0b",
        },
        {
            "STAGE 3 · 6.0s - 9.0s",
            "f64 极限时间分辨率 (脱离 FPS 量化) & 变速变调",
            "6.20s / 6.45s / 6.70s / 6.95s 亚帧碰撞触发 bell.oga   |   7.40s: complete.oga (1.35x 升调)   |   8.20s: complete.oga (0.80x 降调)",
            "#a855f7",
        },
        {
            "STAGE 4 · 9.0s - 12.0s",
            "本地录音文件与提示音实时叠加混音 (MP4/M4A + OGG)",
            "9.00s 起播放本地 录音10.mp3 (gain = 0.85)   |   11.00s 叠加触发 complete.oga 结束提示音",
            "#10b981",
        },
    };
    const auto& st = stages[std::clamp(stageIdx, 0, 3)];
    std::ostringstream oss;
    oss << "#set page(width: 1208pt, height: 112pt, margin: (x: 24pt, y: 14pt), fill: rgb(\"#0b1224e6\"))\n"
        << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), fill: rgb(\"#f8fafc\"))\n"
        << "#box(inset: (x: 10pt, y: 4pt), radius: 999pt, fill: rgb(\"" << st.accent
        << "26\"), stroke: 1pt + rgb(\"" << st.accent << "\"))[\n"
        << "  #text(size: 12pt, weight: \"bold\", fill: rgb(\"" << st.accent << "\"))[" << st.badge << "]\n"
        << "]\n"
        << "#v(6pt)\n"
        << "#text(size: 23pt, weight: \"bold\", fill: rgb(\"#ffffff\"))[" << st.title << "]\n"
        << "#v(4pt)\n"
        << "#text(size: 14pt, fill: rgb(\"#cbd5e1\"))[" << st.detail << "]\n";
    return oss.str();
}

struct TriggerEvent {
    double timeSec{0.0};
    std::string label{};
    std::string colorHex{"#38bdf8"};
    int count{1};
};

std::string buildSceneSvg(double tSec,
                          std::uint64_t frameIdx,
                          std::size_t activeVoices,
                          const std::vector<TriggerEvent>& recentEvents) {
    std::ostringstream svg;
    svg << R"SVG(<svg xmlns="http://www.w3.org/2000/svg" width="1280" height="720" viewBox="0 0 1280 720">)SVG"
        << R"SVG(<defs>)SVG"
        << R"SVG(<linearGradient id="bgGrad" x1="0" y1="0" x2="1" y2="1">)SVG"
        << R"SVG(<stop offset="0%" stop-color="#060b19"/>)SVG"
        << R"SVG(<stop offset="55%" stop-color="#0c162d"/>)SVG"
        << R"SVG(<stop offset="100%" stop-color="#07101f"/>)SVG"
        << R"SVG(</linearGradient>)SVG"
        << R"SVG(</defs>)SVG"
        << R"SVG(<rect x="0" y="0" width="1280" height="720" fill="url(#bgGrad)"/>)SVG";

    // Subtle background grid
    for (int gx = 64; gx < 1280; gx += 64) {
        svg << "<line x1=\"" << gx << "\" y1=\"84\" x2=\"" << gx
            << "\" y2=\"670\" stroke=\"#1e293b\" stroke-width=\"1\" stroke-opacity=\"0.45\"/>";
    }
    for (int gy = 128; gy < 670; gy += 64) {
        svg << "<line x1=\"36\" y1=\"" << gy << "\" x2=\"1244\" y2=\"" << gy
            << "\" stroke=\"#1e293b\" stroke-width=\"1\" stroke-opacity=\"0.45\"/>";
    }

    // Main stage arena frame (y: 205 .. 575)
    svg << R"(<rect x="36" y="205" width="1208" height="370" rx="18" fill="#091122" fill-opacity="0.88" stroke="#334155" stroke-width="2"/>)";

    const int stageIdx = std::min(3, static_cast<int>(tSec / 3.0));

    if (stageIdx == 0) {
        // Stage 1: Laser scanner crossing 5 gates at t = 0.5, 1.0, 1.5, 2.0, 2.5
        constexpr double gateTimes[5] = {0.50, 1.00, 1.50, 2.00, 2.50};
        constexpr const char* gateLabels[5] = {
            "0.50s BELL x1",
            "1.00s BELL x1",
            "1.50s BELL x2",
            "2.00s SHUTTER x1",
            "2.50s SHUTTER x2",
        };
        constexpr const char* gateColors[5] = {
            "#38bdf8",
            "#38bdf8",
            "#fbbf24",
            "#e879f9",
            "#fbbf24",
        };

        // Scanner X maps t in [0.0, 3.0] -> x in [120, 1160]
        const double scanX = 120.0 + clamp01(tSec / 3.0) * 1040.0;

        for (int i = 0; i < 5; ++i) {
            const double gx = 120.0 + (gateTimes[i] / 3.0) * 1040.0;
            const double dt = tSec - gateTimes[i];
            const double flash = (dt >= 0.0 && dt < 0.45) ? (1.0 - easeOutCubic(dt / 0.45)) : 0.0;
            const double radius = 20.0 + flash * ((i == 2 || i == 4) ? 54.0 : 34.0);

            svg << "<line x1=\"" << gx << "\" y1=\"230\" x2=\"" << gx
                << "\" y2=\"550\" stroke=\"" << gateColors[i] << "\" stroke-width=\""
                << (2.0 + flash * 5.0) << "\" stroke-opacity=\"" << (0.35 + 0.65 * flash) << "\"/>";

            if (flash > 0.01) {
                svg << "<circle cx=\"" << gx << "\" cy=\"390\" r=\"" << radius
                    << "\" fill=\"" << gateColors[i] << "\" fill-opacity=\"" << (0.35 * flash)
                    << "\" stroke=\"" << gateColors[i] << "\" stroke-width=\"3\"/>";
                if (i == 2 || i == 4) {
                    svg << "<circle cx=\"" << gx << "\" cy=\"390\" r=\"" << (radius * 1.45)
                        << "\" fill=\"none\" stroke=\"#fde047\" stroke-width=\"2.5\" stroke-opacity=\""
                        << (0.85 * flash) << "\"/>";
                }
            }

            svg << "<circle cx=\"" << gx << "\" cy=\"390\" r=\"" << (12.0 + flash * 8.0)
                << "\" fill=\"" << gateColors[i] << "\"/>";
            svg << "<text x=\"" << gx << "\" y=\"252\" text-anchor=\"middle\" fill=\""
                << gateColors[i] << "\" font-family=\"monospace\" font-size=\"15\" font-weight=\"bold\">"
                << gateLabels[i] << "</text>";
        }

        // Camera flash border at 2.0s and 2.5s
        for (double st : {2.00, 2.50}) {
            const double dt = tSec - st;
            if (dt >= 0.0 && dt < 0.18) {
                const double a = 0.45 * (1.0 - dt / 0.18);
                svg << "<rect x=\"40\" y=\"209\" width=\"1200\" height=\"362\" rx=\"16\" fill=\"#ffffff\" fill-opacity=\""
                    << a << "\"/>";
            }
        }

        // Laser beam
        svg << "<line x1=\"" << scanX << "\" y1=\"220\" x2=\"" << scanX
            << "\" y2=\"560\" stroke=\"#f43f5e\" stroke-width=\"4\"/>";
        svg << "<circle cx=\"" << scanX << "\" cy=\"390\" r=\"10\" fill=\"#ffffff\" stroke=\"#f43f5e\" stroke-width=\"3\"/>";
    } else if (stageIdx == 1) {
        // Stage 2: Stereo Left / Right Speaker Impact
        // 3.0 -> 3.2: travel to Left Pad (x=210)
        // 3.2 -> 4.6: travel from Left Pad (x=210) to Right Pad (x=1070)
        // 4.6 -> 6.0: bounce back toward center (x=640)
        double orbX = 640.0;
        if (tSec < 3.20) {
            const double u = (tSec - 3.00) / 0.20;
            orbX = 640.0 - u * (640.0 - 210.0);
        } else if (tSec < 4.60) {
            const double u = (tSec - 3.20) / 1.40;
            orbX = 210.0 + u * (1070.0 - 210.0);
        } else {
            const double u = clamp01((tSec - 4.60) / 1.40);
            orbX = 1070.0 - u * (1070.0 - 640.0);
        }

        const double dtLeft = tSec - 3.20;
        const double flashLeft = (dtLeft >= 0.0 && dtLeft < 1.35) ? (1.0 - easeOutCubic(dtLeft / 1.35)) : 0.0;
        const double dtRight = tSec - 4.60;
        const double flashRight = (dtRight >= 0.0 && dtRight < 1.35) ? (1.0 - easeOutCubic(dtRight / 1.35)) : 0.0;

        // Left Speaker Pad
        svg << "<rect x=\"90\" y=\"250\" width=\"200\" height=\"280\" rx=\"20\" fill=\"#0ea5e9\" fill-opacity=\""
            << (0.14 + 0.45 * flashLeft) << "\" stroke=\"#38bdf8\" stroke-width=\"" << (2.5 + 4.0 * flashLeft) << "\"/>";
        svg << R"(<text x="190" y="382" text-anchor="middle" fill="#e0f2fe" font-family="monospace" font-size="22" font-weight="bold">LEFT (pan -1)</text>)";
        svg << R"(<text x="190" y="414" text-anchor="middle" fill="#7dd3fc" font-family="monospace" font-size="15">t = 3.200 s</text>)";

        // Right Speaker Pad
        svg << "<rect x=\"990\" y=\"250\" width=\"200\" height=\"280\" rx=\"20\" fill=\"#f97316\" fill-opacity=\""
            << (0.14 + 0.45 * flashRight) << "\" stroke=\"#fb923c\" stroke-width=\"" << (2.5 + 4.0 * flashRight) << "\"/>";
        svg << R"(<text x="1090" y="382" text-anchor="middle" fill="#ffedd5" font-family="monospace" font-size="22" font-weight="bold">RIGHT (pan +1)</text>)";
        svg << R"(<text x="1090" y="414" text-anchor="middle" fill="#fdba74" font-family="monospace" font-size="15">t = 4.600 s</text>)";

        if (flashLeft > 0.01) {
            svg << "<circle cx=\"290\" cy=\"390\" r=\"" << (30.0 + (1.0 - flashLeft) * 140.0)
                << "\" fill=\"none\" stroke=\"#38bdf8\" stroke-width=\"3\" stroke-opacity=\"" << flashLeft << "\"/>";
        }
        if (flashRight > 0.01) {
            svg << "<circle cx=\"990\" cy=\"390\" r=\"" << (30.0 + (1.0 - flashRight) * 140.0)
                << "\" fill=\"none\" stroke=\"#fb923c\" stroke-width=\"3\" stroke-opacity=\"" << flashRight << "\"/>";
        }

        // Track & Orb
        svg << R"(<line x1="290" y1="390" x2="990" y2="390" stroke="#334155" stroke-width="4" stroke-dasharray="10 8"/>)";
        svg << "<circle cx=\"" << orbX << "\" cy=\"390\" r=\"24\" fill=\"#f8fafc\" stroke=\"#38bdf8\" stroke-width=\"4\"/>";
    } else if (stageIdx == 2) {
        // Stage 3: f64 sub-frame impacts + rate-shifted complete.oga
        constexpr double impactTimes[4] = {6.20, 6.45, 6.70, 6.95};
        for (int i = 0; i < 4; ++i) {
            const double bx = 170.0 + i * 165.0;
            const double dt = tSec - impactTimes[i];
            const double flash = (dt >= 0.0 && dt < 0.35) ? (1.0 - easeOutCubic(dt / 0.35)) : 0.0;
            const double bounceY = 475.0 - std::abs(std::sin((tSec - impactTimes[i]) * kPi / 0.25)) * 150.0;

            svg << "<rect x=\"" << (bx - 55.0) << "\" y=\"495\" width=\"110\" height=\"16\" rx=\"8\" fill=\"#c084fc\" fill-opacity=\""
                << (0.35 + 0.65 * flash) << "\"/>";
            svg << "<circle cx=\"" << bx << "\" cy=\"" << bounceY << "\" r=\"" << (18.0 + flash * 6.0)
                << "\" fill=\"#e879f9\"/>";
            svg << "<text x=\"" << bx << "\" y=\"535\" text-anchor=\"middle\" fill=\"#d8b4fe\" font-family=\"monospace\" font-size=\"14\">"
                << std::fixed << std::setprecision(2) << impactTimes[i] << "s</text>";
        }

        // Two rate bars on the right side (7.40s @ 1.35x, 8.20s @ 0.80x)
        const double pFast = clamp01((tSec - 7.40) / 0.80);
        const double pSlow = clamp01((tSec - 8.20) / 1.35);

        svg << R"(<text x="820" y="285" fill="#e9d5ff" font-family="monospace" font-size="16" font-weight="bold">7.40s: complete.oga (1.35x)</text>)";
        svg << R"(<rect x="820" y="300" width="360" height="28" rx="8" fill="#1e1b4b" stroke="#8b5cf6" stroke-width="2"/>)";
        svg << "<rect x=\"822\" y=\"302\" width=\"" << (356.0 * pFast)
            << "\" height=\"24\" rx=\"6\" fill=\"#a855f7\"/>";

        svg << R"(<text x="820" y="395" fill="#e9d5ff" font-family="monospace" font-size="16" font-weight="bold">8.20s: complete.oga (0.80x)</text>)";
        svg << R"(<rect x="820" y="410" width="360" height="28" rx="8" fill="#1e1b4b" stroke="#8b5cf6" stroke-width="2"/>)";
        svg << "<rect x=\"822\" y=\"412\" width=\"" << (356.0 * pSlow)
            << "\" height=\"24\" rx=\"6\" fill=\"#38bdf8\"/>";
    } else {
        // Stage 4: Local MP3/M4A track playback + 11.00s complete.oga overlay
        const double prog = clamp01((tSec - 9.00) / 3.00);
        svg << R"(<text x="90" y="275" fill="#6ee7b7" font-family="monospace" font-size="20" font-weight="bold">LOCAL FILE: /home/friendships666/下载/录音10.mp3 (gain 0.85)</text>)";

        // Animated equalizer bars synced to elapsed time
        for (int b = 0; b < 32; ++b) {
            const double bx = 90.0 + b * 34.0;
            const double wave = 0.25 + 0.75 * std::abs(std::sin(tSec * 7.5 + b * 0.45) * std::cos(tSec * 3.1 - b * 0.22));
            const double bh = 24.0 + wave * 145.0;
            const double by = 475.0 - bh;
            svg << "<rect x=\"" << bx << "\" y=\"" << by << "\" width=\"22\" height=\"" << bh
                << "\" rx=\"5\" fill=\"#10b981\" fill-opacity=\"0.85\"/>";
        }

        // Progress bar
        svg << R"(<rect x="90" y="500" width="1100" height="20" rx="10" fill="#064e3b" stroke="#34d399" stroke-width="2"/>)";
        svg << "<rect x=\"92\" y=\"502\" width=\"" << (1096.0 * prog)
            << "\" height=\"16\" rx=\"8\" fill=\"#34d399\"/>";

        // 11.00s Finale overlay badge
        if (tSec >= 11.00) {
            const double pop = easeOutCubic((tSec - 11.00) / 0.25);
            svg << "<rect x=\"430\" y=\"295\" width=\"420\" height=\"110\" rx=\"18\" fill=\"#065f46\" fill-opacity=\""
                << (0.92 * pop) << "\" stroke=\"#fbbf24\" stroke-width=\"3\"/>";
            svg << R"(<text x="640" y="345" text-anchor="middle" fill="#fef08a" font-family="monospace" font-size="24" font-weight="bold">11.00s: COMPLETE.OGA</text>)";
            svg << R"(<text x="640" y="378" text-anchor="middle" fill="#d1fae5" font-family="monospace" font-size="16">FINALE CHIME OVERLAY</text>)";
        }
    }

    // Bottom Live Telemetry & Trigger Event Strip (y: 590 .. 692)
    svg << R"(<rect x="36" y="590" width="1208" height="96" rx="14" fill="#0b1224" fill-opacity="0.95" stroke="#1e293b" stroke-width="2"/>)";
    svg << "<text x=\"60\" y=\"626\" fill=\"#f8fafc\" font-family=\"monospace\" font-size=\"20\" font-weight=\"bold\">"
        << "TIME: " << std::fixed << std::setprecision(3) << tSec << " s   |   FRAME: "
        << std::setw(3) << std::setfill('0') << frameIdx << " / " << kTotalFrames
        << "   |   ACTIVE VOICES: " << activeVoices << "</text>";

    if (!recentEvents.empty()) {
        const auto& ev = recentEvents.back();
        const double age = tSec - ev.timeSec;
        const char* statusTag = (age < 0.35) ? "[TRIGGERED NOW!]" : "[LAST TRIGGER]";
        svg << "<text x=\"60\" y=\"664\" fill=\"" << ev.colorHex
            << "\" font-family=\"monospace\" font-size=\"18\" font-weight=\"bold\">"
            << statusTag << " t=" << std::fixed << std::setprecision(4) << ev.timeSec
            << "s -> " << ev.label << " (calls=" << ev.count << ")</text>";
    } else {
        svg << R"(<text x="60" y="664" fill="#64748b" font-family="monospace" font-size="18">[WAITING FOR FIRST AUDIO TRIGGER AT t=0.500s...]</text>)";
    }

    svg << "</svg>";
    return svg.str();
}

} // namespace

int main(int argc, char** argv) {
    bool openWindow = false;
    std::string outPath = "exports/sound_sync_2d_demo.mp4";
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--window") {
            openWindow = true;
        } else if (arg == "--out" && i + 1 < argc) {
            outPath = argv[++i];
        }
    }

    std::filesystem::create_directories(std::filesystem::path(outPath).parent_path());

    GraphicsHub hub(GraphicsHubConfig{
        .enableValidation = false,
        .enableWindowPresentation = openWindow,
    });
    SoundHub sound(hub, SoundHubConfig{
        .outputSampleRate = 48000,
        .outputChannels = 2,
        .masterVolume = 1.0f,
        .enableSdlPlayback = false,
    });

    // Load local audio files from the user's device synchronously via stucanvas.sound
    const SoundHandle sndBell = sound.cmdCreateSound("/usr/share/sounds/freedesktop/stereo/bell.oga");
    const SoundHandle sndShutter = sound.cmdCreateSound("/usr/share/sounds/freedesktop/stereo/camera-shutter.oga");
    const SoundHandle sndLeft = sound.cmdCreateSound("/usr/share/sounds/freedesktop/stereo/audio-channel-front-left.oga");
    const SoundHandle sndRight = sound.cmdCreateSound("/usr/share/sounds/freedesktop/stereo/audio-channel-front-right.oga");
    const SoundHandle sndComplete = sound.cmdCreateSound("/usr/share/sounds/freedesktop/stereo/complete.oga");
    const SoundHandle sndVoiceM4a = sound.cmdCreateSound("/home/friendships666/下载/录音10.mp3");

    GeoArtDag dag;
    const GpuImageHandle headerImg = renderTypstLayer(hub, dag, makeHeaderTypst(), 1280, 84);
    std::array<GpuImageHandle, 4> stageBannerImgs{};
    for (int s = 0; s < 4; ++s) {
        stageBannerImgs[static_cast<std::size_t>(s)] =
            renderTypstLayer(hub, dag, makeStageBannerTypst(s), 1208, 112);
    }

    PresentWindowHandle win{};
    if (openWindow) {
        win = hub.createPresentWindow(PresentWindowConfig{
            .title = "StuCanvas 2D Audio-Visual Sync Verification",
            .width = kWidth,
            .height = kHeight,
            .resizable = true,
            .presentMode = WindowPresentMode::VSync,
        });
    }

    const VideoEncoder enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 12'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
        .enableAudio = true,
        .audioSampleRate = 48000,
        .audioChannels = 2,
        .audioBitrate = 192000,
    });

    std::vector<TriggerEvent> recentEvents;
    const double frameDt = 1.0 / static_cast<double>(kFps);

    const auto inCurrentFrame = [&](double eventTimeSec, double frameStartSec) -> bool {
        return eventTimeSec >= frameStartSec && eventTimeSec < (frameStartSec + frameDt);
    };

    // Schedule the soundtrack once, independently of the video frame loop.
    sound.playSound(sndBell, {.gain = 0.90f, .atTimeSec = 0.50});
    sound.playSound(sndBell, {.gain = 0.90f, .atTimeSec = 1.00});
    sound.playSound(sndBell, {.gain = 0.85f, .atTimeSec = 1.50});
    sound.playSound(sndBell, {.gain = 0.85f, .atTimeSec = 1.50});
    sound.playSound(sndShutter, {.gain = 0.95f, .atTimeSec = 2.00});
    sound.playSound(sndShutter, {.gain = 0.85f, .atTimeSec = 2.50});
    sound.playSound(sndShutter, {.gain = 0.85f, .atTimeSec = 2.50 + (1.0 / 240.0)});
    sound.playSound(sndLeft, {.pan = -1.0f, .atTimeSec = 3.20});
    sound.playSound(sndRight, {.pan = +1.0f, .atTimeSec = 4.60});
    sound.playSound(sndComplete, {
        .gain = 0.90f, .pan = -0.35f, .playbackRate = 1.35, .atTimeSec = 7.40,
    });
    sound.playSound(sndComplete, {
        .gain = 0.90f, .pan = +0.35f, .playbackRate = 0.80, .atTimeSec = 8.20,
    });
    sound.playSound(sndVoiceM4a, SoundPlayOptions{
        .gain = 0.85f,
        .pan = 0.0f,
        .playbackRate = 1.0,
        .startOffsetSec = 1.0,
        .atTimeSec = 9.00,
    });
    sound.playSound(sndComplete, {.gain = 0.95f, .atTimeSec = 11.00});
    for (double bounceT : {6.20, 6.45, 6.70, 6.95}) {
        sound.playSound(sndBell, {.gain = 0.85f, .atTimeSec = bounceT});
    }

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        if (openWindow) {
            for (const auto& ev : hub.pollWindowEvents()) {
                if (ev.closed) {
                    return 0;
                }
            }
        }

        const double tSec = static_cast<double>(f) * frameDt;

        // Stage 1 triggers (0.0s - 3.0s)
        if (inCurrentFrame(0.50, tSec)) {
            recentEvents.push_back({0.50, "bell.oga (Single Trigger)", "#38bdf8", 1});
        }
        if (inCurrentFrame(1.00, tSec)) {
            recentEvents.push_back({1.00, "bell.oga (Single Trigger)", "#38bdf8", 1});
        }
        if (inCurrentFrame(1.50, tSec)) {
            recentEvents.push_back({1.50, "bell.oga (DOUBLE TRIGGER x2)", "#fbbf24", 2});
        }
        if (inCurrentFrame(2.00, tSec)) {
            recentEvents.push_back({2.00, "camera-shutter.oga (Single)", "#e879f9", 1});
        }
        if (inCurrentFrame(2.50, tSec)) {
            recentEvents.push_back({2.50, "camera-shutter.oga (DOUBLE + 4.17ms f64 offset)", "#fbbf24", 2});
        }

        // Stage 2 triggers (3.0s - 6.0s): Stereo Left / Right
        if (inCurrentFrame(3.20, tSec)) {
            recentEvents.push_back({3.20, "audio-channel-front-left.oga (pan=-1.0)", "#38bdf8", 1});
        }
        if (inCurrentFrame(4.60, tSec)) {
            recentEvents.push_back({4.60, "audio-channel-front-right.oga (pan=+1.0)", "#fb923c", 1});
        }

        // Stage 3 triggers (6.0s - 9.0s): f64 sub-frame continuous bounces + playbackRate
        for (double bounceT : {6.20, 6.45, 6.70, 6.95}) {
            if (inCurrentFrame(bounceT, tSec)) {
                recentEvents.push_back({bounceT, "bell.oga (f64 sub-frame impact)", "#c084fc", 1});
            }
        }
        if (inCurrentFrame(7.40, tSec)) {
            recentEvents.push_back({7.40, "complete.oga (playbackRate=1.35x)", "#a855f7", 1});
        }
        if (inCurrentFrame(8.20, tSec)) {
            recentEvents.push_back({8.20, "complete.oga (playbackRate=0.80x)", "#38bdf8", 1});
        }

        // Stage 4 triggers (9.0s - 12.0s): Local MP3/M4A voice recording + SFX overlay
        if (inCurrentFrame(9.00, tSec)) {
            recentEvents.push_back({9.00, "录音10.mp3 (Local Recording Stream)", "#10b981", 1});
        }
        if (inCurrentFrame(11.00, tSec)) {
            recentEvents.push_back({11.00, "complete.oga (Finale Overlay)", "#fde047", 1});
        }

        const int stageIdx = std::min(3, static_cast<int>(tSec / 3.0));
        SvgXDocument sceneDoc = parseSvgX(buildSceneSvg(tSec, f, sound.activeVoiceCount(), recentEvents));
        const std::uint32_t sceneNode = dag.createSvgX(std::move(sceneDoc));
        const GpuImageHandle bgImg = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .dag = &dag,
            .items = {{.nodeId = sceneNode}},
        });

        std::vector<BlendLayer> overlays;
        overlays.push_back(BlendLayer{
            .image = headerImg,
            .destTopLeftX = 0.0f,
            .destTopLeftY = 0.0f,
            .opacity = 1.0f,
        });
        overlays.push_back(BlendLayer{
            .image = stageBannerImgs[static_cast<std::size_t>(stageIdx)],
            .destTopLeftX = 36.0f,
            .destTopLeftY = 84.0f,
            .opacity = 1.0f,
        });

        const GpuImageHandle finalFrame = hub.cmdBlendImages(bgImg, overlays, kWidth, kHeight);
        hub.cmdEncodeVideoFrame(enc, finalFrame, static_cast<std::int64_t>(f));
        if (openWindow) {
            hub.cmdPresentImage(win, finalFrame);
        }
        hub.submitAndReclaim();
    }

    std::cout << "2D sound-synced animation exported: " << outPath << "\n";
    return 0;
}
