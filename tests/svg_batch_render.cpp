#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

import stucanvas;

namespace fs = std::filesystem;

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0] << " <output_dir> <svg_list_file>\n";
        return 2;
    }

    const fs::path outDir(argv[1]);
    const fs::path listFile(argv[2]);
    fs::create_directories(outDir);

    std::ifstream listIn(listFile);
    if (!listIn) {
        std::cerr << "Failed to open list file: " << listFile << "\n";
        return 2;
    }

    std::vector<fs::path> svgFiles;
    std::string line;
    while (std::getline(listIn, line)) {
        if (!line.empty()) {
            svgFiles.emplace_back(line);
        }
    }

    using namespace stucanvas::graphics;
    using namespace stucanvas::svgx;

    GraphicsHub hub(GraphicsHubConfig{.enableValidation = true});
    std::cout << "Device: " << hub.deviceName()
              << " | validation=" << (hub.validationLayerActive() ? "on" : "unavailable")
              << " | total_svgs=" << svgFiles.size() << "\n";

    std::size_t passed = 0;
    std::size_t failed = 0;
    std::size_t totalNodes = 0;
    std::size_t totalPngBytes = 0;

    const auto t0 = std::chrono::steady_clock::now();

    for (std::size_t i = 0; i < svgFiles.size(); ++i) {
        const fs::path& svgPath = svgFiles[i];
        try {
            std::ifstream in(svgPath, std::ios::binary);
            if (!in) {
                throw std::runtime_error("cannot open file");
            }
            std::ostringstream ss;
            ss << in.rdbuf();
            const std::string svgText = ss.str();

            const SvgXDocument doc = parseSvgX(svgText);
            totalNodes += countSvgXNodes(doc.root);

            std::uint32_t w = 256;
            std::uint32_t h = 256;
            if (doc.width > 0.0 && doc.height > 0.0) {
                const double scale = 256.0 / std::max(doc.width, doc.height);
                w = static_cast<std::uint32_t>(std::clamp(doc.width * scale, 32.0, 512.0));
                h = static_cast<std::uint32_t>(std::clamp(doc.height * scale, 32.0, 512.0));
            }

            const fs::path outBase = outDir / (std::to_string(i) + "_" + svgPath.stem().string());
            const fs::path outPng = outBase.string() + ".png";
            const fs::path outSvg = outBase.string() + ".svg";
            fs::copy_file(svgPath, outSvg, fs::copy_options::overwrite_existing);

            const GpuImageHandle img = hub.renderSvgX(w, h, doc);
            hub.exportPng(img, outPng.string());

            const std::uintmax_t fileSize = fs::file_size(outPng);
            if (fileSize < 16) {
                throw std::runtime_error("exported PNG too small");
            }
            std::ifstream pngIn(outPng, std::ios::binary);
            unsigned char magic[8]{};
            pngIn.read(reinterpret_cast<char*>(magic), 8);
            const unsigned char expected[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
            for (int k = 0; k < 8; ++k) {
                if (magic[k] != expected[k]) {
                    throw std::runtime_error("invalid PNG signature");
                }
            }

            totalPngBytes += static_cast<std::size_t>(fileSize);
            ++passed;
        } catch (const std::exception& ex) {
            ++failed;
            std::cerr << "[FAIL] #" << i << " " << svgPath << ": " << ex.what() << "\n";
        }
    }

    const auto t1 = std::chrono::steady_clock::now();
    const double elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    const VramStats stats = hub.vramStats();

    std::cout << "Summary: passed=" << passed << "/" << svgFiles.size()
              << " failed=" << failed
              << " total_nodes=" << totalNodes
              << " total_png_kb=" << (totalPngBytes / 1024)
              << " elapsed_ms=" << elapsedMs
              << " active_images=" << stats.activeImages
              << " validation_errors=" << stats.validationErrors << "\n";

    return (failed == 0 && stats.activeImages == 0 && stats.validationErrors == 0) ? 0 : 1;
}
