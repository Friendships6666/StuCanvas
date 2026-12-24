#pragma once

#include <cstdint>

namespace stucanvas::graphics::detail::stb {

[[nodiscard]] bool writePng(const char* filePath,
                            std::uint32_t width,
                            std::uint32_t height,
                            const std::uint8_t* rgbaPixels);

} // namespace stucanvas::graphics::detail::stb
