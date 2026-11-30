#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#include "stucanvas.stb_impl.h"

namespace stucanvas::graphics::stb_bridge {

bool writePng(const char* filePath,
              std::uint32_t width,
              std::uint32_t height,
              const std::uint8_t* rgbaPixels) {
    if (filePath == nullptr || rgbaPixels == nullptr || width == 0 || height == 0) {
        return false;
    }
    const int w = static_cast<int>(width);
    const int h = static_cast<int>(height);
    const int strideBytes = w * 4;
    return stbi_write_png(filePath, w, h, 4, rgbaPixels, strideBytes) != 0;
}

} // namespace stucanvas::graphics::stb_bridge
