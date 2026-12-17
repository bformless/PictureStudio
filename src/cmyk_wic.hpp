#pragma once
#include "cmyk_document.hpp"

namespace cs::ink {
// Decode only a native 8-bit CMYK/CMYKA WIC frame, preserving any exposed CMYK ICC profile.
[[nodiscard]] State load_wic(const std::filesystem::path& path);
// Transform a reduced native sample buffer to opaque sRGB for screen presentation only.
[[nodiscard]] std::vector<std::uint32_t> icc_preview(std::span<const Sample> pixels,unsigned width,unsigned height,
    bool alpha,std::span<const unsigned char> profile);
}
