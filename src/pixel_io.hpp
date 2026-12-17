#pragma once

#include "raster.hpp"

#include <cstdint>

namespace cs {

// Decode a WIC-style four-byte blue/green/red/alpha tuple to numeric ARGB.
[[nodiscard]] constexpr Pixel from_bgra(const std::uint8_t* bytes) noexcept {
    return rgba(bytes[2], bytes[1], bytes[0], bytes[3]);
}

// Encode numeric ARGB as straight-alpha BGRA or opaque BGR over a configurable RGB matte.
constexpr void to_bgr_bytes(std::uint8_t* destination, Pixel pixel, bool preserve_alpha, Pixel matte=0xffffffffU) noexcept {
    const unsigned a = (pixel >> 24U) & 255U;
    const unsigned channels[3] = {pixel & 255U, (pixel >> 8U) & 255U, (pixel >> 16U) & 255U};
    for (int i = 0; i < 3; ++i) {
        const unsigned value = preserve_alpha ? channels[i] :
            (channels[i] * a + ((matte >> (static_cast<unsigned>(i)*8U)) & 255U) * (255U - a) + 127U) / 255U;
        destination[i] = static_cast<std::uint8_t>(value);
    }
    if (preserve_alpha) destination[3] = static_cast<std::uint8_t>(a);
}

} // namespace cs
