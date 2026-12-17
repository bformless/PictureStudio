#pragma once

#include "raster.hpp"
#include "export_metadata.hpp"

#include <array>
#include <cstdint>
#include <functional>
#include <iosfwd>
#include <stop_token>
#include <string_view>
#include <vector>

namespace cs {

// Control the maximum used GIF/PNG8 palette colors and binary transparency.
struct IndexedOptions {
    unsigned maximum_colors = 256;
    bool transparency = true;
    unsigned alpha_threshold = 128;
    // Opaque RGB entries in user-defined order; an empty list selects the original grid.
    std::vector<Pixel> custom_colors{};
    std::vector<Pixel> transparent_colors{}; // Exact encoded palette RGB keys.
    bool interlaced=false; // GIF only.
    ExportMetadata metadata{}; // GIF comment only.
    Pixel matte=0xffffffffU;
    unsigned ordered_dither=0U; // 0..100; coordinate-stable 4x4 Bayer perturbation.
};

// Describe a deterministic palette quantizer; no image-sized palette storage is needed.
struct IndexedPalette {
    std::array<std::uint32_t, 256> colors{};
    unsigned color_count{};
    unsigned table_size{};
    unsigned red_levels{};
    unsigned green_levels{};
    unsigned blue_levels{};
    bool transparency{};
    unsigned alpha_threshold{};
    bool custom{};
    std::array<bool,256> transparent_indices{};
    Pixel matte=0xffffffffU;
    unsigned ordered_dither=0U;

    // Convert straight-alpha ARGB to the closest grid entry or transparent index.
    [[nodiscard]] std::uint8_t index(Pixel pixel,int x=0,int y=0) const noexcept;
    // Return the palette index before applying user-selected palette transparency.
    [[nodiscard]] std::uint8_t unkeyed_index(Pixel pixel,int x=0,int y=0) const noexcept;
};

// Parse 1..256 opaque RGB entries separated by ASCII whitespace.
[[nodiscard]] std::vector<Pixel> parse_indexed_colors(std::string_view text,unsigned limit);
// Build a bounded RGB palette with one reserved index for optional transparency.
[[nodiscard]] IndexedPalette make_indexed_palette(IndexedOptions options);

using TileSupplier = std::function<const Tile&(int, int, Tile&)>;

// Encode one GIF89a frame using a bounded streaming LZW dictionary and palette.
void write_gif(std::ostream& output, int width, int height, const TileSupplier& supply,
    IndexedOptions options = {}, std::stop_token stop = {},
    const std::function<void(unsigned)>& progress = {});

// Encode one 32-bit BGRA Windows icon (1..256 pixels per side), preserving alpha.
void write_ico(std::ostream& output, int width, int height, const TileSupplier& supply,
    std::stop_token stop = {}, const std::function<void(unsigned)>& progress = {});

} // namespace cs
