#pragma once

#include "indexed_codec.hpp"

#include <filesystem>
#include <functional>
#include <iosfwd>
#include <stop_token>
#include <string>

namespace cs {

// Specify precise, lossless PNG encoding settings without depending on Windows APIs.
struct PngOptions {
    enum class Color { Rgba32, Rgb24, Automatic, Indexed8 };
    enum class Filter { Adaptive, None, Sub, Up, Average, Paeth };
    enum class Metadata { Strip, PreserveSafe };

    unsigned compression_level = 6; // RFC 1951 compression effort 0..9.
    Color color = Color::Automatic;
    Filter filter = Filter::Adaptive;
    Metadata metadata = Metadata::Strip;
    bool interlaced = false;
    unsigned palette_colors = 256;
    unsigned alpha_threshold = 128;
    std::wstring metadata_source;
    bool palette_transparency=true;
    std::vector<Pixel> custom_palette{};
    std::vector<Pixel> transparent_palette_colors{};
    ExportMetadata text_metadata{};
    Pixel palette_matte=0xffffffffU;
    unsigned ordered_dither=0U;
};

// Publish a new PNG retaining all chunks except the twelve managed keywords.
void copy_png_metadata(const std::filesystem::path& source,const std::filesystem::path& target,
                       const ExportMetadata& fields,std::stop_token stop={});
// Read managed PNG text fields, including bounded zTXt and compressed iTXt.
[[nodiscard]] ExportMetadata read_png_export_metadata(const std::wstring& path);
// Describe bounded native PNG metadata; do not decode or alter image pixels.
[[nodiscard]] std::string read_png_metadata_report(const std::wstring& path);

// Resolve automatic PNG color once when multiple encodes share an unchanged source.
[[nodiscard]] PngOptions::Color resolve_png_automatic_color(
    int width, int height, const TileSupplier& supply, std::stop_token stop = {});

// Emit a valid 8-bit PNG with bounded tile-row buffering; reject opaque-only violations.
void write_png(std::ostream& output, int width, int height, const TileSupplier& supply,
               const PngOptions& options, std::stop_token stop = {},
               const std::function<void(unsigned)>& progress = {});

} // namespace cs
