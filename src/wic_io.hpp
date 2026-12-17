#pragma once
#include "core.hpp"

#include <filesystem>
#include <functional>
#include <memory>
#include <stop_token>
#include <string>

namespace bps {

// Describe the bit depth selected by the user, not one silently chosen by an encoder.
enum class OutputDepth { Indexed8, RGBA8, RGBA16 };
enum class TiffCompression { Default, None, Lzw, Zip };
struct SaveOptions {
    OutputDepth depth = OutputDepth::RGBA8;
    int quality = 90;
    int palette_colors = 256;
    TiffCompression tiff = TiffCompression::Zip;
    bool png_interlaced = false;
};
struct Loaded {
    std::unique_ptr<Image> image;
    Preview preview;
    bool truncated_to_8bit = false;
    unsigned frames = 1;
};

// Decode the first WIC image frame into a bounded-cache RGBA16 raster.
[[nodiscard]] Loaded load_image(const std::filesystem::path& path, std::size_t cache_mib = 128,
                                std::stop_token stop = {},
                                const std::function<void(unsigned)>& progress = {});
// Encode only combinations actually accepted by the installed format encoder.
void save_image(const Image& image, const std::filesystem::path& path, const SaveOptions& options,
                std::stop_token stop = {},
                const std::function<void(unsigned)>& progress = {});
// Describe the actual extension chosen in Save As, including conditional codecs.
[[nodiscard]] std::wstring file_extension(const std::filesystem::path& filename);
}
