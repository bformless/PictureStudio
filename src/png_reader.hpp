#pragma once

#include "raster.hpp"

#include <functional>
#include <iosfwd>
#include <memory>
#include <stop_token>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace cs {

// Hold a bounded preview and the disk-spillable full-resolution raster.
struct ImagePreview {
    int width{};
    int height{};
    std::vector<Pixel> pixels;
};

// Transfer the decoded pixels, preview, and input bit-depth warning together.
struct LoadedImage {
    std::unique_ptr<TiledImage> image;
    ImagePreview preview;
    bool precision_reduced = false;
    unsigned frames = 1U; // Container frames when reported by the decoder.
};

// Decode a complete zlib or raw DEFLATE payload into an exactly sized caller buffer.
void inflate_exact(std::span<const unsigned char> compressed,std::span<unsigned char> decoded,
                   bool raw=false,std::stop_token stop={});

// Inflate one ancillary zlib text stream within the managed metadata field limit.
[[nodiscard]] std::string inflate_png_text(std::string_view compressed);

// Decode PNG incrementally: no entire-file or entire-image pixel buffer is allocated.
// The caller owns a binary input stream positioned at the PNG signature.
[[nodiscard]] LoadedImage read_png_stream(std::istream& input, std::size_t cache_bytes,
                                          std::stop_token stop = {},
                                          const std::function<void(unsigned)>& progress = {},
                                          int max_side = max_dimension);

} // namespace cs
