#pragma once

#include "bigtiff_rgba16.hpp"
#include <iosfwd>

namespace bps::native_png {
// Select an exactly representable standard PNG sample layout; never quantize implicitly.
enum class Layout { Rgba16,Rgba8,Rgb8,Rgb16,Gray8,Gray16,GrayAlpha8,GrayAlpha16,Indexed8,Mono1 };
}
namespace cs {
// Decode PNG samples into native straight RGBA16, preserving supported RGB ICC bytes.
[[nodiscard]] bps::bigtiff::Raster read_native_png_stream(std::istream& input,
    std::stop_token stop={},std::size_t cache_mib=128);
// Encode native RGBA16 samples using PNG filtering and bounded DEFLATE streaming.
void write_native_png_stream(const bps::Image& image,std::ostream& output,
    std::span<const unsigned char> icc={},std::stop_token stop={},bool interlaced=false,unsigned level=6,
    bps::native_png::Layout layout=bps::native_png::Layout::Rgba16);
}
namespace bps::native_png {
// Open a binary PNG source and validate the complete container before returning it.
[[nodiscard]] inline bigtiff::Raster read(const std::filesystem::path& source,std::stop_token stop={},std::size_t cache_mib=128) {
    std::ifstream in(source,std::ios::binary);
    if (!in) throw std::runtime_error("Cannot open native PNG source");
    return cs::read_native_png_stream(in,stop,cache_mib);
}
// Publish a complete new PNG via the existing non-replacing native staging contract.
inline void write(const Image& image,const std::filesystem::path& target,std::span<const unsigned char> icc={},
                  std::stop_token stop={},bool interlaced=false,unsigned level=6,Layout layout=Layout::Rgba16) {
    bigtiff::detail::cancel(stop);
    if (std::filesystem::symlink_status(target).type()!=std::filesystem::file_type::not_found)
        throw std::filesystem::filesystem_error("Native PNG destination exists",target,std::make_error_code(std::errc::file_exists));
    bigtiff::detail::Staging stage(target);
    std::ofstream out(stage.path(),std::ios::binary|std::ios::trunc);
    if (!out) throw std::runtime_error("Cannot create native PNG staging file");
    cs::write_native_png_stream(image,out,icc,stop,interlaced,level,layout);
    out.close();if (!out) throw std::runtime_error("Cannot flush native PNG");
    bigtiff::detail::cancel(stop);std::filesystem::create_hard_link(stage.path(),target);
}
} // namespace bps::native_png
