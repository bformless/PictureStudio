#pragma once

#include "indexed_codec.hpp"
#include "pixel_io.hpp"
#include <algorithm>
#include <charconv>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace cs::netpbm {
// Select a standard output tuple; PNM denotes portable pixmap (PPM).
enum class Output { Bitmap, Gray, Rgb, Rgba };
struct WriteOptions {
    Output layout=Output::Rgb;
    bool ascii=false; // P1/P2/P3; P7 requires binary.
    unsigned bitmap_threshold=128U;
    Pixel matte=0xffffffffU;
};

// Encoded-RGB grayscale approximation; not a physical luminance transform.
[[nodiscard]] inline unsigned gray(std::uint8_t r,std::uint8_t g,std::uint8_t b) noexcept {
    return (299U*r+587U*g+114U*b+500U)/1000U;
}

// Emit one decimal sample with no locale dependency, wrapping plain data at 70 characters.
inline void plain_sample(std::ostream& out,unsigned value,unsigned& column) {
    char digits[4]{};const auto result=std::to_chars(digits,digits+sizeof(digits),value);
    if (result.ec!=std::errc{}) throw std::logic_error("Invalid Netpbm output sample");
    const auto n=static_cast<unsigned>(result.ptr-digits);
    if (column && column+n+1U>70U) {out.put('\n');column=0;}
    if (column) {out.put(' ');++column;}
    out.write(digits,static_cast<std::streamsize>(n));column+=n;
}

// Write P1-P7 with bounded tile-row storage, straight RGBA for PAM and white matte otherwise.
inline void write(std::ostream& out,int width,int height,const TileSupplier& supply,WriteOptions options={},
    std::stop_token stop={},const std::function<void(unsigned)>& progress={}) {
    if (!valid_image_dimensions(width,height) || !supply || options.bitmap_threshold>255U ||
        static_cast<unsigned>(options.layout)>static_cast<unsigned>(Output::Rgba) || (options.ascii && options.layout==Output::Rgba))
        throw std::invalid_argument("Invalid Netpbm export settings");
    if (stop.stop_requested()) throw std::runtime_error("Netpbm export cancelled");
    const bool bitmap=options.layout==Output::Bitmap,grayscale=options.layout==Output::Gray,alpha=options.layout==Output::Rgba;
    const unsigned kind=alpha?7U:(bitmap?1U:grayscale?2U:3U)+(options.ascii?0U:3U);
    const auto w=std::to_string(width),h=std::to_string(height);
    if (alpha) out<<"P7\nWIDTH "<<w<<"\nHEIGHT "<<h<<"\nDEPTH 4\nMAXVAL 255\nTUPLTYPE RGB_ALPHA\nENDHDR\n";
    else {out<<'P'<<static_cast<char>('0'+kind)<<'\n'<<w<<' '<<h<<'\n';if (!bitmap) out<<"255\n";}
    const unsigned channels=bitmap||grayscale?1U:alpha?4U:3U;
    const std::size_t stride=bitmap&&!options.ascii?(static_cast<std::size_t>(width)+7U)/8U:static_cast<std::size_t>(width)*channels;
    constexpr std::size_t budget=4U*1024U*1024U;
    const int band_rows=static_cast<int>(std::clamp<std::size_t>(budget/stride,1U,tile_side));
    std::vector<std::uint8_t> band(stride*static_cast<std::size_t>(std::min(height,band_rows)));
    auto scratch=std::make_unique<Tile>();unsigned column=0;
    for (int y0=0;y0<height;y0+=band_rows) {
        if (stop.stop_requested()) throw std::runtime_error("Netpbm export cancelled");
        const int count=std::min(band_rows,height-y0);
        if (bitmap&&!options.ascii) std::fill(band.begin(),band.end(),0U);
        for (int ty=y0/tile_side;ty<=(y0+count-1)/tile_side;++ty) for (int tx=0;tx<(width+tile_side-1)/tile_side;++tx) {
            const auto& tile=supply(tx,ty,*scratch);
            for (int y=std::max(y0,ty*tile_side);y<std::min(y0+count,(ty+1)*tile_side);++y) {
                auto* row=band.data()+static_cast<std::size_t>(y-y0)*stride;
                for (int x=tx*tile_side;x<std::min(width,(tx+1)*tile_side);++x) {
                    const auto p=tile[static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)];
                    std::uint8_t bgr[4]{};to_bgr_bytes(bgr,p,alpha,options.matte);
                    if (bitmap) {
                        const unsigned dark=gray(bgr[2],bgr[1],bgr[0])<options.bitmap_threshold?1U:0U;
                        if (options.ascii) row[x]=static_cast<std::uint8_t>(dark);
                        else row[x/8]|=static_cast<std::uint8_t>(dark<<(7U-static_cast<unsigned>(x%8)));
                    } else if (grayscale) row[x]=static_cast<std::uint8_t>(gray(bgr[2],bgr[1],bgr[0]));
                    else {auto* pixel=row+static_cast<std::size_t>(x)*channels;pixel[0]=bgr[2];pixel[1]=bgr[1];pixel[2]=bgr[0];if (alpha) pixel[3]=bgr[3];}
                }
            }
        }
        const auto n=stride*static_cast<std::size_t>(count);
        if (options.ascii) for (std::size_t i=0;i<n;++i) plain_sample(out,band[i],column);
        else out.write(reinterpret_cast<const char*>(band.data()),static_cast<std::streamsize>(n));
        if (!out) throw std::runtime_error("Netpbm output write failed");
        if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(y0+count)*100U/static_cast<unsigned>(height)));
    }
    if (options.ascii) out.put('\n');
    if (!out) throw std::runtime_error("Netpbm output write failed");
}
} // namespace cs::netpbm
