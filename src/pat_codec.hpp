#pragma once

#include "pat_header.hpp"
#include "png_reader.hpp"
#include "indexed_codec.hpp"
#include "pixel_io.hpp"
#include "viewport_zoom.hpp"
#include <cmath>

namespace cs::pat {

// Decode a grayscale, grayscale-alpha, RGB or RGBA pattern row into straight ARGB8.
[[nodiscard]] inline Pixel pixel(const unsigned char* p,unsigned channels) noexcept {
    if (channels<=2U) return rgba(p[0],p[0],p[0],channels==2U?p[1]:255U);
    return rgba(p[0],p[1],p[2],channels==4U?p[3]:255U);
}

// Stream checked rows into bounded-cache tiles and an independently accumulated area overview.
[[nodiscard]] inline LoadedImage read(std::istream& in,std::size_t cache_bytes,
    std::stop_token stop={},const std::function<void(unsigned)>& progress={},int max_side=max_dimension) {
    if (cache_bytes<sizeof(Tile) || max_side<1 || max_side>max_dimension) throw std::invalid_argument("Invalid PAT import limits");
    if (stop.stop_requested()) throw std::runtime_error("PAT import cancelled");
    const auto header=read_header(in,max_side);const int w=header.width,h=header.height;
    auto image=std::make_unique<TiledImage>(w,h);image->set_cache_byte_limit(cache_bytes);
    ImagePreview preview;const double scale=std::min(1.0,2048.0/std::max(w,h));
    preview.width=std::max(1,static_cast<int>(std::lround(w*scale)));
    preview.height=std::max(1,static_cast<int>(std::lround(h*scale)));
    preview.pixels.resize(static_cast<std::size_t>(preview.width)*static_cast<std::size_t>(preview.height));
    AreaOverview overview(w,h,preview.width,preview.height,preview.pixels);
    std::vector<unsigned char> row(static_cast<std::size_t>(w)*header.channels);
    std::vector<Tile> strip(static_cast<std::size_t>(image->tile_columns()));
    std::vector<unsigned char> occupied(strip.size());
    for (int y=0;y<h;++y) {
        if (stop.stop_requested()) throw std::runtime_error("PAT import cancelled");
        in.read(reinterpret_cast<char*>(row.data()),static_cast<std::streamsize>(row.size()));
        if (!in) throw std::invalid_argument("Truncated PAT pixel row");
        const auto offset=static_cast<std::size_t>(y%tile_side)*tile_side;
        for (int x=0;x<w;++x) {
            const auto p=pixel(row.data()+static_cast<std::size_t>(x)*header.channels,header.channels);
            const auto tx=static_cast<std::size_t>(x/tile_side);strip[tx][offset+static_cast<std::size_t>(x%tile_side)]=p;
            occupied[tx]|=static_cast<unsigned char>(p!=0U);
        }
        // Accumulate the same decoded row before releasing its tile strip.
        overview.push_row(y,[&strip,offset](int x) noexcept {return strip[static_cast<std::size_t>(x/tile_side)][offset+static_cast<std::size_t>(x%tile_side)];});
        if (y%tile_side==tile_side-1 || y==h-1) for (std::size_t tx=0;tx<strip.size();++tx) {
            if (occupied[tx]) image->write_tile(static_cast<int>(tx),y/tile_side,strip[tx]);
            strip[tx].fill(0U);occupied[tx]=0;
        }
        if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(y+1)*99U/static_cast<unsigned>(h)));
    }
    if (in.peek()!=std::char_traits<char>::eof() || in.bad()) throw std::invalid_argument("Unexpected PAT trailing data or read failure");
    if (stop.stop_requested()) throw std::runtime_error("PAT import cancelled");
    overview.finish();if (progress) progress(100U);
    return {std::move(image),std::move(preview),false};
}

// Encode raw RGB/RGBA pattern pixels in bounded bands with optional matte and title.
inline void write(std::ostream& out,int w,int h,const TileSupplier& supply,bool alpha=true,Pixel matte=0xffffffffU,
    std::stop_token stop={},const std::function<void(unsigned)>& progress={},const ExportMetadata& metadata={}) {
    if (!valid_image_dimensions(w,h) || w>dimension_limit || h>dimension_limit || !supply) throw std::invalid_argument("Invalid PAT export dimensions (1..10000) or source");
    validate_metadata(metadata);
    if (stop.stop_requested()) throw std::runtime_error("PAT export cancelled");
    const std::string name=metadata.edit?metadata.text[ExportMetadata::Title]:"PictureStudio pattern";
    const unsigned channels=alpha?4U:3U;
    write_word(out,header_bytes+static_cast<std::uint32_t>(name.size()+1U));write_word(out,1U);
    write_word(out,static_cast<unsigned>(w));write_word(out,static_cast<unsigned>(h));write_word(out,channels);write_word(out,magic);
    out.write(name.c_str(),static_cast<std::streamsize>(name.size()+1U));
    const auto pitch=static_cast<std::size_t>(w)*channels;
    constexpr std::size_t budget=4U*1024U*1024U;
    const int rows=static_cast<int>(std::clamp<std::size_t>(budget/pitch,1U,tile_side));
    std::vector<unsigned char> band(pitch*static_cast<std::size_t>(std::min(rows,h)));
    auto scratch=std::make_unique<Tile>();
    for (int top=0;top<h;top+=rows) {
        if (stop.stop_requested()) throw std::runtime_error("PAT export cancelled");
        const int n=std::min(rows,h-top);
        for (int ty=top/tile_side;ty<=(top+n-1)/tile_side;++ty) for (int tx=0;tx<(w+tile_side-1)/tile_side;++tx) {
            const auto& tile=supply(tx,ty,*scratch);
            for (int y=std::max(top,ty*tile_side);y<std::min(top+n,(ty+1)*tile_side);++y) {
                for (int x=tx*tile_side;x<std::min(w,(tx+1)*tile_side);++x) {
                    const auto p=tile[static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)];
                    unsigned char bgr[4]{};to_bgr_bytes(bgr,p,alpha,matte);
                    auto* dest=band.data()+static_cast<std::size_t>(y-top)*pitch+static_cast<std::size_t>(x)*channels;
                    dest[0]=bgr[2];dest[1]=bgr[1];dest[2]=bgr[0];if (alpha) dest[3]=bgr[3];
                }
            }
        }
        out.write(reinterpret_cast<const char*>(band.data()),static_cast<std::streamsize>(pitch*static_cast<std::size_t>(n)));
        if (!out) throw std::runtime_error("PAT output write failed");
        if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(top+n)*99U/static_cast<unsigned>(h)));
    }
    if (stop.stop_requested()) throw std::runtime_error("PAT export cancelled");
    if (progress) progress(100U);
}

} // namespace cs::pat
