#pragma once

#include "png_reader.hpp"
#include "viewport_zoom.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <istream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace cs::netpbm {

// Describe channel meaning before allocating pixel storage.
enum class Layout { Gray, GrayAlpha, Rgb, Rgba, Cmyk, Cmyka };
struct Header {
    unsigned kind{},width{},height{},depth{},maxval{};
    Layout layout=Layout::Gray;
};

// Match only the ASCII whitespace defined by Netpbm.
[[nodiscard]] inline bool space(int c) noexcept {
    return c==' ' || c=='\t' || c=='\r' || c=='\n' || c=='\v' || c=='\f';
}

// Skip an ASCII comment with a bounded line length.
inline void comment(std::istream& in) {
    for (unsigned i=0;i<65536U;++i) {
        const int c=in.get();
        if (c=='\n' || c=='\r' || c==std::char_traits<char>::eof()) return;
    }
    throw std::invalid_argument("Netpbm comment exceeds limit");
}

// Skip text separators only; never use this on a binary raster boundary.
inline void separators(std::istream& in) {
    bool in_comment=false;
    for (unsigned i=0;i<65536U;++i) {
        const int c=in.peek();
        if (c==std::char_traits<char>::eof()) return;
        if (!in_comment && !space(c) && c!='#') return;
        in.get();
        if (c=='#') in_comment=true;
        if (c=='\n' || c=='\r') in_comment=false;
    }
    throw std::invalid_argument("Netpbm separators exceed limit");
}

// Decode a bounded decimal token, leaving the following separator unread.
[[nodiscard]] inline unsigned number(std::istream& in) {
    separators(in);
    unsigned value=0,count=0;
    for (;;) {
        const int c=in.peek();
        if (c<'0' || c>'9') break;
        if (++count>10U || value>(100000U-static_cast<unsigned>(c-'0'))/10U)
            throw std::invalid_argument("Netpbm number exceeds limit");
        in.get();value=value*10U+static_cast<unsigned>(c-'0');
    }
    if (!count || (!space(in.peek()) && in.peek()!='#' && !in.eof()))
        throw std::invalid_argument("Invalid Netpbm number");
    return value;
}

// Read one bounded ASCII PAM header line, allowing LF and CRLF.
[[nodiscard]] inline std::string line(std::istream& in) {
    std::string result;
    for (unsigned i=0;i<4096U;++i) {
        const int c=in.get();
        if (c=='\n') {if (!result.empty() && result.back()=='\r') result.pop_back();return result;}
        if (c!='\t' && c!='\r' && (c<32 || c>126)) throw std::invalid_argument("Invalid PAM header line");
        result.push_back(static_cast<char>(c));
    }
    throw std::invalid_argument("PAM header line exceeds limit");
}

// Remove header field whitespace without locale-dependent classification.
[[nodiscard]] inline std::string_view trim(std::string_view s) noexcept {
    const auto first=s.find_first_not_of(" \t\r");
    return first==std::string_view::npos?std::string_view{}:s.substr(first,s.find_last_not_of(" \t\r")-first+1U);
}

// Require exactly one unsigned decimal value in each numeric PAM field.
[[nodiscard]] inline unsigned field_number(std::string_view s) {
    unsigned n{};const auto r=std::from_chars(s.data(),s.data()+s.size(),n);
    if (r.ec!=std::errc{} || r.ptr!=s.data()+s.size()) throw std::invalid_argument("Invalid PAM field number");
    return n;
}

// Parse P7 channel semantics, refusing ambiguous or unsupported tuple types.
[[nodiscard]] inline Header pam_header(std::istream& in) {
    if (!trim(line(in)).empty()) throw std::invalid_argument("Invalid PAM magic line");
    Header h;h.kind=7U;unsigned seen=0;std::string tuple;bool ended=false;
    for (unsigned i=0;i<128U;++i) {
        const auto raw=line(in);const auto s=trim(std::string_view(raw).substr(0,raw.find('#')));
        if (s.empty()) continue;
        if (s=="ENDHDR") {ended=true;break;}
        const auto split=s.find_first_of(" \t");
        if (split==std::string_view::npos) throw std::invalid_argument("Invalid PAM field");
        const auto key=s.substr(0,split),value=trim(s.substr(split));unsigned bit=0;
        if (key=="WIDTH") {bit=1U;h.width=field_number(value);}
        else if (key=="HEIGHT") {bit=2U;h.height=field_number(value);}
        else if (key=="DEPTH") {bit=4U;h.depth=field_number(value);}
        else if (key=="MAXVAL") {bit=8U;h.maxval=field_number(value);}
        else if (key=="TUPLTYPE") {bit=16U;tuple=value;}
        else throw std::invalid_argument("Unknown PAM header field");
        if ((seen&bit)!=0U) throw std::invalid_argument("Duplicate PAM field");
        seen|=bit;
    }
    if (!ended || seen!=31U) throw std::invalid_argument("PAM requires an explicit complete tuple header");
    unsigned depth=0;
    if (tuple=="GRAYSCALE" || tuple=="BLACKANDWHITE") {h.layout=Layout::Gray;depth=1;}
    else if (tuple=="GRAYSCALE_ALPHA" || tuple=="BLACKANDWHITE_ALPHA") {h.layout=Layout::GrayAlpha;depth=2;}
    else if (tuple=="RGB") {h.layout=Layout::Rgb;depth=3;}
    else if (tuple=="RGB_ALPHA") {h.layout=Layout::Rgba;depth=4;}
    else if (tuple=="CMYK") {h.layout=Layout::Cmyk;depth=4;}
    else if (tuple=="CMYK_ALPHA") {h.layout=Layout::Cmyka;depth=5;}
    else throw std::invalid_argument("Unsupported PAM tuple type");
    if (h.depth!=depth || (tuple.starts_with("BLACKANDWHITE") && h.maxval!=1U))
        throw std::invalid_argument("Invalid PAM tuple depth or range");
    return h;
}

// Parse P1-P7, leaving the stream at the first raster byte or text token.
[[nodiscard]] inline Header read_header(std::istream& in) {
    const int p=in.get(),k=in.get();
    if (p!='P' || k<'1' || k>'7' || !space(in.peek())) throw std::invalid_argument("Invalid Netpbm signature");
    Header h;
    if (k=='7') h=pam_header(in);
    else {
        h.kind=static_cast<unsigned>(k-'0');h.width=number(in);h.height=number(in);
        h.maxval=(k=='1' || k=='4')?1U:number(in);
        h.layout=(k=='3' || k=='6')?Layout::Rgb:Layout::Gray;h.depth=h.layout==Layout::Rgb?3U:1U;
        // Binary formats have exactly one separator byte after the final number.
        if (k>='4') {
            if (in.peek()=='#') comment(in);
            else if (!space(in.get())) throw std::invalid_argument("Missing binary Netpbm separator");
        }
    }
    if (!h.width || !h.height || h.width>static_cast<unsigned>(max_dimension) || h.height>static_cast<unsigned>(max_dimension) || !h.maxval || h.maxval>65535U)
        throw std::invalid_argument("Netpbm dimensions or sample range exceed limits");
    return h;
}

// Keep native ink samples out of the RGB decoder.
[[nodiscard]] inline bool ink_layout(Layout layout) noexcept {
    return layout==Layout::Cmyk || layout==Layout::Cmyka;
}

// Quantize a validated unsigned sample by exact round-to-nearest arithmetic.
[[nodiscard]] inline unsigned quantize(unsigned n,unsigned maxval) {
    if (n>maxval) throw std::invalid_argument("Netpbm sample exceeds MAXVAL");
    return (n*255U+maxval/2U)/maxval;
}

// Compute a binary row size from the validated dimensions and channel layout.
[[nodiscard]] inline std::size_t row_bytes(const Header& h) noexcept {
    if (h.kind<=3U) return 0;
    if (h.kind==4U) return (static_cast<std::size_t>(h.width)+7U)/8U;
    return static_cast<std::size_t>(h.width)*h.depth*(h.maxval>255U?2U:1U);
}

// Reject a mismatched binary extent before allocating raster storage.
inline void validate_binary_extent(std::istream& in,std::size_t row,unsigned height) {
    const auto start=in.tellg();
    if (start==std::istream::pos_type(-1)) throw std::runtime_error("Seekable Netpbm input required");
    in.seekg(0,std::ios::end);const auto end=in.tellg();
    if (!in || end<start || static_cast<std::uint64_t>(end-start)!=static_cast<std::uint64_t>(row)*height)
        throw std::invalid_argument("Netpbm raster size mismatch or multiple images");
    in.seekg(start);if (!in) throw std::runtime_error("Cannot rewind Netpbm raster");
}

// Decode one complete P1-P7 RGB/gray raster into disk-backed ARGB8 tiles.
[[nodiscard]] inline LoadedImage read(std::istream& in,std::size_t cache_bytes,
    std::stop_token stop={},const std::function<void(unsigned)>& progress={},int max_side=max_dimension) {
    if (cache_bytes<sizeof(Tile)) throw std::invalid_argument("Netpbm cache requires one tile");
    if (stop.stop_requested()) throw std::runtime_error("Image import cancelled");
    const auto h=read_header(in);
    if (ink_layout(h.layout)) throw std::invalid_argument("CMYK PAM requires the native CMYK workspace");
    const int w=static_cast<int>(h.width),height=static_cast<int>(h.height);
    if (max_side<1 || w>max_side || height>max_side) throw std::invalid_argument("Netpbm dimensions exceed import limit");
    const auto row_size=row_bytes(h);
    if (row_size) validate_binary_extent(in,row_size,h.height);
    std::vector<unsigned char> row(row_size);
    auto image=std::make_unique<TiledImage>(w,height);image->set_cache_byte_limit(cache_bytes);
    const double scale=std::min(1.0,2048.0/static_cast<double>(std::max(w,height)));
    ImagePreview preview;preview.width=std::max(1,static_cast<int>(std::lround(w*scale)));
    preview.height=std::max(1,static_cast<int>(std::lround(height*scale)));
    preview.pixels.resize(static_cast<std::size_t>(preview.width)*static_cast<std::size_t>(preview.height));
    AreaOverview overview(w,height,preview.width,preview.height,preview.pixels);
    // Stage one tile-high strip; write each nonzero tile exactly once.
    std::vector<Tile> strip(static_cast<std::size_t>(image->tile_columns()));
    std::vector<unsigned char> occupied(strip.size());
    for (int y=0;y<height;++y) {
        if (stop.stop_requested()) throw std::runtime_error("Image import cancelled");
        if (row_size && !in.read(reinterpret_cast<char*>(row.data()),static_cast<std::streamsize>(row.size())))
            throw std::invalid_argument("Truncated Netpbm raster");
        std::size_t offset=0;
        // Binary rows contain exactly the validated number of samples; text reads bounded tokens.
        const auto next_sample=[&]() {
            unsigned n=0;
            if (h.kind<=3U) n=number(in);
            else {n=row[offset++];if (h.maxval>255U) n=n*256U+row[offset++];}
            return quantize(n,h.maxval);
        };
        for (int x=0;x<w;++x) {
            Pixel p=0;
            if (h.kind==4U) {
                const unsigned packed=row[static_cast<std::size_t>(x/8)];
                const unsigned v=(packed&(128U>>static_cast<unsigned>(x%8)))?0U:255U;p=rgba(v,v,v);
            } else if (h.kind==1U) {
                // Plain PBM permits adjacent bits; whitespace and comments are ignored.
                separators(in);const int c=in.get();
                if (c!='0' && c!='1') throw std::invalid_argument("Invalid plain PBM bit");
                const unsigned v=c=='1'?0U:255U;p=rgba(v,v,v);
            } else {
                unsigned r=next_sample(),g=r,b=r,a=255U;
                if (h.layout==Layout::Rgb || h.layout==Layout::Rgba) {g=next_sample();b=next_sample();}
                if (h.layout==Layout::GrayAlpha || h.layout==Layout::Rgba) a=next_sample();
                p=rgba(r,g,b,a);
            }
            const auto tx=static_cast<std::size_t>(x/tile_side);
            strip[tx][static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)]=p;
            occupied[tx]|=static_cast<unsigned char>(p!=0U);
        }
        // Read from the just-decoded row, before any staging tile is cleared.
        overview.push_row(y,[&strip,y](int x) noexcept {
            return strip[static_cast<std::size_t>(x/tile_side)][static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)];
        });
        if (y%tile_side==tile_side-1 || y==height-1) {
            for (std::size_t tx=0;tx<strip.size();++tx) {
                if (occupied[tx]) image->write_tile(static_cast<int>(tx),y/tile_side,strip[tx]);
                strip[tx].fill(0U);occupied[tx]=0;
            }
        }
        if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(y+1)*99U/h.height));
    }
    if (h.kind<=3U) {if (!in.eof()) separators(in);}
    if (in.bad() || in.peek()!=std::char_traits<char>::eof()) throw std::invalid_argument("Trailing Netpbm data or input error");
    if (stop.stop_requested()) throw std::runtime_error("Image import cancelled");
    overview.finish();if (progress) progress(100U);
    return {std::move(image),std::move(preview),h.maxval>255U};
}

} // namespace cs::netpbm
