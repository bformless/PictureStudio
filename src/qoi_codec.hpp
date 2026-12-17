#pragma once

#include "png_reader.hpp"
#include "indexed_codec.hpp"
#include "pixel_io.hpp"
#include "viewport_zoom.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <istream>
#include <ostream>
#include <stdexcept>
#include <string_view>

namespace cs::qoi {

inline constexpr std::array<unsigned char,8> end_marker{0,0,0,0,0,0,0,1};

// Read one byte or reject a truncated QOI stream.
[[nodiscard]] inline unsigned byte(std::istream& in) {
    const int c=in.get();
    if (c==std::char_traits<char>::eof()) throw std::invalid_argument("Truncated QOI stream");
    return static_cast<unsigned>(c);
}

// Read a network-order unsigned dimension.
[[nodiscard]] inline std::uint32_t word(std::istream& in) {
    std::uint32_t n=0;
    for (unsigned i=0;i<4U;++i) n=(n<<8U)|byte(in);
    return n;
}

// Emit exactly one byte; stream errors are checked by the writer.
inline void put(std::ostream& out,unsigned n) {out.put(static_cast<char>(static_cast<unsigned char>(n)));}

// Emit a 32-bit dimension in network byte order.
inline void put_word(std::ostream& out,std::uint32_t n) {
    for (unsigned shift:{24U,16U,8U,0U}) put(out,(n>>shift)&255U);
}

// Extract a channel as a bounded signed integer for difference arithmetic.
[[nodiscard]] constexpr int channel(Pixel p,unsigned shift) noexcept {return static_cast<int>((p>>shift)&255U);}

// Compute the QOI v1 color-table index from straight RGBA bytes.
[[nodiscard]] constexpr unsigned hash(Pixel p) noexcept {
    return static_cast<unsigned>(3*channel(p,16)+5*channel(p,8)+7*channel(p,0)+11*channel(p,24))&63U;
}

// Apply signed channel differences modulo 256 while preserving alpha.
[[nodiscard]] constexpr Pixel delta(Pixel p,int dr,int dg,int db) noexcept {
    return rgba(static_cast<unsigned>(channel(p,16)+dr),static_cast<unsigned>(channel(p,8)+dg),
        static_cast<unsigned>(channel(p,0)+db),static_cast<unsigned>(channel(p,24)));
}

// Map a modular byte difference to its canonical signed representative.
[[nodiscard]] constexpr int difference(int a,int b) noexcept {return ((a-b+384)%256)-128;}

// Own the exact QOI decoding state; runs can cross row and tile boundaries.
class Decoder {
public:
    // Bind one validated pixel stream and its exact declared pixel count.
    Decoder(std::istream& in,std::uint64_t count):in_(in),remaining_(count) {}

    // Decode one pixel; reject a run extending beyond the declared image.
    [[nodiscard]] Pixel next() {
        if (!remaining_) throw std::logic_error("QOI pixel count exhausted");
        if (!run_) {
            const unsigned tag=byte(in_);
            if (tag==254U || tag==255U) {
                const unsigned r=byte(in_),g=byte(in_),b=byte(in_);
                const unsigned a=tag==255U?byte(in_):previous_>>24U;
                previous_=rgba(r,g,b,a);
            } else if (tag<64U) previous_=index_[tag];
            else if (tag<128U) previous_=delta(previous_,static_cast<int>((tag>>4U)&3U)-2,
                static_cast<int>((tag>>2U)&3U)-2,static_cast<int>(tag&3U)-2);
            else if (tag<192U) {
                const int dg=static_cast<int>(tag&63U)-32;
                const unsigned other=byte(in_);
                previous_=delta(previous_,dg+static_cast<int>(other>>4U)-8,dg,dg+static_cast<int>(other&15U)-8);
            } else {
                run_=(tag&63U)+1U;
                if (run_>remaining_) throw std::invalid_argument("QOI run exceeds image dimensions");
            }
        }
        if (run_) --run_;
        --remaining_;index_[hash(previous_)]=previous_;
        return previous_;
    }

    // Require the precise pixel count, canonical end marker and no trailing data.
    void finish() {
        if (remaining_ || run_) throw std::logic_error("Incomplete QOI image");
        for (const auto b:end_marker) if (byte(in_)!=b) throw std::invalid_argument("Invalid QOI end marker");
        if (in_.peek()!=std::char_traits<char>::eof() || in_.bad()) throw std::invalid_argument("Trailing QOI data or input error");
    }
private:
    std::istream& in_;
    std::uint64_t remaining_;
    std::array<Pixel,64> index_{};
    Pixel previous_=0xff000000U;
    unsigned run_=0;
};

// Own the exact QOI encoding state; choose run, index, differences or explicit bytes.
class Encoder {
public:
    // Bind a binary stream without taking its ownership.
    explicit Encoder(std::ostream& out):out_(out) {}

    // Append one straight-alpha pixel, keeping all state across bands.
    void push(Pixel p) {
        if (p==previous_) {
            if (++run_==62U) flush_run();
            return;
        }
        flush_run();
        const auto slot=hash(p);
        if (index_[slot]==p) put(out_,slot);
        else {
            index_[slot]=p;
            const int r=channel(p,16),g=channel(p,8),b=channel(p,0);
            if ((p>>24U)!=(previous_>>24U)) {
                put(out_,255U);put(out_,static_cast<unsigned>(r));put(out_,static_cast<unsigned>(g));
                put(out_,static_cast<unsigned>(b));put(out_,p>>24U);
            } else {
                const int dr=difference(r,channel(previous_,16)),dg=difference(g,channel(previous_,8)),db=difference(b,channel(previous_,0));
                const int rg=difference(dr,dg),bg=difference(db,dg);
                if (dr>=-2 && dr<=1 && dg>=-2 && dg<=1 && db>=-2 && db<=1)
                    put(out_,64U|static_cast<unsigned>((dr+2)*16+(dg+2)*4+db+2));
                else if (dg>=-32 && dg<=31 && rg>=-8 && rg<=7 && bg>=-8 && bg<=7) {
                    put(out_,128U|static_cast<unsigned>(dg+32));put(out_,static_cast<unsigned>((rg+8)*16+bg+8));
                } else {
                    put(out_,254U);put(out_,static_cast<unsigned>(r));put(out_,static_cast<unsigned>(g));put(out_,static_cast<unsigned>(b));
                }
            }
        }
        previous_=p;
    }

    // Complete the last run and emit the eight-byte QOI terminator.
    void finish() {flush_run();for (const auto b:end_marker) put(out_,b);}
private:
    std::ostream& out_;
    std::array<Pixel,64> index_{};
    Pixel previous_=0xff000000U;
    unsigned run_=0;

    // Flush a run of 1..62 repeats; mirror the decoder's table update.
    void flush_run() {
        if (!run_) return;
        put(out_,192U|(run_-1U));index_[hash(previous_)]=previous_;run_=0;
    }
};

// Convert linear RGB to the editor's encoded sRGB representation, with 8-bit quantization.
[[nodiscard]] inline std::array<unsigned,256> linear_to_srgb() {
    std::array<unsigned,256> table{};
    for (unsigned i=0;i<table.size();++i) {
        const double x=static_cast<double>(i)/255.0;
        const double s=x<=0.0031308?12.92*x:1.055*std::pow(x,1.0/2.4)-0.055;
        table[i]=static_cast<unsigned>(std::lround(s*255.0));
    }
    return table;
}

// Validate the compressed extent before allocating raster storage (seekable input).
inline void validate_extent(std::istream& in,std::uint64_t pixels) {
    const auto start=in.tellg();
    if (start==std::istream::pos_type(-1)) throw std::invalid_argument("QOI input is not seekable");
    in.seekg(0,std::ios::end);const auto end=in.tellg();
    if (!in || end<start) throw std::invalid_argument("Invalid QOI extent");
    const auto bytes=static_cast<std::uint64_t>(end-start);
    if (bytes<(pixels+61U)/62U+8U || bytes>5U*pixels+8U) throw std::invalid_argument("QOI extent is inconsistent with dimensions");
    in.seekg(start);if (!in) throw std::runtime_error("Cannot rewind QOI payload");
}

// Decode a complete v1 QOI image into disk-backed tiles and a bounded area preview.
[[nodiscard]] inline LoadedImage read(std::istream& in,std::size_t cache_bytes,
    std::stop_token stop={},const std::function<void(unsigned)>& progress={},int max_side=max_dimension) {
    if (cache_bytes<sizeof(Tile) || max_side<1 || max_side>max_dimension) throw std::invalid_argument("Invalid QOI import limits");
    if (stop.stop_requested()) throw std::runtime_error("QOI import cancelled");
    for (const char c:std::string_view("qoif")) if (byte(in)!=static_cast<unsigned>(c)) throw std::invalid_argument("Invalid QOI signature");
    const auto width=word(in),height=word(in);
    const auto channels=byte(in),space=byte(in);
    if (!width || !height || width>static_cast<unsigned>(max_side) || height>static_cast<unsigned>(max_side) ||
        (channels!=3U && channels!=4U) || space>1U) throw std::invalid_argument("Invalid QOI header or dimensions");
    const auto count=static_cast<std::uint64_t>(width)*height;validate_extent(in,count);
    const int w=static_cast<int>(width),h=static_cast<int>(height);
    Decoder decoder(in,count);auto image=std::make_unique<TiledImage>(w,h);image->set_cache_byte_limit(cache_bytes);
    ImagePreview preview;const double scale=std::min(1.0,2048.0/std::max(w,h));
    preview.width=std::max(1,static_cast<int>(std::lround(w*scale)));
    preview.height=std::max(1,static_cast<int>(std::lround(h*scale)));
    preview.pixels.resize(static_cast<std::size_t>(preview.width)*static_cast<std::size_t>(preview.height));
    AreaOverview overview(w,h,preview.width,preview.height,preview.pixels);
    std::vector<Tile> strip(static_cast<std::size_t>(image->tile_columns()));
    std::vector<unsigned char> occupied(strip.size());
    const auto lut=space==1U?linear_to_srgb():std::array<unsigned,256>{};
    for (int y=0;y<h;++y) {
        if (stop.stop_requested()) throw std::runtime_error("QOI import cancelled");
        const auto row=static_cast<std::size_t>(y%tile_side)*tile_side;
        for (int x=0;x<w;++x) {
            auto p=decoder.next();
            if (space==1U) p=rgba(lut[(p>>16U)&255U],lut[(p>>8U)&255U],lut[p&255U],p>>24U);
            const auto tx=static_cast<std::size_t>(x/tile_side);strip[tx][row+static_cast<std::size_t>(x%tile_side)]=p;
            occupied[tx]|=static_cast<unsigned char>(p!=0U);
        }
        // Area preview consumes the exact decoded row before the strip is flushed.
        overview.push_row(y,[&strip,row](int x) noexcept {return strip[static_cast<std::size_t>(x/tile_side)][row+static_cast<std::size_t>(x%tile_side)];});
        if (y%tile_side==tile_side-1 || y==h-1) for (std::size_t tx=0;tx<strip.size();++tx) {
            if (occupied[tx]) image->write_tile(static_cast<int>(tx),y/tile_side,strip[tx]);
            strip[tx].fill(0U);occupied[tx]=0;
        }
        if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(y+1)*99U/height));
    }
    decoder.finish();if (stop.stop_requested()) throw std::runtime_error("QOI import cancelled");
    overview.finish();if (progress) progress(100U);
    return {std::move(image),std::move(preview),space==1U};
}

// Encode sRGB straight RGBA, or opaque RGB composited on the requested matte.
inline void write(std::ostream& out,int width,int height,const TileSupplier& supply,bool alpha=true,Pixel matte=0xffffffffU,
    std::stop_token stop={},const std::function<void(unsigned)>& progress={}) {
    if (!valid_image_dimensions(width,height) || !supply) throw std::invalid_argument("Invalid QOI export dimensions or source");
    if (stop.stop_requested()) throw std::runtime_error("QOI export cancelled");
    out.write("qoif",4);put_word(out,static_cast<unsigned>(width));put_word(out,static_cast<unsigned>(height));put(out,alpha?4U:3U);put(out,0U);
    // Gather bounded bands in file order; never read a whole image into memory.
    constexpr std::size_t budget=4U*1024U*1024U;
    const auto pitch=static_cast<std::size_t>(width);
    const int rows=static_cast<int>(std::clamp<std::size_t>(budget/(pitch*sizeof(Pixel)),1U,tile_side));
    std::vector<Pixel> band(pitch*static_cast<std::size_t>(std::min(rows,height)));
    auto scratch=std::make_unique<Tile>();Encoder encoder(out);
    for (int top=0;top<height;top+=rows) {
        if (stop.stop_requested()) throw std::runtime_error("QOI export cancelled");
        const int n=std::min(rows,height-top);
        for (int ty=top/tile_side;ty<=(top+n-1)/tile_side;++ty) for (int tx=0;tx<(width+tile_side-1)/tile_side;++tx) {
            const auto& tile=supply(tx,ty,*scratch);
            const int x=tx*tile_side,columns=std::min(tile_side,width-x);
            for (int y=std::max(top,ty*tile_side);y<std::min(top+n,(ty+1)*tile_side);++y)
                std::copy_n(tile.data()+static_cast<std::size_t>(y%tile_side)*tile_side,columns,
                    band.data()+static_cast<std::size_t>(y-top)*pitch+static_cast<std::size_t>(x));
        }
        for (int y=0;y<n;++y) {
            if (stop.stop_requested()) throw std::runtime_error("QOI export cancelled");
            for (std::size_t x=0;x<pitch;++x) {
                Pixel p=band[static_cast<std::size_t>(y)*pitch+x];
                if (!alpha) {std::uint8_t bgr[3];to_bgr_bytes(bgr,p,false,matte);p=rgba(bgr[2],bgr[1],bgr[0]);}
                encoder.push(p);
            }
        }
        if (!out) throw std::runtime_error("QOI output write failed");
        if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(top+n)*99U/static_cast<unsigned>(height)));
    }
    if (stop.stop_requested()) throw std::runtime_error("QOI export cancelled");
    encoder.finish();if (!out) throw std::runtime_error("QOI output write failed");if (progress) progress(100U);
}

} // namespace cs::qoi
