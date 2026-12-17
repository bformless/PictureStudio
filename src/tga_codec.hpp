#pragma once

#include "tga_header.hpp"
#include "tga_metadata.hpp"
#include "png_reader.hpp"
#include "indexed_codec.hpp"
#include "pixel_io.hpp"
#include "viewport_zoom.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <istream>
#include <limits>
#include <span>
#include <vector>
#include <ostream>
#include <stdexcept>

namespace cs::tga {

// Read a fixed binary field exactly or reject truncated input.
template<std::size_t N> [[nodiscard]] inline std::array<unsigned char,N> field(std::istream& in) {
    std::array<unsigned char,N> bytes{};
    in.read(reinterpret_cast<char*>(bytes.data()),static_cast<std::streamsize>(N));
    if (!in) throw std::invalid_argument("Truncated TGA field");
    return bytes;
}

// Move to an explicitly validated absolute offset in the seekable input.
inline void seek(std::istream& in,std::uint64_t offset) {
    in.seekg(static_cast<std::streamoff>(offset),std::ios::beg);
    if (!in) throw std::runtime_error("Cannot seek TGA input");
}

// Describe the end of the raster payload and its alpha interpretation.
struct Payload {
    std::uint64_t end=0;
    bool alpha=false,premultiplied=false;
    std::uint32_t extension=0U;
};

// Locate the footer, extension and developer areas without reading raster data from them.
[[nodiscard]] inline Payload inspect_payload(std::istream& in,const Header& h,std::uint64_t start) {
    in.seekg(0,std::ios::end);const auto end=in.tellg();
    if (!in||end<std::istream::pos_type(0)) throw std::invalid_argument("Invalid TGA file extent");
    const auto size=static_cast<std::uint64_t>(end);
    if (size<start) throw std::invalid_argument("Truncated TGA header or palette");
    Payload result{size,h.attributes()!=0U,false,0U};
    if (size>=26U) {
        seek(in,size-26U);const auto footer=field<26>(in);
        if (std::string_view(reinterpret_cast<const char*>(footer.data()+8),18U)==footer_signature) {
            result.end=size-26U;
            const auto extension=le32(footer.data()),developer=le32(footer.data()+4);
            // Every nonzero ancillary offset must point entirely inside the pre-footer data.
            const auto record=[&](std::uint64_t offset,std::uint64_t length) {
                if (offset<start||offset>size-26U||length>size-26U-offset)
                    throw std::invalid_argument("Invalid TGA ancillary offset");
                result.end=std::min(result.end,offset);
            };
            if (extension) {
                record(extension,extension_size);seek(in,extension);const auto ext=field<extension_size>(in);
                result.extension=extension;
                if (le16(ext.data())!=extension_size) throw std::invalid_argument("Unsupported TGA extension size");
                const unsigned attribute=ext[494];
                if (attribute==2U||attribute>4U) throw std::invalid_argument("Unsupported TGA attribute interpretation");
                if (attribute>=3U&&!h.alpha_capacity()) throw std::invalid_argument("TGA alpha declaration conflicts with sample depth");
                result.alpha=attribute>=3U;result.premultiplied=attribute==4U;
                const auto correction=le32(ext.data()+482),stamp=le32(ext.data()+486),lines=le32(ext.data()+490);
                if (correction) record(correction,2048U);
                if (stamp) record(stamp,2U);
                if (lines) record(lines,4ULL*h.height);
            }
            if (developer) {
                record(developer,2U);seek(in,developer);const auto count=le16(field<2>(in).data());
                record(developer,2ULL+10ULL*count);
                for (unsigned i=0;i<count;++i) {
                    const auto entry=field<10>(in);const auto offset=le32(entry.data()+2),length=le32(entry.data()+6);
                    if (length) record(offset,length);
                }
            }
        }
    }
    if (result.end<start) throw std::invalid_argument("Invalid TGA raster extent");
    const auto count=static_cast<std::uint64_t>(h.width)*h.height;
    const auto bytes=result.end-start;
    const auto minimum=h.rle()?((count+127U)/128U)*(1U+h.sample_bytes()):count*h.sample_bytes();
    const auto maximum=count*(h.sample_bytes()+static_cast<unsigned>(h.rle()));
    if (bytes<minimum||bytes>maximum) throw std::invalid_argument("TGA raster extent is inconsistent with dimensions");
    seek(in,start);return result;
}

// Read only managed extension fields without decoding or modifying the source image.
[[nodiscard]] inline ExportMetadata read_metadata(std::istream& in) {
    if (in.tellg()!=std::istream::pos_type(0)) throw std::invalid_argument("TGA input must begin at its header");
    const auto h=parse_header(field<18>(in));if (!valid_header(h)) throw std::invalid_argument("Unsupported TGA header");
    const std::uint64_t palette_bytes=h.map==1U?static_cast<std::uint64_t>(h.length)*((h.map_depth+7U)/8U):0U;
    const auto payload=inspect_payload(in,h,18ULL+h.id+palette_bytes);
    if (!payload.extension) {ExportMetadata empty;empty.edit=true;return empty;}
    seek(in,payload.extension);return read_extension_text(field<extension_size>(in));
}

// Bound every sample read to the validated pixel-data region.
class PixelInput {
public:
    // Bind the stream at its current position with an explicit remaining-byte budget.
    PixelInput(std::istream& in,std::uint64_t bytes):in_(in),left_(bytes) {}
    // Consume a single byte without crossing the payload boundary.
    [[nodiscard]] unsigned byte() {
        if (!left_) throw std::invalid_argument("Truncated TGA pixel data");
        const int c=in_.get();if (c==std::char_traits<char>::eof()) throw std::invalid_argument("Truncated TGA pixel data");
        --left_;return static_cast<unsigned>(c);
    }
    // Consume a little-endian 16-bit sample or index.
    [[nodiscard]] unsigned word() {const auto lo=byte();return lo|(byte()<<8U);}
    // Report unread raster bytes for the final exact-extent check.
    [[nodiscard]] std::uint64_t left() const noexcept {return left_;}
private:
    std::istream& in_;
    std::uint64_t left_;
};

// Expand a 5-bit channel to the nearest 8-bit sample over the full range.
[[nodiscard]] constexpr unsigned expand5(unsigned v) noexcept {return (v*255U+15U)/31U;}

// Recover straight alpha from explicitly premultiplied 8-bit channels; hidden RGB is unavailable.
[[nodiscard]] constexpr Pixel straight(Pixel p) noexcept {
    const auto a=p>>24U;if (!a) return 0;
    // Round once and clamp noncanonical premultiplied input.
    const auto channel=[a](unsigned v) {return std::min(255U,(v*255U+a/2U)/a);};
    return rgba(channel((p>>16U)&255U),channel((p>>8U)&255U),channel(p&255U),a);
}

// Decode a direct or palette color sample in native BGR(A) byte order.
[[nodiscard]] inline Pixel color(PixelInput& input,unsigned depth,bool gray,bool alpha,bool premultiplied) {
    Pixel p=0;
    if (gray) {
        const auto v=input.byte();const auto a=depth==16U?input.byte():255U;
        p=rgba(v,v,v,alpha?a:255U);
    } else if (depth==15U||depth==16U) {
        const auto v=input.word();p=rgba(expand5((v>>10U)&31U),expand5((v>>5U)&31U),expand5(v&31U),alpha?((v&32768U)?255U:0U):255U);
    } else {
        const auto b=input.byte(),g=input.byte(),r=input.byte(),a=depth==32U?input.byte():255U;
        p=rgba(r,g,b,alpha?a:255U);
    }
    return premultiplied?straight(p):p;
}

// Decode literal and run packets, preserving packet state across scanlines.
class Decoder {
public:
    // Bind validated header and palette; enforce the total pixel count on every packet.
    Decoder(PixelInput& input,const Header& h,const Payload& payload,const std::vector<Pixel>& palette)
        :input_(input),h_(h),payload_(payload),palette_(palette),remaining_(static_cast<std::uint64_t>(h.width)*h.height) {}
    // Return the next pixel in file order; never read more samples than declared.
    [[nodiscard]] Pixel next() {
        if (!remaining_) throw std::logic_error("TGA pixel count exhausted");
        if (!h_.rle()) {--remaining_;return sample();}
        if (!packet_) {
            const auto tag=input_.byte();packet_=(tag&127U)+1U;repeated_=(tag&128U)!=0U;
            if (packet_>remaining_) throw std::invalid_argument("TGA packet exceeds image dimensions");
            if (repeated_) value_=sample();
        }
        --packet_;--remaining_;return repeated_?value_:sample();
    }
private:
    PixelInput& input_;const Header& h_;const Payload& payload_;const std::vector<Pixel>& palette_;
    std::uint64_t remaining_;unsigned packet_=0;bool repeated_=false;Pixel value_=0;
    // Resolve a palette index or decode a direct pixel.
    [[nodiscard]] Pixel sample() {
        if (!h_.indexed()) return color(input_,h_.depth,h_.gray(),payload_.alpha,payload_.premultiplied);
        const auto i=h_.depth==8U?input_.byte():input_.word();
        if (i<h_.first||i-h_.first>=palette_.size()) throw std::invalid_argument("TGA palette index out of range");
        return palette_[i-h_.first];
    }
};

// Decode a seekable TGA raster into tiles and a bounded area overview in canonical orientation.
[[nodiscard]] inline LoadedImage read(std::istream& in,std::size_t cache_bytes,std::stop_token stop={},
    const std::function<void(unsigned)>& progress={},int max_side=max_dimension) {
    if (cache_bytes<sizeof(Tile)||max_side<1||max_side>max_dimension||in.tellg()!=std::istream::pos_type(0))
        throw std::invalid_argument("Invalid TGA import limits or stream position");
    if (stop.stop_requested()) throw std::runtime_error("TGA import cancelled");
    const auto h=parse_header(field<18>(in));
    if (!valid_header(h)||h.width>static_cast<unsigned>(max_side)||h.height>static_cast<unsigned>(max_side))
        throw std::invalid_argument("Unsupported TGA header or dimensions");
    const std::uint64_t palette_bytes=h.map==1U?static_cast<std::uint64_t>(h.length)*((h.map_depth+7U)/8U):0U;
    const auto palette_start=18ULL+h.id,pixel_start=palette_start+palette_bytes;
    const auto payload=inspect_payload(in,h,pixel_start);
    seek(in,palette_start);PixelInput palette_input(in,palette_bytes);std::vector<Pixel> palette;
    if (h.indexed()) {
        palette.reserve(h.length);
        for (unsigned i=0;i<h.length;++i) palette.push_back(color(palette_input,h.map_depth,false,payload.alpha,payload.premultiplied));
    }
    seek(in,pixel_start);PixelInput input(in,payload.end-pixel_start);Decoder decoder(input,h,payload,palette);
    const int w=static_cast<int>(h.width),height=static_cast<int>(h.height);
    auto image=std::make_unique<TiledImage>(w,height);image->set_cache_byte_limit(cache_bytes);
    ImagePreview preview;const double scale=std::min(1.0,2048.0/std::max(w,height));
    preview.width=std::max(1,static_cast<int>(std::lround(w*scale)));
    preview.height=std::max(1,static_cast<int>(std::lround(height*scale)));
    preview.pixels.resize(static_cast<std::size_t>(preview.width)*static_cast<std::size_t>(preview.height));
    AreaOverview overview(w,height,preview.width,preview.height,preview.pixels);
    std::vector<Tile> strip(static_cast<std::size_t>(image->tile_columns()));std::vector<unsigned char> occupied(strip.size());
    for (int file_y=0;file_y<height;++file_y) {
        if (stop.stop_requested()) throw std::runtime_error("TGA import cancelled");
        const int y=h.top()?file_y:height-1-file_y;
        const auto row=static_cast<std::size_t>(y%tile_side)*tile_side;
        for (int file_x=0;file_x<w;++file_x) {
            const int x=h.right()?w-1-file_x:file_x;const auto p=decoder.next();const auto tx=static_cast<std::size_t>(x/tile_side);
            strip[tx][row+static_cast<std::size_t>(x%tile_side)]=p;occupied[tx]|=static_cast<unsigned char>(p!=0U);
        }
        // Area overview consumes canonical x order and file y order; reverse its rows below if needed.
        overview.push_row(file_y,[&strip,row](int x) noexcept {return strip[static_cast<std::size_t>(x/tile_side)][row+static_cast<std::size_t>(x%tile_side)];});
        if (file_y==height-1||(h.top()?y%tile_side==tile_side-1:y%tile_side==0)) {
            for (std::size_t tx=0;tx<strip.size();++tx) {
                if (occupied[tx]) image->write_tile(static_cast<int>(tx),y/tile_side,strip[tx]);
                strip[tx].fill(0U);occupied[tx]=0;
            }
        }
        if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(file_y+1)*99U/h.height));
    }
    if (input.left()) throw std::invalid_argument("Unexpected data before TGA ancillary area or end of file");
    overview.finish();if (stop.stop_requested()) throw std::runtime_error("TGA import cancelled");
    if (!h.top()) for (int y=0;y<preview.height/2;++y) {
        auto* a=preview.pixels.data()+static_cast<std::size_t>(y)*static_cast<std::size_t>(preview.width);
        auto* b=preview.pixels.data()+static_cast<std::size_t>(preview.height-1-y)*static_cast<std::size_t>(preview.width);
        std::swap_ranges(a,a+preview.width,b);
    }
    if (progress) progress(100U);
    return {std::move(image),std::move(preview),payload.premultiplied};
}

// Compare complete stored BGR(A) samples, not source pixels discarded by opaque conversion.
[[nodiscard]] inline bool equal_sample(std::span<const unsigned char> row,std::size_t a,std::size_t b,unsigned channels) noexcept {
    return std::memcmp(row.data()+a*channels,row.data()+b*channels,channels)==0;
}

// Encode one scanline as canonical TGA packets, each of at most 128 pixels.
inline void pack_row(std::span<const unsigned char> row,unsigned channels,std::vector<unsigned char>& packed) {
    if ((channels!=3U&&channels!=4U)||row.size()%channels!=0U) throw std::invalid_argument("Invalid TGA output row");
    const auto n=row.size()/channels;packed.clear();std::size_t x=0;
    while (x<n) {
        std::size_t count=1;
        while (count<128U&&x+count<n&&equal_sample(row,x,x+count,channels)) ++count;
        if (count>1U) {
            packed.push_back(static_cast<unsigned char>(127U+count));
            const auto* p=row.data()+x*channels;packed.insert(packed.end(),p,p+channels);
        } else {
            while (count<128U&&x+count<n) {
                if (x+count+1U<n&&equal_sample(row,x+count,x+count+1U,channels)) break;
                ++count;
            }
            packed.push_back(static_cast<unsigned char>(count-1U));
            const auto* p=row.data()+x*channels;packed.insert(packed.end(),p,p+count*channels);
        }
        x+=count;
    }
}

// Write top-left-origin RGB24 or straight RGBA32, with optional row-limited RLE packets.
inline void write(std::ostream& out,int width,int height,const TileSupplier& supply,bool alpha=true,bool rle=true,
    Pixel matte=0xffffffffU,std::stop_token stop={},const std::function<void(unsigned)>& progress={},const ExportMetadata& metadata={}) {
    if (!valid_image_dimensions(width,height)||width>dimension_limit||height>dimension_limit||!supply)
        throw std::invalid_argument("TGA requires dimensions in 1..65535 and a tile source");
    if (stop.stop_requested()) throw std::runtime_error("TGA export cancelled");
    validate_metadata(metadata);const bool has_metadata=metadata.has_text();
    if (has_metadata&&out.tellp()!=std::ostream::pos_type(0)) throw std::invalid_argument("TGA text metadata requires a new seekable output stream");
    std::array<unsigned char,18> header{};header[2]=static_cast<unsigned char>(rle?10:2);
    header[12]=static_cast<unsigned char>(width&255);header[13]=static_cast<unsigned char>(width>>8);
    header[14]=static_cast<unsigned char>(height&255);header[15]=static_cast<unsigned char>(height>>8);
    const unsigned channels=alpha?4U:3U;header[16]=static_cast<unsigned char>(channels*8U);header[17]=static_cast<unsigned char>(alpha?40U:32U);
    out.write(reinterpret_cast<const char*>(header.data()),static_cast<std::streamsize>(header.size()));
    constexpr std::size_t budget=4U*1024U*1024U;const auto pitch=static_cast<std::size_t>(width)*channels;
    const int rows=static_cast<int>(std::clamp<std::size_t>(budget/pitch,1U,tile_side));
    std::vector<unsigned char> band(pitch*static_cast<std::size_t>(std::min(rows,height)));
    std::vector<unsigned char> packed;if (rle) packed.reserve(pitch+static_cast<std::size_t>(width));
    std::uint64_t written=header.size();
    auto scratch=std::make_unique<Tile>();
    for (int top=0;top<height;top+=rows) {
        if (stop.stop_requested()) throw std::runtime_error("TGA export cancelled");
        const int n=std::min(rows,height-top);
        for (int ty=top/tile_side;ty<=(top+n-1)/tile_side;++ty) for (int tx=0;tx<(width+tile_side-1)/tile_side;++tx) {
            const auto& tile=supply(tx,ty,*scratch);const int x=tx*tile_side,columns=std::min(tile_side,width-x);
            for (int y=std::max(top,ty*tile_side);y<std::min(top+n,(ty+1)*tile_side);++y) {
                const auto* p=tile.data()+static_cast<std::size_t>(y%tile_side)*tile_side;
                auto* dst=band.data()+static_cast<std::size_t>(y-top)*pitch+static_cast<std::size_t>(x)*channels;
                for (int i=0;i<columns;++i) to_bgr_bytes(dst+static_cast<std::size_t>(i)*channels,p[i],alpha,matte);
            }
        }
        for (int y=0;y<n;++y) {
            if (stop.stop_requested()) throw std::runtime_error("TGA export cancelled");
            const auto* p=band.data()+static_cast<std::size_t>(y)*pitch;
            if (rle) {
                pack_row({p,pitch},channels,packed);
                out.write(reinterpret_cast<const char*>(packed.data()),static_cast<std::streamsize>(packed.size()));written+=packed.size();
            } else {out.write(reinterpret_cast<const char*>(p),static_cast<std::streamsize>(pitch));written+=pitch;}
            if (!out) throw std::runtime_error("TGA output write failed");
        }
        if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(top+n)*99U/static_cast<unsigned>(height)));
    }
    if (stop.stop_requested()) throw std::runtime_error("TGA export cancelled");
    std::array<char,8> offsets{};
    if (has_metadata) {
        if (written>std::numeric_limits<std::uint32_t>::max()) throw std::invalid_argument("TGA extension offset exceeds its 32-bit field");
        const auto ext=make_extension(metadata,alpha);
        for (unsigned i=0;i<4U;++i) offsets[i]=static_cast<char>(static_cast<unsigned char>(written>>(8U*i)));
        out.write(reinterpret_cast<const char*>(ext.data()),static_cast<std::streamsize>(ext.size()));
    }
    out.write(offsets.data(),static_cast<std::streamsize>(offsets.size()));
    out.write(footer_signature.data(),static_cast<std::streamsize>(footer_signature.size()));
    if (!out) throw std::runtime_error("TGA output write failed");
    if (progress) progress(100U);
}

} // namespace cs::tga
