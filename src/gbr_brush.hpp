#pragma once

#include "vector_texture.hpp"
#include "utf8.hpp"
#include <array>
#include <string>
#include <cstdint>
#include <cmath>
#include <istream>
#include <ostream>

namespace cs {
// Portable GBR data. Spacing is a percentage of the source tip width.
// A grayscale tip is an opacity mask; a color tip retains straight RGBA.
struct GbrBrush {
    VectorTexturePtr image;
    std::string name;
    std::uint32_t spacing_percent=25;
    bool mask=true;
    unsigned source_version=2; // The writer always emits v2; v3 masks are quantized on read.
};
namespace gbr_detail {
inline constexpr std::uint32_t magic=0x47494d50U,header_size=28U,name_limit=4096U;
// Read one byte and report truncated input without substituting a zero sample.
[[nodiscard]] inline unsigned byte(std::istream& in) {
    const auto c=in.get();if (c==std::char_traits<char>::eof()) throw std::runtime_error("Truncated GBR brush");
    return static_cast<unsigned>(static_cast<unsigned char>(c));
}
// Read network-byte-order integers independently of machine endianness.
[[nodiscard]] inline std::uint32_t u32(std::istream& in) {
    std::uint32_t v=0;for (unsigned i=0;i<4U;++i) v=(v<<8U)|byte(in);return v;
}
// Write exactly one byte without signed-char conversion ambiguity.
inline void put(std::ostream& out,unsigned v) {
    const auto b=static_cast<unsigned char>(v&255U);out.write(reinterpret_cast<const char*>(&b),1);
}
// Write a network-byte-order unsigned integer.
inline void write_u32(std::ostream& out,std::uint32_t v) {
    for (unsigned shift=32U;shift;){shift-=8U;put(out,v>>shift);}
}
// The v2 name is optional, bounded and NUL-terminated when present.
inline void validate_name(const std::string& name) {
    if (name.size()>=name_limit || name.find('\0')!=std::string::npos || !valid_utf8(name))
        throw std::invalid_argument("Invalid GBR brush name");
}
// CinePaint identifier 18 stores the upper 16 bits of an IEEE binary32 value.
// Decode mathematically; reject nonfinite and non-normalized coverage instead of wrapping.
[[nodiscard]] inline unsigned short_float_opacity(unsigned word) {
    if (word==0x8000U) return 0;
    if (word>0x3f80U) throw std::invalid_argument("GBR v3 opacity outside [0,1]");
    const auto exponent=(word>>7U)&255U, fraction=word&127U;
    const double value=exponent?std::ldexp(static_cast<double>(128U+fraction),static_cast<int>(exponent)-134):std::ldexp(static_cast<double>(fraction),-133);
    return static_cast<unsigned>(std::lround(value*255.0));
}
} // namespace gbr_detail
// Decode a bounded GBR v1/v2 tip or normalized v3 identifier-18 opacity mask. Legacy names with
// unknown encoding are discarded, not guessed; output always uses v2.
[[nodiscard]] inline GbrBrush read_gbr_record(std::istream& in) {
    using namespace gbr_detail;
    const auto size=u32(in),version=u32(in),w=u32(in),h=u32(in),depth=u32(in);
    const auto fixed=version==1U?20U:header_size;
    const bool floating=version==3U && depth==18U;
    if ((version!=1U && version!=2U && version!=3U) || size<fixed || size>fixed+name_limit ||
        !w || !h || w>texture_side_limit || h>texture_side_limit ||
        (version==3U?!floating:(depth!=1U && depth!=4U)))
        throw std::invalid_argument("Unsupported GBR header or brush dimensions (1..256)");
    std::uint32_t spacing=25U; // GIMP legacy default: v1 has no spacing field.
    if (version!=1U) {
        if (u32(in)!=magic) throw std::invalid_argument("Invalid GBR signature");
        spacing=u32(in);
    }
    std::string name(size-fixed,'\0');
    if (!name.empty()) {
        in.read(name.data(),static_cast<std::streamsize>(name.size()));
        if (!in || name.back()!='\0') throw std::invalid_argument("Truncated or unterminated GBR name");
        name.pop_back();
        if (name.find('\0')!=std::string::npos) throw std::invalid_argument("Embedded GBR name terminator");
        if (version==1U && !valid_utf8(name)) name.clear();
        validate_name(name);
    }
    std::vector<Pixel> pixels(static_cast<std::size_t>(w)*h);
    // Decode whole sample blocks; exact-length reads detect truncation before use.
    std::array<unsigned char,4096> block{};
    const std::size_t stride=floating?2U:depth;
    for (std::size_t offset=0;offset<pixels.size();) {
        const auto count=std::min(pixels.size()-offset,block.size()/stride);
        in.read(reinterpret_cast<char*>(block.data()),static_cast<std::streamsize>(count*stride));
        if (!in) throw std::runtime_error("Truncated GBR brush");
        for (std::size_t i=0;i<count;++i) {
            const auto* sample=block.data()+i*stride;
            if (floating) pixels[offset+i]=static_cast<Pixel>(short_float_opacity((static_cast<unsigned>(sample[0])<<8U)|sample[1]))<<24U;
            else if (depth==1U) pixels[offset+i]=static_cast<Pixel>(sample[0])<<24U;
            else pixels[offset+i]=(static_cast<Pixel>(sample[3])<<24U)|(static_cast<Pixel>(sample[0])<<16U)|
                (static_cast<Pixel>(sample[1])<<8U)|sample[2];
        }
        offset+=count;
    }
    return {std::make_shared<const VectorTexture>(w,h,std::move(pixels)),std::move(name),spacing,depth==1U || floating,version};
}
// A standalone file must contain exactly one complete brush record.
[[nodiscard]] inline GbrBrush read_gbr_brush(std::istream& in) {
    auto result=read_gbr_record(in);
    if (in.peek()!=std::char_traits<char>::eof() || in.bad()) throw std::invalid_argument("Unexpected GBR trailing data or read failure");
    return result;
}
// Serialize the exact mask or RGBA samples in the documented GBR v2 layout.
// Mask export deliberately stores only opacity; the source RGB has no meaning.
inline void write_gbr_brush(std::ostream& out,const GbrBrush& brush) {
    using namespace gbr_detail;
    if (!brush.image) throw std::invalid_argument("Missing GBR brush image");
    validate_name(brush.name);
    write_u32(out,header_size+static_cast<std::uint32_t>(brush.name.size()+1U));
    write_u32(out,2);write_u32(out,brush.image->width());write_u32(out,brush.image->height());
    write_u32(out,brush.mask?1U:4U);write_u32(out,magic);write_u32(out,brush.spacing_percent);
    out.write(brush.name.c_str(),static_cast<std::streamsize>(brush.name.size()+1U));
    // Emit complete sample blocks with the identical channel order and no padding.
    std::array<unsigned char,4096> block{};
    const std::size_t stride=brush.mask?1U:4U;
    const auto pixels=brush.image->pixels();
    for (std::size_t offset=0;offset<pixels.size();) {
        const auto count=std::min(pixels.size()-offset,block.size()/stride);
        for (std::size_t i=0;i<count;++i) {
            const auto p=pixels[offset+i];auto* sample=block.data()+i*stride;
            if (brush.mask) sample[0]=static_cast<unsigned char>(p>>24U);
            else {
                sample[0]=static_cast<unsigned char>(p>>16U);sample[1]=static_cast<unsigned char>(p>>8U);
                sample[2]=static_cast<unsigned char>(p);sample[3]=static_cast<unsigned char>(p>>24U);
            }
        }
        out.write(reinterpret_cast<const char*>(block.data()),static_cast<std::streamsize>(count*stride));
        if (!out) throw std::runtime_error("Cannot write GBR brush");
        offset+=count;
    }
    if (!out) throw std::runtime_error("Cannot write GBR brush");
}
// Convert width-relative GIMP spacing to PictureStudio's diameter envelope.
// Return the actual value, even outside the supported 0.1..4.0 UI interval.
[[nodiscard]] inline double gbr_native_spacing(const GbrBrush& brush) {
    if (!brush.image) throw std::invalid_argument("Missing GBR brush image");
    const double w=brush.image->width(),h=brush.image->height();
    return (static_cast<double>(brush.spacing_percent)/100.0)*w/std::hypot(w,h);
}
// Convert a stored bitmap tip to an interchange record; round spacing to the
// nearest whole percentage of source tip width (at most half a percent).
[[nodiscard]] inline GbrBrush export_gbr_tip(const BitmapBrush& tip,std::string name) {
    if (tip.pipe || !tip.image || !std::isfinite(tip.spacing) || tip.spacing<.1 || tip.spacing>4.0)
        throw std::invalid_argument("Invalid GBR export tip");
    gbr_detail::validate_name(name);
    const double w=tip.image->width(),h=tip.image->height();
    const auto percent=static_cast<std::uint32_t>(std::lround(100.0*tip.spacing*std::hypot(w,h)/w));
    return {tip.image,std::move(name),percent,tip.tint};
}
} // namespace cs
