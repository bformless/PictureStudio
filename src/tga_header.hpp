#pragma once

#include <array>
#include <cstdint>
#include <string_view>

namespace cs::tga {

inline constexpr std::string_view footer_signature{"TRUEVISION-XFILE.\0",18U};
inline constexpr int dimension_limit=65535;

// Decode a little-endian 16-bit TGA field without relying on native layout.
[[nodiscard]] constexpr unsigned le16(const unsigned char* p) noexcept {
    return static_cast<unsigned>(p[0])|(static_cast<unsigned>(p[1])<<8U);
}

// Decode a little-endian 32-bit TGA field without relying on native layout.
[[nodiscard]] constexpr std::uint32_t le32(const unsigned char* p) noexcept {
    return static_cast<std::uint32_t>(p[0])|(static_cast<std::uint32_t>(p[1])<<8U)|
        (static_cast<std::uint32_t>(p[2])<<16U)|(static_cast<std::uint32_t>(p[3])<<24U);
}

// Represent only the supported raster types and relevant image header fields.
struct Header {
    unsigned id=0,map=0,type=0,first=0,length=0,map_depth=0,width=0,height=0,depth=0,descriptor=0;
    // Identify color-mapped image types, including RLE.
    [[nodiscard]] constexpr bool indexed() const noexcept {return type==1U||type==9U;}
    // Identify grayscale image types, including RLE.
    [[nodiscard]] constexpr bool gray() const noexcept {return type==3U||type==11U;}
    // Identify packet-compressed image types.
    [[nodiscard]] constexpr bool rle() const noexcept {return type>=9U;}
    // Return the sample depth of a direct pixel or a palette entry.
    [[nodiscard]] constexpr unsigned color_depth() const noexcept {return indexed()?map_depth:depth;}
    // Return the declared number of alpha/attribute bits.
    [[nodiscard]] constexpr unsigned attributes() const noexcept {return descriptor&15U;}
    // Identify top-origin storage.
    [[nodiscard]] constexpr bool top() const noexcept {return (descriptor&32U)!=0U;}
    // Identify right-origin storage.
    [[nodiscard]] constexpr bool right() const noexcept {return (descriptor&16U)!=0U;}
    // Return the number of stored bytes per pixel/index.
    [[nodiscard]] constexpr unsigned sample_bytes() const noexcept {return (depth+7U)/8U;}
    // Return the possible number of alpha bits in the stored representation.
    [[nodiscard]] constexpr unsigned alpha_capacity() const noexcept {
        return gray()?(depth==16U?8U:0U):color_depth()==16U?1U:color_depth()==32U?8U:0U;
    }
};

// Extract the fields used for dispatch and decoding from the fixed 18-byte header.
[[nodiscard]] constexpr Header parse_header(const std::array<unsigned char,18>& b) noexcept {
    return {b[0],b[1],b[2],le16(b.data()+3),le16(b.data()+5),b[7],le16(b.data()+12),le16(b.data()+14),b[16],b[17]};
}

// Accept only explicit, supported combinations; interleaved legacy layouts are excluded.
[[nodiscard]] constexpr bool valid_header(const Header& h) noexcept {
    if (!h.width||!h.height||h.width>65535U||h.height>65535U||h.id>255U||h.first>65535U||h.length>65535U||h.descriptor>255U||h.map>1U||(h.descriptor&192U)!=0U) return false;
    if (h.type!=1U&&h.type!=2U&&h.type!=3U&&h.type!=9U&&h.type!=10U&&h.type!=11U) return false;
    if (h.map==1U&&(!h.length||h.first+h.length>65536U||
        (h.map_depth!=15U&&h.map_depth!=16U&&h.map_depth!=24U&&h.map_depth!=32U))) return false;
    if (h.indexed()&&(h.map!=1U||(h.depth!=8U&&h.depth!=16U))) return false;
    if (h.gray()&&h.depth!=8U&&h.depth!=16U) return false;
    if (!h.indexed()&&!h.gray()&&h.depth!=15U&&h.depth!=16U&&h.depth!=24U&&h.depth!=32U) return false;
    return h.attributes()==0U||h.attributes()==h.alpha_capacity();
}

} // namespace cs::tga
