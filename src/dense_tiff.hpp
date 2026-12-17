#pragma once
#include "bigtiff_rgba16.hpp"
#include "cmyk_document.hpp"

namespace cs::dense {
// Interleaved little-endian decoder samples with optional straight alpha.
struct Layout {
    unsigned width,height,bits;
    bool ink,alpha,floating;
    // Count color components plus the optional independent coverage channel.
    [[nodiscard]] unsigned channels() const noexcept {return (ink?4U:3U)+unsigned(alpha);}
};

// Emit a sorted TIFF directory followed by bounded strips, without numerical conversion.
template<class ReadBand>
void write(std::ostream& out,Layout l,bool big,std::span<const unsigned char> profile,
           ReadBand read,std::stop_token stop={},std::string_view xmp={}) {
    using namespace bps::bigtiff::detail;
    cancel(stop);
    if (!l.width || !l.height || l.width>100000U || l.height>100000U ||
        (l.floating?(l.ink || l.bits!=32U):(l.bits!=8U && l.bits!=16U)))
        throw std::invalid_argument("Unsupported native TIFF dimensions or representation");
    if (!xmp.empty() && (xmp.size()<=8U || xmp.size()>512U*1024U))
        throw std::length_error("Invalid XMP packet size");
    ink::validate_icc_container(profile,l.ink?0x434d594bU:0x52474220U);
    const unsigned channels=l.channels(),pitch=l.width*channels*(l.bits/8U);
    const unsigned rows=std::min(l.height,(8U*1024U*1024U)/pitch);
    const unsigned strips=1U+(l.height-1U)/rows,word=big?8U:4U;
    const unsigned count=12U+unsigned(l.alpha)+unsigned(!profile.empty())+unsigned(!xmp.empty());
    const std::uint64_t end=(big?32U:14U)+count*(big?20U:12U);
    const bool external=channels*2U>word;
    const auto bits_at=aligned(end),format_at=bits_at+(external?2U*channels:0U);
    const auto offsets=aligned(format_at+(external?2U*channels:0U));
    const auto table=strips>1U?strips*word:0U;
    const auto sizes=offsets+table,icc_at=sizes+table,xmp_at=aligned(icc_at+profile.size()),start=aligned(xmp_at+xmp.size());
    const auto bytes=std::uint64_t(pitch)*l.height;
    if (!big && start+bytes>bps::bigtiff::classic_file_limit)
        throw std::length_error("Classic TIFF exceeds 32-bit offsets. Choose .btf");
    // Up to four SHORTs fit the BigTIFF value slot.
    const auto repeated=[channels](unsigned value) {
        std::uint64_t packed=0;
        for (unsigned i=0;i<channels && i<4U;++i) packed|=std::uint64_t(value)<<(16U*i);
        return packed;
    };
    // Keep tag offsets and count widths consistent with the header.
    const auto field=[&](unsigned tag,unsigned type,std::uint64_t n,std::uint64_t value) {
        entry(out,tag,type,n,value,word);
    };
    put(out,0x4949,2);put(out,big?43:42,2);
    if (big) {put(out,8,2);put(out,0,2);}
    put(out,big?16:8,word);put(out,count,big?8:2);
    field(256,4,1,l.width);field(257,4,1,l.height);
    field(258,3,channels,external?bits_at:repeated(l.bits));
    field(259,3,1,1);field(262,3,1,l.ink?5:2);
    field(273,big?16:4,strips,strips>1?offsets:start);
    field(274,3,1,1);field(277,3,1,channels);field(278,4,1,rows);
    field(279,big?16:4,strips,strips>1?sizes:bytes);field(284,3,1,1);
    if (l.alpha) field(338,3,1,2);
    const unsigned format=l.floating?3U:1U;
    field(339,3,channels,external?format_at:repeated(format));
    if (!xmp.empty()) field(700,1,xmp.size(),xmp_at);
    if (!profile.empty()) field(34675,7,profile.size(),icc_at);
    put(out,0,word);
    for (auto i=end;i<bits_at;++i) put(out,0,1);
    if (external) {
        for (unsigned i=0;i<channels;++i) put(out,l.bits,2);
        for (unsigned i=0;i<channels;++i) put(out,format,2);
        for (auto i=format_at+2U*channels;i<offsets;++i) put(out,0,1);
    }
    if (strips>1) {
        for (unsigned i=0;i<strips;++i) put(out,start+std::uint64_t(i)*rows*pitch,word);
        for (unsigned i=0;i<strips;++i) put(out,std::min(rows,l.height-i*rows)*pitch,word);
    }
    if (!profile.empty()) out.write(reinterpret_cast<const char*>(profile.data()),static_cast<std::streamsize>(profile.size()));
    for (auto i=icc_at+profile.size();i<xmp_at;++i) put(out,0,1);
    if (!xmp.empty()) out.write(xmp.data(),static_cast<std::streamsize>(xmp.size()));
    for (auto i=xmp_at+xmp.size();i<start;++i) put(out,0,1);
    if (!out || out.tellp()!=static_cast<std::streamoff>(start)) throw std::runtime_error("Invalid TIFF directory extent");
    std::vector<unsigned char> data(pitch*rows);
    for (unsigned y=0;y<l.height;y+=rows) {
        cancel(stop);
        const auto n=std::min(rows,l.height-y);
        read(y,n,pitch,std::span<unsigned char>(data).first(n*pitch));
        if (!out.write(reinterpret_cast<const char*>(data.data()),n*pitch))
            throw std::runtime_error("Cannot write native TIFF strip");
    }
    cancel(stop);
}
} // namespace cs::dense
