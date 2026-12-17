#pragma once

#include "export_metadata.hpp"
#include <array>
#include <cstdint>
#include <istream>
#include <ostream>
#include <utility>

namespace cs::pat {

inline constexpr int dimension_limit=10000;
inline constexpr std::size_t name_limit=255;
inline constexpr std::uint32_t magic=0x47504154U;
inline constexpr std::uint32_t header_bytes=24U;

// Read one network-order field, rejecting short reads.
[[nodiscard]] inline std::uint32_t read_word(std::istream& in) {
    std::array<unsigned char,4> b{};
    in.read(reinterpret_cast<char*>(b.data()),4);
    if (!in) throw std::invalid_argument("Truncated PAT header");
    return (static_cast<std::uint32_t>(b[0])<<24U)|(static_cast<std::uint32_t>(b[1])<<16U)|
        (static_cast<std::uint32_t>(b[2])<<8U)|b[3];
}

// Write one network-order field without native object layout assumptions.
inline void write_word(std::ostream& out,std::uint32_t value) {
    const std::array<unsigned char,4> b{static_cast<unsigned char>(value>>24U),static_cast<unsigned char>(value>>16U),
        static_cast<unsigned char>(value>>8U),static_cast<unsigned char>(value)};
    out.write(reinterpret_cast<const char*>(b.data()),4);
}

// Validate a bounded, single-line UTF-8 pattern description.
inline void validate_name(std::string_view name) {
    if (name.size()>name_limit || !valid_utf8(name)) throw std::invalid_argument("Invalid PAT name (UTF-8, max 255 bytes)");
    for (unsigned char c:name) if (c<32U || c==127U) throw std::invalid_argument("PAT name contains a control character");
}

// Represent the validated v1 raster header and its only managed text field.
struct Header {
    int width{},height{};
    unsigned channels{};
    std::string name;
};

// Validate exact payload extent before any image allocation; leave input at pixel data.
[[nodiscard]] inline Header read_header(std::istream& in,int max_side=dimension_limit) {
    if (max_side<1) throw std::invalid_argument("Invalid PAT import dimension limit");
    const auto size=read_word(in),version=read_word(in),w=read_word(in),h=read_word(in),channels=read_word(in),tag=read_word(in);
    const auto side=static_cast<unsigned>(std::min(max_side,dimension_limit));
    if (version!=1U || tag!=magic || size<=header_bytes || size>header_bytes+name_limit+1U ||
        !w || !h || w>side || h>side || channels<1U || channels>4U)
        throw std::invalid_argument("Unsupported PAT header or dimensions (1..10000)");
    std::string name(size-header_bytes,'\0');in.read(name.data(),static_cast<std::streamsize>(name.size()));
    if (!in || name.back()!='\0') throw std::invalid_argument("Truncated or unterminated PAT name");
    name.pop_back();validate_name(name);
    const auto start=in.tellg();if (start==std::istream::pos_type(-1)) throw std::invalid_argument("PAT input is not seekable");
    in.seekg(0,std::ios::end);const auto end=in.tellg();
    const auto bytes=static_cast<std::uint64_t>(w)*h*channels;
    if (!in || end<start || static_cast<std::uint64_t>(end-start)!=bytes) throw std::invalid_argument("PAT pixel extent disagrees with header");
    in.seekg(start);if (!in) throw std::runtime_error("Cannot rewind PAT input");
    return {static_cast<int>(w),static_cast<int>(h),channels,std::move(name)};
}

// PAT v1 has only a name; reject rather than silently discard other edited fields.
inline void validate_metadata(const ExportMetadata& metadata) {
    metadata.validate();if (!metadata.edit) return;
    validate_name(metadata.text[ExportMetadata::Title]);
    for (std::size_t i=1;i<metadata.text.size();++i) if (!metadata.text[i].empty())
        throw std::invalid_argument("PAT stores only Title (pattern name)");
}

// Expose the pattern name through the existing managed metadata editor.
[[nodiscard]] inline ExportMetadata read_metadata(std::istream& in) {
    ExportMetadata result;result.edit=true;result.text[ExportMetadata::Title]=read_header(in).name;return result;
}

} // namespace cs::pat
