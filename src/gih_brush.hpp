#pragma once
#include "gbr_brush.hpp"
#include <charconv>
#include <string_view>

namespace cs {
// Preserve the external pipe metadata and ordered, native-decoded cells.
// Selection is handled separately by the native dynamics engine.
struct GihBrush {
    std::string name,parameters;
    std::vector<GbrBrush> cells;
};
inline constexpr std::size_t gih_cell_limit=128U;
inline constexpr std::size_t gih_line_limit=4096U;
// Read one bounded UTF-8 header line; accept LF and CRLF, reject embedded controls.
[[nodiscard]] inline std::string gih_line(std::istream& in) {
    std::string line;
    for (;;) {
        const auto c=in.get();
        if (c==std::char_traits<char>::eof()) throw std::invalid_argument("Truncated GIH header");
        if (c=='\n') break;
        if (line.size()>=gih_line_limit) {
            // CRLF has the same payload limit as LF; no other extra byte is legal.
            if (c=='\r' && in.get()=='\n') return line;
            throw std::length_error("GIH header exceeds limit");
        }
        line.push_back(static_cast<char>(c));
    }
    if (!line.empty() && line.back()=='\r') line.pop_back();
    return line;
}
// Check both decoded and user-supplied header fields before storing or writing them.
inline void validate_gih_field(std::string_view text) {
    if (text.size()>gih_line_limit || !valid_utf8(std::string(text))) throw std::invalid_argument("Invalid GIH header field");
    for (const unsigned char c:text) if (c<32U || c==127U) throw std::invalid_argument("Invalid GIH header control character");
}
// Decode an ordered GIMP image pipe without trusting its optional metadata count.
[[nodiscard]] inline GihBrush read_gih_brush(std::istream& in) {
    GihBrush pipe;pipe.name=gih_line(in);validate_gih_field(pipe.name);
    const auto header=gih_line(in);validate_gih_field(header);
    const auto space=header.find(' ');const auto number=std::string_view(header).substr(0,space);
    std::size_t count=0;const auto parsed=std::from_chars(number.data(),number.data()+number.size(),count);
    if (parsed.ec!=std::errc{} || parsed.ptr!=number.data()+number.size() || count==0 || count>gih_cell_limit)
        throw std::invalid_argument("GIH cell count must be 1..128");
    if (space!=std::string::npos) pipe.parameters=header.substr(space+1U);
    pipe.cells.reserve(count);
    for (std::size_t i=0;i<count;++i) pipe.cells.push_back(read_gbr_record(in));
    if (in.peek()!=std::char_traits<char>::eof() || in.bad()) throw std::invalid_argument("Unexpected GIH trailing data or read failure");
    return pipe;
}
// Write the native samples as GBR v2 cells, retaining opaque header parameters.
// Legacy v3 source opacity was already quantized by the GBR reader.
inline void write_gih_brush(std::ostream& out,const GihBrush& pipe) {
    validate_gih_field(pipe.name);validate_gih_field(pipe.parameters);
    if (pipe.cells.empty() || pipe.cells.size()>gih_cell_limit) throw std::invalid_argument("Invalid GIH cell count");
    const auto header=std::to_string(pipe.cells.size())+(pipe.parameters.empty()?std::string{}:" "+pipe.parameters);
    if (header.size()>gih_line_limit) throw std::length_error("GIH header exceeds limit");
    for (const auto& cell:pipe.cells) {if (!cell.image) throw std::invalid_argument("Missing GIH cell");gbr_detail::validate_name(cell.name);}
    // Unformatted writes keep caller width and fill settings out of the wire format.
    out.write(pipe.name.data(),static_cast<std::streamsize>(pipe.name.size()));
    out.put('\n');
    out.write(header.data(),static_cast<std::streamsize>(header.size()));
    out.put('\n');
    for (const auto& cell:pipe.cells) write_gbr_brush(out,cell);
    if (!out) throw std::runtime_error("Cannot write GIH pipe");
}
} // namespace cs
