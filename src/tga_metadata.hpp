#pragma once

#include "export_metadata.hpp"
#include <array>
#include <cstddef>
#include <string_view>

namespace cs::tga {

inline constexpr std::size_t extension_size=495U;
using Extension=std::array<unsigned char,extension_size>;

// Require one printable ASCII field of the exact TGA capacity.
inline void validate_line(std::string_view line,std::size_t capacity) {
    if (line.size()>capacity) throw std::invalid_argument("TGA metadata field exceeds its format limit");
    for (const unsigned char c:line) if (c<32U||c>126U)
        throw std::invalid_argument("TGA metadata requires printable ASCII");
}

// Split up to four lines; normalize CRLF to the TGA line representation.
[[nodiscard]] inline std::array<std::string_view,4> comment_lines(std::string_view text) {
    std::array<std::string_view,4> lines{};std::size_t count=0;
    for (;;) {
        if (count==lines.size()) throw std::invalid_argument("TGA Comment supports at most four lines of 80 ASCII characters");
        const auto end=text.find('\n');auto line=text.substr(0,end);
        if (end!=std::string_view::npos&&line.ends_with('\r')) line.remove_suffix(1U);
        validate_line(line,80U);lines[count++]=line;
        if (end==std::string_view::npos) break;
        text.remove_prefix(end+1U);
    }
    return lines;
}

// Reject unsupported authored fields rather than silently discarding them.
inline void validate_metadata(const ExportMetadata& metadata) {
    metadata.validate();if (!metadata.has_text()) return;
    if (metadata.editorial() || !metadata.text[ExportMetadata::Title].empty()||!metadata.text[ExportMetadata::Description].empty()||
        !metadata.text[ExportMetadata::Copyright].empty())
        throw std::invalid_argument("TGA supports Author, Software and Comment; use another format for Title, Description or Copyright");
    validate_line(metadata.text[ExportMetadata::Author],40U);validate_line(metadata.text[ExportMetadata::Software],40U);
    static_cast<void>(comment_lines(metadata.text[ExportMetadata::Comment]));
}

// Encode supported text fields into a zero-initialized, fixed-size TGA 2 extension.
[[nodiscard]] inline Extension make_extension(const ExportMetadata& metadata,bool alpha) {
    validate_metadata(metadata);Extension ext{};ext[0]=239U;ext[1]=1U;ext[469]=' ';ext[494]=alpha?3U:0U;
    if (!metadata.has_text()) return ext;
    // Copy only validated bytes, leaving each mandatory NUL terminator intact.
    const auto put=[&ext](std::size_t offset,std::string_view value) {
        for (std::size_t i=0;i<value.size();++i) ext[offset+i]=static_cast<unsigned char>(value[i]);
    };
    put(2U,metadata.text[ExportMetadata::Author]);put(426U,metadata.text[ExportMetadata::Software]);
    const auto lines=comment_lines(metadata.text[ExportMetadata::Comment]);
    for (std::size_t i=0;i<lines.size();++i) put(43U+i*81U,lines[i]);
    return ext;
}

// Read one fixed ASCII string; require the mandatory terminator and reject unsupported bytes.
[[nodiscard]] inline std::string read_line(const unsigned char* bytes,std::size_t capacity) {
    if (bytes[capacity]!=0U) throw std::invalid_argument("Unterminated TGA metadata field");
    std::size_t length=0;while (length<capacity&&bytes[length]) ++length;
    std::string result(reinterpret_cast<const char*>(bytes),length);validate_line(result,capacity);
    if (result.find_first_not_of(' ')==std::string::npos) result.clear();
    return result;
}

// Decode the three managed fields; unused trailing comment lines are canonicalized away.
[[nodiscard]] inline ExportMetadata read_extension_text(const Extension& ext) {
    if (ext[0]!=239U||ext[1]!=1U) throw std::invalid_argument("Unsupported TGA extension size");
    ExportMetadata result;result.edit=true;
    result.text[ExportMetadata::Author]=read_line(ext.data()+2U,40U);
    result.text[ExportMetadata::Software]=read_line(ext.data()+426U,40U);
    std::array<std::string,4> lines{};std::size_t count=0;
    for (std::size_t i=0;i<lines.size();++i) {
        lines[i]=read_line(ext.data()+43U+i*81U,80U);if (!lines[i].empty()) count=i+1U;
    }
    auto& comment=result.text[ExportMetadata::Comment];
    for (std::size_t i=0;i<count;++i) {if (i) comment+='\n';comment+=lines[i];}
    result.validate();return result;
}

} // namespace cs::tga
