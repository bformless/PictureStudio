#pragma once

#include "utf8.hpp"
#include <array>
#include <algorithm>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace cs {
// Edited textual metadata; empty values remove the managed field when editing is enabled.
struct ExportMetadata {
    enum Field : std::size_t { Title, Author, Description, Copyright, Software, Comment, Headline, Credit, Source, City, State, Country, Count };
    static constexpr std::array<std::string_view,Count> names{
        "Title", "Author", "Description", "Copyright", "Software", "Comment",
        "Headline", "Credit", "Source", "City", "State", "Country"};
    static constexpr std::size_t field_limit=8192U;
    bool edit=false;
    std::array<std::string,Count> text{};

    // Compare both the export policy and the stored draft.
    bool operator==(const ExportMetadata&) const = default;
    // Validate text before any encoder is invoked; no NUL or disallowed C0 controls.
    void validate() const {

        for (const auto& value:text) {
            if (value.size()>field_limit || !valid_utf8(value))
                throw std::invalid_argument("Invalid or oversized UTF-8 export metadata");
            for (const unsigned char c:value) if ((c<32U && c!='\t' && c!='\r' && c!='\n') || c==127U)
                throw std::invalid_argument("Export metadata contains a forbidden control character");
        }
    }
    // Report whether this export requests actual text content.
    [[nodiscard]] bool has_text() const noexcept {
        return edit && std::any_of(text.begin(),text.end(),
            // Detect nonempty fields without allocating.
            [](const std::string& value){return !value.empty();});
    }
    // Older projects with basic fields keep their original envelope.
    [[nodiscard]] bool editorial() const noexcept {
        for (auto i=std::size_t(Headline);i<Count;++i) if (!text[i].empty()) return true;
        return false;
    }
    // Require ASCII for containers with an ASCII-only metadata representation.
    void require_ascii() const {
        validate();
        if (edit) for (const auto& value:text) for (const unsigned char c:value)
            if (c>127U) throw std::invalid_argument("This metadata encoder requires ASCII text; use PNG for UTF-8");
    }
    // Serialize the fields as explicitly labelled GIF comment text, not EXIF or XMP.
    [[nodiscard]] std::string ascii_comment() const {
        require_ascii();
        std::string result;
        if (edit) for (std::size_t i=0;i<text.size();++i) if (!text[i].empty()) {
            if (!result.empty()) result+='\n';
            result+=names[i];result+=": ";result+=text[i];
        }
        return result;
    }
};

// Encode an uncompressed PNG iTXt payload with an empty language and translated keyword.
[[nodiscard]] inline std::vector<unsigned char> png_itxt(std::string_view name,std::string_view value) {
    if (std::find(ExportMetadata::names.begin(),ExportMetadata::names.end(),name)==ExportMetadata::names.end() ||
        value.size()>ExportMetadata::field_limit || value.find('\0')!=std::string_view::npos || !valid_utf8(value))
        throw std::invalid_argument("Invalid managed PNG text field");
    std::vector<unsigned char> result;result.reserve(name.size()+5U+value.size());
    result.insert(result.end(),name.begin(),name.end());result.insert(result.end(),5U,0U);
    result.insert(result.end(),value.begin(),value.end());return result;
}

// Convert ISO-8859-1 PNG tEXt bytes to UTF-8 without a locale dependency.
[[nodiscard]] inline std::string latin1_utf8(std::string_view source) {
    std::string result;result.reserve(source.size()*2U);
    for (const unsigned char c:source) {
        if (c<128U) result.push_back(static_cast<char>(c));
        else {result.push_back(static_cast<char>(0xc0U|(c>>6U)));result.push_back(static_cast<char>(0x80U|(c&63U)));}
    }
    return result;
}
} // namespace cs
