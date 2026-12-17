#pragma once

#include "jpeg_export_metadata.hpp"
#include <optional>

namespace cs {
// Decode only the canonical escapes produced by xmp_escape.
[[nodiscard]] inline std::string studio_xml_text(std::string_view input) {
    std::string value;
    while (!input.empty()) {
        if (value.size()>=ExportMetadata::field_limit) throw std::length_error("XMP field too long");
        if (input.starts_with("&amp;")) {value+='&';input.remove_prefix(5);}
        else if (input.starts_with("&lt;")) {value+='<';input.remove_prefix(4);}
        else if (input.starts_with("&gt;")) {value+='>';input.remove_prefix(4);}
        else if (input.starts_with("&#13;")) {value+='\r';input.remove_prefix(5);}
        else {value+=input.front();input.remove_prefix(1);}
    }
    return value;
}

// Require a complete canonical round trip. No general XML or external resources.
[[nodiscard]] inline ExportMetadata studio_xmp(std::string_view packet) {
    constexpr std::array<std::string_view,ExportMetadata::Count> tags{
        "dc:title","dc:creator","dc:description","dc:rights","xmp:CreatorTool","exif:UserComment",
        "photoshop:Headline","photoshop:Credit","photoshop:Source","photoshop:City","photoshop:State","photoshop:Country"};
    ExportMetadata result;result.edit=true;
    for (std::size_t i=0;i<tags.size();++i) {
        auto key="<"+std::string(tags[i])+">";
        if (i==ExportMetadata::Author) key+="<rdf:Seq><rdf:li>";
        else if (i<ExportMetadata::Headline && i!=ExportMetadata::Software) key+="<rdf:Alt><rdf:li xml:lang=\"x-default\">";
        const auto pos=packet.find(key);
        if (pos==packet.npos) continue;
        const auto rest=packet.substr(pos+key.size());
        result.text[i]=studio_xml_text(rest.substr(0,rest.find('<')));
    }
    result.validate();
    if (!result.has_text() || jpeg_xmp_packet(result)!=packet)
        throw std::invalid_argument("Expected an unmodified PictureStudio XMP packet");
    return result;
}

// Bound memory and reject oversized or partially read sidecars.
[[nodiscard]] inline ExportMetadata read_studio_xmp(std::istream& input) {
    constexpr std::size_t limit=512U*1024U;
    std::string bytes(limit+1U,'\0');
    input.read(bytes.data(),static_cast<std::streamsize>(bytes.size()));
    if (input.bad() || !input.eof()) throw std::runtime_error("Cannot read XMP or file exceeds 512 KiB");
    bytes.resize(static_cast<std::size_t>(input.gcount()));
    return studio_xmp(bytes);
}

// Only the first APP1 following leading APP0 segments can be our encoder's packet.
[[nodiscard]] inline std::optional<ExportMetadata> studio_jpeg_text(std::istream& input) {
    constexpr std::string_view prefix("http://ns.adobe.com/xap/1.0/\0",29U);
    if (input.get()!=255 || input.get()!=216) return {};
    for (unsigned n=0;n<64U;++n) {
        if (input.get()!=255) return {};
        const int marker=input.get();
        if (marker!=224 && marker!=225) return {};
        const int high=input.get(),low=input.get();
        if (high<0 || low<0) return {};
        const int length=high*256+low-2;
        if (length<0) return {};
        if (marker==224) {input.ignore(length);continue;}
        std::string segment(static_cast<std::size_t>(length),'\0');
        if (!input.read(segment.data(),length) || !segment.starts_with(prefix)) return {};
        try {return studio_xmp(std::string_view(segment).substr(prefix.size()));}
        catch (const std::invalid_argument&) {return {};}
        catch (const std::length_error&) {return {};}
    }
    return {};
}
} // namespace cs
