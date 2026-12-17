#pragma once

#include "export_metadata.hpp"
#include <array>
#include <istream>
#include <ostream>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <string_view>

namespace cs {
// Escape well-formed UTF-8 for XML 1.0 text nodes, rejecting noncharacters forbidden by XML.
[[nodiscard]] inline std::string xmp_escape(std::string_view value) {
    if (!valid_utf8(value)) throw std::invalid_argument("Invalid UTF-8 in XMP metadata");
    std::string result;result.reserve(value.size());
    for (std::size_t i=0;i<value.size();++i) {
        const auto c=static_cast<unsigned char>(value[i]);
        if ((c<32U && c!='\t' && c!='\n' && c!='\r') ||
            (c==0xefU && i+2U<value.size() && static_cast<unsigned char>(value[i+1U])==0xbfU && static_cast<unsigned char>(value[i+2U])>=0xbeU))
            throw std::invalid_argument("Character is forbidden in XML 1.0");
        switch (c) {
            case '&':result+="&amp;";break;case '<':result+="&lt;";break;case '>':result+="&gt;";break;
            case '\r':result+="&#13;";break;default:result.push_back(static_cast<char>(c));break;
        }
    }
    return result;
}

// Map edited fields to XMP Dublin Core, CreatorTool and EXIF UserComment properties.
[[nodiscard]] inline std::string jpeg_xmp_packet(const ExportMetadata& metadata) {
    metadata.validate();if (!metadata.has_text()) return {};
    std::string xml="<?xpacket begin=\"\xef\xbb\xbf\" id=\"W5M0MpCehiHzreSzNTczkc9d\"?><x:xmpmeta xmlns:x=\"adobe:ns:meta/\"><rdf:RDF xmlns:rdf=\"http://www.w3.org/1999/02/22-rdf-syntax-ns#\"><rdf:Description rdf:about=\"\" xmlns:dc=\"http://purl.org/dc/elements/1.1/\" xmlns:xmp=\"http://ns.adobe.com/xap/1.0/\" xmlns:exif=\"http://ns.adobe.com/exif/1.0/\">";
    if (metadata.editorial()) {
        xml.pop_back();
        xml+=R"( xmlns:photoshop="http://ns.adobe.com/photoshop/1.0/">)";
        for (std::size_t i=ExportMetadata::Headline;i<ExportMetadata::Count;++i) {
            if (metadata.text[i].empty()) continue;
            const auto tag="photoshop:"+std::string(ExportMetadata::names[i]);
            xml+="<"+tag+">"+xmp_escape(metadata.text[i])+"</"+tag+">";
        }
    }
    // Emit an XMP language alternative for a single user-supplied default language.
    const auto alt=[&](std::string_view name,ExportMetadata::Field field) {
        const auto& text=metadata.text[field];if (text.empty()) return;
        xml+='<';xml+=name;xml+="><rdf:Alt><rdf:li xml:lang=\"x-default\">";xml+=xmp_escape(text);xml+="</rdf:li></rdf:Alt></";xml+=name;xml+='>';
    };
    alt("dc:title",ExportMetadata::Title);alt("dc:description",ExportMetadata::Description);alt("dc:rights",ExportMetadata::Copyright);
    alt("exif:UserComment",ExportMetadata::Comment);
    if (!metadata.text[ExportMetadata::Author].empty()) xml+="<dc:creator><rdf:Seq><rdf:li>"+xmp_escape(metadata.text[ExportMetadata::Author])+"</rdf:li></rdf:Seq></dc:creator>";
    if (!metadata.text[ExportMetadata::Software].empty()) xml+="<xmp:CreatorTool>"+xmp_escape(metadata.text[ExportMetadata::Software])+"</xmp:CreatorTool>";
    xml+="</rdf:Description></rdf:RDF></x:xmpmeta><?xpacket end=\"w\"?>";
    return xml;
}

// Insert one standard XMP APP1 segment after any leading JFIF APP0 segments.
// This accepts a fresh encoder stream, not an arbitrary source metadata merge.
inline void insert_jpeg_xmp(std::istream& input,std::ostream& output,const ExportMetadata& metadata,std::stop_token stop={}) {
    const auto packet=jpeg_xmp_packet(metadata);
    constexpr std::string_view identifier("http://ns.adobe.com/xap/1.0/\0",29U);
    if (packet.empty() || packet.size()+identifier.size()+2U>65535U) throw std::invalid_argument("JPEG XMP is empty or exceeds one APP1 segment");
    if (stop.stop_requested()) throw std::runtime_error("JPEG metadata export cancelled");
    if (input.get()!=0xff || input.get()!=0xd8) throw std::invalid_argument("Invalid JPEG encoder output signature");
    output.put('\xff');output.put('\xd8');
    // Copy an entire leading APP0 segment, preserving JFIF's required location.
    for (unsigned count=0;;++count) {
        if (count>=64U) throw std::invalid_argument("Too many leading JPEG APP0 segments");
        if (input.get()!=0xff) throw std::invalid_argument("Invalid JPEG marker after SOI");
        int marker=input.get();unsigned fill=0;
        while (marker==0xff && fill<64U) {++fill;marker=input.get();}
        if (marker<0 || marker==0 || marker==0xff || marker==0xd9) throw std::invalid_argument("Invalid JPEG marker after SOI");
        if (marker!=0xe0) {
            const auto length=packet.size()+identifier.size()+2U;
            output.put('\xff');output.put('\xe1');output.put(static_cast<char>(length>>8U));output.put(static_cast<char>(length&255U));
            output.write(identifier.data(),static_cast<std::streamsize>(identifier.size()));output.write(packet.data(),static_cast<std::streamsize>(packet.size()));
            for (unsigned j=0;j<=fill;++j) {output.put('\xff');}
            output.put(static_cast<char>(marker));break;
        }
        const int hi=input.get(),lo=input.get();if (hi<0 || lo<0) throw std::invalid_argument("Truncated JPEG APP0 segment");
        const unsigned length=static_cast<unsigned>(hi)*256U+static_cast<unsigned>(lo);
        if (length<2U) throw std::invalid_argument("Invalid JPEG APP0 segment length");
        for (unsigned j=0;j<=fill;++j) {output.put('\xff');}
        output.put('\xe0');output.put(static_cast<char>(hi));output.put(static_cast<char>(lo));
        std::string data(length-2U,'\0');if (!input.read(data.data(),static_cast<std::streamsize>(data.size()))) throw std::invalid_argument("Truncated JPEG APP0 segment");
        output.write(data.data(),static_cast<std::streamsize>(data.size()));
    }
    std::array<char,65536> buffer{};
    while (input) {
        if (stop.stop_requested()) throw std::runtime_error("JPEG metadata export cancelled");
        input.read(buffer.data(),static_cast<std::streamsize>(buffer.size()));output.write(buffer.data(),input.gcount());
        if (!output) throw std::runtime_error("JPEG metadata output failed");
    }
    if (!input.eof() || input.bad() || !output) throw std::runtime_error("JPEG metadata transfer failed");
}
} // namespace cs
