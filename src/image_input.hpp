#pragma once

#include "tga_header.hpp"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <istream>
#include <stdexcept>
#include <string_view>

namespace cs {

// Select a dedicated parser only from its identifying bytes, not its suffix.
enum class ImageInputKind { SystemCodec, Png, Netpbm, Project, InkProject, Webp, Tiff, Jpeg, Qoi, Tga, Pat, Fits, Scientific, Numpy };

// Only these families use the installed system decoder in the editor.
[[nodiscard]] inline bool wic_container(ImageInputKind kind) noexcept {
    return kind==ImageInputKind::SystemCodec || kind==ImageInputKind::Webp ||
        kind==ImageInputKind::Tiff || kind==ImageInputKind::Jpeg;
}
// Recognize supported container families without declaring their contents valid.
[[nodiscard]] inline ImageInputKind identify_image_input(std::string_view bytes) noexcept {
    if (bytes.starts_with("\x89PNG\r\n\x1a\n")) return ImageInputKind::Png;
    if (bytes.starts_with("SIMPLE  = ")) return ImageInputKind::Fits;
    if (bytes.starts_with("\x93NUMPY")) return ImageInputKind::Numpy;
    if (bytes.starts_with("BPSMONO1") || (bytes.size()>=3U && bytes.starts_with("Pf") && std::string_view(" \t\r\n").find(bytes[2])!=std::string_view::npos)) return ImageInputKind::Scientific;
    if (bytes.starts_with("qoif")) return ImageInputKind::Qoi;
    if (bytes.starts_with("CERADOC") || bytes.starts_with("PF20DOC")) return ImageInputKind::Project;
    if (bytes.starts_with("CERAINK")) return ImageInputKind::InkProject;
    if (bytes.starts_with(std::string_view("II\x2a\0",4U)) ||
        bytes.starts_with(std::string_view("MM\0\x2a",4U))) return ImageInputKind::Tiff;
    if (bytes.starts_with("\xff\xd8\xff")) return ImageInputKind::Jpeg;
    if (bytes.size()>=12U && bytes.starts_with("RIFF") && bytes.substr(8U,4U)=="WEBP")
        return ImageInputKind::Webp;
    if (bytes.size()>=3U && bytes[0]=='P' && bytes[1]>='1' && bytes[1]<='7' &&
        std::string_view(" \t\r\n\v\f").find(bytes[2])!=std::string_view::npos)
        return ImageInputKind::Netpbm;
    // GPAT is at offset 20; require the v1 envelope to avoid accidental magic in another container.
    if (bytes.size()>=24U && bytes[0]=='\0' && bytes[1]=='\0' &&
        bytes.substr(4U,4U)==std::string_view("\0\0\0\1",4U) && bytes.substr(20U,4U)=="GPAT") return ImageInputKind::Pat;
    return ImageInputKind::SystemCodec;
}

// Recognize historical TGA suffixes only as a hint for signatureless legacy files.
[[nodiscard]] inline bool legacy_tga_suffix(const std::filesystem::path& path) {
    auto suffix=path.extension().wstring();
    for (auto& c:suffix) if (c>=L'A'&&c<=L'Z') c=static_cast<wchar_t>(c-L'A'+L'a');
    return suffix==L".tga"||suffix==L".icb"||suffix==L".vda"||suffix==L".vst";
}

// Restrict ambiguous gzip signatures to recognized FITS filename hints.
[[nodiscard]] inline bool fits_gzip_suffix(const std::filesystem::path& path) {
    auto name=path.filename().wstring();
    for(auto& c:name)if(c>=L'A'&&c<=L'Z')c=static_cast<wchar_t>(c-L'A'+L'a');
    return name.ends_with(L".fits.gz")||name.ends_with(L".fit.gz")||name.ends_with(L".fts.gz");
}
// A ZIP envelope is not uniquely NumPy; require the NPZ suffix as well.
[[nodiscard]] inline bool npz_suffix(const std::filesystem::path& path) {
    auto suffix=path.extension().wstring();
    for(auto& c:suffix)if(c>=L'A'&&c<=L'Z')c=static_cast<wchar_t>(c-L'A'+L'a');
    return suffix==L".npz";
}
// Only FITS and NumPy support selectable scalar planes in the native editor proxy.
[[nodiscard]] inline bool selectable_scientific_planes(ImageInputKind kind) noexcept {
    return kind==ImageInputKind::Fits||kind==ImageInputKind::Numpy;
}
// Probe a seekable stream and restore its position; prefer strong signatures over suffix hints.
[[nodiscard]] inline ImageInputKind probe_image_input(std::istream& input,bool tga_hint=false,bool fits_gzip_hint=false,bool npz_hint=false) {
    const auto start=input.tellg();
    if (start==std::istream::pos_type(-1)) throw std::runtime_error("Image input is not seekable");
    std::array<unsigned char,24> bytes{};
    input.read(reinterpret_cast<char*>(bytes.data()),static_cast<std::streamsize>(bytes.size()));
    const auto size=input.gcount();
    if (input.bad() || (input.fail() && !input.eof())) throw std::runtime_error("Cannot read image signature");
    input.clear();input.seekg(start);
    if (!input) throw std::runtime_error("Cannot rewind image input");
    if (size==0) throw std::invalid_argument("Image file is empty");
    const auto known=identify_image_input(std::string_view(reinterpret_cast<const char*>(bytes.data()),static_cast<std::size_t>(size)));
    if(fits_gzip_hint&&size>=3&&bytes[0]==31U&&bytes[1]==139U&&bytes[2]==8U)return ImageInputKind::Fits;
    if(npz_hint&&size>=4&&bytes[0]=='P'&&bytes[1]=='K'&&bytes[2]==3U&&bytes[3]==4U)return ImageInputKind::Numpy;
    if (known!=ImageInputKind::SystemCodec || size<18 || start!=std::istream::pos_type(0)) return known;
    // TGA 2.0 has an exact terminal signature, not an initial magic number.
    input.seekg(0,std::ios::end);const auto end=input.tellg();
    if (!input || end<std::istream::pos_type(0)) throw std::runtime_error("Cannot inspect image extent");
    bool footer=false;
    if (end>=std::istream::pos_type(26)) {
        std::array<char,18> tail{};input.seekg(-18,std::ios::end);
        input.read(tail.data(),static_cast<std::streamsize>(tail.size()));
        if (!input) throw std::runtime_error("Cannot read image footer");
        footer=std::string_view(tail.data(),tail.size())==tga::footer_signature;
    }
    input.seekg(start);if (!input) throw std::runtime_error("Cannot rewind image input");
    std::array<unsigned char,18> tga_bytes{};std::copy_n(bytes.begin(),tga_bytes.size(),tga_bytes.begin());
    if (footer||(tga_hint&&tga::valid_header(tga::parse_header(tga_bytes)))) return ImageInputKind::Tga;
    return known;
}

// Open a file only for a bounded signature probe; do not modify the source.
[[nodiscard]] inline ImageInputKind probe_image_file(const std::filesystem::path& path) {
    std::ifstream input(path,std::ios::binary);
    if (!input) throw std::runtime_error("Cannot open image input file");
    return probe_image_input(input,legacy_tga_suffix(path),fits_gzip_suffix(path),npz_suffix(path));
}

} // namespace cs
