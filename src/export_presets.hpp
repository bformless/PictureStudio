#pragma once

#include "wic_codec.hpp"
#include "utf8.hpp"
#include "tga_metadata.hpp"
#include "pat_header.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <istream>
#include <ostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace cs {

// Store reusable UI settings, never document paths, pixels or authored metadata.
struct ExportPreset {
    enum Flag : unsigned { Transparency=1U, Interlace=2U, Alpha=4U, PnmAscii=8U,
        Optimize=16U, Preserve=32U, TgaRaw=64U };
    std::string name;
    std::string extension=".png";
    // These are stable V1 choice identifiers, not native control IDs.
    unsigned png_color=0,quality_half=180,subsampling=0,png_level=6,png_filter=0;
    unsigned palette_mode=0,count=256,threshold=128,tiff=0,dither=0;
    unsigned flags=Transparency|Alpha;
    Pixel matte=0xffffffffU;
    std::vector<Pixel> custom,source_keys,palette_keys;

    // Compare every persisted value, including exact palette order.
    bool operator==(const ExportPreset&) const = default;
};
using ExportPresetBank=std::vector<ExportPreset>;
inline constexpr std::size_t export_preset_limit=32U;
inline constexpr std::size_t export_preset_name_limit=128U;
inline constexpr std::string_view export_preset_magic="CSEXPR1\n";

// Reject paths, reserved project extensions, and noncanonical suffixes.
[[nodiscard]] inline bool valid_export_preset_extension(std::string_view ext) noexcept {
    if (ext.size()<2U||ext.size()>17U||ext.front()!='.'||ext==".cera"||ext==".ceraink"||ext==".pf20") return false;
    for (char c:ext.substr(1U)) if (!((c>='a'&&c<='z')||(c>='0'&&c<='9'))) return false;
    return true;
}

// Validate a bounded, nonempty UTF-8 menu label without ASCII controls.
[[nodiscard]] inline bool valid_export_preset_name(std::string_view name) noexcept {
    if (name.empty()||name.size()>export_preset_name_limit||!valid_utf8(name)||name.front()==' '||name.back()==' ') return false;
    for (unsigned char c:name) if (c<32U||c==127U) return false;
    return true;
}

// Require canonical opaque RGB entries, with no duplicates or excess colors.
inline void validate_export_preset_colors(const std::vector<Pixel>& colors) {
    if (colors.size()>256U) throw std::invalid_argument("Too many preset colors");
    for (std::size_t i=0;i<colors.size();++i) {
        const auto end=colors.begin()+static_cast<std::ptrdiff_t>(i);
        if ((colors[i]>>24U)!=255U||std::find(colors.begin(),end,colors[i])!=end)
            throw std::invalid_argument("Preset colors must be opaque and distinct");
    }
}

// Determine whether the profile applies an indexed palette.
[[nodiscard]] inline bool export_preset_indexed(const ExportPreset& p) noexcept {
    return p.extension==".gif"||(p.extension==".png"&&p.png_color==3U);
}

// Materialize a fixed indexed palette's settings, retaining color identity and order.
[[nodiscard]] inline IndexedOptions export_preset_indexed_options(const ExportPreset& p) {
    IndexedOptions options;options.maximum_colors=p.count;options.transparency=(p.flags&ExportPreset::Transparency)!=0U;
    options.alpha_threshold=p.threshold;options.custom_colors=p.custom;options.transparent_colors=p.palette_keys;
    options.matte=p.matte;options.ordered_dither=p.dither;options.interlaced=(p.flags&ExportPreset::Interlace)!=0U;
    return options;
}

// Validate every scalar, palette invariant and supported source-key combination.
inline void validate_export_preset(const ExportPreset& p) {
    if (!valid_export_preset_name(p.name)||!valid_export_preset_extension(p.extension)||
        p.png_color>3U||p.quality_half<2U||p.quality_half>200U||p.subsampling>4U||p.png_level>9U||
        p.png_filter>5U||p.palette_mode>2U||p.count<2U||p.count>256U||p.threshold>255U||p.tiff>2U||
        p.dither>100U||(p.flags&~127U)!=0U||(p.matte>>24U)!=255U)
        throw std::invalid_argument("Invalid export preset settings");
    validate_export_preset_colors(p.custom);validate_export_preset_colors(p.source_keys);validate_export_preset_colors(p.palette_keys);
    const bool indexed=export_preset_indexed(p),transparency=(p.flags&ExportPreset::Transparency)!=0U;
    if ((!indexed||p.palette_mode!=2U)&&!p.custom.empty()) throw std::invalid_argument("Unexpected preset custom palette");
    if ((!indexed||!transparency||p.palette_mode==0U)&&!p.palette_keys.empty())
        throw std::invalid_argument("Preset palette keys require a fixed transparent palette");
    if (indexed&&p.palette_mode!=0U) {
        if (p.palette_mode==2U&&p.custom.empty()) throw std::invalid_argument("Empty preset custom palette");
        if (p.custom.size()>p.count-static_cast<unsigned>(transparency)) throw std::invalid_argument("Preset palette exceeds the opaque color capacity");
        if (!p.palette_keys.empty()) static_cast<void>(make_indexed_palette(export_preset_indexed_options(p)));
    }
    if ((p.flags&ExportPreset::Optimize)!=0U&&(p.extension!=".png"||indexed)) throw std::invalid_argument("Preset PNG optimization requires truecolor PNG");
    if ((p.flags&ExportPreset::Preserve)!=0U&&p.extension!=".png") throw std::invalid_argument("Preset PNG metadata preservation requires PNG output");
    if ((p.flags&ExportPreset::TgaRaw)!=0U&&p.extension!=".tga") throw std::invalid_argument("Preset TGA raw mode requires TGA output");
    if (!p.source_keys.empty()) {
        const auto& ext=p.extension;
        const bool opaque=ext==".jpg"||ext==".jpeg"||ext==".jpe"||ext==".jfif"||ext==".pbm"||ext==".pgm"||ext==".ppm"||ext==".pnm"||
            (ext==".png"&&p.png_color==2U)||(indexed&&!transparency);
        const bool always_alpha=ext==".png"||ext==".gif"||ext==".tif"||ext==".tiff"||ext==".ico"||ext==".pam";
        if (opaque||(!always_alpha&&(p.flags&ExportPreset::Alpha)==0U))
            throw std::invalid_argument("Preset RGB keys require alpha output");
    }
}

// Convert one validated fixed draft to the real encoder contract. Adaptive palettes
// must be resolved by the caller against the current image before this operation.
[[nodiscard]] inline ImageExportOptions export_options_from_preset(const ExportPreset& p,const ExportMetadata& metadata={},
    const std::wstring& metadata_source={}) {
    validate_export_preset(p);ImageExportOptions result;result.matte=p.matte;result.metadata=metadata;result.source_transparent_colors=p.source_keys;
    const auto& ext=p.extension;const bool png=ext==".png",gif=ext==".gif",indexed=export_preset_indexed(p);
    const bool jpeg=ext==".jpg"||ext==".jpeg"||ext==".jpe"||ext==".jfif",tiff=ext==".tif"||ext==".tiff";
    const bool bmp=ext==".bmp"||ext==".dib",pnm=ext==".pbm"||ext==".pgm"||ext==".ppm"||ext==".pnm"||ext==".pam";
    if (png) {
        constexpr std::array colors{PngOptions::Color::Automatic,PngOptions::Color::Rgba32,PngOptions::Color::Rgb24,PngOptions::Color::Indexed8};
        result.png.color=colors[p.png_color];result.png.compression_level=p.png_level;result.png.filter=static_cast<PngOptions::Filter>(p.png_filter);
        result.png_interlaced=(p.flags&ExportPreset::Interlace)!=0U;result.png_optimize=(p.flags&ExportPreset::Optimize)!=0U;
        if ((p.flags&ExportPreset::Preserve)!=0U) {
            if (metadata_source.empty()) throw std::invalid_argument("PNG metadata preservation requires the current source path");
            result.png.metadata=PngOptions::Metadata::PreserveSafe;result.png.metadata_source=metadata_source;
        }
    } else if (jpeg) {result.jpeg_quality=static_cast<double>(p.quality_half)/2.0;result.jpeg_subsampling=p.subsampling;}
    else if (tiff) {
        constexpr std::array modes{ImageExportOptions::TiffCompression::Lzw,ImageExportOptions::TiffCompression::Zip,ImageExportOptions::TiffCompression::None};
        result.tiff_compression=modes[p.tiff];
    } else if (bmp) result.bmp_transparency=(p.flags&ExportPreset::Alpha)!=0U;
    else if (pnm) {result.netpbm_ascii=ext!=".pam"&&(p.flags&ExportPreset::PnmAscii)!=0U;if (ext==".pbm") result.pbm_threshold=p.threshold;}
    else if (ext!=".ico"&&!gif) result.generic_alpha=(p.flags&ExportPreset::Alpha)!=0U;
    if (ext==".tga") result.tga_rle=(p.flags&ExportPreset::TgaRaw)==0U;
    if (indexed) {
        if (p.palette_mode==0U) throw std::invalid_argument("Resolve the adaptive palette before encoding");
        auto options=export_preset_indexed_options(p);
        if (gif) result.gif=std::move(options);
        else {
            result.png_palette_colors=options.maximum_colors;result.png.palette_transparency=options.transparency;result.gif.alpha_threshold=options.alpha_threshold;
            result.png.ordered_dither=options.ordered_dither;result.png.custom_palette=std::move(options.custom_colors);result.png.transparent_palette_colors=std::move(options.transparent_colors);
        }
    }
    metadata.validate();
    if (ext==".tga") tga::validate_metadata(metadata);
    if (ext==".pat") pat::validate_metadata(metadata);
    if (metadata.has_text()&&!png&&!gif&&!jpeg&&!tiff&&ext!=".tga"&&ext!=".pat") throw std::invalid_argument("This format has no implemented text metadata writer; disable edited metadata or change format");
    if (gif) metadata.require_ascii();

    return result;
}

// Validate the complete bounded bank and enforce exact, case-sensitive unique names.
inline void validate_export_preset_bank(const ExportPresetBank& bank) {
    if (bank.size()>export_preset_limit) throw std::invalid_argument("Too many export presets");
    for (std::size_t i=0;i<bank.size();++i) {
        validate_export_preset(bank[i]);
        for (std::size_t j=0;j<i;++j) if (bank[j].name==bank[i].name) throw std::invalid_argument("Duplicate export preset name");
    }
}

// Locate the exact name; the end index denotes absence.
[[nodiscard]] inline std::size_t export_preset_index(const ExportPresetBank& bank,std::string_view name) noexcept {
    for (std::size_t i=0;i<bank.size();++i) if (bank[i].name==name) return i;
    return bank.size();
}

// Insert or replace in a staged bank; replacement must be explicitly permitted.
inline void store_export_preset(ExportPresetBank& bank,ExportPreset preset,bool replace) {
    validate_export_preset(preset);
    const auto at=export_preset_index(bank,preset.name);
    if (at<bank.size()) {
        if (!replace) throw std::invalid_argument("Export preset already exists");
        bank[at]=std::move(preset);
    } else {
        if (bank.size()>=export_preset_limit) throw std::length_error("Export preset library is full");
        bank.push_back(std::move(preset));
    }
}

namespace export_preset_detail {
// Encode an unsigned value with an explicit little-endian wire representation.
inline void put(std::ostream& out,std::uint32_t n) {
    for (unsigned shift=0;shift<32U;shift+=8U) out.put(static_cast<char>((n>>shift)&255U));
    if (!out) throw std::runtime_error("Cannot write export preset");
}
// Reject truncated values before interpreting a length or scalar.
[[nodiscard]] inline std::uint32_t get(std::istream& in) {
    std::uint32_t n=0U;
    for (unsigned shift=0;shift<32U;shift+=8U) {
        const int c=in.get();if (c==std::char_traits<char>::eof()) throw std::runtime_error("Truncated export preset");
        n|=static_cast<std::uint32_t>(static_cast<unsigned char>(c))<<shift;
    }
    return n;
}
// Write a prevalidated length-prefixed UTF-8 or ASCII string.
inline void put_string(std::ostream& out,std::string_view value) {
    put(out,static_cast<std::uint32_t>(value.size()));out.write(value.data(),static_cast<std::streamsize>(value.size()));
    if (!out) throw std::runtime_error("Cannot write export preset text");
}
// Read at most the field's declared bound before allocating.
[[nodiscard]] inline std::string get_string(std::istream& in,std::size_t limit) {
    const auto n=get(in);if (n==0U||n>limit) throw std::invalid_argument("Invalid export preset text length");
    std::string value(n,'\0');if (!in.read(value.data(),static_cast<std::streamsize>(n))) throw std::runtime_error("Truncated export preset text");
    return value;
}
// Write an ordered sequence of validated ARGB values.
inline void put_colors(std::ostream& out,const std::vector<Pixel>& values) {
    put(out,static_cast<std::uint32_t>(values.size()));for (Pixel p:values) put(out,p);
}
// Reject oversized palette allocations before reading any entry.
[[nodiscard]] inline std::vector<Pixel> get_colors(std::istream& in) {
    const auto n=get(in);if (n>256U) throw std::invalid_argument("Oversized export preset palette");
    std::vector<Pixel> values(n);for (auto& p:values) p=get(in);return values;
}
} // namespace export_preset_detail

// Serialize a complete versioned bank; caller stages the file before publication.
inline void write_export_presets(std::ostream& out,const ExportPresetBank& bank) {
    validate_export_preset_bank(bank);using namespace export_preset_detail;
    out.write(export_preset_magic.data(),static_cast<std::streamsize>(export_preset_magic.size()));put(out,static_cast<std::uint32_t>(bank.size()));
    for (const auto& p:bank) {
        put_string(out,p.name);put_string(out,p.extension);
        for (const auto value:std::array<std::uint32_t,12>{p.png_color,p.quality_half,p.subsampling,p.png_level,p.png_filter,p.palette_mode,
            p.count,p.threshold,p.tiff,p.dither,p.flags,p.matte}) put(out,value);
        put_colors(out,p.custom);put_colors(out,p.source_keys);put_colors(out,p.palette_keys);
    }
}

// Read one entire bank without publishing partial or invalid input.
[[nodiscard]] inline ExportPresetBank read_export_presets(std::istream& in) {
    using namespace export_preset_detail;
    std::array<char,export_preset_magic.size()> magic{};
    if (!in.read(magic.data(),static_cast<std::streamsize>(magic.size()))||std::string_view(magic.data(),magic.size())!=export_preset_magic)
        throw std::invalid_argument("Unsupported export preset format");
    const auto count=get(in);if (count>export_preset_limit) throw std::invalid_argument("Oversized export preset library");
    ExportPresetBank bank;bank.reserve(count);
    for (std::uint32_t i=0;i<count;++i) {
        ExportPreset p;p.name=get_string(in,export_preset_name_limit);p.extension=get_string(in,17U);
        p.png_color=get(in);p.quality_half=get(in);p.subsampling=get(in);p.png_level=get(in);p.png_filter=get(in);p.palette_mode=get(in);
        p.count=get(in);p.threshold=get(in);p.tiff=get(in);p.dither=get(in);p.flags=get(in);p.matte=get(in);
        p.custom=get_colors(in);p.source_keys=get_colors(in);p.palette_keys=get_colors(in);
        bank.push_back(std::move(p));
    }
    if (in.peek()!=std::char_traits<char>::eof()||in.bad()||!in.eof()) throw std::invalid_argument("Trailing or unreadable export preset data");
    validate_export_preset_bank(bank);return bank;
}

} // namespace cs
