#pragma once

#include "color_mixer.hpp"
#include "document.hpp"
#include "vbr_brush.hpp"
#include "gih_dynamics.hpp"
#include "pressure_response.hpp"
#include <charconv>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <string_view>

namespace cs {
inline constexpr std::size_t studio_palette_slots=8,studio_stroke_slots=12,studio_v1_bytes=32768;
// Every slot can hold a maximum-size ARGB tip encoded as eight ASCII hex digits per pixel.
inline constexpr std::size_t studio_legacy_bytes=studio_v1_bytes+studio_stroke_slots*(static_cast<std::size_t>(texture_side_limit)*texture_side_limit*8U+1152U);
// Allow one maximum-size GIH pipe or multiple smaller pipes in the library.
inline constexpr std::size_t studio_pipe_hex_budget=72U*1024U*1024U;
inline constexpr std::size_t studio_preset_bytes=studio_legacy_bytes+studio_pipe_hex_budget;
// One named, editable set of sixteen unassociated ARGB colors.
struct NamedPalette {std::string name;MixerPalette colors{};};
// A reusable brush configuration with an optional immutable bitmap tip; stroke color and repeating textures remain independent.
struct BrushPreset {
    std::string name;
    int width=1;
    StrokePattern pattern=StrokePattern::Solid;
    StrokePlacement placement=StrokePlacement::Center;
    double aspect=1,angle=0;
    std::vector<WidthStop> profile;
    std::optional<BitmapBrush> bitmap=std::nullopt;
    // Retain the editable source definition; the native bitmap is an independent snapshot.
    std::optional<VbrBrush> generated=std::nullopt;
    // Dynamic raster pipe and native spacing are independent of external cell spacing.
    std::shared_ptr<const RasterPipe> pipe={};
    double pipe_spacing=.5;
    std::uint32_t pipe_seed=0; // Initial deterministic sequence for a stored pipe.
};
// One bounded, versioned per-user preference record; never part of document history.
struct StudioPresets {
    std::array<NamedPalette,studio_palette_slots> palettes;
    std::array<BrushPreset,studio_stroke_slots> strokes;
    std::size_t active_palette=0;
    PressureResponse pen_response; // Per-user pen appearance curves, independent of tip selection.
    bool pen_rotation=false; // Opt-in reported twist for raster and vector bitmap tips.
};
// Validate printable ASCII names without allowing record delimiters.
inline void validate_preset_name(std::string_view name) {
    if (name.empty() || name.size()>32U || name.front()==' ' || name.back()==' ')
        throw std::invalid_argument("Preset names require 1..32 printable ASCII characters without outer spaces");
    for (const char ch:name) if (static_cast<unsigned char>(ch)<32U || static_cast<unsigned char>(ch)>126U) throw std::invalid_argument("Preset names require printable ASCII");
}
// Calculate a conservative encoded pipe size before allocating a serialized record.
[[nodiscard]] inline std::size_t preset_pipe_hex_size(const GihBrush& pipe) {
    validate_gih_field(pipe.name);validate_gih_field(pipe.parameters);
    if (pipe.cells.empty() || pipe.cells.size()>gih_cell_limit || pipe.parameters.size()+4U>gih_line_limit)
        throw std::invalid_argument("Invalid stored GIH header");
    std::size_t bytes=pipe.name.size()+pipe.parameters.size()+8U;
    for (const auto& cell:pipe.cells) {
        if (!cell.image) throw std::invalid_argument("Missing stored GIH cell");
        gbr_detail::validate_name(cell.name);
        bytes+=gbr_detail::header_size+cell.name.size()+1U+cell.image->pixels().size()*(cell.mask?1U:4U);
    }
    return bytes*2U+64U;
}
// Check the reusable brush parameters independently of a target object's topology.
inline void validate_brush_preset(const BrushPreset& p) {
    validate_preset_name(p.name);
    if (p.width<1 || p.width>256 || p.pattern>StrokePattern::Dot || p.placement>StrokePlacement::Outside ||
        !std::isfinite(p.aspect) || p.aspect<0.1 || p.aspect>1 || !std::isfinite(p.angle) || std::abs(p.angle)>360)
        throw std::invalid_argument("Invalid brush preset");
    validate_width_profile(p.profile,false);
    if (p.bitmap && (p.bitmap->device || p.bitmap->pipe || !p.bitmap->image || !std::isfinite(p.bitmap->spacing) || p.bitmap->spacing<0.1 || p.bitmap->spacing>4.0))
        throw std::invalid_argument("Invalid brush preset bitmap tip");
    if (!p.pipe && p.pipe_seed) throw std::invalid_argument("Pipe seed requires a dynamic pipe");
    if (p.pipe) {
        if (p.bitmap || p.generated || p.pattern!=StrokePattern::Solid || p.placement!=StrokePlacement::Center ||
            !p.profile.empty() || p.aspect!=1.0 || p.angle!=0.0 || !std::isfinite(p.pipe_spacing) || p.pipe_spacing<.1 || p.pipe_spacing>4.0)
            throw std::invalid_argument("Dynamic pipe preset requires a centered solid raster brush");
        static_cast<void>(preset_pipe_hex_size(p.pipe->pipe));
    }
    if (p.generated) {
        if (!p.bitmap) throw std::invalid_argument("Generated brush requires a native tip snapshot");
        vbr_detail::validate(*p.generated);
    }
}
// Validate every slot before persistence or replacement.
inline void validate_studio_presets(const StudioPresets& p) {
    p.pen_response.validate();
    if (p.active_palette>=p.palettes.size()) throw std::invalid_argument("Invalid active palette slot");
    for (const auto& slot:p.palettes) validate_preset_name(slot.name);
    std::size_t pipe_bytes=0;
    for (const auto& slot:p.strokes) {
        validate_brush_preset(slot);
        if (slot.pipe) {
            const auto bytes=preset_pipe_hex_size(slot.pipe->pipe);
            if (bytes>studio_pipe_hex_budget-pipe_bytes) throw std::length_error("Studio pipe storage budget exceeded");
            pipe_bytes+=bytes;
        }
    }
}
// Populate editable built-in brush slots and independent copies of the default colors.
[[nodiscard]] inline StudioPresets default_studio_presets(const MixerPalette& colors) {
    using P=StrokePattern;using S=StrokePlacement;
    StudioPresets result;
    for (std::size_t i=0;i<result.palettes.size();++i) result.palettes[i]={"Palette "+std::to_string(i+1U),colors};
    result.strokes={{{"Fine round",1,P::Solid,S::Center,1,0,{}},
        {"Round pen",3,P::Solid,S::Center,1,0,{}}, {"Broad round",16,P::Solid,S::Center,1,0,{}},
        {"Dash",4,P::Dash,S::Center,1,0,{}}, {"Dot",3,P::Dot,S::Center,1,0,{}},
        {"Calligraphy 30",10,P::Solid,S::Center,0.25,30,{}},
        {"Calligraphy -45",18,P::Solid,S::Center,0.15,-45,{}},
        {"Taper",12,P::Solid,S::Center,1,0,{{0,0.2},{32768,1},{65535,0.2}}},
        {"Dashed nib",8,P::Dash,S::Center,0.45,45,{}},
        {"Inner edge",4,P::Solid,S::Inside,1,0,{}},
        {"Outer edge",5,P::Solid,S::Outside,1,0,{}},
        {"Custom",6,P::Solid,S::Center,1,0,{}}}};
    validate_studio_presets(result);return result;
}
// Encode the immutable numeric ARGB samples without relying on host byte order.
[[nodiscard]] inline std::string preset_argb_hex(const VectorTexture& image) {
    constexpr std::string_view digits="0123456789ABCDEF";
    std::string text(image.pixels().size()*8U,'0');std::size_t i=0;
    for (const Pixel p:image.pixels()) for (unsigned shift=32U;shift!=0U;) {
        shift-=4U;text[i++]=digits[(p>>shift)&15U];
    }
    return text;
}
// Decode exactly the declared bounded pixel count; no partial or trailing pixels are accepted.
[[nodiscard]] inline VectorTexturePtr parse_preset_argb(unsigned w,unsigned h,std::string_view text) {
    if (!w || !h || w>texture_side_limit || h>texture_side_limit) throw std::invalid_argument("Invalid bitmap preset dimensions");
    const auto count=static_cast<std::size_t>(w)*h;
    if (text.size()!=count*8U) throw std::invalid_argument("Invalid bitmap preset payload length");
    std::vector<Pixel> pixels;pixels.reserve(count);Pixel pixel=0;
    for (std::size_t i=0;i<text.size();++i) {
        const char ch=text[i];unsigned v=0;
        if (ch>='0' && ch<='9') v=static_cast<unsigned>(ch-'0');
        else if (ch>='A' && ch<='F') v=static_cast<unsigned>(ch-'A')+10U;
        else if (ch>='a' && ch<='f') v=static_cast<unsigned>(ch-'a')+10U;
        else throw std::invalid_argument("Invalid bitmap preset hex digit");
        pixel=(pixel<<4U)|v;
        if ((i+1U)%8U==0U) {pixels.push_back(pixel);pixel=0;}
    }
    return std::make_shared<const VectorTexture>(w,h,std::move(pixels));
}
// Encode a canonical GIH stream using ASCII hex; no host object bytes enter the file.
[[nodiscard]] inline std::string preset_pipe_hex(const RasterPipe& pipe) {
    if (preset_pipe_hex_size(pipe.pipe)>studio_pipe_hex_budget) throw std::length_error("GIH preset exceeds budget");
    std::ostringstream binary(std::ios::out|std::ios::binary);write_gih_brush(binary,pipe.pipe);
    const auto data=std::move(binary).str();constexpr std::string_view digits="0123456789ABCDEF";
    std::string hex(data.size()*2U,'0');std::size_t i=0;
    for (const unsigned char c:data) {hex[i++]=digits[c>>4U];hex[i++]=digits[c&15U];}
    return hex;
}
// Decode one bounded canonical GIH payload before replacing a library slot.
[[nodiscard]] inline std::shared_ptr<const RasterPipe> parse_preset_pipe(std::string_view hex) {
    if (hex.empty() || hex.size()%2U || hex.size()>studio_pipe_hex_budget) throw std::invalid_argument("Invalid GIH preset hex length");
    // Decode one ASCII hex nibble without locale-dependent character classification.
    const auto nibble=[](char c)->unsigned {
        if (c>='0' && c<='9') return static_cast<unsigned>(c-'0');
        if (c>='A' && c<='F') return static_cast<unsigned>(c-'A')+10U;
        if (c>='a' && c<='f') return static_cast<unsigned>(c-'a')+10U;
        throw std::invalid_argument("Invalid GIH preset hex digit");
    };
    std::string data(hex.size()/2U,'\0');
    for (std::size_t i=0;i<data.size();++i) data[i]=static_cast<char>((nibble(hex[2U*i])<<4U)|nibble(hex[2U*i+1U]));
    std::istringstream input(std::move(data),std::ios::in|std::ios::binary);
    return std::make_shared<const RasterPipe>(read_gih_brush(input));
}
// Store a versioned, locale-independent text record with round-trippable floating values.
[[nodiscard]] inline std::string studio_presets_text(const StudioPresets& p) {
    validate_studio_presets(p);std::ostringstream out;out.imbue(std::locale::classic());
    // Keep the original format byte-identical for a purely numeric library.
    const bool seeded=p.pen_rotation || std::any_of(p.strokes.begin(),p.strokes.end(),
        // A nonzero seed requires the explicit V6 grammar.
        [](const BrushPreset& slot){return slot.pipe_seed!=0U;});
    const bool response=seeded || p.pen_response!=PressureResponse{};
    const bool pipes=response || std::any_of(p.strokes.begin(),p.strokes.end(),
        // V4 adds dynamic pipe data and native spacing.
        [](const BrushPreset& slot){return static_cast<bool>(slot.pipe);});
    const bool bitmap=pipes || std::any_of(p.strokes.begin(),p.strokes.end(),
        // Select V2 only when at least one slot carries bitmap data.
        [](const BrushPreset& slot){return slot.bitmap.has_value();});
    // Emit V3 only when an editable generator definition is present.
    const bool generated=pipes || std::any_of(p.strokes.begin(),p.strokes.end(),
        // A generator requires an associated native tip snapshot.
        [](const BrushPreset& slot){return slot.generated.has_value();});
    out<<std::setprecision(std::numeric_limits<double>::max_digits10)<<(p.pen_rotation?"CSSTUDIO7\n":seeded?"CSSTUDIO6\n":response?"CSSTUDIO5\n":pipes?"CSSTUDIO4\n":generated?"CSSTUDIO3\n":bitmap?"CSSTUDIO2\n":"CSSTUDIO1\n")<<p.active_palette<<'\n';
    if (response) {
        const auto d=p.pen_response.diameter,o=p.pen_response.opacity;
        out<<d.minimum<<' '<<d.midpoint<<' '<<d.maximum<<' '<<o.minimum<<' '<<o.midpoint<<' '<<o.maximum;
        if (p.pen_rotation) out<<" 1";
        out<<'\n';
    }
    for (const auto& slot:p.palettes) out<<slot.name<<'\n'<<mixer_palette_text(slot.colors);
    for (const auto& slot:p.strokes) {
        out<<slot.name<<'\n'<<slot.width<<' '<<static_cast<unsigned>(slot.pattern)<<' '<<static_cast<unsigned>(slot.placement)
            <<' '<<slot.aspect<<' '<<slot.angle<<' '<<slot.profile.size();
        for (const auto& stop:slot.profile) out<<' '<<stop.position<<' '<<stop.factor;
        out<<'\n';
        if (bitmap) {
            if (!slot.bitmap) out<<"0\n";
            else {
                const auto& tip=*slot.bitmap;
                out<<"1 "<<tip.image->width()<<' '<<tip.image->height()<<' '<<tip.spacing<<' '<<static_cast<unsigned>(tip.tint)<<'\n'
                    <<preset_argb_hex(*tip.image)<<'\n';
            }
        }
        if (generated) {
            out<<(slot.generated?"1\n":"0\n");
            if (slot.generated) write_vbr_brush(out,*slot.generated);
        }
        if (pipes) {
            if (!slot.pipe) out<<"0\n";
            else {
                out<<"1 "<<slot.pipe_spacing;
                if (seeded) out<<' '<<slot.pipe_seed;
                out<<'\n'<<preset_pipe_hex(*slot.pipe)<<'\n';
            }
        }
    }
    if (!out) throw std::runtime_error("Cannot encode studio preferences");
    auto result=std::move(out).str();
    if (result.size()>(pipes?studio_preset_bytes:bitmap?studio_legacy_bytes:studio_v1_bytes)) throw std::length_error("Studio preference record exceeds budget");
    return result;
}
// Parse a complete preference record before changing any live state.
[[nodiscard]] inline StudioPresets parse_studio_presets(std::string_view text) {
    if (text.empty() || text.size()>studio_preset_bytes) throw std::length_error("Invalid studio preference size");
    std::istringstream input{std::string(text)};input.imbue(std::locale::classic());
    // Require one complete line, avoiding cross-field extraction on malformed records.
    const auto line=[&input]() {std::string value;if (!std::getline(input,value)) throw std::invalid_argument("Truncated studio preferences");return value;};
    const auto version=line();const bool rotation=version=="CSSTUDIO7";const bool seeded=rotation || version=="CSSTUDIO6";const bool response=seeded || version=="CSSTUDIO5";const bool pipes=response || version=="CSSTUDIO4";
    const bool generated=pipes || version=="CSSTUDIO3";const bool bitmap=version=="CSSTUDIO2" || generated;
    if (!pipes && text.size()>studio_legacy_bytes) throw std::length_error("Legacy studio preference record exceeds budget");
    if (!bitmap && version!="CSSTUDIO1") throw std::invalid_argument("Unsupported studio preference version");
    if (bitmap && text.back()!='\n') throw std::invalid_argument("Truncated studio bitmap record");
    if (!bitmap && text.size()>studio_v1_bytes) throw std::length_error("Studio V1 preference record exceeds budget");
    StudioPresets result;
    {
        std::istringstream fields(line());fields.imbue(std::locale::classic());int active=-1;
        if (!(fields>>active) || active<0 || active>=static_cast<int>(studio_palette_slots)) throw std::invalid_argument("Invalid palette slot");
        fields>>std::ws;if (!fields.eof()) throw std::invalid_argument("Extra palette slot data");
        result.active_palette=static_cast<std::size_t>(active);
    }
    if (response) {
        std::istringstream fields(line());fields.imbue(std::locale::classic());
        auto& d=result.pen_response.diameter;auto& o=result.pen_response.opacity;
        if (!(fields>>d.minimum>>d.midpoint>>d.maximum>>o.minimum>>o.midpoint>>o.maximum))
            throw std::invalid_argument("Invalid pen response fields");
        if (rotation) {
            int enabled=-1;
            if (!(fields>>enabled) || (enabled!=0 && enabled!=1)) throw std::invalid_argument("Invalid pen rotation preference");
            result.pen_rotation=enabled!=0;
        }
        fields>>std::ws;if (!fields.eof()) throw std::invalid_argument("Extra pen response fields");
        result.pen_response.validate();
    }
    for (auto& slot:result.palettes) {
        slot.name=line();std::string colors;
        for (unsigned i=0;i<4U;++i) {colors+=line();colors+='\n';}
        slot.colors=parse_mixer_palette(colors);
    }
    std::size_t pipe_hex_bytes=0;
    for (auto& slot:result.strokes) {
        slot.name=line();std::istringstream fields(line());fields.imbue(std::locale::classic());int pattern=-1,placement=-1,count=-1;
        if (!(fields>>slot.width>>pattern>>placement>>slot.aspect>>slot.angle>>count) || pattern<0 || pattern>2 || placement<0 || placement>2 ||
            count<0 || count>static_cast<int>(width_stop_limit)) throw std::invalid_argument("Invalid stroke preference fields");
        slot.pattern=static_cast<StrokePattern>(pattern);slot.placement=static_cast<StrokePlacement>(placement);
        slot.profile.reserve(static_cast<std::size_t>(count));
        for (int i=0;i<count;++i) {
            int position=-1;double factor=0;
            if (!(fields>>position>>factor) || position<0 || position>65535) throw std::invalid_argument("Invalid stroke preference knot");
            slot.profile.push_back({static_cast<std::uint16_t>(position),factor});
        }
        fields>>std::ws;if (!fields.eof()) throw std::invalid_argument("Extra stroke preference data");
        if (bitmap) {
            std::istringstream tip_fields(line());tip_fields.imbue(std::locale::classic());int present=-1;
            if (!(tip_fields>>present) || (present!=0 && present!=1)) throw std::invalid_argument("Invalid bitmap preset flag");
            if (present) {
                int width=0,height=0,tint=-1;double spacing=0;
                if (!(tip_fields>>width>>height>>spacing>>tint) || width<1 || height<1 ||
                    width>static_cast<int>(texture_side_limit) || height>static_cast<int>(texture_side_limit) ||
                    !std::isfinite(spacing) || spacing<0.1 || spacing>4.0 || (tint!=0 && tint!=1))
                    throw std::invalid_argument("Invalid bitmap preset fields");
                slot.bitmap=BitmapBrush{parse_preset_argb(static_cast<unsigned>(width),static_cast<unsigned>(height),line()),spacing,tint!=0};
            }
            tip_fields>>std::ws;if (!tip_fields.eof()) throw std::invalid_argument("Extra bitmap preset fields");
        }
        if (generated) {
            const auto flag=line();
            if (flag=="1") slot.generated=read_vbr_record(input);
            else if (flag!="0") throw std::invalid_argument("Invalid generator preset flag");
        }
        if (pipes) {
            std::istringstream fields_pipe(line());fields_pipe.imbue(std::locale::classic());int present=-1;
            if (!(fields_pipe>>present) || (present!=0 && present!=1)) throw std::invalid_argument("Invalid GIH preset flag");
            if (present && (!(fields_pipe>>slot.pipe_spacing) || !std::isfinite(slot.pipe_spacing) || slot.pipe_spacing<.1 || slot.pipe_spacing>4.0))
                throw std::invalid_argument("Invalid GIH preset spacing");
            if (present && seeded) {
                std::string token;
                if (!(fields_pipe>>token)) throw std::invalid_argument("Missing GIH preset seed");
                const auto parsed=std::from_chars(token.data(),token.data()+token.size(),slot.pipe_seed);
                if (parsed.ec!=std::errc{} || parsed.ptr!=token.data()+token.size()) throw std::invalid_argument("Invalid GIH preset seed");
            }
            fields_pipe>>std::ws;if (!fields_pipe.eof()) throw std::invalid_argument("Extra GIH preset fields");
            if (present) {
                const auto hex=line();
                if (hex.size()>studio_pipe_hex_budget-pipe_hex_bytes) throw std::length_error("Studio pipe storage budget exceeded");
                pipe_hex_bytes+=hex.size();slot.pipe=parse_preset_pipe(hex);
            }
        }
    }
    if (input.peek()!=std::char_traits<char>::eof()) throw std::invalid_argument("Extra studio preference data");
    validate_studio_presets(result);return result;
}
// Read at most the versioned interchange budget from any binary input stream.
[[nodiscard]] inline StudioPresets read_studio_record(std::istream& input) {
    std::string record;std::array<char,4096> block{};
    while (input.read(block.data(),static_cast<std::streamsize>(block.size())) || input.gcount()>0) {
        const auto n=static_cast<std::size_t>(input.gcount());
        if (n>studio_preset_bytes-record.size()) throw std::length_error("Studio preference record exceeds budget");
        record.append(block.data(),n);
    }
    if (input.bad() || !input.eof()) throw std::runtime_error("Cannot read studio preference record");
    return parse_studio_presets(record);
}
// Write the complete validated portable record and diagnose failed stream writes.
inline void write_studio_record(std::ostream& output,const StudioPresets& preferences) {
    const auto data=studio_presets_text(preferences);
    output.write(data.data(),static_cast<std::streamsize>(data.size()));
    if (!output) throw std::runtime_error("Cannot write studio preference record");
}
// Capture an existing stroke and immutable tip without color, repeating texture or geometry.
[[nodiscard]] inline BrushPreset capture_brush_preset(const Graphic& g,std::string name,bool reusable_tip_only=false) {
    validate_graphic(g);
    if (g.children || g.kind==GraphicKind::Text) throw std::invalid_argument("Select one vector stroke");
    if (g.bitmap_brush && g.bitmap_brush->device && !reusable_tip_only)
        throw std::invalid_argument("Captured device strokes require explicit reusable-tip conversion or a path style");
    BrushPreset result{std::move(name),g.stroke_width,g.stroke_pattern,g.stroke_placement,g.nib_aspect,g.nib_angle,g.width_profile,g.bitmap_brush};
    // Explicit reusable-tip conversion discards only per-gesture width and sensor records.
    if(reusable_tip_only){
        result.profile.clear();
        if(result.bitmap)result.bitmap->device.reset();
    }
    if (g.bitmap_brush && g.bitmap_brush->pipe) {
        result.pipe_seed=g.bitmap_brush->pipe->seed();
        result.pipe=g.bitmap_brush->pipe->source();result.pipe_spacing=g.bitmap_brush->spacing;result.bitmap.reset();
    }
    validate_brush_preset(result);return result;
}
} // namespace cs
