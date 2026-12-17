#pragma once

#include "raster.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <string_view>

namespace cs {
// Numeric models over the editor's existing encoded RGB channels; no ICC conversion.
enum class MixerModel { RGB, HSV, HSL, CMYK, Gray };
// Four model components (unused fields are zero) and independent straight alpha in percent.
struct MixerFields {std::array<double,4> channels{};double alpha=100;};
// Validate a finite closed interval before normalizing a numeric color field.
[[nodiscard]] inline double mixer_unit(double value,double maximum) {
    if (!std::isfinite(maximum) || maximum<=0 || !std::isfinite(value) || value<0 || value>maximum) throw std::invalid_argument("Color channel out of range");
    return value/maximum;
}
// Quantize one unit channel at the final byte boundary only.
[[nodiscard]] inline unsigned mixer_byte(double value) {
    if (!std::isfinite(value)) throw std::invalid_argument("Nonfinite color channel");
    return static_cast<unsigned>(std::lround(255.0*std::clamp(value,0.0,1.0)));
}
// Convert the hue sector and chroma to encoded RGB, applying the common offset last.
[[nodiscard]] inline std::array<double,3> mixer_hue(double hue,double chroma,double offset) {
    if (!std::isfinite(hue) || hue<0 || hue>360 || !std::isfinite(chroma) || !std::isfinite(offset))
        throw std::invalid_argument("Invalid hue/chroma input");
    const double h=hue==360.0?0.0:hue/60.0,x=chroma*(1-std::abs(std::fmod(h,2.0)-1));
    std::array<double,3> rgb{};
    switch (static_cast<unsigned>(h)) {
        case 0:rgb={chroma,x,0};break;case 1:rgb={x,chroma,0};break;
        case 2:rgb={0,chroma,x};break;case 3:rgb={0,x,chroma};break;
        case 4:rgb={x,0,chroma};break;default:rgb={chroma,0,x};break;
    }
    for (auto& channel:rgb) channel+=offset;
    return rgb;
}
// Convert checked numeric model channels to the project's straight-alpha ARGB pixel.
[[nodiscard]] inline Pixel mix_color(MixerModel model,const MixerFields& input) {
    const auto& c=input.channels;std::array<double,3> rgb{};
    const auto alpha=mixer_byte(mixer_unit(input.alpha,100));
    switch (model) {
        case MixerModel::RGB:rgb={mixer_unit(c[0],255),mixer_unit(c[1],255),mixer_unit(c[2],255)};break;
        case MixerModel::HSV:case MixerModel::HSL: {
            static_cast<void>(mixer_unit(c[0],360));const double s=mixer_unit(c[1],100),v=mixer_unit(c[2],100);
            const double chroma=model==MixerModel::HSV?v*s:(1-std::abs(2*v-1))*s;
            rgb=mixer_hue(c[0],chroma,model==MixerModel::HSV?v-chroma:v-chroma*0.5);break;
        }
        case MixerModel::CMYK: {
            const double k=1-mixer_unit(c[3],100);
            rgb={(1-mixer_unit(c[0],100))*k,(1-mixer_unit(c[1],100))*k,(1-mixer_unit(c[2],100))*k};break;
        }
        case MixerModel::Gray:rgb.fill(mixer_unit(c[0],100));break;
        default:throw std::invalid_argument("Unknown color model");
    }
    return rgba(mixer_byte(rgb[0]),mixer_byte(rgb[1]),mixer_byte(rgb[2]),alpha);
}
// Express an existing byte color in the selected numeric model for dialog defaults.
[[nodiscard]] inline MixerFields color_fields(MixerModel model,Pixel pixel) {
    const double r=static_cast<double>((pixel>>16U)&255U)/255.0,g=static_cast<double>((pixel>>8U)&255U)/255.0,b=static_cast<double>(pixel&255U)/255.0;
    const double hi=std::max({r,g,b}),lo=std::min({r,g,b}),d=hi-lo,l=(hi+lo)*0.5;
    MixerFields fields;fields.alpha=100.0*static_cast<double>(pixel>>24U)/255.0;
    switch (model) {
        case MixerModel::RGB:fields.channels={r*255,g*255,b*255,0};break;
        case MixerModel::HSV:case MixerModel::HSL: {
            double h=0;
            if (d!=0) {
                h=60*(hi==r?(g-b)/d:hi==g?2+(b-r)/d:4+(r-g)/d);
                if (h<0) h+=360;
            }
            const double s=d==0?0:model==MixerModel::HSV?d/hi:d/(1-std::abs(2*l-1));
            fields.channels={h,std::clamp(s,0.0,1.0)*100,(model==MixerModel::HSV?hi:l)*100,0};break;
        }
        case MixerModel::CMYK:
            if (hi!=0) fields.channels={(hi-r)/hi*100,(hi-g)/hi*100,(hi-b)/hi*100,(1-hi)*100};
            else fields.channels={0,0,0,100};
            break;
        // Encoded RGB weighted gray, not linear-light luminance or a color-managed transform.
        case MixerModel::Gray:fields.channels={std::clamp(100*(0.2126*r+0.7152*g+0.0722*b),0.0,100.0),0,0,0};break;
        default:throw std::invalid_argument("Unknown color model");
    }
    return fields;
}
// Read six RGB or eight ARGB hex digits, optionally prefixed by '#'.
[[nodiscard]] inline Pixel parse_mixer_hex(std::string_view text) {
    if (text.starts_with('#')) text.remove_prefix(1);
    if (text.size()!=6U && text.size()!=8U) throw std::invalid_argument("Use six RGB or eight ARGB hex digits");
    Pixel pixel=0;
    for (const char ch:text) {
        unsigned digit=0;
        if (ch>='0' && ch<='9') digit=static_cast<unsigned>(ch-'0');
        else if (ch>='A' && ch<='F') digit=static_cast<unsigned>(ch-'A'+10);
        else if (ch>='a' && ch<='f') digit=static_cast<unsigned>(ch-'a'+10);
        else throw std::invalid_argument("Invalid hexadecimal color");
        pixel=(pixel<<4U)|digit;
    }
    return text.size()==6U?pixel|0xff000000U:pixel;
}
// Format an unambiguous ASCII ARGB value for numeric entry and palette exchange.
[[nodiscard]] inline std::string mixer_hex(Pixel pixel) {
    constexpr std::string_view digits="0123456789ABCDEF";std::string text(9,'#');
    for (unsigned i=0;i<8U;++i) text[1U+i]=digits[(pixel>>(28U-i*4U))&15U];
    return text;
}
using MixerPalette=std::array<Pixel,16>;
// Parse a complete bounded palette before replacing any existing swatch.
[[nodiscard]] inline MixerPalette parse_mixer_palette(std::string_view text) {
    if (text.size()>1024U) throw std::length_error("Palette text exceeds 1024 bytes");
    constexpr std::string_view whitespace=" \t\r\n";MixerPalette result{};
    for (auto& value:result) {
        const auto start=text.find_first_not_of(whitespace);
        if (start==std::string_view::npos) throw std::invalid_argument("Enter exactly 16 swatch colors");
        text.remove_prefix(start);const auto end=text.find_first_of(whitespace);
        value=parse_mixer_hex(text.substr(0,end));
        text.remove_prefix(end==std::string_view::npos?text.size():end);
    }
    if (text.find_first_not_of(whitespace)!=std::string_view::npos) throw std::invalid_argument("Enter exactly 16 swatch colors");
    return result;
}
// Format the 4-by-4 editable palette as copyable text.
[[nodiscard]] inline std::string mixer_palette_text(const MixerPalette& palette) {
    std::string result;result.reserve(160);
    for (std::size_t i=0;i<palette.size();++i) {result+=mixer_hex(palette[i]);result+=i%4U==3U?'\n':' ';}
    return result;
}
} // namespace cs
