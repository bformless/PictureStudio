#pragma once

#include "gbr_brush.hpp"
#include <charconv>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <numbers>
#include <string_view>

namespace cs {
// GIMP VBR 1.0/1.5 parameter record; import converts to a bounded opacity tip.
enum class VbrShape {Circle,Square,Diamond};
// Keep generator parameters separate from the sampled brush representation.
struct VbrBrush {
    std::string name;
    VbrShape shape=VbrShape::Circle;
    double spacing=25,radius=10,hardness=.5,aspect=1,angle=0;
    unsigned spikes=2;
    // Compare the generator definition independently of rasterized samples.
    bool operator==(const VbrBrush&) const=default;
};
namespace vbr_detail {
// Read one bounded text record, accepting LF and CRLF but not embedded NUL.
[[nodiscard]] inline std::string line(std::istream& in) {
    std::string result;
    for (;;) {
        const auto c=in.get();
        if (c==std::char_traits<char>::eof()) {
            if (in.bad() || result.empty()) throw std::invalid_argument("Truncated VBR brush");
            break;
        }
        if (c=='\n') break;
        if (c==0 || result.size()>=512U) throw std::invalid_argument("Invalid or oversized VBR record");
        result.push_back(static_cast<char>(c));
    }
    if (!result.empty() && result.back()=='\r') result.pop_back();
    return result;
}
// Numeric fields use a locale-independent decimal point and consume the whole record.
template<class T> [[nodiscard]] inline T number(std::string_view text) {
    const auto first=text.find_first_not_of(" \t"),last=text.find_last_not_of(" \t");
    if (first==std::string_view::npos) throw std::invalid_argument("Empty VBR number");
    text=text.substr(first,last-first+1U);T value{};
    if (text.starts_with('+')) {
        text.remove_prefix(1);
        if (text.empty() || text.starts_with('-') || text.starts_with('+'))
            throw std::invalid_argument("Invalid VBR sign");
    }
    const auto parsed=std::from_chars(text.data(),text.data()+text.size(),value);
    if (parsed.ec!=std::errc{} || parsed.ptr!=text.data()+text.size()) throw std::invalid_argument("Invalid VBR number");
    return value;
}
// Enforce the importer's own finite range and allocation contract before sampling.
inline void validate(const VbrBrush& b) {
    if (b.name.empty() || b.name.size()>255U || !valid_utf8(b.name) || b.name.find_first_of("\r\n")!=std::string::npos || b.name.find('\0')!=std::string::npos ||
        b.shape>VbrShape::Diamond || !std::isfinite(b.spacing) || b.spacing<1 || b.spacing>1000 ||
        !std::isfinite(b.radius) || b.radius<.5 || b.radius>127 || !std::isfinite(b.hardness) || b.hardness<0 || b.hardness>1 ||
        !std::isfinite(b.aspect) || b.aspect<1 || b.aspect>1000 || !std::isfinite(b.angle) || b.angle<0 || b.angle>180 || b.spikes<2U || b.spikes>20U)
        throw std::invalid_argument("VBR parameters outside supported import range");
}
// Compute the normalized distance in a mirrored angular sector of the brush.
[[nodiscard]] inline double distance(const VbrBrush& b,double x,double y,double c,double s) noexcept {
    double u=c*x-s*y,v=s*x+c*y;
    if (b.spikes>2U) {
        const double a=std::remainder(std::atan2(v,u),2*std::numbers::pi/static_cast<double>(b.spikes));
        const double r=std::hypot(u,v);u=r*std::cos(a);v=r*std::sin(a);
    }
    u=std::abs(u);v=std::abs(v)*b.aspect;
    if (b.shape==VbrShape::Square) return std::max(u,v)/b.radius;
    if (b.shape==VbrShape::Diamond) return (u+v)/b.radius;
    return std::hypot(u,v)/b.radius;
}
// PictureStudio's own smooth falloff, not a byte-equivalent GIMP renderer.
[[nodiscard]] inline double opacity(double d,double hardness) noexcept {
    if (d>=1) return 0;
    if (d<=hardness) return 1;
    const double t=(1-d)/(1-hardness);return t*t*(3-2*t);
}
} // namespace vbr_detail
// Read one documented VBR record, allowing an enclosing preset stream to follow.
[[nodiscard]] inline VbrBrush read_vbr_record(std::istream& in) {
    using namespace vbr_detail;
    if (line(in)!="GIMP-VBR") throw std::invalid_argument("Invalid VBR signature");
    const auto version=line(in);if (version!="1.0" && version!="1.5") throw std::invalid_argument("Unsupported VBR version");
    const bool shaped=version=="1.5";VbrBrush b;b.name=line(in);
    if (shaped) {
        const auto shape=line(in);
        if (shape=="circle") b.shape=VbrShape::Circle;
        else if (shape=="square") b.shape=VbrShape::Square;
        else if (shape=="diamond") b.shape=VbrShape::Diamond;
        else throw std::invalid_argument("Unsupported VBR shape");
    }
    b.spacing=number<double>(line(in));b.radius=number<double>(line(in));
    if (shaped) b.spikes=number<unsigned>(line(in));
    b.hardness=number<double>(line(in));b.aspect=number<double>(line(in));b.angle=number<double>(line(in));
    validate(b);return b;
}
// A standalone brush must contain exactly one complete record.
[[nodiscard]] inline VbrBrush read_vbr_brush(std::istream& in) {
    auto result=read_vbr_record(in);
    if (in.peek()!=std::char_traits<char>::eof() || in.bad()) throw std::invalid_argument("Unexpected VBR trailing data");
    return result;
}
// Write an editable, locale-independent VBR 1.0 or 1.5 definition.
inline void write_vbr_brush(std::ostream& out,const VbrBrush& brush) {
    vbr_detail::validate(brush);
    const bool shaped=brush.shape!=VbrShape::Circle || brush.spikes!=2U;
    std::ostringstream record;record.imbue(std::locale::classic());
    record<<std::setprecision(std::numeric_limits<double>::max_digits10)
        <<"GIMP-VBR\n"<<(shaped?"1.5":"1.0")<<'\n'<<brush.name<<'\n';
    if (shaped) record<<(brush.shape==VbrShape::Circle?"circle":brush.shape==VbrShape::Square?"square":"diamond")<<'\n';
    record<<brush.spacing<<'\n'<<brush.radius<<'\n';
    if (shaped) record<<brush.spikes<<'\n';
    record<<brush.hardness<<'\n'<<brush.aspect<<'\n'<<brush.angle<<'\n';
    if (!record) throw std::runtime_error("Cannot encode VBR brush");
    const auto text=std::move(record).str();
    out.write(text.data(),static_cast<std::streamsize>(text.size()));
    if (!out) throw std::runtime_error("Cannot write VBR brush");
}
// Render a centered odd-sized 4x4 supersampled opacity mask in the existing tip budget.
// A square conservative envelope is intentional; unsupported large tips are refused.
[[nodiscard]] inline BitmapBrush sample_vbr_brush(const VbrBrush& b) {
    vbr_detail::validate(b);
    const double angle=b.angle*std::numbers::pi/180.0,c=std::cos(angle),s=std::sin(angle);
    const double extent=b.shape==VbrShape::Square?b.radius*std::hypot(1.0,1.0/b.aspect):b.radius;
    const auto half=static_cast<int>(std::ceil(extent));
    const auto side=static_cast<unsigned>(2*half+1);
    if (side>texture_side_limit) throw std::length_error("VBR tip exceeds 256 pixel envelope");
    std::vector<Pixel> pixels(static_cast<std::size_t>(side)*side);
    for (int y=-half;y<=half;++y) for (int x=-half;x<=half;++x) {
        double sum=0;
        for (int j=0;j<4;++j) for (int i=0;i<4;++i)
            sum+=vbr_detail::opacity(vbr_detail::distance(b,x+(i+.5)/4-.5,y+(j+.5)/4-.5,c,s),b.hardness);
        const auto a=static_cast<Pixel>(std::lround(sum*255/16));
        pixels[static_cast<std::size_t>(y+half)*side+static_cast<unsigned>(x+half)]=a<<24U;
    }
    // Convert spacing from the actual sampled brush width to native diagonal units.
    return {std::make_shared<const VectorTexture>(side,side,std::move(pixels)),b.spacing/100/std::sqrt(2.0),true};
}
} // namespace cs
