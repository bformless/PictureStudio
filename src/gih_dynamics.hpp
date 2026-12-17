#pragma once
#include "gih_brush.hpp"
#include <array>
#include <charconv>
#include <cstdint>
#include <span>
#include <cmath>
#include <map>
#include <numbers>
#include <optional>
#include <random>

namespace cs {
// Device samples have explicit normalized domains; no missing device data is invented.
struct PipeSample {
    double pressure=1,angle=0,velocity=0,tilt_x=0,tilt_y=0;
};
enum class PipeSelect {Constant,Incremental,Random,Angular,Pressure,Velocity,TiltX,TiltY};
// Compute a deterministic random-access stamp position. The first stamp is fixed;
// later stamps deviate by at most one quarter of a nominal interval. Distinct
// ordinals are strictly ordered within the supported raster/vector work budgets.
// This is a PictureStudio placement policy, not a GIMP RNG reproduction.
[[nodiscard]] inline double pipe_stamp_distance(std::size_t ordinal,double step,
        std::optional<std::uint32_t> seed={}) noexcept {
    if (!seed || ordinal==0) return static_cast<double>(ordinal)*step;
    std::uint64_t x=static_cast<std::uint64_t>(ordinal)+
        (static_cast<std::uint64_t>(*seed)<<32U)+0x9e3779b97f4a7c15ULL;
    x=(x^(x>>30U))*0xbf58476d1ce4e5b9ULL;
    x=(x^(x>>27U))*0x94d049bb133111ebULL;
    x^=x>>31U;
    const double jitter=static_cast<double>(x>>40U)/33554432.0-.25;
    return (static_cast<double>(ordinal)+jitter)*step;
}
// Input signals are optional until a real device/event source supplies them.
struct PipeInput {
    double pressure=1;
    std::optional<double> tilt_x,tilt_y;
    std::optional<std::uint32_t> milliseconds;
    std::optional<double> rotation={}; // Reported clockwise degrees in [0,360).
};
// Validate provided signals independently of which ones the selected tip requires.
[[nodiscard]] inline bool valid_pipe_input(const PipeInput& in) noexcept {
    // Missing optional tilt is valid; supplied tilt must be in the signed unit domain.
    const auto tilt=[](const std::optional<double>& x){return !x || (*x>=-1 && *x<=1);};
    return in.pressure>=0 && in.pressure<=1 && tilt(in.tilt_x) && tilt(in.tilt_y) &&
        (!in.rotation || (*in.rotation>=0 && *in.rotation<360));
}
// One axis of a row-major GIH cell array, with independent selection.
struct PipeAxis {std::size_t rank=1;PipeSelect mode=PipeSelect::Constant;};
// Validate the full normalized sample before any rank arithmetic.
[[nodiscard]] inline bool valid_pipe_sample(PipeSample s) noexcept {
    return s.pressure>=0 && s.pressure<=1 && s.angle>=0 && s.angle<=1 &&
        s.velocity>=0 && s.velocity<=1 && s.tilt_x>=-1 && s.tilt_x<=1 && s.tilt_y>=-1 && s.tilt_y<=1;
}
// Quantize one validated non-random axis with the shared raster/vector convention.
// Cached random replay supplies random and incremental ranks separately.
[[nodiscard]] inline std::size_t pipe_axis_rank(PipeAxis a,std::size_t dab,PipeSample s) noexcept {
    if(!a.rank||a.rank>gih_cell_limit||!valid_pipe_sample(s))return 0;
    // Round a validated normalized rank without integer-domain overflow.
    const auto nearest=[](double x,std::size_t scale) noexcept {
        return static_cast<std::size_t>(std::lround(x*static_cast<double>(scale)));
    };
    switch (a.mode) {
        case PipeSelect::Constant:case PipeSelect::Random:return 0;
        case PipeSelect::Incremental:return dab%a.rank;
        case PipeSelect::Angular:return nearest(s.angle,a.rank)%a.rank;
        case PipeSelect::Pressure:return nearest(s.pressure,a.rank-1U);
        case PipeSelect::Velocity:return std::min(a.rank-1U,nearest(s.velocity,a.rank));
        case PipeSelect::TiltX:return std::min(a.rank-1U,nearest((s.tilt_x+1)*.5,a.rank));
        case PipeSelect::TiltY:return std::min(a.rank-1U,nearest((s.tilt_y+1)*.5,a.rank));
    }
    return 0;
}
// Validate the dynamic subset of a GIH header independently of its lossless container.
// A malformed or unsupported header may still be opened as an individual cell.
class GihDynamics {
public:
    static constexpr std::size_t dimension_limit=4;
    // Parse documented indexed selectors and the legacy single-axis selector.
    explicit GihDynamics(const GihBrush& pipe) {
        if (pipe.cells.empty() || pipe.cells.size()>gih_cell_limit) throw std::invalid_argument("Invalid pipe cell count");
        std::map<std::string,std::string,std::less<>> fields;
        validate_gih_field(pipe.parameters);
        for (std::size_t pos=0;pos<pipe.parameters.size();) {
            while (pos<pipe.parameters.size() && pipe.parameters[pos]==' ') ++pos;
            if (pos==pipe.parameters.size()) break;
            const auto end=pipe.parameters.find(' ',pos);
            const auto item=pipe.parameters.substr(pos,end==std::string::npos?end:end-pos);
            const auto colon=item.find(':');
            if (colon==std::string::npos || colon==0 || colon+1==item.size() ||
                !fields.emplace(item.substr(0,colon),item.substr(colon+1)).second)
                throw std::invalid_argument("Invalid or duplicate GIH parameter");
            pos=end==std::string::npos?pipe.parameters.size():end+1;
        }
        if (fields.empty()) {axes_[0]={pipe.cells.size(),PipeSelect::Incremental};dimensions_=1;return;}
        dimensions_=number(fields,"dim",1,dimension_limit);
        if (fields.contains("ncells") && number(fields,"ncells",1,gih_cell_limit)!=pipe.cells.size())
            throw std::invalid_argument("GIH metadata count disagrees with cells");
        if (fields.contains("placement")) {
            const auto& placement=fields.at("placement");
            random_placement_=placement=="random";
            if (!random_placement_ && placement!="constant" && placement!="default")
                throw std::invalid_argument("Unsupported GIH placement");
        }
        // Do not silently drop a selector or rank addressed to an undeclared axis.
        for(const auto& [key,unused]:fields){
            static_cast<void>(unused);
            if(key=="selection"){
                if(dimensions_!=1U)throw std::invalid_argument("Legacy GIH selector requires a single axis");
                continue;
            }
            for(const std::string_view prefix:{"rank","selection","sel"}){
                if(!std::string_view(key).starts_with(prefix))continue;
                const auto index=std::string_view(key).substr(prefix.size());
                if(index.size()!=1U||index.front()<'0'||index.front()>='0'+static_cast<int>(dimensions_))
                    throw std::invalid_argument("GIH rank or selector addresses an undeclared axis");
                break;
            }
        }
        std::size_t product=1;
        for (std::size_t i=0;i<dimensions_;++i) {
            const auto rank=number(fields,"rank"+std::to_string(i),1,gih_cell_limit);
            if (product>gih_cell_limit/rank) throw std::invalid_argument("GIH rank product exceeds limit");
            product*=rank;
            const auto key="sel"+std::to_string(i);
            const auto alias="selection"+std::to_string(i);
            const std::string* selector=nullptr;
            for (const auto* k:{&key,&alias}) if (fields.contains(*k)) {
                if (selector) throw std::invalid_argument("Duplicate GIH axis selector");
                selector=&fields.at(*k);
            }
            if (i==0 && dimensions_==1 && fields.contains("selection")) {
                if (selector) throw std::invalid_argument("Duplicate GIH axis selector");
                selector=&fields.at("selection");
            }
            axes_[i]={rank,selector?mode(*selector):PipeSelect::Constant};
        }
        if (product!=pipe.cells.size()) throw std::invalid_argument("GIH rank product must equal cell count");
    }
    // Expose an immutable dimension view for diagnostics and device compatibility checks.
    [[nodiscard]] std::span<const PipeAxis> axes() const noexcept {return {axes_.data(),dimensions_};}
    // Distinguish stochastic spacing from the independent per-axis random selectors.
    [[nodiscard]] bool random_placement() const noexcept {return random_placement_;}
    // Determine which real signals are required by the imported pipe.
    [[nodiscard]] bool uses(PipeSelect mode) const noexcept {
        for (const auto& a:axes()) if (a.rank>1 && a.mode==mode) return true;
        return false;
    }
    // Reject missing required sensors and invalid values before a gesture mutates any image.
    [[nodiscard]] bool accepts(const PipeInput& in) const noexcept {
        return valid_pipe_input(in) && (!uses(PipeSelect::TiltX) || in.tilt_x.has_value()) &&
            (!uses(PipeSelect::TiltY) || in.tilt_y.has_value()) && (!uses(PipeSelect::Velocity) || in.milliseconds.has_value());
    }
    // Determine whether a pressure-and-direction-only device can activate all axes.
    [[nodiscard]] bool basic_device_supported() const noexcept {return !uses(PipeSelect::Velocity) && !uses(PipeSelect::TiltX) && !uses(PipeSelect::TiltY);}
    // Saturate measured document-space speed at 1024 px/s; timestamp wrap is modular.
    // An initial dab has no measured segment and is explicitly assigned velocity rank zero.
    [[nodiscard]] static std::optional<double> speed(double distance,std::uint32_t before,std::uint32_t after) noexcept {
        if (!std::isfinite(distance) || distance<0) return {};
        const std::uint32_t elapsed=after-before;
        if (elapsed>=0x80000000U || (!elapsed && distance>0)) return {};
        if (!distance) return 0.;
        return std::min(1.0,distance*(1000.0/1024.0)/static_cast<double>(elapsed));
    }
    // Select a row-major cell using an independent rank index per axis.
    // Incremental axes start at rank zero; random selection is deterministic for a supplied seed.
    [[nodiscard]] std::size_t select(std::size_t dab,PipeSample s,std::mt19937& random) const {
        if (!valid_pipe_sample(s)) throw std::invalid_argument("Invalid pipe device sample");
        std::size_t index=0;
        for (const auto& a:axes()) {
            const auto rank=a.mode==PipeSelect::Random?uniform(random,a.rank):pipe_axis_rank(a,dab,s);
            index=index*a.rank+rank;
        }
        return index;
    }
    // Normalize image-space direction clockwise from upward, independent of event length.
    [[nodiscard]] static double direction(double dx,double dy) noexcept {
        if (dx==0 && dy==0) return 0;
        const auto angle=std::atan2(dx,-dy)/(2*std::numbers::pi);
        return angle<0?angle+1:angle;
    }
private:
    std::array<PipeAxis,dimension_limit> axes_{};
    std::size_t dimensions_=0;
    bool random_placement_=false;
    // Decode one mandatory bounded unsigned field without locale-dependent parsing.
    [[nodiscard]] static std::size_t number(const std::map<std::string,std::string,std::less<>>& fields,const std::string& key,std::size_t low,std::size_t high) {
        const auto it=fields.find(key);
        if (it==fields.end()) throw std::invalid_argument("Missing GIH field: "+key);
        const auto& text=it->second;std::size_t n=0;
        const auto parsed=std::from_chars(text.data(),text.data()+text.size(),n);
        if (parsed.ec!=std::errc{} || parsed.ptr!=text.data()+text.size() || n<low || n>high)
            throw std::invalid_argument("Invalid GIH field: "+key);
        return n;
    }
    // Reject unknown modes instead of silently choosing a different brush.
    [[nodiscard]] static PipeSelect mode(std::string_view s) {
        if (s=="default" || s=="constant") return PipeSelect::Constant;
        if (s=="incremental") return PipeSelect::Incremental;
        if (s=="random") return PipeSelect::Random;
        if (s=="angular") return PipeSelect::Angular;
        if (s=="pressure") return PipeSelect::Pressure;
        if (s=="velocity") return PipeSelect::Velocity;
        if (s=="xtilt") return PipeSelect::TiltX;
        if (s=="ytilt") return PipeSelect::TiltY;
        throw std::invalid_argument("Unsupported GIH selector");
    }
    // Use rejection sampling for unbiased ranks and reproducibility across standard libraries.
    [[nodiscard]] static std::size_t uniform(std::mt19937& random,std::size_t rank) {
        constexpr std::uint64_t range=std::uint64_t{1}<<32U;
        const auto limit=range-range%rank;
        std::uint64_t value=0;do {value=random();} while (value>=limit);
        return static_cast<std::size_t>(value%rank);
    }
};
// Own validated pipe cells and the immutable selection plan, shared between gestures.
struct RasterPipe {
    const GihBrush pipe;
    const GihDynamics dynamics;
    // Validate once before the editor replaces its active brush.
    explicit RasterPipe(GihBrush value):pipe(std::move(value)),dynamics(pipe) {
        validate_gih_field(pipe.name);
        if(std::to_string(pipe.cells.size()).size()+(!pipe.parameters.empty()?1U+pipe.parameters.size():0U)>gih_line_limit)
            throw std::invalid_argument("GIH header exceeds wire limit");
        for (const auto& c:pipe.cells) {
            if (!c.image||c.source_version<1U||c.source_version>3U) throw std::invalid_argument("Invalid GIH cell image or source version");
            gbr_detail::validate_name(c.name);
        }
    }
};
} // namespace cs
