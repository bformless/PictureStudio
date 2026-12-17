#pragma once
#include "workspace_guides.hpp"
#include "viewport_zoom.hpp"
#include <array>
#include <optional>
#include <cmath>
#include <cstdint>
#include <vector>
#include <string>

namespace cs {
// One tick in the selected ruler units and its projected screen position.
struct RulerTick { int coordinate=0,screen=0; bool major=false; };
// Choose a 1/2/5 decade interval with bounded label density.
[[nodiscard]] inline int ruler_major_step(double zoom) noexcept {
    if (!std::isfinite(zoom) || zoom<min_viewport_zoom || zoom>max_viewport_zoom) return 0;
    for (int decade=1;decade<=100000;decade*=10)
        for (const int mantissa:std::array{1,2,5}) if (mantissa*decade*zoom>=64.0) return mantissa*decade;
    return 1000000;
}
// Enumerate visible ticks via the same rounded projection used for rendering.
// Binary search avoids inverse-projection rounding errors and full-axis scans.
[[nodiscard]] inline std::vector<RulerTick> projected_ruler_ticks(int start,int end,int extent,
    int minor,int major,double origin,double scale,bool unique_screen) {
    if (extent<1 || extent>100000 || minor<1 || major<1 || end<=start ||
        !std::isfinite(origin) || std::abs(origin)>1e8 || !std::isfinite(scale) || scale<=0.0 || scale>max_viewport_zoom) return {};
    // Project the bounded integer tick index without narrowing until it is visible.
    const auto project=[&](int n) noexcept {return std::round(origin+(n*minor)*scale);};
    // Find the first projected pixel at or beyond the requested screen boundary.
    const auto boundary=[&](int pixel) noexcept {
        int lo=0,hi=extent/minor+1;
        while (lo<hi) {
            const int mid=lo+(hi-lo)/2;
            if (project(mid)<pixel) lo=mid+1;else hi=mid;
        }
        return lo;
    };
    const int lo=boundary(start),hi=boundary(end);
    if (hi-lo>8192) return {};
    std::vector<RulerTick> result;result.reserve(static_cast<std::size_t>(hi-lo));
    for (int n=lo;n<hi;++n) {
        const int c=n*minor,screen=static_cast<int>(project(n));
        if (!unique_screen || result.empty() || result.back().screen!=screen)
            result.push_back({c,screen,c%major==0});
    }
    return result;
}
// Compute only visible in-document ticks, never scan the full canvas.
[[nodiscard]] inline std::vector<RulerTick> ruler_ticks(int start,int end,int extent,double origin,double zoom) {
    const int major=ruler_major_step(zoom);
    if (!major || extent<1 || extent>max_dimension || end<=start || !std::isfinite(origin) || std::abs(origin)>1e8) return {};
    const int minor=std::max(1,major%5==0?major/5:major%2==0?major/2:major);
    return projected_ruler_ticks(start,end,extent,minor,major,origin,zoom,false);
}
// Percent labels use integer thousandths of one percent, avoiding cumulative drift.
[[nodiscard]] inline std::string ruler_percent_label(int units) {
    if (units<0 || units>100000) throw std::invalid_argument("Invalid ruler percentage");
    std::string result=std::to_string(units/1000);
    if (units%1000) {
        std::string fraction=std::to_string(1000+units%1000).substr(1);
        while (fraction.back()=='0') fraction.pop_back();
        result+='.';result+=fraction;
    }
    return result+"%";
}
// Derive sparse document-relative ticks from the axis extent, not the viewport extent.
[[nodiscard]] inline std::vector<RulerTick> ruler_percent_ticks(int start,int end,int extent,double origin,double zoom) {
    if (!ruler_major_step(zoom) || extent<1 || extent>max_dimension || end<=start ||
        !std::isfinite(origin) || std::abs(origin)>1e8) return {};
    const double scale=static_cast<double>(extent)*zoom/100000.0;
    int major=100000;
    for (int decade=1;decade<=100000;decade*=10) {
        bool found=false;
        for (const int mantissa:std::array{1,2,5}) if (mantissa*decade<=100000 && mantissa*decade*scale>=64.0) {
            major=mantissa*decade;found=true;break;
        }
        if (found) break;
    }
    int minor=std::max(1,major%5==0?major/5:major%2==0?major/2:major);
    if (minor*scale<4.0) minor=major;
    return projected_ruler_ticks(start,end,100000,minor,major,origin,scale,true);
}
// Resolve a guide hit at physical screen distance, not rounded image pixels.
[[nodiscard]] inline std::optional<int> ruler_guide_hit(const WorkspaceGuides& guides,GuideAxis axis,int extent,
    double screen,double origin,double zoom,double tolerance=5) noexcept {
    if (extent<1 || extent>max_dimension || !std::isfinite(screen) || !std::isfinite(origin) ||
        !ruler_major_step(zoom) || !std::isfinite(tolerance) || tolerance<0) return {};
    std::optional<int> best;double distance=tolerance;
    for (const int p:guides.positions(axis)) {
        if (p>extent) break;
        const double d=std::abs(screen-(origin+p*zoom));
        if (d<distance || (d==distance && !best)) {best=p;distance=d;}
    }
    return best;
}
// Commit a completed gesture atomically: duplicate destination retains the original.
// A missing destination drops a new guide or deletes a dragged existing guide.
inline bool commit_guide_drag(WorkspaceGuides& guides,GuideAxis axis,std::optional<int> original,
    std::optional<int> destination,int extent) {
    if ((axis!=GuideAxis::Horizontal && axis!=GuideAxis::Vertical) || extent<1 || extent>max_dimension ||
        (destination && (*destination<0 || *destination>extent))) throw std::invalid_argument("Invalid guide drag");
    if (original==destination) return false;
    if (original && destination) return guides.move(axis,*original,*destination,extent);
    if (original) return guides.remove(axis,*original);
    return destination && guides.add(axis,*destination,extent);
}
} // namespace cs
