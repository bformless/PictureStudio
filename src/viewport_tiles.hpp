#pragma once

#include "raster.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <span>
#include <utility>
#include <vector>

namespace cs {
// A half-open run of screen samples belonging to one valid source tile.
struct ViewportTileRun {int first,last;};
// Group monotone projected screen coordinates; invalid coordinates never reach a sampler.
[[nodiscard]] inline std::vector<ViewportTileRun> viewport_tile_runs(std::span<const int> coordinates,int extent) {
    if (extent<1 || extent>max_dimension || coordinates.size()>32'000'000U)
        throw std::invalid_argument("Invalid viewport coordinate extent");
    std::vector<ViewportTileRun> runs;
    int i=0,n=static_cast<int>(coordinates.size());
    while (i<n) {
        const int value=coordinates[static_cast<std::size_t>(i)];
        if (value<0 || value>=extent) {++i;continue;}
        const int first=i,tile=value/tile_side;++i;
        while (i<n) {
            const int next=coordinates[static_cast<std::size_t>(i)];
            if (next<0 || next>=extent || next/tile_side!=tile) break;
            ++i;
        }
        runs.push_back({first,i});
    }
    return runs;
}
// Write a nearest-neighbor frame tile-major, preserving every projected sample and matte byte.
// A sparse tile may use the scalar sampler; the density threshold is a scheduling heuristic.
template<class Fetch,class Scalar,class Matte>
inline void nearest_viewport(std::span<Pixel> output,std::span<const int> xs,std::span<const int> ys,
    int dw,int dh,Pixel surround,bool native,Fetch fetch,Scalar scalar,Matte matte,bool rgb_matte=false) {
    if (xs.empty() || ys.empty() || xs.size()>output.size()/ys.size() || output.size()!=xs.size()*ys.size())
        throw std::invalid_argument("Invalid viewport buffer");
    const auto columns=viewport_tile_runs(xs,dw),rows=viewport_tile_runs(ys,dh);
    std::fill(output.begin(),output.end(),surround);
    for (const auto& yr:rows) for (const auto& xr:columns) {
        const bool tiled=native || static_cast<std::uint64_t>(yr.last-yr.first)*static_cast<unsigned>(xr.last-xr.first)>=64U;
        for (int sy=yr.first;sy<yr.last;++sy) {
            const int iy=ys[static_cast<std::size_t>(sy)];
            auto* row=output.data()+static_cast<std::size_t>(sy)*xs.size();
            for (int sx=xr.first;sx<xr.last;++sx) {
                const int ix=xs[static_cast<std::size_t>(sx)];
                const Pixel p=tiled?fetch(ix,iy):scalar(ix,iy);
                const unsigned alpha=p>>24U;
                const Pixel background=rgb_matte?matte(sx,sy):matte(sx,sy)*0x010101U;
                // Preserve straight-alpha display rounding independently for each matte channel.
                const auto channel=[&](unsigned shift) noexcept {
                    return (((p>>shift)&255U)*alpha+((background>>shift)&255U)*(255U-alpha)+127U)/255U;
                };
                row[sx]=(channel(16U)<<16U)|(channel(8U)<<8U)|channel(0U);
            }
        }
    }
}
// Project the logical canvas, not the retained workspace, to clipped screen-cell bounds.
[[nodiscard]] inline Rect projected_canvas_frame(Rect frame,double ox,double oy,double scale,int width,int height) noexcept {
    if (frame.w<=0 || frame.h<=0 || width<=0 || height<=0 || !std::isfinite(ox) ||
        !std::isfinite(oy) || !std::isfinite(scale) || scale<=0) return {};
    // Clamp before integer conversion; a partially visible subpixel frame occupies one cell.
    const auto edge=[](double v,int limit,bool upper) noexcept {
        return static_cast<int>(std::clamp(upper?std::ceil(v):std::floor(v),0.0,static_cast<double>(limit)));
    };
    const int l=edge(ox+frame.x*scale,width,false),t=edge(oy+frame.y*scale,height,false);
    const int r=edge(ox+(static_cast<double>(frame.x)+frame.w)*scale,width,true);
    const int b=edge(oy+(static_cast<double>(frame.y)+frame.h)*scale,height,true);
    return r>l && b>t?Rect{l,t,r-l,b-t}:Rect{};
}
// Show transparency only inside the logical frame; off-canvas objects remain visible on the surround.
[[nodiscard]] inline Pixel canvas_display_matte(Rect frame,int x,int y,Pixel surround) noexcept {
    if (x<frame.x || y<frame.y || static_cast<std::int64_t>(x)>=static_cast<std::int64_t>(frame.x)+frame.w ||
        static_cast<std::int64_t>(y)>=static_cast<std::int64_t>(frame.y)+frame.h) return surround&0xffffffU;
    return ((((x/12)+(y/12))&1)?221U:245U)*0x010101U;
}
// Shift an already rendered, fully visible single-layer frame without accessing source tiles.
// This is a presentation-only preview: the original cache and document remain unchanged.
[[nodiscard]] inline Rect shifted_viewport(std::span<const Pixel> original,int width,int height,Rect image,
    Point delta,Pixel surround,std::vector<Pixel>& output) {
    constexpr int extent_limit=32'000'000;
    if (width<1 || height<1 || width>extent_limit || height>extent_limit ||
        static_cast<std::uint64_t>(width)*static_cast<unsigned>(height)>4'000'000ULL ||
        original.size()!=static_cast<std::size_t>(width)*height || image.w<1 || image.h<1 ||
        image.x<0 || image.y<0 || image.x>width-image.w || image.y>height-image.h ||
        delta.x<-extent_limit || delta.x>extent_limit || delta.y<-extent_limit || delta.y>extent_limit ||
        original.data()==output.data()) throw std::invalid_argument("Invalid raster move display frame");
    const Rect moved{image.x+delta.x,image.y+delta.y,image.w,image.h};
    const int left=std::min(image.x,moved.x),top=std::min(image.y,moved.y);
    const Rect extent=clip_rect({left,top,std::max(image.x+image.w,moved.x+moved.w)-left,
        std::max(image.y+image.h,moved.y+moved.h)-top},width,height);
    const auto visible=clip_rect(moved,width,height);
    output.resize(original.size());
    std::fill(output.begin(),output.end(),surround);
    for (int y=extent.y;y<extent.y+extent.h;++y) {
        auto* row=output.data()+static_cast<std::size_t>(y)*width;
        // Fill checkerboard runs in the old canvas and newly exposed space.
        for (int x=extent.x;x<extent.x+extent.w;) {
            const int end=std::min(extent.x+extent.w,(x/12+1)*12);
            const Pixel gray=(((x/12)+(y/12))&1)?221U:245U;
            std::fill(row+x,row+end,gray*0x010101U);x=end;
        }
        if (visible.w && y>=visible.y && y<visible.y+visible.h) {
            const auto offset=static_cast<std::size_t>(y-delta.y)*width+static_cast<std::size_t>(visible.x-delta.x);
            std::copy_n(original.data()+offset,visible.w,row+visible.x);
        }
    }
    return extent;
}
} // namespace cs
