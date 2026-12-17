#pragma once

#include "effects.hpp"
#include "blur.hpp"
#include "sharpen.hpp"
#include "selection_ops.hpp"
#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>

namespace cs {
// Identify the direct raster adjustment shared by the preview and full worker.
enum class AdjustmentKind { Point, Box, Gaussian, Sharpen, Halftone, Retro };
// Store tenths as integers; retro amount is tenths of a percentage point.
struct EffectAdjustment {
    AdjustmentKind kind=AdjustmentKind::Point;
    Effect point=Effect::Grayscale;
    int amount=10, sigma=11;
    ColorHalftoneSettings halftone{};
    RetroComputerSettings retro{};
};
// Return the numeric slider maximum in the appropriate integer tick domain.
[[nodiscard]] inline int adjustment_limit(const EffectAdjustment& s) noexcept {
    switch (s.kind) {
        case AdjustmentKind::Point:return point_effect_limit(s.point);
        case AdjustmentKind::Box:case AdjustmentKind::Gaussian:return 160;
        case AdjustmentKind::Sharpen:return 30;
        case AdjustmentKind::Halftone:case AdjustmentKind::Retro:return 1000;
    }
    return 0;
}
// Check the frozen request before allocating or touching pixels.
inline void validate_adjustment(const EffectAdjustment& s) {
    if (static_cast<unsigned>(s.kind)>static_cast<unsigned>(AdjustmentKind::Retro) ||
        static_cast<unsigned>(s.point)>static_cast<unsigned>(Effect::Saturate) ||
        s.amount<0 || s.amount>adjustment_limit(s) || s.sigma<1 || s.sigma>160)
        throw std::invalid_argument("Invalid effect adjustment");
    if (s.kind==AdjustmentKind::Halftone) validate_color_halftone(s.halftone);
    if (s.kind==AdjustmentKind::Retro) {
        if (static_cast<unsigned>(s.retro.profile)>static_cast<unsigned>(RetroComputerProfile::AmigaLike) ||
            static_cast<unsigned>(s.retro.dither)>static_cast<unsigned>(RetroDitherMode::FloydSteinberg))
            throw std::invalid_argument("Invalid retro profile or dither mode");
        validate_retro_computer(s.retro);
    }
}
// A zero-strength request is an exact identity, including hidden RGB codes.
[[nodiscard]] inline bool adjustment_identity(const EffectAdjustment& s) noexcept {
    return s.kind==AdjustmentKind::Halftone?s.halftone.strength==0.0:s.amount==0;
}
// Blend retro RGB codes in thousandths; both inputs have the same visible alpha.
[[nodiscard]] inline Pixel retro_adjustment_mix(Pixel before,Pixel after,int ticks) noexcept {
    if (ticks<=0) return before;
    if (ticks>=1000) return after;
    const unsigned weight=static_cast<unsigned>(ticks);
    // Use bounded unsigned integer interpolation for each channel.
    const auto code=[&](unsigned shift) noexcept {
        return (((before>>shift)&255U)*(1000U-weight)+((after>>shift)&255U)*weight+500U)/1000U;
    };
    return rgba(code(16),code(8),code(0),before>>24U);
}
// Render the full requested filter without mutating its source, or applying a selection twice.
[[nodiscard]] inline TiledImage render_adjustment(TiledImage& source,const EffectAdjustment& s,
    std::stop_token stop={},const std::function<void(unsigned)>& progress={},unsigned workers=0) {
    validate_adjustment(s);
    if (stop.stop_requested()) throw std::runtime_error("Effect cancelled");
    if (adjustment_identity(s)) {
        auto result=crop_raster(source,{0,0,source.width(),source.height()},stop);
        if (progress) progress(100U);
        return result;
    }
    switch (s.kind) {
        case AdjustmentKind::Point:return point_effect_image(source,s.point,stop,progress,workers,s.amount);
        case AdjustmentKind::Box:return blur_image(source,BlurMode::FractionalBox,s.amount/10.0,workers,stop,progress);
        case AdjustmentKind::Gaussian:return blur_image(source,BlurMode::Gaussian,s.amount/10.0,workers,stop,progress);
        case AdjustmentKind::Sharpen:return sharpen_image(source,s.sigma/10.0,s.amount/10.0,stop,progress,workers);
        case AdjustmentKind::Halftone:return color_halftone_image(source,s.halftone,stop,progress,workers);
        case AdjustmentKind::Retro: {
            if (s.amount==1000) return retro_computer_image(source,s.retro,stop,progress);
            // Reserve the last quarter of progress for the opacity pass.
            auto result=retro_computer_image(source,s.retro,stop,[&](unsigned p){if (progress) progress(p*3U/4U);});
            const auto tiles=source.written_tiles();auto output=std::make_unique<Tile>();
            std::size_t done=0;
            for (const Point tile:tiles) {
                if (stop.stop_requested()) throw std::runtime_error("Retro effect cancelled");
                if (result.has_written_tile(tile.x,tile.y)) *output=result.tile(tile.x,tile.y);
                else output->fill(0);
                const auto& input=source.tile(tile.x,tile.y);
                for (std::size_t i=0;i<tile_pixels;++i) (*output)[i]=retro_adjustment_mix(input[i],(*output)[i],s.amount);
                result.write_tile(tile.x,tile.y,*output);
                if (progress) progress(75U+static_cast<unsigned>(++done*25ULL/tiles.size()));
            }
            if (progress) progress(100U);
            return result;
        }
    }
    throw std::logic_error("Unknown effect adjustment");
}
// The maximum native detail extent is independent of the total image dimensions.
inline constexpr int effect_detail_side=768;
// Retain the source-coordinate rectangle and its projected screen rectangle.
struct EffectViewPlan {Rect region{},destination{};};
// Track a physical zoom and a continuous source center across both comparison panes.
class EffectDetailView {
public:
    // Initialize a centered native-resolution view.
    EffectDetailView(int width,int height):width_(width),height_(height),cx_(width*0.5),cy_(height*0.5) {
        if (!valid_image_dimensions(width,height)) throw std::invalid_argument("Invalid effect view extent");
    }
    // Report true screen pixels per source pixel, not fit-relative magnification.
    [[nodiscard]] double zoom() const noexcept {return zoom_;}
    // Compute a bounded full-resolution rectangle centered in the available pane.
    [[nodiscard]] EffectViewPlan plan(Rect pane) const noexcept {
        if (pane.w<=0 || pane.h<=0 || pane.w>100000 || pane.h>100000 || pane.x < -100000 || pane.x > 100000 || pane.y < -100000 || pane.y > 100000) return {};
        const int w=std::min({width_,effect_detail_side,static_cast<int>(std::ceil(pane.w/zoom_))});
        const int h=std::min({height_,effect_detail_side,static_cast<int>(std::ceil(pane.h/zoom_))});
        const int x=std::clamp(static_cast<int>(std::lround(cx_-w*0.5)),0,width_-w);
        const int y=std::clamp(static_cast<int>(std::lround(cy_-h*0.5)),0,height_-h);
        const int dw=std::max(1,static_cast<int>(std::lround(w*zoom_)));
        const int dh=std::max(1,static_cast<int>(std::lround(h*zoom_)));
        return {{x,y,w,h},{pane.x+(pane.w-dw)/2,pane.y+(pane.h-dh)/2,dw,dh}};
    }
    // Fit the whole image if bounded, or explicitly fit only the maximum native detail.
    void fit(Rect pane) noexcept {
        if (!plan(pane).region.w) return;
        cx_=width_*0.5;cy_=height_*0.5;
        zoom_=std::clamp(std::min(static_cast<double>(pane.w)/std::min(width_,effect_detail_side),
            static_cast<double>(pane.h)/std::min(height_,effect_detail_side)),0.125,16.0);
    }
    // Center an object in a native detail while respecting the canvas bounds.
    void center_at(Rect pane,double x,double y) noexcept {
        if (!std::isfinite(x)||!std::isfinite(y)||!plan(pane).region.w) return;
        cx_=std::clamp(x,0.0,static_cast<double>(width_));cy_=std::clamp(y,0.0,static_cast<double>(height_));clamp_center(pane);
    }
    // Reset scale while retaining the current source center.
    void actual(Rect pane) noexcept {if (!plan(pane).region.w) return;zoom_at(pane,{pane.x+pane.w/2,pane.y+pane.h/2},1.0/zoom_);}
    // Preserve the source point beneath the mouse where image boundaries permit it.
    void zoom_at(Rect pane,Point cursor,double factor) noexcept {
        if (!std::isfinite(factor)||factor<=0.0) return;
        const auto old=plan(pane);if (!old.region.w) return;
        const double next=std::clamp(zoom_*factor,0.125,16.0);if (next==zoom_) return;
        const double x=old.region.x+(static_cast<double>(cursor.x)-old.destination.x)/zoom_;
        const double y=old.region.y+(static_cast<double>(cursor.y)-old.destination.y)/zoom_;
        zoom_=next;cx_=x-(static_cast<double>(cursor.x)-pane.x-pane.w*0.5)/zoom_;
        cy_=y-(static_cast<double>(cursor.y)-pane.y-pane.h*0.5)/zoom_;
        clamp_center(pane);
    }
    // Translate the image under a captured hand gesture without changing tools.
    void pan(Rect pane,double dx,double dy) noexcept {
        if (!std::isfinite(dx)||!std::isfinite(dy)||!plan(pane).region.w) return;
        cx_-=dx/zoom_;cy_-=dy/zoom_;clamp_center(pane);
    }
private:
    int width_,height_;double cx_,cy_,zoom_=1.0;
    // Clamp a continuous center to the current native-detail rectangle.
    void clamp_center(Rect pane) noexcept {
        cx_=std::clamp(cx_,0.0,static_cast<double>(width_));
        cy_=std::clamp(cy_,0.0,static_cast<double>(height_));
        const auto r=plan(pane).region;
        cx_=std::clamp(cx_,r.w*0.5,width_-r.w*0.5);cy_=std::clamp(cy_,r.h*0.5,height_-r.h*0.5);
    }
};
// Determine the exact source dependency radius of each local algorithm.
[[nodiscard]] inline int adjustment_halo(const EffectAdjustment& s) noexcept {
    if (adjustment_identity(s)) return 0;
    switch (s.kind) {
        case AdjustmentKind::Point:return 0;
        case AdjustmentKind::Box:return (s.amount+9)/10;
        case AdjustmentKind::Gaussian:return (3*s.amount+9)/10;
        case AdjustmentKind::Sharpen:return (3*s.sigma+9)/10;
        case AdjustmentKind::Halftone:return static_cast<int>(std::ceil(2.0*s.halftone.radius))+2;
        case AdjustmentKind::Retro:return static_cast<int>(s.retro.pixel_size);
    }
    return 0;
}
// Reject invalid or oversized detail rectangles before coordinate arithmetic.
inline void validate_effect_region(const TiledImage& source,Rect r) {
    if (r.x<0||r.y<0||r.w<=0||r.h<=0||r.w>effect_detail_side||r.h>effect_detail_side||
        r.x>source.width()-r.w||r.y>source.height()-r.h)
        throw std::invalid_argument("Invalid effect preview region");
}
// Capture only intersecting source tiles, retaining full-image geometry and global filter phase.
[[nodiscard]] inline TiledImage capture_effect_source(TiledImage& source,Rect r,const EffectAdjustment& s) {
    validate_adjustment(s);validate_effect_region(source,r);
    const int halo=adjustment_halo(s);
    const auto expanded=clip_rect({r.x-halo,r.y-halo,r.w+2*halo,r.h+2*halo},source.width(),source.height());
    TiledImage snapshot(source.width(),source.height(),64);
    for (int ty=expanded.y/tile_side;ty<=(expanded.y+expanded.h-1)/tile_side;++ty)
        for (int tx=expanded.x/tile_side;tx<=(expanded.x+expanded.w-1)/tile_side;++tx)
            if (source.has_written_tile(tx,ty)) snapshot.write_tile(tx,ty,source.tile(tx,ty));
    return snapshot;
}
// Own only bounded preview planes and declare nonlocal retro approximations explicitly.
struct EffectDetail {Rect region{};std::vector<Pixel> original,result;bool approximate=false;};
// Read a native detail in row order without materializing unwritten source tiles.
inline void read_effect_region(TiledImage& image,Rect r,std::span<Pixel> pixels,std::stop_token stop) {
    validate_effect_region(image,r);
    if (pixels.size()!=static_cast<std::size_t>(r.w)*static_cast<std::size_t>(r.h)) throw std::invalid_argument("Effect preview plane extent mismatch");
    std::size_t i=0;
    for (int y=0;y<r.h;++y) {
        if (stop.stop_requested()) throw std::runtime_error("Effect preview cancelled");
        for (int x=0;x<r.w;++x) pixels[i++]=image.pixel(r.x+x,r.y+y);
    }
}
// Compute both panes on a private snapshot; only the full-image retro palette is approximated.
[[nodiscard]] inline EffectDetail render_effect_detail(TiledImage& snapshot,Rect r,const EffectAdjustment& s,
    const PixelSelection* mask=nullptr,std::stop_token stop={}) {
    validate_adjustment(s);validate_effect_region(snapshot,r);
    if (mask) validate_selection_image(snapshot,*mask);
    const auto count=static_cast<std::size_t>(r.w)*static_cast<std::size_t>(r.h);
    EffectDetail out{r,std::vector<Pixel>(count),std::vector<Pixel>(count),false};
    read_effect_region(snapshot,r,out.original,stop);
    if (adjustment_identity(s)) out.result=out.original;
    else if (s.kind==AdjustmentKind::Halftone) color_halftone_preview(snapshot,r,out.result,s.halftone,stop);
    else if (s.kind==AdjustmentKind::Retro && (r.w!=snapshot.width()||r.h!=snapshot.height())) {
        out.approximate=true;retro_computer_preview_fast(snapshot,r,out.result,s.retro,stop);
        for (std::size_t i=0;i<count;++i) out.result[i]=retro_adjustment_mix(out.original[i],out.result[i],s.amount);
    } else {
        auto filtered=render_adjustment(snapshot,s,stop,{},2);read_effect_region(filtered,r,out.result,stop);
    }
    if (mask) for (int y=0;y<r.h;++y) {
        if (stop.stop_requested()) throw std::runtime_error("Effect preview cancelled");
        for (int x=0;x<r.w;++x) {
            const auto i=static_cast<std::size_t>(y)*static_cast<std::size_t>(r.w)+static_cast<std::size_t>(x);
            out.result[i]=masked_mix(out.original[i],out.result[i],mask->at(r.x+x,r.y+y));
        }
    }
    if (stop.stop_requested()) throw std::runtime_error("Effect preview cancelled");
    return out;
}
} // namespace cs
