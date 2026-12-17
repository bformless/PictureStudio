#pragma once

#include "raster.hpp"
#include <algorithm>
#include <cmath>
#include <optional>

namespace cs {
// Shared normalized source center and fit-relative zoom across all comparison panes.
class PreviewViewport {
public:
    static constexpr double max_zoom=32.0;
    // Reset to the whole-image fit, centered independently of pane size.
    void fit() noexcept {zoom_=1.0;cx_=cy_=0.5;}
    // Expose the common zoom for status and tests.
    [[nodiscard]] double zoom() const noexcept {return zoom_;}
    // Compute a bounded full-image destination rectangle, with clipping owned by the caller.
    [[nodiscard]] std::optional<Rect> destination(Rect pane,int width,int height) const noexcept {
        if (!valid(pane,width,height)) return std::nullopt;
        const double s=scale(pane,width,height);
        const int w=std::max(1,static_cast<int>(std::round(width*s))),h=std::max(1,static_cast<int>(std::round(height*s)));
        // Round locally before adding the integer pane origin; translation preserves ties.
        return Rect{pane.x+static_cast<int>(std::floor(pane.w*0.5-cx_*w+0.5)),
            pane.y+static_cast<int>(std::floor(pane.h*0.5-cy_*h+0.5)),w,h};
    }
    // Zoom around a pane-relative cursor while retaining its source point, unless clamped.
    void zoom_at(Rect pane,int width,int height,Point cursor,double factor) noexcept {
        if (!valid(pane,width,height) || !std::isfinite(factor) || factor<=0) return;
        const double before=scale(pane,width,height);
        const double next=std::clamp(zoom_*factor,1.0,max_zoom);
        if (next==zoom_) return;
        if (next==1.0) {fit();return;}
        const double dx=static_cast<double>(cursor.x)-pane.x-pane.w*0.5,dy=static_cast<double>(cursor.y)-pane.y-pane.h*0.5;
        zoom_=next;const double after=scale(pane,width,height);
        cx_=std::clamp(cx_+(dx/before-dx/after)/width,0.0,1.0);
        cy_=std::clamp(cy_+(dy/before-dy/after)/height,0.0,1.0);
    }
    // Translate the common source center by a physical screen delta, clamping to the image.
    void pan(Rect pane,int width,int height,double dx,double dy) noexcept {
        if (!valid(pane,width,height) || !std::isfinite(dx) || !std::isfinite(dy) || zoom_==1.0) return;
        const double s=scale(pane,width,height);
        cx_=std::clamp(cx_-dx/(s*width),0.0,1.0);cy_=std::clamp(cy_-dy/(s*height),0.0,1.0);
    }
private:
    double zoom_=1.0,cx_=0.5,cy_=0.5;
    // Constrain the floating-to-integer output to a conservative screen-coordinate domain.
    [[nodiscard]] static bool valid(Rect pane,int width,int height) noexcept {
        return width>0 && width<=max_dimension && height>0 && height<=max_dimension &&
            pane.w>0 && pane.w<=100000 && pane.h>0 && pane.h<=100000 && pane.x>=-100000 && pane.x<=100000 && pane.y>=-100000 && pane.y<=100000;
    }
    // Compute a common fit scale without integer aspect-ratio truncation.
    [[nodiscard]] double scale(Rect pane,int width,int height) const noexcept {
        return std::min(static_cast<double>(pane.w)/width,static_cast<double>(pane.h)/height)*zoom_;
    }
};
} // namespace cs
