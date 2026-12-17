#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>
#include <stdexcept>
#include <vector>

namespace cs {

// Keep viewport geometry independent of Win32 so cursor anchoring is testable.
struct ViewportZoom {
    double scale = 1.0;
    int origin_x = 0;
    int origin_y = 0;
};

inline constexpr double min_viewport_zoom = 0.001;
inline constexpr double max_viewport_zoom = 32.0;

enum class WheelAction { Ignore, Zoom, HorizontalPan, VerticalPan };

// Use reversed wheel direction; partial wheel increments remain continuous.
[[nodiscard]] inline double reversed_wheel_zoom_factor(int wheel_delta) noexcept {
    if (wheel_delta == 120) return 1.0 / 1.15;
    if (wheel_delta == -120) return 1.15;
    if (wheel_delta == 0) return 1.0;
    return std::pow(1.15, -static_cast<double>(wheel_delta) / 120.0);
}

// Route wheel input only inside the canvas; Shift retains horizontal panning.
[[nodiscard]] constexpr WheelAction wheel_action(bool inside_canvas, bool over_image,
                                                 bool shift, bool control) noexcept {
    if (!inside_canvas) return WheelAction::Ignore;
    if (shift && !control) return WheelAction::HorizontalPan;
    return over_image ? WheelAction::Zoom : WheelAction::VerticalPan;
}

// Check the image hit in floating-point coordinates without signed overflow.
[[nodiscard]] inline bool viewport_image_hit(ViewportZoom view, int x, int y,
                                              int image_width, int image_height) noexcept {
    if (!std::isfinite(view.scale) || view.scale <= 0.0 ||
        image_width <= 0 || image_height <= 0) return false;
    const double source_x = (static_cast<double>(x) - view.origin_x) / view.scale;
    const double source_y = (static_cast<double>(y) - view.origin_y) / view.scale;
    return source_x >= 0.0 && source_x < static_cast<double>(image_width) &&
           source_y >= 0.0 && source_y < static_cast<double>(image_height);
}

// Report scroll ranges that can represent a wheel-anchored overscan position.
struct ViewportScrollbar {
    int origin = 0;
    int minimum = 0;
    int maximum = 0;
    int position = 0;
    unsigned page = 1;
};

// Keep a projected image partially visible without moving its zoom anchor.
[[nodiscard]] inline ViewportScrollbar viewport_scrollbar(
    int left, int right, int image_extent, int origin, bool preserve_origin) noexcept {
    const auto narrow = [](std::int64_t value) noexcept -> int {
        return static_cast<int>(std::clamp(value,
            static_cast<std::int64_t>((std::numeric_limits<int>::min)()),
            static_cast<std::int64_t>((std::numeric_limits<int>::max)())));
    };
    const int page = narrow((std::max)(std::int64_t{1},
        static_cast<std::int64_t>(right) - left));
    const int extent = (std::max)(0, image_extent);
    if (preserve_origin) {
        const int lowest = narrow(static_cast<std::int64_t>(left) - (std::max)(1, extent) + 1);
        const int highest = narrow((std::max)(static_cast<std::int64_t>(left),
            static_cast<std::int64_t>(right) - 1));
        origin = std::clamp(origin, lowest, highest);
    } else if (extent <= page) {
        origin = narrow(static_cast<std::int64_t>(left) + (page - extent) / 2);
    } else {
        origin = std::clamp(origin,
            narrow(static_cast<std::int64_t>(left) + page - extent), left);
    }
    const int offset = narrow(static_cast<std::int64_t>(left) - origin);
    if (!preserve_origin)
        return {origin, 0, (std::max)(0, extent - 1), (std::max)(0, offset),
                static_cast<unsigned>(page)};
    const int largest = (std::max)({0, extent - page, offset});
    return {origin, (std::min)(0, offset),
            narrow(static_cast<std::int64_t>(largest) + page - 1), offset,
            static_cast<unsigned>(page)};
}

// Cache one gesture's exact source point to prevent drift across small wheel steps.
struct ZoomAnchor {
    int screen_x = 0;
    int screen_y = 0;
    double source_x = 0.0;
    double source_y = 0.0;
};

// Capture the selected image coordinate before changing zoom.
[[nodiscard]] inline ZoomAnchor capture_zoom_anchor(ViewportZoom view,
                                                     int x, int y) noexcept {
    if (!std::isfinite(view.scale) || view.scale <= 0.0) return {x, y, 0.0, 0.0};
    return {x, y, (static_cast<double>(x) - view.origin_x) / view.scale,
            (static_cast<double>(y) - view.origin_y) / view.scale};
}

// Keep a captured source point stationary to half a screen pixel across a gesture.
[[nodiscard]] inline ViewportZoom zoom_from_anchor(ViewportZoom view, double factor,
                                                   const ZoomAnchor& anchor) noexcept {
    if (!std::isfinite(view.scale) || view.scale < min_viewport_zoom ||
        view.scale > max_viewport_zoom || !std::isfinite(factor) || factor <= 0.0 ||
        !std::isfinite(anchor.source_x) || !std::isfinite(anchor.source_y))
        return view;
    double next = std::clamp(view.scale * factor, min_viewport_zoom, max_viewport_zoom);
    // Recover exact integer targets after a rounded target/current multiplication.
    const double integer=std::round(next);
    if (integer>=1.0 && std::abs(next-integer)<=8.0*std::numeric_limits<double>::epsilon()*integer) next=integer;
    if (next == view.scale) return view;
    const auto position = [next](int screen, double source) noexcept {
        const double target = static_cast<double>(screen) - source * next;
        return static_cast<int>(std::clamp(std::round(target), -100'000'000.0, 100'000'000.0));
    };
    return {next, position(anchor.screen_x, anchor.source_x),
            position(anchor.screen_y, anchor.source_y)};
}

// Change zoom around a fresh cursor point, for menus and the zoom slider.
[[nodiscard]] inline ViewportZoom zoom_about_point(ViewportZoom view, double factor,
                                                    int anchor_x, int anchor_y) noexcept {
    return zoom_from_anchor(view, factor, capture_zoom_anchor(view, anchor_x, anchor_y));
}

// Use a logarithmic slider with sixty increments per octave and exact integer magnifications.
inline constexpr int zoom_ticks_per_octave=60;
// Map a bounded scale to its nearest slider position.
[[nodiscard]] inline int zoom_tick(double scale) noexcept {
    if (!std::isfinite(scale) || scale<=0.0) return 0;
    return static_cast<int>(std::lround(zoom_ticks_per_octave*std::log2(std::clamp(scale,0.000001,64.0))));
}
// Snap slider positions nearest to integer magnifications to the exact integer.
[[nodiscard]] inline double zoom_from_tick(int tick,double minimum,double maximum) noexcept {
    const double scale=std::exp2(static_cast<double>(std::clamp(tick,-1200,360))/zoom_ticks_per_octave);
    const double integer=std::round(scale);
    return std::clamp(integer>=1.0 && zoom_tick(integer)==tick?integer:scale,minimum,maximum);
}
// Use finer wheel/menu steps and land exactly on crossed integer magnifications.
[[nodiscard]] inline double stepped_zoom(double scale,double steps,double minimum,double maximum) noexcept {
    if (!std::isfinite(scale) || scale<=0.0 || !std::isfinite(steps) || steps==0.0) return scale;
    double next=std::clamp(scale*std::exp2(std::clamp(steps,-1200.0,1200.0)/12.0),minimum,maximum);
    if (steps>0.0) {
        const double integer=std::floor(scale)+1.0;
        if (integer<=next) next=integer;
    } else {
        const double integer=std::ceil(scale)-1.0;
        if (integer>=1.0 && integer>=next) next=integer;
    }
    return std::clamp(next,minimum,maximum);
}

// Describe the clipped source footprint of one display pixel on an axis.
struct AreaSpan {
    double left=0.0,right=0.0;
    int first=0,end=0;
    // Return the positive overlap with one source cell.
    [[nodiscard]] double weight(int cell) const noexcept {
        return std::max(0.0,std::min(right,static_cast<double>(cell)+1.0)-std::max(left,static_cast<double>(cell)));
    }
    [[nodiscard]] bool empty() const noexcept { return first>=end; }
};
// Build a checked axis transform; neighboring footprints share the same mathematical boundary.
[[nodiscard]] inline AreaSpan area_span(double origin,double step,int index,int extent) noexcept {
    if (!std::isfinite(origin) || !std::isfinite(step) || step<=0.0 || index<0 || extent<=0) return {};
    const double a=std::clamp(origin+static_cast<double>(index)*step,0.0,static_cast<double>(extent));
    const double b=std::clamp(origin+(static_cast<double>(index)+1.0)*step,0.0,static_cast<double>(extent));
    if (!std::isfinite(a) || !std::isfinite(b) || b<=a) return {};
    return {a,b,static_cast<int>(std::floor(a)),static_cast<int>(std::ceil(b))};
}
// Bound the visible source interval, including partially covered cells.
[[nodiscard]] inline int area_extent(double origin,double step,int count,int extent) noexcept {
    if (count<=0 || extent<=0 || !std::isfinite(origin) || !std::isfinite(step) || step<=0.0) return 0;
    const double a=std::clamp(origin,0.0,static_cast<double>(extent));
    const double b=std::clamp(origin+static_cast<double>(count)*step,0.0,static_cast<double>(extent));
    return b>a?static_cast<int>(std::ceil(b))-static_cast<int>(std::floor(a)):0;
}
// Accumulate alpha and premultiplied encoded RGB using a common nonnegative weight.
struct AreaSum {
    double a=0.0,r=0.0,g=0.0,b=0.0;
    void add(std::uint32_t p,double w) noexcept {
        const double aw=static_cast<double>(p>>24U)*w;
        a+=aw; r+=static_cast<double>((p>>16U)&255U)*aw;
        g+=static_cast<double>((p>>8U)&255U)*aw; b+=static_cast<double>(p&255U)*aw;
    }
    // Combine a separable horizontal integral with its vertical overlap.
    void add(const AreaSum& s,double w) noexcept { a+=s.a*w; r+=s.r*w; g+=s.g*w; b+=s.b*w; }
    // Composite the integral onto an opaque checkerboard, rounding only at output.
    [[nodiscard]] std::uint32_t display(double area,unsigned matte) const noexcept {
        return display_rgb(area,matte*0x010101U);
    }
    // Composite onto an arbitrary opaque RGB display matte without changing source samples.
    [[nodiscard]] std::uint32_t display_rgb(double area,std::uint32_t matte) const noexcept {
        const double denominator=255.0*area;
        const double uncovered=std::clamp(denominator-a,0.0,denominator);
        // Bound each reconstructed channel before converting to an integer.
        const auto channel=[&](double value,unsigned shift) noexcept {
            const double base=uncovered*static_cast<double>((matte>>shift)&255U);
            return static_cast<std::uint32_t>(std::clamp(std::floor((value+base)/denominator+0.5),0.0,255.0));
        };
        return (channel(r,16U)<<16U)|(channel(g,8U)<<8U)|channel(b,0U);
    }
};
// Carry the actual nonempty image bounds in the backing raster.
struct AreaBounds { int x0=0,y0=0,x1=0,y1=0; };
// Reuse O(width) separable accumulation storage across paint calls.
class DisplayArea {
public:
    // Integrate every intersecting source cell; source samples must be straight-alpha ARGB.
    // The matte callback returns the display checkerboard level for the destination cell.
    template<class Fetch,class Matte>
    AreaBounds render(std::span<std::uint32_t> out,int w,int h,int sw,int sh,
                      double left,double top,double dx,double dy,std::uint32_t surround,
                      Fetch&& fetch,Matte&& matte,bool rgb_matte=false) {
        if (w<=0 || h<=0 || sw<=0 || sh<=0 || out.size()!=static_cast<std::size_t>(w)*static_cast<std::size_t>(h) ||
            !std::isfinite(left) || !std::isfinite(top) || !std::isfinite(dx) || !std::isfinite(dy) || dx<=0.0 || dy<=0.0)
            throw std::invalid_argument("Invalid area viewport");
        xs_.resize(static_cast<std::size_t>(w));
        horizontal_.resize(xs_.size()); totals_.resize(xs_.size());
        AreaBounds bounds{w,h,0,0};
        for (int x=0;x<w;++x) {
            auto& span=xs_[static_cast<std::size_t>(x)]; span=area_span(left,dx,x,sw);
            if (!span.empty()) { bounds.x0=std::min(bounds.x0,x); bounds.x1=x+1; }
        }
        int last_row=-1;
        for (int y=0;y<h;++y) {
            auto* row=out.data()+static_cast<std::size_t>(y)*static_cast<std::size_t>(w);
            std::fill_n(row,w,surround);
            const auto ys=area_span(top,dy,y,sh);
            if (ys.empty() || bounds.x0>=bounds.x1) continue;
            bounds.y0=std::min(bounds.y0,y); bounds.y1=y+1;
            std::fill(totals_.begin()+bounds.x0,totals_.begin()+bounds.x1,AreaSum{});
            for (int sy=ys.first;sy<ys.end;++sy) {
                if (sy!=last_row) {
                    for (int x=bounds.x0;x<bounds.x1;++x) {
                        const auto i=static_cast<std::size_t>(x); const auto& span=xs_[i];
                        AreaSum sum;
                        for (int sx=span.first;sx<span.end;++sx) sum.add(fetch(sx,sy),span.weight(sx));
                        horizontal_[i]=sum;
                    }
                    last_row=sy;
                }
                const double weight=ys.weight(sy);
                for (int x=bounds.x0;x<bounds.x1;++x) {
                    const auto i=static_cast<std::size_t>(x); totals_[i].add(horizontal_[i],weight);
                }
            }
            for (int x=bounds.x0;x<bounds.x1;++x) {
                const auto i=static_cast<std::size_t>(x);
                const double area=(xs_[i].right-xs_[i].left)*(ys.right-ys.left);
                row[x]=rgb_matte?totals_[i].display_rgb(area,matte(x,y)):totals_[i].display(area,matte(x,y));
            }
        }
        return bounds.y0<bounds.y1?bounds:AreaBounds{};
    }
private:
    std::vector<AreaSpan> xs_;
    std::vector<AreaSum> horizontal_,totals_;
};

// Build a full-image area overview from sequential source rows using exact integer overlaps.
// A source dimension of at most 100000 bounds the largest sum by 65025*10^10.
class AreaOverview {
public:
    AreaOverview(int sw,int sh,int dw,int dh,std::span<std::uint32_t> output)
        : sw_(sw),sh_(sh),dw_(dw),dh_(dh),output_(output) {
        if (sw<=0 || sh<=0 || sw>100000 || sh>100000 || dw<=0 || dh<=0 || dw>sw || dh>sh ||
            output.size()!=static_cast<std::size_t>(dw)*static_cast<std::size_t>(dh))
            throw std::invalid_argument("Invalid overview dimensions");
        if (sw!=dw || sh!=dh) { horizontal_.resize(static_cast<std::size_t>(dw)); totals_.resize(horizontal_.size()); }
    }
    // Accept exactly the next source scanline; identical sizes preserve even hidden RGB.
    template<class Fetch> void push_row(int y,Fetch&& fetch) {
        if (y!=next_ || y>=sh_) throw std::logic_error("Overview scanline order");
        ++next_;
        if (sw_==dw_ && sh_==dh_) {
            auto* row=output_.data()+static_cast<std::size_t>(y)*static_cast<std::size_t>(dw_);
            for (int x=0;x<sw_;++x) row[x]=fetch(x);
            return;
        }
        std::fill(horizontal_.begin(),horizontal_.end(),Sum{});
        int destination=0;
        for (int x=0;x<sw_;++x) {
            const auto pixel=fetch(x);
            const auto first=static_cast<std::uint64_t>(x)*static_cast<unsigned>(dw_);
            const auto end=first+static_cast<unsigned>(dw_);
            auto pos=first;
            while (pos<end) {
                const auto boundary=static_cast<std::uint64_t>(destination+1)*static_cast<unsigned>(sw_);
                const auto stop=std::min(boundary,end);
                horizontal_[static_cast<std::size_t>(destination)].add(pixel,stop-pos);
                pos=stop;
                if (pos==boundary) ++destination;
            }
        }
        auto pos=static_cast<std::uint64_t>(y)*static_cast<unsigned>(dh_);
        const auto end=pos+static_cast<unsigned>(dh_);
        while (pos<end) {
            const auto boundary=static_cast<std::uint64_t>(row_+1)*static_cast<unsigned>(sh_);
            const auto stop=std::min(boundary,end);
            for (int x=0;x<dw_;++x) totals_[static_cast<std::size_t>(x)].add(horizontal_[static_cast<std::size_t>(x)],stop-pos);
            pos=stop;
            if (pos==boundary) {
                auto* row=output_.data()+static_cast<std::size_t>(row_)*static_cast<std::size_t>(dw_);
                const auto area=static_cast<std::uint64_t>(sw_)*static_cast<unsigned>(sh_);
                for (int x=0;x<dw_;++x) row[x]=totals_[static_cast<std::size_t>(x)].pixel(area);
                std::fill(totals_.begin(),totals_.end(),Sum{}); ++row_;
            }
        }
    }
    // Reject incomplete source sequences rather than using a partially initialized preview.
    void finish() const {
        if (next_!=sh_ || ((sw_!=dw_ || sh_!=dh_) && row_!=dh_)) throw std::logic_error("Incomplete area overview");
    }
private:
    // Accumulate exact premultiplied channel numerators for a rational box integral.
    struct Sum {
        std::uint64_t a=0,r=0,g=0,b=0;
        void add(std::uint32_t p,std::uint64_t w) noexcept {
            const auto aw=static_cast<std::uint64_t>(p>>24U)*w;
            a+=aw; r+=((p>>16U)&255U)*aw; g+=((p>>8U)&255U)*aw; b+=(p&255U)*aw;
        }
        void add(const Sum& s,std::uint64_t w) noexcept { a+=s.a*w; r+=s.r*w; g+=s.g*w; b+=s.b*w; }
        // Round alpha and unpremultiplied channels once at the output boundary.
        [[nodiscard]] std::uint32_t pixel(std::uint64_t area) const noexcept {
            if (a==0) return 0;
            const auto alpha=static_cast<std::uint32_t>((a+area/2U)/area);
            if (alpha==0U) return 0;
            return (alpha<<24U)|(static_cast<std::uint32_t>((r+a/2U)/a)<<16U)|
                (static_cast<std::uint32_t>((g+a/2U)/a)<<8U)|static_cast<std::uint32_t>((b+a/2U)/a);
        }
    };
    int sw_,sh_,dw_,dh_,next_=0,row_=0;
    std::span<std::uint32_t> output_;
    std::vector<Sum> horizontal_,totals_;
};

} // namespace cs
