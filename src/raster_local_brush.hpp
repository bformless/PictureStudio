#pragma once

#include "raster.hpp"
#include "raster_clone_brush.hpp"
#include "pressure_response.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

namespace cs {

// Pixel-center footprint shapes with independently adjustable dimensions.
enum class LocalTip { Ellipse, Rectangle, Diamond };
// Color-only blending preserves destination alpha; erasing changes alpha only.
enum class LocalMode { Erase, Average, Center, Smear };
// Snapshot a local brush in image pixels; hardness and strength are percentages.
struct LocalBrushSettings {
    LocalTip tip=LocalTip::Ellipse;
    int width=5,height=5;
    unsigned hardness=100,strength=100;
    int sample_radius=3;
    LocalMode mode=LocalMode::Average;
};
// Validate before allocating or modifying raster data.
inline void validate_local_brush(const LocalBrushSettings& s) {
    if (s.width<1 || s.width>128 || s.height<1 || s.height>128 || s.hardness>100 ||
        s.strength>100 || s.sample_radius<0 || s.sample_radius>128 ||
        static_cast<unsigned>(s.tip)>static_cast<unsigned>(LocalTip::Diamond) ||
        static_cast<unsigned>(s.mode)>static_cast<unsigned>(LocalMode::Smear))
        throw std::invalid_argument("Invalid local brush settings");
}
// Give each eraser shape a separate session profile.
enum class EraserProfile { Round, Rectangle, Ellipse, Diamond, Horizontal, Vertical, Pixel, Count };
// Default tip dimensions are independent and editable for each profile.
[[nodiscard]] inline LocalBrushSettings eraser_profile_defaults(EraserProfile p) {
    LocalBrushSettings s{LocalTip::Ellipse,15,15,100,100,0,LocalMode::Erase};
    switch (p) {
        case EraserProfile::Round:break;
        case EraserProfile::Rectangle:s.tip=LocalTip::Rectangle;s.width=21;s.height=15;break;
        case EraserProfile::Ellipse:s.width=21;s.height=9;break;
        case EraserProfile::Diamond:s.tip=LocalTip::Diamond;break;
        case EraserProfile::Horizontal:s.tip=LocalTip::Rectangle;s.width=31;s.height=1;break;
        case EraserProfile::Vertical:s.tip=LocalTip::Rectangle;s.width=1;s.height=31;break;
        case EraserProfile::Pixel:s.width=1;s.height=1;break;
        case EraserProfile::Count:throw std::invalid_argument("Invalid eraser profile");
        default:throw std::invalid_argument("Invalid eraser profile");
    }
    return s;
}
// Sample one alpha-weighted RGB mean from a clipped disk before writing a dab.
// Hidden RGB of transparent pixels contributes no weight; no opaque sample is nullopt.
[[nodiscard]] inline std::optional<Pixel> local_disk_color(TiledImage& image,Point p,int radius) {
    if (radius<0 || radius>128 || p.x<-max_dimension || p.x>max_dimension || p.y<-max_dimension || p.y>max_dimension)
        throw std::invalid_argument("Invalid local sample disk");
    std::uint64_t alpha=0,red=0,green=0,blue=0;
    const int first_y=std::max(0,p.y-radius),last_y=std::min(image.height()-1,p.y+radius);
    for (int y=first_y;y<=last_y;++y) {
        const int dy=y-p.y;
        const int half=static_cast<int>(std::sqrt(static_cast<double>(radius*radius-dy*dy)));
        int x=std::max(0,p.x-half);
        const int end=std::min(image.width(),p.x+half+1);
        const int ty=y/tile_side;
        const auto row=static_cast<std::size_t>(y%tile_side)*tile_side;
        while (x<end) {
            const int tx=x/tile_side;
            const int local=x%tile_side;
            const int count=std::min(end-x,tile_side-local);
            if (image.has_written_tile(tx,ty)) {
                // Consume each tile span before another cache access can invalidate it.
                const auto& tile=image.tile(tx,ty);
                for (int i=0;i<count;++i) {
                    const Pixel c=tile[row+static_cast<std::size_t>(local+i)];
                    const unsigned a=c>>24U;
                    alpha+=a;red+=a*((c>>16U)&255U);green+=a*((c>>8U)&255U);blue+=a*(c&255U);
                }
            }
            x+=count;
        }
    }
    if (!alpha) return {};
    return rgba(static_cast<unsigned>((red+alpha/2U)/alpha),static_cast<unsigned>((green+alpha/2U)/alpha),
        static_cast<unsigned>((blue+alpha/2U)/alpha),255U);
}

// Sample an immutable canvas-space snapshot; clipped transparent pixels have zero weight.
[[nodiscard]] inline std::optional<Pixel> local_disk_color(const CloneSource& source,Point p,int radius) {
    if (radius<0 || radius>128 || p.x<-max_dimension || p.x>max_dimension || p.y<-max_dimension || p.y>max_dimension)
        throw std::invalid_argument("Invalid local sample disk");
    const auto area=source.area();
    std::uint64_t alpha=0,red=0,green=0,blue=0;
    for (int y=std::max(area.y,p.y-radius);y<=std::min(area.y+area.h-1,p.y+radius);++y) {
        const int dy=y-p.y;
        const int half=static_cast<int>(std::sqrt(static_cast<double>(radius*radius-dy*dy)));
        for (int x=std::max(area.x,p.x-half);x<=std::min(area.x+area.w-1,p.x+half);++x) {
            const Pixel c=source.canvas_pixel(x,y);const unsigned a=c>>24U;
            alpha+=a;red+=a*((c>>16U)&255U);green+=a*((c>>8U)&255U);blue+=a*(c&255U);
        }
    }
    if (!alpha) return {};
    return rgba(static_cast<unsigned>((red+alpha/2U)/alpha),static_cast<unsigned>((green+alpha/2U)/alpha),
        static_cast<unsigned>((blue+alpha/2U)/alpha),255U);
}

// Sample the currently visible composite before a dab, reusing one tile buffer.
// No output pixel is written until the entire disk has been reduced.
[[nodiscard]] inline std::optional<Pixel> local_disk_color(Document& document,Point p,int radius,Tile& scratch) {
    if (radius<0 || radius>128 || p.x<-max_dimension || p.x>max_dimension || p.y<-max_dimension || p.y>max_dimension)
        throw std::invalid_argument("Invalid composite sample disk");
    const int left=std::max(0,p.x-radius),right=std::min(document.width()-1,p.x+radius);
    const int top=std::max(0,p.y-radius),bottom=std::min(document.height()-1,p.y+radius);
    if (left>right || top>bottom) return {};
    std::uint64_t alpha=0,red=0,green=0,blue=0;
    for (int ty=top/tile_side;ty<=bottom/tile_side;++ty) for (int tx=left/tile_side;tx<=right/tile_side;++tx) {
        document.render_tile(tx,ty,scratch);
        const int x0=tx*tile_side,y0=ty*tile_side;
        for (int y=std::max(top,y0);y<=std::min(bottom,y0+tile_side-1);++y) {
            const int dy=y-p.y,half=static_cast<int>(std::sqrt(static_cast<double>(radius*radius-dy*dy)));
            const auto row=static_cast<std::size_t>(y-y0)*tile_side;
            for (int x=std::max({left,x0,p.x-half});x<=std::min({right,x0+tile_side-1,p.x+half});++x) {
                const Pixel c=scratch[row+static_cast<std::size_t>(x-x0)];const unsigned a=c>>24U;
                alpha+=a;red+=a*((c>>16U)&255U);green+=a*((c>>8U)&255U);blue+=a*(c&255U);
            }
        }
    }
    if (!alpha) return {};
    return rgba(static_cast<unsigned>((red+alpha/2U)/alpha),static_cast<unsigned>((green+alpha/2U)/alpha),
        static_cast<unsigned>((blue+alpha/2U)/alpha),255U);
}

// Keep precomputed footprint and spacing state for a bounded, undoable gesture.
class LocalBrushStroke {
public:
    static constexpr std::size_t work_limit=64U*1024U*1024U;
    // Build the discrete coverage mask once, before the first image modification.
    LocalBrushStroke(LocalBrushSettings settings,Point start,std::optional<PressureResponse> response={},CloneSourcePtr source={},Document* composite=nullptr)
        :settings_(settings),last_(start),response_(response),source_(std::move(source)),composite_(composite) {
        validate_local_brush(settings_);validate_point(start);if (response_) response_->validate();
        if ((source_ || composite_) && settings_.mode==LocalMode::Erase) throw std::invalid_argument("Eraser does not use a sample source");
        if (source_ && composite_) throw std::invalid_argument("Conflicting local sample sources");
        if (composite_ && composite_->active_layer().kind()!=LayerKind::Raster) throw std::invalid_argument("Composite smudge requires an active raster layer");
        const int lx=(settings.width-1)/2,ly=(settings.height-1)/2;
        taps_.reserve(static_cast<std::size_t>(settings.width)*static_cast<std::size_t>(settings.height));
        for (int y=0;y<settings.height;++y) for (int x=0;x<settings.width;++x) {
            const unsigned coverage=tip_coverage(settings,x,y);
            if (coverage) taps_.push_back({x-lx,y-ly,coverage});
        }
        // Every pen pixel is visited; larger tips use overlapping integer dabs.
        const int nominal=std::min(settings.width,settings.height);
        // Reserve a conservative fixed phase for the smallest possible pen footprint.
        const int minimum=response_?pressure_extent(nominal,response_->diameter.minimum):nominal;
        spacing_=std::max(1,minimum/4);
        const int radius=settings.mode==LocalMode::Center?0:settings.sample_radius;
        const auto sample_side=static_cast<std::size_t>(2*radius+1);
        const auto footprint=response_?static_cast<std::size_t>(settings.width)*static_cast<std::size_t>(settings.height):taps_.size();
        cost_=std::max<std::size_t>(1,footprint+(settings.mode==LocalMode::Erase?0U:sample_side*sample_side));
        if (composite_) {
            // Charge a conservative full tile per layer for every possibly touched tile.
            const auto side=(sample_side+tile_side-2U)/tile_side+1U;
            const auto tile_cost=side*side*tile_pixels;
            if (composite_->layer_count()>(work_limit-cost_)/tile_cost)
                throw std::length_error("Composite smudge exceeds gesture budget");
            layer_count_=composite_->layer_count();cost_+=tile_cost*layer_count_;
            scratch_=std::make_unique<Tile>();
        }
    }
    // Apply one initial dab, or pick up the first directional sample without painting.
    void begin(TiledImage& image,Painter& painter,double pressure=1) {
        if (started_) throw std::logic_error("Local brush already started");
        validate_brush_pressure(pressure);validate_source(image);
        dab(image,painter,last_,pressure);last_pressure_=pressure;started_=true;used_=cost_;until_=spacing_;
    }
    // Preserve spacing across mouse events; reject an over-budget segment before writing it.
    [[nodiscard]] bool advance(TiledImage& image,Painter& painter,Point next,double pressure=1) {
        if (!started_) throw std::logic_error("Local brush not started");
        validate_point(next);validate_brush_pressure(pressure);validate_source(image);
        const int dx=std::abs(next.x-last_.x),dy=std::abs(next.y-last_.y),steps=std::max(dx,dy);
        const auto count=steps<until_?0U:static_cast<std::size_t>(1+(steps-until_)/spacing_);
        if (count>(work_limit-used_)/cost_) return false;
        if (!steps) {last_pressure_=pressure;return true;}
        Point p=last_;
        const int sx=p.x<next.x?1:-1,sy=p.y<next.y?1:-1;
        int error=dx-dy,i=0;
        while (p.x!=next.x || p.y!=next.y) {
            const int twice=2*error;
            if (twice>-dy) {error-=dy;p.x+=sx;}
            if (twice<dx) {error+=dx;p.y+=sy;}
            ++i;
            if (--until_==0) {
                const double sample=response_?std::lerp(last_pressure_,pressure,static_cast<double>(i)/steps):1.0;
                dab(image,painter,p,sample);until_=spacing_;used_+=cost_;
            }
        }
        last_=next;last_pressure_=pressure;
        return true;
    }
    // Paint the final partial-spacing endpoint at most once if budget permits.
    [[nodiscard]] bool finish(TiledImage& image,Painter& painter) {
        if (!started_) throw std::logic_error("Local brush not started");
        validate_source(image);
        if (until_==spacing_) return true;
        if (cost_>work_limit-used_) return false;
        dab(image,painter,last_,last_pressure_);until_=spacing_;used_+=cost_;return true;
    }
    // Bound the dirty tile region by the actual maximum tip extent.
    [[nodiscard]] int diameter() const noexcept {return std::max(settings_.width,settings_.height);}
private:
    // Store only nonzero coverage at a checked offset from the integer anchor.
    struct Tap {int x,y;unsigned coverage;};
    LocalBrushSettings settings_;
    Point last_;
    std::optional<PressureResponse> response_;
    CloneSourcePtr source_;
    Document* composite_=nullptr; // Borrowed for the gesture; owner must outlive the stroke.
    std::unique_ptr<Tile> scratch_;
    std::size_t layer_count_=0;
    double last_pressure_=1;
    std::vector<Tap> taps_;
    std::optional<Pixel> carried_;
    int spacing_=1,until_=1;
    std::size_t cost_=1,used_=0;
    bool started_=false;
    // Round the radial feather exactly at byte thresholds, including half-way cases.
    // Squared normalized distances share a denominator <= 128^4; the largest
    // threshold product is below 2^60. No floating-point boundary decisions.
    [[nodiscard]] static unsigned tip_coverage(const LocalBrushSettings& s,int x,int y) noexcept {
        if (!s.strength) return 0;
        const auto w=static_cast<std::uint64_t>(s.width),h=static_cast<std::uint64_t>(s.height);
        const auto dx=static_cast<std::uint64_t>(std::abs(2*x+1-s.width))*h;
        const auto dy=static_cast<std::uint64_t>(std::abs(2*y+1-s.height))*w;
        const std::uint64_t den=w*h*w*h;
        const std::uint64_t axis=s.tip==LocalTip::Diamond?dx+dy:std::max(dx,dy);
        const std::uint64_t num=s.tip==LocalTip::Ellipse?dx*dx+dy*dy:axis*axis;
        if (num>den) return 0;
        const unsigned maximum=(255U*s.strength+50U)/100U;
        if (s.hardness==100 || num*10000U<=den*s.hardness*s.hardness) return maximum;
        const std::uint64_t scale=510U*s.strength;
        unsigned lo=0,hi=maximum;
        while (lo<hi) {
            const unsigned mid=lo+(hi-lo+1U)/2U;
            const std::uint64_t deduction=(2U*mid-1U)*(100U-s.hardness);
            if (deduction<=scale) {
                const auto threshold=scale-deduction;
                if (num*scale*scale<=den*threshold*threshold) {lo=mid;continue;}
            }
            hi=mid-1U;
        }
        return lo;
    }
    // Enforce bounded signed arithmetic before a path walk or sampling operation.
    static void validate_point(Point p) {
        if (p.x<-max_dimension || p.x>max_dimension || p.y<-max_dimension || p.y>max_dimension)
            throw std::invalid_argument("Local brush coordinate outside supported range");
    }
    // Reject a changed destination or layer count before writing the next segment.
    void validate_source(TiledImage& image) const {
        if (composite_ && (composite_->layer_count()!=layer_count_ || composite_->active_layer().kind()!=LayerKind::Raster ||
            &composite_->active_layer().image()!=&image)) throw std::invalid_argument("Composite smudge destination changed during gesture");
    }
    // Read one stable color before any writes; directional smear uses the previous sample.
    void dab(TiledImage& image,Painter& painter,Point p,double pressure) {
        if (!settings_.strength || (!response_ && taps_.empty())) return;
        std::optional<Pixel> target;
        if (settings_.mode!=LocalMode::Erase) {
            const int radius=settings_.mode==LocalMode::Center?0:settings_.sample_radius;
            const auto sampled=source_?local_disk_color(*source_,p,radius):composite_?local_disk_color(*composite_,p,radius,*scratch_):local_disk_color(image,p,radius);
            if (settings_.mode==LocalMode::Smear) {target=carried_;carried_=sampled;}
            else target=sampled;
            if (!target) return;
        }
        const double factor=response_?response_->diameter.at(pressure):1.0;
        const double opacity=response_?response_->opacity.at(pressure):1.0;
        if (factor==0 || opacity==0) return;
        const int width=pressure_extent(settings_.width,factor),height=pressure_extent(settings_.height,factor);
        const Pixel color=target.value_or(0U);const bool preserve=settings_.mode!=LocalMode::Erase;
        if (width==settings_.width && height==settings_.height) {
            for (const auto& tap:taps_) painter.replace(p.x+tap.x,p.y+tap.y,color,pressure_coverage(tap.coverage,opacity),preserve);
            return;
        }
        // Recompute only the smaller footprint; use the established discrete coverage law.
        auto scaled=settings_;scaled.width=width;scaled.height=height;
        const int lx=(width-1)/2,ly=(height-1)/2;
        for (int y=0;y<height;++y) for (int x=0;x<width;++x) {
            const unsigned coverage=pressure_coverage(tip_coverage(scaled,x,y),opacity);
            if (coverage) painter.replace(p.x+x-lx,p.y+y-ly,color,coverage,preserve);
        }
    }
};

} // namespace cs
