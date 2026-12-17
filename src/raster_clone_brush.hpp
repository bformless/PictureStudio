#pragma once

#include "document.hpp"
#include "pressure_response.hpp"
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

namespace cs {
// Immutable raster or visible-composite source, independent of future edits.
class CloneSource {
public:
    static constexpr std::size_t sample_limit=4U*1024U*1024U;
    static constexpr std::size_t composite_tile_limit=128U;
    static constexpr std::size_t composite_layer_tile_limit=512U;
    // Capture raw active-layer pixels; skip unwritten tiles without faulting them in.
    CloneSource(TiledImage& image,Rect area):CloneSource(image.width(),image.height(),area) {
        // Borrow one written tile only until its requested rows have been copied.
        copy_tiles([&](int tx,int ty)->const Tile* {return image.has_written_tile(tx,ty)?&image.tile(tx,ty):nullptr;});
    }
    // Capture the visible rendered document, including vector layers, masks and effects.
    CloneSource(Document& document,Rect area):CloneSource(document.width(),document.height(),area) {
        const auto nx=static_cast<std::size_t>((area.x+area.w-1)/tile_side-area.x/tile_side+1);
        const auto ny=static_cast<std::size_t>((area.y+area.h-1)/tile_side-area.y/tile_side+1);
        const auto layers=document.layer_count();
        if (nx*ny>composite_tile_limit || (layers && nx*ny>composite_layer_tile_limit/layers))
            throw std::length_error("Composite clone source exceeds tile/layer budget; choose a smaller area");
        auto tile=std::make_unique<Tile>();
        // Reuse a single composite scratch tile and copy it before the next render.
        copy_tiles([&](int tx,int ty)->const Tile* {document.render_tile(tx,ty,*tile);return tile.get();});
    }
    // Address samples relative to the captured center; outside is transparent.
    [[nodiscard]] Pixel relative(int x,int y) const noexcept {
        const auto sx=static_cast<std::int64_t>(x)+area_.w/2,sy=static_cast<std::int64_t>(y)+area_.h/2;
        if (sx<0 || sy<0 || sx>=area_.w || sy>=area_.h) return 0;
        return samples_[static_cast<std::size_t>(sy)*static_cast<std::size_t>(area_.w)+static_cast<std::size_t>(sx)];
    }
    // Return the captured canvas extent; outside samples are transparent.
    [[nodiscard]] Rect area() const noexcept {return area_;}
    // Read one captured canvas pixel without translating the brush origin.
    [[nodiscard]] Pixel canvas_pixel(int x,int y) const noexcept {
        if (x<area_.x || y<area_.y || x>=area_.x+area_.w || y>=area_.y+area_.h) return 0;
        return samples_[static_cast<std::size_t>(y-area_.y)*static_cast<std::size_t>(area_.w)+static_cast<std::size_t>(x-area_.x)];
    }
private:
    Rect area_;
    std::vector<Pixel> samples_;
    // Validate the entire source rectangle and allocation limit before reading any pixels.
    CloneSource(int width,int height,Rect area):area_(area) {
        if (area.x<0 || area.y<0 || area.w<=0 || area.h<=0 || area.x>=width || area.y>=height ||
            area.w>width-area.x || area.h>height-area.y ||
            static_cast<std::size_t>(area.w)>sample_limit/static_cast<std::size_t>(area.h))
            throw std::invalid_argument("Invalid clone source rectangle or sample budget exceeded");
    }
    // Copy checked rows tile-major; no borrowed cache pointer escapes one iteration.
    template<class Read> void copy_tiles(Read&& read) {
        const auto width=static_cast<std::size_t>(area_.w);
        samples_.resize(width*static_cast<std::size_t>(area_.h));
        const int right=area_.x+area_.w,bottom=area_.y+area_.h;
        for(int y=area_.y;y<bottom;) {
            const int ty=y/tile_side,end_y=std::min(bottom,(ty+1)*tile_side);
            for(int x=area_.x;x<right;) {
                const int tx=x/tile_side,end_x=std::min(right,(tx+1)*tile_side);
                if(const auto* tile=read(tx,ty)) {
                    for(int row=y;row<end_y;++row) {
                        const auto in=static_cast<std::size_t>(row%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side);
                        const auto out=static_cast<std::size_t>(row-area_.y)*width+static_cast<std::size_t>(x-area_.x);
                        std::copy_n(tile->data()+in,end_x-x,samples_.data()+out);
                    }
                }
                x=end_x;
            }
            y=end_y;
        }
    }
};
using CloneSourcePtr=std::shared_ptr<const CloneSource>;

// Choose immutable pixels or live pre-dab sampling within the captured rectangle.
enum class CloneSampling {Snapshot,LiveRaster,LiveComposite};

// Translate a source rectangle onto a destination gesture with fixed alignment.
// Live dabs stage all source pixels before the first write to avoid scan-order feedback.
class CloneStroke {
public:
    static constexpr std::size_t sample_budget=64U*1024U*1024U;
    // Validate the fixed source, diameter and opacity before an edit starts.
    CloneStroke(CloneSourcePtr source,Point start,int diameter,unsigned opacity,unsigned hardness=100U,
            std::optional<PressureResponse> response={},std::optional<Point> source_anchor={},
            CloneSampling sampling=CloneSampling::Snapshot,Document* document=nullptr):source_(std::move(source)),start_(start),last_(start),
            source_anchor_(source_anchor.value_or(start)),diameter_(diameter),opacity_(opacity),hardness_(hardness),response_(response),
            sampling_(sampling),document_(document) {
        check_point(start);check_point(source_anchor_);
        if (!source_ || diameter<1 || diameter>256 || opacity>255U || hardness>100U) throw std::invalid_argument("Invalid clone brush settings");
        if (response_) response_->validate();
        const auto d=static_cast<std::size_t>(diameter_);auto cost=d*d;
        if (sampling_!=CloneSampling::Snapshot) {
            if ((sampling_!=CloneSampling::LiveRaster && sampling_!=CloneSampling::LiveComposite) ||
                !document_ || document_->active_layer().kind()!=LayerKind::Raster)
                throw std::invalid_argument("Live clone requires an active raster destination");
            live_image_=&document_->active_layer().image();layer_count_=document_->layer_count();
            live_samples_.resize(d*d);cost+=d*d;
            if (sampling_==CloneSampling::LiveComposite) {
                // A diameter-wide box can span at most this many tiles per axis.
                const auto side=(d+tile_side-2U)/tile_side+1U;
                const auto tile_cost=side*side*tile_pixels;
                if (layer_count_>(sample_budget-cost)/tile_cost)
                    throw std::length_error("Live composite clone exceeds gesture budget");
                cost+=tile_cost*layer_count_;scratch_=std::make_unique<Tile>();
            }
        } else if (document_) throw std::invalid_argument("Snapshot clone cannot borrow a live document");
        limit_=sample_budget/cost;
        if(hardness<100U) {
            // Precompute the quantized soft edge once, before the first edit.
            coverage_.resize(d*d);
            for(int y=0;y<diameter_;++y) for(int x=0;x<diameter_;++x)
                coverage_[static_cast<std::size_t>(y)*d+static_cast<std::size_t>(x)]=soft_coverage(x,y,diameter_,hardness);
        }
    }
    // Stamp the initial point once, then retain a fixed source offset.
    void begin(Painter& painter,double pressure=1) {
        if (started_) throw std::logic_error("Clone stroke already started");
        validate_brush_pressure(pressure);check_target(painter);
        dab(painter,start_,pressure);last_pressure_=pressure;started_=true;count_=1;
    }
    // Advance a bounded Bresenham segment; reject its entire work before any writes.
    [[nodiscard]] bool advance(Painter& painter,Point next,double pressure=1) {
        if (!started_) throw std::logic_error("Clone stroke not started");
        check_point(next);validate_brush_pressure(pressure);check_target(painter);
        Point a=last_;
        const int dx=std::abs(next.x-a.x),dy=std::abs(next.y-a.y);
        const auto n=static_cast<std::size_t>(std::max(dx,dy));
        if (n>limit_-count_) return false;
        const int sx=a.x<next.x?1:-1,sy=a.y<next.y?1:-1;
        int error=dx-dy;std::size_t i=0;
        // Do not stamp a shared endpoint twice when events partition a gesture.
        while (a.x!=next.x || a.y!=next.y) {
            const int twice=2*error;
            if (twice>-dy) {error-=dy;a.x+=sx;}
            if (twice<dx) {error+=dx;a.y+=sy;}
            ++i;
            const double p=response_?std::lerp(last_pressure_,pressure,static_cast<double>(i)/static_cast<double>(n)):1.0;
            dab(painter,a,p);
        }
        count_+=n;last_=next;last_pressure_=pressure;return true;
    }
    // Expose the fixed diameter for cache invalidation.
    [[nodiscard]] int diameter() const noexcept {return diameter_;}
private:
    CloneSourcePtr source_;
    Point start_,last_,source_anchor_;
    int diameter_;
    unsigned opacity_,hardness_;
    std::optional<PressureResponse> response_;
    CloneSampling sampling_;
    Document* document_=nullptr; // Non-owning; document structure must remain stable during the gesture.
    TiledImage* live_image_=nullptr;
    std::size_t layer_count_=0;
    std::vector<Pixel> live_samples_;
    std::unique_ptr<Tile> scratch_;
    double last_pressure_=1;
    std::vector<std::uint8_t> coverage_;
    std::size_t limit_=0,count_=0;
    bool started_=false;
    // Include the editor's bounded off-canvas stroke margin.
    static void check_point(Point p) {
        constexpr int limit=max_dimension+256;
        if (p.x<-256 || p.x>limit || p.y<-256 || p.y>limit)
            throw std::invalid_argument("Clone coordinate outside supported range");
    }
    // Round the linear radial falloff to 8 bits with exact bounded integer comparisons.
    [[nodiscard]] static std::uint8_t soft_coverage(int x,int y,int diameter,unsigned hardness) noexcept {
        const int dx=2*x+1-diameter,dy=2*y+1-diameter;
        const auto num=static_cast<std::uint64_t>(dx*dx+dy*dy),den=static_cast<std::uint64_t>(diameter*diameter);
        if(num>den) return 0;
        if(num*10000U<=den*hardness*hardness) return 255U;
        constexpr std::uint64_t scale=51000U;
        unsigned lo=0,hi=255;
        while(lo<hi) {
            const unsigned mid=lo+(hi-lo+1U)/2U;
            const auto threshold=scale-(2U*mid-1U)*(100U-hardness);
            if(num*scale*scale<=den*threshold*threshold) lo=mid;
            else hi=mid-1U;
        }
        return static_cast<std::uint8_t>(lo);
    }
    // Detect a changed live destination before reading or writing any dab.
    void check_target(const Painter& painter) const {
        if (!document_) return;
        if (document_->layer_count()!=layer_count_ || document_->active_layer().kind()!=LayerKind::Raster ||
            &document_->active_layer().image()!=live_image_ || !painter.targets(document_->active_layer().image()))
            throw std::invalid_argument("Live clone destination changed during gesture");
    }
    // Read a clipped source box tile-major, with no writes until it is complete.
    void sample_live(Point p,int diameter,int lo) {
        const auto area=source_->area();
        const int sx=area.x+area.w/2+p.x-source_anchor_.x-lo;
        const int sy=area.y+area.h/2+p.y-source_anchor_.y-lo;
        const auto d=static_cast<std::size_t>(diameter);
        std::fill_n(live_samples_.begin(),d*d,Pixel{});
        const int left=std::max({sx,area.x,0}),top=std::max({sy,area.y,0});
        const int right=std::min({sx+diameter,area.x+area.w,document_->width()});
        const int bottom=std::min({sy+diameter,area.y+area.h,document_->height()});
        if (left>=right || top>=bottom) return;
        for (int ty=top/tile_side;ty<=(bottom-1)/tile_side;++ty) for (int tx=left/tile_side;tx<=(right-1)/tile_side;++tx) {
            const Tile* tile=nullptr;
            if (scratch_) {document_->render_tile(tx,ty,*scratch_);tile=scratch_.get();}
            else if (live_image_->has_written_tile(tx,ty)) tile=&live_image_->tile(tx,ty);
            if (!tile) continue;
            const int x0=tx*tile_side,y0=ty*tile_side;
            const int x=std::max(left,x0),end=std::min(right,x0+tile_side);
            for (int y=std::max(top,y0);y<std::min(bottom,y0+tile_side);++y) {
                const auto in=static_cast<std::size_t>(y-y0)*tile_side+static_cast<std::size_t>(x-x0);
                const auto out=static_cast<std::size_t>(y-sy)*d+static_cast<std::size_t>(x-sx);
                std::copy_n(tile->data()+in,end-x,live_samples_.data()+out);
            }
        }
    }
    // Apply one source-over dab from an immutable snapshot or a staged live box.
    void dab(Painter& painter,Point p,double pressure) {
        const int diameter=response_?pressure_extent(diameter_,response_->diameter.at(pressure)):diameter_;
        const double opacity=response_?response_->opacity.at(pressure):1.0;
        if (!diameter || opacity==0 || !opacity_) return;
        const int lo=(diameter-1)/2,hi=diameter/2;
        if (document_) sample_live(p,diameter,lo);
        // Doubled pixel-center distances avoid floating-point boundary differences.
        for (int y=-lo;y<=hi;++y) for (int x=-lo;x<=hi;++x) {
            const int dx=2*x-(hi-lo),dy=2*y-(hi-lo);
            if (dx*dx+dy*dy>diameter*diameter) continue;
            const Pixel c=document_?live_samples_[static_cast<std::size_t>(y+lo)*static_cast<std::size_t>(diameter)+static_cast<std::size_t>(x+lo)]:
                source_->relative(p.x-source_anchor_.x+x,p.y-source_anchor_.y+y);
            // Keep the original hard-edge alpha formula; soft edges round once.
            const auto base=(c>>24U)*opacity_;
            unsigned alpha0=(base+127U)/255U;
            if (hardness_<100U) {
                const unsigned coverage=diameter==diameter_?
                    coverage_[static_cast<std::size_t>(y+lo)*static_cast<std::size_t>(diameter)+static_cast<std::size_t>(x+lo)]:
                    soft_coverage(x+lo,y+lo,diameter,hardness_);
                alpha0=(base*coverage+32512U)/65025U;
            }
            const Pixel alpha=pressure_coverage(alpha0,opacity);
            if (alpha) painter.dot(p.x+x,p.y+y,(c&0xffffffU)|(alpha<<24U));
        }
    }
};
} // namespace cs
