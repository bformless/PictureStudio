#pragma once

#include "raster.hpp"
#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <span>
#include <set>
#include <tuple>
#include <stdexcept>

namespace cs {

// Combine coverage using fuzzy-set union, difference and intersection.
enum class MaskCombine { Replace, Add, Subtract, Intersect };
enum class MaskFilter { Feather, Expand, Contract };

// Return the union of two clipped nonempty rectangles.
[[nodiscard]] inline Rect mask_union(Rect a, Rect b) noexcept {
    if (a.w<=0 || a.h<=0) return b;
    if (b.w<=0 || b.h<=0) return a;
    const int x=std::min(a.x,b.x),y=std::min(a.y,b.y);
    return {x,y,std::max(a.x+a.w,b.x+b.w)-x,std::max(a.y+a.h,b.y+b.h)-y};
}

// Intersect validated half-open regions, returning an empty rectangle when disjoint.
[[nodiscard]] inline Rect intersect_mask_rect(Rect a,Rect b) noexcept {
    const int x=std::max(a.x,b.x),y=std::max(a.y,b.y);
    return {x,y,std::max(0,std::min(a.x+a.w,b.x+b.w)-x),std::max(0,std::min(a.y+a.h,b.y+b.h)-y)};
}

// Immutable after publication: a hard rectangle or sparse 256-square coverage tiles.
class PixelSelection {
public:
    using Block=std::array<std::uint8_t,tile_pixels>;
    using Blocks=std::map<std::uint32_t,std::shared_ptr<const Block>>;
    static constexpr std::uint64_t work_limit=64'000'000;
    static constexpr std::size_t block_limit=2048; // 128 MiB of coverage, plus map overhead.

    // A reference beyond the first copy costs one bounded map entry.
    static constexpr std::size_t grid_side=(max_dimension+tile_side-1)/tile_side;
    static constexpr std::size_t grid_limit=grid_side*grid_side;
    // Charge 128 bytes per additional reference in 64 KiB accounting units.
    [[nodiscard]] static constexpr std::size_t storage_cost(std::size_t slots,std::size_t unique) noexcept {
        return unique+(slots-unique+511U)/512U;
    }
    // Return the immutable payload and repeated-reference charge for history and layers.
    [[nodiscard]] std::size_t storage_blocks() const noexcept {return storage_cost(blocks_.size(),unique_);}
    // Create a compact hard rectangle (including an explicitly empty mask).
    PixelSelection(int w,int h,Rect r={}):w_(w),h_(h) {
        if (!valid_image_dimensions(w,h)) throw std::invalid_argument("Invalid mask dimensions");
        bounds_=clip_rect(r,w,h);
        if (bounds_.w==0 || bounds_.h==0) bounds_={};
    }
    [[nodiscard]] int width() const noexcept { return w_; } // Canvas width.
    [[nodiscard]] int height() const noexcept { return h_; } // Canvas height.
    [[nodiscard]] Rect bounds() const noexcept { return bounds_; } // Tight nonzero bounds.
    [[nodiscard]] bool rectangular() const noexcept { return rectangular_; } // Hard rectangle representation.
    [[nodiscard]] const Blocks& blocks() const noexcept { return blocks_; } // Borrow immutable tile records.
    [[nodiscard]] bool empty() const noexcept { return bounds_.w==0; } // No editable pixels.
    // Borrow one sparse coverage tile, or null when it has no selected pixels.
    [[nodiscard]] const Block* coverage_tile(int tx,int ty) const noexcept {
        if (tx<0 || ty<0 || tx>=(w_+tile_side-1)/tile_side || ty>=(h_+tile_side-1)/tile_side) return nullptr;
        const auto it=blocks_.find(key(tx,ty));return it==blocks_.end()?nullptr:it->second.get();
    }

    // Read one coverage byte; outside the canvas and bounds is protected.
    [[nodiscard]] unsigned at(int x,int y) const noexcept {
        if (x<0 || y<0 || x>=w_ || y>=h_ || x<bounds_.x || y<bounds_.y || x>=bounds_.x+bounds_.w || y>=bounds_.y+bounds_.h) return 0;
        if (rectangular_) return 255;
        const auto it=blocks_.find(key(x/tile_side,y/tile_side));
        return it==blocks_.end()?0U:(*it->second)[static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)];
    }
    // Encode tile coordinates independently of the image dimensions.
    [[nodiscard]] static std::uint32_t key(int tx,int ty) noexcept {
        return (static_cast<std::uint32_t>(ty)<<16U)|static_cast<std::uint32_t>(tx);
    }
    // Validate a bounded dense work region before allocating scratch storage.
    static void check_work(Rect r) {
        if (r.w<0 || r.h<0 || static_cast<std::uint64_t>(r.w)*static_cast<unsigned>(r.h)>work_limit)
            throw std::length_error("Selection operation exceeds 64 million pixels; use a smaller region");
    }
    // Generate nonzero tiles only, with tight bounds and rectangle canonicalization.
    template<class Sample>
    [[nodiscard]] static PixelSelection generate(int w,int h,Rect region,Sample sample,std::stop_token stop={}) {
        if (stop.stop_requested()) throw std::runtime_error("Selection cancelled");
        PixelSelection result(w,h); region=clip_rect(region,w,h); check_work(region);
        if (region.w==0 || region.h==0) return result;
        result.rectangular_=false;
        std::uint64_t full=0,nonzero=0;
        for (int ty=region.y/tile_side;ty<=(region.y+region.h-1)/tile_side;++ty) {
            for (int tx=region.x/tile_side;tx<=(region.x+region.w-1)/tile_side;++tx) {
                if (stop.stop_requested()) throw std::runtime_error("Selection cancelled");
                auto block=std::make_shared<Block>(); bool used=false;
                const int x0=std::max(region.x,tx*tile_side),x1=std::min(region.x+region.w,(tx+1)*tile_side);
                const int y0=std::max(region.y,ty*tile_side),y1=std::min(region.y+region.h,(ty+1)*tile_side);
                int left=x1,top=y1,right=x0,bottom=y0;
                for (int y=y0;y<y1;++y) for (int x=x0;x<x1;++x) {
                    const unsigned v=sample(x,y);
                    if (v>255) throw std::invalid_argument("Invalid selection coverage");
                    if (!v) continue;
                    (*block)[static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)]=static_cast<std::uint8_t>(v);
                    used=true; ++nonzero; full+=v==255;
                    left=std::min(left,x);top=std::min(top,y);right=std::max(right,x+1);bottom=std::max(bottom,y+1);
                }
                if (used) {
                    if (result.blocks_.size()>=block_limit) throw std::length_error("Selection tile budget exceeded");
                    result.blocks_.emplace(key(tx,ty),std::move(block));
                    result.bounds_=mask_union(result.bounds_,{left,top,right-left,bottom-top});
                }
            }
        }
        if (full==nonzero && nonzero==static_cast<std::uint64_t>(result.bounds_.w)*static_cast<unsigned>(result.bounds_.h)) {
            result.blocks_.clear();result.rectangular_=true;
        }
        result.unique_=result.blocks_.size();
        return result;
    }
    // Load checked sparse blocks; reject padding, empty records and malformed coordinates.
    [[nodiscard]] static PixelSelection from_blocks(int w,int h,Blocks blocks,std::stop_token stop={}) {
        if (stop.stop_requested()) throw std::runtime_error("Selection cancelled");
        PixelSelection result(w,h); result.rectangular_=false;
        if (blocks.size()>grid_limit) throw std::length_error("Selection grid exceeds canvas limit");
        // Summarize each immutable payload once, then validate every placement including padding.
        struct Summary {Rect box{};std::uint64_t full=0,nonzero=0;};
        std::map<const Block*,Summary> summaries;
        std::uint64_t full=0,nonzero=0;
        for (const auto& [id,block]:blocks) {
            if (stop.stop_requested()) throw std::runtime_error("Selection cancelled");
            const int ox=static_cast<int>(id&65535U)*tile_side,oy=static_cast<int>(id>>16U)*tile_side;
            if (!block || ox>=w || oy>=h) throw std::invalid_argument("Invalid mask tile");
            auto [entry,fresh]=summaries.try_emplace(block.get());
            auto& data=entry->second;
            if (fresh) {
                if (storage_cost(blocks.size(),summaries.size())>block_limit)
                    throw std::length_error("Selection tile budget exceeded");
                int l=tile_side,t=tile_side,r=0,b=0;
                for (int y=0;y<tile_side;++y) for (int x=0;x<tile_side;++x) {
                    const unsigned coverage=(*block)[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)];
                    if (!coverage) continue;
                    ++data.nonzero;data.full+=coverage==255;
                    l=std::min(l,x);t=std::min(t,y);r=std::max(r,x+1);b=std::max(b,y+1);
                }
                if (!data.nonzero) throw std::invalid_argument("Empty selection tile");
                data.box={l,t,r-l,b-t};
            }
            auto box=data.box;box.x+=ox;box.y+=oy;
            if (box.x+box.w>w || box.y+box.h>h) throw std::invalid_argument("Nonzero selection padding");
            full+=data.full;nonzero+=data.nonzero;
            result.bounds_=mask_union(result.bounds_,box);
        }
        if (full==nonzero && nonzero==static_cast<std::uint64_t>(result.bounds_.w)*static_cast<unsigned>(result.bounds_.h)) result.rectangular_=true;
        else {result.unique_=summaries.size();result.blocks_=std::move(blocks);}
        return result;
    }
private:
    int w_,h_;
    Rect bounds_{};
    bool rectangular_=true;
    Blocks blocks_;
    std::size_t unique_=0;
};
using SelectionPtr=std::shared_ptr<const PixelSelection>;

// Accumulate sparse raster-derived coverage, sharing equal constant tiles including clipped edges.
class CoverageTiles {
public:
    // Consume a nonempty tile with zero padding and a known valid extent.
    void add(std::uint32_t id,std::shared_ptr<PixelSelection::Block> tile,int w,int h) {
        if (!tile || w<1 || h<1 || w>tile_side || h>tile_side || blocks_.size()>=PixelSelection::grid_limit)
            throw std::invalid_argument("Invalid coverage tile extent");
        const auto value=tile->front();
        bool uniform=value!=0;
        for (int y=0;y<tile_side && uniform;++y) {
            const auto row=tile->data()+static_cast<std::size_t>(y)*tile_side;
            const int width=y<h?w:0;
            // Do not discard invalid padding during normalization.
            uniform=std::all_of(row,row+width,[value](auto v){return v==value;}) &&
                std::all_of(row+width,row+tile_side,[](auto v){return v==0;});
        }
        std::shared_ptr<const PixelSelection::Block> payload=std::move(tile);
        if (uniform) {
            const auto [it,inserted]=constants_.try_emplace(std::tuple{w,h,value},payload);
            payload=it->second;unique_+=inserted;
        } else ++unique_;
        if (PixelSelection::storage_cost(blocks_.size()+1U,unique_)>PixelSelection::block_limit)
            throw std::length_error("Coverage payload exceeds mask storage budget");
        if (!blocks_.emplace(id,std::move(payload)).second) throw std::invalid_argument("Repeated coverage tile");
    }
    // Publish only after validating the complete mask.
    [[nodiscard]] PixelSelection finish(int w,int h,std::stop_token stop) && {
        return PixelSelection::from_blocks(w,h,std::move(blocks_),stop);
    }
private:
    PixelSelection::Blocks blocks_;
    std::map<std::tuple<int,int,unsigned>,std::shared_ptr<const PixelSelection::Block>> constants_;
    std::size_t unique_=0;
};

// Translate or crop an irregular mask. A fixed offset samples at most four source tiles per output tile.
[[nodiscard]] inline PixelSelection place_selection_mask(const PixelSelection& src,int dx,int dy,int w,int h,std::stop_token stop={}) {
    if (stop.stop_requested()) throw std::runtime_error("Mask placement cancelled");
    if (!valid_image_dimensions(w,h) || dx<-max_dimension || dx>max_dimension || dy<-max_dimension || dy>max_dimension)
        throw std::invalid_argument("Invalid mask placement");
    if (!dx && !dy && w==src.width() && h==src.height()) return src;
    const auto b=src.bounds();const auto region=clip_rect({b.x+dx,b.y+dy,b.w,b.h},w,h);
    if (src.rectangular() || !region.w || !region.h) return PixelSelection(w,h,region);
    using Payload=std::shared_ptr<const PixelSelection::Block>;
    using Parts=std::array<Payload,4>;
    std::map<std::tuple<Parts,int,int>,Payload> memo;
    PixelSelection::Blocks output;std::size_t unique=0;
    const int offset_x=(((-dx)%tile_side)+tile_side)%tile_side,offset_y=(((-dy)%tile_side)+tile_side)%tile_side;
    for (int ty=region.y/tile_side;ty<=(region.y+region.h-1)/tile_side;++ty) {
        for (int tx=region.x/tile_side;tx<=(region.x+region.w-1)/tile_side;++tx) {
            if (stop.stop_requested()) throw std::runtime_error("Mask placement cancelled");
            const int sx=(tx*tile_side-dx-offset_x)/tile_side,sy=(ty*tile_side-dy-offset_y)/tile_side;
            const int cw=std::min(tile_side,w-tx*tile_side),ch=std::min(tile_side,h-ty*tile_side);
            Parts input{};
            for (int j=0;j<=1;++j) for (int i=0;i<=1;++i) {
                if (sx+i<0 || sy+j<0 || i*tile_side>=cw+offset_x || j*tile_side>=ch+offset_y) continue;
                const auto it=src.blocks().find(PixelSelection::key(sx+i,sy+j));
                if (it!=src.blocks().end()) input[static_cast<std::size_t>(2*j+i)]=it->second;
            }
            if (input==Parts{}) continue;
            auto [entry,fresh]=memo.try_emplace(std::tuple{input,cw,ch});
            if (fresh) {
                if (memo.size()>4U*PixelSelection::block_limit) throw std::length_error("Mask placement work budget exceeded");
                auto block=std::make_shared<PixelSelection::Block>();bool any=false;
                for (int y=0;y<ch;++y) for (int x=0;x<cw;) {
                    const int u=x+offset_x,v=y+offset_y,n=std::min(cw-x,tile_side-u%tile_side);
                    const auto& part=input[static_cast<std::size_t>(2*(v/tile_side)+u/tile_side)];
                    if (part) {
                        const auto row=part->data()+static_cast<std::size_t>(v%tile_side)*tile_side+u%tile_side;
                        std::copy_n(row,n,block->data()+static_cast<std::size_t>(y)*tile_side+x);
                        // Ignore all-zero slices of an otherwise occupied tile.
                        if (!any) any=std::any_of(row,row+n,[](auto value){return value!=0;});
                    }
                    x+=n;
                }
                if (any) {entry->second=std::move(block);++unique;}
            }
            if (entry->second) {
                if (PixelSelection::storage_cost(output.size()+1U,unique)>PixelSelection::block_limit)
                    throw std::length_error("Mask placement storage budget exceeded");
                output.emplace_hint(output.end(),PixelSelection::key(tx,ty),entry->second);
            }
        }
    }
    return PixelSelection::from_blocks(w,h,std::move(output),stop);
}
// Crop a selection without changing the coverage of retained samples.
[[nodiscard]] inline PixelSelection crop_selection_mask(const PixelSelection& mask,Rect crop,std::stop_token stop={}) {
    const auto checked=clip_rect(crop,mask.width(),mask.height());
    if (checked.x!=crop.x || checked.y!=crop.y || checked.w!=crop.w || checked.h!=crop.h || crop.w<1 || crop.h<1)
        throw std::invalid_argument("Invalid selection crop");
    return place_selection_mask(mask,-crop.x,-crop.y,crop.w,crop.h,stop);
}

// Scale straight alpha by coverage, preserving opaque endpoint bytes exactly.
[[nodiscard]] inline Pixel covered_pixel(Pixel p,unsigned c) noexcept {
    if (c==255U) return p;
    if (c==0U) return 0;
    const unsigned a=((p>>24U)*c+127U)/255U;
    return a?(p&0x00ffffffU)|(a<<24U):0U;
}
// Interpolate the before/after premultiplied samples without altering protected endpoints.
[[nodiscard]] inline Pixel masked_mix(Pixel before,Pixel after,unsigned c) noexcept {
    if (!c || before==after) return before;
    if (c==255U) return after;
    const unsigned u=(before>>24U)*(255U-c),v=(after>>24U)*c,a=u+v;
    if (!a || (a+127U)/255U==0U) return 0;
    // Return a rounded straight-alpha channel.
    const auto channel=[&](unsigned shift) noexcept {return ((((before>>shift)&255U)*u+((after>>shift)&255U)*v+a/2U)/a);};
    return rgba(channel(16),channel(8),channel(0),(a+127U)/255U);
}

// Rasterize an ellipse by a deterministic 4x4 subpixel coverage grid.
[[nodiscard]] inline PixelSelection ellipse_selection(int w,int h,Rect r,bool aa=true,std::stop_token stop={}) {
    if (r.w<=0 || r.h<=0) return PixelSelection(w,h);
    const double rx=r.w*0.5,ry=r.h*0.5,cx=r.x+rx,cy=r.y+ry;
    // Count covered subpixel centers, with optional hard center sampling.
    return PixelSelection::generate(w,h,r,[=](int x,int y) {
        const int n=aa?4:1;unsigned count=0;
        if (aa) {
            const double dx=std::abs(x+0.5-cx),dy=std::abs(y+0.5-cy);
            const double far_x=(dx+0.375)/rx,far_y=(dy+0.375)/ry;
            if (far_x*far_x+far_y*far_y<1.0-1e-12) return 255U;
            const double near_x=std::max(0.0,dx-0.375)/rx,near_y=std::max(0.0,dy-0.375)/ry;
            if (near_x*near_x+near_y*near_y>1.0+1e-12) return 0U;
        }
        for (int j=0;j<n;++j) for (int i=0;i<n;++i) {
            const double dx=(x+(i+0.5)/n-cx)/rx,dy=(y+(j+0.5)/n-cy)/ry;
            count+=dx*dx+dy*dy<=1.0;
        }
        return (count*255U+static_cast<unsigned>(n*n/2))/static_cast<unsigned>(n*n);
    },stop);
}
// Rasterize a closed even-odd polygon using sorted scanline crossings and 4x4 coverage.
[[nodiscard]] inline PixelSelection polygon_selection(int w,int h,std::span<const Point> points,bool aa=true,std::stop_token stop={}) {
    if (points.size()<3 || points.size()>8192) throw std::invalid_argument("Lasso requires 3 to 8192 vertices");
    int l=w,t=h,r=0,b=0;
    for (Point p:points) {
        if (p.x < -max_dimension || p.x>2*max_dimension || p.y < -max_dimension || p.y>2*max_dimension)
            throw std::invalid_argument("Lasso coordinate out of range");
        l=std::min(l,p.x);t=std::min(t,p.y);r=std::max(r,p.x+1);b=std::max(b,p.y+1);
    }
    const Rect box=clip_rect({l,t,r-l,b-t},w,h);PixelSelection::check_work(box);
    const int n=aa?4:1;
    if (static_cast<std::uint64_t>(box.h)*points.size()*static_cast<unsigned>(n)>64'000'000ULL)
        throw std::length_error("Lasso edge work budget exceeded");
    std::vector<std::uint8_t> counts(static_cast<std::size_t>(box.w)*box.h);
    std::vector<int> crossings;crossings.reserve(points.size());
    for (int y=box.y;y<box.y+box.h;++y) for (int sub=0;sub<n;++sub) {
        if (stop.stop_requested()) throw std::runtime_error("Lasso cancelled");
        crossings.clear();const std::int64_t sy=2LL*(y*n+sub)+1;
        for (std::size_t i=0,j=points.size()-1;i<points.size();j=i++) {
            Point a=points[j],bpoint=points[i];
            if (a.y>bpoint.y) std::swap(a,bpoint);
            const std::int64_t ay=n*(2LL*a.y+1),by=n*(2LL*bpoint.y+1);
            if (sy<ay || sy>=by) continue;
            // Solve the rational crossing for the first sample on its right, without floating-point ties.
            const std::int64_t dy=by-ay,ax=n*(2LL*a.x+1),bx=n*(2LL*bpoint.x+1);
            const std::int64_t numerator=ax*dy+(sy-ay)*(bx-ax)-dy,denominator=2*dy;
            crossings.push_back(static_cast<int>(numerator/denominator+(numerator%denominator>0)));
        }
        std::sort(crossings.begin(),crossings.end());
        for (std::size_t i=1;i<crossings.size();i+=2) {
            const int start=std::max(box.x*n,crossings[i-1]);
            const int end=std::min((box.x+box.w)*n,crossings[i]);
            for (int sx=start;sx<end;++sx) ++counts[static_cast<std::size_t>(y-box.y)*box.w+static_cast<std::size_t>(sx/n-box.x)];
        }
    }
    // Convert accumulated subpixel counts into coverage bytes.
    return PixelSelection::generate(w,h,box,[&](int x,int y) {return (static_cast<unsigned>(counts[static_cast<std::size_t>(y-box.y)*box.w+static_cast<std::size_t>(x-box.x)])*255U+static_cast<unsigned>(n*n/2))/static_cast<unsigned>(n*n);},stop);
}
namespace selection_detail {
// Describe a tile by its immutable payload or local hard rectangle, including blank padding.
using TileInput=std::tuple<std::shared_ptr<const PixelSelection::Block>,int,int,int,int>;
// Normalize disjoint rectangles and sparse holes to exactly the same empty tile.
[[nodiscard]] inline TileInput tile_input(const PixelSelection& mask,std::uint32_t id,int x,int y) {
    if (!mask.rectangular()) {
        const auto i=mask.blocks().find(id);
        if (i==mask.blocks().end()) return {};
        return {i->second,0,0,tile_side,tile_side};
    }
    const auto r=intersect_mask_rect(mask.bounds(),{x,y,tile_side,tile_side});
    if (!r.w || !r.h) return {};
    return {nullptr,r.x-x,r.y-y,r.x-x+r.w,r.y-y+r.h};
}
// Resolve one local sample without probing a map inside the pixel loop.
[[nodiscard]] inline unsigned coverage(const TileInput& input,int x,int y,std::size_t offset) noexcept {
    const auto& [block,left,top,right,bottom]=input;
    return block?(*block)[offset]:(x>=left && x<right && y>=top && y<bottom?255U:0U);
}
} // namespace selection_detail
// Combine two masks. Subtraction is min(a, 255-b), not integer alpha subtraction.
[[nodiscard]] inline PixelSelection combine_selection(const PixelSelection& a,const PixelSelection& b,MaskCombine op,std::stop_token stop={}) {
    if (stop.stop_requested()) throw std::runtime_error("Selection combination cancelled");
    if (a.width()!=b.width() || a.height()!=b.height()) throw std::invalid_argument("Selection canvas mismatch");
    if (op==MaskCombine::Replace) return b;
    if (op!=MaskCombine::Add && op!=MaskCombine::Subtract && op!=MaskCombine::Intersect)
        throw std::invalid_argument("Invalid combination mode");
    if (op==MaskCombine::Add && a.empty()) return b;
    if ((op==MaskCombine::Add || op==MaskCombine::Subtract) && b.empty()) return a;
    if (a.empty() || (op==MaskCombine::Intersect && b.empty())) return PixelSelection(a.width(),a.height());
    const Rect ar=a.bounds(),br=b.bounds(),overlap=intersect_mask_rect(ar,br);
    const auto area=[](Rect r) noexcept {return static_cast<std::uint64_t>(r.w)*static_cast<unsigned>(r.h);}; // Count clipped pixels.
    if (op==MaskCombine::Intersect && a.rectangular() && b.rectangular()) return PixelSelection(a.width(),a.height(),overlap);
    if (op==MaskCombine::Intersect && area(overlap)==0) return PixelSelection(a.width(),a.height());
    if (op==MaskCombine::Subtract && area(overlap)==0) return a;
    if (op==MaskCombine::Subtract && b.rectangular() && area(overlap)==area(ar)) return PixelSelection(a.width(),a.height());
    if (op==MaskCombine::Subtract && a.rectangular() && b.rectangular()) {
        // Removing a full-width/height edge strip leaves one compact rectangle.
        if (overlap.x==ar.x && overlap.w==ar.w) {
            if (overlap.y==ar.y) return PixelSelection(a.width(),a.height(),{ar.x,ar.y+overlap.h,ar.w,ar.h-overlap.h});
            if (overlap.y+overlap.h==ar.y+ar.h) return PixelSelection(a.width(),a.height(),{ar.x,ar.y,ar.w,ar.h-overlap.h});
        }
        if (overlap.y==ar.y && overlap.h==ar.h) {
            if (overlap.x==ar.x) return PixelSelection(a.width(),a.height(),{ar.x+overlap.w,ar.y,ar.w-overlap.w,ar.h});
            if (overlap.x+overlap.w==ar.x+ar.w) return PixelSelection(a.width(),a.height(),{ar.x,ar.y,ar.w-overlap.w,ar.h});
        }
    }
    if (op==MaskCombine::Add && a.rectangular() && b.rectangular()) {
        const Rect region=mask_union(ar,br);
        if (area(region)==area(ar)+area(br)-area(overlap)) return PixelSelection(a.width(),a.height(),region);
    }
    if (op==MaskCombine::Add && a.rectangular() && area(overlap)==area(br)) return a;
    if (op==MaskCombine::Add && b.rectangular() && area(overlap)==area(ar)) return b;
    const auto region=op==MaskCombine::Add?mask_union(ar,br):op==MaskCombine::Intersect?overlap:ar;
    using Input=selection_detail::TileInput;
    using Payload=std::shared_ptr<const PixelSelection::Block>;
    std::map<std::pair<Input,Input>,Payload> memo;
    PixelSelection::Blocks blocks;
    std::size_t unique=0;
    for (int ty=region.y/tile_side;ty<=(region.y+region.h-1)/tile_side;++ty) {
        for (int tx=region.x/tile_side;tx<=(region.x+region.w-1)/tile_side;++tx) {
            if (stop.stop_requested()) throw std::runtime_error("Selection combination cancelled");
            const auto id=PixelSelection::key(tx,ty);
            const auto left=selection_detail::tile_input(a,id,tx*tile_side,ty*tile_side);
            const auto right=selection_detail::tile_input(b,id,tx*tile_side,ty*tile_side);
            if ((left==Input{} && (op!=MaskCombine::Add || right==Input{})) ||
                (op==MaskCombine::Intersect && right==Input{})) continue;
            // Equal pairs have identical local output. Count only distinct materialized payloads.
            auto [it,fresh]=memo.try_emplace({left,right});
            if (fresh) {
                if (memo.size()>2U*PixelSelection::block_limit+256U) throw std::length_error("Mask combination work budget exceeded");
                auto block=std::make_shared<PixelSelection::Block>();bool any=false;
                for (int y=0;y<tile_side;++y) for (int x=0;x<tile_side;++x) {
                    const auto i=static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x);
                    const auto u=selection_detail::coverage(left,x,y,i),v=selection_detail::coverage(right,x,y,i);
                    const auto c=op==MaskCombine::Add?std::max(u,v):op==MaskCombine::Subtract?std::min(u,255U-v):std::min(u,v);
                    (*block)[i]=static_cast<std::uint8_t>(c);any|=c!=0;
                }
                if (any) {it->second=std::move(block);++unique;}
            }
            if (it->second) {
                if (PixelSelection::storage_cost(blocks.size()+1U,unique)>PixelSelection::block_limit)
                    throw std::length_error("Selection combination storage budget exceeded");
                blocks.emplace_hint(blocks.end(),id,it->second);
            }
        }
    }
    return PixelSelection::from_blocks(a.width(),a.height(),std::move(blocks),stop);
}
// For 8-bit coverage the complement is exactly the difference from a full selection.
[[nodiscard]] inline PixelSelection invert_selection(const PixelSelection& src,std::stop_token stop={}) {
    const PixelSelection full(src.width(),src.height(),{0,0,src.width(),src.height()});
    return combine_selection(full,src,MaskCombine::Subtract,stop);
}
namespace selection_detail {
// Compute one checked finite mask window, with virtual zero outside its bounds.
// A core at least radius samples from artificial window boundaries is exact.
[[nodiscard]] inline std::vector<std::uint8_t> filter_mask_window(const PixelSelection& src,Rect box,int radius,MaskFilter op,std::stop_token stop) {
    // Three scratch bytes per pixel: exact 16-bit horizontal sums and final 8-bit coverage.
    const std::size_t size=static_cast<std::size_t>(box.w)*box.h;
    std::vector<std::uint16_t> intermediate(size);
    const int window=2*radius+1;
    // Run one sliding sum or monotonic extremum pass over a virtual zero-padded line.
    const auto line=[&](int length,auto get,auto put) {
        std::array<std::pair<int,unsigned>,258> q{};std::size_t head=0,count=0;unsigned sum=0;
        // Index a bounded monotonic queue without allocating per scanline.
        const auto index=[&](std::size_t offset) noexcept {return (head+offset)%q.size();};
        for (int i=-radius;i<length+radius;++i) {
            const unsigned v=(i<0 || i>=length)?0U:get(i);
            if (op==MaskFilter::Feather) {
                sum+=v;const int old=i-window;
                if (old>=0 && old<length) sum-=get(old);
                if (i>=radius) put(i-radius,sum);
            } else {
                while (count && q[head].first<=i-window) {head=index(1);--count;}
                while (count && (op==MaskFilter::Expand?q[index(count-1)].second<=v:q[index(count-1)].second>=v)) --count;
                q[index(count)]={i,v};++count;if (i>=radius) put(i-radius,q[head].second);
            }
        }
    };
    for (int y=0;y<box.h;++y) {
        if (stop.stop_requested()) throw std::runtime_error("Selection filter cancelled");
        const auto row=static_cast<std::size_t>(y)*box.w;
        // Read source coverage; retain exact horizontal sums until vertical integration.
        line(box.w,[&](int x){return src.at(box.x+x,box.y+y);},[&](int x,unsigned v){intermediate[row+static_cast<std::size_t>(x)]=static_cast<std::uint16_t>(v);});
    }
    std::vector<std::uint8_t> output(size);
    const unsigned divisor=static_cast<unsigned>(window*window);
    for (int x=0;x<box.w;++x) {
        if (stop.stop_requested()) throw std::runtime_error("Selection filter cancelled");
        // Integrate the second axis, rounding only once for feathering.
        line(box.h,[&](int y){return static_cast<unsigned>(intermediate[static_cast<std::size_t>(y)*box.w+static_cast<std::size_t>(x)]);},
            [&](int y,unsigned v){output[static_cast<std::size_t>(y)*box.w+static_cast<std::size_t>(x)]=static_cast<std::uint8_t>(op==MaskFilter::Feather?(v+divisor/2U)/divisor:v);});
    }
    return output;
}
// Filter only the bounded neighborhoods of sparse nonzero input tiles.
[[nodiscard]] inline PixelSelection filter_sparse_selection(const PixelSelection& src,int radius,MaskFilter op,std::stop_token stop) {
    // Radius <=128, so a complete 3x3 tile neighborhood determines each output block.
    using Neighbors=std::array<TileInput,9>;
    using Payload=std::shared_ptr<const PixelSelection::Block>;
    std::map<std::tuple<Neighbors,int,int>,Payload> memo;
    PixelSelection::Blocks blocks;std::uint64_t work=0;std::size_t unique=0;
    const auto b=src.bounds();
    const auto area=clip_rect({b.x-radius,b.y-radius,b.w+2*radius,b.h+2*radius},src.width(),src.height());
    for (int ty=area.y/tile_side;ty<=(area.y+area.h-1)/tile_side;++ty) {
        for (int tx=area.x/tile_side;tx<=(area.x+area.w-1)/tile_side;++tx) {
            if (stop.stop_requested()) throw std::runtime_error("Selection filter cancelled");
            Neighbors inputs{};
            for (int j=-1;j<=1;++j) for (int i=-1;i<=1;++i) {
                if (tx+i<0 || ty+j<0) continue;
                inputs[static_cast<std::size_t>(3*(j+1)+i+1)]=tile_input(src,PixelSelection::key(tx+i,ty+j),(tx+i)*tile_side,(ty+j)*tile_side);
            }
            if (inputs==Neighbors{}) continue;
            const auto core=clip_rect({tx*tile_side,ty*tile_side,tile_side,tile_side},src.width(),src.height());
            auto [entry,fresh]=memo.try_emplace(std::tuple{inputs,core.w,core.h});
            if (fresh) {
                const auto halo=clip_rect({core.x-radius,core.y-radius,core.w+2*radius,core.h+2*radius},src.width(),src.height());
                work+=static_cast<std::uint64_t>(halo.w)*static_cast<unsigned>(halo.h);
                if (work>PixelSelection::work_limit) throw std::length_error("Selection filter halo work budget exceeded");
                const auto values=filter_mask_window(src,halo,radius,op,stop);
                auto block=std::make_shared<PixelSelection::Block>();bool any=false;
                for (int y=0;y<core.h;++y) for (int x=0;x<core.w;++x) {
                    const auto v=values[static_cast<std::size_t>(core.y+y-halo.y)*halo.w+static_cast<std::size_t>(core.x+x-halo.x)];
                    (*block)[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)]=v;any|=v!=0;
                }
                if (any) {entry->second=std::move(block);++unique;}
            }
            if (entry->second) {
                if (PixelSelection::storage_cost(blocks.size()+1U,unique)>PixelSelection::block_limit)
                    throw std::length_error("Selection filter storage budget exceeded");
                blocks.emplace_hint(blocks.end(),PixelSelection::key(tx,ty),entry->second);
            }
        }
    }
    return PixelSelection::from_blocks(src.width(),src.height(),std::move(blocks),stop);
}
} // namespace selection_detail
// Apply a separable box feather or square (Chebyshev) morphology with zero outside the canvas.
[[nodiscard]] inline PixelSelection filter_selection(const PixelSelection& src,int radius,MaskFilter op,std::stop_token stop={}) {
    if (stop.stop_requested()) throw std::runtime_error("Selection filter cancelled");
    if (radius<0 || radius>128 || static_cast<unsigned>(op)>static_cast<unsigned>(MaskFilter::Contract)) throw std::invalid_argument("Invalid selection filter or radius (0..128 pixels)");
    if (!radius || src.empty()) return src;
    const Rect b=src.bounds();
    if (src.rectangular() && op!=MaskFilter::Feather) {
        const int d=op==MaskFilter::Expand?radius:-radius;
        return PixelSelection(src.width(),src.height(),{b.x-d,b.y-d,b.w+2*d,b.h+2*d});
    }
    const Rect box=clip_rect({b.x-radius,b.y-radius,b.w+2*radius,b.h+2*radius},src.width(),src.height());
    if (static_cast<std::uint64_t>(box.w)*static_cast<unsigned>(box.h)>PixelSelection::work_limit)
        return selection_detail::filter_sparse_selection(src,radius,op,stop);
    PixelSelection::check_work(box);
    const auto output=selection_detail::filter_mask_window(src,box,radius,op,stop);
    // Pack the final coverage into immutable tiles.
    return PixelSelection::generate(src.width(),src.height(),box,[&](int x,int y){return output[static_cast<std::size_t>(y-box.y)*box.w+static_cast<std::size_t>(x-box.x)];},stop);
}
namespace selection_detail {
// Compare all four channels, ignoring hidden RGB only if both samples are transparent.
[[nodiscard]] inline bool wand_match(Pixel reference,Pixel p,unsigned tolerance) noexcept {
    if ((reference>>24U)==0 && (p>>24U)==0) return true;
    for (unsigned s=0;s<32;s+=8) if (std::abs(static_cast<int>((reference>>s)&255U)-static_cast<int>((p>>s)&255U))>static_cast<int>(tolerance)) return false;
    return true;
}
// Include matching virtual tiles as single connected components; scan only occupied pixels individually.
[[nodiscard]] inline PixelSelection wand_sparse_selection(TiledImage& image,Point seed,Pixel reference,unsigned tolerance,bool contiguous,std::stop_token stop) {
    const int w=image.width(),h=image.height();PixelSelection::Blocks output;std::uint64_t work=0;
    const bool background=wand_match(reference,0,tolerance);
    if (!contiguous) {
        CoverageTiles matching;
        for (const auto t:image.written_tiles()) {
            if (stop.stop_requested()) throw std::runtime_error("Magic Wand cancelled");
            const int cw=std::min(tile_side,w-t.x*tile_side),ch=std::min(tile_side,h-t.y*tile_side);
            // If background matches, store only exceptions and complement after scanning.
            auto block=std::make_shared<PixelSelection::Block>();bool any=false;
            const auto& input=image.tile(t.x,t.y);
            for (int y=0;y<ch;++y) for (int x=0;x<cw;++x) {
                const auto i=static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x);
                if (wand_match(reference,input[i],tolerance)!=background) {(*block)[i]=255;any=true;}
            }
            if (any) matching.add(PixelSelection::key(t.x,t.y),std::move(block),cw,ch);
        }
        auto mask=std::move(matching).finish(w,h,stop);
        if (background) return invert_selection(mask,stop);
        return mask;
    } else {
        // Queue one virtual component per tile and only inspect its four touching edges.
        std::map<std::pair<int,int>,std::shared_ptr<const PixelSelection::Block>> solids;
        std::map<std::uint32_t,std::shared_ptr<PixelSelection::Block>> visited;
        std::deque<std::uint64_t> pending;
        constexpr std::size_t queue_limit=4U*1024U*1024U;
        // Mark before enqueue; the full logical linear index needs more than 32 bits.
        const auto visit=[&](int x,int y) {
            if (!image.contains(x,y)) return;
            const int tx=x/tile_side,ty=y/tile_side;
            const auto id=PixelSelection::key(tx,ty);
            if (!image.has_written_tile(tx,ty)) {
                if (!background || output.contains(id)) return;
                if (pending.size()>=queue_limit) throw std::length_error("Magic Wand frontier budget exceeded");
                const int cw=std::min(tile_side,w-tx*tile_side),ch=std::min(tile_side,h-ty*tile_side);
                auto& solid=solids[{cw,ch}];
                if (!solid) {
                    auto block=std::make_shared<PixelSelection::Block>();
                    for (int row=0;row<ch;++row) std::fill_n(block->data()+static_cast<std::size_t>(row)*tile_side,cw,255U);
                    solid=std::move(block);
                }
                output.emplace(id,solid);pending.push_back(max_pixels+id);return;
            }
            auto it=visited.find(id);
            if (it==visited.end()) {
                if (visited.size()==PixelSelection::block_limit) throw std::length_error("Magic Wand visited tile budget exceeded");
                it=visited.emplace(id,std::make_shared<PixelSelection::Block>()).first;
            }
            auto& flag=(*it->second)[static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)];
            if (flag) return;
            if (++work>PixelSelection::work_limit) throw std::length_error("Magic Wand connected work budget exceeded");
            if ((work&4095U)==0U && stop.stop_requested()) throw std::runtime_error("Magic Wand cancelled");
            if (!wand_match(reference,image.pixel(x,y),tolerance)) {flag=1;return;}
            if (pending.size()==queue_limit) throw std::length_error("Magic Wand frontier budget exceeded");
            flag=255;pending.push_back(static_cast<std::uint64_t>(y)*static_cast<unsigned>(w)+static_cast<unsigned>(x));
        };
        visit(seed.x,seed.y);
        while (!pending.empty()) {
            const auto i=pending.front();pending.pop_front();
            if (i>=max_pixels) {
                if (stop.stop_requested()) throw std::runtime_error("Magic Wand cancelled");
                const auto id=static_cast<std::uint32_t>(i-max_pixels);
                const int ox=static_cast<int>(id&65535U)*tile_side,oy=static_cast<int>(id>>16U)*tile_side;
                // A virtual neighbor needs only one seed. Real neighbors may have separated entry points.
                const auto edge=[&](int x,int y,int dx,int dy) {
                    if (!image.contains(x,y)) return;
                    const int n=image.has_written_tile(x/tile_side,y/tile_side)?tile_side:1;
                    for (int k=0;k<n;++k) visit(x+dx*k,y+dy*k);
                };
                edge(ox-1,oy,0,1);edge(ox+tile_side,oy,0,1);edge(ox,oy-1,1,0);edge(ox,oy+tile_side,1,0);
                continue;
            }
            const int x=static_cast<int>(i%static_cast<unsigned>(w)),y=static_cast<int>(i/static_cast<unsigned>(w));
            visit(x-1,y);visit(x+1,y);visit(x,y-1);visit(x,y+1);
        }
        for (auto& [id,block]:visited) {
            if (stop.stop_requested()) throw std::runtime_error("Magic Wand cancelled");
            bool any=false;for (auto& v:*block) {v=v==255U?255U:0U;any|=v!=0;}
            if (any) output.emplace(id,std::move(block));
        }
    }
    return PixelSelection::from_blocks(w,h,std::move(output),stop);
}
} // namespace selection_detail
// Select RGBA codes within an inclusive L-infinity threshold of the seed; use 4-connectivity.
[[nodiscard]] inline PixelSelection wand_selection(TiledImage& image,Point seed,unsigned tolerance,bool contiguous,std::stop_token stop={}) {
    if (stop.stop_requested()) throw std::runtime_error("Magic Wand cancelled");
    if (!image.contains(seed.x,seed.y) || tolerance>255U) throw std::invalid_argument("Invalid Magic Wand seed or tolerance");
    const int w=image.width(),h=image.height();const Pixel reference=image.pixel(seed.x,seed.y);
    if (tolerance==255U) return PixelSelection(w,h,{0,0,w,h});
    if (static_cast<std::uint64_t>(w)*static_cast<unsigned>(h)>PixelSelection::work_limit) {
        if (image.written_tiles().empty()) return PixelSelection(w,h,{0,0,w,h});
        return selection_detail::wand_sparse_selection(image,seed,reference,tolerance,contiguous,stop);
    }
    PixelSelection::check_work({0,0,w,h});
    // Use the identical distance rule for dense and sparse routes.
    const auto match=[&](Pixel p) noexcept {return selection_detail::wand_match(reference,p,tolerance);};
    if (!contiguous) return PixelSelection::generate(w,h,{0,0,w,h},[&](int x,int y){return match(image.pixel(x,y))?255U:0U;},stop);
    const auto size=static_cast<std::size_t>(w)*h;std::vector<std::uint8_t> visited(size);
    std::deque<std::uint32_t> pending;
    // Mark every examined coordinate before enqueueing, preventing duplicate visits.
    const auto visit=[&](int x,int y) {
        if (!image.contains(x,y)) return;
        const auto i=static_cast<std::size_t>(y)*w+static_cast<std::size_t>(x);
        if (visited[i]) return;
        if (match(image.pixel(x,y))) {visited[i]=255;pending.push_back(static_cast<std::uint32_t>(i));} else visited[i]=1;
    };
    visit(seed.x,seed.y);std::size_t count=0;
    while (!pending.empty()) {
        if ((count++&4095U)==0U && stop.stop_requested()) throw std::runtime_error("Magic Wand cancelled");
        const auto i=pending.front();pending.pop_front();const int x=static_cast<int>(i%static_cast<unsigned>(w)),y=static_cast<int>(i/static_cast<unsigned>(w));
        visit(x-1,y);visit(x+1,y);visit(x,y-1);visit(x,y+1);
    }
    // Materialize the connected component only.
    return PixelSelection::generate(w,h,{0,0,w,h},[&](int x,int y){return visited[static_cast<std::size_t>(y)*w+static_cast<std::size_t>(x)]==255?255U:0U;},stop);
}

} // namespace cs
