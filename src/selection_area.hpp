#pragma once
#include "selection_ops.hpp"
#include "blur.hpp"
#include "raster_fill.hpp"

namespace cs {

// Distinguish a selection-only gesture from an explicit raster operation.
enum class AreaAction { Select, Erase, Fill, Smooth };
// Preserve the existing five shape indices; append a painted selection.
enum class SelectionShape { rectangle, oval, lasso, polygon, wand, brush };
// Moving pixels requires a deliberately armed raster transform, never a new marquee.
[[nodiscard]] constexpr bool selection_transform_handles(bool armed,bool valid,bool raster,
    SelectionShape shape,AreaAction action,MaskCombine combine) noexcept {
    return armed && valid && raster && shape==SelectionShape::rectangle && action==AreaAction::Select && combine==MaskCombine::Replace;
}
// Snapshot an independent selection or area-edit job before dispatch.
struct SelectionRequest {
    enum class Action { shape, filter, invert, edit, canvas };
    Action action=Action::shape;
    SelectionShape shape=SelectionShape::rectangle;
    MaskCombine combine=MaskCombine::Replace;
    MaskFilter filter=MaskFilter::Feather;
    Rect region{};
    Point seed{};
    std::vector<Point> points;
    unsigned tolerance=24;
    int radius=4;
    bool aa=true,contiguous=true;
    AreaAction edit=AreaAction::Select;
    int brush_diameter=1;
};

// Geometry, inversion and feathering use only canvas dimensions and the immutable mask.
[[nodiscard]] constexpr bool selection_requires_raster(const SelectionRequest& request) noexcept {
    return request.edit!=AreaAction::Select || request.action==SelectionRequest::Action::edit || request.action==SelectionRequest::Action::canvas ||
        (request.action==SelectionRequest::Action::shape && request.shape==SelectionShape::wand);
}

// Paint a hard round selection with continuous integer dabs and sparse coverage.
[[nodiscard]] inline PixelSelection painted_selection(int w,int h,std::span<const Point> points,
    int diameter,std::stop_token stop={}) {
    if (!valid_image_dimensions(w,h)) throw std::invalid_argument("Invalid selection brush canvas");
    if (points.empty() || points.size()>8192U || diameter<1 || diameter>128)
        throw std::invalid_argument("Invalid selection brush gesture");
    std::uint64_t steps=1;
    for (std::size_t i=0;i<points.size();++i) {
        const auto p=points[i];
        if (p.x<-max_dimension || p.y<-max_dimension || p.x>2*max_dimension || p.y>2*max_dimension)
            throw std::invalid_argument("Selection brush coordinate out of range");
        if (i) steps+=static_cast<unsigned>(std::max(std::abs(p.x-points[i-1].x),std::abs(p.y-points[i-1].y)));
    }
    if (steps*static_cast<unsigned>(diameter)*static_cast<unsigned>(diameter)>PixelSelection::work_limit)
        throw std::length_error("Selection brush work budget exceeded; use shorter strokes");
    if (stop.stop_requested()) throw std::runtime_error("Selection brush cancelled");
    // Precompute inclusive horizontal spans at the same integer anchors as the local brush.
    std::vector<std::pair<int,int>> spans;spans.reserve(static_cast<std::size_t>(diameter));
    const int anchor=(diameter-1)/2;
    for (int y=0;y<diameter;++y) {
        int left=diameter,right=-1;
        for (int x=0;x<diameter;++x) {
            const int dx=2*x+1-diameter,dy=2*y+1-diameter;
            if (dx*dx+dy*dy<=diameter*diameter) {left=std::min(left,x);right=x;}
        }
        spans.emplace_back(left-anchor,right-anchor);
    }
    std::map<std::uint32_t,std::shared_ptr<PixelSelection::Block>> blocks;
    // Mark one bounded stamp; each span is split at tile boundaries.
    const auto dab=[&](Point p) {
        if (stop.stop_requested()) throw std::runtime_error("Selection brush cancelled");
        for (int j=0;j<diameter;++j) {
            const int y=p.y+j-anchor;
            if (y<0 || y>=h) continue;
            const auto [left,right]=spans[static_cast<std::size_t>(j)];
            int x=std::max(0,p.x+left);const int end=std::min(w,p.x+right+1);
            while (x<end) {
                const auto key=PixelSelection::key(x/tile_side,y/tile_side);
                auto it=blocks.find(key);
                if (it==blocks.end()) {
                    if (blocks.size()>=PixelSelection::block_limit) throw std::length_error("Selection brush tile budget exceeded");
                    it=blocks.emplace(key,std::make_shared<PixelSelection::Block>()).first;
                }
                const int count=std::min(end-x,tile_side-x%tile_side);
                const auto offset=static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side);
                std::fill_n(it->second->data()+offset,count,std::uint8_t{255});x+=count;
            }
        }
    };
    Point p=points.front();dab(p);
    for (std::size_t i=1;i<points.size();++i) {
        const auto end=points[i];const int dx=std::abs(end.x-p.x),dy=std::abs(end.y-p.y);
        const int sx=p.x<end.x?1:-1,sy=p.y<end.y?1:-1;int error=dx-dy;
        while (p.x!=end.x || p.y!=end.y) {
            const int twice=2*error;
            if (twice>-dy) {error-=dy;p.x+=sx;}
            if (twice<dx) {error+=dx;p.y+=sy;}
            dab(p);
        }
    }
    PixelSelection::Blocks result;
    for (auto& [key,block]:blocks) result.emplace(key,std::move(block));
    return PixelSelection::from_blocks(w,h,std::move(result));
}

// Blend selection coverage onto opaque display RGB, never into document pixels.
[[nodiscard]] constexpr Pixel selection_tint(Pixel rgb,unsigned coverage) noexcept {
    const unsigned a=(std::min(coverage,255U)*96U+127U)/255U;
    // Cyan-blue highlight, at most 96/255 opacity, in encoded display RGB.
    const auto channel=[&](unsigned shift,unsigned target) constexpr noexcept {
        return ((((rgb>>shift)&255U)*(255U-a)+target*a+127U)/255U)<<shift;
    };
    return (rgb&0xff000000U)|channel(16U,0U)|channel(8U,190U)|channel(0U,255U);
}

// Apply source-over fill or color-only Gaussian smoothing through immutable coverage.
// Erase reuses existing alpha splitting; all outputs are independent of source.
[[nodiscard]] inline TiledImage edit_selected_area(TiledImage& source,const PixelSelection& mask,
    AreaAction action,Pixel color=0,double sigma=3.0,unsigned workers=0,std::stop_token stop={},const RasterFill* fill=nullptr) {
    validate_selection_image(source,mask);
    if (stop.stop_requested()) throw std::runtime_error("Area edit cancelled");
    if (mask.empty()) throw std::invalid_argument("Select a nonempty region first");
    if (action==AreaAction::Erase) return split_selected_pixels(source,mask,false,stop);
    if (action!=AreaAction::Fill && action!=AreaAction::Smooth) throw std::invalid_argument("Invalid area action");
    const auto b=mask.bounds();
    std::optional<RasterFillSampler> sampler;
    if (action==AreaAction::Fill && fill) sampler.emplace(*fill,b);
    // Bound the dense fill and local convolution independently of canvas size.
    if (action==AreaAction::Smooth || mask.rectangular()) PixelSelection::check_work(b);
    else if (mask.blocks().size()>PixelSelection::work_limit/tile_pixels)
        throw std::length_error("Area fill tile work budget exceeded");
    Rect halo{};std::optional<TiledImage> blurred;
    if (action==AreaAction::Smooth) {
        if (!std::isfinite(sigma) || sigma<=0.0 || sigma>16.0) throw std::invalid_argument("Invalid smoothing sigma");
        const int radius=static_cast<int>(std::ceil(3.0*sigma));
        halo=clip_rect({b.x-radius,b.y-radius,b.w+2*radius,b.h+2*radius},source.width(),source.height());
        PixelSelection::check_work(halo);
        auto input=crop_raster(source,halo,stop);
        blurred.emplace(blur_image(input,BlurMode::Gaussian,sigma,workers,stop));
    }
    auto result=empty_raster_like(source);
    std::set<std::uint32_t> ids;
    for (const Point t:source.written_tiles()) ids.insert(PixelSelection::key(t.x,t.y));
    // Fill may create pixels in previously virtual tiles; smoothing preserves alpha.
    if (action==AreaAction::Fill && (sampler || (color>>24U)!=0U)) {
        if (mask.rectangular()) {
            for (int ty=b.y/tile_side;ty<=(b.y+b.h-1)/tile_side;++ty)
                for (int tx=b.x/tile_side;tx<=(b.x+b.w-1)/tile_side;++tx) ids.insert(PixelSelection::key(tx,ty));
        } else for (const auto& entry:mask.blocks()) ids.insert(entry.first);
    }
    auto tile=std::make_unique<Tile>();
    for (const auto id:ids) {
        if (stop.stop_requested()) throw std::runtime_error("Area edit cancelled");
        const int tx=static_cast<int>(id&65535U),ty=static_cast<int>(id>>16U);
        const int ox=tx*tile_side,oy=ty*tile_side;
        const bool written=source.has_written_tile(tx,ty);
        const auto region=intersect_mask_rect(b,{ox,oy,std::min(tile_side,source.width()-ox),std::min(tile_side,source.height()-oy)});
        const auto* coverage=mask.rectangular()?nullptr:mask.coverage_tile(tx,ty);
        if (region.w==0 || region.h==0 || (!mask.rectangular() && !coverage) || (action==AreaAction::Fill && !sampler && !(color>>24U))) {
            if (written) result.write_tile(tx,ty,source.tile(tx,ty));
            continue;
        }
        if (written) *tile=source.tile(tx,ty);else tile->fill(0);
        for (int y=region.y;y<region.y+region.h;++y) {
            if (stop.stop_requested()) throw std::runtime_error("Area edit cancelled");
            for (int x=region.x;x<region.x+region.w;++x) {
                const auto index=static_cast<std::size_t>(y-oy)*tile_side+static_cast<std::size_t>(x-ox);
                const unsigned c=coverage?(*coverage)[index]:255U;
                if (!c) continue;
                const Pixel old=(*tile)[index];
                Pixel next=old;
                if (action==AreaAction::Fill) next=source_over(sampler?sampler->at(x,y):color,old);
                else if (old>>24U) {
                    const Pixel sample=blurred->pixel(x-halo.x,y-halo.y);
                    if (sample>>24U) next=(old&0xff000000U)|(sample&0x00ffffffU);
                }
                (*tile)[index]=masked_mix(old,next,c);
            }
        }
        // Keep hidden nonzero RGB as well as visible color.
        if (std::any_of(tile->begin(),tile->end(),[](Pixel p) {return p!=0;})) result.write_tile(tx,ty,*tile);
    }
    if (stop.stop_requested()) throw std::runtime_error("Area edit cancelled");
    return result;
}

// Carry either a selection-only result or an independent image and its affected mask.
struct SelectionOutcome { SelectionPtr mask;std::unique_ptr<TiledImage> image; };

// Resolve the same request for portable tests and the native background worker.
[[nodiscard]] inline SelectionOutcome execute_selection_request(int w,int h,TiledImage* original,const SelectionPtr& current_mask,
    const SelectionRequest& request,Pixel color=0,double sigma=3.0,unsigned workers=0,std::stop_token stop={},const RasterFill* fill=nullptr) {
    if (stop.stop_requested()) throw std::runtime_error("Selection request cancelled");
    if (!valid_image_dimensions(w,h) || (original && (original->width()!=w || original->height()!=h)) ||
        (current_mask && (current_mask->width()!=w || current_mask->height()!=h)))
        throw std::invalid_argument("Selection request canvas mismatch");
    if (selection_requires_raster(request) && !original) throw std::invalid_argument("Area edit or wand requires a raster layer");
    // Guard each raster access locally; shape-only operations may have no raster.
    const auto raster=[original]() -> TiledImage& {
        if (!original) throw std::invalid_argument("Area edit or wand requires a raster layer");
        return *original;
    };
    if (static_cast<unsigned>(request.combine)>static_cast<unsigned>(MaskCombine::Intersect) ||
        static_cast<unsigned>(request.filter)>static_cast<unsigned>(MaskFilter::Contract))
        throw std::invalid_argument("Invalid selection combination or filter");
    const PixelSelection empty(w,h);
    const auto& current=current_mask?*current_mask:empty;
    if (request.edit!=AreaAction::Select && request.action!=SelectionRequest::Action::shape &&
        request.action!=SelectionRequest::Action::edit && request.action!=SelectionRequest::Action::canvas) throw std::invalid_argument("Area edit requires a shape or current mask");
    SelectionOutcome outcome;
    if (request.action==SelectionRequest::Action::canvas) {
        if (current_mask || request.edit!=AreaAction::Fill) throw std::invalid_argument("Canvas fill requires no active selection");
        const PixelSelection full(w,h,{0,0,w,h});
        outcome.image=std::make_unique<TiledImage>(edit_selected_area(raster(),full,request.edit,color,sigma,workers,stop,fill));
        return outcome;
    }
    if (request.action==SelectionRequest::Action::edit) {
        if (!current_mask || current.empty() || request.edit==AreaAction::Select)
            throw std::invalid_argument("Area edit requires a nonempty selection and action");
        outcome.mask=current_mask;
    } else {
        PixelSelection selected(w,h);
        switch (request.action) {
            case SelectionRequest::Action::invert:
                if (current_mask) selected=invert_selection(current,stop);
                break;
            case SelectionRequest::Action::filter:
                selected=filter_selection(current,request.radius,request.filter,stop);break;
            case SelectionRequest::Action::shape:
                switch (request.shape) {
                    case SelectionShape::rectangle:selected=PixelSelection(w,h,request.region);break;
                    case SelectionShape::oval:selected=ellipse_selection(w,h,request.region,request.aa,stop);break;
                    case SelectionShape::wand:selected=wand_selection(raster(),request.seed,request.tolerance,request.contiguous,stop);break;
                    case SelectionShape::brush:selected=painted_selection(w,h,request.points,request.brush_diameter,stop);break;
                    case SelectionShape::lasso:case SelectionShape::polygon:selected=polygon_selection(w,h,request.points,request.aa,stop);break;
                    default:throw std::invalid_argument("Unknown selection shape");
                }
                // Direct area modes explicitly replace the old mask, never apply to a previous union.
                selected=combine_selection(current,selected,request.edit==AreaAction::Select?request.combine:MaskCombine::Replace,stop);
                break;
            default:throw std::invalid_argument("Unknown selection request");
        }
        outcome.mask=std::make_shared<PixelSelection>(std::move(selected));
    }
    if (request.edit!=AreaAction::Select)
        outcome.image=std::make_unique<TiledImage>(edit_selected_area(raster(),*outcome.mask,request.edit,color,sigma,workers,stop,fill));
    if (stop.stop_requested()) throw std::runtime_error("Selection request cancelled");
    return outcome;
}

// Retain the raster convenience overload for callers that already own the source.
[[nodiscard]] inline SelectionOutcome execute_selection_request(TiledImage& original,const SelectionPtr& current_mask,
    const SelectionRequest& request,Pixel color=0,double sigma=3.0,unsigned workers=0,std::stop_token stop={},const RasterFill* fill=nullptr) {
    return execute_selection_request(original.width(),original.height(),&original,current_mask,request,color,sigma,workers,stop,fill);
}

} // namespace cs
