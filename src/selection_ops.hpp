#pragma once
#include "selection_mask.hpp"
#include "region_transform.hpp"
#include "layer_appearance.hpp"
#include <set>

namespace cs {
// Check the source/mask coordinate contract before touching any tile.
inline void validate_selection_image(const TiledImage& image,const PixelSelection& mask) {
    if (image.width()!=mask.width() || image.height()!=mask.height()) throw std::invalid_argument("Mask/raster dimensions mismatch");
}
// Recombine the original and a complete candidate raster, preserving every protected byte.
[[nodiscard]] inline TiledImage merge_selected_pixels(TiledImage& original,TiledImage& candidate,const PixelSelection& mask,std::stop_token stop={}) {
    validate_selection_image(original,mask);validate_selection_image(candidate,mask);
    auto result=empty_raster_like(original);const auto bounds=mask.bounds();
    std::set<std::uint32_t> ids;
    for (Point t:original.written_tiles()) ids.insert(PixelSelection::key(t.x,t.y));
    for (Point t:candidate.written_tiles()) ids.insert(PixelSelection::key(t.x,t.y));
    auto tile=std::make_unique<Tile>();auto after=std::make_unique<Tile>();
    for (const auto id:ids) {
        if (stop.stop_requested()) throw std::runtime_error("Masked operation cancelled");
        const int tx=static_cast<int>(id&65535U),ty=static_cast<int>(id>>16U);
        const int ox=tx*tile_side,oy=ty*tile_side;
        const Rect region=intersect_mask_rect(bounds,{ox,oy,std::min(tile_side,original.width()-ox),std::min(tile_side,original.height()-oy)});
        const auto* coverage=mask.rectangular()?nullptr:mask.coverage_tile(tx,ty);
        if (region.w==0 || region.h==0 || (!mask.rectangular() && !coverage)) {
            if (original.has_written_tile(tx,ty)) result.write_tile(tx,ty,original.tile(tx,ty));
            continue;
        }
        if (mask.rectangular() && region.w==std::min(tile_side,original.width()-ox) && region.h==std::min(tile_side,original.height()-oy)) {
            if (candidate.has_written_tile(tx,ty)) result.write_tile(tx,ty,candidate.tile(tx,ty));
            continue;
        }
        if (original.has_written_tile(tx,ty)) *tile=original.tile(tx,ty);else tile->fill(0);
        if (candidate.has_written_tile(tx,ty)) *after=candidate.tile(tx,ty);else after->fill(0);
        for (int y=region.y;y<region.y+region.h;++y) for (int x=region.x;x<region.x+region.w;++x) {
            const auto i=static_cast<std::size_t>(y-oy)*tile_side+static_cast<std::size_t>(x-ox);
            (*tile)[i]=masked_mix((*tile)[i],(*after)[i],coverage?(*coverage)[i]:255U);
        }
        if (std::any_of(tile->begin(),tile->end(),[](Pixel p){return p!=0;})) result.write_tile(tx,ty,*tile);
    }
    return result;
}
// Produce the selected or remaining portion of a raster without touching virtual empty tiles.
[[nodiscard]] inline TiledImage split_selected_pixels(TiledImage& source,const PixelSelection& mask,bool keep_selected,std::stop_token stop={}) {
    validate_selection_image(source,mask);
    auto result=empty_raster_like(source);auto tile=std::make_unique<Tile>();
    for (Point t:source.written_tiles()) {
        if (stop.stop_requested()) throw std::runtime_error("Selection extraction cancelled");
        const int ox=t.x*tile_side,oy=t.y*tile_side;
        const Rect region=intersect_mask_rect(mask.bounds(),{ox,oy,std::min(tile_side,source.width()-ox),std::min(tile_side,source.height()-oy)});
        const auto* coverage=mask.rectangular()?nullptr:mask.coverage_tile(t.x,t.y);
        if (region.w==0 || region.h==0 || (!mask.rectangular() && !coverage)) {
            if (!keep_selected) result.write_tile(t.x,t.y,source.tile(t.x,t.y));
            continue;
        }
        const auto& original=source.tile(t.x,t.y);
        if (mask.rectangular() && region.w==std::min(tile_side,source.width()-ox) && region.h==std::min(tile_side,source.height()-oy)) {
            if (keep_selected) result.write_tile(t.x,t.y,original);
            continue;
        }
        if (keep_selected) tile->fill(0);else *tile=original;
        for (int y=region.y;y<region.y+region.h;++y) for (int x=region.x;x<region.x+region.w;++x) {
            const auto i=static_cast<std::size_t>(y-oy)*tile_side+static_cast<std::size_t>(x-ox);
            const unsigned c=coverage?(*coverage)[i]:255U;
            (*tile)[i]=covered_pixel(original[i],keep_selected?c:255U-c);
        }
        if (std::any_of(tile->begin(),tile->end(),[](Pixel p){return p!=0;})) result.write_tile(t.x,t.y,*tile);
    }
    return result;
}
// Extract into local coordinates, using the existing fast rectangular path when possible.
[[nodiscard]] inline TiledImage copy_selected_pixels(TiledImage& source,const PixelSelection& mask,std::stop_token stop={}) {
    validate_selection_image(source,mask);
    if (mask.empty()) throw std::invalid_argument("No selected pixels");
    const Rect b=mask.bounds();
    TiledImage result(b.w,b.h);result.set_cache_byte_limit(source.resident_byte_limit());
    auto output=std::make_unique<Tile>();
    // Each written source tile intersects at most four translated output tiles.
    for (Point t:source.written_tiles()) {
        if (stop.stop_requested()) throw std::runtime_error("Selection extraction cancelled");
        const int ox=t.x*tile_side,oy=t.y*tile_side;
        const Rect region=intersect_mask_rect(b,{ox,oy,std::min(tile_side,source.width()-ox),std::min(tile_side,source.height()-oy)});
        const auto* coverage=mask.rectangular()?nullptr:mask.coverage_tile(t.x,t.y);
        if (region.w==0 || region.h==0 || (!mask.rectangular() && !coverage)) continue;
        const auto& input=source.tile(t.x,t.y);
        for (int ty=(region.y-b.y)/tile_side;ty<=(region.y+region.h-1-b.y)/tile_side;++ty)
            for (int tx=(region.x-b.x)/tile_side;tx<=(region.x+region.w-1-b.x)/tile_side;++tx) {
                const int dx=b.x+tx*tile_side,dy=b.y+ty*tile_side;
                const Rect part=intersect_mask_rect(region,{dx,dy,tile_side,tile_side});
                if (result.has_written_tile(tx,ty)) *output=result.tile(tx,ty);else output->fill(0);
                bool any=false;
                for (int y=part.y;y<part.y+part.h;++y) for (int x=part.x;x<part.x+part.w;++x) {
                    const auto i=static_cast<std::size_t>(y-oy)*tile_side+static_cast<std::size_t>(x-ox);
                    const auto value=covered_pixel(input[i],coverage?(*coverage)[i]:255U);
                    (*output)[static_cast<std::size_t>(y-dy)*tile_side+static_cast<std::size_t>(x-dx)]=value;any|=value!=0;
                }
                if (any) result.write_tile(tx,ty,*output);
            }
    }
    return result;
}
// Map nonzero raster alpha to selection coverage, without scanning unwritten canvas tiles.
[[nodiscard]] inline PixelSelection alpha_selection(TiledImage& image,std::stop_token stop={}) {
    if (stop.stop_requested()) throw std::runtime_error("Alpha selection cancelled");
    // Fully opaque rectangular tile coverage needs no per-pixel mask allocation.
    // In particular, a large opaque photograph is not limited by the sparse block budget.
    const auto written=image.written_tiles();
    Rect opaque{};std::uint64_t area=0;bool all_opaque=true;
    for (const Point t:written) {
        if (stop.stop_requested()) throw std::runtime_error("Alpha selection cancelled");
        const int ox=t.x*tile_side,oy=t.y*tile_side;
        const int w=std::min(tile_side,image.width()-ox),h=std::min(tile_side,image.height()-oy);
        const auto& input=image.tile(t.x,t.y);
        for (int y=0;y<h && all_opaque;++y) {
            const auto* row=input.data()+static_cast<std::size_t>(y)*tile_side;
            // Test valid pixels only; edge-tile padding does not belong to the canvas.
            all_opaque=std::all_of(row,row+w,[](Pixel value) noexcept {return (value>>24U)==255U;});
        }
        if (!all_opaque) break;
        opaque=mask_union(opaque,{ox,oy,w,h});
        area+=static_cast<std::uint64_t>(w)*static_cast<unsigned>(h);
    }
    if (all_opaque && area==static_cast<std::uint64_t>(opaque.w)*static_cast<unsigned>(opaque.h))
        return PixelSelection(image.width(),image.height(),opaque);
    CoverageTiles blocks;
    for (Point t:written) {
        if (stop.stop_requested()) throw std::runtime_error("Alpha selection cancelled");
        auto block=std::make_shared<PixelSelection::Block>();bool any=false;
        const auto& source=image.tile(t.x,t.y);
        const int w=std::min(tile_side,image.width()-t.x*tile_side),h=std::min(tile_side,image.height()-t.y*tile_side);
        for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
            const auto i=static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x);
            const auto a=source[i]>>24U;(*block)[i]=static_cast<std::uint8_t>(a);any|=a!=0;
        }
        if (any) {
            blocks.add(PixelSelection::key(t.x,t.y),std::move(block),w,h);
        }
    }
    return std::move(blocks).finish(image.width(),image.height(),stop);
}
// Composite a sparse placed image onto an independent destination raster.
inline void composite_selected(TiledImage& destination,TiledImage& source,std::stop_token stop={}) {
    if (destination.width()!=source.width() || destination.height()!=source.height()) throw std::invalid_argument("Composite dimensions mismatch");
    auto scratch=std::make_unique<Tile>();
    for (Point t:source.written_tiles()) {
        if (stop.stop_requested()) throw std::runtime_error("Selection composite cancelled");
        if (destination.has_written_tile(t.x,t.y)) *scratch=destination.tile(t.x,t.y);else scratch->fill(0);
        const auto& input=source.tile(t.x,t.y);bool changed=false;
        for (std::size_t i=0;i<tile_pixels;++i) {
            if (input[i]==0U) continue;
            const auto p=(*scratch)[i]?source_over(input[i],(*scratch)[i]):input[i];changed|=p!=(*scratch)[i];(*scratch)[i]=p;
        }
        if (changed) destination.write_tile(t.x,t.y,*scratch);
    }
}
// Transform both coverage and selected color samples; only the moved content can cover its destination.
struct SelectionTransformResult { TiledImage image;SelectionPtr mask; };
// Move pixels onto an independent canvas with no clipping of their support.
// A null mask moves the complete plane; selected pixels use the established coverage/source-over contract.
[[nodiscard]] inline SelectionTransformResult move_raster_content(TiledImage& source,const SelectionPtr& mask,
    int width,int height,Point origin,Point delta,std::stop_token stop={}) {
    if (!valid_image_dimensions(width,height) || delta.x < -max_dimension || delta.x > max_dimension ||
        delta.y < -max_dimension || delta.y > max_dimension || origin.x<0 || origin.y<0 ||
        origin.x>width-source.width() || origin.y>height-source.height())
        throw std::invalid_argument("Raster displacement outside supported range");
    if (stop.stop_requested()) throw std::runtime_error("Raster move cancelled");
    const Point target{origin.x+delta.x,origin.y+delta.y};
    if (!mask) return {translate_raster(source,width,height,target,stop),{}};
    validate_selection_image(source,*mask);
    if (mask->empty()) throw std::invalid_argument("No selected pixels");
    const auto box=mask->bounds();
    const Rect moved{box.x+target.x,box.y+target.y,box.w,box.h};
    if (moved.x<0 || moved.y<0 || moved.x>width-moved.w || moved.y>height-moved.h)
        throw std::invalid_argument("Raster move would discard selection coverage");
    auto shifted=(!target.x && !target.y && width==source.width() && height==source.height())?mask:
        std::make_shared<const PixelSelection>(translate_layer_mask(*mask,target.x,target.y,width,height,stop));
    if (!delta.x && !delta.y) return {translate_raster(source,width,height,origin,stop),std::move(shifted)};
    if (mask->rectangular() && box.x==0 && box.y==0 && box.w==source.width() && box.h==source.height())
        return {translate_raster(source,width,height,target,stop),std::move(shifted)};
    auto selected=split_selected_pixels(source,*mask,true,stop);
    auto unselected=split_selected_pixels(source,*mask,false,stop);
    auto remaining=translate_raster(unselected,width,height,origin,stop);
    auto placed=translate_raster(selected,width,height,target,stop);
    auto scratch=std::make_unique<Tile>();
    for (const Point tile:placed.written_tiles()) {
        if (stop.stop_requested()) throw std::runtime_error("Raster move cancelled");
        const auto& input=placed.tile(tile.x,tile.y);
        if (remaining.has_written_tile(tile.x,tile.y)) *scratch=remaining.tile(tile.x,tile.y);else scratch->fill(0);
        bool changed=false;
        for (std::size_t i=0;i<tile_pixels;++i) {
            if (!input[i]) continue;
            const Pixel p=!(*scratch)[i]?input[i]:source_over(input[i],(*scratch)[i]);
            changed|=p!=(*scratch)[i];(*scratch)[i]=p;
        }
        if (changed) remaining.write_tile(tile.x,tile.y,*scratch);
    }
    return {std::move(remaining),std::move(shifted)};
}

// Move on the existing canvas, rejecting out-of-bounds samples or coverage.
[[nodiscard]] inline SelectionTransformResult move_raster_content(TiledImage& source,const SelectionPtr& mask,
    Point delta,std::stop_token stop={}) {
    return move_raster_content(source,mask,source.width(),source.height(),{},delta,stop);
}

[[nodiscard]] inline SelectionTransformResult transform_selected_pixels(TiledImage& source,const PixelSelection& mask,Rect target,
    std::stop_token stop={},const std::function<void(unsigned)>& progress={},RegionOrientation orientation=RegionOrientation::Normal) {
    validate_selection_image(source,mask);const auto box=mask.bounds();
    if (mask.empty() || target.w<1 || target.h<1 || target.w>max_dimension || target.h>max_dimension ||
        target.x<-max_dimension || target.x>max_dimension || target.y<-max_dimension || target.y>max_dimension)
        throw std::invalid_argument("Invalid masked transform");
    const Rect visible=clip_rect(target,source.width(),source.height());
    if (visible.w==0 || visible.h==0) throw std::invalid_argument("Masked transform lies outside canvas");
    // A no-op move must preserve soft alpha and hidden RGB exactly.
    if (orientation==RegionOrientation::Normal && target.x==box.x && target.y==box.y && target.w==box.w && target.h==box.h) {
        auto unchanged=empty_raster_like(source);
        for (Point t:source.written_tiles()) {
            if (stop.stop_requested()) throw std::runtime_error("Selection transform cancelled");
            unchanged.write_tile(t.x,t.y,source.tile(t.x,t.y));
        }
        return {std::move(unchanged),std::make_shared<PixelSelection>(mask)};
    }
    if (mask.rectangular()) {
        auto next=std::make_shared<PixelSelection>(source.width(),source.height(),visible);
        return {transform_raster_region(source,box,target,stop,progress,orientation),std::move(next)};
    }
    PixelSelection::check_work(visible);
    auto selected=split_selected_pixels(source,mask,true,stop);
    auto remain=split_selected_pixels(source,mask,false,stop);
    auto placed=transform_raster_region(selected,box,target,stop,progress,orientation);
    composite_selected(remain,placed,stop);
    // Use the same bilinear coordinate convention as transform_raster_region for coverage.
    const auto sample=[&](int x,int y) {
        double u=(static_cast<double>(x-target.x)+0.5)/target.w,v=(static_cast<double>(y-target.y)+0.5)/target.h;
        double su=u,sv=v;
        switch (orientation) {
            case RegionOrientation::Normal: break;
            case RegionOrientation::FlipHorizontal: su=1-u;break;
            case RegionOrientation::FlipVertical: sv=1-v;break;
            case RegionOrientation::RotateClockwise: su=v;sv=1-u;break;
            case RegionOrientation::RotateCounterclockwise: su=1-v;sv=u;break;
            case RegionOrientation::RotateHalfTurn: su=1-u;sv=1-v;break;
        }
        const double sx=std::clamp(box.x+su*box.w-0.5,static_cast<double>(box.x),static_cast<double>(box.x+box.w-1));
        const double sy=std::clamp(box.y+sv*box.h-0.5,static_cast<double>(box.y),static_cast<double>(box.y+box.h-1));
        const int x0=static_cast<int>(std::floor(sx)),y0=static_cast<int>(std::floor(sy));
        const int x1=std::min(x0+1,box.x+box.w-1),y1=std::min(y0+1,box.y+box.h-1);
        const double fx=sx-x0,fy=sy-y0;
        return static_cast<unsigned>(std::lround((1-fy)*((1-fx)*mask.at(x0,y0)+fx*mask.at(x1,y0))+fy*((1-fx)*mask.at(x0,y1)+fx*mask.at(x1,y1))));
    };
    auto next=std::make_shared<PixelSelection>(PixelSelection::generate(source.width(),source.height(),visible,sample,stop));
    return {std::move(remain),std::move(next)};
}
// Apply coverage to a local export tile; out-of-region padding stays transparent.
inline void mask_region_tile(Tile& tile,Rect region,int tx,int ty,const PixelSelection& mask) noexcept {
    const int ox=region.x+tx*tile_side,oy=region.y+ty*tile_side;
    const int w=std::min(tile_side,region.x+region.w-ox),h=std::min(tile_side,region.y+region.h-oy);
    for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
        auto& p=tile[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)];p=covered_pixel(p,mask.at(ox+x,oy+y));
    }
}
} // namespace cs
