#include "document_ops.hpp"
#include "selection_ops.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

namespace cs {
namespace {

enum class Op { Crop, Resize, MirrorX, MirrorY, Rotate, RotateCCW, RotateHalf };

struct Transform {
    Op op;
    int old_width;
    int old_height;
    int new_width;
    int new_height;
    Rect crop_bounds{};

    // Round bounded coordinates without overflowing a narrow integral conversion.
    [[nodiscard]] static int bounded_round(double value) noexcept {
        constexpr double limit = 300000.0;
        return static_cast<int>(std::lround(std::clamp(value, -limit, limit)));
    }

    // Transform one point in a pixel-center discrete coordinate system.
    [[nodiscard]] Point point(Point p) const noexcept {
        switch (op) {
            case Op::Crop: return {p.x - crop_bounds.x, p.y - crop_bounds.y};
            case Op::Resize: return {bounded_round(static_cast<double>(p.x) * new_width / old_width),
                                     bounded_round(static_cast<double>(p.y) * new_height / old_height)};
            case Op::MirrorX: return {old_width - 1 - p.x, p.y};
            case Op::MirrorY: return {p.x, old_height - 1 - p.y};
            case Op::Rotate: return {old_height - 1 - p.y, p.x};
            case Op::RotateCCW:return {p.y,old_width-1-p.x};
            case Op::RotateHalf:return {old_width-1-p.x,old_height-1-p.y};
        }
        return p;
    }

    // Map half-open rectangle edges rather than pixel centers for exact dimensions.
    [[nodiscard]] Rect rectangle(Rect r) const noexcept {
        switch (op) {
            case Op::Crop: return {r.x - crop_bounds.x, r.y - crop_bounds.y, r.w, r.h};
            case Op::Resize: {
                const auto round = [](double v) noexcept { return bounded_round(v); };
                const int x = round(static_cast<double>(r.x) * new_width / old_width);
                const int y = round(static_cast<double>(r.y) * new_height / old_height);
                return {x, y, std::max(1, round(static_cast<double>(r.x + r.w) * new_width / old_width) - x),
                        std::max(1, round(static_cast<double>(r.y + r.h) * new_height / old_height) - y)};
            }
            case Op::MirrorX: return {old_width - r.x - r.w, r.y, r.w, r.h};
            case Op::MirrorY: return {r.x, old_height - r.y - r.h, r.w, r.h};
            case Op::Rotate: return {old_height - r.y - r.h, r.x, r.h, r.w};
            case Op::RotateCCW:return {r.y,old_width-r.x-r.w,r.h,r.w};
            case Op::RotateHalf:return {old_width-r.x-r.w,old_height-r.y-r.h,r.w,r.h};
        }
        return r;
    }
};

// Apply pixel-plane operations without holding a second full raster in RAM.
[[nodiscard]] std::unique_ptr<TiledImage> raster_transform(TiledImage& source, const Transform& transform,
                                                            std::stop_token stop,
                                                            const std::function<void(unsigned)>& progress,
                                                            ResizeSettings settings) {
    switch (transform.op) {
        case Op::Crop: return std::make_unique<TiledImage>(crop_raster(source, transform.crop_bounds, stop));
        case Op::Resize: return std::make_unique<TiledImage>(resize_quality(source,
            transform.new_width, transform.new_height, settings, stop, progress));
        case Op::MirrorX: return std::make_unique<TiledImage>(mirror(source, true, stop));
        case Op::MirrorY: return std::make_unique<TiledImage>(mirror(source, false, stop));
        case Op::Rotate: return std::make_unique<TiledImage>(rotate_clockwise(source, stop));
        case Op::RotateCCW:return std::make_unique<TiledImage>(rotate_orthogonal(source,QuarterTurn::Counterclockwise,stop));
        case Op::RotateHalf:return std::make_unique<TiledImage>(rotate_orthogonal(source,QuarterTurn::HalfTurn,stop));
    }
    throw std::logic_error("Unknown document transform");
}

// Compose glyph orientation with one geometric mirror or rotation.
void transform_orientation(Graphic& object, Op op) noexcept {
    const auto [a, b, c, d] = object.orientation;
    switch (op) {
        case Op::MirrorX: object.orientation = {static_cast<std::int8_t>(-a), static_cast<std::int8_t>(-b), c, d}; break;
        case Op::MirrorY: object.orientation = {a, b, static_cast<std::int8_t>(-c), static_cast<std::int8_t>(-d)}; break;
        case Op::Rotate: object.orientation = {static_cast<std::int8_t>(-c), static_cast<std::int8_t>(-d), a, b}; break;
        case Op::RotateCCW:object.orientation={c,d,static_cast<std::int8_t>(-a),static_cast<std::int8_t>(-b)};break;
        case Op::RotateHalf:object.orientation={static_cast<std::int8_t>(-a),static_cast<std::int8_t>(-b),static_cast<std::int8_t>(-c),static_cast<std::int8_t>(-d)};break;
        default: break;
    }
}

// Map continuous edge coordinates (pixel centers are half-integers).
[[nodiscard]] VectorAffine canvas_map(const Transform& t) noexcept {
    switch (t.op) {
        case Op::Crop:return {1,0,0,1,-static_cast<double>(t.crop_bounds.x),-static_cast<double>(t.crop_bounds.y)};
        case Op::Resize:return {static_cast<double>(t.new_width)/t.old_width,0,0,static_cast<double>(t.new_height)/t.old_height,0,0};
        case Op::MirrorX:return {-1,0,0,1,static_cast<double>(t.old_width),0};
        case Op::MirrorY:return {1,0,0,-1,0,static_cast<double>(t.old_height)};
        case Op::Rotate:return {0,1,-1,0,static_cast<double>(t.old_height),0};
        case Op::RotateCCW:return {0,-1,1,0,0,static_cast<double>(t.old_width)};
        case Op::RotateHalf:return {-1,0,0,-1,static_cast<double>(t.old_width),static_cast<double>(t.old_height)};
    }
    return {};
}
// Transform a shape, its endpoints, stroke width and text orientation together.
[[nodiscard]] Graphic transform_graphic(Graphic object, const Transform& t) {
    if (object.kind==GraphicKind::Group && !object.live_text) {
        std::vector<Graphic> children=*object.children;
        for (auto& child:children) child=transform_graphic(std::move(child),t);
        auto mapped=group_graphic(std::exchange(children,{}));
        object.bounds=mapped.bounds;object.children=std::move(mapped.children);
        map_object_mask(object,canvas_map(t),true);validate_graphic(object);return object;
    }
    if (object.geometry || object.children) return affine_graphic(std::move(object),canvas_map(t),t.op==Op::Resize,true);
    map_object_mask(object,canvas_map(t),true);
    object.bounds = t.rectangle(object.bounds);
    object.start = t.point(object.start);
    object.end = t.point(object.end);
    for (auto& p : object.path_nodes) p = t.point(p);
    if (t.op == Op::Resize) {
        const double scale = std::min(static_cast<double>(t.new_width) / t.old_width,
                                      static_cast<double>(t.new_height) / t.old_height);
        object.stroke_width = std::clamp(static_cast<int>(std::lround(object.stroke_width * scale)), 1, 256);
        object.font_pixels = std::clamp(static_cast<int>(std::lround(object.font_pixels * scale / 7.0)) * 7, 7, 280);
    }
    transform_orientation(object, t.op);
    if (object.fill_mode==FillMode::Horizontal || object.fill_mode==FillMode::Vertical) {
        const bool horizontal=object.fill_mode==FillMode::Horizontal;
        if ((t.op==Op::MirrorX && horizontal) || (t.op==Op::MirrorY && !horizontal) || t.op==Op::RotateHalf ||
            (t.op==Op::Rotate && !horizontal) || (t.op==Op::RotateCCW && horizontal))
            std::swap(object.fill,object.fill_end);
        if (t.op==Op::Rotate || t.op==Op::RotateCCW)
            object.fill_mode=horizontal?FillMode::Vertical:FillMode::Horizontal;
    }
    if (object.kind == GraphicKind::Line || object.kind == GraphicKind::Path ||
        object.kind == GraphicKind::Bezier) {
        const auto& list = object.path_nodes;
        int x0 = object.start.x, x1 = object.end.x;
        int y0 = object.start.y, y1 = object.end.y;
        if (object.kind == GraphicKind::Path || object.kind == GraphicKind::Bezier) {
            x0 = x1 = list.front().x;
            y0 = y1 = list.front().y;
            for (const auto p : list) {
                x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
                y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
            }
        }
        object.bounds = {std::min(x0, x1), std::min(y0, y1), std::abs(x1 - x0) + 1, std::abs(y1 - y0) + 1};
    } else if (object.kind == GraphicKind::Text) {
        const int raw_width = static_cast<int>(text_length(object.text)) * 6 * (object.font_pixels / 7);
        const int raw_height = (object.font_pixels / 7) * 7;
        const int width = object.orientation[0] != 0 ? raw_width : raw_height;
        const int height = object.orientation[2] != 0 ? raw_width : raw_height;
        object.bounds.w = width;
        object.bounds.h = height;
    }
    validate_graphic(object);
    return object;
}

// Map the selection to the new canvas; resize samples coverage bilinearly.
[[nodiscard]] SelectionPtr transform_canvas_selection(const SelectionPtr& mask,const Transform& t,std::stop_token stop) {
    if (!mask) return {};
    if (t.op==Op::Crop) return std::make_shared<PixelSelection>(crop_selection_mask(*mask,t.crop_bounds,stop));
    if (mask->empty()) return std::make_shared<PixelSelection>(t.new_width,t.new_height);
    const Rect b=mask->bounds();
    Rect target=t.rectangle(b);
    if (t.op==Op::Resize) {
        const int x=static_cast<int>(std::floor(static_cast<double>(b.x)*t.new_width/t.old_width));
        const int y=static_cast<int>(std::floor(static_cast<double>(b.y)*t.new_height/t.old_height));
        const int x1=static_cast<int>(std::ceil(static_cast<double>(b.x+b.w)*t.new_width/t.old_width));
        const int y1=static_cast<int>(std::ceil(static_cast<double>(b.y+b.h)*t.new_height/t.old_height));
        target={x,y,x1-x,y1-y};
    }
    target=clip_rect(target,t.new_width,t.new_height);
    if (mask->rectangular() || target.w==0 || target.h==0) return std::make_shared<PixelSelection>(t.new_width,t.new_height,target);
    // Inverse mapping is exact for crop/mirror/rotation and uses center coordinates for resize.
    const auto sample=[&](int x,int y)->unsigned {
        switch (t.op) {
            case Op::Crop:return mask->at(x+t.crop_bounds.x,y+t.crop_bounds.y);
            case Op::MirrorX:return mask->at(t.old_width-1-x,y);
            case Op::MirrorY:return mask->at(x,t.old_height-1-y);
            case Op::Rotate:return mask->at(y,t.old_height-1-x);
            case Op::RotateCCW:return mask->at(t.old_width-1-y,x);
            case Op::RotateHalf:return mask->at(t.old_width-1-x,t.old_height-1-y);
            case Op::Resize:break;
        }
        const double sx=std::clamp((x+0.5)*t.old_width/t.new_width-0.5,static_cast<double>(b.x),static_cast<double>(b.x+b.w-1));
        const double sy=std::clamp((y+0.5)*t.old_height/t.new_height-0.5,static_cast<double>(b.y),static_cast<double>(b.y+b.h-1));
        const int ix=static_cast<int>(std::floor(sx)),iy=static_cast<int>(std::floor(sy));
        const int nx=std::min(ix+1,b.x+b.w-1),ny=std::min(iy+1,b.y+b.h-1);
        const double fx=sx-ix,fy=sy-iy;
        return static_cast<unsigned>(std::lround((1-fy)*((1-fx)*mask->at(ix,iy)+fx*mask->at(nx,iy))+fy*((1-fx)*mask->at(ix,ny)+fx*mask->at(nx,ny))));
    };
    if (static_cast<std::uint64_t>(target.w)*static_cast<unsigned>(target.h)<=PixelSelection::work_limit)
        return std::make_shared<PixelSelection>(PixelSelection::generate(t.new_width,t.new_height,target,sample,stop));
    // Sparse output support: orthogonal operations map source tile edges exactly.
    // Bilinear resize can reach one source sample beyond a tile; expand by two
    // before scaling, round outward, and clip to the unchanged target domain.
    std::set<std::uint32_t> ids;
    for (const auto& [id,block]:mask->blocks()) {
        static_cast<void>(block);
        if (stop.stop_requested()) throw std::runtime_error("Selection transform cancelled");
        const int ox=static_cast<int>(id&65535U)*tile_side,oy=static_cast<int>(id>>16U)*tile_side;
        auto source=intersect_mask_rect(b,{ox,oy,tile_side,tile_side});
        Rect output;
        if (t.op==Op::Resize) {
            // Integer outward rounding avoids omissions at exact scale boundaries.
            const auto lo=[](int x,int n,int d) {return static_cast<int>(static_cast<std::int64_t>(std::max(0,x-2))*n/d);};
            const auto hi=[](int x,int n,int d) {return static_cast<int>((static_cast<std::int64_t>(std::min(d,x+2))*n+d-1)/d);};
            const int x=lo(source.x,t.new_width,t.old_width),y=lo(source.y,t.new_height,t.old_height);
            output={x,y,hi(source.x+source.w,t.new_width,t.old_width)-x,hi(source.y+source.h,t.new_height,t.old_height)-y};
        } else output=t.rectangle(source);
        output=intersect_mask_rect(target,output);
        if (!output.w || !output.h) continue;
        for (int ty=output.y/tile_side;ty<=(output.y+output.h-1)/tile_side;++ty)
            for (int tx=output.x/tile_side;tx<=(output.x+output.w-1)/tile_side;++tx) {
                ids.insert(PixelSelection::key(tx,ty));
                if (ids.size()>PixelSelection::block_limit) throw std::length_error("Selection transform tile budget exceeded");
            }
    }
    PixelSelection::Blocks blocks;std::uint64_t work=0;
    for (const auto id:ids) {
        if (stop.stop_requested()) throw std::runtime_error("Selection transform cancelled");
        const int ox=static_cast<int>(id&65535U)*tile_side,oy=static_cast<int>(id>>16U)*tile_side;
        const auto region=intersect_mask_rect(target,{ox,oy,tile_side,tile_side});
        work+=static_cast<std::uint64_t>(region.w)*static_cast<unsigned>(region.h);
        if (work>PixelSelection::work_limit) throw std::length_error("Selection transform work budget exceeded");
        auto block=std::make_shared<PixelSelection::Block>();bool any=false;
        for (int y=region.y;y<region.y+region.h;++y) for (int x=region.x;x<region.x+region.w;++x) {
            const auto value=sample(x,y);
            (*block)[static_cast<std::size_t>(y-oy)*tile_side+static_cast<std::size_t>(x-ox)]=static_cast<std::uint8_t>(value);
            any|=value!=0;
        }
        if (any) blocks.emplace(id,std::move(block));
    }
    return std::make_shared<PixelSelection>(PixelSelection::from_blocks(t.new_width,t.new_height,std::move(blocks),stop));
}

// Materialize a new document only after all individual layer transformations succeed.
[[nodiscard]] Document transformed(Document& original, const Transform& t,
                                   std::stop_token stop = {},
                                   const std::function<void(unsigned)>& progress = {},
                                   ResizeSettings settings = {}) {
    Document result(t.new_width, t.new_height);
    const auto next_selection=transform_canvas_selection(original.pixel_selection(),t,stop);
    // Preserve the source document's aggregate cache budget across every transform.
    result.set_raster_cache_budget_bytes(original.raster_cache_budget_bytes());
    std::vector<Layer> layers;
    layers.reserve(original.layer_count());
    for (std::size_t i = 0; i < original.layer_count(); ++i) {
        if (stop.stop_requested()) throw std::runtime_error("Document transformation cancelled");
        auto& from = original.layer(i);
        Layer next(from.kind(), t.new_width, t.new_height, from.name());
        next.set_visible(from.visible());
        next.set_folder_path(from.folder_path());
        next.set_style(from.style());
        next.set_coverage_mask(transform_canvas_selection(from.coverage_mask(),t,stop));
        if (from.kind() == LayerKind::Raster) {
            next.replace_raster(raster_transform(from.image(), t, stop,
                [&](unsigned pct) {
                    if (progress) progress(static_cast<unsigned>(
                        (static_cast<std::uint64_t>(i) * 100ULL + pct) / original.layer_count()));
                }, settings));
        } else {
            std::vector<Graphic> shapes;
            shapes.reserve(from.graphics().size());
            for (const auto& graphic : from.graphics()) shapes.push_back(transform_graphic(graphic, t));
            next.replace_graphics(std::exchange(shapes,{}));
        }
        layers.push_back(std::move(next));
        if (progress) progress(static_cast<unsigned>(
            static_cast<std::uint64_t>(i + 1) * 100ULL / original.layer_count()));
    }
    result.replace_layers(std::move(layers), original.selected());
    result.set_pixel_selection(next_selection,false);
    if (t.op==Op::Crop) result.set_canvas({0,0,t.new_width,t.new_height},original.canvas_color(),false);
    else {
        auto logical=t.rectangle(original.canvas_bounds());
        logical.x=std::clamp(logical.x,0,t.new_width-1);logical.y=std::clamp(logical.y,0,t.new_height-1);
        logical.w=std::min(logical.w,t.new_width-logical.x);logical.h=std::min(logical.h,t.new_height-logical.y);
        result.set_canvas(logical,original.canvas_color(),false);
    }
    return result;
}

} // namespace

namespace {
// Translate coverage to a larger coordinate space without dropping its support.
[[nodiscard]] SelectionPtr shift_coverage(const SelectionPtr& coverage,Point shift,int width,int height,std::stop_token stop) {
    if (!coverage) return {};
    const auto b=coverage->bounds();
    if (b.w && b.h && (b.x+shift.x<0 || b.y+shift.y<0 || b.x+shift.x>width-b.w || b.y+shift.y>height-b.h))
        throw std::invalid_argument("Raster transform would discard layer coverage");
    if (!shift.x && !shift.y && width==coverage->width() && height==coverage->height()) return coverage;
    return std::make_shared<const PixelSelection>(translate_layer_mask(*coverage,shift.x,shift.y,width,height,stop));
}

// Assemble unchanged layers only when the destination canvas needs to grow.
[[nodiscard]] RasterMoveCandidate stage_raster_result(Document& document,TiledImage image,SelectionPtr selection,
    std::optional<SelectionPtr> coverage,Point origin,std::stop_token stop) {
    RasterMoveCandidate candidate;candidate.origin=origin;candidate.selection=std::move(selection);candidate.coverage=std::move(coverage);
    const int width=image.width(),height=image.height();
    if (stop.stop_requested()) throw std::runtime_error("Raster transform cancelled");
    if (width==document.width() && height==document.height()) {
        candidate.image=std::make_unique<TiledImage>(std::move(image));return candidate;
    }
    auto expanded=std::make_unique<Document>(width,height);
    expanded->set_raster_cache_budget_bytes(document.raster_cache_budget_bytes());
    std::vector<Layer> layers;layers.reserve(document.layer_count());
    for (std::size_t i=0;i<document.layer_count();++i) {
        if (stop.stop_requested()) throw std::runtime_error("Raster transform cancelled");
        auto& from=document.layer(i);
        Layer next(from.kind(),width,height,from.name());next.set_visible(from.visible());
        next.set_folder_path(from.folder_path());next.set_style(from.style());
        if (i==document.selected()) {
            next.replace_raster(std::make_unique<TiledImage>(std::move(image)));
            next.set_coverage_mask(candidate.coverage?*candidate.coverage:SelectionPtr{});
        } else {
            next.set_coverage_mask(shift_coverage(from.coverage_mask(),origin,width,height,stop));
            if (from.kind()==LayerKind::Raster)
                next.replace_raster(std::make_unique<TiledImage>(translate_raster(from.image(),width,height,origin,stop)));
            else {
                std::vector<Graphic> graphics;graphics.reserve(from.graphics().size());
                for (const auto& g:from.graphics()) {
                    if (stop.stop_requested()) throw std::runtime_error("Raster transform cancelled");
                    graphics.push_back(origin.x || origin.y?translate_graphic(g,origin,true):g);
                }
                next.replace_graphics(std::move(graphics));
            }
        }
        layers.push_back(std::move(next));
    }
    expanded->replace_layers(std::move(layers),document.selected());
    expanded->set_pixel_selection(candidate.selection,false);
    auto frame=document.canvas_bounds();frame.x+=origin.x;frame.y+=origin.y;
    expanded->set_canvas(frame,document.canvas_color(),false);
    if (stop.stop_requested()) throw std::runtime_error("Raster transform cancelled");
    candidate.expanded=std::move(expanded);return candidate;
}

// Apply the same orthogonal sequence to a whole raster plane and its layer mask.
[[nodiscard]] std::array<Op,3> orientation_ops(RegionOrientation orientation,std::size_t& count) {
    count=1;
    switch (orientation) {
        case RegionOrientation::Normal:count=0;return {};
        case RegionOrientation::FlipHorizontal:return {Op::MirrorX};
        case RegionOrientation::FlipVertical:return {Op::MirrorY};
        case RegionOrientation::RotateClockwise:return {Op::Rotate};
        case RegionOrientation::RotateCounterclockwise:return {Op::RotateCCW};
        case RegionOrientation::RotateHalfTurn:return {Op::RotateHalf};
    }
    throw std::invalid_argument("Invalid raster orientation");
}
} // namespace

// Stage all data before publication; only a required extension copies the other layers.
RasterMoveCandidate prepare_raster_move(Document& document,Point delta,std::stop_token stop) {
    if (document.active_layer().kind()!=LayerKind::Raster || delta.x<-max_dimension || delta.x>max_dimension ||
        delta.y<-max_dimension || delta.y>max_dimension)
        throw std::invalid_argument("Invalid raster move");
    if (stop.stop_requested()) throw std::runtime_error("Raster move cancelled");
    const auto mask=document.pixel_selection();
    auto& active=document.active_layer();
    if (mask && mask->empty()) throw std::invalid_argument("No selected pixels");
    Rect support=mask?mask->bounds():raster_sample_bounds(active.image(),stop);
    if (!mask && active.coverage_mask()) support=mask_union(support,active.coverage_mask()->bounds());
    int left=0,top=0,right=document.width(),bottom=document.height();
    if (support.w && support.h) {
        left=std::min(0,support.x+delta.x);top=std::min(0,support.y+delta.y);
        right=std::max(right,support.x+delta.x+support.w);bottom=std::max(bottom,support.y+delta.y+support.h);
    }
    const int width=right-left,height=bottom-top;
    if (!valid_image_dimensions(width,height)) throw std::length_error("Move exceeds maximum canvas size; no pixels discarded");
    const Point origin{-left,-top};
    auto moved=move_raster_content(active.image(),mask,width,height,origin,delta,stop);
    // Whole-plane moves move their coverage; pixel selections leave layer coverage fixed in canvas space.
    const Point active_shift=mask?origin:Point{origin.x+delta.x,origin.y+delta.y};
    std::optional<SelectionPtr> coverage;
    if (active.coverage_mask()) coverage=shift_coverage(active.coverage_mask(),active_shift,width,height,stop);
    return stage_raster_result(document,std::move(moved.image),std::move(moved.mask),std::move(coverage),origin,stop);
}

// Expand before sampling, so the existing selection transform cannot crop the destination.
RasterMoveCandidate prepare_raster_transform(Document& document,Rect target,RegionOrientation orientation,
    std::stop_token stop,const std::function<void(unsigned)>& progress) {
    if (document.active_layer().kind()!=LayerKind::Raster || !valid_image_dimensions(target.w,target.h) ||
        target.x<-max_dimension || target.x>max_dimension || target.y<-max_dimension || target.y>max_dimension)
        throw std::invalid_argument("Invalid raster transform");
    if (stop.stop_requested()) throw std::runtime_error("Raster transform cancelled");
    std::size_t count=0;const auto ops=orientation_ops(orientation,count);
    const auto mask=document.pixel_selection();auto& active=document.active_layer();
    if (mask && mask->empty()) throw std::invalid_argument("No selected pixels");
    const Rect source=raster_transform_bounds(document,stop);
    if (!count && source.w==target.w && source.h==target.h)
        return prepare_raster_move(document,{target.x-source.x,target.y-source.y},stop);
    const Point origin{std::max(0,-target.x),std::max(0,-target.y)};
    const int width=std::max(document.width(),target.x+target.w)+origin.x;
    const int height=std::max(document.height(),target.y+target.h)+origin.y;
    if (!valid_image_dimensions(width,height)) throw std::length_error("Transform exceeds maximum canvas size; nothing changed");
    target.x+=origin.x;target.y+=origin.y;
    std::optional<SelectionPtr> coverage;
    if (mask) {
        const auto shifted=shift_coverage(mask,origin,width,height,stop);
        if (active.coverage_mask()) coverage=shift_coverage(active.coverage_mask(),origin,width,height,stop);
        // Rebase source and mask together before applying the existing premultiplied interpolation.
        std::optional<TiledImage> rebased;
        if (width!=document.width() || height!=document.height())
            rebased.emplace(translate_raster(active.image(),width,height,origin,stop));
        auto result=transform_selected_pixels(rebased?*rebased:active.image(),*shifted,target,stop,progress,orientation);
        return stage_raster_result(document,std::move(result.image),std::move(result.mask),std::move(coverage),origin,stop);
    }
    // A complete layer has no artificial selection. Orient exact sample words first,
    // resample only if dimensions change, and transform its independent mask in lockstep.
    SelectionPtr layer_mask=active.coverage_mask();
    std::unique_ptr<TiledImage> changed;TiledImage* plane=&active.image();
    if (source.x || source.y || source.w!=plane->width() || source.h!=plane->height()) {
        const Transform t{Op::Crop,plane->width(),plane->height(),source.w,source.h,source};
        layer_mask=transform_canvas_selection(layer_mask,t,stop);
        changed=raster_transform(*plane,t,stop,{},{});plane=changed.get();
    }
    for (std::size_t i=0;i<count;++i) {
        const auto op=ops[i];const bool swap=op==Op::Rotate || op==Op::RotateCCW;
        const Transform t{op,plane->width(),plane->height(),swap?plane->height():plane->width(),swap?plane->width():plane->height(),{}};
        layer_mask=transform_canvas_selection(layer_mask,t,stop);
        auto next=raster_transform(*plane,t,stop,{},{});changed=std::move(next);plane=changed.get();
    }
    if (plane->width()!=target.w || plane->height()!=target.h) {
        const Transform t{Op::Resize,plane->width(),plane->height(),target.w,target.h,{}};
        layer_mask=transform_canvas_selection(layer_mask,t,stop);
        auto next=raster_transform(*plane,t,stop,progress,{});changed=std::move(next);plane=changed.get();
    }
    const Point destination{target.x,target.y};
    if (layer_mask) coverage=shift_coverage(layer_mask,destination,width,height,stop);
    auto image=translate_raster(*plane,width,height,destination,stop);
    if (progress) progress(100U);
    return stage_raster_result(document,std::move(image),{},std::move(coverage),origin,stop);
}

// Compute the longest active object effect support, matching the document compositor.
static int transform_object_halo(const Graphic& g) noexcept {
    if (!g.visible || (g.object_appearance && !g.object_appearance->style.opacity)) return 0;
    int children=0;
    if (g.kind==GraphicKind::Group) for (const auto& child:*g.children)
        children=std::max(children,transform_object_halo(child));
    return children+(g.object_appearance?active_spatial_halo(g.object_appearance->style.effects):0);
}

// Stage a larger document for transformed roots, preserving all other coordinate relationships.
VectorCanvasCandidate prepare_vector_canvas(Document& document,const std::vector<Graphic>& graphics,
    std::span<const std::size_t> roots,std::stop_token stop) {
    auto& active=document.active_layer();
    if (active.kind()!=LayerKind::Vector || graphics.size()!=active.graphics().size() || roots.empty())
        throw std::invalid_argument("Invalid vector transform set");
    if (stop.stop_requested()) throw std::runtime_error("Vector transform cancelled");
    int left=0,top=0,right=document.width(),bottom=document.height();
    const int layer_halo=active_spatial_halo(active.style().effects);
    for (const auto i:roots) {
        if (i>=graphics.size()) throw std::out_of_range("Invalid transformed object index");
        const auto& g=graphics[i];validate_graphic(g);
        const int pad=g.stroke_width+1+transform_object_halo(g)+layer_halo;
        left=std::min(left,g.bounds.x-pad);top=std::min(top,g.bounds.y-pad);
        right=std::max(right,g.bounds.x+g.bounds.w+pad);bottom=std::max(bottom,g.bounds.y+g.bounds.h+pad);
    }
    const int width=right-left,height=bottom-top;
    if (!valid_image_dimensions(width,height)) throw std::length_error("Vector transform exceeds maximum canvas size; nothing changed");
    if (width==document.width() && height==document.height()) return {};
    const Point origin{-left,-top};auto expanded=std::make_unique<Document>(width,height);
    expanded->set_raster_cache_budget_bytes(document.raster_cache_budget_bytes());
    std::vector<Layer> layers;layers.reserve(document.layer_count());
    for (std::size_t i=0;i<document.layer_count();++i) {
        if (stop.stop_requested()) throw std::runtime_error("Vector transform cancelled");
        auto& from=document.layer(i);Layer next(from.kind(),width,height,from.name());
        next.set_visible(from.visible());next.set_folder_path(from.folder_path());next.set_style(from.style());
        next.set_coverage_mask(shift_coverage(from.coverage_mask(),origin,width,height,stop));
        if (from.kind()==LayerKind::Raster)
            next.replace_raster(std::make_unique<TiledImage>(translate_raster(from.image(),width,height,origin,stop)));
        else {
            const auto& source=i==document.selected()?graphics:from.graphics();
            std::vector<Graphic> objects;objects.reserve(source.size());
            for (const auto& g:source) {
                if (stop.stop_requested()) throw std::runtime_error("Vector transform cancelled");
                objects.push_back(origin.x || origin.y?translate_graphic(g,origin,true):g);
            }
            next.replace_graphics(std::move(objects));
        }
        layers.push_back(std::move(next));
    }
    expanded->replace_layers(std::move(layers),document.selected());
    expanded->set_pixel_selection(shift_coverage(document.pixel_selection(),origin,width,height,stop),false);
    auto frame=document.canvas_bounds();frame.x+=origin.x;frame.y+=origin.y;
    expanded->set_canvas(frame,document.canvas_color(),false);
    if (stop.stop_requested()) throw std::runtime_error("Vector transform cancelled");
    return {std::move(expanded),origin};
}

// Use nonzero stored words, including RGB under zero alpha, for lossless plane transforms.
Rect raster_transform_bounds(Document& document,std::stop_token stop) {
    if (document.active_layer().kind()!=LayerKind::Raster) throw std::invalid_argument("Active layer is not raster");
    if (const auto& mask=document.pixel_selection()) return mask->bounds();
    auto& layer=document.active_layer();auto support=raster_sample_bounds(layer.image(),stop);
    if (layer.coverage_mask()) support=mask_union(support,layer.coverage_mask()->bounds());
    return support.w && support.h?support:document.canvas_bounds();
}

// Use a stable integer center anchor; an odd extra pixel is assigned to right/bottom.
Rect anchored_canvas(Rect old,int width,int height,unsigned anchor) {
    if (!valid_image_dimensions(width,height) || !valid_image_dimensions(old.w,old.h) || anchor>8U ||
        old.x<0 || old.y<0 || old.x>max_dimension-old.w || old.y>max_dimension-old.h)
        throw std::invalid_argument("Invalid canvas size or anchor");
    const int dx=old.w-width,dy=old.h-height;
    return {old.x+dx*static_cast<int>(anchor%3U)/2,old.y+dy*static_cast<int>(anchor/3U)/2,width,height};
}

// Bound retained layer data and conservative effect support, optionally within one frame.
static Rect content_frame(Document& document,bool trim,std::stop_token stop,bool visible_only=false) {
    const Rect canvas=document.canvas_bounds();
    Rect result{};
    // Intersect each independent support before taking its union; disjoint outside layers
    // must not create artificial content inside the frame.
    const auto include=[&](Rect b) {
        if (trim) b=intersect_mask_rect(b,canvas);
        if (b.w>0 && b.h>0) result=mask_union(result,b);
    };
    for (std::size_t i=0;i<document.layer_count();++i) {
        if (stop.stop_requested()) throw std::runtime_error("Canvas bounds cancelled");
        auto& layer=document.layer(i);const int halo=active_spatial_halo(layer.live_effects());
        if (visible_only && (!layer.visible() || !layer.opacity_units())) continue;
        // A mask limits visible support; it is not itself an image object.
        const auto include_layer=[&](Rect b) {
            if (visible_only && layer.coverage_mask()) b=intersect_mask_rect(b,layer.coverage_mask()->bounds());
            include(b);
        };
        if (layer.kind()==LayerKind::Raster) {
            const Rect search{canvas.x-halo,canvas.y-halo,canvas.w+2*halo,canvas.h+2*halo};
            // Effect sources just outside the frame may contribute inside it.
            // Without a spatial halo, intersect sample support with actual mask coverage.
            const auto* mask=visible_only&&halo==0?layer.coverage_mask().get():nullptr;
            const auto b=visible_only?raster_alpha_bounds_in(layer.image(),trim?search:Rect{0,0,document.width(),document.height()},stop,mask):
                (trim?raster_sample_bounds_in(layer.image(),search,stop):raster_sample_bounds(layer.image(),stop));
            if (b.w && b.h) include_layer({b.x-halo,b.y-halo,b.w+2*halo,b.h+2*halo});
        } else for (const auto& g:layer.graphics()) {
            if (stop.stop_requested()) throw std::runtime_error("Canvas bounds cancelled");
            if (visible_only && !g.visible) continue;
            const int pad=g.stroke_width+1+transform_object_halo(g)+halo;
            const auto b=g.bounds;
            include_layer({b.x-pad,b.y-pad,b.w+2*pad,b.h+2*pad});
        }
        if (!visible_only && layer.coverage_mask()) include(layer.coverage_mask()->bounds());
    }
    return result.w && result.h?result:canvas;
}

// Fit may expand the frame around retained off-canvas objects.
Rect fit_content_frame(Document& document,std::stop_token stop) {
    return content_frame(document,false,stop);
}

// Trim cannot expand the frame and never discards stored layer data.
Rect trim_content_frame(Document& document,std::stop_token stop) {
    return content_frame(document,true,stop);
}

// Fit/trim the visible content without sacrificing the retained off-frame or hidden samples.
Rect visible_content_frame(Document& document,bool trim,std::stop_token stop) {
    return content_frame(document,trim,stop,true);
}

// Clamp a half-open crop request using wide edges, without changing its backing storage.
Rect crop_canvas_frame(Rect canvas,Rect requested) {
    if (!valid_image_dimensions(canvas.w,canvas.h) || canvas.x<0 || canvas.y<0 ||
        canvas.x>max_dimension-canvas.w || canvas.y>max_dimension-canvas.h ||
        requested.w<=0 || requested.h<=0)
        throw std::invalid_argument("Invalid canvas crop rectangle");
    const auto x=std::max<std::int64_t>(canvas.x,requested.x),y=std::max<std::int64_t>(canvas.y,requested.y);
    const auto right=std::min<std::int64_t>(canvas.x+canvas.w,static_cast<std::int64_t>(requested.x)+requested.w);
    const auto bottom=std::min<std::int64_t>(canvas.y+canvas.h,static_cast<std::int64_t>(requested.y)+requested.h);
    if (right<=x || bottom<=y) throw std::invalid_argument("Crop does not intersect the current canvas");
    return {static_cast<int>(x),static_cast<int>(y),static_cast<int>(right-x),static_cast<int>(bottom-y)};
}

// Rebase every existing plane only if an explicit canvas frame requires more storage.
VectorCanvasCandidate prepare_canvas_frame(Document& document,Rect frame,Pixel color,std::stop_token stop) {
    if (!valid_image_dimensions(frame.w,frame.h) || frame.x<-max_dimension || frame.y<-max_dimension ||
        frame.x>max_dimension || frame.y>max_dimension) throw std::invalid_argument("Invalid requested canvas frame");
    if (stop.stop_requested()) throw std::runtime_error("Canvas change cancelled");
    const Point origin{std::max(0,-frame.x),std::max(0,-frame.y)};
    const int width=std::max(document.width(),frame.x+frame.w)+origin.x;
    const int height=std::max(document.height(),frame.y+frame.h)+origin.y;
    if (!valid_image_dimensions(width,height)) throw std::length_error("Canvas and retained content exceed workspace limits");
    if (width==document.width() && height==document.height()) return {};
    auto expanded=std::make_unique<Document>(width,height);
    expanded->set_raster_cache_budget_bytes(document.raster_cache_budget_bytes());
    std::vector<Layer> layers;layers.reserve(document.layer_count());
    for (std::size_t i=0;i<document.layer_count();++i) {
        if (stop.stop_requested()) throw std::runtime_error("Canvas change cancelled");
        auto& from=document.layer(i);Layer next(from.kind(),width,height,from.name());
        next.set_visible(from.visible());next.set_folder_path(from.folder_path());next.set_style(from.style());
        next.set_coverage_mask(shift_coverage(from.coverage_mask(),origin,width,height,stop));
        if (from.kind()==LayerKind::Raster)
            next.replace_raster(std::make_unique<TiledImage>(translate_raster(from.image(),width,height,origin,stop)));
        else {
            std::vector<Graphic> objects;objects.reserve(from.graphics().size());
            for (const auto& g:from.graphics()) {
                if (stop.stop_requested()) throw std::runtime_error("Canvas change cancelled");
                objects.push_back(origin.x || origin.y?translate_graphic(g,origin,true):g);
            }
            next.replace_graphics(std::move(objects));
        }
        layers.push_back(std::move(next));
    }
    expanded->replace_layers(std::move(layers),document.selected());
    expanded->set_pixel_selection(shift_coverage(document.pixel_selection(),origin,width,height,stop),false);
    frame.x+=origin.x;frame.y+=origin.y;expanded->set_canvas(frame,color,false);
    if (stop.stop_requested()) throw std::runtime_error("Canvas change cancelled");
    return {std::move(expanded),origin};
}

// Map a vector's local coordinates to new edges without rasterizing the shape.
Graphic transform_graphic_bounds(Graphic object, Rect target) {
    validate_graphic(object);
    if (target.w < 1 || target.h < 1 || target.w > max_dimension || target.h > max_dimension ||
        target.x < -max_dimension || target.x > max_dimension ||
        target.y < -max_dimension || target.y > max_dimension)
        throw std::invalid_argument("Invalid vector transform bounds");
    const Rect before = object.bounds;
    if (before.w < 1 || before.h < 1)
        throw std::invalid_argument("Cannot scale an empty vector object");
    const double sx=static_cast<double>(target.w)/before.w,sy=static_cast<double>(target.h)/before.h;
    const VectorAffine map{sx,0,0,sy,target.x-sx*before.x,target.y-sy*before.y};
    if (object.geometry || object.children) return affine_graphic(std::move(object),map,true);
    map_object_mask(object,map);
    if (object.kind == GraphicKind::Text) {
        bool supported = false;
        for (int font_scale = 1; font_scale <= 40; ++font_scale) {
            const int width = static_cast<int>(text_length(object.text)) * 6 * font_scale;
            const int height = 7 * font_scale;
            if (target.w == (object.orientation[0] != 0 ? width : height) &&
                target.h == (object.orientation[2] != 0 ? width : height)) {
                object.font_pixels = font_scale * 7;
                supported = true;
                break;
            }
        }
        if (!supported) throw std::invalid_argument(
            "Text cannot be distorted: use proportional 7-pixel font increments");
    }
    const auto map_axis = [](int value, int old_origin, int old_extent,
                             int new_origin, int new_extent) -> int {
        const double old_range = static_cast<double>(std::max(1, old_extent - 1));
        const double scaled = static_cast<double>(value - old_origin) *
            static_cast<double>(std::max(0, new_extent - 1)) / old_range;
        return new_origin + static_cast<int>(std::lround(scaled));
    };
    const auto map_point = [&](Point point) -> Point {
        return {map_axis(point.x, before.x, before.w, target.x, target.w),
                map_axis(point.y, before.y, before.h, target.y, target.h)};
    };
    if (object.kind == GraphicKind::Line || object.kind == GraphicKind::Path ||
        object.kind == GraphicKind::Bezier) {
        object.start = map_point(object.start);
        object.end = map_point(object.end);
        for (Point& point : object.path_nodes) point = map_point(point);
        int x0 = object.start.x, x1 = object.end.x;
        int y0 = object.start.y, y1 = object.end.y;
        if (!object.path_nodes.empty()) {
            x0 = x1 = object.path_nodes.front().x;
            y0 = y1 = object.path_nodes.front().y;
            for (const Point p : object.path_nodes) {
                x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
                y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
            }
        }
        object.bounds = {x0, y0, x1 - x0 + 1, y1 - y0 + 1};
    } else {
        const int dx = target.x - before.x, dy = target.y - before.y;
        object.start.x += dx; object.start.y += dy;
        object.end.x += dx; object.end.y += dy;
        object.bounds = target;
    }
    if (object.kind != GraphicKind::Text) {
        const double scale = std::min(static_cast<double>(target.w) / before.w,
                                      static_cast<double>(target.h) / before.h);
        object.stroke_width = std::clamp(static_cast<int>(std::lround(object.stroke_width * scale)), 1, 256);
    }
    validate_graphic(object);
    return object;
}

// Crop image-space pixels and adjust independently editable vector coordinates.
Document crop_document(Document& document, Rect bounds, std::stop_token stop) {
    bounds = clip_rect(bounds, document.width(), document.height());
    if (bounds.w < 1 || bounds.h < 1) throw std::invalid_argument("Empty crop region");
    return transformed(document, {Op::Crop, document.width(), document.height(), bounds.w, bounds.h, bounds}, stop);
}

// Resize the entire mixed-layer document using checked destination limits.
Document resize_document(Document& document, int width, int height,
                         std::stop_token stop, const std::function<void(unsigned)>& progress,
                         ResizeSettings settings) {
    if (!valid_image_dimensions(width, height))
        throw std::invalid_argument("Invalid requested resize");
    const auto frame=document.canvas_bounds();
    const auto scaled=[](int extent,int old,int target) { // Round a positive rational extent with widened arithmetic.
        const auto n=static_cast<std::int64_t>(extent)*target;
        const auto value=(n+old/2)/old;
        if (value>max_dimension) throw std::length_error("Scaled workspace exceeds supported dimensions");
        return static_cast<int>(value);
    };
    const int ww=scaled(document.width(),frame.w,width),hh=scaled(document.height(),frame.h,height);
    if (!valid_image_dimensions(ww,hh)) throw std::length_error("Scaled workspace exceeds supported dimensions");
    auto result=transformed(document,{Op::Resize,document.width(),document.height(),ww,hh,{}},stop,progress,settings);
    auto logical=result.canvas_bounds();logical.w=width;logical.h=height;
    logical.x=std::clamp(logical.x,0,ww-width);logical.y=std::clamp(logical.y,0,hh-height);
    result.set_canvas(logical,document.canvas_color(),false);return result;
}

// Preserve editable vector data when mirroring the whole canvas.
Document mirror_document(Document& document, bool horizontal, std::stop_token stop) {
    return transformed(document, {horizontal ? Op::MirrorX : Op::MirrorY,
        document.width(), document.height(), document.width(), document.height(), {}}, stop);
}

// Rotate the document and update text glyph orientation by a quarter turn.
Document rotate_document(Document& document, std::stop_token stop) {
    return rotate_document(document,QuarterTurn::Clockwise,stop);
}

// Apply one orthogonal permutation to every raster, mask, vector and canvas frame.
Document rotate_document(Document& document,QuarterTurn turn,std::stop_token stop) {
    if (turn!=QuarterTurn::Clockwise && turn!=QuarterTurn::Counterclockwise && turn!=QuarterTurn::HalfTurn)
        throw std::invalid_argument("Invalid document rotation");
    const bool half=turn==QuarterTurn::HalfTurn;
    const auto op=half?Op::RotateHalf:turn==QuarterTurn::Counterclockwise?Op::RotateCCW:Op::Rotate;
    return transformed(document,{op,document.width(),document.height(),
        half?document.width():document.height(),half?document.height():document.width(),{}},stop);
}

// Select the top painted root or raster layer without altering document selection.
std::optional<ContextTarget> context_target(Document& document,Point point) {
    if (point.x<0 || point.y<0 || point.x>=document.width() || point.y>=document.height()) return {};
    for (std::size_t i=document.layer_count();i>0;--i) {
        auto& layer=document.layer(i-1U);
        if (!layer.visible() || !layer.opacity_units() || (layer.coverage_mask() && !layer.coverage_mask()->at(point.x,point.y))) continue;
        if (layer.kind()==LayerKind::Raster) {
            if (layer.image().pixel(point.x,point.y)>>24U) return ContextTarget{i-1U,{}};
        } else {
            const auto& objects=layer.graphics();
            for (std::size_t j=objects.size();j>0;--j) {
                const auto& object=objects[j-1U];
                if (object.visible && (graphic_pixel(object,point.x,point.y)>>24U)) return ContextTarget{i-1U,j-1U};
            }
        }
    }
    return {};
}

// Copy contiguous intersections from at most four source tiles into one output tile.
void render_region_tile(Document& document, Rect region, int tx, int ty,
                        Tile& output, Tile& scratch, const PixelSelection* mask) {
    if (&output==&scratch || region.x<0 || region.y<0 || region.w<=0 || region.h<=0 ||
        region.x>document.width() || region.y>document.height() ||
        region.w>document.width()-region.x || region.h>document.height()-region.y ||
        tx<0 || ty<0 || tx>=(region.w+tile_side-1)/tile_side ||
        ty>=(region.h+tile_side-1)/tile_side)
        throw std::invalid_argument("Invalid composite export region or tile");
    if (mask && (mask->width()!=document.width() || mask->height()!=document.height())) throw std::invalid_argument("Export mask dimensions mismatch");
    const int left=region.x+tx*tile_side,top=region.y+ty*tile_side;
    const int right=std::min(region.x+region.w,left+tile_side);
    const int bottom=std::min(region.y+region.h,top+tile_side);
    // Aligned complete tiles require no intermediate copy.
    if (left%tile_side==0 && top%tile_side==0 && right-left==tile_side && bottom-top==tile_side) {
        document.render_tile(left/tile_side,top/tile_side,output);
        if (mask) mask_region_tile(output,region,tx,ty,*mask);
        return;
    }
    output.fill(0);
    for (int sy=top/tile_side;sy<=(bottom-1)/tile_side;++sy) {
        const int y0=std::max(top,sy*tile_side),y1=std::min(bottom,(sy+1)*tile_side);
        for (int sx=left/tile_side;sx<=(right-1)/tile_side;++sx) {
            const int x0=std::max(left,sx*tile_side),x1=std::min(right,(sx+1)*tile_side);
            document.render_tile(sx,sy,scratch);
            for (int y=y0;y<y1;++y) {
                const auto source=static_cast<std::size_t>(y-sy*tile_side)*tile_side+static_cast<std::size_t>(x0-sx*tile_side);
                const auto destination=static_cast<std::size_t>(y-top)*tile_side+static_cast<std::size_t>(x0-left);
                std::copy_n(scratch.data()+source,x1-x0,output.data()+destination);
            }
        }
    }
    if (mask) mask_region_tile(output,region,tx,ty,*mask);
}

} // namespace cs
