#pragma once

#include "document.hpp"
#include "object_presentation.hpp"
#include "effect_adjustment.hpp"

namespace cs {
// Identify a layer stage or one nested object's stage without borrowing a mutable vector element.
struct LiveEffectLocation {
    std::optional<std::size_t> root;
    ObjectAddress address;
    std::size_t index=0;
    std::vector<std::size_t> roots{}; // Nonempty only for a batch of top-level objects.
    bool append=false;
    std::vector<PresentationTarget> targets{}; // Explicit disjoint roots or descendants.
};
// Resolve the same selected object that the eventual editor transaction will update.
[[nodiscard]] inline const Graphic* live_preview_object(const Layer& layer,const LiveEffectLocation& location) {
    if (!location.roots.empty() || !location.targets.empty() || location.append) throw std::invalid_argument("Batch location has no single object");
    if (!location.root) {
        if (!location.address.empty()) throw std::invalid_argument("Unexpected live effect object address");
        return nullptr;
    }
    if (layer.kind()!=LayerKind::Vector || *location.root>=layer.graphics().size())
        throw std::out_of_range("Invalid live effect object root");
    const auto& root=layer.graphics()[*location.root];
    require_object_editable(root,location.address);
    const auto* object=object_at(root,location.address);
    if (!object || object->live_text) throw std::invalid_argument("Invalid live effect object target");
    return object;
}
// Choose a stable first target for the initial preview viewport.
[[nodiscard]] inline std::optional<Rect> live_preview_focus(const Layer& layer,const LiveEffectLocation& location) {
    if (!location.targets.empty() || !location.roots.empty()) {
        if (layer.kind()!=LayerKind::Vector || location.root || !location.address.empty() ||
            (!location.targets.empty() && !location.roots.empty())) throw std::invalid_argument("Invalid batch live effect location");
        if (!location.targets.empty()) {
            validate_addressed_presentations(layer.graphics(),location.targets);
            const auto& t=location.targets.front();return object_at(layer.graphics()[t.root],t.address)->bounds;
        }
        require_presentation_targets(layer.graphics(),location.roots);
        return layer.graphics()[location.roots.front()].bounds;
    }
    if (const auto* object=live_preview_object(layer,location)) return object->bounds;
    return std::nullopt;
}
// Retain the source layer and a fully validated proposed change in a private document.
struct LiveEffectSnapshot {
    Document document;
    Rect detail;
    LayerStyle next_style;
    std::optional<std::size_t> root;
    std::optional<Graphic> next_root;
    std::optional<std::vector<Graphic>> next_graphics{};
};
inline constexpr std::size_t live_preview_tile_limit=256U; // At most 64 MiB of captured raster tile payload.
inline constexpr std::size_t live_preview_root_limit=8192U;
// Capture the original layer or bounded document context before starting a worker.
[[nodiscard]] inline LiveEffectSnapshot capture_live_effect_detail(Document& source,const LiveEffectLocation& location,
    const LiveEffect& effect,Rect region,bool full_document=false) {
    const int width=source.width(),height=source.height();
    if (region.x<0 || region.y<0 || region.w<1 || region.h<1 || region.w>effect_detail_side || region.h>effect_detail_side ||
        region.x>width-region.w || region.y>height-region.h) throw std::invalid_argument("Invalid live effect detail extent");
    auto& layer=source.active_layer();
    LayerStyle next_style=layer.style();std::optional<Graphic> next_root;
    std::optional<std::vector<Graphic>> next_graphics;
    if (!location.roots.empty() || !location.targets.empty()) {
        if (location.root || !location.address.empty() || layer.kind()!=LayerKind::Vector ||
            (!location.roots.empty() && !location.targets.empty()))
            throw std::invalid_argument("Invalid batch live effect location");
        if (layer.graphics().size()>live_preview_root_limit) throw std::length_error("Live preview context has too many objects");
        const auto index=location.append?std::nullopt:std::optional<std::size_t>{location.index};
        if (location.targets.empty()) next_graphics=edit_root_effects(layer.graphics(),location.roots,index,effect);
        else next_graphics=edit_addressed_effects(layer.graphics(),location.targets,index,effect);
        // A no-op still needs a private object list rather than a layer edit.
        if (!next_graphics) next_graphics=layer.graphics();
    } else if (const auto* target=live_preview_object(layer,location)) {
        auto appearance=target->object_appearance?*target->object_appearance:ObjectAppearance{};
        edit_live_effect(appearance.style.effects,location.index,effect);
        auto edited=set_object_appearance(*target,std::move(appearance));
        next_root=replace_descendant(layer.graphics()[*location.root],location.address,std::move(edited));
    } else edit_live_effect(next_style.effects,location.index,effect);
    // Renderers operate on complete output tiles; capture their maximum validated source halo.
    const int left=region.x/tile_side*tile_side,top=region.y/tile_side*tile_side;
    const int right=(region.x+region.w+tile_side-1)/tile_side*tile_side;
    const int bottom=(region.y+region.h+tile_side-1)/tile_side*tile_side;
    const auto bounds=clip_rect({left-spatial_halo_limit,top-spatial_halo_limit,
        right-left+2*spatial_halo_limit,bottom-top+2*spatial_halo_limit},width,height);
    const auto first=full_document?0U:source.selected(),last=full_document?source.layer_count():source.selected()+1U;
    // Reject oversized snapshots before making any private raster copies.
    std::size_t tile_count=0,root_count=0;
    for (std::size_t i=first;i<last;++i) {
        const auto& original=source.layer(i);
        if (full_document && !original.visible() && i!=source.selected()) continue;
        if (original.kind()==LayerKind::Vector) {
            if (original.graphics().size()>live_preview_root_limit-root_count) throw std::length_error("Live preview context has too many objects; choose active layer");
            root_count+=original.graphics().size();continue;
        }
        if (full_document && (!original.visible() || !original.opacity_units())) continue;
        for (int ty=bounds.y/tile_side;ty<=(bounds.y+bounds.h-1)/tile_side;++ty)
            for (int tx=bounds.x/tile_side;tx<=(bounds.x+bounds.w-1)/tile_side;++tx)
                if (original.image().has_written_tile(tx,ty) && ++tile_count>live_preview_tile_limit)
                    throw std::length_error("Live preview exceeds 256 source tiles; choose active layer or a smaller detail");
    }
    std::vector<Layer> layers;layers.reserve(last-first);
    for (std::size_t i=first;i<last;++i) {
        auto& original=source.layer(i);
        Layer isolated(original.kind(),width,height,"Live effect preview");
        isolated.set_style(original.style());isolated.set_coverage_mask(original.coverage_mask());
        isolated.set_visible(!full_document||original.visible());
        if (original.kind()==LayerKind::Vector) {
            if (isolated.visible() || i==source.selected()) isolated.replace_graphics(original.graphics());
        } else if (isolated.visible() && (!full_document || isolated.opacity_units())) {
            auto& image=original.image();auto& copy=isolated.image();
            copy.set_cache_byte_limit(sizeof(Tile));
            for (int ty=bounds.y/tile_side;ty<=(bounds.y+bounds.h-1)/tile_side;++ty)
                for (int tx=bounds.x/tile_side;tx<=(bounds.x+bounds.w-1)/tile_side;++tx)
                    if (image.has_written_tile(tx,ty)) copy.write_tile(tx,ty,image.tile(tx,ty));
        }
        layers.push_back(std::move(isolated));
    }
    Document snapshot(width,height);
    snapshot.set_raster_cache_budget_bytes(16U*bytes_per_mib);
    snapshot.replace_layers(std::move(layers),full_document?source.selected():0U);
    return {std::move(snapshot),region,std::move(next_style),location.root,std::move(next_root),std::move(next_graphics)};
}
// Render a bounded detail through the ordinary document tile compositor, not a second filter.
inline void read_live_effect_detail(Document& document,Rect region,std::span<Pixel> output,std::stop_token stop) {
    if (region.x<0 || region.y<0 || region.w<1 || region.h<1 || region.w>effect_detail_side || region.h>effect_detail_side ||
        region.x>document.width()-region.w || region.y>document.height()-region.h ||
        output.size()!=static_cast<std::size_t>(region.w)*static_cast<std::size_t>(region.h))
        throw std::invalid_argument("Invalid live effect render detail");
    auto tile=std::make_unique<Tile>();
    for (int ty=region.y/tile_side;ty<=(region.y+region.h-1)/tile_side;++ty)
        for (int tx=region.x/tile_side;tx<=(region.x+region.w-1)/tile_side;++tx) {
            if (stop.stop_requested()) throw std::runtime_error("Live effect preview cancelled");
            document.render_tile(tx,ty,*tile);
            const int left=std::max(region.x,tx*tile_side),top=std::max(region.y,ty*tile_side);
            const int right=std::min(region.x+region.w,(tx+1)*tile_side),bottom=std::min(region.y+region.h,(ty+1)*tile_side);
            for (int y=top;y<bottom;++y)
                std::copy_n(tile->data()+static_cast<std::size_t>(y-ty*tile_side)*tile_side+static_cast<std::size_t>(left-tx*tile_side),
                    right-left,output.data()+static_cast<std::size_t>(y-region.y)*static_cast<std::size_t>(region.w)+static_cast<std::size_t>(left-region.x));
        }
}
// Compare the current and proposed context, keeping all real source state unchanged.
[[nodiscard]] inline EffectDetail render_live_effect_detail(LiveEffectSnapshot& snapshot,std::stop_token stop={}) {
    const auto r=snapshot.detail;
    const auto count=static_cast<std::size_t>(r.w)*static_cast<std::size_t>(r.h);
    EffectDetail frame{r,std::vector<Pixel>(count),std::vector<Pixel>(count),false};
    read_live_effect_detail(snapshot.document,r,frame.original,stop);
    auto& layer=snapshot.document.active_layer();
    if (snapshot.next_graphics) layer.replace_graphics(std::move(*snapshot.next_graphics));
    else if (snapshot.root) {
        if (!snapshot.next_root) throw std::logic_error("Missing live effect object replacement");
        auto graphics=layer.graphics();graphics.at(*snapshot.root)=std::move(*snapshot.next_root);
        layer.replace_graphics(std::move(graphics));
    } else layer.set_style(std::move(snapshot.next_style));
    read_live_effect_detail(snapshot.document,r,frame.result,stop);
    if (stop.stop_requested()) throw std::runtime_error("Live effect preview cancelled");
    return frame;
}
} // namespace cs
