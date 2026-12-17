#pragma once

#include "document.hpp"
#include <algorithm>
#include <limits>

namespace cs {
// One native shaping cluster in physical left-to-right baseline coordinates.
struct PositionedBaselineCluster {
    VectorGeometryPtr outline;
    double left=0,advance=0,baseline_offset=0;
    std::optional<Pixel> ink={};
    TextPaintLayers paint_layers={}; // Ordered cluster-local font palette and foreground layers.
};
// Convert positioned shaping clusters into a portable sequence of baseline packets.
// Preserve gaps and local origins; admit zero-advance overlays inside a packet.
// Reject overlapping positive or unbounded advance intervals.
[[nodiscard]] inline std::vector<BaselineGlyph> pack_baseline_clusters(std::vector<PositionedBaselineCluster> clusters,double origin,double extent) {
    if (clusters.empty() || clusters.size()>4096U || !std::isfinite(origin) || std::abs(origin)>200000.0 ||
        !std::isfinite(extent) || extent<0.0 || extent>200000.0) throw std::invalid_argument("Invalid positioned baseline extent");
    // Native layout positions use FLOAT; bound the admitted disagreement explicitly.
    const double tolerance=std::min(.125,1e-5+4.0*std::numeric_limits<float>::epsilon()*std::max(1.0,extent));
    for (const auto& c:clusters) {
        if (!std::isfinite(c.left) || !std::isfinite(c.advance) || c.advance<0 || c.advance>10000.0 ||
            !std::isfinite(c.baseline_offset) || std::abs(c.baseline_offset)>200000.0 ||
            c.left<origin-tolerance || c.left+c.advance>origin+extent+tolerance ||
            (c.outline && (!c.outline->all_closed() || !c.outline->nonzero() || c.outline->parametric_kind()!=ParametricKind::None)))
            throw std::invalid_argument("Invalid positioned baseline cluster");
    }
    // Validate the entire incoming paint partition and its aggregate resource budget
    // before allocating transformed copies. Reuse the persisted typography contract.
    // Detect actual palette packets without allocating for ordinary text.
    const bool layered=std::any_of(clusters.begin(),clusters.end(),
        // Prevalidate only extended paint packets; legacy uncolored packing retains its checks.
        [](const PositionedBaselineCluster& c){return static_cast<bool>(c.paint_layers);});
    if (layered) {
        std::vector<BaselineGlyph> source;source.reserve(clusters.size());
        for (const auto& c:clusters) source.push_back({c.outline,c.advance,c.paint_layers});
        validate_baseline_glyphs(source);
    }
    // Native drawing callbacks need not arrive in physical reading order.
    // At an identical physical origin, establish the positive packet before marks.
    // Avoid sorting/allocation when native callbacks already have physical order.
    // Compare physical origins and put a positive packet before its marks.
    const auto physical_order=[](const auto& a,const auto& b){return a.left<b.left || (a.left==b.left && a.advance>0 && b.advance==0);};
    if (!std::is_sorted(clusters.begin(),clusters.end(),physical_order))
        std::stable_sort(clusters.begin(),clusters.end(),physical_order);
    std::vector<BaselineGlyph> result;result.reserve(clusters.size());double cursor=origin,packet_start=origin,packet_source_left=origin;
    std::size_t nodes=0,samples=0;bool painted=false;
    // Add explicit whitespace packets without exceeding the persisted advance bound.
    const auto gap=[&](double width) {
        while (width>0) {
            if (result.size()>=4096U) throw std::length_error("Path text cluster budget exceeded");
            const auto part=std::min(10000.0,width);result.push_back({{},part});width-=part;
        }
    };
    // Stage overlays per packet; reconstruct each combined outline only once.
    std::vector<VectorContour> overlay;
    std::vector<TextPaintLayer> overlay_layers;
    std::size_t overlay_nodes=0,overlay_samples=0;
    // Translate each independent paint outline in the same frame as the aggregate.
    const auto append_layers=[](std::vector<TextPaintLayer>& out,const PositionedBaselineCluster& c,
        const VectorGeometryPtr& shifted,double dx,double dy) {
        if (!c.paint_layers) {out.push_back({shifted,c.ink});return;}
        if (c.paint_layers->size()>text_paint_layer_limit-out.size()) throw std::length_error("Path text paint budget exceeded");
        for (const auto& layer:*c.paint_layers) {
            auto geometry=layer.outline;
            if (dx!=0 || dy!=0) geometry=transform_geometry(*geometry,{1,0,0,1,dx,dy},false);
            out.push_back({std::move(geometry),layer.color,layer.intrinsic});
        }
    };
    // Publish the current packet privately before advancing to the next packet.
    const auto flush_overlay=[&] {
        if (overlay.empty()) return;
        auto combined=make_vector_geometry(std::move(overlay),true);
        if (combined->node_count()>vector_node_limit-(nodes-overlay_nodes) ||
            combined->sample_count()>vector_sample_limit-(samples-overlay_samples))
            throw std::length_error("Path text overlay budget exceeded");
        nodes=nodes-overlay_nodes+combined->node_count();samples=samples-overlay_samples+combined->sample_count();
        result.back().outline=std::move(combined);
        // Uncolored packets keep the compact legacy representation.
        if (std::any_of(overlay_layers.begin(),overlay_layers.end(),
            // Identify explicit ink without merging independently painted marks.
            [](const TextPaintLayer& layer){return layer.color.has_value();}))
            result.back().paint_layers=std::make_shared<const std::vector<TextPaintLayer>>(std::move(overlay_layers));
        overlay_layers.clear();overlay.clear();overlay_nodes=overlay_samples=0;
    };
    for (auto& c:clusters) {
        // Use the physical source interval, including marks closer to either end
        // than the FLOAT tolerance. Exact equal origins remain valid for tiny advances.
        const bool inside_packet=c.advance==0.0 && !result.empty() && result.back().advance>0.0 &&
            c.left>=packet_source_left && (c.left==packet_source_left || c.left<packet_source_left+result.back().advance);
        if (c.left<cursor-tolerance || inside_packet) {
            // A zero-advance mark at the start or inside the previous packet shares
            // that packet's baseline frame, rather than moving the path cursor.
            if (c.advance!=0.0 || result.empty() || !(result.back().advance>0.0) ||
                (c.left<packet_start && !inside_packet))
                throw std::invalid_argument("Overlapping baseline cluster advances");
            if (!c.outline) continue;
            const auto& base=result.back();
            const auto shifted=transform_geometry(*c.outline,{1,0,0,1,c.left-packet_start,c.baseline_offset},false);
            if (shifted->node_count()>vector_node_limit-nodes || shifted->sample_count()>vector_sample_limit-samples)
                throw std::length_error("Path text overlay budget exceeded");
            if (overlay.empty() && base.outline) {
                overlay=base.outline->contours();overlay_nodes=base.outline->node_count();overlay_samples=base.outline->sample_count();
                if (base.paint_layers) overlay_layers=*base.paint_layers;
                else overlay_layers.push_back({base.outline,{}});
            }
            if (shifted->contours().size()>vector_contour_limit-overlay.size()) throw std::length_error("Path text overlay contour budget exceeded");
            overlay.insert(overlay.end(),shifted->contours().begin(),shifted->contours().end());
            if (overlay_layers.size()>=text_paint_layer_limit) throw std::length_error("Path text paint budget exceeded");
            append_layers(overlay_layers,c,shifted,c.left-packet_start,c.baseline_offset);
            nodes+=shifted->node_count();samples+=shifted->sample_count();
            overlay_nodes+=shifted->node_count();overlay_samples+=shifted->sample_count();painted=true;continue;
        }
        flush_overlay();
        if (c.left>cursor+tolerance) {gap(c.left-cursor);cursor=c.left;}
        if (result.size()>=4096U) throw std::length_error("Path text cluster budget exceeded");
        if (c.outline) {
            // Correct only the tiny positioning difference introduced by native FLOAT origins.
            const auto shift=c.left-cursor;
            if (shift!=0 || c.baseline_offset!=0) c.outline=transform_geometry(*c.outline,{1,0,0,1,shift,c.baseline_offset},false);
            if (c.outline->node_count()>vector_node_limit-nodes || c.outline->sample_count()>vector_sample_limit-samples)
                throw std::length_error("Path text outline budget exceeded");
            nodes+=c.outline->node_count();samples+=c.outline->sample_count();painted=true;
        }
        packet_start=cursor;packet_source_left=c.left;
        TextPaintLayers paint;
        if (c.outline && (c.ink || c.paint_layers)) {
            std::vector<TextPaintLayer> layers;
            append_layers(layers,c,c.outline,c.left-cursor,c.baseline_offset);
            paint=std::make_shared<const std::vector<TextPaintLayer>>(std::move(layers));
        }
        result.push_back({std::move(c.outline),c.advance,std::move(paint)});cursor+=c.advance;
    }
    flush_overlay();
    const double trailing=origin+extent-cursor;
    if (trailing < -tolerance || !painted) throw std::invalid_argument("Invalid baseline width or missing visible text");
    if (trailing>tolerance) gap(trailing);
    // Revalidate the final geometry partition, including merged overlays.
    const bool colored=std::any_of(result.begin(),result.end(),
        // Explicit foreground ink also creates a persisted paint partition.
        [](const BaselineGlyph& glyph){return static_cast<bool>(glyph.paint_layers);});
    if (colored) validate_baseline_glyphs(result);
    return result;
}
} // namespace cs
