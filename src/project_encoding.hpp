#pragma once

#include "document.hpp"
#include <algorithm>

namespace cs {
// Numeric order represents the cumulative feature levels of the project grammar.
enum class GraphicRevision : unsigned { Legacy=3, Extended=6, Advanced=7, Detail=8, Bitmap=9, Object=13, Rich=14, Studio=15, Parametric=16, Layout=17, Pipe=18, RichPath=19, Device=20, Phase=21, ClosedPhase=22, ReversePhase=23, HiddenPhase=24, ExtendedPath=25 };
// Determine the minimum grammar for one node, independently of its children.
[[nodiscard]] inline GraphicRevision local_graphic_revision(const Graphic& g) noexcept {
    using R=GraphicRevision;
    if (g.typography && g.typography->guide) {
        if (g.typography->paint_layers) return R::ExtendedPath;
        for (const auto& span:g.typography->spans) if (span.style.color) return R::ExtendedPath;
    }
    if (g.bitmap_brush && g.bitmap_brush->device && g.bitmap_brush->device->incoming_angle) return R::ExtendedPath;
    if (g.geometry && g.geometry->stroke_lineage()) {
        const auto& runs=g.geometry->stroke_lineage()->runs;
        if (runs.empty()) {
            const auto& run=*g.geometry->stroke_lineage();
            if (run.points.size()>1U && run.points[1].arc==run.first()) return R::ExtendedPath;
            return R::Phase;
        }
        if (!g.geometry->all_closed()) return R::ExtendedPath;
        for (const auto& run:runs) if (run.hidden) return R::HiddenPhase;
        // Reversed maps require a reader that understands descending owner arcs.
        for (const auto& run:runs) if (run.reversed_local()) return R::ReversePhase;
        return R::ClosedPhase;
    }
    if (g.bitmap_brush && g.bitmap_brush->device) return R::Device;
    if (g.typography && g.typography->guide && (!g.typography->spans.empty() || g.typography->right_to_left)) return R::RichPath;
    if (g.bitmap_brush && g.bitmap_brush->pipe) return R::Pipe;
    if ((g.geometry && g.geometry->parametric_kind()==ParametricKind::Chamfer) || (g.typography && g.typography->right_to_left)) return R::Layout;
    if (g.geometry && g.geometry->parametric_kind()!=ParametricKind::None) return R::Parametric;
    if (g.typography) {
        const auto& t=*g.typography;
        if (t.antialias || t.wrap_width!=0.0 || t.paint_layers) return R::Studio;
        for (const auto& span:t.spans) if (span.style.color) return R::Studio;
        if (!t.spans.empty()) return R::Rich;
    }
    if (g.object_appearance) return R::Object;
    if (g.bitmap_brush) return R::Bitmap;
    if (!g.width_profile.empty() || g.nib_aspect!=1.0 || g.nib_angle!=0.0 || g.fill_feather!=0.0 ||
        g.fill_texture || g.stroke_texture || g.live_text || (g.typography && g.typography->shaped_glyphs)) return R::Detail;
    if (!g.visible || g.locked || g.stroke_placement!=StrokePlacement::Center || g.stroke_pattern!=StrokePattern::Solid ||
        g.fill_transform || (g.typography && g.typography->guide)) return R::Advanced;
    if (g.kind>GraphicKind::Bezier || !g.gradient_stops.empty() || g.gradient_axis || g.typography) return R::Extended;
    return R::Legacy;
}
// Inspect each reachable object at most once; the maximum level is absorbing.
[[nodiscard]] inline GraphicRevision required_graphic_revision(const Graphic& g) noexcept {
    auto level=local_graphic_revision(g);
    if (g.children && level!=GraphicRevision::ExtendedPath) for (const auto& child:*g.children) {
        level=std::max(level,required_graphic_revision(child));
        if (level==GraphicRevision::ExtendedPath) break;
    }
    return level;
}
} // namespace cs
