#pragma once

#include "document.hpp"
#include "workspace_guides.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace cs {
// Return a snapped delta and the document coordinate used for its alignment.
struct AlignmentSnap { int delta=0;std::optional<int> line; };

// Collect a bounded set of fixed alignment anchors before a drag begins.
struct AlignmentTargets {
    std::vector<int> x,y;
    // Add edges and integer centers, checking the coordinate representation.
    void add(Rect r) {
        if (r.w<1 || r.h<1) return;
        // Bound each edge before narrowing.
        const auto append=[](std::vector<int>& out,int origin,int size) {
            for (const auto p:{static_cast<std::int64_t>(origin),static_cast<std::int64_t>(origin)+size/2,static_cast<std::int64_t>(origin)+size})
                if (p>=std::numeric_limits<int>::min() && p<=std::numeric_limits<int>::max()) out.push_back(static_cast<int>(p));
        };
        append(x,r.x,r.w);append(y,r.y,r.h);
    }
    // Sort once and remove duplicates for logarithmic nearest-neighbor queries.
    void finish() {
        // Canonicalize one axis.
        const auto order=[](std::vector<int>& a) {std::sort(a.begin(),a.end());a.erase(std::unique(a.begin(),a.end()),a.end());};
        order(x);order(y);
    }
};

// Include the canvas, session guides, and visible nonmoving top-level objects.
[[nodiscard]] inline AlignmentTargets collect_alignment_targets(const Document& document,const WorkspaceGuides& guides,
    std::optional<std::size_t> root={},std::span<const std::size_t> roots={}) {
    AlignmentTargets targets;targets.add(document.canvas_bounds());
    for (const auto x:guides.positions(GuideAxis::Vertical)) if (x>=0 && x<=document.width()) targets.x.push_back(x);
    for (const auto y:guides.positions(GuideAxis::Horizontal)) if (y>=0 && y<=document.height()) targets.y.push_back(y);
    for (std::size_t i=0;i<document.layer_count();++i) {
        const auto& layer=document.layer(i);
        if (layer.kind()!=LayerKind::Vector || !layer.visible() || !layer.opacity_units()) continue;
        const auto& objects=layer.graphics();
        for (std::size_t j=0;j<objects.size();++j) {
            if (!objects[j].visible) continue;
            if (i==document.selected() && ((root && *root==j) || std::binary_search(roots.begin(),roots.end(),j))) continue;
            targets.add(objects[j].bounds);
        }
    }
    targets.finish();return targets;
}

// Snap one or three moving anchors to the nearest fixed anchor or grid within six screen pixels.
// A 24-image-pixel cap avoids excessive corrections at very low zoom. Ties use the smaller target.
[[nodiscard]] inline AlignmentSnap snap_alignment(std::span<const int> fixed,int origin,int size,int delta,double zoom,int grid=0) noexcept {
    AlignmentSnap out{delta,{}};
    if (!std::isfinite(zoom) || zoom<=0 || size<0 || (size>0 && delta==0)) return out;
    const auto leading=static_cast<std::int64_t>(origin)+delta;
    const std::array<std::int64_t,3> anchors{leading,leading+size/2,leading+size};
    const double limit=std::min(24.0,6.0/zoom);
    auto best=std::numeric_limits<std::int64_t>::max();
    for (std::size_t i=0;i<(size?anchors.size():1U);++i) {
        const auto anchor=anchors[i];
        // Compare a candidate in wide arithmetic, then keep the closest stable target.
        const auto consider=[&](std::int64_t candidate) noexcept {
            const auto correction=candidate-anchor;
            const auto magnitude=correction<0?-correction:correction;
            const auto next=static_cast<std::int64_t>(delta)+correction;
            if (static_cast<double>(magnitude)>limit || next<std::numeric_limits<int>::min() || next>std::numeric_limits<int>::max() ||
                candidate<std::numeric_limits<int>::min() || candidate>std::numeric_limits<int>::max()) return;
            if (magnitude<best || (magnitude==best && (!out.line || candidate<*out.line))) {
                best=magnitude;out={static_cast<int>(next),static_cast<int>(candidate)};
            }
        };
        // Only the two neighbors can minimize distance on the sorted axis.
        const auto right=std::lower_bound(fixed.begin(),fixed.end(),anchor);
        if (right!=fixed.end()) consider(*right);
        if (right!=fixed.begin()) consider(*(right-1));
        if (grid>0) {
            auto q=anchor/grid;
            if (anchor<0 && anchor%grid) --q;
            consider(q*grid);consider((q+1)*grid);
        }
    }
    return out;
}

// Compute a positive integral size preserving the original aspect ratio to pixel rounding.
// The requested width or height is authoritative unless the other dimension reaches its limit.
[[nodiscard]] inline Point proportional_size(Point original,Point requested,bool width_controls) {
    if (!valid_image_dimensions(original.x,original.y) || !valid_image_dimensions(requested.x,requested.y))
        throw std::invalid_argument("Invalid aspect-locked dimensions");
    // Use wide integer products and round nearest without floating-point drift.
    const auto scaled=[](int value,int numerator,int denominator) noexcept {
        return (static_cast<std::int64_t>(value)*numerator+denominator/2)/denominator;
    };
    if (width_controls) {
        const auto h=scaled(requested.x,original.y,original.x);
        if (h<=max_dimension) return {requested.x,static_cast<int>(std::max<std::int64_t>(1,h))};
        return {static_cast<int>(std::max<std::int64_t>(1,scaled(max_dimension,original.x,original.y))),max_dimension};
    }
    const auto w=scaled(requested.y,original.x,original.y);
    if (w<=max_dimension) return {static_cast<int>(std::max<std::int64_t>(1,w)),requested.y};
    return {max_dimension,static_cast<int>(std::max<std::int64_t>(1,scaled(max_dimension,original.y,original.x)))};
}
} // namespace cs
