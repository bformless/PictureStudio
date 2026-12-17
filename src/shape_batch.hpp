#pragma once

#include "vector_construction.hpp"
#include "object_presentation.hpp"

namespace cs {
// Parameters are optional so a mixed selection never implicitly copies the first object's value.
struct ShapeBatchEdit {
    ParametricKind kind=ParametricKind::None;
    std::optional<unsigned> count;
    std::optional<double> first,second;
};
// Require homogeneous explicitly identified roots; arbitrary paths are never adopted implicitly.
[[nodiscard]] inline ParametricKind shape_batch_kind(std::span<const Graphic> objects,std::span<const std::size_t> ids) {
    validate_object_set(objects,ids,2);
    const auto kind=graphic_parametric_kind(objects[ids.front()]);
    if (kind==ParametricKind::None||kind==ParametricKind::Ellipse) throw std::invalid_argument("Select matching editable parameterized shapes (not ellipses or arbitrary paths)");
    for (const auto i:ids) {
        require_object_editable(objects[i]);
        if (graphic_parametric_kind(objects[i])!=kind) throw std::invalid_argument("Selected shapes must have the same generator");
    }
    return kind;
}
// Check the allowed parameter subset and domain before copying or rebuilding any shape.
inline void validate_shape_batch(const ShapeBatchEdit& edit) {
    // Validate optional normalized fractions only when they were supplied.
    const auto range=[](const std::optional<double>& v,double low,double high) {
        return !v||(*v>=low&&*v<=high);
    };
    const bool count_ok=!edit.count||(*edit.count>=3U&&*edit.count<=radial_point_limit);
    bool ok=false;
    switch (edit.kind) {
    case ParametricKind::Rectangle:ok=!edit.count&&range(edit.first,0,.5)&&range(edit.second,0,.5);break;
    case ParametricKind::Polygon:ok=count_ok&&!edit.first&&!edit.second;break;
    case ParametricKind::Star:ok=count_ok&&range(edit.first,.01,.99)&&!edit.second;break;
    case ParametricKind::Ring:ok=!edit.count&&range(edit.first,.01,.99)&&!edit.second;break;
    case ParametricKind::Arrow:case ParametricKind::Cross:ok=!edit.count&&range(edit.first,.05,.95)&&range(edit.second,.05,.95);break;
    case ParametricKind::Trapezoid:ok=!edit.count&&range(edit.first,.05,2)&&!edit.second;break;
    case ParametricKind::Chamfer:ok=!edit.count&&range(edit.first,.01,.99)&&range(edit.second,.01,.99);break;
    default:break;
    }
    if (!ok) throw std::invalid_argument("Invalid shared generator parameters");
}
// Treat roundoff of recovered normalized generator parameters as an unchanged value.
// This fixed 64-epsilon envelope is not a geometric snapping tolerance.
[[nodiscard]] inline bool same_shape_parameter(double a,double b) noexcept {
    return std::abs(a-b)<=64.0*std::numeric_limits<double>::epsilon()*std::max({1.0,std::abs(a),std::abs(b)});
}
// Apply independent parameter changes in the original affine frame of each root.
[[nodiscard]] inline Graphic edit_shape_parameters(Graphic g,const ShapeBatchEdit& edit) {
    validate_shape_batch(edit);require_object_editable(g);
    if (graphic_parametric_kind(g)!=edit.kind) throw std::invalid_argument("Shape generator mismatch");
    switch (edit.kind) {
    case ParametricKind::Rectangle: {
        auto f=graphic_rounded_frame(g);const auto x=edit.first.value_or(f.rx),y=edit.second.value_or(f.ry);
        if (same_shape_parameter(x,f.rx)&&same_shape_parameter(y,f.ry)) return g;
        return change_corner_radii(std::move(g),x*std::hypot(f.u.x,f.u.y),y*std::hypot(f.v.x,f.v.y));
    }
    case ParametricKind::Polygon: {
        const auto f=graphic_polygon_frame(g);const auto old=static_cast<unsigned>(g.geometry->contours().front().nodes.size());
        const auto count=edit.count.value_or(old);if (count==old) return g;
        return change_polygon_frame(std::move(g),f,count);
    }
    case ParametricKind::Star: {
        auto f=graphic_star_frame(g);const auto count=edit.count.value_or(f.points);const auto ratio=edit.first.value_or(f.inner_ratio);
        if (count==f.points&&same_shape_parameter(ratio,f.inner_ratio)) return g;
        f.points=count;f.inner_ratio=ratio;return change_star_frame(std::move(g),f);
    }
    case ParametricKind::Ring: {
        auto f=graphic_ring_frame(g);const auto ratio=edit.first.value_or(f.inner_ratio);if (same_shape_parameter(ratio,f.inner_ratio)) return g;
        f.inner_ratio=ratio;return change_ring_frame(std::move(g),f);
    }
    case ParametricKind::Arrow: {
        auto f=graphic_arrow_frame(g);const auto a=edit.first.value_or(f.head_fraction),b=edit.second.value_or(f.shaft_fraction);
        if (same_shape_parameter(a,f.head_fraction)&&same_shape_parameter(b,f.shaft_fraction)) return g;
        f.head_fraction=a;f.shaft_fraction=b;return change_arrow_frame(std::move(g),f);
    }
    case ParametricKind::Trapezoid: {
        auto f=graphic_trapezoid_frame(g);const auto a=edit.first.value_or(f.top_ratio);if (same_shape_parameter(a,f.top_ratio)) return g;
        f.top_ratio=a;return change_trapezoid_frame(std::move(g),f);
    }
    case ParametricKind::Cross: {
        auto f=graphic_cross_frame(g);const auto a=edit.first.value_or(f.x_ratio),b=edit.second.value_or(f.y_ratio);
        if (same_shape_parameter(a,f.x_ratio)&&same_shape_parameter(b,f.y_ratio)) return g;
        f.x_ratio=a;f.y_ratio=b;return change_cross_frame(std::move(g),f);
    }
    case ParametricKind::Chamfer: {
        auto f=graphic_chamfer_frame(g);const auto a=edit.first.value_or(f.x_ratio),b=edit.second.value_or(f.y_ratio);
        if (same_shape_parameter(a,f.x_ratio)&&same_shape_parameter(b,f.y_ratio)) return g;
        f.x_ratio=a;f.y_ratio=b;return change_chamfer_frame(std::move(g),f);
    }
    default:throw std::invalid_argument("Unsupported shared generator");
    }
}
// Stage the complete selected-root set; publish nothing on invalid or unrepresentable edits.
// A no-op returns nullopt so callers do not create an empty undo entry.
[[nodiscard]] inline std::optional<std::vector<Graphic>> edit_shape_set(std::span<const Graphic> objects,std::span<const std::size_t> ids,const ShapeBatchEdit& edit) {
    if (shape_batch_kind(objects,ids)!=edit.kind) throw std::invalid_argument("Shape generator mismatch");
    validate_shape_batch(edit);
    if (!edit.count&&!edit.first&&!edit.second) return std::nullopt;
    std::vector<Graphic> next(objects.begin(),objects.end());bool changed=false;
    for (const auto i:ids) {
        auto value=edit_shape_parameters(next[i],edit);
        changed|=value.geometry!=next[i].geometry;
        next[i]=std::move(value);
    }
    if (!changed) return std::nullopt;
    validate_graphics(next);return next;
}
// Require explicit disjoint editable targets with a common generator.
[[nodiscard]] inline ParametricKind addressed_shape_kind(std::span<const Graphic> objects,std::span<const PresentationTarget> targets) {
    validate_addressed_presentations(objects,targets);
    if (targets.size()<2U) throw std::invalid_argument("Select at least two shapes");
    const auto kind=graphic_parametric_kind(*object_at(objects[targets.front().root],targets.front().address));
    if (kind==ParametricKind::None || kind==ParametricKind::Ellipse) throw std::invalid_argument("Select editable parameterized shapes");
    for (const auto& t:targets) if (graphic_parametric_kind(*object_at(objects[t.root],t.address))!=kind)
        throw std::invalid_argument("Selected shapes must have the same generator");
    return kind;
}
// Rebuild only addressed descendants on a private snapshot; leave other objects intact.
[[nodiscard]] inline std::optional<std::vector<Graphic>> edit_addressed_shape_set(const std::vector<Graphic>& objects,
        std::span<const PresentationTarget> targets,const ShapeBatchEdit& edit) {
    if (addressed_shape_kind(objects,targets)!=edit.kind) throw std::invalid_argument("Shape generator mismatch");
    validate_shape_batch(edit);
    if (!edit.count && !edit.first && !edit.second) return std::nullopt;
    std::optional<std::vector<Graphic>> next;
    for (const auto& t:targets) {
        const auto& old=*object_at(objects[t.root],t.address);
        auto value=edit_shape_parameters(old,edit);
        if (value.geometry==old.geometry) continue;
        if (!next) next=objects;
        auto& root=(*next)[t.root];root=replace_descendant(root,t.address,std::move(value));
    }
    if (next) validate_graphics(*next);
    return next;
}
} // namespace cs
