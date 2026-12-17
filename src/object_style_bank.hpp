#pragma once

#include "vector_detail.hpp"
#include <array>
#include <iosfwd>
#include <string>

namespace cs {
// Geometry-free snapshot of one non-text path's appearance; spatial maps use the source bounds.
struct ObjectStyle {
    Rect reference;
    Pixel stroke=0,fill=0,fill_end=0;
    FillMode fill_mode=FillMode::Solid;
    int stroke_width=1;
    bool filled=false;
    StrokePlacement placement=StrokePlacement::Center;
    StrokePattern pattern=StrokePattern::Solid;
    std::vector<GradientStop> stops;
    std::optional<std::array<VectorPoint,2>> axis;
    std::optional<VectorAffine> transform;
    std::vector<WidthStop> profile;
    double aspect=1,angle=0,feather=0;
    std::optional<TexturePattern> fill_texture,stroke_texture;
    std::optional<BitmapBrush> bitmap;
    bool closed=true;
    std::string name="Path style";
};
// Fixed-slot bank with a fixed number of independent immutable resource snapshots.
using ObjectStyleBank=std::array<std::optional<ObjectStyle>,8>;

// Validate the supported leaf type without converting geometry or flattening a group.
inline void require_style_path(const Graphic& g) {
    validate_graphic(g);
    require_object_editable(g);
    if (g.kind!=GraphicKind::VectorPath || g.typography) throw std::invalid_argument("Object styles require a non-text vector path");
}

// Capture presentation only; never retain source geometry, text, visibility or locks.
[[nodiscard]] inline ObjectStyle capture_object_style(const Graphic& g) {
    require_style_path(g);
    return {g.bounds,g.stroke,g.fill,g.fill_end,g.fill_mode,g.stroke_width,g.filled,g.stroke_placement,g.stroke_pattern,
        g.gradient_stops,g.gradient_axis,g.fill_transform,g.width_profile,g.nib_aspect,g.nib_angle,g.fill_feather,
        g.fill_texture,g.stroke_texture,g.bitmap_brush,g.geometry->all_closed(),"Path style"};
}

// Map source-bound fill coordinates to the target bounds; preserve widths in canvas pixels.
[[nodiscard]] inline VectorAffine object_style_mapping(Rect from,Rect to) {
    if (from.w<=0 || from.h<=0 || to.w<=0 || to.h<=0) throw std::invalid_argument("Spatial styles require nondegenerate path bounds");
    const double sx=static_cast<double>(to.w)/from.w,sy=static_cast<double>(to.h)/from.h;
    const VectorAffine map{sx,0,0,sy,to.x-sx*from.x,to.y-sy*from.y};
    validate_affine(map);return map;
}

// Copy appearance values without modifying geometry or mapping coordinates.
inline void assign_object_appearance(Graphic& g,const ObjectStyle& style) {
    g.stroke=style.stroke;g.fill=style.fill;g.fill_end=style.fill_end;g.fill_mode=style.fill_mode;
    g.stroke_width=style.stroke_width;g.filled=style.filled;g.stroke_placement=style.placement;g.stroke_pattern=style.pattern;
    g.gradient_stops=style.stops;g.gradient_axis=style.axis;g.fill_transform=style.transform;
    g.width_profile=style.profile;g.nib_aspect=style.aspect;g.nib_angle=style.angle;g.fill_feather=style.feather;
    g.fill_texture=style.fill_texture;g.stroke_texture=style.stroke_texture;g.bitmap_brush=style.bitmap;
}

// Validate the persistent reference frame and UTF-8 slot name.
inline void validate_object_style_metadata(const ObjectStyle& style) {
    const auto r=style.reference;
    if (r.x<-200000 || r.x>200000 || r.y<-200000 || r.y>200000 || r.w<1 || r.w>200000 || r.h<1 || r.h>200000 ||
        r.x+r.w>200001 || r.y+r.h>200001 || style.name.empty() || style.name.size()>128U ||
        style.name.find('\0')!=std::string::npos || !valid_utf8(style.name)) throw std::invalid_argument("Invalid object style metadata");
}

// Use a small canonical path as a codec carrier, never the source object's geometry.
[[nodiscard]] inline Graphic object_style_carrier(const ObjectStyle& style) {
    validate_object_style_metadata(style);
    VectorContour contour{false,style.closed,{{0,0},{1,1}}};
    if (style.closed) contour.nodes={{0,0},{1,0},{1,1},{0,1}};
    auto g=path_graphic(make_vector_geometry({std::move(contour)}),0,0,1,false);
    assign_object_appearance(g,style);validate_graphic(g);return g;
}

// Persist validated, named style slots using a versioned independent stream format.
void write_object_style_bank(std::ostream& stream,const ObjectStyleBank& bank);
// Decode and validate the entire library before returning it to the caller.
[[nodiscard]] ObjectStyleBank read_object_style_bank(std::istream& stream);

// Replace the supported appearance atomically, retaining exact target path and editor metadata.
[[nodiscard]] inline Graphic apply_object_style(Graphic g,const ObjectStyle& style) {
    require_style_path(g);validate_object_style_metadata(style);
    assign_object_appearance(g,style);
    if (g.gradient_axis || g.fill_transform || g.fill_texture || g.stroke_texture) {
        const auto m=object_style_mapping(style.reference,g.bounds);
        if (g.gradient_axis) for (auto& p:*g.gradient_axis) p=affine_point(m,p);
        if (g.fill_transform) g.fill_transform=compose_affine(m,*g.fill_transform);
        if (g.fill_texture) g.fill_texture->transform=compose_affine(m,g.fill_texture->transform);
        if (g.stroke_texture) g.stroke_texture->transform=compose_affine(m,g.stroke_texture->transform);
    }
    validate_graphic(g);return g;
}

// Stage a noncontiguous selection in its original z-order; reject incompatible targets together.
[[nodiscard]] inline std::vector<Graphic> object_style_set(std::vector<Graphic> objects,
        std::span<const std::size_t> ids,const ObjectStyle& style) {
    validate_object_set(objects,ids);
    for (const auto i:ids) require_style_path(objects[i]);
    for (const auto i:ids) objects[i]=apply_object_style(std::move(objects[i]),style);
    validate_graphics(objects);return objects;
}
} // namespace cs
