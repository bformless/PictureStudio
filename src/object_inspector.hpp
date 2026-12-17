#pragma once

#include "object_presentation.hpp"

namespace cs {
// Track the exact common value of applicable objects, never just the first object.
template<class T> struct InspectorValue {
    std::size_t count=0;
    std::optional<T> common;
    // Include another applicable value; once mixed, the result stays mixed.
    void add(const T& value) {
        if (count==0U) common=value;
        else if (common&&*common!=value) common.reset();
        ++count;
    }
};

// Compare immutable texture payloads and their exact spatial mapping, not pointer identity.
struct InspectorTexture {
    std::optional<TexturePattern> pattern;
    // Independently loaded but sample-identical patterns are common values.
    [[nodiscard]] bool operator==(const InspectorTexture& other)const noexcept{
        return equal_texture_pattern(pattern,other.pattern);
    }
};

// Summarize actual appearance-edit targets, with explicit applicability counts.
struct ObjectInspectorSummary {
    std::size_t roots=0,leaves=0,visited=0;
    InspectorValue<Pixel> stroke,fill,fill_end;
    InspectorValue<std::vector<GradientStop>> gradient_stops;
    InspectorValue<std::optional<std::array<VectorPoint,2>>> gradient_axis;
    RootPresentationSummary leaf_presentation;
    std::size_t effectively_hidden=0,effectively_locked=0;
    InspectorValue<int> stroke_width;
    InspectorValue<unsigned> stroke_pattern,stroke_placement,fill_mode;
    InspectorValue<std::size_t> profile_knots;
    InspectorValue<std::vector<WidthStop>> width_profile;
    InspectorValue<unsigned> font_weight,font_alignment;
    InspectorValue<double> font_wrap_width;
    InspectorValue<std::vector<TextStyleSpan>> font_spans;
    InspectorValue<bool> font_italic,font_underline,font_strikeout,font_rtl,font_antialias;
    InspectorValue<bool> stroke_texture,fill_texture,filled,bitmap_tip,bitmap_tint;
    InspectorValue<InspectorTexture> stroke_pattern_texture,fill_pattern_texture;
    InspectorValue<std::optional<VectorAffine>> fill_mapping;
    InspectorValue<double> bitmap_spacing;
    InspectorValue<double> feather,font_height,font_tracking,font_line_spacing,nib_aspect,nib_angle;
    InspectorValue<std::string> font_family;
};

// Visit a bounded hierarchy, excluding linked text guides and Boolean operands.
inline void inspect_object(ObjectInspectorSummary& result,const Graphic& g,unsigned depth=0,bool hidden=false,bool locked=false) {
    if (depth>8U||++result.visited>max_graphics_per_layer) throw std::length_error("Inspector hierarchy exceeds budget");
    hidden=hidden||!g.visible;locked=locked||g.locked;
    if (g.kind==GraphicKind::Group) {
        const std::size_t first=g.live_text?1U:0U;
        if (!g.children||g.children->size()<=first) throw std::invalid_argument("Invalid inspector group");
        for (std::size_t i=first;i<g.children->size();++i) inspect_object(result,(*g.children)[i],depth+1U,hidden,locked);
        return;
    }
    ++result.leaves;
    result.effectively_hidden+=static_cast<std::size_t>(hidden);
    result.effectively_locked+=static_cast<std::size_t>(locked);
    append_presentation_summary(result.leaf_presentation,current_object_appearance(g));
    if (g.kind!=GraphicKind::Boolean) {
        result.stroke.add(g.stroke);
        if (g.kind!=GraphicKind::Text) {
            result.stroke_width.add(g.stroke_width);result.stroke_pattern.add(static_cast<unsigned>(g.stroke_pattern));
            result.stroke_placement.add(static_cast<unsigned>(g.stroke_placement));
            result.nib_aspect.add(g.nib_aspect);result.nib_angle.add(g.nib_angle);
        }
        result.profile_knots.add(g.width_profile.size());result.width_profile.add(g.width_profile);result.stroke_texture.add(g.stroke_texture.has_value());result.stroke_pattern_texture.add({g.stroke_texture});
        if(g.kind!=GraphicKind::Text){result.bitmap_tip.add(g.bitmap_brush.has_value());if(g.bitmap_brush){result.bitmap_spacing.add(g.bitmap_brush->spacing);result.bitmap_tint.add(g.bitmap_brush->tint);}}
    }
    if (fillable_graphic(g)) {
        result.fill.add(g.fill);result.fill_mode.add(static_cast<unsigned>(g.fill_mode));result.filled.add(g.filled);result.feather.add(g.fill_feather);result.fill_texture.add(g.fill_texture.has_value());result.fill_pattern_texture.add({g.fill_texture});result.fill_mapping.add(g.fill_transform);
        if(g.fill_mode!=FillMode::Solid)result.fill_end.add(g.fill_end);
        if(g.fill_mode>=FillMode::Horizontal&&g.fill_mode<=FillMode::Radial){result.gradient_stops.add(g.gradient_stops);result.gradient_axis.add(g.gradient_axis);}
    }
    if (g.typography) {
        const auto& t=*g.typography;
        result.font_family.add(t.family);result.font_height.add(t.height);result.font_weight.add(t.weight);
        result.font_italic.add(t.italic);result.font_underline.add(t.underline);result.font_strikeout.add(t.strikeout);result.font_rtl.add(t.right_to_left);
        result.font_alignment.add(t.alignment);result.font_wrap_width.add(t.wrap_width);result.font_spans.add(t.spans);
        result.font_tracking.add(t.tracking);result.font_line_spacing.add(t.line_spacing);result.font_antialias.add(t.antialias);
    }
}

// Validate the selected top-level set before any hierarchy inspection.
[[nodiscard]] inline ObjectInspectorSummary inspect_objects(std::span<const Graphic> objects,std::span<const std::size_t> ids) {
    validate_object_set(objects,ids);
    ObjectInspectorSummary result;result.roots=ids.size();
    for (const auto i:ids) inspect_object(result,objects[i]);
    finish_presentation_summary(result.leaf_presentation);return result;
}

// Inspect one selected group or leaf, including a subselected child.
[[nodiscard]] inline ObjectInspectorSummary inspect_object_selection(const Graphic& g) {
    ObjectInspectorSummary result;result.roots=1U;inspect_object(result,g);finish_presentation_summary(result.leaf_presentation);return result;
}
} // namespace cs
