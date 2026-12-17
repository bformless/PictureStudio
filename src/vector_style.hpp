#pragma once

#include <utility>
#include "vector_detail.hpp"
#include "object_presentation.hpp"
#include "studio_presets.hpp"

namespace cs {
// Identify appearance edits independently of native menu identifiers.
enum class AppearanceOp {
    Recolor, ToggleFill, Narrow, Widen, Solid, Horizontal, Vertical,
    StrokeColor, FillColor, NoStroke, NoFill, Width, GradientStop,
    GradientClear, GradientAxis, GradientEnd, StrokePreset, WidthDelta,
    TransformedFill, ResetProfile, Nib, Feather, FillTexture, StrokeTexture,
    ClearFillTexture, ClearStrokeTexture, LibraryStroke, BitmapTip, ClearBitmapTip
};

// Carry one checked command's parameters; unused fields have no effect.
struct AppearanceEdit {
    AppearanceOp operation=AppearanceOp::Recolor;
    Pixel color=0;
    int width=1;
    StrokePattern pattern=StrokePattern::Solid;
    StrokePlacement placement=StrokePlacement::Center;
    GradientStop stop{};
    std::array<VectorPoint,2> axis{};
    FillMode mode=FillMode::Solid;
    VectorAffine transform{};
    double aspect=1,angle=0,feather=0;
    std::optional<TexturePattern> texture;
    std::optional<BrushPreset> brush;
    std::optional<BitmapBrush> bitmap_brush;
};

// Use the first leaf (first text run for a live group) for shared dialog defaults.
[[nodiscard]] inline const Graphic& appearance_reference(const Graphic& g) {
    const Graphic* current=&g;
    while (current->kind==GraphicKind::Group) current=&(*current->children)[current->live_text?1U:0U];
    return *current;
}

// Apply a style without modifying source geometry or metadata except on required conversion.
[[nodiscard]] inline Graphic apply_appearance(Graphic g,const AppearanceEdit& edit) {
    validate_graphic(g);
    require_object_editable(g);
    if (g.kind==GraphicKind::Group) {
        // A linked text group styles its runs, not the guide; preserve all layout metadata.
        auto children=*g.children;
        const std::size_t first=g.live_text?1U:0U;
        for (std::size_t i=first;i<children.size();++i) children[i]=apply_appearance(std::move(children[i]),edit);
        const auto rebuilt=group_graphic(std::exchange(children,{}));g.children=rebuilt.children;g.bounds=rebuilt.bounds;
        validate_graphic(g);return g;
    }
    const bool boolean=g.kind==GraphicKind::Boolean;
    // Reject incompatible fill operations before altering any staged object.
    const auto require_fill=[&g]() {
        if (!fillable_graphic(g)) throw std::invalid_argument("Fill requires closed geometry");
    };
    // Boolean expressions own no stroke.
    const auto require_stroke=[&]() {
        if (boolean) throw std::invalid_argument("Boolean objects use fill-only appearance");
    };
    // Conversion is only necessary for legacy primitives, never for outline text.
    const auto ensure_path=[&g]() {
        if (!g.geometry) g=as_vector_path(std::move(g),true);
    };
    // Preserve other fill properties while selecting a new gradient family.
    const auto prepare_gradient=[&]() {
        require_fill();
        if (g.kind==GraphicKind::Rectangle || g.kind==GraphicKind::Ellipse) ensure_path();
        g.fill_texture.reset();
        if ((g.fill_mode>=FillMode::Checker && edit.operation!=AppearanceOp::GradientEnd) || g.fill_mode==FillMode::Solid ||
            (edit.operation==AppearanceOp::GradientAxis && g.fill_transform)) {
            g.fill_mode=FillMode::Horizontal;g.fill_transform.reset();
        }
        g.filled=true;
    };
    switch (edit.operation) {
        case AppearanceOp::Recolor:
            if (!boolean) g.stroke=edit.color;
            g.fill=edit.color;break;
        case AppearanceOp::ToggleFill:
            require_fill();if (boolean) throw std::invalid_argument("Boolean objects require a fill");
            g.filled=!g.filled;break;
        case AppearanceOp::Narrow:case AppearanceOp::Widen:case AppearanceOp::WidthDelta:
            require_stroke();
            if (g.kind==GraphicKind::Text || (edit.operation==AppearanceOp::WidthDelta && (edit.width < -255 || edit.width > 255)))
                throw std::invalid_argument("Invalid whole stroke adjustment");
            g.stroke_width=std::clamp(g.stroke_width+(edit.operation==AppearanceOp::Narrow?-1:edit.operation==AppearanceOp::Widen?1:edit.width),1,256);break;
        case AppearanceOp::Solid:case AppearanceOp::Horizontal:case AppearanceOp::Vertical:
            require_fill();g.filled=true;g.gradient_axis.reset();g.fill_transform.reset();g.fill_texture.reset();
            if (edit.operation==AppearanceOp::Solid) {g.fill_mode=FillMode::Solid;g.gradient_stops.clear();}
            else {g.fill_mode=edit.operation==AppearanceOp::Horizontal?FillMode::Horizontal:FillMode::Vertical;g.fill_end=edit.color;}
            break;
        case AppearanceOp::StrokeColor:require_stroke();g.stroke=edit.color;break;
        case AppearanceOp::FillColor:require_fill();g.fill=edit.color;g.filled=true;break;
        case AppearanceOp::NoStroke:
            require_stroke();if (g.kind==GraphicKind::Rectangle || g.kind==GraphicKind::Ellipse) ensure_path();
            g.stroke=0;break;
        case AppearanceOp::NoFill:
            require_fill();if (boolean) throw std::invalid_argument("Boolean objects require a fill");g.filled=false;break;
        case AppearanceOp::Width:
            require_stroke();if (g.kind==GraphicKind::Text) throw std::invalid_argument("Legacy text has no editable stroke width");
            g.stroke_width=edit.width;break;
        case AppearanceOp::GradientStop: {
            prepare_gradient();
            // Insert or replace the quantized position, preserving sorted order.
            const auto at=std::lower_bound(g.gradient_stops.begin(),g.gradient_stops.end(),edit.stop.position,
                [](const GradientStop& entry,std::uint16_t key){return entry.position<key;});
            if (at!=g.gradient_stops.end() && at->position==edit.stop.position) *at=edit.stop;
            else g.gradient_stops.insert(at,edit.stop);
            break;
        }
        case AppearanceOp::GradientClear:prepare_gradient();g.gradient_stops.clear();break;
        case AppearanceOp::GradientAxis:prepare_gradient();g.gradient_axis=edit.axis;break;
        case AppearanceOp::GradientEnd:prepare_gradient();g.fill_end=edit.color;break;
        case AppearanceOp::StrokePreset:
            require_stroke();ensure_path();g.stroke_width=edit.width;g.stroke_pattern=edit.pattern;g.stroke_placement=edit.placement;break;
        case AppearanceOp::LibraryStroke:
            require_stroke();ensure_path();
            if (!edit.brush) throw std::invalid_argument("Missing brush preset");
            validate_brush_preset(*edit.brush);
            g.stroke_width=edit.brush->width;g.stroke_pattern=edit.brush->pattern;g.stroke_placement=edit.brush->placement;
            g.nib_aspect=edit.brush->aspect;g.nib_angle=edit.brush->angle;g.width_profile=edit.brush->profile;
            // Numeric presets restore a numeric stroke; bitmap presets restore their immutable tip.
            g.bitmap_brush=edit.brush->pipe?std::optional<BitmapBrush>(bitmap_pipe_tip(edit.brush->pipe,edit.brush->pipe_spacing,edit.brush->pipe_seed)):edit.brush->bitmap;break;
        case AppearanceOp::TransformedFill:
            require_fill();if (!boolean) ensure_path();
            if (edit.mode<FillMode::Radial || edit.mode>FillMode::Stripes) throw std::invalid_argument("Invalid transformed fill type");
            g.fill_texture.reset();g.fill_mode=edit.mode;g.fill_transform=edit.transform;g.filled=true;g.fill_end=edit.color;g.gradient_axis.reset();
            if (edit.mode!=FillMode::Radial) g.gradient_stops.clear();
            break;
        case AppearanceOp::ResetProfile:require_stroke();g.width_profile.clear();break;
        case AppearanceOp::Nib:require_stroke();ensure_path();g.nib_aspect=edit.aspect;g.nib_angle=edit.angle;break;
        case AppearanceOp::Feather:require_fill();ensure_path();g.fill_feather=edit.feather;break;
        case AppearanceOp::FillTexture:
            require_fill();if (!boolean) ensure_path();
            if (!edit.texture) throw std::invalid_argument("Missing fill texture");
            g.fill_mode=FillMode::Solid;g.gradient_stops.clear();g.gradient_axis.reset();g.fill_transform.reset();g.fill_texture=edit.texture;g.filled=true;g.fill|=0xff000000U;break;
        case AppearanceOp::StrokeTexture:
            require_stroke();ensure_path();if (!edit.texture) throw std::invalid_argument("Missing stroke texture");
            g.stroke_texture=edit.texture;g.stroke|=0xff000000U;break;
        case AppearanceOp::ClearFillTexture:g.fill_texture.reset();break;
        case AppearanceOp::ClearStrokeTexture:require_stroke();g.stroke_texture.reset();break;
        case AppearanceOp::BitmapTip:
            require_stroke();ensure_path();if (!edit.bitmap_brush) throw std::invalid_argument("Missing bitmap brush tip");
            g.bitmap_brush=edit.bitmap_brush;if (!(g.stroke>>24U)) g.stroke|=0xff000000U;break;
        case AppearanceOp::ClearBitmapTip:require_stroke();g.bitmap_brush.reset();break;
        default:throw std::invalid_argument("Unknown appearance operation");
    }
    validate_graphic(g);return g;
}

// Stage a noncontiguous root selection, preserving z-order and rejecting the whole edit on failure.
[[nodiscard]] inline std::vector<Graphic> appearance_set(std::vector<Graphic> objects,
        std::span<const std::size_t> ids,const AppearanceEdit& edit) {
    validate_object_set(objects,ids);
    for (const auto i:ids) require_object_editable(objects[i]);
    for (const auto i:ids) objects[i]=apply_appearance(std::move(objects[i]),edit);
    validate_graphics(objects);return objects;
}
// Stage one style operation across explicitly selected roots or descendants.
// A failure cannot publish an earlier compatible target's replacement.
[[nodiscard]] inline std::vector<Graphic> appearance_addressed_set(const std::vector<Graphic>& objects,
        std::span<const PresentationTarget> targets,const AppearanceEdit& edit) {
    validate_addressed_presentations(objects,targets);
    auto next=objects;
    for (const auto& t:targets) {
        auto value=apply_appearance(*object_at(objects[t.root],t.address),edit);
        next[t.root]=replace_descendant(next[t.root],t.address,std::move(value));
    }
    validate_graphics(next);return next;
}
} // namespace cs
