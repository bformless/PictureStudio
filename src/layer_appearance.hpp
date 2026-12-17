#pragma once
#include <optional>

#include "selection_mask.hpp"
#include "effects.hpp"
#include <stdexcept>
#include <vector>
#include <algorithm>
#include <cstdint>
#include <array>
#include <cmath>

namespace cs {

// Stable serialized values; operate on encoded RGB, not linear-light RGB.
enum class BlendMode : std::uint8_t {
    Normal, Multiply, Screen, Overlay, Darken, Lighten, HardLight,
    Difference, Exclusion, ColorDodge, ColorBurn, SoftLight,
    Hue, Saturation, Color, Luminosity
};
inline constexpr unsigned separable_blend_mode_count=12U;
inline constexpr unsigned blend_mode_count=16U;

// Reject unknown persisted and externally supplied modes before publication.
[[nodiscard]] constexpr bool valid_blend_mode(BlendMode mode) noexcept {
    return static_cast<unsigned>(mode)<blend_mode_count;
}

// Return a nearest-integer quotient with a positive divisor.
[[nodiscard]] constexpr unsigned blend_round(unsigned numerator,unsigned divisor) noexcept {
    return (numerator+divisor/2U)/divisor;
}

// Evaluate a separable blend channel in the byte domain with one rounding step.
[[nodiscard]] inline unsigned blend_channel(BlendMode mode,unsigned source,unsigned backdrop) noexcept {
    switch (mode) {
        case BlendMode::Normal: return source;
        case BlendMode::Multiply: return blend_round(source*backdrop,255U);
        case BlendMode::Screen: return 255U-blend_round((255U-source)*(255U-backdrop),255U);
        case BlendMode::Overlay:
            return backdrop<128U?blend_round(2U*source*backdrop,255U):255U-blend_round(2U*(255U-source)*(255U-backdrop),255U);
        case BlendMode::Darken: return std::min(source,backdrop);
        case BlendMode::Lighten: return std::max(source,backdrop);
        case BlendMode::HardLight: return blend_channel(BlendMode::Overlay,backdrop,source);
        case BlendMode::Difference: return std::max(source,backdrop)-std::min(source,backdrop);
        case BlendMode::Exclusion: return blend_round(255U*(source+backdrop)-2U*source*backdrop,255U);
        case BlendMode::ColorDodge:
            if (backdrop==0U) return 0U;
            return source==255U?255U:std::min(255U,blend_round(255U*backdrop,255U-source));
        case BlendMode::ColorBurn:
            if (backdrop==255U) return 255U;
            return source==0U?0U:255U-std::min(255U,blend_round(255U*(255U-backdrop),source));
        case BlendMode::SoftLight: {
            const double b=backdrop/255.0,s=source/255.0;
            const double d=b<=0.25?((16.0*b-12.0)*b+4.0)*b:std::sqrt(b);
            const double v=s<=0.5?b-(1.0-2.0*s)*b*(1.0-b):b+(2.0*s-1.0)*(d-b);
            return static_cast<unsigned>(std::lround(255.0*std::clamp(v,0.0,1.0)));
        }
        // Nonseparable modes are evaluated on complete RGB triples below.
        case BlendMode::Hue: case BlendMode::Saturation: case BlendMode::Color: case BlendMode::Luminosity: break;
    }
    return source;
}

// Normalized encoded RGB used by the nonseparable W3C blend functions.
using BlendRgb=std::array<double,3>;

// Evaluate the W3C luminosity functional (not physical linear-light luminance).
[[nodiscard]] inline double blend_luminosity(const BlendRgb& c) noexcept {
    return 0.3*c[0]+0.59*c[1]+0.11*c[2];
}

// Measure saturation as the range of the encoded channels.
[[nodiscard]] inline double blend_saturation(const BlendRgb& c) noexcept {
    return *std::max_element(c.begin(),c.end())-*std::min_element(c.begin(),c.end());
}

// Shift luminosity and contract out-of-gamut channels toward the specified gray.
[[nodiscard]] inline BlendRgb blend_set_luminosity(BlendRgb c,double target) noexcept {
    const double delta=target-blend_luminosity(c);
    for (auto& v:c) v+=delta;
    const double low=*std::min_element(c.begin(),c.end()),high=*std::max_element(c.begin(),c.end());
    if (low<0.0) for (auto& v:c) v=target+(v-target)*target/(target-low);
    if (high>1.0) for (auto& v:c) v=target+(v-target)*(1.0-target)/(high-target);
    for (auto& v:c) v=std::clamp(v,0.0,1.0);
    return c;
}

// Change channel range while preserving their relative positions; gray has no hue.
[[nodiscard]] inline BlendRgb blend_set_saturation(BlendRgb c,double target) noexcept {
    const double low=*std::min_element(c.begin(),c.end()),high=*std::max_element(c.begin(),c.end());
    if (high==low) return {};
    for (auto& v:c) v=(v-low)*target/(high-low);
    return c;
}

// Compute all overlap channels once; quantize to the existing byte-overlap contract.
[[nodiscard]] inline std::array<unsigned,3> blend_overlap(BlendMode mode,Pixel source,Pixel backdrop) noexcept {
    // Unpack a straight RGB triple into the normalized encoded color domain.
    const auto rgb=[](Pixel p) -> BlendRgb { return {((p>>16U)&255U)/255.0,((p>>8U)&255U)/255.0,(p&255U)/255.0}; };
    const auto s=rgb(source),b=rgb(backdrop);
    BlendRgb mixed=s;
    switch (mode) {
        case BlendMode::Hue: mixed=blend_set_luminosity(blend_set_saturation(s,blend_saturation(b)),blend_luminosity(b)); break;
        case BlendMode::Saturation: mixed=blend_set_luminosity(blend_set_saturation(b,blend_saturation(s)),blend_luminosity(b)); break;
        case BlendMode::Color: mixed=blend_set_luminosity(s,blend_luminosity(b)); break;
        case BlendMode::Luminosity: mixed=blend_set_luminosity(b,blend_luminosity(s)); break;
        default: return {blend_channel(mode,(source>>16U)&255U,(backdrop>>16U)&255U),
            blend_channel(mode,(source>>8U)&255U,(backdrop>>8U)&255U),blend_channel(mode,source&255U,backdrop&255U)};
    }
    return {static_cast<unsigned>(std::lround(mixed[0]*255.0)),static_cast<unsigned>(std::lround(mixed[1]*255.0)),
        static_cast<unsigned>(std::lround(mixed[2]*255.0))};
}

// Combine layer opacity (0..51000) with mask coverage (0..255) before compositing.
[[nodiscard]] constexpr Pixel layer_alpha(Pixel source,unsigned opacity,unsigned coverage) noexcept {
    if (opacity==51000U && coverage==255U) return source;
    const std::uint64_t a=source>>24U;
    constexpr std::uint64_t denominator=51000ULL*255ULL;
    const auto alpha=static_cast<Pixel>((a*opacity*coverage+denominator/2U)/denominator);
    return (source&0x00ffffffU)|(alpha<<24U);
}

// Source-over with the selected blend color only in the overlapping alpha region.
// Normal retains the previous byte-exact renderer, including its rounding policy.
[[nodiscard]] inline Pixel blend_layer_pixel(Pixel source,Pixel backdrop,BlendMode mode) noexcept {
    const unsigned sa=source>>24U,ba=backdrop>>24U;
    if (mode==BlendMode::Normal || sa==0U || ba==0U) return source_over(source,backdrop);
    const unsigned ws=sa*(255U-ba),wb=ba*(255U-sa),wi=sa*ba;
    const unsigned denominator=ws+wb+wi;
    // All products and their sum are bounded by 255*65025 < 2^24.
    const auto overlap=blend_overlap(mode,source,backdrop);
    // Combine source-only, backdrop-only and overlap contributions for one channel.
    const auto channel=[&](unsigned shift,unsigned mixed) {
        const unsigned s=(source>>shift)&255U,b=(backdrop>>shift)&255U;
        return blend_round(ws*s+wb*b+wi*mixed,denominator);
    };
    return rgba(channel(16,overlap[0]),channel(8,overlap[1]),channel(0,overlap[2]),blend_round(denominator,255U));
}

// Limit active immutable sparse mask storage independently of the raster cache.
inline constexpr std::size_t layer_mask_block_limit=PixelSelection::block_limit;

// Translate an explicit coverage mask independently of its source layer.
// The result is clipped to the same canvas. Sparse input visits only occupied blocks.
[[nodiscard]] inline PixelSelection translate_layer_mask(const PixelSelection& source,int dx,int dy,
    int width,int height,std::stop_token stop={}) {
    return place_selection_mask(source,dx,dy,width,height,stop);
}

// Preserve the existing fixed-canvas mask translation API for unrelated operations.
[[nodiscard]] inline PixelSelection translate_layer_mask(const PixelSelection& source,int dx,int dy) {
    return translate_layer_mask(source,dx,dy,source.width(),source.height());
}

// These existing effect values are now part of CERADOCB and CSSTYLE1.
static_assert(static_cast<unsigned>(Effect::Grayscale)==0U && static_cast<unsigned>(Effect::Invert)==1U &&
    static_cast<unsigned>(Effect::Sepia)==2U && static_cast<unsigned>(Effect::Brighten)==3U &&
    static_cast<unsigned>(Effect::Darken)==4U && static_cast<unsigned>(Effect::Contrast)==5U &&
    static_cast<unsigned>(Effect::Desaturate)==6U && static_cast<unsigned>(Effect::Saturate)==7U);

// Spatial stages use canvas-pixel radii and offsets. Point stages retain their old record.
enum class SpatialKind : std::uint8_t { Blur=1, Glow=2, Shadow=3, InnerGlow=4, InnerShadow=5 };
struct SpatialStage {
    SpatialKind kind=SpatialKind::Blur;
    unsigned radius=1;
    int dx=0,dy=0;
    Pixel color=0;
    unsigned radius_fraction=0; // Additional tenths of a pixel.
    int dx_fraction=0,dy_fraction=0; // Signed tenths, canonical toward zero.
    // Compare the explicit persistent fields.
    bool operator==(const SpatialStage&) const noexcept=default;
};
inline constexpr int spatial_halo_limit=128;
// Detect an extended record without changing legacy integer records.
[[nodiscard]] inline bool fractional_spatial(const SpatialStage& stage) noexcept {
    return stage.radius_fraction || stage.dx_fraction || stage.dy_fraction;
}
// Convert validated canonical fields into signed UI and wire ticks.
[[nodiscard]] inline int spatial_radius_ticks(const SpatialStage& stage) noexcept {
    return static_cast<int>(stage.radius)*10+static_cast<int>(stage.radius_fraction);
}
// Return the validated horizontal displacement in tenths.
[[nodiscard]] inline int spatial_dx_ticks(const SpatialStage& stage) noexcept {return stage.dx*10+stage.dx_fraction;}
// Return the validated vertical displacement in tenths.
[[nodiscard]] inline int spatial_dy_ticks(const SpatialStage& stage) noexcept {return stage.dy*10+stage.dy_fraction;}
// Construct a canonical decimal stage; discrete kind and color remain exact.
[[nodiscard]] inline SpatialStage decimal_spatial_stage(SpatialKind kind,int radius,int dx,int dy,Pixel color) {
    if (kind<SpatialKind::Blur || kind>SpatialKind::InnerShadow || radius<1 || radius>320 ||
        dx<-640 || dx>640 || dy<-640 || dy>640 ||
        ((kind!=SpatialKind::Shadow && kind!=SpatialKind::InnerShadow) && (dx||dy)) ||
        (kind==SpatialKind::Blur && color)) throw std::invalid_argument("Invalid decimal spatial stage");
    return {kind,static_cast<unsigned>(radius/10),dx/10,dy/10,color,static_cast<unsigned>(radius%10),dx%10,dy%10};
}
// Encode decimal stages with a reserved tag; legacy readers reject rather than misread them.
[[nodiscard]] inline unsigned spatial_record_tag(const SpatialStage& stage) noexcept {
    return static_cast<unsigned>(stage.kind)+(fractional_spatial(stage)?64U:0U);
}
// Accept only the five legacy and five decimal stage tags.
[[nodiscard]] inline bool valid_spatial_record_tag(unsigned tag) noexcept {
    return (tag>=1U && tag<=5U) || (tag>=65U && tag<=69U);
}
// Return the conservative Chebyshev support radius of one validated spatial stage.
[[nodiscard]] inline int spatial_support(const SpatialStage& stage) noexcept {
    return (spatial_radius_ticks(stage)+9)/10+(std::max(std::abs(spatial_dx_ticks(stage)),std::abs(spatial_dy_ticks(stage)))+9)/10;
}

// One editable effect; amount is a fraction in 0..1000 units.
struct LiveEffect {
    Effect kind=Effect::Grayscale;
    unsigned amount=1000U;
    bool enabled=true;
    std::optional<SpatialStage> spatial=std::nullopt;
    // Compare the semantic fields rather than their object representation.
    bool operator==(const LiveEffect&) const noexcept=default;
};
inline constexpr std::size_t live_effect_limit=16U;
using LiveEffects=std::vector<LiveEffect>;

// A reusable layer style deliberately excludes canvas-specific coverage and visibility.
struct LayerStyle {
    unsigned opacity=51000U;
    BlendMode blend=BlendMode::Normal;
    LiveEffects effects;
    // Compare every editable style attribute.
    bool operator==(const LayerStyle&) const noexcept=default;
};

// Validate the full list before any model, history, or renderer mutation.
inline void validate_live_effects(std::span<const LiveEffect> effects) {
    if (effects.size()>live_effect_limit) throw std::length_error("Live effect limit exceeded");
    int halo=0;
    for (const auto& effect:effects) {
        switch (effect.kind) {
            case Effect::Grayscale: case Effect::Invert: case Effect::Sepia:
            case Effect::Brighten: case Effect::Darken: case Effect::Contrast:
            case Effect::Desaturate: case Effect::Saturate: break;
            default: throw std::invalid_argument("Invalid live effect kind");
        }
        if (effect.amount>1000U) throw std::invalid_argument("Invalid live effect amount");
        if (effect.spatial) {
            const auto& stage=*effect.spatial;
            if (effect.kind!=Effect::Grayscale || stage.kind<SpatialKind::Blur || stage.kind>SpatialKind::InnerShadow ||
                stage.radius>32U || stage.radius_fraction>9U || stage.dx<-64 || stage.dx>64 || stage.dy<-64 || stage.dy>64 ||
                stage.dx_fraction<-9 || stage.dx_fraction>9 || stage.dy_fraction<-9 || stage.dy_fraction>9 ||
                (stage.dx>0 && stage.dx_fraction<0) || (stage.dx<0 && stage.dx_fraction>0) ||
                (stage.dy>0 && stage.dy_fraction<0) || (stage.dy<0 && stage.dy_fraction>0) ||
                spatial_radius_ticks(stage)<1 || spatial_radius_ticks(stage)>320 ||
                std::abs(spatial_dx_ticks(stage))>640 || std::abs(spatial_dy_ticks(stage))>640 ||
                (stage.kind!=SpatialKind::Shadow && stage.kind!=SpatialKind::InnerShadow && (spatial_dx_ticks(stage) || spatial_dy_ticks(stage))) ||
                (stage.kind==SpatialKind::Blur && stage.color!=0))
                throw std::invalid_argument("Invalid spatial live effect");
            halo+=spatial_support(stage);
            if (halo>spatial_halo_limit) throw std::length_error("Combined spatial effect support exceeds 128 pixels");
        }
    }
}

// Check the complete reusable appearance contract.
inline void validate_layer_style(const LayerStyle& style) {
    if (style.opacity>51000U || !valid_blend_mode(style.blend))
        throw std::invalid_argument("Invalid layer style");
    validate_live_effects(style.effects);
}

// Detect an active stage without interpreting disabled or zero-strength effects.
[[nodiscard]] inline bool has_live_effects(std::span<const LiveEffect> effects) noexcept {
    for (const auto& effect:effects) if (effect.enabled && effect.amount!=0U) return true;
    return false;
}

// Detect stored spatial records, including disabled stages, for conditional serialization.
[[nodiscard]] inline bool contains_spatial_effects(std::span<const LiveEffect> effects) noexcept {
    for (const auto& effect:effects) if (effect.spatial) return true;
    return false;
}
// Compute the active finite support of a validated stack for rendering and invalidation.
[[nodiscard]] inline int active_spatial_halo(std::span<const LiveEffect> effects) noexcept {
    int halo=0;for (const auto& effect:effects) if (effect.spatial && effect.enabled && effect.amount) halo+=spatial_support(*effect.spatial);
    return halo;
}

// Compose bounded point effects in list order before the layer mask and blend.
// Requires a validated list. Straight alpha and identity endpoints are exact.
[[nodiscard]] inline Pixel apply_live_effects(Pixel pixel,std::span<const LiveEffect> effects) noexcept {
    if ((pixel>>24U)==0U) return pixel;
    for (const auto& effect:effects) {
        if (!effect.enabled || effect.amount==0U || effect.spatial) continue;
        const Pixel after=apply_effect(pixel,effect.kind);
        if (effect.amount==1000U) {pixel=after;continue;}
        // Interpolate encoded RGB once per stage; numerator is at most 255000.
        const auto channel=[&](unsigned shift) noexcept {
            const unsigned a=(pixel>>shift)&255U,b=(after>>shift)&255U;
            return (a*(1000U-effect.amount)+b*effect.amount+500U)/1000U;
        };
        pixel=rgba(channel(16),channel(8),channel(0),pixel>>24U);
    }
    return pixel;
}

// Apply a checked sequence edit to an isolated list; exceptions leave the original intact.
// Index is zero-based; move destinations refer to the final list positions.
inline void edit_live_effect(LiveEffects& list,std::size_t index,LiveEffect effect) {
    validate_live_effects(list);
    validate_live_effects(std::span<const LiveEffect>(&effect,1));
    if (index>list.size()) throw std::out_of_range("Invalid live effect index");
    auto next=list;
    if (index==next.size()) {
        if (next.size()==live_effect_limit) throw std::length_error("Live effect limit exceeded");
        next.push_back(effect);
    } else next[index]=effect;
    validate_live_effects(next);list.swap(next);
}

// Move one stage to another index, preserving every intervening stage's order.
inline void move_live_effect(LiveEffects& list,std::size_t from,std::size_t to) {
    if (from>=list.size() || to>=list.size()) throw std::out_of_range("Invalid live effect move");
    if (from<to) std::rotate(list.begin()+static_cast<std::ptrdiff_t>(from),
        list.begin()+static_cast<std::ptrdiff_t>(from+1U),list.begin()+static_cast<std::ptrdiff_t>(to+1U));
    else if (from>to) std::rotate(list.begin()+static_cast<std::ptrdiff_t>(to),
        list.begin()+static_cast<std::ptrdiff_t>(from),list.begin()+static_cast<std::ptrdiff_t>(from+1U));
}

} // namespace cs
