#pragma once

#include "layer_appearance.hpp"
#include <array>

namespace cs {

// Store only the alpha plane for effects that do not sample neighboring RGB.
template<bool WithColor> using SpatialSum=std::array<std::uint64_t,WithColor?4U:1U>;

// Compute a checked, bounded image buffer for a tile plus its complete dependency halo.
[[nodiscard]] inline std::size_t spatial_area_size(Rect region) {
    constexpr int limit=tile_side+2*spatial_halo_limit;
    if (region.w<1 || region.h<1 || region.w>limit || region.h>limit)
        throw std::invalid_argument("Invalid spatial effect render region");
    return static_cast<std::size_t>(region.w)*static_cast<std::size_t>(region.h);
}

// Mix straight-alpha pixels through their premultiplied components in thousandths.
[[nodiscard]] inline Pixel spatial_mix(Pixel before,Pixel after,unsigned amount) noexcept {
    if (!amount || before==after) return before;
    if (amount==1000U) return after;
    const unsigned a=(before>>24U)*(1000U-amount),b=(after>>24U)*amount,weight=a+b;
    const unsigned alpha=(weight+500U)/1000U;
    if (!alpha) return 0;
    // The largest numerator is 65025000, well within unsigned 32-bit range.
    const auto channel=[&](unsigned shift) noexcept {
        return (a*((before>>shift)&255U)+b*((after>>shift)&255U)+weight/2U)/weight;
    };
    return rgba(channel(16),channel(8),channel(0),alpha);
}

// One clipped interval with an exact integer numerator for fractional box/offset weights.
struct SpatialWeightedSpan {int lo=0,hi=0;unsigned weight=0;};
using SpatialWeightedAxis=std::array<SpatialWeightedSpan,4>;
// Decompose a tenths-radius box and tenths displacement into four weighted intervals.
[[nodiscard]] inline SpatialWeightedAxis spatial_weighted_axis(int position,int extent,int radius,unsigned fraction,int offset,int shift_fraction) noexcept {
    SpatialWeightedAxis spans{};
    const int direction=shift_fraction<0?-1:1;
    const unsigned shift=static_cast<unsigned>(std::abs(shift_fraction));
    for (int j=0;j<2;++j) for (int i=0;i<2;++i) {
        const int center=position-offset-j*direction;
        const int r=radius+i;
        spans[static_cast<std::size_t>(j*2+i)]={std::clamp(center-r,0,extent),std::clamp(center+r+1,0,extent),
            (j?shift:10U-shift)*(i?fraction:10U-fraction)};
    }
    return spans;
}

// Evaluate a validated active stage, specializing the prefix sum storage by dependency.
// A complete halo makes inner pixels independent of tile partitioning.
template<bool WithColor>
inline void apply_spatial_stage_impl(std::vector<Pixel>& pixels,Rect region,const LiveEffect& effect) {
    using Sum=SpatialSum<WithColor>;
    const auto& stage=*effect.spatial;
    const auto stride=static_cast<std::size_t>(region.w)+1U;
    std::vector<Sum> integral(stride*(static_cast<std::size_t>(region.h)+1U));
    for (int y=0;y<region.h;++y) {
        Sum row{};
        for (int x=0;x<region.w;++x) {
            const auto p=pixels[static_cast<std::size_t>(y)*static_cast<std::size_t>(region.w)+static_cast<std::size_t>(x)];
            const auto a=p>>24U;
            row[0]+=a;
            if constexpr (WithColor) {row[1]+=a*((p>>16U)&255U);row[2]+=a*((p>>8U)&255U);row[3]+=a*(p&255U);}
            const auto index=(static_cast<std::size_t>(y)+1U)*stride+static_cast<std::size_t>(x)+1U;
            for (std::size_t k=0;k<row.size();++k) integral[index][k]=integral[index-stride][k]+row[k];
        }
    }
    const int radius=static_cast<int>(stage.radius);
    const bool decimal=fractional_spatial(stage);
    // Each fractional axis is scaled by 100. The squared area is at most 42250000.
    const auto axis=decimal?100ULL*static_cast<unsigned>(2*radius+1)+20ULL*stage.radius_fraction:static_cast<std::uint64_t>(2*radius+1);
    const std::uint64_t area=axis*axis;
    std::vector<SpatialWeightedAxis> xweights,yweights;
    if (decimal) {
        xweights.reserve(static_cast<std::size_t>(region.w));yweights.reserve(static_cast<std::size_t>(region.h));
        for (int x=0;x<region.w;++x) xweights.push_back(spatial_weighted_axis(x,region.w,radius,stage.radius_fraction,stage.dx,stage.dx_fraction));
        for (int y=0;y<region.h;++y) yweights.push_back(spatial_weighted_axis(y,region.h,radius,stage.radius_fraction,stage.dy,stage.dy_fraction));
    }
    // Borrow one prefix-sum corner; all clipped indices include the zero border.
    const auto corner=[&](int x,int y)->const Sum& {return integral[static_cast<std::size_t>(y)*stride+static_cast<std::size_t>(x)];};
    for (int y=0;y<region.h;++y) for (int x=0;x<region.w;++x) {
        Sum sum{};
        // Accumulate clipped rectangles with nonnegative strip subtraction.
        const auto accumulate=[&](int l,int t,int r,int b,unsigned weight) noexcept {
            for (std::size_t k=0;k<sum.size();++k)
                sum[k]+=((corner(r,b)[k]-corner(l,b)[k])-(corner(r,t)[k]-corner(l,t)[k]))*weight;
        };
        if (decimal) {
            for (const auto& xs:xweights[static_cast<std::size_t>(x)]) if (xs.weight)
                for (const auto& ys:yweights[static_cast<std::size_t>(y)]) if (ys.weight)
                    accumulate(xs.lo,ys.lo,xs.hi,ys.hi,xs.weight*ys.weight);
        } else {
            const int cx=x-stage.dx,cy=y-stage.dy;
            accumulate(std::clamp(cx-radius,0,region.w),std::clamp(cy-radius,0,region.h),
                std::clamp(cx+radius+1,0,region.w),std::clamp(cy+radius+1,0,region.h),1U);
        }
        auto& current=pixels[static_cast<std::size_t>(y)*static_cast<std::size_t>(region.w)+static_cast<std::size_t>(x)];
        if constexpr (WithColor) {
            const auto alpha=static_cast<unsigned>((sum[0]+area/2U)/area);
            Pixel blurred=0;
            if (alpha) {
                // Recover a rounded straight channel from alpha-weighted sums.
                const auto channel=[&](std::size_t k) {return static_cast<unsigned>((sum[k]+sum[0]/2U)/sum[0]);};
                blurred=rgba(channel(1),channel(2),channel(3),alpha);
            }
            current=spatial_mix(current,blurred,effect.amount);
        } else if (stage.kind==SpatialKind::InnerGlow || stage.kind==SpatialKind::InnerShadow) {
            // Shade only existing coverage; the complement of the blurred source alpha
            // determines the tint. Keep straight alpha and hidden RGB exactly unchanged.
            if ((current>>24U)==0U) continue;
            const std::uint64_t denominator=area*255U*255U*1000U;
            const std::uint64_t weight=(area*255U-sum[0])*(stage.color>>24U)*effect.amount;
            // Round once after blending each channel with the same rational weight.
            const auto channel=[&](unsigned shift) noexcept {
                return static_cast<unsigned>((((current>>shift)&255U)*(denominator-weight)+
                    ((stage.color>>shift)&255U)*weight+denominator/2U)/denominator);
            };
            current=rgba(channel(16),channel(8),channel(0),current>>24U);
        } else {
            const std::uint64_t denominator=area*255U*1000U;
            const auto alpha=static_cast<Pixel>((sum[0]*(stage.color>>24U)*effect.amount+denominator/2U)/denominator);
            const auto under=alpha?((stage.color&0x00ffffffU)|(alpha<<24U)):0U;
            current=source_over(current,under);
        }
    }
}

// Validate the input and dispatch once; non-blur stages need only alpha sums.
inline void apply_spatial_stage(std::vector<Pixel>& pixels,Rect region,const LiveEffect& effect) {
    const auto size=spatial_area_size(region);
    if (pixels.size()!=size || !effect.spatial) throw std::invalid_argument("Invalid spatial stage buffer");
    validate_live_effects(std::span<const LiveEffect>(&effect,1));
    if (!effect.enabled || !effect.amount) return;
    if (effect.spatial->kind==SpatialKind::Blur) apply_spatial_stage_impl<true>(pixels,region,effect);
    else apply_spatial_stage_impl<false>(pixels,region,effect);
}
// Evaluate an ordered validated stack over a complete halo buffer.
inline void apply_spatial_stack(std::vector<Pixel>& pixels,Rect region,std::span<const LiveEffect> effects) {
    if (pixels.size()!=spatial_area_size(region)) throw std::invalid_argument("Invalid spatial stack buffer");
    validate_live_effects(effects);
    for (const auto& effect:effects) {
        if (!effect.enabled || !effect.amount) continue;
        if (effect.spatial) apply_spatial_stage(pixels,region,effect);
        else for (auto& pixel:pixels) pixel=apply_live_effects(pixel,std::span<const LiveEffect>(&effect,1));
    }
}

} // namespace cs
