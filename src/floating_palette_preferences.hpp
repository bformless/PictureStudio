#pragma once

#include "studio_workspace.hpp"
#include <array>
#include <cstdint>
#include <span>

namespace cs {
// Persist one independently positioned floating palette; absent slots are never opened.
struct FloatingPalettePreference {
    bool present=false,visible=false;
    int x=0,y=0,width=0,height=0;
    // Compare the entire record, including hidden geometry.
    bool operator==(const FloatingPalettePreference&) const=default;
};
using FloatingPalettePreferences=std::array<FloatingPalettePreference,dock_panel_count-1U>;
inline constexpr int palette_coordinate_limit=1'000'000,palette_extent_limit=8192;
inline constexpr std::size_t floating_palette_bytes=4U+17U*(dock_panel_count-1U);
using FloatingPaletteWire=std::array<unsigned char,floating_palette_bytes>;

// Validate the full geometry and canonical empty state before encoding or restoring.
inline void validate_floating_palette(const FloatingPalettePreference& p) {
    if (!p.present) {
        if (p!=FloatingPalettePreference{}) throw std::invalid_argument("Invalid absent floating palette");
    } else if (p.x < -palette_coordinate_limit || p.x>palette_coordinate_limit ||
               p.y < -palette_coordinate_limit || p.y>palette_coordinate_limit ||
               p.width<1 || p.width>palette_extent_limit || p.height<1 || p.height>palette_extent_limit)
        throw std::invalid_argument("Floating palette geometry outside supported range");
}
// Encode explicit little-endian fields, independent of ABI, padding and bool representation.
[[nodiscard]] inline FloatingPaletteWire encode_floating_palettes(const FloatingPalettePreferences& prefs) {
    FloatingPaletteWire wire{'C','F','P',1};std::size_t offset=4;
    // Store one validated unsigned field in a fixed-size record.
    const auto put=[&](std::uint32_t value) {
        for (unsigned i=0;i<4U;++i) wire[offset++]=static_cast<unsigned char>(value>>(i*8U));
    };
    for (const auto& p:prefs) {
        validate_floating_palette(p);
        wire[offset++]=static_cast<unsigned char>(p.present?(p.visible?3U:1U):0U);
        put(p.present?static_cast<std::uint32_t>(p.x+palette_coordinate_limit):0U);
        put(p.present?static_cast<std::uint32_t>(p.y+palette_coordinate_limit):0U);
        put(static_cast<std::uint32_t>(p.width));put(static_cast<std::uint32_t>(p.height));
    }
    return wire;
}
// Reject truncated, future, malformed or noncanonical records before applying any slot.
[[nodiscard]] inline FloatingPalettePreferences decode_floating_palettes(std::span<const unsigned char> wire) {
    if (wire.size()!=floating_palette_bytes || wire[0]!='C'||wire[1]!='F'||wire[2]!='P'||wire[3]!=1U)
        throw std::invalid_argument("Unsupported floating palette record");
    FloatingPalettePreferences prefs{};std::size_t offset=4;
    // Read one bounded, fixed-width field.
    const auto get=[&]() {
        std::uint32_t value=0;
        for (unsigned i=0;i<4U;++i) value|=static_cast<std::uint32_t>(wire[offset++])<<(i*8U);
        return value;
    };
    for (auto& p:prefs) {
        const auto flags=wire[offset++];const auto x=get(),y=get(),w=get(),h=get();
        if (flags==0U) {
            if (x||y||w||h) throw std::invalid_argument("Noncanonical empty floating palette");
            continue;
        }
        if ((flags!=1U&&flags!=3U)||x>2U*palette_coordinate_limit||y>2U*palette_coordinate_limit||
            !w||!h||w>palette_extent_limit||h>palette_extent_limit)
            throw std::invalid_argument("Invalid floating palette fields");
        p={true,flags==3U,static_cast<int>(x)-palette_coordinate_limit,static_cast<int>(y)-palette_coordinate_limit,
            static_cast<int>(w),static_cast<int>(h)};
    }
    return prefs;
}
// Fit a saved physical rectangle to an available monitor work area using wide intermediates.
[[nodiscard]] inline Rect fit_floating_palette(Rect desired,Rect work) {
    if (desired.w<=0||desired.h<=0||work.w<=0||work.h<=0) throw std::invalid_argument("Invalid palette or monitor extent");
    const int w=std::min({desired.w,work.w,palette_extent_limit}),h=std::min({desired.h,work.h,palette_extent_limit});
    // Clamp a coordinate while keeping the entire palette in the work area when possible.
    const auto fit=[](int value,int origin,int extent,int side) {
        const auto right=std::min<std::int64_t>(static_cast<std::int64_t>(origin)+extent-side,(std::numeric_limits<int>::max)());
        return static_cast<int>(std::clamp<std::int64_t>(value,origin,right));
    };
    return {fit(desired.x,work.x,work.w,w),fit(desired.y,work.y,work.h,h),w,h};
}
} // namespace cs
