#pragma once

#include "layer_appearance.hpp"
#include <array>
#include <optional>
#include <string>
#include <string_view>

namespace cs {

// Eight independent appearance snapshots, without document or canvas references.
using LayerStyleBank=std::array<std::optional<LayerStyle>,8>;
inline constexpr std::size_t style_bank_max_bytes=8U+8U*(5U+4U*live_effect_limit)+8U;
inline constexpr std::size_t style_bank_storage_limit=style_bank_max_bytes+8U*live_effect_limit*11U;

// Use a small versioned, explicitly little-endian record with an integrity check.
[[nodiscard]] inline std::string encode_style_bank(const LayerStyleBank& bank) {
    bool spatial=false,decimal=false;
    for (const auto& entry:bank) if (entry) for (const auto& effect:entry->effects) if (effect.spatial) {
        spatial=true;decimal=decimal||fractional_spatial(*effect.spatial);
    }
    std::string bytes=decimal?"CSSTYLE3":spatial?"CSSTYLE2":"CSSTYLE1";
    bytes.reserve(spatial?style_bank_storage_limit:style_bank_max_bytes);
    // Append one byte without relying on native object representation.
    const auto put=[&](unsigned value) {bytes.push_back(static_cast<char>(static_cast<unsigned char>(value)));};
    for (const auto& entry:bank) {
        put(entry?1U:0U);
        if (!entry) continue;
        validate_layer_style(*entry);
        put(static_cast<unsigned>(entry->blend));put(entry->opacity&255U);put(entry->opacity>>8U);
        put(static_cast<unsigned>(entry->effects.size()));
        for (const auto& effect:entry->effects) {
            put(static_cast<unsigned>(effect.kind));put(effect.amount&255U);put(effect.amount>>8U);put(effect.enabled?1U:0U);
            if (spatial) {
                put(effect.spatial?spatial_record_tag(*effect.spatial):0U);
                if (effect.spatial) {
                    if (fractional_spatial(*effect.spatial)) {
                        for (const int tick:{spatial_radius_ticks(*effect.spatial),spatial_dx_ticks(*effect.spatial)+640,spatial_dy_ticks(*effect.spatial)+640}) {
                            put(static_cast<unsigned>(tick)&255U);put(static_cast<unsigned>(tick)>>8U);
                        }
                    } else {put(effect.spatial->radius);put(static_cast<unsigned>(effect.spatial->dx+64));put(static_cast<unsigned>(effect.spatial->dy+64));}
                    for (unsigned shift=0;shift<32U;shift+=8U) put((effect.spatial->color>>shift)&255U);
                }
            }
        }
    }
    std::uint64_t hash=14695981039346656037ULL;
    for (const char c:bytes) hash=(hash^static_cast<unsigned char>(c))*1099511628211ULL;
    for (unsigned i=0;i<8U;++i) put(static_cast<unsigned>((hash>>(i*8U))&255U));
    return bytes;
}

// Reject malformed or incomplete records before returning the staged library.
[[nodiscard]] inline LayerStyleBank decode_style_bank(std::string_view bytes) {
    const bool decimal=bytes.substr(0,8)=="CSSTYLE3";
    const bool spatial=decimal||bytes.substr(0,8)=="CSSTYLE2";
    if (bytes.size()<24U || bytes.size()>(spatial?style_bank_storage_limit:style_bank_max_bytes) || (!spatial && bytes.substr(0,8)!="CSSTYLE1"))
        throw std::invalid_argument("Invalid layer style library");
    const auto end=bytes.size()-8U;std::uint64_t hash=14695981039346656037ULL,stored=0;
    for (std::size_t i=0;i<end;++i) hash=(hash^static_cast<unsigned char>(bytes[i]))*1099511628211ULL;
    for (unsigned i=0;i<8U;++i) stored|=static_cast<std::uint64_t>(static_cast<unsigned char>(bytes[end+i]))<<(i*8U);
    if (stored!=hash) throw std::invalid_argument("Layer style library checksum mismatch");
    std::size_t pos=8U;bool saw_decimal=false;
    // Consume a checked byte from the payload, excluding the checksum.
    const auto get=[&]() -> unsigned {
        if (pos>=end) throw std::invalid_argument("Truncated layer style library");
        return static_cast<unsigned char>(bytes[pos++]);
    };
    LayerStyleBank bank;
    for (auto& entry:bank) {
        const auto present=get();if (present>1U) throw std::invalid_argument("Invalid style presence flag");
        if (!present) continue;
        LayerStyle style;
        const auto blend=get();if (blend>=blend_mode_count) throw std::invalid_argument("Invalid style blend");
        style.blend=static_cast<BlendMode>(blend);
        const auto lo=get(),hi=get();style.opacity=lo|(hi<<8U);
        const auto count=get();if (count>live_effect_limit) throw std::invalid_argument("Invalid style effect count");
        style.effects.reserve(count);
        for (unsigned i=0;i<count;++i) {
            const auto kind=get(),low=get(),high=get(),enabled=get();
            if (kind>static_cast<unsigned>(Effect::Saturate) || enabled>1U) throw std::invalid_argument("Invalid style effect");
            LiveEffect effect{static_cast<Effect>(kind),low|(high<<8U),enabled!=0U};
            if (spatial) {
                const auto k=get();
                if (k) {
                    if (!valid_spatial_record_tag(k) || (k>=64U && !decimal)) throw std::invalid_argument("Invalid spatial style kind");
                    const bool extended=k>=64U;
                    // Read a little-endian tick without unspecified evaluation order.
                    const auto get16=[&]() {const auto a=get(),b=get();return a|(b<<8U);};
                    const auto radius=extended?get16():get();
                    const int dx=static_cast<int>(extended?get16():get())-(extended?640:64);
                    const int dy=static_cast<int>(extended?get16():get())-(extended?640:64);
                    Pixel color=0;for (unsigned shift=0;shift<32U;shift+=8U) color|=static_cast<Pixel>(get())<<shift;
                    if (extended) {
                        auto stage=decimal_spatial_stage(static_cast<SpatialKind>(k-64U),static_cast<int>(radius),dx,dy,color);
                        if (!fractional_spatial(stage)) throw std::invalid_argument("Noncanonical decimal style");
                        effect.spatial=stage;saw_decimal=true;
                    } else effect.spatial=SpatialStage{static_cast<SpatialKind>(k),radius,dx,dy,color};
                }
            }
            style.effects.push_back(effect);
        }
        validate_layer_style(style);entry=std::move(style);
    }
    if (pos!=end || (decimal && !saw_decimal)) throw std::invalid_argument("Noncanonical or trailing layer style library data");
    return bank;
}

} // namespace cs
