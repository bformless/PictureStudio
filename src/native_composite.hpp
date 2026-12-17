#pragma once

// Identify the native source-over layer composition contract.
#define BPS_NATIVE_COMPOSITE_API_REVISION 2

#include "core.hpp"
#include <algorithm>
#include <stdexcept>

namespace bps::native_composite {
inline constexpr std::uint64_t maximum=65535U;
inline constexpr std::size_t overlay_limit=7U;
static_assert(maximum*maximum*maximum<=UINT64_MAX/maximum);
// Stable encoded-RGB separable blend identifiers; Normal preserves the prior result.
enum class Blend : unsigned {Normal,Multiply,Screen,Darken,Lighten,Difference,Overlay,HardLight,Exclusion};
// Borrow one quiescent straight-alpha layer in base-image coordinates.
struct Layer {const Image* image=nullptr;int x=0,y=0;unsigned opacity=65535U;Blend blend=Blend::Normal;};
// Reject unknown persisted or caller-supplied blend identifiers.
inline void validate_blend(Blend mode) {
    if (static_cast<unsigned>(mode)>static_cast<unsigned>(Blend::Exclusion)) throw std::invalid_argument("Invalid native blend mode");
}
// Validate the placement and encoded opacity before reading source tiles.
inline void validate(int x,int y,unsigned opacity) {
    if (x < -max_dimension || x>max_dimension || y < -max_dimension || y>max_dimension || opacity>maximum)
        throw std::invalid_argument("Invalid native layer offset or opacity");
}
// Round a bounded nonnegative rational to nearest integer, ties upward, without addition overflow.
[[nodiscard]] inline std::uint16_t rounded(std::uint64_t numerator,std::uint64_t denominator) noexcept {
    const auto q=numerator/denominator,r=numerator%denominator;
    return static_cast<std::uint16_t>(q+(r>=denominator/2U+denominator%2U));
}
// Quantize the overlap blend function to a native code, with bounded integer intermediates.
[[nodiscard]] inline std::uint16_t blend_code(std::uint16_t d,std::uint16_t s,Blend mode) {
    using B=Blend;
    const std::uint64_t b=d,f=s,m=maximum;
    switch (mode) {
        case B::Normal:return s;
        case B::Multiply:return rounded(b*f,m);
        case B::Screen:return static_cast<std::uint16_t>(m-rounded((m-b)*(m-f),m));
        case B::Darken:return std::min(d,s);
        case B::Lighten:return std::max(d,s);
        case B::Difference:return static_cast<std::uint16_t>(std::max(d,s)-std::min(d,s));
        case B::Overlay:return 2U*b<=m?rounded(2U*b*f,m):static_cast<std::uint16_t>(m-rounded(2U*(m-b)*(m-f),m));
        case B::HardLight:return blend_code(s,d,B::Overlay);
        case B::Exclusion:return rounded(m*(b+f)-2U*b*f,m);
    }
    throw std::invalid_argument("Invalid native blend mode");
}
// Composite one source-over step in a common encoded RGB space; round each output once.
// A zero effective source alpha is an exact no-op, including hidden base RGB.
[[nodiscard]] inline Pixel over(Pixel dst,Pixel src,unsigned opacity,Blend mode=Blend::Normal) {
    validate_blend(mode);
    if (opacity>maximum) throw std::invalid_argument("Invalid native layer opacity");
    const auto effective=static_cast<std::uint64_t>(src.a)*opacity;
    if (!effective) return dst;
    const auto sw=effective*maximum,dw=static_cast<std::uint64_t>(dst.a)*(maximum*maximum-effective);
    const auto alpha=sw+dw;
    // Both weights are nonnegative and their sum is at most 65535 cubed.
    const auto channel=[&](std::uint16_t d,std::uint16_t s) {
        if (mode==Blend::Normal || !dst.a) return rounded(sw*s+dw*d,alpha);
        // Split the source contribution into backdrop-free and overlap components.
        const auto mixed=blend_code(d,s,mode);
        return rounded(effective*((maximum-dst.a)*s+static_cast<std::uint64_t>(dst.a)*mixed)+dw*d,alpha);
    };
    return {channel(dst.r,src.r),channel(dst.g,src.g),channel(dst.b,src.b),rounded(alpha,maximum*maximum)};
}
// Cancel cooperatively without modifying any input plane.
inline void cancel(std::stop_token stop) {
    if (stop.stop_requested()) throw std::runtime_error("Native composition cancelled");
}
// Intersect two bounded half-open image rectangles.
[[nodiscard]] inline Rect overlap(Rect a,Rect b) noexcept {
    const int x=std::max(a.x,b.x),y=std::max(a.y,b.y);
    return {x,y,std::max(0,std::min(a.x+a.w,b.x+b.w)-x),std::max(0,std::min(a.y+a.h,b.y+b.h)-y)};
}
// Compose up to eight planes into the base canvas. Only translated stored support
// can change the virtual-zero background. Callers quiesce source writers/caches.
[[nodiscard]] inline std::unique_ptr<Image> compose(const Image& base,std::span<const Layer> layers,
        std::size_t cache_mib=128,std::stop_token stop={}) {
    cancel(stop);
    if (layers.empty() || layers.size()>overlay_limit) throw std::invalid_argument("Native composition requires one to seven overlays");
    for (const auto& layer:layers) {
        if (!layer.image) throw std::invalid_argument("Missing native layer");
        validate(layer.x,layer.y,layer.opacity);validate_blend(layer.blend);
    }
    auto out=std::make_unique<Image>(base.width(),base.height(),cache_mib);
    const int cols=out->columns(),rows=out->rows();
    const Rect canvas{0,0,out->width(),out->height()};
    std::vector<unsigned char> candidates(static_cast<std::size_t>(cols)*static_cast<unsigned>(rows));
    for (const auto id:base.stored_tiles()) {cancel(stop);candidates[static_cast<std::size_t>(id)]=1U;}
    std::vector<std::vector<std::uint64_t>> ids(layers.size());
    for (std::size_t i=0;i<layers.size();++i) {
        const auto& layer=layers[i];if (!layer.opacity) continue;
        const auto& image=*layer.image;ids[i]=image.stored_tiles();
        for (const auto id:ids[i]) {
            cancel(stop);
            const int x=static_cast<int>(id%static_cast<unsigned>(image.columns()))*tile_size;
            const int y=static_cast<int>(id/static_cast<unsigned>(image.columns()))*tile_size;
            const auto area=overlap({x+layer.x,y+layer.y,std::min(tile_size,image.width()-x),std::min(tile_size,image.height()-y)},canvas);
            if (!area.w || !area.h) continue;
            for (int ty=area.y/tile_size;ty<=(area.y+area.h-1)/tile_size;++ty)
                for (int tx=area.x/tile_size;tx<=(area.x+area.w-1)/tile_size;++tx)
                    candidates[static_cast<std::size_t>(ty)*static_cast<unsigned>(cols)+static_cast<unsigned>(tx)]=1U;
        }
    }
    Tile dst(tile_count),src(tile_count);
    for (std::size_t id=0;id<candidates.size();++id) {
        if (!candidates[id]) continue;
        cancel(stop);
        const int tx=static_cast<int>(id%static_cast<unsigned>(cols)),ty=static_cast<int>(id/static_cast<unsigned>(cols));
        const int ox=tx*tile_size,oy=ty*tile_size;
        const Rect region{ox,oy,std::min(tile_size,base.width()-ox),std::min(tile_size,base.height()-oy)};
        base.read_tile(tx,ty,dst);
        for (std::size_t i=0;i<layers.size();++i) {
            const auto& layer=layers[i];if (ids[i].empty()) continue;
            const auto& image=*layer.image;
            const auto area=overlap({region.x-layer.x,region.y-layer.y,region.w,region.h},{0,0,image.width(),image.height()});
            if (!area.w || !area.h) continue;
            for (int sy=area.y/tile_size;sy<=(area.y+area.h-1)/tile_size;++sy)
                for (int sx=area.x/tile_size;sx<=(area.x+area.w-1)/tile_size;++sx) {
                    const auto key=static_cast<std::uint64_t>(sy)*static_cast<unsigned>(image.columns())+static_cast<unsigned>(sx);
                    if (!std::binary_search(ids[i].begin(),ids[i].end(),key)) continue;
                    image.read_tile(sx,sy,src);
                    const int x0=sx*tile_size,y0=sy*tile_size;
                    const auto part=overlap(area,{x0,y0,tile_size,tile_size});
                    for (int y=part.y;y<part.y+part.h;++y) {
                        cancel(stop);
                        auto to=static_cast<std::size_t>(y+layer.y-oy)*tile_size+static_cast<unsigned>(part.x+layer.x-ox);
                        auto from=static_cast<std::size_t>(y-y0)*tile_size+static_cast<unsigned>(part.x-x0);
                        for (int x=0;x<part.w;++x,++to,++from) dst[to]=over(dst[to],src[from],layer.opacity,layer.blend);
                    }
                }
        }
        bool occupied=false;
        // Clear invalid edge padding and omit all-zero result tiles.
        for (int y=0;y<tile_size;++y) for (int x=0;x<tile_size;++x) {
            auto& p=dst[static_cast<std::size_t>(y)*tile_size+static_cast<unsigned>(x)];
            if (x>=region.w || y>=region.h) p={};else occupied|=p!=Pixel{};
        }
        if (occupied) out->write_tile(tx,ty,dst);
    }
    cancel(stop);return out;
}
} // namespace bps::native_composite
