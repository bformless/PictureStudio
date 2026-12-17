#pragma once

#include "vector_appearance.hpp"
#include <array>
#include <cmath>
#include <numbers>
#include <span>

namespace cs {
// Original two-dimensional, periodic material-inspired motifs (not optical material models).
enum class MaterialPattern : unsigned {
    Cow, Zebra, Tiger, Leopard, Paper, Linen, Cotton, Wood, Stone, Marble,
    CircuitBoard, Microchip, BrushedMetal, Leather, Granite, Brick, CarbonFiber, Denim
};
inline constexpr unsigned material_pattern_count=18;
inline constexpr unsigned material_tile_side=128;
// Every recipe has a corresponding palette ordered from dark to light or base to accent.
[[nodiscard]] inline std::vector<Pixel> material_colors(MaterialPattern kind) {
    switch (kind) {
        case MaterialPattern::Cow:return {0xff211d1aU,0xfffaf5e8U};
        case MaterialPattern::Zebra:return {0xff141517U,0xfffffdf7U};
        case MaterialPattern::Tiger:return {0xff211711U,0xffbd5a13U,0xfff9ad46U,0xffffd58bU};
        case MaterialPattern::Leopard:return {0xff302018U,0xff8a4c24U,0xffce9350U,0xfff7ce8cU};
        case MaterialPattern::Paper:return {0xffb5aa92U,0xffe6dfceU,0xfffdfaf2U};
        case MaterialPattern::Linen:return {0xff806d57U,0xffc7ad8aU,0xfff0dfc5U};
        case MaterialPattern::Cotton:return {0xffa5a39dU,0xffd9d7cfU,0xfffaf9f2U};
        case MaterialPattern::Wood:return {0xff492c1bU,0xff89532cU,0xffcb914cU,0xffeac48aU};
        case MaterialPattern::Stone:return {0xff484c4dU,0xff777b7aU,0xffc4c0b7U};
        case MaterialPattern::Marble:return {0xff535660U,0xffa6a4abU,0xffe6e3dcU,0xfffdfbf7U};
        case MaterialPattern::CircuitBoard:return {0xff133323U,0xff1e6b40U,0xff429a64U,0xffbc8e3fU,0xffe6d3a6U};
        case MaterialPattern::Microchip:return {0xff111a29U,0xff303948U,0xff646c7aU,0xffb6904bU,0xffead5a1U};
        case MaterialPattern::BrushedMetal:return {0xff505861U,0xffa2abb2U,0xffe5e9ecU};
        case MaterialPattern::Leather:return {0xff3d2015U,0xff75432cU,0xffa96d44U};
        case MaterialPattern::Granite:return {0xff24252aU,0xff777277U,0xffc0b5acU,0xffe8e1d8U};
        case MaterialPattern::Brick:return {0xff633026U,0xffb65840U,0xffd8866aU,0xffdfd4bdU};
        case MaterialPattern::CarbonFiber:return {0xff111418U,0xff353c44U,0xff6a727cU};
        case MaterialPattern::Denim:return {0xff142b4cU,0xff365c89U,0xff91b2d0U};
    }
    throw std::invalid_argument("Unknown material pattern");
}
namespace material_detail {
// Stable integer mixing with deliberately defined modulo-2^32 overflow.
[[nodiscard]] constexpr std::uint32_t hash(unsigned x,unsigned y,unsigned seed) noexcept {
    std::uint32_t h=static_cast<std::uint32_t>(x)*0x9e3779b9U ^ static_cast<std::uint32_t>(y)*0x85ebca6bU ^ seed*0x27d4eb2dU;
    h^=h>>16U;h*=0x7feb352dU;h^=h>>15U;h*=0x846ca68bU;return h^(h>>16U);
}
// Convert a hash to a reproducible 24-bit normalized scalar.
[[nodiscard]] constexpr double unit(unsigned x,unsigned y,unsigned seed) noexcept {
    return static_cast<double>(hash(x,y,seed)>>8U)/16777215.0;
}
// Fold a small signed lattice coordinate into its periodic positive range.
[[nodiscard]] constexpr unsigned wrap(int v,unsigned n) noexcept {
    const int size=static_cast<int>(n);return static_cast<unsigned>((v%size+size)%size);
}
// Cubic interpolation with zero derivative at both endpoints.
[[nodiscard]] constexpr double smooth(double t) noexcept {return t*t*(3.0-2.0*t);}
// Periodic, bilinearly interpolated value noise; frequencies are positive and bounded.
[[nodiscard]] inline double noise(double x,double y,unsigned nx,unsigned ny,unsigned seed) noexcept {
    const double px=x*nx,py=y*ny;const int ix=static_cast<int>(std::floor(px)),iy=static_cast<int>(std::floor(py));
    const double u=smooth(px-ix),v=smooth(py-iy);
    const auto a=wrap(ix,nx),b=wrap(ix+1,nx),c=wrap(iy,ny),d=wrap(iy+1,ny);
    return std::lerp(std::lerp(unit(a,c,seed),unit(b,c,seed),u),std::lerp(unit(a,d,seed),unit(b,d,seed),u),v);
}
// Normalized periodic sine; integer frequencies produce a repeatable tile.
[[nodiscard]] inline double wave(double t) noexcept {return 0.5+0.5*std::sin(2.0*std::numbers::pi_v<double>*t);}
// Soft transition within the two distinct supplied endpoints.
[[nodiscard]] inline double threshold(double x,double a,double b) noexcept {return smooth(std::clamp((x-a)/(b-a),0.0,1.0));}
// Positive fractional part, including negative warped coordinates.
[[nodiscard]] inline double fract(double x) noexcept {return x-std::floor(x);}
// Find a local nearest jittered cell center across periodic tile boundaries.
[[nodiscard]] inline double spot_distance(double u,double v,unsigned n) noexcept {
    const double x=u*n,y=v*n;const int ix=static_cast<int>(std::floor(x)),iy=static_cast<int>(std::floor(y));double best=4;
    for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) {
        const int ax=ix+dx,ay=iy+dy;const auto cx=wrap(ax,n),cy=wrap(ay,n);
        const double px=x-(ax+0.15+0.7*unit(cx,cy,81)),py=y-(ay+0.15+0.7*unit(cx,cy,82));
        best=std::min(best,px*px+py*py);
    }
    return std::sqrt(best);
}
// Evaluate one original normalized motif at a periodic tile coordinate.
[[nodiscard]] inline double value(MaterialPattern kind,double u,double v) noexcept {
    const double coarse=noise(u,v,5,5,11),medium=noise(u,v,13,13,19),fine=noise(u,v,64,64,29);
    switch (kind) {
        case MaterialPattern::Cow:return threshold(0.78*coarse+0.22*medium,0.46,0.51);
        case MaterialPattern::Zebra:return threshold(wave(5*u+1.6*coarse+0.55*std::sin(2*std::numbers::pi_v<double>*v)),0.43,0.53);
        case MaterialPattern::Tiger:return 0.2*fine+0.8*threshold(wave(4*u+1.8*coarse+0.7*std::sin(2*std::numbers::pi_v<double>*v)),0.27,0.47);
        case MaterialPattern::Leopard: {
            const double d=spot_distance(u+0.025*(coarse-0.5),v+0.025*(medium-0.5),6);
            const double outer=threshold(d,0.31,0.42),inner=1-threshold(d,0.14,0.22);
            return std::clamp(0.10+0.77*outer+0.46*inner+0.06*(fine-0.5),0.0,1.0);
        }
        case MaterialPattern::Paper:return 0.42+0.22*coarse+0.16*medium+0.18*fine;
        case MaterialPattern::Linen: {
            const double warp=wave(24*u),weft=wave(24*v);
            const auto x=static_cast<unsigned>(u*24),y=static_cast<unsigned>(v*24);
            return 0.20+0.55*((x+y)%2U?warp:weft)+0.15*fine;
        }
        case MaterialPattern::Cotton:return 0.32+0.28*wave(32*u)*wave(32*v)+0.25*fine+0.1*medium;
        case MaterialPattern::Wood:return 0.12+0.64*wave(8*u+2.2*noise(u,v,4,2,37))+0.18*noise(u,v,64,3,41);
        case MaterialPattern::Stone:return 0.43*coarse+0.32*medium+0.25*fine;
        case MaterialPattern::Marble: {
            const double vein=wave(3*u+2*v+1.7*coarse+0.55*medium);
            return 0.10+0.82*threshold(vein,0.015,0.38)+0.08*fine;
        }
        case MaterialPattern::CircuitBoard: {
            const double x=fract(u*4),y=fract(v*4);const auto cx=static_cast<unsigned>(u*4),cy=static_cast<unsigned>(v*4);
            const double dx=x-0.5,dy=y-0.5,dist=dx*dx+dy*dy;
            if (dist<0.009) return dist<0.0025?0.12:0.98;
            if (std::abs(dx)<0.035 || (std::abs(dy)<0.035 && (cx+cy)%2U)) return 0.84;
            return 0.24+0.09*fine;
        }
        case MaterialPattern::Microchip: {
            const double x=std::abs(u-0.5),y=std::abs(v-0.5);
            if (x<0.29 && y<0.29) return 0.18+0.15*wave(u*16)*wave(v*16)+0.1*fine;
            if ((x<0.44 && y<0.29 && wave(v*20)>0.55) || (y<0.44 && x<0.29 && wave(u*20)>0.55)) return 0.92;
            return 0.04+0.10*fine;
        }
        case MaterialPattern::BrushedMetal:return 0.15+0.65*noise(u,v,3,96,53)+0.18*wave(2*u);
        case MaterialPattern::Leather:return 0.23+0.48*threshold(spot_distance(u,v,12),0.13,0.42)+0.16*medium+0.09*fine;
        case MaterialPattern::Granite:return std::clamp(0.26*coarse+0.30*medium+0.55*fine,0.0,1.0);
        case MaterialPattern::Brick: {
            const unsigned row=static_cast<unsigned>(v*4);const double x=fract(u*2+((row%2U)?0.5:0.0)),y=fract(v*4);
            if (x<0.025 || x>0.975 || y<0.04 || y>0.96) return 0.99;
            return 0.23+0.38*medium+0.20*fine;
        }
        case MaterialPattern::CarbonFiber: {
            const auto x=static_cast<unsigned>(u*8),y=static_cast<unsigned>(v*8);
            return 0.10+0.58*((x+y)%2U?wave(u*32):wave(v*32))+0.10*fine;
        }
        case MaterialPattern::Denim:return 0.16+0.46*wave(28*u+28*v)+0.20*wave(48*u)+0.10*fine;
    }
    return 0.0;
}
} // namespace material_detail

// Bake a bounded reusable tile from a palette sampler; both raster and text use the same tile.
template<class PaletteSampler>
[[nodiscard]] inline VectorTexturePtr make_material_tile(MaterialPattern kind,PaletteSampler sample) {
    if (static_cast<unsigned>(kind)>=material_pattern_count) throw std::invalid_argument("Unknown material pattern");
    std::vector<Pixel> pixels;pixels.reserve(static_cast<std::size_t>(material_tile_side)*material_tile_side);
    for (unsigned y=0;y<material_tile_side;++y) for (unsigned x=0;x<material_tile_side;++x)
        pixels.push_back(sample(material_detail::value(kind,(x+0.5)/material_tile_side,(y+0.5)/material_tile_side)));
    return std::make_shared<const VectorTexture>(material_tile_side,material_tile_side,std::move(pixels));
}
} // namespace cs
