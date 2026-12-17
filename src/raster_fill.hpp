#pragma once

#include "selection_mask.hpp"
#include "vector_appearance.hpp"
#include "material_fill.hpp"
#include <numbers>
#include <string_view>

namespace cs {

// Map a bounded selection to a palette gradient, procedural pattern or repeating texture.
enum class RasterFillGeometry : unsigned {
    Horizontal, ReverseHorizontal, Vertical, ReverseVertical,
    DiagonalDown, DiagonalUp, ReverseDiagonalDown, ReverseDiagonalUp,
    Radial, Square, Conical, Spiral, Mosaic, Checker, Stripes, Dots, Texture,
    Cow, Zebra, Tiger, Leopard, Paper, Linen, Cotton, Wood, Stone, Marble,
    CircuitBoard, Microchip, BrushedMetal, Leather, Granite, Brick, CarbonFiber, Denim
};
inline constexpr unsigned raster_fill_geometry_count=17+material_pattern_count;
inline constexpr std::array<std::string_view,raster_fill_geometry_count> raster_fill_geometry_names{
    "Left to right","Right to left","Top to bottom","Bottom to top","Diagonal down","Diagonal up",
    "Reverse diagonal down","Reverse diagonal up","Radial ellipse","Orthogonal square","Conical","Spiral",
    "Mosaic","Checker","Stripes","Dots","Repeating PNG texture","Cow spots","Zebra stripes","Tiger stripes",
    "Leopard spots","Paper","Linen","Cotton","Wood","Stone","Marble","Circuit board","Microchip",
    "Brushed metal","Leather","Granite","Brick","Carbon fiber","Denim"};
// Classify appended modes without changing any existing numeric identifiers.
[[nodiscard]] constexpr bool raster_material_geometry(RasterFillGeometry geometry) noexcept {
    const auto g=static_cast<unsigned>(geometry);return g>=17U && g<raster_fill_geometry_count;
}
// Map a validated material fill to its independent procedural recipe.
[[nodiscard]] constexpr MaterialPattern raster_material_kind(RasterFillGeometry geometry) {
    if (!raster_material_geometry(geometry)) throw std::invalid_argument("Not a material fill geometry");
    return static_cast<MaterialPattern>(static_cast<unsigned>(geometry)-17U);
}
// Return valid list indices, excluding the texture mode only when no texture is loaded.
[[nodiscard]] inline std::vector<RasterFillGeometry> raster_fill_choices(bool has_texture) {
    std::vector<RasterFillGeometry> choices;choices.reserve(raster_fill_geometry_count);
    for (unsigned i=0;i<raster_fill_geometry_count;++i)
        if (has_texture || i!=static_cast<unsigned>(RasterFillGeometry::Texture)) choices.push_back(static_cast<RasterFillGeometry>(i));
    return choices;
}
inline constexpr std::size_t raster_fill_color_limit=32;

// Snapshot the independently selected colors and geometry for a cancellable fill.
struct RasterFill {
    std::vector<Pixel> colors{0xff000000U,0xffffffffU};
    RasterFillGeometry geometry=RasterFillGeometry::Horizontal;
    unsigned cell=16;
    unsigned repeats=1;
    VectorTexturePtr texture;
};

// Check the complete fill contract before allocating an output or accepting a setting.
inline void validate_raster_fill(const RasterFill& fill) {
    if (fill.colors.empty() || fill.colors.size()>raster_fill_color_limit ||
        static_cast<unsigned>(fill.geometry)>=raster_fill_geometry_count ||
        fill.cell<1U || fill.cell>4096U || fill.repeats<1U || fill.repeats>20U ||
        (fill.geometry==RasterFillGeometry::Texture && !fill.texture))
        throw std::invalid_argument("Invalid raster fill palette, geometry, cell size or repeat count");
}

inline constexpr std::array<std::string_view,24> raster_fill_names{
    "Rainbow","Spectrum (RGB approximation)","Synthwave","Retrowave","Psywave","Goa",
    "Psychedelic","Ocean","Sunset","Forest","Pastel","Monochrome",
    "Gold","Silver","Bronze","Platinum","Copper","Steel","Brass","Titanium","Chrome","Rose gold","Iron","Pewter"};

// Return original artistic presets, not standardized physical spectral measurements.
[[nodiscard]] inline std::vector<Pixel> raster_fill_preset(std::size_t index) {
    switch (index) {
        case 0:return {0xffff0000U,0xffff8000U,0xffffff00U,0xff00ff00U,0xff00ffffU,0xff0000ffU,0xff8000ffU,0xffff00ffU};
        case 1:return {0xff6a00a8U,0xff3434ffU,0xff00c8ffU,0xff00e04cU,0xffffff00U,0xffff8600U,0xffe00000U};
        case 2:return {0xff160b35U,0xff542080U,0xffe72e9bU,0xffff845bU,0xffffd66bU};
        case 3:return {0xff1a103cU,0xff4a367eU,0xffed4292U,0xffffa45cU,0xff56e4dfU};
        case 4:return {0xff23105cU,0xff594affU,0xff00e8ccU,0xffb7ff26U,0xffff53e8U,0xff23105cU};
        case 5:return {0xff110b32U,0xff5029b9U,0xff00ffc6U,0xffa4ff00U,0xffffc500U,0xffff3966U};
        case 6:return {0xffff145bU,0xffffdc00U,0xff39ff14U,0xff00ecffU,0xff7048ffU,0xffff00d4U};
        case 7:return {0xff071c3bU,0xff125a88U,0xff08a6b0U,0xffa4f3e5U};
        case 8:return {0xff2a144aU,0xffae3166U,0xfff56d43U,0xffffcb80U};
        case 9:return {0xff10331eU,0xff387244U,0xff94aa56U,0xffe2d6a5U};
        case 10:return {0xffffb3c9U,0xffffdab7U,0xffc7edd7U,0xffb7dafaU,0xffd9c1efU};
        case 11:return {0xff000000U,0xffffffffU};
        case 12:return {0xff6b420dU,0xffc98d25U,0xffffed9bU,0xffb47a19U,0xffffd366U,0xff80500dU};
        case 13:return {0xff505862U,0xffa5aeb7U,0xfff8fbffU,0xff8e99a5U,0xffdce1e7U,0xff737b84U};
        case 14:return {0xff4b2b1dU,0xff9a5d35U,0xffe2b783U,0xff86502cU,0xffc28a57U,0xff583821U};
        case 15:return {0xff686d79U,0xffc7cbd2U,0xfffafbffU,0xff9aa1abU,0xffe1e4e9U};
        case 16:return {0xff582619U,0xffb9683dU,0xffffc5a0U,0xffa14d29U,0xffe9956bU,0xff673321U};
        case 17:return {0xff2e3b48U,0xff76838dU,0xffdbe0e6U,0xff657381U,0xffaeb9c4U};
        case 18:return {0xff5d4a20U,0xffb69a48U,0xfff5e6a1U,0xff9b8038U,0xffddc875U};
        case 19:return {0xff3d4550U,0xff969ba9U,0xffd9deebU,0xff7b8292U,0xffb9c3cfU};
        case 20:return {0xff1e2732U,0xff8d9babU,0xfffdfdffU,0xff4b5c6eU,0xffe2e8efU,0xff25303eU};
        case 21:return {0xff713b3aU,0xffbf8077U,0xffffded0U,0xffb36e67U,0xffe6a79bU};
        case 22:return {0xff222529U,0xff5a5d62U,0xffb4b9bfU,0xff41454aU,0xff868b90U};
        case 23:return {0xff54585bU,0xff9a9d9bU,0xffd6d5cdU,0xff777d80U,0xffb6bab8U};
        default:throw std::out_of_range("Unknown fill palette");
    }
}

// Interpolate equally spaced straight-alpha stops through premultiplied encoded RGB.
[[nodiscard]] inline Pixel raster_palette_sample(std::span<const Pixel> colors,double t) noexcept {
    if (colors.empty()) return 0;
    if (colors.size()==1U || !(t>0.0)) return colors.front();
    if (t>=1.0) return colors.back();
    const double position=t*static_cast<double>(colors.size()-1U);
    const auto i=std::min(colors.size()-2U,static_cast<std::size_t>(position));
    return masked_mix(colors[i],colors[i+1U],static_cast<unsigned>(std::lround((position-static_cast<double>(i))*255.0)));
}

// Build the same immutable tile for raster fill and text/vector texture paint.
[[nodiscard]] inline VectorTexturePtr raster_material_tile(const RasterFill& fill) {
    validate_raster_fill(fill);
    // Sample the independently editable palette with the existing alpha interpolation contract.
    return make_material_tile(raster_material_kind(fill.geometry),[&fill](double t){return raster_palette_sample(fill.colors,t);});
}
// Select a geometry with optional suggested palette and a practical initial material period.
inline void set_raster_fill_geometry(RasterFill& fill,RasterFillGeometry geometry,bool suggested=true) {
    if (static_cast<unsigned>(geometry)>=raster_fill_geometry_count || (geometry==RasterFillGeometry::Texture && !fill.texture))
        throw std::invalid_argument("Invalid or unavailable fill geometry");
    validate_raster_fill(fill);
    if (suggested && raster_material_geometry(geometry)) {
        fill.colors=material_colors(raster_material_kind(geometry));
        if (geometry!=fill.geometry) fill.cell=material_tile_side;
    }
    fill.geometry=geometry;validate_raster_fill(fill);
}

// Deterministic unsigned cell mixing; overflow is defined modulo 2^32.
[[nodiscard]] constexpr std::uint32_t raster_fill_cell_hash(unsigned x,unsigned y) noexcept {
    std::uint32_t h=static_cast<std::uint32_t>(x)*0x9e3779b9U ^ static_cast<std::uint32_t>(y)*0x85ebca6bU;
    h^=h>>16U;h*=0x7feb352dU;h^=h>>15U;h*=0x846ca68bU;return h^(h>>16U);
}

// Cache selection coordinates and fill parameters once, then evaluate pure pixel samples.
class RasterFillSampler {
public:
    // The fill must outlive the sampler and remain unchanged; the selection bounds are nonempty.
    RasterFillSampler(const RasterFill& fill,Rect bounds):fill_(fill),bounds_(bounds) {
        validate_raster_fill(fill);
        if (bounds.w<1 || bounds.h<1 || bounds.w>max_dimension || bounds.h>max_dimension ||
            bounds.x<0 || bounds.y<0 || bounds.x>max_dimension-bounds.w || bounds.y>max_dimension-bounds.h)
            throw std::invalid_argument("Invalid fill bounds");
        sx_=bounds.w>1?1.0/(bounds.w-1):0.0;
        sy_=bounds.h>1?1.0/(bounds.h-1):0.0;
        if (raster_material_geometry(fill.geometry)) material_=raster_material_tile(fill);
    }
    // Evaluate at a canvas pixel inside the bounds; pattern origin follows the selection.
    [[nodiscard]] Pixel at(int x,int y) const noexcept {
        if (x<bounds_.x || y<bounds_.y || x>=bounds_.x+bounds_.w || y>=bounds_.y+bounds_.h) return 0;
        const int px=x-bounds_.x,py=y-bounds_.y;
        if (material_) {
            // Integer center sampling of the repeating tile avoids per-pixel noise and division in floating point.
            const unsigned tx=(2U*(static_cast<unsigned>(px)%fill_.cell)+1U)*material_tile_side/(2U*fill_.cell);
            const unsigned ty=(2U*(static_cast<unsigned>(py)%fill_.cell)+1U)*material_tile_side/(2U*fill_.cell);
            return material_->pixels()[static_cast<std::size_t>(ty)*material_tile_side+tx];
        }
        const auto cx=static_cast<unsigned>(px)/fill_.cell,cy=static_cast<unsigned>(py)/fill_.cell;
        const auto& colors=fill_.colors;
        using G=RasterFillGeometry;
        switch (fill_.geometry) {
            case G::Mosaic:return colors[raster_fill_cell_hash(cx,cy)%colors.size()];
            case G::Checker:return colors[(static_cast<std::size_t>(cx)+cy)%colors.size()];
            case G::Stripes:return colors[cx%colors.size()];
            case G::Dots: {
                const double u=(static_cast<unsigned>(px)%fill_.cell+0.5)/fill_.cell-0.5;
                const double v=(static_cast<unsigned>(py)%fill_.cell+0.5)/fill_.cell-0.5;
                return colors.size()>1U && u*u+v*v<=0.1225?colors[1U+raster_fill_cell_hash(cx,cy)%(colors.size()-1U)] : colors.front();
            }
            case G::Texture: {
                // The longest texture side spans one cell; retain the native aspect ratio.
                const auto longest=std::max(fill_.texture->width(),fill_.texture->height());
                const double scale=static_cast<double>(longest)/fill_.cell;
                return fill_.texture->sample((px+0.5)*scale/fill_.texture->width(),
                    (py+0.5)*scale/fill_.texture->height());
            }
            default:break;
        }
        const double u=px*sx_,v=py*sy_;
        const double dx=bounds_.w>1?2*u-1:0,dy=bounds_.h>1?2*v-1:0;
        constexpr double tau=2.0*std::numbers::pi_v<double>;
        double t=0;
        switch (fill_.geometry) {
            case G::Horizontal:t=u;break;
            case G::ReverseHorizontal:t=1-u;break;
            case G::Vertical:t=v;break;
            case G::ReverseVertical:t=1-v;break;
            case G::DiagonalDown:t=(u+v)*0.5;break;
            case G::DiagonalUp:t=(u+1-v)*0.5;break;
            case G::ReverseDiagonalDown:t=1-(u+v)*0.5;break;
            case G::ReverseDiagonalUp:t=(1-u+v)*0.5;break;
            case G::Radial:t=std::hypot(dx,dy)/std::numbers::sqrt2_v<double>;break;
            case G::Square:t=std::max(std::abs(dx),std::abs(dy));break;
            case G::Conical:t=(std::atan2(dy,dx)+std::numbers::pi_v<double>)/tau;break;
            case G::Spiral:t=(std::atan2(dy,dx)+std::numbers::pi_v<double>)/tau+std::hypot(dx,dy);t-=std::floor(t);break;
            default:break;
        }
        t=std::clamp(t,0.0,1.0);
        if (fill_.repeats>1U && t<1.0) {t*=fill_.repeats;t-=std::floor(t);}
        return raster_palette_sample(colors,t);
    }
private:
    const RasterFill& fill_;
    Rect bounds_;
    VectorTexturePtr material_;
    double sx_=0,sy_=0;
};

// Discover the exact 4-connected seed-color region inside optional selection coverage.
// A scanline frontier avoids storing a point per filled pixel; dense scratch is bounded.
[[nodiscard]] inline PixelSelection raster_fill_component(TiledImage& image,Point seed,const PixelSelection* mask,
    std::stop_token stop={}) {
    if (stop.stop_requested()) throw std::runtime_error("Fill cancelled");
    const int w=image.width(),h=image.height();
    if (!image.contains(seed.x,seed.y) || (mask && (mask->width()!=w || mask->height()!=h)))
        throw std::invalid_argument("Invalid fill seed or selection dimensions");
    if (mask && !mask->at(seed.x,seed.y)) return PixelSelection(w,h);
    const Rect b=mask?mask->bounds():Rect{0,0,w,h};
    PixelSelection::check_work(b);
    const auto stride=static_cast<std::size_t>(b.w);
    const auto reference=image.pixel(seed.x,seed.y);
    std::vector<std::uint8_t> visited(stride*static_cast<std::size_t>(b.h));
    // Map a coordinate in the bounded region to its visited byte.
    const auto index=[&](int x,int y) noexcept {return static_cast<std::size_t>(y-b.y)*stride+static_cast<std::size_t>(x-b.x);};
    // Cache eligibility once per reached source tile in the same bounded byte buffer.
    // Unknown, blocked, candidate, visited: 0, 1, 2, 255 respectively.
    const auto matches=[&](int x,int y) {
        auto& state=visited[index(x,y)];
        if (state==0U) {
            if (stop.stop_requested()) throw std::runtime_error("Fill cancelled");
            const int tx=x/tile_side,ty=y/tile_side,ox=tx*tile_side,oy=ty*tile_side;
            const auto part=intersect_mask_rect(b,{ox,oy,tile_side,tile_side});
            const Tile* pixels=image.has_written_tile(tx,ty)?&image.tile(tx,ty):nullptr;
            const auto* coverage=mask && !mask->rectangular()?mask->coverage_tile(tx,ty):nullptr;
            for (int sy=part.y;sy<part.y+part.h;++sy) for (int sx=part.x;sx<part.x+part.w;++sx) {
                const auto offset=static_cast<std::size_t>(sy-oy)*tile_side+static_cast<std::size_t>(sx-ox);
                auto& value=visited[index(sx,sy)];
                // The seed or a previous run can already have marked a visited byte.
                if (value==0U) value=(!mask || mask->rectangular() || (coverage && (*coverage)[offset])) &&
                    (pixels?(*pixels)[offset]:0U)==reference?2U:1U;
            }
        }
        return state==2U;
    };
    // Expand and mark an entire new run before enqueueing, avoiding duplicate frontier entries.
    const auto mark_run=[&](int x,int y) {
        int left=x,right=x;
        while (left>b.x && matches(left-1,y)) --left;
        while (right<b.x+b.w-1 && matches(right+1,y)) ++right;
        std::fill_n(visited.data()+index(left,y),right-left+1,std::uint8_t{255});
        return std::pair{left,right};
    };
    // Store both endpoints to avoid merging neighboring already queued runs.
    struct Run {int left,right,y;};
    std::vector<Run> runs;
    const auto [first,last]=mark_run(seed.x,seed.y);runs.push_back({first,last,seed.y});
    Rect bounds{first,seed.y,last-first+1,1};
    while (!runs.empty()) {
        if (stop.stop_requested()) throw std::runtime_error("Fill cancelled");
        const auto run=runs.back();runs.pop_back();
        for (const int dy:{-1,1}) {
            const int y=run.y+dy;
            if (y<b.y || y>=b.y+b.h) continue;
            for (int x=run.left;x<=run.right;) {
                if (!matches(x,y)) {++x;continue;}
                const auto [l,r]=mark_run(x,y);
                if (runs.size()>=1'000'000U) throw std::length_error("Fill frontier budget exceeded");
                runs.push_back({l,r,y});
                bounds=mask_union(bounds,{l,y,r-l+1,1});x=r+1;
            }
        }
    }
    // Preserve soft coverage exactly once in the eventual fill composition.
    return PixelSelection::generate(w,h,bounds,[&](int x,int y) {
        return visited[index(x,y)]==255U?(mask?mask->at(x,y):255U):0U;
    },stop);
}

} // namespace cs
