#pragma once

#include "document.hpp"
#include "rich_text_spans.hpp"
#include "raster_fill.hpp"
#include <algorithm>
#include <stdexcept>
#include <utility>
#include <numbers>

namespace cs {
// Relative stretch controls preserve the original affine rotation, shear and anchor.
[[nodiscard]] inline VectorAffine text_studio_scale(VectorAffine original,double horizontal,double vertical) {
    if (!std::isfinite(horizontal) || !std::isfinite(vertical) || horizontal<10.0 || horizontal>400.0 || vertical<10.0 || vertical>400.0)
        throw std::invalid_argument("Text stretch must be 10..400 percent");
    return compose_affine(original,{horizontal/100.0,0,0,vertical/100.0,0,0});
}
// Change only the selected character attributes; preserve unrelated range colors or fonts.
[[nodiscard]] inline std::vector<TextStyleSpan> text_studio_format(const std::string& text,const VectorTypography& style,
    unsigned first,unsigned last,const std::optional<TextCharacterStyle>& font,const std::optional<Pixel>& color,bool change_color) {
    const auto count=text_cluster_boundaries(text).bytes.size()-1U;validate_text_spans(style.spans,count);
    if (first>=last || last>count) throw std::invalid_argument("Invalid highlighted text range");
    if (font) validate_text_character_style(*font);
    std::vector<unsigned> cuts{first,last};cuts.reserve(2U+style.spans.size()*2U);
    for (const auto& span:style.spans) {
        if (span.first>first && span.first<last) cuts.push_back(span.first);
        if (span.last>first && span.last<last) cuts.push_back(span.last);
    }
    std::sort(cuts.begin(),cuts.end());cuts.erase(std::unique(cuts.begin(),cuts.end()),cuts.end());
    std::vector<TextStyleSpan> result;result.reserve(std::min(rich_text_span_limit,style.spans.size()+cuts.size()));
    for (const auto& span:style.spans) if (span.first<first)
        append_text_span(result,{span.first,std::min(span.last,first),span.style});
    for (std::size_t i=0;i+1U<cuts.size();++i) {
        auto attrs=text_style_at(style,cuts[i]);
        if (font) {const auto old_color=attrs.color;attrs=*font;attrs.color=old_color;}
        if (change_color) attrs.color=color;
        append_text_span(result,{cuts[i],cuts[i+1U],std::move(attrs)});
    }
    for (const auto& span:style.spans) if (span.last>last)
        append_text_span(result,{std::max(span.first,last),span.last,span.style});
    return result;
}
// Translate the shared palette into the native editable vector fill grammar.
// Complex/repeated fills use a bounded sampled texture, not an unbounded bitmap.
[[nodiscard]] inline Graphic vector_palette_fill(Graphic g,const RasterFill& fill) {
    validate_graphic(g);validate_raster_fill(fill);
    if (!fillable_graphic(g)) throw std::invalid_argument("Select a closed vector object for this fill");
    if (!g.geometry && g.kind!=GraphicKind::Boolean) g=as_vector_path(std::move(g),true);
    using G=RasterFillGeometry;
    g.filled=true;g.fill=fill.colors.front();g.fill_end=fill.colors.back();g.fill_mode=FillMode::Solid;
    g.gradient_stops.clear();g.gradient_axis.reset();g.fill_transform.reset();g.fill_texture.reset();
    const auto b=g.bounds;
    if (fill.geometry==G::Texture) {
        const double scale=static_cast<double>(fill.cell)/std::max(fill.texture->width(),fill.texture->height());
        g.fill_texture=TexturePattern{fill.texture,{scale*fill.texture->width(),0,0,scale*fill.texture->height(),static_cast<double>(b.x),static_cast<double>(b.y)}};
        g.fill=0xffffffffU;
    } else if (raster_material_geometry(fill.geometry)) {
        // Keep a full-resolution repeating material tile instead of resampling the entire text bounds.
        const auto tile=raster_material_tile(fill);const double period=fill.cell;
        g.fill_texture=TexturePattern{tile,{period,0,0,period,static_cast<double>(b.x),static_cast<double>(b.y)}};
        g.fill=0xffffffffU;
    } else if (fill.colors.size()>1U) {
        // Construct a single gradient with exact ordered 16-bit intermediate stops.
        const bool linear=fill.geometry<=G::ReverseDiagonalUp;
        if (fill.repeats==1U && linear && b.w>1 && b.h>1) {
            const double x=b.x+0.5,y=b.y+0.5,w=b.w-1.0,h=b.h-1.0;
            VectorPoint a{x,y},covector{1.0/w,0};
            switch (fill.geometry) {
                case G::ReverseHorizontal:a.x+=w;covector.x=-1.0/w;break;
                case G::Vertical:covector={0,1.0/h};break;
                case G::ReverseVertical:a.y+=h;covector={0,-1.0/h};break;
                case G::DiagonalDown:covector={0.5/w,0.5/h};break;
                case G::DiagonalUp:a.y+=h;covector={0.5/w,-0.5/h};break;
                case G::ReverseDiagonalDown:a={x+w,y+h};covector={-0.5/w,-0.5/h};break;
                case G::ReverseDiagonalUp:a.x+=w;covector={-0.5/w,0.5/h};break;
                default:break;
            }
            // SVG and the portable renderer both project onto this gradient axis.
            const double norm=covector.x*covector.x+covector.y*covector.y;
            const VectorPoint z{a.x+covector.x/norm,a.y+covector.y/norm};
            g.fill_mode=FillMode::Horizontal;g.gradient_axis=std::array<VectorPoint,2>{a,z};
        } else if (fill.repeats==1U && fill.geometry==G::Radial && b.w>1 && b.h>1 && b.w<=10000 && b.h<=10000) {
            g.fill_mode=FillMode::Radial;
            g.fill_transform=VectorAffine{(b.w-1)*std::numbers::sqrt2_v<double>/2,0,0,(b.h-1)*std::numbers::sqrt2_v<double>/2,b.x+b.w/2.0,b.y+b.h/2.0};
        }
        if (g.fill_mode!=FillMode::Solid) {
            g.gradient_stops.reserve(fill.colors.size()-2U);
            for (std::size_t i=1;i+1U<fill.colors.size();++i) {
                const auto p=(i*65535U+(fill.colors.size()-1U)/2U)/(fill.colors.size()-1U);
                g.gradient_stops.push_back({static_cast<std::uint16_t>(p),fill.colors[i]});
            }
        } else {
            if (b.w>10000 || b.h>10000) throw std::length_error("Sampled vector fill exceeds 10000 pixels per axis");
            const auto w=static_cast<unsigned>(std::clamp(b.w,1,256)),h=static_cast<unsigned>(std::clamp(b.h,1,256));
            const int full_w=std::max(1,b.w),full_h=std::max(1,b.h);
            const RasterFillSampler sample(fill,{0,0,full_w,full_h});
            std::vector<Pixel> pixels;pixels.reserve(static_cast<std::size_t>(w)*h);
            for (unsigned y=0;y<h;++y) for (unsigned x=0;x<w;++x) {
                const int sx=static_cast<int>((2U*x+1U)*static_cast<unsigned>(full_w)/(2U*w));
                const int sy=static_cast<int>((2U*y+1U)*static_cast<unsigned>(full_h)/(2U*h));
                pixels.push_back(sample.at(sx,sy));
            }
            g.fill=0xffffffffU;
            g.fill_texture=TexturePattern{std::make_shared<const VectorTexture>(w,h,std::move(pixels)),
                {static_cast<double>(full_w),0,0,static_cast<double>(full_h),static_cast<double>(b.x),static_cast<double>(b.y)}};
        }
    }
    validate_graphic(g);return g;
}
// Preserve the Text Studio contract while sharing the closed-object paint implementation.
[[nodiscard]] inline Graphic text_studio_fill(Graphic g,const RasterFill& fill) {
    if (!g.typography || !g.geometry) throw std::invalid_argument("Select editable text for this fill");
    return vector_palette_fill(std::move(g),fill);
}
// Compare only attributes that change native glyph layout; paint and affine changes need no font access.
[[nodiscard]] inline bool text_studio_same_layout(const VectorTypography& a,const VectorTypography& b) noexcept {
    if (a.guide || b.guide || a.family!=b.family || a.height!=b.height || a.weight!=b.weight || a.italic!=b.italic ||
        a.underline!=b.underline || a.strikeout!=b.strikeout || a.tracking!=b.tracking || a.line_spacing!=b.line_spacing ||
        a.alignment!=b.alignment || a.right_to_left!=b.right_to_left || a.wrap_width!=b.wrap_width || a.spans.size()!=b.spans.size()) return false;
    for (std::size_t i=0;i<a.spans.size();++i) {
        const auto& x=a.spans[i];const auto& y=b.spans[i];
        if (x.first!=y.first || x.last!=y.last || x.style!=y.style) return false;
    }
    return true;
}
// Change only the placement and raster antialias policy of existing cached text.
[[nodiscard]] inline Graphic text_studio_reuse(const Graphic& previous,const VectorTypography& style) {
    if (!previous.typography || !text_studio_same_layout(*previous.typography,style)) throw std::invalid_argument("Text layout requires recapture");
    const auto& a=previous.typography->placement;const auto& b=style.placement;
    auto g=previous;
    if (a.a!=b.a || a.b!=b.b || a.c!=b.c || a.d!=b.d || a.e!=b.e || a.f!=b.f) {
        const double det=a.a*a.d-a.b*a.c;
        const VectorAffine inverse{a.d/det,-a.b/det,-a.c/det,a.a/det,(a.c*a.f-a.d*a.e)/det,(a.b*a.e-a.a*a.f)/det};
        // Reuse the already transformed immutable outline and its associated paint frame.
        g=affine_graphic(std::move(g),compose_affine(b,inverse),false);
    }
    g.typography->antialias=style.antialias;validate_graphic(g);return g;
}
// Rebuild a staged paragraph while retaining independent object appearance and locking.
[[nodiscard]] inline Graphic text_studio_rebuild(const Graphic* previous,VectorGeometryPtr local,std::string text,VectorTypography style,Pixel color) {
    auto fresh=outlined_text(std::move(local),std::move(text),std::move(style),color);
    if (!previous) return fresh;
    if (!previous->typography || previous->typography->guide) throw std::invalid_argument("Text studio requires ordinary text");
    auto g=*previous;
    const auto& a=previous->typography->placement;const auto& b=fresh.typography->placement;
    if (a.a!=b.a || a.b!=b.b || a.c!=b.c || a.d!=b.d || a.e!=b.e || a.f!=b.f) {
        const double det=a.a*a.d-a.b*a.c;
        const VectorAffine inverse{a.d/det,-a.b/det,-a.c/det,a.a/det,(a.c*a.f-a.d*a.e)/det,(a.b*a.e-a.a*a.f)/det};
        g=affine_graphic(std::move(g),compose_affine(b,inverse),false);
    }
    g.geometry=std::move(fresh.geometry);g.bounds=fresh.bounds;g.text=std::move(fresh.text);g.typography=std::move(fresh.typography);
    validate_graphic(g);return g;
}
// A bounded, font-independent preview uses the same path renderer as the canvas.
// The preview excludes separate masks/effects and fits text and its stroke to the panel.
[[nodiscard]] inline std::vector<Pixel> text_studio_preview(Graphic g,int width,int height) {
    if (width<16 || height<16 || width>512 || height>256 || !g.typography || !g.geometry)
        throw std::invalid_argument("Invalid text preview dimensions or object");
    g.object_appearance.reset();g.visible=true;
    const auto b=g.bounds;const double pad=static_cast<double>(g.stroke_width+2);
    const double factor=std::min({4.0,(width-8.0)/(b.w+2*pad),(height-8.0)/(b.h+2*pad)});
    const VectorAffine map{factor,0,0,factor,0.5*(width-factor*b.w)-factor*b.x,0.5*(height-factor*b.h)-factor*b.y};
    g=affine_graphic(std::move(g),map);
    std::size_t samples=g.geometry->sample_count();if (g.typography->paint_layers) for (const auto& l:*g.typography->paint_layers) samples+=l.outline->sample_count();
    const auto area=static_cast<std::uint64_t>(width)*static_cast<std::uint64_t>(height);
    if (area*std::max<std::size_t>(1,samples)*(g.typography->antialias?4U:1U)>160'000'000U)
        throw std::length_error("Text preview work budget exceeded; apply to inspect on canvas");
    std::vector<Pixel> out(static_cast<std::size_t>(area));
    for (int y=0;y<height;++y) for (int x=0;x<width;++x) {
        const Pixel bg=((x/8+y/8)%2)?0xffeeeeeeU:0xffccccccU;
        out[static_cast<std::size_t>(y)*static_cast<std::size_t>(width)+static_cast<std::size_t>(x)]=source_over(graphic_pixel(g,x,y),bg);
    }
    return out;
}
// Common visible Windows-1252 insertions; the native editor verifies outlines before insertion.
struct TextStudioSymbol {const wchar_t* name;const wchar_t* text;const char* codes;};
inline constexpr std::array<TextStudioSymbol,16> text_studio_symbols{{
    {L"Degree",L"\u00b0","00B0"},{L"Copyright",L"\u00a9","00A9"},{L"Registered",L"\u00ae","00AE"},{L"Trademark",L"\u2122","2122"},
    {L"Euro",L"\u20ac","20AC"},{L"Dollar",L"$","0024"},{L"Pound",L"\u00a3","00A3"},{L"Yen",L"\u00a5","00A5"},
    {L"Cent",L"\u00a2","00A2"},{L"Section",L"\u00a7","00A7"},{L"Plus / minus",L"\u00b1","00B1"},{L"Multiply",L"\u00d7","00D7"},
    {L"Divide",L"\u00f7","00F7"},{L"Bullet",L"\u2022","2022"},{L"Ellipsis",L"\u2026","2026"},{L"Sharp s",L"\u00df","00DF"}
}};
} // namespace cs
