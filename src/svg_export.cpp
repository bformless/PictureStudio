#include "svg_export.hpp"
#include "png_codec.hpp"
#include <sstream>
#include <string_view>

#include <array>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <ostream>
#include <stdexcept>
#include <string>

namespace cs {
namespace {

// Reject Unicode scalars not permitted by XML 1.0, preserving valid UTF-8.
[[nodiscard]] bool valid_xml_text(const std::string& value) noexcept {
    if (!valid_utf8(value)) return false;
    for (std::size_t i = 0; i < value.size();) {
        unsigned scalar = static_cast<unsigned char>(value[i++]);
        if (scalar >= 0xF0U) {
            scalar &= 7U;
            for (int j = 0; j < 3; ++j) scalar = (scalar << 6U) | (static_cast<unsigned char>(value[i++]) & 63U);
        } else if (scalar >= 0xE0U) {
            scalar &= 15U;
            for (int j = 0; j < 2; ++j) scalar = (scalar << 6U) | (static_cast<unsigned char>(value[i++]) & 63U);
        } else if (scalar >= 0xC0U) {
            scalar &= 31U;
            scalar = (scalar << 6U) | (static_cast<unsigned char>(value[i++]) & 63U);
        }
        if (!(scalar == 9U || scalar == 10U || scalar == 13U ||
              (scalar >= 0x20U && scalar <= 0xD7FFU) ||
              (scalar >= 0xE000U && scalar <= 0xFFFDU) ||
              (scalar >= 0x10000U && scalar <= 0x10FFFFU))) return false;
    }
    return true;
}

// Write XML character data or attributes without a parser or external dependency.
void escaped(std::ostream& output, const std::string& value) {
    if (!valid_xml_text(value)) throw std::invalid_argument("SVG text contains XML-invalid Unicode characters");
    for (char ch : value) {
        const auto c = static_cast<unsigned char>(ch);
        switch (c) {
            case '&': output << "&amp;"; break;
            case '<': output << "&lt;"; break;
            case '>': output << "&gt;"; break;
            case '\"': output << "&quot;"; break;
            case '\'': output << "&apos;"; break;
            default: output.put(static_cast<char>(c)); break;
        }
    }
}

// Encode an 8-bit RGB color using fixed-length, locale-independent notation.
void rgb(std::ostream& output, Pixel color) {
    constexpr std::array<char, 16> hex{'0','1','2','3','4','5','6','7','8','9','A','B','C','D','E','F'};
    output.put('#');
    for (int shift = 20; shift >= 0; shift -= 4)
        output.put(hex[static_cast<std::size_t>((color >> static_cast<unsigned>(shift)) & 15U)]);
}

// Emit SVG stroke and fill without losing straight-alpha channel information.
void style(std::ostream& output, const Graphic& graphic, const std::string& gradient_id, bool stroke_only=false, bool fill_only=false) {
    output << " stroke=\"";
    if (graphic.stroke_texture) output<<"url(#"<<gradient_id<<"st)";else rgb(output, graphic.stroke);
    output << "\" stroke-opacity=\"" << (fill_only?0.0:((graphic.stroke >> 24U) & 255U) / 255.0)
           << "\" stroke-width=\"" << (graphic.stroke_placement==StrokePlacement::Center?graphic.stroke_width:2*graphic.stroke_width) << "\"";
    if (graphic.stroke_pattern!=StrokePattern::Solid && !fill_only)
        output<<" stroke-dasharray=\""<<(graphic.stroke_pattern==StrokePattern::Dash?3.0:0.5)*graphic.stroke_width<<' '<<2*graphic.stroke_width<<"\"";
    if (stroke_only || !graphic.filled || !fillable_graphic(graphic)) {
        output << " fill=\"none\"";
    } else if (graphic.fill_texture) {
        output<<" fill=\"url(#"<<gradient_id<<"ft)\" fill-opacity=\""<<((graphic.fill>>24U)&255U)/255.0<<"\"";
    } else if (graphic.fill_mode != FillMode::Solid) {
        output << " fill=\"url(#" << gradient_id << ")\"";
    } else {
        output << " fill=\""; rgb(output, graphic.fill);
        output << "\" fill-opacity=\"" << ((graphic.fill >> 24U) & 255U) / 255.0 << "\"";
    }
}

// Write original cubic/linear controls, not the derived polygonal sampling cache.
void path_data(std::ostream& out,const VectorGeometry& geometry) {
    for (const auto& c:geometry.contours()) {
        out<<"M "<<c.nodes.front().x<<' '<<c.nodes.front().y;
        if (c.cubic) for (std::size_t i=1;i<c.nodes.size();i+=3U)
            out<<" C "<<c.nodes[i].x<<' '<<c.nodes[i].y<<' '<<c.nodes[i+1U].x<<' '<<c.nodes[i+1U].y<<' '<<c.nodes[i+2U].x<<' '<<c.nodes[i+2U].y;
        else for (std::size_t i=1;i<c.nodes.size();++i) out<<" L "<<c.nodes[i].x<<' '<<c.nodes[i].y;
        if (c.closed) out<<" Z";
        out<<' ';
    }
}
// Emit a single RGB/alpha stop using normalized SVG coordinates.
void gradient_stop(std::ostream& out,double position,Pixel color) {
    out<<"   <stop offset=\""<<position<<"\" stop-color=\"";rgb(out,color);
    out<<"\" stop-opacity=\""<<((color>>24U)&255U)/255.0<<"\"/>\n";
}
// Preserve all editable stops and the transformed gradient covector in SVG.
void gradient(std::ostream& out,const Graphic& g,const std::string& id) {
    if (!g.filled || g.fill_mode==FillMode::Solid || !fillable_graphic(g)) return;
    if (g.fill_transform) {
        const auto& m=*g.fill_transform;
        if (g.fill_mode==FillMode::Radial) {
            out<<"  <radialGradient id=\""<<id<<"\" gradientUnits=\"userSpaceOnUse\" cx=\"0\" cy=\"0\" r=\"1\" gradientTransform=\"matrix("<<m.a<<' '<<m.b<<' '<<m.c<<' '<<m.d<<' '<<m.e<<' '<<m.f<<")\">\n";
            gradient_stop(out,0,g.fill);for (const auto& stop:g.gradient_stops) gradient_stop(out,stop.position/65535.0,stop.color);
            gradient_stop(out,1,g.fill_end);out<<"  </radialGradient>\n";
        } else {
            out<<"  <pattern id=\""<<id<<"\" patternUnits=\"userSpaceOnUse\" width=\"1\" height=\"1\" patternTransform=\"matrix("<<m.a<<' '<<m.b<<' '<<m.c<<' '<<m.d<<' '<<m.e<<' '<<m.f<<")\">\n";
            // Emit disjoint cells so translucent colors never blend with the alternate color.
            const auto cell=[&](double x,double y,double w,double h,Pixel color) {
                out<<"   <rect x=\""<<x<<"\" y=\""<<y<<"\" width=\""<<w<<"\" height=\""<<h<<"\" fill=\"";rgb(out,color);out<<"\" fill-opacity=\""<<((color>>24U)&255U)/255.0<<"\"/>\n";
            };
            if (g.fill_mode==FillMode::Checker) {cell(0,0,.5,.5,g.fill);cell(.5,0,.5,.5,g.fill_end);cell(0,.5,.5,.5,g.fill_end);cell(.5,.5,.5,.5,g.fill);}
            else {cell(0,0,.5,1,g.fill);cell(.5,0,.5,1,g.fill_end);}
            out<<"  </pattern>\n";
        }
        return;
    }
    out<<"  <linearGradient id=\""<<id<<"\"";
    if (g.gradient_axis || g.geometry || g.kind==GraphicKind::Boolean) {
        const VectorPoint a{g.bounds.x+0.5,g.bounds.y+0.5};
        const auto axis=g.gradient_axis.value_or(std::array<VectorPoint,2>{a,{a.x+(g.fill_mode==FillMode::Horizontal?std::max(1,g.bounds.w-1):0),a.y+(g.fill_mode==FillMode::Vertical?std::max(1,g.bounds.h-1):0)}});
        out<<" gradientUnits=\"userSpaceOnUse\" x1=\""<<axis[0].x<<"\" y1=\""<<axis[0].y<<"\" x2=\""<<axis[1].x<<"\" y2=\""<<axis[1].y<<"\">\n";
    } else out<<" x1=\"0\" y1=\"0\" x2=\""<<(g.fill_mode==FillMode::Horizontal?1:0)<<"\" y2=\""<<(g.fill_mode==FillMode::Vertical?1:0)<<"\">\n";
    gradient_stop(out,0,g.fill);
    for (const auto& stop:g.gradient_stops) gradient_stop(out,stop.position/65535.0,stop.color);
    gradient_stop(out,1,g.fill_end);out<<"  </linearGradient>\n";
}
// Open a luminance mask covering the finite document (SVG 1.1 semantics).
void begin_mask(std::ostream& out,const std::string& id,int w,int h) {
    out<<"  <mask id=\""<<id<<"\" maskUnits=\"userSpaceOnUse\" maskContentUnits=\"userSpaceOnUse\" x=\"0\" y=\"0\" width=\""<<w<<"\" height=\""<<h<<"\">\n";
}
// Paint one mask through an existing geometry mask; black removes covered area.
void masked_rect(std::ostream& out,const std::string& id,int w,int h,bool white) {
    out<<"   <rect x=\"0\" y=\"0\" width=\""<<w<<"\" height=\""<<h<<"\" fill=\""<<(white?"white":"black")<<"\" mask=\"url(#"<<id<<")\"/>\n";
}
// Serialize Boolean expressions as bounded, nested vector masks, never raster images.
void geometry_mask(std::ostream& out,const Graphic& g,const std::string& id,int w,int h) {
    if (g.geometry) {
        begin_mask(out,id,w,h);out<<"   <path d=\"";path_data(out,*g.geometry);
        out<<"\" fill=\"white\" fill-rule=\""<<(g.geometry->nonzero()?"nonzero":"evenodd")<<"\"/>\n  </mask>\n";return;
    }
    const auto left=id+"_a",right=id+"_b";
    geometry_mask(out,g.children->front(),left,w,h);geometry_mask(out,g.children->back(),right,w,h);
    if (g.boolean_op==PathBoolean::Xor) {
        begin_mask(out,id+"_xor_ab",w,h);masked_rect(out,left,w,h,true);masked_rect(out,right,w,h,false);out<<"  </mask>\n";
        begin_mask(out,id+"_xor_ba",w,h);masked_rect(out,right,w,h,true);masked_rect(out,left,w,h,false);out<<"  </mask>\n";
    }
    begin_mask(out,id,w,h);
    switch (g.boolean_op) {
        case PathBoolean::Union:masked_rect(out,left,w,h,true);masked_rect(out,right,w,h,true);break;
        case PathBoolean::Intersection:out<<"   <g mask=\"url(#"<<right<<")\">\n";masked_rect(out,left,w,h,true);out<<"   </g>\n";break;
        case PathBoolean::Difference:masked_rect(out,left,w,h,true);masked_rect(out,right,w,h,false);break;
        case PathBoolean::Xor:masked_rect(out,id+"_xor_ab",w,h,true);masked_rect(out,id+"_xor_ba",w,h,true);break;
    }
    out<<"  </mask>\n";
}
// Encode the generated PNG without line breaks; the data URI has no external dependency.
void base64(std::ostream& out,std::string_view bytes) {
    constexpr std::string_view alphabet="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (std::size_t i=0;i<bytes.size();) {
        const auto a=static_cast<unsigned char>(bytes[i++]);const bool second=i<bytes.size();
        const auto b=second?static_cast<unsigned char>(bytes[i++]):0U;const bool third=i<bytes.size();
        const auto c=third?static_cast<unsigned char>(bytes[i++]):0U;
        const unsigned n=(static_cast<unsigned>(a)<<16U)|(b<<8U)|c;
        out.put(alphabet[(n>>18U)&63U]);out.put(alphabet[(n>>12U)&63U]);
        out.put(second?alphabet[(n>>6U)&63U]:'=');out.put(third?alphabet[n&63U]:'=');
    }
}
// Encode bounded RGBA data directly from a tile supplier into an embedded PNG.
void embedded_png(std::ostream& out,int w,int h,const TileSupplier& supply) {
    PngOptions options;options.color=PngOptions::Color::Rgba32;options.compression_level=6;
    std::ostringstream bytes(std::ios::out|std::ios::binary);write_png(bytes,w,h,supply,options);
    out<<"data:image/png;base64,";base64(out,bytes.str());
}
// Export a canvas-linked layer mask as white coverage, with bounded sparse PNG tiles.
void layer_mask_def(std::ostream& out,const PixelSelection& mask,std::size_t layer) {
    out<<"  <mask id=\"layerMask"<<layer<<"\" maskUnits=\"userSpaceOnUse\" maskContentUnits=\"userSpaceOnUse\" x=\"0\" y=\"0\" width=\""<<mask.width()<<"\" height=\""<<mask.height()<<"\">\n";
    if (mask.rectangular()) {
        const auto r=mask.bounds();
        if (!mask.empty()) out<<"   <rect x=\""<<r.x<<"\" y=\""<<r.y<<"\" width=\""<<r.w<<"\" height=\""<<r.h<<"\" fill=\"white\"/>\n";
    } else for (const auto& [id,block]:mask.blocks()) {
        const int x=static_cast<int>(id&65535U)*tile_side,y=static_cast<int>(id>>16U)*tile_side;
        const int w=std::min(tile_side,mask.width()-x),h=std::min(tile_side,mask.height()-y);
        out<<"   <image x=\""<<x<<"\" y=\""<<y<<"\" width=\""<<w<<"\" height=\""<<h<<"\" image-rendering=\"optimizeSpeed\" xlink:href=\"";
        // White RGB with coverage in alpha is equivalent in alpha and luminance masks.
        const TileSupplier supply=[&](int,int,Tile& scratch)->const Tile& {
            scratch.fill(0);
            for (int py=0;py<h;++py) for (int px=0;px<w;++px) {
                const auto n=static_cast<std::size_t>(py)*tile_side+static_cast<std::size_t>(px);
                scratch[n]=rgba(255,255,255,(*block)[n]);
            }
            return scratch;
        };
        embedded_png(out,w,h,supply);out<<"\"/>\n";
    }
    out<<"  </mask>\n";
}
// Define an image-backed SVG pattern with the same normalized mapping as the editor.
void texture_def(std::ostream& out,const TexturePattern& t,const std::string& id) {
    const auto m=t.transform;
    out<<"  <pattern id=\""<<id<<"\" patternUnits=\"userSpaceOnUse\" width=\"1\" height=\"1\" patternTransform=\"matrix("<<m.a<<' '<<m.b<<' '<<m.c<<' '<<m.d<<' '<<m.e<<' '<<m.f<<")\">\n";
    out<<"   <image x=\"0\" y=\"0\" width=\"1\" height=\"1\" preserveAspectRatio=\"none\" image-rendering=\"optimizeSpeed\" xlink:href=\"";
    // Texture dimensions are at most one tile; pad only the unused tile cells.
    const TileSupplier supply=[&](int,int,Tile& scratch)->const Tile& {
        scratch.fill(0);const auto pixels=t.image->pixels();const auto w=t.image->width(),h=t.image->height();
        for (unsigned y=0;y<h;++y) std::copy_n(pixels.begin()+static_cast<std::ptrdiff_t>(static_cast<std::size_t>(y)*w),w,scratch.begin()+static_cast<std::ptrdiff_t>(static_cast<std::size_t>(y)*tile_side));
        return scratch;
    };
    embedded_png(out,static_cast<int>(t.image->width()),static_cast<int>(t.image->height()),supply);out<<"\"/>\n  </pattern>\n";
}
// Embed one bounded tip image with the same per-stamp opacity and tint as the raster path.
void bitmap_tip_def(std::ostream& out,const Graphic& g,const std::string& id) {
    const auto& tip=*g.bitmap_brush;
    // Encode each immutable cell independently, preserving its own tint contract.
    const auto emit=[&](const VectorTexture& image,bool tint,const std::string& cell_id) {
        const auto w=image.width(),h=image.height();
        out<<"  <image id=\""<<cell_id<<"\" width=\"1\" height=\"1\" preserveAspectRatio=\"none\" image-rendering=\"optimizeSpeed\" xlink:href=\"";
        // Prepare the bounded RGBA tile once per exported cell.
        const TileSupplier supply=[&](int,int,Tile& scratch)->const Tile& {
            scratch.fill(0);const auto pixels=image.pixels();
            for (unsigned y=0;y<h;++y) for (unsigned x=0;x<w;++x)
                scratch[static_cast<std::size_t>(y)*tile_side+x]=bitmap_stamp_color(pixels[static_cast<std::size_t>(y)*w+x],g.stroke,tint);
            return scratch;
        };
        embedded_png(out,static_cast<int>(w),static_cast<int>(h),supply);out<<"\"/>\n";
    };
    if (!tip.pipe) {emit(*tip.image,tip.tint,id);return;}
    const auto& cells=tip.pipe->source()->pipe.cells;
    for (std::size_t i=0;i<cells.size();++i) emit(*cells[i].image,cells[i].mask,id+"_"+std::to_string(i));
}
// Emit ordered transformed instances of the shared bitmap tip.
void bitmap_stroke_svg(std::ostream& out,const Graphic& g,const std::string& id) {
    if (!(g.stroke>>24U)) return;
    const double nominal=static_cast<double>(g.stroke_width),diameter=g.stroke_placement==StrokePlacement::Center?nominal:2.0*nominal;
    // Convert centered stamp frames to SVG's normalized image-to-canvas matrix.
    const auto emit=[&](const BitmapStamp& stamp) {
        const double a=stamp.c*stamp.width,b=stamp.s*stamp.width,c=-stamp.s*stamp.height,d=stamp.c*stamp.height;
        out<<"  <use xlink:href=\"#"<<id;
        if (g.bitmap_brush->pipe) out<<'_'<<stamp.cell;
        out<<"\" transform=\"matrix("<<a<<' '<<b<<' '<<c<<' '<<d<<' '
            <<stamp.center.x-(a+c)*.5<<' '<<stamp.center.y-(b+d)*.5<<")\"";
        if (stamp.opacity!=1) out<<" opacity=\""<<stamp.opacity<<'"';
        out<<"/>\n";
    };
    visit_bitmap_stamps(*g.geometry,*g.bitmap_brush,g.width_profile,nominal,diameter,NibMap::make(g.nib_aspect,g.nib_angle),stroke_dash(g.stroke_pattern,g.stroke_width),nullptr,emit);
}
// Store the editor's sampled inward feather coverage as a bounded raster luminance mask.
// Vector path and stroke remain editable SVG geometry; mask resolution is document pixels.
void feather_def(std::ostream& out,const VectorGeometry& geometry,double radius,const std::string& id,int w,int h) {
    const auto r=clip_rect(geometry.bounds(),w,h);begin_mask(out,id,w,h);
    if (r.w>0 && r.h>0) {
        const auto area=static_cast<std::uint64_t>(r.w)*static_cast<std::uint64_t>(r.h);
        if (area>4'194'304U || area>64'000'000U/std::max<std::size_t>(1,geometry.sample_count())) throw std::length_error("Feathered SVG mask exceeds export work budget; use raster export or a smaller object");
        out<<"   <image x=\""<<r.x<<"\" y=\""<<r.y<<"\" width=\""<<r.w<<"\" height=\""<<r.h<<"\" xlink:href=\"";
        // Evaluate coverage at document pixel centers, without allocating an additional full image.
        const TileSupplier supply=[&](int tx,int ty,Tile& scratch)->const Tile& {
            scratch.fill(0);
            const int x0=tx*tile_side,y0=ty*tile_side,tw=std::min(tile_side,r.w-x0),th=std::min(tile_side,r.h-y0);
            for (int y=0;y<th;++y) for (int x=0;x<tw;++x) {
                const VectorPoint p{r.x+x0+x+0.5,r.y+y0+y+0.5};
                if (geometry.contains(p)) scratch[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)]=alpha_coverage(0xffffffffU,fill_feather_coverage(geometry,p,radius));
            }
            return scratch;
        };
        embedded_png(out,r.w,r.h,supply);out<<"\"/>\n";
    }
    out<<"  </mask>\n";
}
// Forward declaration for the custom stroke mask definition.
void profiled_svg(std::ostream& out,const Graphic& g,bool white);
// Define all gradients and masks before emitting visible object references.
void object_defs(std::ostream& out,const Graphic& g,const std::string& id,int w,int h) {
    if (!g.visible || (g.object_appearance && !g.object_appearance->style.opacity)) return;
    gradient(out,g,id);
    if (g.object_appearance && g.object_appearance->mask) {
        const auto& mask=*g.object_appearance->mask;
        if (g.object_appearance->mask_feather) feather_def(out,mask,static_cast<double>(g.object_appearance->mask_feather),id+"oc",w,h);
        else {
            out<<"  <clipPath id=\""<<id<<"oc\" clipPathUnits=\"userSpaceOnUse\"><path d=\"";
            path_data(out,mask);out<<"\" clip-rule=\""<<(mask.nonzero()?"nonzero":"evenodd")<<"\"/></clipPath>\n";
        }
    }
    if (g.fill_texture) texture_def(out,*g.fill_texture,id+"ft");
    if (g.bitmap_brush && (g.stroke>>24U)) bitmap_tip_def(out,g,id+"bt");
    if (g.stroke_texture) {
        texture_def(out,*g.stroke_texture,id+"st");
        if (!g.width_profile.empty() || g.nib_aspect!=1.0 || g.nib_angle!=0.0 || (g.geometry && g.geometry->stroke_lineage() && (!g.geometry->stroke_lineage()->runs.empty() || g.stroke_pattern!=StrokePattern::Solid))) {begin_mask(out,id+"ps",w,h);profiled_svg(out,g,true);out<<"  </mask>\n";}
    }
    if (g.filled && g.fill_feather>0.0) feather_def(out,*g.geometry,g.fill_feather,id+"f",w,h);
    if (g.geometry && g.stroke_placement!=StrokePlacement::Center) {
        begin_mask(out,id+"s",w,h);
        const bool inside=g.stroke_placement==StrokePlacement::Inside;
        if (!inside) out<<"   <rect width=\""<<w<<"\" height=\""<<h<<"\" fill=\"white\"/>\n";
        out<<"   <path d=\"";path_data(out,*g.geometry);out<<"\" fill-rule=\""<<(g.geometry->nonzero()?"nonzero":"evenodd")<<"\" fill=\""<<(inside?"white":"black")<<"\"/>\n  </mask>\n";
    }
    if (g.kind==GraphicKind::Boolean) geometry_mask(out,g,id+"m",w,h);
    else if (g.kind==GraphicKind::Group) for (std::size_t i=0;i<g.children->size();++i)
        object_defs(out,(*g.children)[i],id+"_"+std::to_string(i),w,h);
}
// Validate recursive XML metadata before beginning to write the export stream.
void validate_svg_object(const Graphic& g,std::size_t& stroke_pieces,bool drawn=true) {
    if (!valid_xml_text(g.text) || (g.typography && !valid_xml_text(g.typography->family))) throw std::invalid_argument("SVG text contains invalid XML text");
    const bool rendered=drawn && g.visible && (!g.object_appearance || g.object_appearance->style.opacity!=0U);
    if (rendered && g.object_appearance && (g.object_appearance->style.blend!=BlendMode::Normal || has_live_effects(g.object_appearance->style.effects)))
        throw std::invalid_argument("Object blend modes or live effects require raster export");
    if (rendered && g.bitmap_brush && (g.stroke>>24U)) {
        const auto count=bitmap_stamp_count(*g.geometry,g.stroke_width*g.bitmap_brush->spacing,bitmap_placement_seed(*g.bitmap_brush));
        if (count>262144U-stroke_pieces) throw std::length_error("SVG bitmap stamp budget exceeded");
        stroke_pieces+=count;
    } else if (rendered && g.geometry && (g.stroke>>24U)!=0U && (!g.width_profile.empty() || g.nib_aspect!=1.0 || g.nib_angle!=0.0 || (g.geometry && g.geometry->stroke_lineage() && (!g.geometry->stroke_lineage()->runs.empty() || g.stroke_pattern!=StrokePattern::Solid)))) {
        constexpr std::size_t limit=262144;
        const double width=g.stroke_placement==StrokePlacement::Center?static_cast<double>(g.stroke_width):2.0*g.stroke_width;
        // Bound total exported disk/quadrilateral pieces before any bytes are emitted.
        const auto count=[&stroke_pieces](VectorPoint,VectorPoint,double,double){return ++stroke_pieces>limit;};
        if (visit_dashed_stroke_pieces(*g.geometry,g.width_profile,width,stroke_dash(g.stroke_pattern,g.stroke_width),count))
            throw std::length_error("SVG custom stroke outline exceeds export budget");
    }
    // Boolean operands are used only for fill masks; hidden groups emit no stroke geometry.
    if (g.children) for (const auto& child:*g.children) validate_svg_object(child,stroke_pieces,rendered && g.kind==GraphicKind::Group);
}

// Emit one nonzero-winding stroke outline. Disks and tangent quadrilaterals form a union
// in a single filled path, so overlap never applies the stroke alpha twice.
void profiled_svg(std::ostream& out,const Graphic& g,bool white) {
    if ((g.stroke>>24U)==0U) return;
    const auto nib=NibMap::make(g.nib_aspect,g.nib_angle);
    // Convert circular nib coordinates back into canvas coordinates via SVG transform.
    out<<"  <path transform=\"matrix("<<nib.c<<' '<<nib.s<<' '<<-nib.s*nib.aspect<<' '<<nib.c*nib.aspect<<" 0 0)\" d=\"";
    // Emit a complete positive-winding disk using two SVG semicircles.
    const auto disk=[&](VectorPoint p,double r) {
        if (!(r>0.0)) return;
        out<<"M "<<p.x+r<<' '<<p.y<<" A "<<r<<' '<<r<<" 0 0 1 "<<p.x-r<<' '<<p.y<<" A "<<r<<' '<<r<<" 0 0 1 "<<p.x+r<<' '<<p.y<<" Z ";
    };
    // Emit exactly the analytic tapered envelope used by the native center test.
    const auto piece=[&](VectorPoint a,VectorPoint b,double r0,double r1) {
        a=nib.inverse(a);b=nib.inverse(b);disk(a,r0);disk(b,r1);
        if (const auto q=tapered_quad(a,b,r0,r1)) {
            out<<"M "<<(*q)[0].x<<' '<<(*q)[0].y;
            for (std::size_t i=1;i<q->size();++i) out<<" L "<<(*q)[i].x<<' '<<(*q)[i].y;
            out<<" Z ";
        }
        return false;
    };
    const double width=g.stroke_placement==StrokePlacement::Center?static_cast<double>(g.stroke_width):2.0*g.stroke_width;
    static_cast<void>(visit_dashed_stroke_pieces(*g.geometry,g.width_profile,width,stroke_dash(g.stroke_pattern,g.stroke_width),piece));
    out<<"\" fill-rule=\"nonzero\" fill=\"";
    if (white) out<<"white";else rgb(out,g.stroke);
    out<<"\" fill-opacity=\""<<(white?1.0:((g.stroke>>24U)&255U)/255.0)<<"\"/>\n";
}
// Map one editable vector primitive to a standard SVG element.
void graphic_svg(std::ostream& output, const Graphic& graphic, const std::string& gradient_id) {
    if (!graphic.visible || (graphic.object_appearance && !graphic.object_appearance->style.opacity)) return;
    if (graphic.object_appearance) {
        output<<"  <g opacity=\""<<graphic.object_appearance->style.opacity/51000.0<<'"';
        if (graphic.object_appearance->mask) output<<(graphic.object_appearance->mask_feather?" mask=\"url(#":" clip-path=\"url(#")<<gradient_id<<"oc)\"";
        output<<">\n";
    }
    switch (graphic.kind) {
        case GraphicKind::VectorPath: {
            const bool layered=graphic.filled && graphic.typography && graphic.typography->paint_layers;
            if (layered) {
                // Emit each persisted paint packet in layout order; keep the object's paint definitions.
                if (graphic.fill_feather>0.0) output<<"  <g mask=\"url(#"<<gradient_id<<"f)\">\n";
                for (const auto& layer:*graphic.typography->paint_layers) {
                    const auto outline=transform_geometry(*layer.outline,graphic.typography->placement);
                    output<<"  <path d=\"";path_data(output,*outline);output<<"\" fill-rule=\"nonzero\"";
                    if (const auto ink=text_layer_ink(graphic,layer)) {
                        output<<" stroke=\"none\" fill=\"";rgb(output,*ink);output<<"\" fill-opacity=\""<<(*ink>>24U)/255.0<<"\"";
                    } else style(output,graphic,gradient_id,false,true);
                    output<<"/>\n";
                }
                if (graphic.fill_feather>0.0) output<<"  </g>\n";
            }
            output<<"  <path d=\"";path_data(output,*graphic.geometry);output<<"\" fill-rule=\""<<(graphic.geometry->nonzero()?"nonzero":"evenodd")<<"\"";
            if (graphic.typography) {output<<" data-text=\"";escaped(output,graphic.text);output<<"\" data-font=\"";escaped(output,graphic.typography->family);output<<"\"";}
            if (!layered && graphic.fill_feather>0.0 && graphic.filled) output<<" mask=\"url(#"<<gradient_id<<"f)\"";
            if (graphic.bitmap_brush) {
                style(output,graphic,gradient_id,layered,true);output<<"/>\n";
                const bool positioned=graphic.stroke_placement!=StrokePlacement::Center;
                if (positioned) output<<"  <g mask=\"url(#"<<gradient_id<<"s)\">\n";
                bitmap_stroke_svg(output,graphic,gradient_id+"bt");
                if (positioned) output<<"  </g>\n";
            } else if (!graphic.width_profile.empty() || graphic.nib_aspect!=1.0 || graphic.nib_angle!=0.0 || (graphic.geometry->stroke_lineage() && (!graphic.geometry->stroke_lineage()->runs.empty() || graphic.stroke_pattern!=StrokePattern::Solid))) {
                style(output,graphic,gradient_id,layered,true);output<<"/>\n";
                const bool positioned=graphic.stroke_placement!=StrokePlacement::Center;
                if (positioned) output<<"  <g mask=\"url(#"<<gradient_id<<"s)\">\n";
                if (graphic.stroke_texture) {
                    const auto b=graphic.bounds;const int pad=graphic.stroke_width+1;
                    output<<"  <rect x=\""<<b.x-pad<<"\" y=\""<<b.y-pad<<"\" width=\""<<b.w+2*pad<<"\" height=\""<<b.h+2*pad<<"\" fill=\"url(#"<<gradient_id<<"st)\" fill-opacity=\""<<((graphic.stroke>>24U)&255U)/255.0<<"\" mask=\"url(#"<<gradient_id<<"ps)\"/>\n";
                } else profiled_svg(output,graphic,false);
                if (positioned) output<<"  </g>\n";
            } else if (graphic.stroke_placement==StrokePlacement::Center && !(graphic.fill_feather>0.0 && graphic.filled)) {
                style(output,graphic,gradient_id,layered);output<<" stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n";
            } else {
                style(output,graphic,gradient_id,layered,true);output<<"/>\n";
                output<<"  <path d=\"";path_data(output,*graphic.geometry);output<<'"';
                if (graphic.stroke_placement!=StrokePlacement::Center) output<<" mask=\"url(#"<<gradient_id<<"s)\"";
                style(output,graphic,gradient_id,true,false);output<<" stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n";
            }
            break;
        }
        case GraphicKind::Group:
            output<<"  <g>\n";
            for (std::size_t i=0;i<graphic.children->size();++i) graphic_svg(output,(*graphic.children)[i],gradient_id+"_"+std::to_string(i));
            output<<"  </g>\n";break;
        case GraphicKind::Boolean:
            output<<"  <rect x=\""<<graphic.bounds.x<<"\" y=\""<<graphic.bounds.y<<"\" width=\""<<graphic.bounds.w<<"\" height=\""<<graphic.bounds.h<<"\" mask=\"url(#"<<gradient_id<<"m)\"";
            style(output,graphic,gradient_id);output<<"/>\n";break;
        case GraphicKind::Line:
            output << "  <line x1=\"" << graphic.start.x << "\" y1=\"" << graphic.start.y
                   << "\" x2=\"" << graphic.end.x << "\" y2=\"" << graphic.end.y << "\"";
            style(output, graphic, gradient_id);
            output << " stroke-linecap=\"round\"/>\n";
            break;
        case GraphicKind::Rectangle:
            output << "  <rect x=\"" << graphic.bounds.x << "\" y=\"" << graphic.bounds.y
                   << "\" width=\"" << graphic.bounds.w << "\" height=\"" << graphic.bounds.h << "\"";
            style(output, graphic, gradient_id);
            output << "/>\n";
            break;
        case GraphicKind::Ellipse:
            output << "  <ellipse cx=\"" << graphic.bounds.x + graphic.bounds.w / 2.0
                   << "\" cy=\"" << graphic.bounds.y + graphic.bounds.h / 2.0
                   << "\" rx=\"" << graphic.bounds.w / 2.0
                   << "\" ry=\"" << graphic.bounds.h / 2.0 << "\"";
            style(output, graphic, gradient_id);
            output << "/>\n";
            break;
        case GraphicKind::Path:
        case GraphicKind::Bezier: {
            output << "  <path d=\"M " << graphic.path_nodes.front().x << ' ' << graphic.path_nodes.front().y;
            if (graphic.kind == GraphicKind::Bezier) {
                output << " C " << graphic.path_nodes[1].x << ' ' << graphic.path_nodes[1].y << ' '
                       << graphic.path_nodes[2].x << ' ' << graphic.path_nodes[2].y << ' '
                       << graphic.path_nodes[3].x << ' ' << graphic.path_nodes[3].y;
            } else {
                for (std::size_t i = 1; i < graphic.path_nodes.size(); ++i)
                    output << " L " << graphic.path_nodes[i].x << ' ' << graphic.path_nodes[i].y;
            }
            output << "\" fill=\"none\" stroke=\""; rgb(output, graphic.stroke);
            output << "\" stroke-opacity=\"" << ((graphic.stroke >> 24U) & 255U) / 255.0
                   << "\" stroke-width=\"" << graphic.stroke_width
                   << "\" stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n";
            break;
        }
        case GraphicKind::Text: {
            // SVG uses the target font renderer; its glyphs need not match the 5x7 in-app preview.
            const int scale = graphic.font_pixels / 7;
            const int raw_width = static_cast<int>(text_length(graphic.text)) * 6 * scale;
            const int raw_height = scale * 7;
            const auto o = graphic.orientation;
            const int xshift = (o[0] < 0 ? raw_width - 1 : 0) + (o[1] < 0 ? raw_height - 1 : 0);
            const int yshift = (o[2] < 0 ? raw_width - 1 : 0) + (o[3] < 0 ? raw_height - 1 : 0);
            output << "  <text transform=\"matrix(" << static_cast<int>(o[0]) << ' ' << static_cast<int>(o[2]) << ' '
                   << static_cast<int>(o[1]) << ' ' << static_cast<int>(o[3]) << ' '
                   << graphic.bounds.x + xshift << ' ' << graphic.bounds.y + yshift
                   << ")\" x=\"0\" y=\"" << graphic.font_pixels
                   << "\" font-family=\"monospace\" font-size=\"" << graphic.font_pixels << "\" fill=\"";
            rgb(output, graphic.stroke);
            output << "\" fill-opacity=\"" << ((graphic.stroke >> 24U) & 255U) / 255.0 << "\">";
            escaped(output, graphic.text);
            output << "</text>\n";
            break;
        }
    }
    if (graphic.object_appearance) output<<"  </g>\n";
}

} // namespace

// Export only visible editable vectors without silently dropping nonempty raster layers.
void export_vector_svg(Document& document, std::ostream& stream) {
    std::size_t stroke_pieces=0;
    for (std::size_t i = 0; i < document.layer_count(); ++i) {
        auto& layer = document.layer(i);
        if (!layer.visible() || layer.opacity_units() == 0U) continue;
        if (has_live_effects(layer.live_effects()))
            throw std::invalid_argument("Editable SVG export does not support active live effects; export a raster image instead");
        if (layer.blend_mode()!=BlendMode::Normal)
            throw std::invalid_argument("Editable SVG export does not support non-normal layer blend modes; export a raster image instead");
        if (layer.kind() == LayerKind::Raster) {
            for (const auto coord : layer.image().written_tiles()) {
                const Tile& tile = layer.image().tile(coord.x, coord.y);
                for (Pixel pixel : tile) {
                    if ((pixel >> 24U) != 0U)
                        throw std::invalid_argument("SVG export requires hiding nonempty raster layers");
                }
            }
        } else {
            for (const auto& name:layer.folder_path()) if (!valid_xml_text(name)) throw std::invalid_argument("SVG folder name contains invalid XML text");
            if (!valid_xml_text(layer.name()))
                throw std::invalid_argument("SVG layer name contains invalid XML text");
            for (const auto& graphic : layer.graphics()) {
                validate_graphic(graphic);
                validate_svg_object(graphic,stroke_pieces);
            }
        }
    }
    stream.imbue(std::locale::classic());
    stream << std::fixed << std::setprecision(6);
    const auto frame=document.canvas_bounds();
    stream << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
           << "<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" version=\"1.1\" width=\""
           << frame.w << "\" height=\"" << frame.h
           << "\" viewBox=\"" << frame.x << ' ' << frame.y << ' ' << frame.w << ' ' << frame.h << "\" overflow=\"hidden\">\n"
           << " <defs>\n";
    for (std::size_t i = 0; i < document.layer_count(); ++i) {
        const auto& layer = document.layer(i);
        if (!layer.visible() || layer.opacity_units()==0U || layer.kind() != LayerKind::Vector) continue;
        if (layer.coverage_mask()) layer_mask_def(stream,*layer.coverage_mask(),i);
        for (std::size_t j = 0; j < layer.graphics().size(); ++j)
            object_defs(stream,layer.graphics()[j],"csg"+std::to_string(i)+"_"+std::to_string(j),document.width(),document.height());
    }
    stream << " </defs>\n";
    if (document.canvas_color()>>24U) {
        stream<<" <rect x=\""<<frame.x<<"\" y=\""<<frame.y<<"\" width=\""<<frame.w<<"\" height=\""<<frame.h<<"\" fill=\"";
        rgb(stream,document.canvas_color());stream<<"\" fill-opacity=\""<<(document.canvas_color()>>24U)/255.0<<"\"/>\n";
    }
    LayerFolderPath folders;
    for (std::size_t i = 0; i < document.layer_count(); ++i) {
        const auto& layer = document.layer(i);
        if (!layer.visible() || layer.opacity_units()==0U || layer.kind() != LayerKind::Vector) continue;
        const auto& path=layer.folder_path();std::size_t same=0;
        while (same<folders.size() && same<path.size() && folders[same]==path[same]) ++same;
        while (folders.size()>same) {stream<<" </g>\n";folders.pop_back();}
        for (std::size_t j=same;j<path.size();++j) {folders.push_back(path[j]);stream<<" <g data-folder=\"";escaped(stream,path[j]);stream<<"\">\n";}
        stream << " <g id=\"layer" << i << "\" data-label=\"";
        escaped(stream, layer.name());
        stream << "\" opacity=\"" << layer.opacity_units() / 51000.0 << '"';
        if (layer.coverage_mask()) stream<<" mask=\"url(#layerMask"<<i<<")\"";
        stream<<">\n";
        for (std::size_t j = 0; j < layer.graphics().size(); ++j)
            graphic_svg(stream, layer.graphics()[j], "csg" + std::to_string(i) + "_" + std::to_string(j));
        stream << " </g>\n";
    }
    while (!folders.empty()) {stream<<" </g>\n";folders.pop_back();}
    stream << "</svg>\n";
    if (!stream) throw std::runtime_error("SVG output failed");
}

} // namespace cs
