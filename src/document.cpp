#include "document.hpp"
#include "rich_text_spans.hpp"
#include "spatial_appearance.hpp"
#include "vector_construction.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

namespace cs {
namespace {

// Produce a 5x7 bitmap for readable uppercase Latin, digits and common punctuation.
[[nodiscard]] constexpr std::array<unsigned char, 7> glyph(char c) noexcept {
    switch (c) {
        case 'A': return {14,17,17,31,17,17,17};
        case 'B': return {30,17,17,30,17,17,30};
        case 'C': return {14,17,16,16,16,17,14};
        case 'D': return {28,18,17,17,17,18,28};
        case 'E': return {31,16,16,30,16,16,31};
        case 'F': return {31,16,16,30,16,16,16};
        case 'G': return {14,17,16,23,17,17,14};
        case 'H': return {17,17,17,31,17,17,17};
        case 'I': return {31,4,4,4,4,4,31};
        case 'J': return {7,2,2,2,18,18,12};
        case 'K': return {17,18,20,24,20,18,17};
        case 'L': return {16,16,16,16,16,16,31};
        case 'M': return {17,27,21,21,17,17,17};
        case 'N': return {17,25,21,19,17,17,17};
        case 'O': return {14,17,17,17,17,17,14};
        case 'P': return {30,17,17,30,16,16,16};
        case 'Q': return {14,17,17,17,21,18,13};
        case 'R': return {30,17,17,30,20,18,17};
        case 'S': return {15,16,16,14,1,1,30};
        case 'T': return {31,4,4,4,4,4,4};
        case 'U': return {17,17,17,17,17,17,14};
        case 'V': return {17,17,17,17,17,10,4};
        case 'W': return {17,17,17,21,21,21,10};
        case 'X': return {17,17,10,4,10,17,17};
        case 'Y': return {17,17,10,4,4,4,4};
        case 'Z': return {31,1,2,4,8,16,31};
        case '0': return {14,17,19,21,25,17,14};
        case '1': return {4,12,4,4,4,4,14};
        case '2': return {14,17,1,2,4,8,31};
        case '3': return {30,1,1,14,1,1,30};
        case '4': return {2,6,10,18,31,2,2};
        case '5': return {31,16,16,30,1,1,30};
        case '6': return {14,16,16,30,17,17,14};
        case '7': return {31,1,2,4,8,8,8};
        case '8': return {14,17,17,14,17,17,14};
        case '9': return {14,17,17,15,1,1,14};
        case '.': return {0,0,0,0,0,12,12};
        case ',': return {0,0,0,0,12,12,8};
        case ':': return {0,12,12,0,12,12,0};
        case ';': return {0,12,12,0,12,12,8};
        case '!': return {4,4,4,4,4,0,4};
        case '?': return {14,17,1,2,4,0,4};
        case '-': return {0,0,0,31,0,0,0};
        case '_': return {0,0,0,0,0,0,31};
        case '+': return {0,4,4,31,4,4,0};
        case '=': return {0,0,31,0,31,0,0};
        case '/': return {1,2,2,4,8,8,16};
        case '\\': return {16,8,8,4,2,2,1};
        case '(': return {2,4,8,8,8,4,2};
        case ')': return {8,4,2,2,2,4,8};
        case '[': return {14,8,8,8,8,8,14};
        case ']': return {14,2,2,2,2,2,14};
        case '"': return {10,10,10,0,0,0,0};
        case '\'': return {4,4,4,0,0,0,0};
        case '#': return {10,10,31,10,31,10,10};
        case '@': return {14,17,23,21,23,16,14};
        case '&': return {12,18,20,8,21,18,13};
        case '%': return {17,2,4,4,8,16,17};
        case '*': return {0,21,14,31,14,21,0};
        case '<': return {2,4,8,16,8,4,2};
        case '>': return {8,4,2,1,2,4,8};
        case '|': return {4,4,4,4,4,4,4};
        case '^': return {4,10,17,0,0,0,0};
        case '~': return {0,0,9,22,0,0,0};
        case '$': return {4,15,20,14,5,30,4};
        case ' ': return {0,0,0,0,0,0,0};
        default: return {14,17,1,2,4,0,4};
    }
}

// Decode one valid UTF-8 scalar into its code point and advance the cursor.
[[nodiscard]] unsigned decode_scalar(const std::string& value, std::size_t& cursor) noexcept {
    const auto lead = static_cast<unsigned char>(value[cursor++]);
    if (lead < 0x80U) return lead;
    const int continuations = lead < 0xE0U ? 1 : lead < 0xF0U ? 2 : 3;
    unsigned code = lead & (continuations == 1 ? 0x1FU : continuations == 2 ? 0x0FU : 0x07U);
    for (int i = 0; i < continuations; ++i)
        code = (code << 6U) | (static_cast<unsigned char>(value[cursor++]) & 0x3FU);
    return code;
}

// Return an uppercase fallback glyph for Latin-1 accents and unsupported characters.
[[nodiscard]] char glyph_character(unsigned scalar) noexcept {
    if (scalar >= 'a' && scalar <= 'z') return static_cast<char>(scalar - 'a' + 'A');
    if (scalar >= 32U && scalar <= 126U) return static_cast<char>(scalar);
    switch (scalar) {
        case 0x00E4U: case 0x00C4U: case 0x00E5U: case 0x00C5U: return 'A';
        case 0x00F6U: case 0x00D6U: return 'O';
        case 0x00FCU: case 0x00DCU: return 'U';
        case 0x00DFU: return 'S';
        case 0x00E9U: case 0x00C9U: case 0x00E8U: case 0x00C8U: return 'E';
        default: return '?';
    }
}

// Blend a single stroke near a bounded line segment, using pixel-center geometry.
[[nodiscard]] bool on_line(Point a, Point b, int x, int y, int width) noexcept {
    const double vx = static_cast<double>(b.x) - a.x;
    const double vy = static_cast<double>(b.y) - a.y;
    const double px = static_cast<double>(x) - a.x;
    const double py = static_cast<double>(y) - a.y;
    const double length_sq = vx * vx + vy * vy;
    const double t = length_sq == 0.0 ? 0.0 : std::clamp((px * vx + py * vy) / length_sq, 0.0, 1.0);
    const double dx = px - vx * t, dy = py - vy * t;
    const double radius = std::max(0.5, static_cast<double>(width) * 0.5);
    return dx * dx + dy * dy <= radius * radius;
}

// Return whether point falls inside a half-open, non-overflowing rectangle.
[[nodiscard]] bool inside(Rect rectangle, int x, int y) noexcept {
    return x >= rectangle.x && y >= rectangle.y &&
           static_cast<std::int64_t>(x) < static_cast<std::int64_t>(rectangle.x) + rectangle.w &&
           static_cast<std::int64_t>(y) < static_cast<std::int64_t>(rectangle.y) + rectangle.h;
}

// Cover geometry's expanded stroke bounds for a fast conservative rejection.
[[nodiscard]] bool near_bounds(const Graphic& object, int x, int y) noexcept {
    const int half = object.stroke_width + 1;
    const Rect region = object.bounds;
    return static_cast<std::int64_t>(x) >= static_cast<std::int64_t>(region.x) - half &&
           static_cast<std::int64_t>(y) >= static_cast<std::int64_t>(region.y) - half &&
           static_cast<std::int64_t>(x) < static_cast<std::int64_t>(region.x) + region.w + half &&
           static_cast<std::int64_t>(y) < static_cast<std::int64_t>(region.y) + region.h + half;
}

// Interpolate adjacent gradient colors in premultiplied encoded RGB.
[[nodiscard]] Pixel interpolate_gradient(Pixel a,Pixel b,unsigned n,unsigned span) noexcept {
    const unsigned left=span-n,aa=(a>>24U)&255U,ab=(b>>24U)&255U;
    const std::uint64_t alpha_sum=static_cast<std::uint64_t>(aa)*left+static_cast<std::uint64_t>(ab)*n;
    const unsigned alpha=static_cast<unsigned>((alpha_sum+span/2U)/span);
    if (!alpha || !alpha_sum) return 0;
    // Divide the weighted premultiplied component by the unrounded alpha sum.
    const auto channel=[&](unsigned shift) noexcept {
        const auto v=static_cast<std::uint64_t>((a>>shift)&255U)*aa*left+static_cast<std::uint64_t>((b>>shift)&255U)*ab*n;
        return static_cast<unsigned>((v+alpha_sum/2U)/alpha_sum);
    };
    return rgba(channel(16),channel(8),channel(0),alpha);
}
// Evaluate the normalized axis and locate the bracketing immutable color stops.
[[nodiscard]] Pixel extended_gradient(const Graphic& g,int x,int y) noexcept {
    if (g.fill_texture) return alpha_coverage(texture_pixel(*g.fill_texture,{x+0.5,y+0.5}),(g.fill>>24U)/255.0);
    if (g.fill_mode==FillMode::Solid) return g.fill;
    double t=0.0;
    if (g.fill_transform) {
        const auto& m=*g.fill_transform;const double det=m.a*m.d-m.b*m.c;
        const double u=x+0.5-m.e,v=y+0.5-m.f;
        const double a=(m.d*u-m.c*v)/det,b=(-m.b*u+m.a*v)/det;
        if (g.fill_mode==FillMode::Checker || g.fill_mode==FillMode::Stripes) {
            const bool first=a-std::floor(a)<0.5,second=b-std::floor(b)<0.5;
            return (g.fill_mode==FillMode::Checker?first==second:first)?g.fill:g.fill_end;
        }
        t=std::hypot(a,b);
    } else if (g.gradient_axis) {
        const auto& a=(*g.gradient_axis)[0];const auto& b=(*g.gradient_axis)[1];
        const double dx=b.x-a.x,dy=b.y-a.y;
        t=((x+0.5-a.x)*dx+(y+0.5-a.y)*dy)/(dx*dx+dy*dy);
    } else if (g.fill_mode==FillMode::Horizontal) t=static_cast<double>(x-g.bounds.x)/std::max(1,g.bounds.w-1);
    else t=static_cast<double>(y-g.bounds.y)/std::max(1,g.bounds.h-1);
    const unsigned p=static_cast<unsigned>(std::lround(std::clamp(t,0.0,1.0)*65535.0));
    Pixel a=g.fill;unsigned begin=0;
    for (const auto& stop:g.gradient_stops) {
        if (p<=stop.position) return interpolate_gradient(a,stop.color,p-begin,stop.position-begin);
        a=stop.color;begin=stop.position;
    }
    return interpolate_gradient(a,g.fill_end,p-begin,65535U-begin);
}
// Interpolate two premultiplied sRGB samples and store straight-alpha RGBA.
[[nodiscard]] Pixel gradient_fill(const Graphic& graphic, int x, int y) noexcept {
    if (graphic.fill_mode == FillMode::Solid) return graphic.fill;
    if (!graphic.gradient_stops.empty() || graphic.gradient_axis) return extended_gradient(graphic,x,y);
    const bool horizontal = graphic.fill_mode == FillMode::Horizontal;
    const unsigned span = static_cast<unsigned>(std::max(1, (horizontal ? graphic.bounds.w : graphic.bounds.h) - 1));
    const int relative = (horizontal ? x - graphic.bounds.x : y - graphic.bounds.y);
    const unsigned position = static_cast<unsigned>(std::clamp(relative, 0, static_cast<int>(span)));
    const unsigned other = span - position;
    const Pixel start = graphic.fill, end = graphic.fill_end;
    const unsigned a0 = (start >> 24U) & 255U, a1 = (end >> 24U) & 255U;
    const unsigned alpha = (a0 * other + a1 * position + span / 2U) / span;
    if (alpha == 0U) return 0;
    const auto component = [&](unsigned shift) noexcept -> unsigned {
        const std::uint64_t c0 = (start >> shift) & 255U;
        const std::uint64_t c1 = (end >> shift) & 255U;
        const std::uint64_t premultiplied =
            (c0 * a0 * other + c1 * a1 * position + span / 2U) / span;
        return static_cast<unsigned>(std::min<std::uint64_t>(255U, (premultiplied + alpha / 2U) / alpha));
    };
    return rgba(component(16U), component(8U), component(0U), alpha);
}

// Evaluate one cubic Bezier at a bounded parametric coordinate.
[[nodiscard]] std::array<double, 2> cubic_point(const std::vector<Point>& vertices, double t) noexcept {
    const double q = 1.0 - t, q2 = q * q, t2 = t * t;
    const double weights[4] = {q2 * q, 3.0 * q2 * t, 3.0 * q * t2, t2 * t};
    double x = 0, y = 0;
    for (std::size_t i = 0; i < 4; ++i) {
        x += weights[i] * vertices[i].x;
        y += weights[i] * vertices[i].y;
    }
    return {x, y};
}

// Measure pixel distance to a floating-point control-polyline segment.
[[nodiscard]] bool near_segment(const std::array<double, 2>& a,
                                const std::array<double, 2>& b,
                                int x, int y, int stroke_width) noexcept {
    const double vx = b[0] - a[0], vy = b[1] - a[1];
    const double dx = static_cast<double>(x) - a[0], dy = static_cast<double>(y) - a[1];
    const double length = vx * vx + vy * vy;
    const double t = length == 0.0 ? 0.0 : std::clamp((dx * vx + dy * vy) / length, 0.0, 1.0);
    const double radius = std::max(0.5, static_cast<double>(stroke_width) * 0.5);
    const double ex = dx - t * vx, ey = dy - t * vy;
    return ex * ex + ey * ey <= radius * radius;
}



} // namespace

// Count validated UTF-8 code points for predictable text-cell layout.
std::size_t text_length(const std::string& text) noexcept {
    std::size_t count = 0;
    for (std::size_t i = 0; i < text.size(); ++count) {
        const unsigned lead = static_cast<unsigned char>(text[i]);
        i += lead < 0x80U ? 1U : lead < 0xE0U ? 2U : lead < 0xF0U ? 3U : 4U;
    }
    return count;
}

// Ensure objects fit the fixed input complexity and safe coordinate limits.
// Enforce the font contract shared by paragraph defaults and formatted ranges.
void validate_text_character_style(const TextCharacterStyle& t) {
    if (t.family.empty() || t.family.size()>128U || !valid_utf8(t.family) || t.family.find('\0')!=std::string::npos ||
        !std::isfinite(t.height) || t.height<1.0 || t.height>512.0 || t.weight>1000U)
        throw std::invalid_argument("Invalid character style");
}
// Reject malformed font metadata, including invalid UTF-8 and layout scales.
// Enforce the one-line path renderer's decoration contract.
void validate_path_text_attributes(const VectorTypography& t) {
    if (t.underline || t.strikeout || t.wrap_width!=0.0)
        throw std::invalid_argument("Path text requires unwrapped paragraph attributes without decorations");
    for (const auto& span:t.spans) if (span.style.underline || span.style.strikeout)
        throw std::invalid_argument("Path text ranges support font, size, weight, italic and color, not decorations");
}
void validate_typography(const VectorTypography& t) {
    if (t.family.empty() || t.family.size()>128U || !valid_utf8(t.family) || t.family.find('\0')!=std::string::npos ||
        !std::isfinite(t.height) || t.height<1.0 || t.height>512.0 || t.weight>1000U ||
        !std::isfinite(t.tracking) || t.tracking<0.0 || t.tracking>128.0 ||
        !std::isfinite(t.line_spacing) || t.line_spacing<0.5 || t.line_spacing>4.0 || t.alignment>2U ||
        !std::isfinite(t.wrap_width) || t.wrap_width<0.0 || t.wrap_width>20000.0 ||
        (t.wrap_width>0.0 && (t.wrap_width<1.0 || t.guide)))
        throw std::invalid_argument("Invalid typography settings");
    validate_affine(t.placement);
    if (t.guide && (t.right_to_left || !t.spans.empty())) validate_path_text_attributes(t);
    if (!t.spans.empty()) validate_text_spans(t.spans,max_text_bytes);
    if (t.paint_layers) {
        if (t.paint_layers->empty() || t.paint_layers->size()>text_paint_layer_limit)
            throw std::invalid_argument("Invalid layered text payload");
        std::size_t nodes=0,samples=0;bool colored=false;
        for (const auto& layer:*t.paint_layers) {
            if (!layer.outline || layer.outline->parametric_kind()!=ParametricKind::None || !layer.outline->nonzero() || !layer.outline->all_closed() || (layer.intrinsic && !layer.color) ||
                layer.outline->node_count()>vector_node_limit-nodes || layer.outline->sample_count()>vector_sample_limit-samples)
                throw std::invalid_argument("Invalid text paint layer or budget");
            nodes+=layer.outline->node_count();samples+=layer.outline->sample_count();colored=colored || layer.color.has_value();
        }
        if (!colored) throw std::invalid_argument("Redundant text paint layers");
    }
    if (t.guide) {
        if (t.guide->contours().size()!=1U || t.guide->contours().front().closed || !std::isfinite(t.guide_offset) || t.guide_offset<0.0 || t.guide_offset>400000.0 || !std::isfinite(t.baseline_offset) || std::abs(t.baseline_offset)>10000.0)
            throw std::invalid_argument("Invalid text baseline");
    } else if (t.guide_offset!=0.0 || t.baseline_offset!=0.0 || t.shaped_glyphs) throw std::invalid_argument("Text baseline offsets and shaped glyphs require a guide");
    if (t.shaped_glyphs) validate_baseline_glyphs(*t.shaped_glyphs);
}
namespace {
// Return the conservative union of child bounds, optionally including visible strokes.
[[nodiscard]] Rect children_bounds(std::span<const Graphic> children,bool padding) {
    if (children.empty()) throw std::invalid_argument("Empty vector container");
    int l=400000,t=l,r=-l,b=-l;
    for (const auto& child:children) {
        const int q=padding?child.stroke_width+1:0;
        l=std::min(l,child.bounds.x-q);t=std::min(t,child.bounds.y-q);
        r=std::max(r,child.bounds.x+child.bounds.w+q);b=std::max(b,child.bounds.y+child.bounds.h+q);
    }
    if (l < -200000 || t < -200000 || r>400000 || b>400000 || r-l>200000 || b-t>200000)
        throw std::length_error("Vector container exceeds coordinate budget");
    return {l,t,r-l,b-t};
}
// Validate tree nodes and accumulate hard per-layer limits before publication.
void validate_graphic_impl(const Graphic& g,unsigned depth,std::size_t& objects,std::size_t& nodes,std::size_t& samples,std::size_t& textures,std::size_t& stamps,int ancestor_halo=0) {
    if (depth>8U || ++objects>max_graphics_per_layer) throw std::length_error("Vector hierarchy exceeds budget");
    if (g.kind < GraphicKind::Line || g.kind > GraphicKind::Boolean || g.stroke_width < 1 ||
        g.stroke_width > 256 || g.font_pixels < 7 || g.font_pixels > 280 ||
        g.bounds.w < 0 || g.bounds.h < 0 || g.path_nodes.size() > max_path_points ||
        g.text.size() > max_text_bytes || !valid_utf8(g.text) ||
        g.fill_mode > FillMode::Stripes || g.stroke_placement>StrokePlacement::Outside || g.stroke_pattern>StrokePattern::Dot)
        throw std::invalid_argument("Invalid graphic properties");
    if ((g.stroke_pattern!=StrokePattern::Solid || g.stroke_placement!=StrokePlacement::Center) && !g.geometry)
        throw std::invalid_argument("Stroke presets require vector paths");
    if (g.stroke_placement!=StrokePlacement::Center && !g.geometry->all_closed())
        throw std::invalid_argument("Inside/outside stroke requires closed contours");
    if (!std::isfinite(g.nib_aspect) || g.nib_aspect<0.1 || g.nib_aspect>1.0 || !std::isfinite(g.nib_angle) || std::abs(g.nib_angle)>360.0 ||
        !std::isfinite(g.fill_feather) || g.fill_feather<0.0 || g.fill_feather>128.0)
        throw std::invalid_argument("Invalid nib or feather settings");
    const bool custom_stroke=!g.width_profile.empty() || g.nib_aspect!=1.0 || g.nib_angle!=0.0;
    if (custom_stroke && !g.geometry)
        throw std::invalid_argument("Custom nib and width profile require vector strokes");
    if (!g.width_profile.empty()) {
        if (g.geometry->contours().size()!=1U || g.typography) throw std::invalid_argument("Width profile requires one non-text contour");
        validate_width_profile(g.width_profile,g.geometry->contours().front().closed);
    }
    if (g.fill_feather!=0.0 && (!g.geometry || !g.geometry->all_closed())) throw std::invalid_argument("Feathering requires closed vector paths");
    if (g.fill_texture && (g.fill_mode!=FillMode::Solid || !(g.geometry || g.kind==GraphicKind::Boolean) || !fillable_graphic(g)))
        throw std::invalid_argument("Texture fill requires closed geometry and solid base color");
    if (g.stroke_texture && !g.geometry) throw std::invalid_argument("Texture stroke requires a vector path");
    if (g.bitmap_brush) {
        if (!g.geometry || g.stroke_texture || g.typography) throw std::invalid_argument("Bitmap tips require a non-text vector path without stroke texture");
        validate_bitmap_brush(*g.bitmap_brush,*g.geometry,g.stroke_width);
        if (g.bitmap_brush->device) {
            const auto n=g.bitmap_brush->device->knots.size();
            if (n>1'048'576U-samples) throw std::length_error("Layer device knot budget exceeded");
            samples+=n;
        }
        const auto n=bitmap_payload_samples(*g.bitmap_brush),count=bitmap_stamp_count(*g.geometry,g.stroke_width*g.bitmap_brush->spacing,bitmap_placement_seed(*g.bitmap_brush));
        if (n>texture_layer_limit-textures || count>bitmap_layer_stamp_limit-stamps) throw std::length_error("Layer bitmap stroke budget exceeded");
        textures+=n;stamps+=count;
    }
    // Count logical texture payloads conservatively, including shared duplicates in a serialized layer.
    for (const auto* pattern:{&g.fill_texture,&g.stroke_texture}) if (*pattern) {
        validate_texture(**pattern);const auto n=(**pattern).image->pixels().size();
        if (n>texture_layer_limit-textures) throw std::length_error("Layer texture sample budget exceeded");
        textures+=n;
    }
    const bool transformed_fill=g.fill_mode>=FillMode::Radial;
    if (transformed_fill!=g.fill_transform.has_value() || (transformed_fill && (g.gradient_axis || !(g.geometry || g.kind==GraphicKind::Boolean))))
        throw std::invalid_argument("Invalid transformed fill metadata");
    if (g.fill_transform) validate_affine(*g.fill_transform);
    if (g.fill_mode>=FillMode::Checker && !g.gradient_stops.empty()) throw std::invalid_argument("Pattern fills do not have gradient stops");
    if (g.gradient_stops.size()>64U) throw std::length_error("Too many gradient stops");
    unsigned previous=0;
    for (const auto& stop:g.gradient_stops) {
        if (stop.position<=previous || stop.position>=65535U) throw std::invalid_argument("Gradient stops must be strictly increasing and interior");
        previous=stop.position;
    }
    if (g.gradient_axis) {
        const auto a=(*g.gradient_axis)[0],b=(*g.gradient_axis)[1];
        if (!valid_vector_point(a) || !valid_vector_point(b) || segment_distance2(a,b,b)<1e-12)
            throw std::invalid_argument("Invalid gradient axis");
    }
    if (g.typography) {
        validate_typography(*g.typography);
        if (g.kind!=GraphicKind::VectorPath || !g.geometry || !g.geometry->all_closed() || !g.geometry->nonzero() || g.text.empty() || g.text.find('\0')!=std::string::npos)
            throw std::invalid_argument("Invalid editable text outline");
        if (g.typography->guide && g.typography->right_to_left) {
            validate_path_text_attributes(*g.typography);
            if (!g.typography->shaped_glyphs || g.text.find_first_of("\r\n\t")!=std::string::npos)
                throw std::invalid_argument("RTL path text requires a cached single-line shaped paragraph");
        }
        if (!g.typography->spans.empty()) {
            validate_text_spans(g.typography->spans,grapheme_boundaries(g.text).size()-1U);
            if (g.typography->guide && g.text.find_first_of("\r\n\t")!=std::string::npos)
                throw std::invalid_argument("Rich path text requires a single line");
        }
        if (g.typography->guide) {
            const auto& t=*g.typography;bool cached_color=false;
            for (const auto& span:t.spans) if (span.style.color && !t.shaped_glyphs) throw std::invalid_argument("Colored path ranges require cached shaping");
            if (t.shaped_glyphs) for (const auto& glyph:*t.shaped_glyphs) cached_color=cached_color || static_cast<bool>(glyph.paint_layers);
            if (cached_color!=static_cast<bool>(t.paint_layers)) throw std::invalid_argument("Inconsistent cached path text paint");
            if (cached_color) {
                // The placed cache must retain every packet's paint metadata and contour partition.
                std::size_t at=0;
                const auto compare=[&](const TextPaintLayer& layer) {
                    if (at>=t.paint_layers->size()) throw std::invalid_argument("Missing placed glyph paint");
                    const auto& placed=(*t.paint_layers)[at++];
                    if (placed.color!=layer.color || placed.intrinsic!=layer.intrinsic || placed.outline->contours().size()!=layer.outline->contours().size())
                        throw std::invalid_argument("Placed glyph paint mismatch");
                };
                for (const auto& glyph:*t.shaped_glyphs) if (glyph.outline) {
                    if (glyph.paint_layers) for (const auto& layer:*glyph.paint_layers) compare(layer);
                    else compare({glyph.outline,{}});
                }
                if (at!=t.paint_layers->size()) throw std::invalid_argument("Excess placed glyph paint");
            }
        }
        if (g.typography->paint_layers) {
            // Every paint contour must match the corresponding stored aggregate contour.
            // Allow rounding from repeated affine composition, not independent geometry.
            std::size_t index=0;
            const auto& combined=g.geometry->contours();
            for (const auto& layer:*g.typography->paint_layers) {
                nodes+=layer.outline->node_count();samples+=layer.outline->sample_count();
                for (const auto& contour:layer.outline->contours()) {
                    if (index>=combined.size()) throw std::invalid_argument("Text paint contour count mismatch");
                    const auto& cached=combined[index++];
                    if (contour.cubic!=cached.cubic || contour.nodes.size()!=cached.nodes.size())
                        throw std::invalid_argument("Text paint contour topology mismatch");
                    for (std::size_t i=0;i<contour.nodes.size();++i) {
                        const auto q=affine_point(g.typography->placement,contour.nodes[i]);const auto p=cached.nodes[i];
                        if (std::abs(p.x-q.x)>1e-8 || std::abs(p.y-q.y)>1e-8)
                            throw std::invalid_argument("Text paint geometry differs from cached outline");
                    }
                }
            }
            if (index!=combined.size()) throw std::invalid_argument("Missing text paint contours");
        }
    }
    if (g.boolean_op>PathBoolean::Xor) throw std::invalid_argument("Invalid Boolean operation");
    if ((g.kind==GraphicKind::VectorPath)!=static_cast<bool>(g.geometry) ||
        ((g.kind==GraphicKind::Group || g.kind==GraphicKind::Boolean)!=static_cast<bool>(g.children)))
        throw std::invalid_argument("Invalid extended graphic payload");
    if (g.object_appearance) {
        const auto& a=*g.object_appearance;
        validate_layer_style(a.style);
        // Bound the complete dependency path, including disabled stages.
        for (const auto& effect:a.style.effects) if (effect.spatial) ancestor_halo+=spatial_support(*effect.spatial);
        if (ancestor_halo>spatial_halo_limit) throw std::length_error("Combined object spatial support exceeds 128 pixels");
        if (g.live_text || a.mask_feather>128U ||
            (!a.mask && (!a.linked || a.mask_feather || a.style==LayerStyle{})))
            throw std::invalid_argument("Unsupported object appearance record");
        if (a.mask) {
            if (a.mask->parametric_kind()!=ParametricKind::None || !a.mask->all_closed() || has_hidden_stroke(*a.mask)) throw std::invalid_argument("Object mask requires ordinary closed contours");
            nodes+=a.mask->node_count();samples+=a.mask->sample_count();
        }
    }
    if (g.geometry) {
        if (g.typography && g.geometry->parametric_kind()!=ParametricKind::None)
            throw std::invalid_argument("Text outlines cannot have a shape generator identity");
        const auto b=g.geometry->bounds();
        if (g.bounds.x!=b.x || g.bounds.y!=b.y || g.bounds.w!=b.w || g.bounds.h!=b.h || !g.path_nodes.empty())
            throw std::invalid_argument("Path bounds or payload mismatch");
        if (g.filled && !g.geometry->all_closed()) throw std::invalid_argument("Filled paths require closed contours");
        nodes+=g.geometry->node_count();samples+=g.geometry->sample_count();
        if (const auto& phase=g.geometry->stroke_lineage()) {
            if (g.typography || (!g.geometry->all_closed() && (g.filled || g.stroke_placement!=StrokePlacement::Center)))
                throw std::invalid_argument("Knife lineage requires compatible ordinary geometry");
            const auto cost=phase->sample_cost();
            if (cost>1'048'576U || samples>1'048'576U-cost) throw std::length_error("Layer Knife source stroke budget exceeded");
            samples+=cost;
        }
    }
    if (g.typography && g.typography->guide) {
        nodes+=g.typography->guide->node_count();samples+=g.typography->guide->sample_count();
        if (g.typography->shaped_glyphs) for (const auto& glyph:*g.typography->shaped_glyphs) if (glyph.outline) {
            nodes+=glyph.outline->node_count();samples+=glyph.outline->sample_count();
            if (glyph.paint_layers) for (const auto& layer:*glyph.paint_layers) {
                nodes+=layer.outline->node_count();samples+=layer.outline->sample_count();
            }
        }
    }
    nodes+=g.path_nodes.size();
    if (nodes>1'048'576U || samples>1'048'576U) throw std::length_error("Layer vector point budget exceeded");
    if (g.children) {
        if (g.children->empty() || g.children->size()>max_graphics_per_layer || !g.path_nodes.empty() || !g.text.empty())
            throw std::invalid_argument("Invalid vector container");
        if (g.kind==GraphicKind::Boolean && (g.children->size()!=2U || (g.stroke>>24U)!=0U || !g.filled))
            throw std::invalid_argument("Boolean object requires two operands and a fill-only style");
        for (const auto& child:*g.children) {
            validate_graphic_impl(child,depth+1U,objects,nodes,samples,textures,stamps,ancestor_halo);
            if (g.kind==GraphicKind::Boolean && !(child.kind==GraphicKind::Boolean || (child.geometry && child.geometry->all_closed())))
                throw std::invalid_argument("Boolean operands must be closed paths");
        }
        const auto b=children_bounds(*g.children,g.kind==GraphicKind::Group);
        if (g.bounds.x!=b.x || g.bounds.y!=b.y || g.bounds.w!=b.w || g.bounds.h!=b.h)
            throw std::invalid_argument("Vector container bounds mismatch");
    }
    if (g.live_text) {
        const auto& layout=*g.live_text;validate_affine(layout.placement);
        if (g.kind!=GraphicKind::Group || !g.children || g.children->size()<2U || g.children->size()>65U || !std::isfinite(layout.offset) || layout.offset<0 || layout.offset>400000.0 || !std::isfinite(layout.normal) || std::abs(layout.normal)>10000.0 || layout.alignment>2U)
            throw std::invalid_argument("Invalid linked text group");
        const auto& guide=g.children->front();
        if (!guide.geometry || guide.typography || guide.geometry->contours().size()!=1U || guide.geometry->contours().front().closed) throw std::invalid_argument("Linked text requires one open guide");
        const auto& shape=guide.geometry->contours().front();
        for (std::size_t i=1;i<g.children->size();++i) {
            const auto& run=(*g.children)[i];
            if (!run.typography || !run.typography->shaped_glyphs || !run.typography->guide || run.typography->alignment!=0U || run.typography->baseline_offset!=layout.normal ||
                (g.children->size()>2U && run.typography->right_to_left)) throw std::invalid_argument("Invalid linked text run");
            const auto m=run.typography->placement,n=layout.placement;
            if (m.a!=n.a || m.b!=n.b || m.c!=n.c || m.d!=n.d || m.e!=n.e || m.f!=n.f) throw std::invalid_argument("Linked run has an independent placement");
            const auto& local=run.typography->guide->contours().front();
            if (local.cubic!=shape.cubic || local.nodes.size()!=shape.nodes.size()) throw std::invalid_argument("Linked guide topology mismatch");
            for (std::size_t k=0;k<local.nodes.size();++k) {
                const auto p=affine_point(n,local.nodes[k]);
                if (std::hypot(p.x-shape.nodes[k].x,p.y-shape.nodes[k].y)>1e-5) throw std::invalid_argument("Linked guide geometry mismatch");
            }
        }
    }
    const auto& o = g.orientation;
    for (const auto component : o) {
        if (component < -1 || component > 1) throw std::invalid_argument("Invalid text orientation");
    }
    if (static_cast<int>(o[0]) * o[3] - static_cast<int>(o[1]) * o[2] != 1 &&
        static_cast<int>(o[0]) * o[3] - static_cast<int>(o[1]) * o[2] != -1)
        throw std::invalid_argument("Noninvertible text orientation");
    if (o[0] * o[0] + o[1] * o[1] != 1 || o[2] * o[2] + o[3] * o[3] != 1 ||
        o[0] * o[2] + o[1] * o[3] != 0)
        throw std::invalid_argument("Invalid orthogonal text orientation");
    if (g.kind == GraphicKind::Text) {
        const int scale = g.font_pixels / 7;
        const auto columns = text_length(g.text);
        if (columns * static_cast<std::size_t>(6 * scale) > 200000U)
            throw std::invalid_argument("Rendered text exceeds coordinate budget");
        const int raw_width = static_cast<int>(columns * static_cast<std::size_t>(6 * scale));
        const int raw_height = 7 * scale;
        const int expected_width = o[0] != 0 ? raw_width : raw_height;
        const int expected_height = o[2] != 0 ? raw_width : raw_height;
        if (g.bounds.w != expected_width || g.bounds.h != expected_height)
            throw std::invalid_argument("Text bounds do not match font and orientation");
    }
    const auto valid_coord = [](int value) noexcept { return value >= -200000 && value <= 200000; };
    if (!valid_coord(g.bounds.x) || !valid_coord(g.bounds.y) ||
        !valid_coord(g.bounds.w) || !valid_coord(g.bounds.h) ||
        !valid_coord(g.start.x) || !valid_coord(g.start.y) ||
        !valid_coord(g.end.x) || !valid_coord(g.end.y))
        throw std::invalid_argument("Graphic coordinate outside supported range");
    if (g.kind == GraphicKind::Path && g.path_nodes.empty()) throw std::invalid_argument("Empty vector path");
    if (g.kind == GraphicKind::Bezier && g.path_nodes.size() != 4U)
        throw std::invalid_argument("Cubic Bezier requires four control points");
    const auto in_bounds = [&](Point p) noexcept {
        return p.x >= g.bounds.x && p.y >= g.bounds.y &&
               static_cast<std::int64_t>(p.x) < static_cast<std::int64_t>(g.bounds.x) + g.bounds.w &&
               static_cast<std::int64_t>(p.y) < static_cast<std::int64_t>(g.bounds.y) + g.bounds.h;
    };
    if (g.kind == GraphicKind::Line && (!in_bounds(g.start) || !in_bounds(g.end)))
        throw std::invalid_argument("Line endpoints outside declared bounds");
    for (const Point p : g.path_nodes) {
        if (!valid_coord(p.x) || !valid_coord(p.y) || !in_bounds(p))
            throw std::invalid_argument("Vector point outside declared bounds");
    }
}

} // namespace

// Assign generator identity only after validating the exact canonical control contract.
VectorGeometryPtr make_parametric_geometry(std::vector<VectorContour> contours,bool nonzero,ParametricKind kind) {
    if (kind==ParametricKind::None) return make_vector_geometry(std::move(contours),nonzero);
    auto geometry=std::make_shared<VectorGeometry>(std::move(contours),nonzero);
    switch (kind) {
        case ParametricKind::Rectangle:static_cast<void>(rounded_frame(*geometry));break;
        case ParametricKind::Ellipse:static_cast<void>(ellipse_frame(*geometry));break;
        case ParametricKind::Polygon:static_cast<void>(polygon_frame(*geometry));break;
        case ParametricKind::Star:static_cast<void>(star_frame(*geometry));break;
        case ParametricKind::Ring:static_cast<void>(ring_frame(*geometry));break;
        case ParametricKind::Arrow:static_cast<void>(arrow_frame(*geometry));break;
        case ParametricKind::Trapezoid:static_cast<void>(trapezoid_frame(*geometry));break;
        case ParametricKind::Cross:static_cast<void>(cross_frame(*geometry));break;
        case ParametricKind::Chamfer:static_cast<void>(chamfer_frame(*geometry));break;
        default:throw std::invalid_argument("Unknown parametric generator kind");
    }
    geometry->parametric_kind_=kind;
    return geometry;
}
// Validate a single tree with the same limits used for a complete layer.
void validate_graphic(const Graphic& g) {std::size_t objects=0,nodes=0,samples=0,textures=0,stamps=0;validate_graphic_impl(g,0,objects,nodes,samples,textures,stamps);}
// Validate a layer's aggregate object, node and tessellation counts.
void validate_graphics(std::span<const Graphic> graphics) {
    std::size_t objects=0,nodes=0,samples=0,textures=0,stamps=0;
    for (const auto& g:graphics) validate_graphic_impl(g,0,objects,nodes,samples,textures,stamps);
}
// Select the extended serializer only when new properties actually occur.
bool extended_graphic(const Graphic& g) noexcept {return g.kind>GraphicKind::Bezier || !g.gradient_stops.empty() || g.gradient_axis.has_value() || g.typography.has_value() || advanced_graphic(g);}
// Check the tree recursively; older formats are retained for ordinary objects.
bool advanced_graphic(const Graphic& g) noexcept {
    if (!g.width_profile.empty() || g.nib_aspect!=1.0 || g.nib_angle!=0.0 || g.fill_feather!=0.0 || g.fill_texture || g.stroke_texture || g.bitmap_brush || g.live_text || (g.typography && g.typography->shaped_glyphs)) return true;
    if (!g.visible || g.locked || g.stroke_placement!=StrokePlacement::Center || g.stroke_pattern!=StrokePattern::Solid || g.fill_transform || (g.typography && g.typography->guide)) return true;
    if (g.children) for (const auto& child:*g.children) if (advanced_graphic(child)) return true;
    return false;
}
// Inspect the whole object tree for the new texture/profile payload.
bool detailed_appearance_graphic(const Graphic& g) noexcept {
    if (!g.width_profile.empty() || g.nib_aspect!=1.0 || g.nib_angle!=0.0 || g.fill_feather!=0.0 || g.fill_texture || g.stroke_texture || g.bitmap_brush || g.live_text || (g.typography && g.typography->shaped_glyphs)) return true;
    if (g.children) for (const auto& child:*g.children) if (detailed_appearance_graphic(child)) return true;
    return false;
}
// Treat protected descendants as protected when manipulating their containing object.
bool contains_locked_object(const Graphic& g) noexcept {
    if (g.locked) return true;
    if (g.children) for (const auto& child:*g.children) if (contains_locked_object(child)) return true;
    return false;
}
// True for geometries with an independently editable closed fill.
bool fillable_graphic(const Graphic& g) noexcept {
    return g.kind==GraphicKind::Rectangle || g.kind==GraphicKind::Ellipse || g.kind==GraphicKind::Boolean || (g.geometry && g.geometry->all_closed());
}
// Construct a canonical path; ownership of sampled controls remains immutable.
Graphic path_graphic(VectorGeometryPtr geometry,Pixel stroke,Pixel fill,int width,bool filled) {
    if (!geometry) throw std::invalid_argument("Missing path geometry");
    Graphic g;g.kind=GraphicKind::VectorPath;g.geometry=std::move(geometry);g.bounds=g.geometry->bounds();
    g.stroke=stroke;g.fill=fill;g.stroke_width=width;g.filled=filled;validate_graphic(g);return g;
}
// Store a font-independent outline and its separately editable text metadata.
Graphic outlined_text(VectorGeometryPtr local,std::string text,VectorTypography style,Pixel color) {
    validate_typography(style);
    if (!local || !local->nonzero() || !local->all_closed() || text.empty() || text.size()>max_text_bytes || !valid_utf8(text))
        throw std::invalid_argument("Invalid outlined text input");
    Graphic g=path_graphic(transform_geometry(*local,style.placement,false),0,color,1,true);
    g.typography=std::move(style);g.text=std::move(text);validate_graphic(g);return g;
}
// Convert supported old objects without silently converting text or open containers.
Graphic as_vector_path(Graphic g,bool retain_generator) {
    validate_graphic(g);
    if (g.kind==GraphicKind::VectorPath) {
        if (g.typography && g.typography->paint_layers) throw std::invalid_argument("Layered color text cannot be flattened to one path without losing paint");
        g.typography.reset();g.text.clear();return g;
    }
    if (g.kind==GraphicKind::Rectangle) g.geometry=rounded_geometry(g.bounds,0,retain_generator);
    else if (g.kind==GraphicKind::Ellipse) g.geometry=ellipse_geometry(g.bounds,retain_generator);
    else if (g.kind==GraphicKind::Line || g.kind==GraphicKind::Path || g.kind==GraphicKind::Bezier) {
        VectorContour c;c.cubic=g.kind==GraphicKind::Bezier;
        if (g.kind==GraphicKind::Line) c.nodes={{g.start.x+0.5,g.start.y+0.5},{g.end.x+0.5,g.end.y+0.5}};
        else for (const auto p:g.path_nodes) c.nodes.push_back({p.x+0.5,p.y+0.5});
        if (c.nodes.size()==1U) c.nodes.push_back(c.nodes.front());
        g.geometry=make_vector_geometry({std::move(c)});g.filled=false;
    } else throw std::invalid_argument("Convert a geometric primitive, not text or a container");
    g.kind=GraphicKind::VectorPath;g.path_nodes.clear();g.bounds=g.geometry->bounds();validate_graphic(g);return g;
}
// Preserve child order and pass-through alpha composition in a nested object group.
Graphic group_graphic(std::vector<Graphic> children) {
    validate_graphics(children);if (children.empty()) throw std::invalid_argument("Group needs at least one object");
    Graphic g;g.kind=GraphicKind::Group;g.bounds=children_bounds(children,true);g.stroke=0;
    g.children=std::make_shared<const std::vector<Graphic>>(std::move(children));validate_graphic(g);return g;
}
// Store a nondestructive Boolean expression over two closed geometries.
Graphic boolean_graphic(Graphic first,Graphic second,PathBoolean op,Pixel fill) {
    if (first.typography || second.typography) throw std::invalid_argument("Convert text to paths before Boolean operations");
    if (first.kind!=GraphicKind::Boolean) first=as_vector_path(std::move(first),true);
    if (second.kind!=GraphicKind::Boolean) second=as_vector_path(std::move(second),true);
    if (!fillable_graphic(first) || !fillable_graphic(second)) throw std::invalid_argument("Boolean operations require closed paths");
    std::vector<Graphic> children;children.push_back(std::move(first));children.push_back(std::move(second));
    Graphic g;g.kind=GraphicKind::Boolean;g.boolean_op=op;g.bounds=children_bounds(children,false);g.stroke=0;g.fill=fill;g.filled=true;
    g.children=std::make_shared<const std::vector<Graphic>>(std::move(children));validate_graphic(g);return g;
}
namespace {
// Evaluate only geometry, not operand color or opacity, for a Boolean fill.
[[nodiscard]] bool geometry_contains(const Graphic& g,VectorPoint p) noexcept {
    if (p.x<g.bounds.x || p.y<g.bounds.y || p.x>=static_cast<double>(g.bounds.x)+g.bounds.w || p.y>=static_cast<double>(g.bounds.y)+g.bounds.h) return false;
    if (g.geometry) return g.geometry->contains(p);
    if (g.kind!=GraphicKind::Boolean || !g.children || g.children->size()!=2U) return false;
    const auto& a=g.children->front();const auto& b=g.children->back();const bool left=geometry_contains(a,p);
    switch (g.boolean_op) {
        case PathBoolean::Union:return left || geometry_contains(b,p);
        case PathBoolean::Intersection:return left && geometry_contains(b,p);
        case PathBoolean::Difference:return left && !geometry_contains(b,p);
        case PathBoolean::Xor:return left!=geometry_contains(b,p);
    }
    return false;
}
// Transform the gradient as a covector, preserving its scalar coordinate under shear.
void map_gradient(Graphic& g,VectorAffine m) {
    if (g.fill_texture) g.fill_texture->transform=compose_affine(m,g.fill_texture->transform);
    if (g.stroke_texture) g.stroke_texture->transform=compose_affine(m,g.stroke_texture->transform);
    if (g.fill_mode==FillMode::Solid) return;
    if (g.fill_transform) {g.fill_transform=compose_affine(m,*g.fill_transform);return;}
    std::array<VectorPoint,2> axis;
    if (g.gradient_axis) axis=*g.gradient_axis;
    else {
        const VectorPoint a{g.bounds.x+0.5,g.bounds.y+0.5};
        axis={a,VectorPoint{a.x+(g.fill_mode==FillMode::Horizontal?std::max(1,g.bounds.w-1):0),a.y+(g.fill_mode==FillMode::Vertical?std::max(1,g.bounds.h-1):0)}};
    }
    const double dx=axis[1].x-axis[0].x,dy=axis[1].y-axis[0].y,n=dx*dx+dy*dy,det=m.a*m.d-m.b*m.c;
    const double u=(m.d*dx-m.b*dy)/(n*det),v=(-m.c*dx+m.a*dy)/(n*det),q=u*u+v*v;
    const auto start=affine_point(m,axis[0]);
    const VectorPoint end{start.x+u/q,start.y+v/q};
    if (!valid_vector_point(end)) throw std::invalid_argument("Gradient transform exceeds coordinate budget");
    g.gradient_axis=std::array<VectorPoint,2>{start,end};
}
} // namespace
// Stage and validate a replacement without mutating shared presentation snapshots.
Graphic set_object_appearance(Graphic g,ObjectAppearance a) {
    if (a.mask_feather>128U || (!a.mask && a.mask_feather)) throw std::invalid_argument("Invalid object mask feather");
    if (!a.mask) a.linked=true;
    else a.mask=ordinary_geometry(std::move(a.mask));
    if (!a.mask && a.style==LayerStyle{}) g.object_appearance.reset();
    else g.object_appearance=std::make_shared<const ObjectAppearance>(std::move(a));
    validate_graphic(g);return g;
}
// Preserve independent canvas masks on object-only edits; map them on canvas edits.
void map_object_mask(Graphic& g,VectorAffine m,bool force) {
    if (!g.object_appearance || !g.object_appearance->mask || (!force && !g.object_appearance->linked)) return;
    ObjectAppearance a=*g.object_appearance;a.mask=transform_geometry(*a.mask,m,false);
    g.object_appearance=std::make_shared<const ObjectAppearance>(std::move(a));
}
// Apply a finite affine map to the canonical controls of each descendant.
Graphic affine_graphic(Graphic g,VectorAffine m,bool scale_stroke,bool transform_unlinked_mask) {
    validate_graphic(g);validate_affine(m);
    if (g.kind==GraphicKind::Text) throw std::invalid_argument("Arbitrary affine transforms of legacy bitmap-font text are unsupported");
    map_gradient(g,m);map_object_mask(g,m,transform_unlinked_mask);
    if (g.live_text) g.live_text->placement=compose_affine(m,g.live_text->placement);
    if (g.children) {
        std::vector<Graphic> children=*g.children;
        for (auto& child:children) child=affine_graphic(std::move(child),m,scale_stroke,transform_unlinked_mask);
        g.bounds=children_bounds(children,g.kind==GraphicKind::Group);
        g.children=std::make_shared<const std::vector<Graphic>>(std::move(children));
    } else {
        if (g.kind!=GraphicKind::VectorPath) g=as_vector_path(std::move(g),true);
        const auto old_geometry=g.geometry;
        g.geometry=translate_stroke_lineage(transform_geometry(*old_geometry,m),*old_geometry,m);g.bounds=g.geometry->bounds();
        if (g.typography) g.typography->placement=compose_affine(m,g.typography->placement);
    }
    if (scale_stroke && g.kind!=GraphicKind::Group && g.kind!=GraphicKind::Boolean) {
        // Area-equivalent uniform stroke scale; nonuniform strokes remain circular.
        const double factor=std::sqrt(std::abs(m.a*m.d-m.b*m.c));
        g.stroke_width=static_cast<int>(std::lround(std::clamp(g.stroke_width*factor,1.0,256.0)));
        g.fill_feather=std::min(128.0,g.fill_feather*factor);
    }
    validate_graphic(g);return g;
}
// Translate geometry and old-style fields without changing the old primitive's raster semantics.
Graphic translate_graphic(Graphic g,Point delta,bool transform_unlinked_mask) {
    validate_graphic(g);
    if (g.geometry || g.children) {
        if (g.children) {
            const VectorAffine translation{1,0,0,1,static_cast<double>(delta.x),static_cast<double>(delta.y)};
            map_gradient(g,translation);map_object_mask(g,translation,transform_unlinked_mask);
            if (g.live_text) g.live_text->placement=compose_affine(translation,g.live_text->placement);
            std::vector<Graphic> children=*g.children;for (auto& child:children) child=translate_graphic(std::move(child),delta,transform_unlinked_mask);
            g.bounds=children_bounds(children,g.kind==GraphicKind::Group);g.children=std::make_shared<const std::vector<Graphic>>(std::move(children));
        } else return affine_graphic(std::move(g),{1,0,0,1,static_cast<double>(delta.x),static_cast<double>(delta.y)},false,transform_unlinked_mask);
    } else {
        // Guard additions before narrowing to the model's coordinate type.
        const auto add=[](int a,int b) {const auto v=static_cast<std::int64_t>(a)+b;if(v< -200000 || v>200000)throw std::invalid_argument("Vector translation exceeds coordinate budget");return static_cast<int>(v);};
        g.bounds.x=add(g.bounds.x,delta.x);g.bounds.y=add(g.bounds.y,delta.y);
        g.start={add(g.start.x,delta.x),add(g.start.y,delta.y)};g.end={add(g.end.x,delta.x),add(g.end.y,delta.y)};
        for (auto& p:g.path_nodes) p={add(p.x,delta.x),add(p.y,delta.y)};
        if (g.gradient_axis) for (auto& p:*g.gradient_axis) p=affine_point({1,0,0,1,static_cast<double>(delta.x),static_cast<double>(delta.y)},p);
        map_object_mask(g,{1,0,0,1,static_cast<double>(delta.x),static_cast<double>(delta.y)},transform_unlinked_mask);
    }
    validate_graphic(g);return g;
}

// Forward declaration of the allocation-free, point-only compositor.
static Pixel composite_graphic_point(const Graphic& g,int x,int y,Pixel destination) noexcept;

// Sample a path at a subpixel location; gradient colors retain the established pixel-center convention.
static Pixel path_pixel_sample(const Graphic& g,int x,int y,VectorPoint p) noexcept {
    const bool positioned=g.stroke_placement!=StrokePlacement::Center;
    const bool inside_path=(g.filled || positioned) && g.geometry->contains(p);
    Pixel fill=0;
    if (g.filled && g.typography && g.typography->paint_layers) {
        const auto& m=g.typography->placement;const double det=m.a*m.d-m.b*m.c,u=p.x-m.e,v=p.y-m.f;
        const VectorPoint local{(m.d*u-m.c*v)/det,(-m.b*u+m.a*v)/det};
        const auto common=extended_gradient(g,x,y);
        for (const auto& layer:*g.typography->paint_layers) if (layer.outline->contains(local))
            fill=source_over(text_layer_ink(g,layer).value_or(common),fill);
    } else if (g.filled && inside_path) fill=extended_gradient(g,x,y);
    if (fill && g.fill_feather>0.0) fill=alpha_coverage(fill,fill_feather_coverage(*g.geometry,p,g.fill_feather));
    Pixel stroke=0;
    if ((g.stroke>>24U)!=0U && (!positioned || inside_path==(g.stroke_placement==StrokePlacement::Inside))) {
        const double width=positioned?2.0*g.stroke_width:static_cast<double>(g.stroke_width);
        if (g.bitmap_brush) stroke=bitmap_stroke_pixel(*g.geometry,*g.bitmap_brush,g.width_profile,static_cast<double>(g.stroke_width),width,
            NibMap::make(g.nib_aspect,g.nib_angle),stroke_dash(g.stroke_pattern,g.stroke_width),p,g.stroke);
        else {
            const bool custom=!g.width_profile.empty() || g.nib_aspect!=1.0 || g.nib_angle!=0.0 ||
                (g.geometry->stroke_lineage() && (!g.geometry->stroke_lineage()->runs.empty() || g.stroke_pattern!=StrokePattern::Solid));
            const bool hit=custom?profiled_stroke_hit(*g.geometry,p,g.width_profile,width,NibMap::make(g.nib_aspect,g.nib_angle),stroke_dash(g.stroke_pattern,g.stroke_width)):
                g.stroke_pattern==StrokePattern::Solid?g.geometry->stroke_contains(p,width):
                g.geometry->patterned_stroke_contains(p,width,(g.stroke_pattern==StrokePattern::Dash?3.0:0.5)*g.stroke_width,2.0*g.stroke_width);
            if (hit) stroke=g.stroke_texture?alpha_coverage(texture_pixel(*g.stroke_texture,p),(g.stroke>>24U)/255.0):g.stroke;
        }
    }
    return source_over(stroke,fill);
}
// Resolve a fixed 2x2 coverage grid through premultiplied encoded RGB.
static Pixel antialiased_text_pixel(const Graphic& g,int x,int y) noexcept {
    unsigned alpha=0,red=0,green=0,blue=0;
    for (const double dy:{0.25,0.75}) for (const double dx:{0.25,0.75}) {
        const auto color=path_pixel_sample(g,x,y,{x+dx,y+dy});const unsigned a=color>>24U;
        alpha+=a;red+=a*((color>>16U)&255U);green+=a*((color>>8U)&255U);blue+=a*(color&255U);
    }
    const unsigned coverage=(alpha+2U)/4U;
    if (!coverage) return 0;
    return rgba((red+alpha/2U)/alpha,(green+alpha/2U)/alpha,(blue+alpha/2U)/alpha,coverage);
}

// Rasterize supported editable primitives deterministically at a pixel center.
static Pixel raw_graphic_pixel(const Graphic& g, int x, int y) noexcept {
    if (!g.visible || !near_bounds(g, x, y)) return 0;
    if (g.kind==GraphicKind::Group) {
        Pixel result=0;
        for (const auto& child:*g.children) result=composite_graphic_point(child,x,y,result);
        return result;
    }
    if (g.kind==GraphicKind::Boolean) return geometry_contains(g,{x+0.5,y+0.5})?extended_gradient(g,x,y):0;
    if (g.kind==GraphicKind::VectorPath) {
        if (g.typography && g.typography->antialias) return antialiased_text_pixel(g,x,y);
        return path_pixel_sample(g,x,y,{x+0.5,y+0.5});
    }
    if (g.kind == GraphicKind::Line) {
        return on_line(g.start, g.end, x, y, g.stroke_width) ? g.stroke : 0;
    }
    if (g.kind == GraphicKind::Path) {
        if (g.path_nodes.empty()) return 0;
        if (g.path_nodes.size() == 1 && on_line(g.path_nodes.front(), g.path_nodes.front(), x, y, g.stroke_width)) return g.stroke;
        for (std::size_t i = 1; i < g.path_nodes.size(); ++i)
            if (on_line(g.path_nodes[i - 1], g.path_nodes[i], x, y, g.stroke_width)) return g.stroke;
        return 0;
    }
    if (g.kind == GraphicKind::Bezier) {
        if (g.path_nodes.size() != 4U) return 0;
        // The bounded chord approximation avoids unbounded recursion or allocation.
        constexpr int segments = 64;
        auto previous = cubic_point(g.path_nodes, 0.0);
        for (int i = 1; i <= segments; ++i) {
            const auto next = cubic_point(g.path_nodes, static_cast<double>(i) / segments);
            if (near_segment(previous, next, x, y, g.stroke_width)) return g.stroke;
            previous = next;
        }
        return 0;
    }
    if (g.kind == GraphicKind::Rectangle) {
        if (!inside(g.bounds, x, y)) return 0;
        const bool edge = x < g.bounds.x + g.stroke_width || y < g.bounds.y + g.stroke_width ||
                          static_cast<std::int64_t>(x) >= static_cast<std::int64_t>(g.bounds.x) + g.bounds.w - g.stroke_width ||
                          static_cast<std::int64_t>(y) >= static_cast<std::int64_t>(g.bounds.y) + g.bounds.h - g.stroke_width;
        return edge ? g.stroke : g.filled ? gradient_fill(g, x, y) : 0;
    }
    if (g.kind == GraphicKind::Ellipse) {
        if (!inside(g.bounds, x, y) || g.bounds.w == 0 || g.bounds.h == 0) return 0;
        const double rx = g.bounds.w * 0.5, ry = g.bounds.h * 0.5;
        const double dx = (x + 0.5 - g.bounds.x - rx) / rx;
        const double dy = (y + 0.5 - g.bounds.y - ry) / ry;
        if (dx * dx + dy * dy > 1.0) return 0;
        const double inner_x = rx - g.stroke_width, inner_y = ry - g.stroke_width;
        if (inner_x <= 0.0 || inner_y <= 0.0) return g.stroke;
        const double qx = (x + 0.5 - g.bounds.x - rx) / inner_x;
        const double qy = (y + 0.5 - g.bounds.y - ry) / inner_y;
        return qx * qx + qy * qy >= 1.0 ? g.stroke : g.filled ? gradient_fill(g, x, y) : 0;
    }
    if (g.kind == GraphicKind::Text) {
        if (g.text.empty()) return 0;
        const int scale = std::max(1, g.font_pixels / 7);
        const int u = x - g.bounds.x, v = y - g.bounds.y;
        if (u < 0 || v < 0 || u >= g.bounds.w || v >= g.bounds.h) return 0;
        const int raw_width = static_cast<int>(text_length(g.text)) * 6 * scale;
        const int raw_height = scale * 7;
        const auto o = g.orientation;
        const int shift_x = (o[0] < 0 ? raw_width - 1 : 0) + (o[1] < 0 ? raw_height - 1 : 0);
        const int shift_y = (o[2] < 0 ? raw_width - 1 : 0) + (o[3] < 0 ? raw_height - 1 : 0);
        const int dx = o[0] * (u - shift_x) + o[2] * (v - shift_y);
        const int dy = o[1] * (u - shift_x) + o[3] * (v - shift_y);
        if (dx < 0 || dx >= raw_width || dy < 0 || dy >= raw_height) return 0;
        const std::size_t index = static_cast<std::size_t>(dx / (6 * scale));
        const int glyph_x = (dx / scale) % 6;
        if (glyph_x == 5) return 0;
        std::size_t cursor = 0;
        for (std::size_t i = 0; cursor < g.text.size(); ++i) {
            const unsigned code = decode_scalar(g.text, cursor);
            if (i == index) {
                const auto lines = glyph(glyph_character(code));
                return (lines[static_cast<std::size_t>(dy / scale)] & (1U << (4 - glyph_x))) != 0 ? g.stroke : 0;
            }
        }
    }
    return 0;
}

// Sample the post-effect mask independently of source geometry.
static unsigned object_coverage(const ObjectAppearance& a,int x,int y) noexcept {
    if (!a.mask) return 255U;
    const VectorPoint p{x+0.5,y+0.5};
    if (!a.mask->contains(p)) return 0;
    return a.mask_feather?alpha_coverage(0xffffffffU,fill_feather_coverage(*a.mask,p,static_cast<double>(a.mask_feather)))>>24U:255U;
}

// Evaluate isolated object appearance without any active spatial stage.
static Pixel graphic_pixel_point(const Graphic& g,int x,int y) noexcept {
    if (!g.object_appearance) return raw_graphic_pixel(g,x,y);
    const auto& a=*g.object_appearance;
    if (!a.style.opacity) return 0;
    const auto coverage=object_coverage(a,x,y);
    if (!coverage) return 0;
    return layer_alpha(apply_live_effects(raw_graphic_pixel(g,x,y),a.style.effects),a.style.opacity,coverage);
}
// Compose undecorated groups directly; decorated groups isolate their child stack.
static Pixel composite_graphic_point(const Graphic& g,int x,int y,Pixel destination) noexcept {
    if (!g.visible || !near_bounds(g,x,y)) return destination;
    if (g.object_appearance) return blend_layer_pixel(graphic_pixel_point(g,x,y),destination,g.object_appearance->style.blend);
    if (g.kind==GraphicKind::Group) {
        for (const auto& child:*g.children) destination=composite_graphic_point(child,x,y,destination);
        return destination;
    }
    return source_over(raw_graphic_pixel(g,x,y),destination);
}

// Compute the longest active dependency path; Boolean operands supply geometry only.
static int object_spatial_halo(const Graphic& g) noexcept {
    if (!g.visible || (g.object_appearance && !g.object_appearance->style.opacity)) return 0;
    int children=0;
    if (g.kind==GraphicKind::Group) for (const auto& child:*g.children)
        children=std::max(children,object_spatial_halo(child));
    return children+(g.object_appearance?active_spatial_halo(g.object_appearance->style.effects):0);
}

// Bound raw geometry, stroke and all possible active effect spill.
static Rect object_render_bounds(const Graphic& g,int halo) noexcept {
    const int pad=g.stroke_width+1+halo;
    return {g.bounds.x-pad,g.bounds.y-pad,g.bounds.w+2*pad,g.bounds.h+2*pad};
}

// Locate a canvas pixel in a strided row-major region.
static std::size_t region_index(Rect region,std::size_t stride,int x,int y) noexcept {
    return static_cast<std::size_t>(y-region.y)*stride+static_cast<std::size_t>(x-region.x);
}

// Composite a bounded region. Ancestor support is validated before publication.
// Object filters sample the object plane, including geometry outside the canvas.
// The document clips the final result; masks and opacity follow the ordered stack.
static void composite_graphic_region(const Graphic& g,Rect requested,std::span<Pixel> destination,std::size_t stride,int halo) {
    if (!g.visible || (g.object_appearance && !g.object_appearance->style.opacity)) return;
    const auto part=intersect_mask_rect(requested,object_render_bounds(g,halo));
    if (!part.w || !part.h) return;
    if (!halo) {
        for (int y=part.y;y<part.y+part.h;++y) for (int x=part.x;x<part.x+part.w;++x) {
            auto& p=destination[region_index(requested,stride,x,y)];
            p=composite_graphic_point(g,x,y,p);
        }
        return;
    }
    if (g.kind==GraphicKind::Group && !g.object_appearance) {
        // Pass-through: blend each child into the original backdrop, not a transparent buffer.
        const auto offset=region_index(requested,stride,part.x,part.y);
        for (const auto& child:*g.children) composite_graphic_region(child,part,destination.subspan(offset),stride,object_spatial_halo(child));
        return;
    }
    const auto& a=*g.object_appearance;
    const int support=active_spatial_halo(a.style.effects);
    const Rect source{part.x-support,part.y-support,part.w+2*support,part.h+2*support};
    const auto pitch=static_cast<std::size_t>(source.w);
    std::vector<Pixel> pixels(spatial_area_size(source));
    if (g.kind==GraphicKind::Group) {
        for (const auto& child:*g.children) composite_graphic_region(child,source,pixels,pitch,object_spatial_halo(child));
    } else {
        const auto raw=intersect_mask_rect(source,object_render_bounds(g,0));
        for (int y=raw.y;y<raw.y+raw.h;++y) for (int x=raw.x;x<raw.x+raw.w;++x)
            pixels[region_index(source,pitch,x,y)]=raw_graphic_pixel(g,x,y);
    }
    apply_spatial_stack(pixels,source,a.style.effects);
    for (int y=part.y;y<part.y+part.h;++y) for (int x=part.x;x<part.x+part.w;++x) {
        const auto coverage=object_coverage(a,x,y);
        if (!coverage) continue;
        auto& p=destination[region_index(requested,stride,x,y)];
        const auto foreground=layer_alpha(pixels[region_index(source,pitch,x,y)],a.style.opacity,coverage);
        p=blend_layer_pixel(foreground,p,a.style.blend);
    }
}

// Evaluate the visible isolated pixel, including effect spill and nested groups.
Pixel graphic_pixel(const Graphic& g,int x,int y) {
    if (x<-201000 || x>401000 || y<-201000 || y>401000) return 0;
    const int halo=object_spatial_halo(g);
    if (!halo) return graphic_pixel_point(g,x,y);
    Pixel result=0;
    composite_graphic_region(g,{x,y,1,1},std::span<Pixel>(&result,1),1,halo);
    return result;
}

// Composite a single pixel using the same dependency semantics as tile rendering.
Pixel composite_graphic(const Graphic& g,int x,int y,Pixel destination) {
    if (x<-201000 || x>401000 || y<-201000 || y>401000) return destination;
    const int halo=object_spatial_halo(g);
    if (!halo) return composite_graphic_point(g,x,y,destination);
    composite_graphic_region(g,{x,y,1,1},std::span<Pixel>(&destination,1),1,halo);
    return destination;
}

// Validate each folder prefix and reject interleaved occurrences in stacking order.
void validate_layer_folders(std::span<const LayerFolderPath> paths) {
    if (paths.size()>max_layers) throw std::length_error("Too many layer folder paths");
    std::set<LayerFolderPath> closed;LayerFolderPath previous;
    for (const auto& path:paths) {
        if (path.size()>8U) throw std::length_error("Layer folder depth exceeds eight");
        for (const auto& name:path) if (name.empty() || name.size()>64U || !valid_utf8(name)) throw std::invalid_argument("Invalid folder name");
        std::size_t same=0;
        while (same<previous.size() && same<path.size() && previous[same]==path[same]) ++same;
        while (previous.size()>same) {closed.insert(previous);previous.pop_back();}
        for (std::size_t i=same;i<path.size();++i) {previous.push_back(path[i]);if (closed.contains(previous)) throw std::invalid_argument("Layer folder must remain contiguous");}
    }
}
// Set membership on a detached layer without bypassing name/depth validation.
void Layer::set_folder_path(LayerFolderPath path) {
    validate_layer_folders(std::span<const LayerFolderPath>(&path,1));folder_path_.swap(path);
}

// Initialize either a sparse raster or an object-only vector layer.
Layer::Layer(LayerKind kind, int width, int height, std::string name)
    : kind_(kind), name_(std::move(name)),canvas_width_(width),canvas_height_(height) {
    if (!valid_image_dimensions(width,height)) throw std::invalid_argument("Invalid layer canvas");
    rename(name_);
    if (kind == LayerKind::Raster) image_ = std::make_unique<TiledImage>(width, height);
    else if (kind != LayerKind::Vector) throw std::invalid_argument("Unknown layer kind");
}

// Limit human-readable UTF-8 layer names to 128 encoded bytes.
void Layer::rename(std::string name) {
    if (name.empty() || name.size() > 128 || !valid_utf8(name))
        throw std::invalid_argument("Invalid layer name");
    name_ = std::move(name);
}

// Require a valid, 8-bit layer opacity.
void Layer::set_opacity(unsigned alpha) {
    if (alpha > 255U) throw std::invalid_argument("Opacity exceeds 255");
    set_opacity_units(alpha * 200U);
}

// Store an exact opacity in the common 51000-unit scale.
void Layer::set_opacity_units(unsigned units) {
    if (units > 51000U) throw std::invalid_argument("Opacity exceeds 100 percent");
    opacity_ = units;
}

// Validate the stable mode before changing detached layer metadata.
void Layer::set_blend_mode(BlendMode mode) {
    if (!valid_blend_mode(mode)) throw std::invalid_argument("Invalid layer blend mode");
    blend_mode_=mode;
}
// Reject a mask from a different canvas before borrowing immutable coverage.
void Layer::set_coverage_mask(SelectionPtr mask) {
    if (mask && (mask->width()!=canvas_width_ || mask->height()!=canvas_height_))
        throw std::invalid_argument("Layer mask canvas mismatch");
    coverage_mask_=std::move(mask);
}

// Validate and publish detached presentation with no allocation after validation.
void Layer::set_style(LayerStyle style) {
    validate_layer_style(style);
    opacity_=style.opacity;blend_mode_=style.blend;live_effects_.swap(style.effects);
}

// Expose raster data only when this layer actually owns it.
TiledImage& Layer::image() {
    if (!image_) throw std::logic_error("Selected layer is not raster");
    return *image_;
}

// Read a raster layer without exposing a mutable pixel operation.
const TiledImage& Layer::image() const {
    if (!image_) throw std::logic_error("Selected layer is not raster");
    return *image_;
}

// Record one object-level operation while bounding memory and history depth.
void Layer::remember_change(VectorChange change) {
    if (kind_ != LayerKind::Vector) throw std::logic_error("Selected layer is not vector");
    if (vector_undos_.size() == 64U) vector_undos_.erase(vector_undos_.begin());
    vector_undos_.push_back(std::move(change));
    vector_redos_.clear();
}

// Apply an insertion, deletion, or modification in either history direction.
void Layer::apply_change(const VectorChange& change, bool forward) {
    if (change.action==VectorChange::Action::Batch) {
        const auto& data=forward?change.after_all:change.before_all;
        if (!data) throw std::logic_error("Missing vector history batch");
        std::vector<Graphic> copy=*data;graphics_.swap(copy);return;
    }
    if (change.action == VectorChange::Action::Swap) {
        if (change.index >= graphics_.size() || change.other_index >= graphics_.size())
            throw std::logic_error("Vector history swap invariant violated");
        std::swap(graphics_[change.index], graphics_[change.other_index]);
        return;
    }
    const bool insert = (change.action == VectorChange::Action::Insert && forward) ||
                        (change.action == VectorChange::Action::Remove && !forward);
    const bool remove = (change.action == VectorChange::Action::Remove && forward) ||
                        (change.action == VectorChange::Action::Insert && !forward);
    if (insert) {
        if (change.index > graphics_.size() || graphics_.size() >= max_graphics_per_layer)
            throw std::logic_error("Vector history insertion invariant violated");
        Graphic object = forward ? change.after : change.before;
        graphics_.reserve(graphics_.size() + 1);
        graphics_.insert(graphics_.begin() + static_cast<std::ptrdiff_t>(change.index), std::move(object));
    } else if (remove) {
        if (change.index >= graphics_.size()) throw std::logic_error("Vector history deletion invariant violated");
        graphics_.erase(graphics_.begin() + static_cast<std::ptrdiff_t>(change.index));
    } else {
        if (change.index >= graphics_.size()) throw std::logic_error("Vector history replacement invariant violated");
        Graphic object = forward ? change.after : change.before;
        graphics_[change.index] = std::move(object);
    }
}

// Insert one editable object with a constant-sized object history entry.
void Layer::insert_graphic(Graphic graphic) {
    if (graphics_.size() >= max_graphics_per_layer) throw std::length_error("Too many vector objects");
    std::size_t objects=0,nodes=0,samples=0,textures=0,stamps=0;
    for (const auto& g:graphics_) validate_graphic_impl(g,0,objects,nodes,samples,textures,stamps);
    validate_graphic_impl(graphic,0,objects,nodes,samples,textures,stamps);
    graphics_.reserve(graphics_.size() + 1);
    VectorChange change{VectorChange::Action::Insert, graphics_.size(), {}, graphic};
    remember_change(std::move(change));
    graphics_.push_back(std::move(graphic));
}

// Reorder one editable object with a bounded and reversible swap transaction.
void Layer::move_graphic(std::size_t index, bool toward_front) {
    if (kind_ != LayerKind::Vector || index >= graphics_.size())
        throw std::out_of_range("Invalid vector reorder index");
    if ((toward_front && index + 1 >= graphics_.size()) || (!toward_front && index == 0))
        return;
    const std::size_t other = toward_front ? index + 1 : index - 1;
    remember_change({VectorChange::Action::Swap, index, {}, {}, other});
    std::swap(graphics_[index], graphics_[other]);
}

// Replace an editable object without snapshotting unrelated objects.
void Layer::change_graphic(std::size_t index, Graphic graphic) {
    if (index >= graphics_.size()) throw std::out_of_range("Invalid graphic index");
    std::size_t objects=0,nodes=0,samples=0,textures=0,stamps=0;
    for (std::size_t i=0;i<graphics_.size();++i) validate_graphic_impl(i==index?graphic:graphics_[i],0,objects,nodes,samples,textures,stamps);
    VectorChange change{VectorChange::Action::Modify, index, graphics_[index], graphic};
    remember_change(std::move(change));
    graphics_[index] = std::move(graphic);
}

// Erase one object and retain only its data for undo.
void Layer::remove_graphic(std::size_t index) {
    if (index >= graphics_.size()) throw std::out_of_range("Invalid graphic index");
    VectorChange change{VectorChange::Action::Remove, index, graphics_[index], {}};
    remember_change(std::move(change));
    graphics_.erase(graphics_.begin() + static_cast<std::ptrdiff_t>(index));
}

// Replace all shapes after a transactional document-wide transform.
void Layer::replace_graphics(std::vector<Graphic> graphics) {
    if (kind_ != LayerKind::Vector || graphics.size() > max_graphics_per_layer)
        throw std::invalid_argument("Cannot replace shapes in non-vector layer");
    validate_graphics(graphics);
    graphics_ = std::move(graphics);
    clear_undo();
}

// Commit a whole vector-list transaction, sharing immutable geometry across history.
void Layer::edit_graphics(std::vector<Graphic> graphics) {
    if (kind_!=LayerKind::Vector) throw std::logic_error("Selected layer is not vector");
    validate_graphics(graphics);
    VectorChange change{VectorChange::Action::Batch,0,{}, {}};
    change.before_all=std::make_shared<const std::vector<Graphic>>(graphics_);
    change.after_all=std::make_shared<const std::vector<Graphic>>(graphics);
    remember_change(std::move(change));graphics_.swap(graphics);
}

// Replace the complete raster plane while preserving layer attributes.
void Layer::replace_raster(std::unique_ptr<TiledImage> raster) {
    if (kind_ != LayerKind::Raster || !raster)
        throw std::invalid_argument("Cannot replace raster on this layer");
    image_ = std::move(raster);
    clear_undo();
}

// Undo an object-level delta while preserving unrelated vector geometry.
bool Layer::undo_vectors() {
    if (vector_undos_.empty()) return false;
    const auto& delta = vector_undos_.back();
    vector_redos_.push_back(delta);
    try { apply_change(delta, false); }
    catch (...) { vector_redos_.pop_back(); throw; }
    vector_undos_.pop_back();
    return true;
}

// Redo an object-level delta after an active-layer undo.
bool Layer::redo_vectors() {
    if (vector_redos_.empty()) return false;
    const auto& delta = vector_redos_.back();
    vector_undos_.push_back(delta);
    try { apply_change(delta, true); }
    catch (...) { vector_undos_.pop_back(); throw; }
    vector_redos_.pop_back();
    return true;
}

// Discard all previous edits after a structural document replacement.
void Layer::clear_undo() noexcept {
    history_.clear(); vector_undos_.clear(); vector_redos_.clear();
}

// Validate canvas dimensions before allocating the first transparent layer.
Document::Document(int width, int height) : width_(width), height_(height),canvas_{0,0,width,height} {
    if (!valid_image_dimensions(width, height))
        throw std::invalid_argument("Invalid document size");
    layers_.emplace_back(LayerKind::Raster, width, height, "Background");
    rebalance_raster_caches();
}

// Prepare the history snapshot before committing any change.
bool Document::set_metadata(ExportMetadata value) {
    value.validate();
    if (value==metadata_) return false;
    HistoryEntry entry;
    entry.kind=HistoryEntry::Kind::Metadata;
    entry.label="Edit metadata";
    entry.metadata=std::make_unique<ExportMetadata>(metadata_);
    remember(std::move(entry));
    metadata_=std::move(value);
    return true;
}

// Change only the logical canvas, leaving the backing planes and selection intact.
void Document::set_canvas(Rect frame,Pixel color,bool record) {
    if (!valid_image_dimensions(frame.w,frame.h) || frame.x<0 || frame.y<0 ||
        frame.x>width_-frame.w || frame.y>height_-frame.h)
        throw std::invalid_argument("Canvas frame outside editable workspace");
    if (frame.x==canvas_.x && frame.y==canvas_.y && frame.w==canvas_.w && frame.h==canvas_.h && color==canvas_color_) return;
    if (record) {
        HistoryEntry action;
        action.kind=HistoryEntry::Kind::Canvas;action.label="Canvas properties";
        action.canvas=canvas_;action.canvas_color=canvas_color_;
        remember(std::move(action));
    }
    canvas_=frame;canvas_color_=color;
}

// Retain one shared chronological timeline and invalidate incompatible redo branches.
void Document::remember(HistoryEntry entry) {
    undos_.push_back(std::move(entry));
    redos_.clear();
    for (auto& layer : layers_) layer.discard_redo();
    while (undos_.size() > maximum_history_entries) undos_.pop_front();
    trim_mask_history();
}

// Conservatively count all retained mask references, including removed layers and old canvases.
void Document::trim_mask_history() noexcept {
    // Each immutable sparse mask has a fixed block bound; rectangles consume no blocks.
    const auto blocks=[](const SelectionPtr& mask) noexcept -> std::uint64_t {
        return mask?static_cast<std::uint64_t>(mask->storage_blocks()):0ULL;
    };
    // Count duplicate references too, avoiding an allocating deduplication pass in history.
    const auto cost=[&](const HistoryEntry& entry) noexcept -> std::uint64_t {
        auto count=blocks(entry.coverage_mask);
        if (entry.selection) count+=blocks(*entry.selection);
        if (entry.layer) count+=blocks(entry.layer->coverage_mask_);
        if (entry.state) {
            count+=blocks(entry.state->selection);
            for (const auto& layer:entry.state->layers) count+=blocks(layer.coverage_mask_);
        }
        return count;
    };
    std::uint64_t total=0;
    for (const auto& entry:undos_) total+=cost(entry);
    constexpr auto limit=256ULL*bytes_per_mib/sizeof(PixelSelection::Block);
    while (total>limit && undos_.size()>1U) {total-=cost(undos_.front());undos_.pop_front();}
}

// Estimate retained disk slots plus resident tiles, conservatively counting duplicates.
void Document::trim_raster_history() noexcept {
    // Charge allocated backing records, including reusable vacancies.
    const auto raster_cost=[](const TiledImage* image) noexcept -> std::uint64_t {
        return image?(image->backing_slot_count()+image->resident_tile_count())*sizeof(Tile):0ULL;
    };
    // Count raster snapshots and rasters in archived layers or canvases.
    const auto cost=[&](const HistoryEntry& entry) noexcept -> std::uint64_t {
        auto bytes=raster_cost(entry.raster.get());
        if (entry.layer) bytes+=raster_cost(entry.layer->image_.get());
        if (entry.state) for (const auto& layer:entry.state->layers) bytes+=raster_cost(layer.image_.get());
        return bytes;
    };
    std::uint64_t total=0;
    for (const auto& entry:undos_) total+=cost(entry);
    // A single oversized edit remains reversible; the bound is a retention target.
    while (total>maximum_history_raster_bytes && undos_.size()>1U) {
        total-=cost(undos_.front());undos_.pop_front();
    }
}

// Cap inactive raster residency before archiving a complete document state.
void Document::park_layers(std::vector<Layer>& layers) {
    for (auto& layer : layers)
        if (layer.kind_ == LayerKind::Raster) layer.image_->set_cache_byte_limit(sizeof(Tile));
}

// Discard all document-level actions when importing another project or losing a transaction.
void Document::clear_history() noexcept {
    undos_.clear();
    redos_.clear();
    for (auto& layer : layers_) layer.clear_undo();
}

// Register a completed paint transaction only when it retained an actual reversible delta.
bool Document::record_active_raster_edit(bool committed, std::string label) {
    auto& history = active_layer().history_;
    if (!committed) {
        clear_history();
        return false;
    }
    if (!history.last_commit_changed()) return false;
    if (history.last_commit_evicted()) {
        // Earlier raster deltas are no longer reachable; retain the newest edit only.
        undos_.clear();
        redos_.clear();
    }
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::RasterEdit;
    action.index = selected_;
    action.label = std::move(label);
    try { remember(std::move(action)); }
    catch (...) { clear_history(); throw; }
    return true;
}

// Register one complete reversible vector object edit from the active layer.
void Document::record_active_vector_edit(std::string label) {
    if (active_layer().kind_ != LayerKind::Vector || active_layer().vector_undos_.empty())
        throw std::logic_error("No vector edit available for history recording");
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::VectorEdit;
    action.index = selected_;
    action.label = std::move(label);
    try { remember(std::move(action)); }
    catch (...) { clear_history(); throw; }
}

// Record a checked visibility change rather than losing it outside the undo timeline.
void Document::set_active_visible(bool visible) {
    if (active_layer().visible_ == visible) return;
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::Visibility;
    action.index = selected_;
    action.visibility = active_layer().visible_;
    action.label = "Layer visibility";
    remember(std::move(action));
    active_layer().visible_ = visible;
}

// Record a checked opacity change using a scalar-sized inverse operation.
void Document::set_active_opacity(unsigned alpha) {
    if (alpha > 255U) throw std::invalid_argument("Opacity exceeds 255");
    set_active_opacity_units(alpha * 200U);
}

// Preserve exact opacity in document history.
void Document::set_active_opacity_units(unsigned alpha) {
    if (alpha > 51000U) throw std::invalid_argument("Opacity exceeds 100 percent");
    if (active_layer().opacity_ == alpha) return;
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::Opacity;
    action.index = selected_;
    action.opacity = active_layer().opacity_;
    action.label = "Layer opacity";
    remember(std::move(action));
    active_layer().opacity_ = alpha;
}

// Apply an independently reversible blend-mode change.
void Document::set_active_blend_mode(BlendMode mode) {
    if (!valid_blend_mode(mode)) throw std::invalid_argument("Invalid layer blend mode");
    if (active_layer().blend_mode_==mode) return;
    HistoryEntry action;action.kind=HistoryEntry::Kind::Blend;action.index=selected_;
    action.blend_mode=active_layer().blend_mode_;action.label="Layer blend mode";
    remember(std::move(action));active_layer().blend_mode_=mode;
}
// Validate the aggregate mask budget and publish immutable coverage without altering source pixels.
void Document::set_active_coverage_mask(SelectionPtr mask) {
    if (mask && (mask->width()!=width_ || mask->height()!=height_)) throw std::invalid_argument("Layer mask canvas mismatch");
    if (mask==active_layer().coverage_mask_) return;
    std::size_t blocks=mask?mask->storage_blocks():0U;
    for (std::size_t i=0;i<layers_.size();++i) if (i!=selected_ && layers_[i].coverage_mask_) {
        const auto count=layers_[i].coverage_mask_->storage_blocks();
        if (count>layer_mask_block_limit-blocks) throw std::length_error("Layer mask storage budget exceeded");
        blocks+=count;
    }
    HistoryEntry action;action.kind=HistoryEntry::Kind::CoverageMask;action.index=selected_;
    action.coverage_mask=active_layer().coverage_mask_;action.label="Layer coverage mask";
    remember(std::move(action));active_layer().coverage_mask_=std::move(mask);
}

// Capture an independent old style before a single chronological publication.
void Document::set_active_style(LayerStyle style) {
    validate_layer_style(style);
    auto old=active_layer().style();
    if (old==style) return;
    HistoryEntry action;action.kind=HistoryEntry::Kind::LayerStyle;action.index=selected_;
    action.style=std::move(old);action.label="Layer appearance style";
    remember(std::move(action));
    auto& layer=active_layer();
    layer.opacity_=style.opacity;layer.blend_mode_=style.blend;layer.live_effects_.swap(style.effects);
}

// Preserve opacity and blend when replacing the effect stack.
void Document::set_active_live_effects(LiveEffects effects) {
    set_active_style({active_layer().opacity_,active_layer().blend_mode_,std::move(effects)});
}

// Register the old name before changing layer metadata.
void Document::rename_active_layer(std::string name) {
    if (name.empty() || name.size() > 128U || !valid_utf8(name))
        throw std::invalid_argument("Invalid layer name");
    if (active_layer().name_ == name) return;
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::Rename;
    action.index = selected_;
    action.name = active_layer().name_;
    action.label = "Rename layer";
    remember(std::move(action));
    active_layer().name_.swap(name);
}

// Capture the original forest before changing any membership.
void Document::edit_layer_folders(std::vector<LayerFolderPath> paths) {
    if (paths.size()!=layers_.size()) throw std::invalid_argument("Layer folder count mismatch");
    validate_layer_folders(paths);HistoryEntry action;action.kind=HistoryEntry::Kind::LayerFolders;action.label="Layer folders";
    for (const auto& layer:layers_) action.folders.push_back(layer.folder_path_);
    remember(std::move(action));
    for (std::size_t i=0;i<paths.size();++i) layers_[i].folder_path_.swap(paths[i]);
}
// Group contiguous sibling leaves under a unique new child folder.
void Document::group_layers(std::size_t first,std::size_t last,std::string name) {
    if (first>=last || last>=layers_.size()) throw std::invalid_argument("Folder requires two or more adjacent layers");
    const auto& parent=layers_[first].folder_path_;LayerFolderPath folder=parent;folder.push_back(std::move(name));
    std::vector<LayerFolderPath> paths;paths.reserve(layers_.size());
    for (std::size_t i=0;i<layers_.size();++i) {
        const auto& path=layers_[i].folder_path_;
        if (i>=first && i<=last) {if (path!=parent) throw std::invalid_argument("Group only sibling layers");paths.push_back(folder);}
        else {
            if (path.size()>=folder.size() && std::equal(folder.begin(),folder.end(),path.begin())) throw std::invalid_argument("Folder name already exists here");
            paths.push_back(path);
        }
    }
    edit_layer_folders(std::move(paths));
}
// Remove one folder prefix while retaining nested descendants in their original order.
void Document::ungroup_active_folder() {
    const auto& folder=active_layer().folder_path_;if (folder.empty()) throw std::invalid_argument("Active layer is not in a folder");
    std::vector<LayerFolderPath> paths;paths.reserve(layers_.size());
    for (const auto& layer:layers_) {
        LayerFolderPath path=layer.folder_path_;
        if (path.size()>=folder.size() && std::equal(folder.begin(),folder.end(),path.begin())) path.erase(path.begin()+static_cast<std::ptrdiff_t>(folder.size()-1U));
        paths.push_back(std::move(path));
    }
    // Prevent merging two independently named folders through ungrouping.
    for (std::size_t i=0;i<paths.size();++i) for (std::size_t j=i+1U;j<paths.size();++j) {
        const auto& a=layers_[i].folder_path_;const auto& b=layers_[j].folder_path_;
        const bool ai=a.size()>=folder.size() && std::equal(folder.begin(),folder.end(),a.begin());
        const bool bi=b.size()>=folder.size() && std::equal(folder.begin(),folder.end(),b.begin());
        if (ai!=bi && paths[i].size()>=folder.size() && paths[j].size()>=folder.size() &&
            std::equal(paths[i].begin(),paths[i].begin()+static_cast<std::ptrdiff_t>(folder.size()),paths[j].begin()))
            throw std::invalid_argument("Ungroup would merge folders with equal names");
    }
    edit_layer_folders(std::move(paths));
}
// Apply visibility to descendant leaves; undo restores every individual flag.
void Document::set_active_folder_visible(bool visible) {
    const auto& folder=active_layer().folder_path_;if (folder.empty()) throw std::invalid_argument("Active layer is not in a folder");
    HistoryEntry action;action.kind=HistoryEntry::Kind::FolderVisibility;action.label="Folder visibility";
    for (const auto& layer:layers_) action.layer_visibility.push_back(static_cast<std::uint8_t>(layer.visible_));
    remember(std::move(action));
    for (auto& layer:layers_) if (layer.folder_path_.size()>=folder.size() && std::equal(folder.begin(),folder.end(),layer.folder_path_.begin())) layer.visible_=visible;
}

// Apply a reversible document change using move-only ownership, never pixel-array snapshots.
void Document::apply_history(HistoryEntry& action, bool undo) {
    using Kind = HistoryEntry::Kind;
    if (action.kind==Kind::LayerFolders) {
        if (action.folders.size()!=layers_.size()) throw std::logic_error("Invalid folder history");
        for (std::size_t i=0;i<layers_.size();++i) layers_[i].folder_path_.swap(action.folders[i]);
        return;
    }
    if (action.kind==Kind::FolderVisibility) {
        if (action.layer_visibility.size()!=layers_.size()) throw std::logic_error("Invalid visibility history");
        for (std::size_t i=0;i<layers_.size();++i) {const bool old=layers_[i].visible_;layers_[i].visible_=action.layer_visibility[i]!=0;action.layer_visibility[i]=static_cast<std::uint8_t>(old);}
        return;
    }
    if (action.kind==Kind::Selection) {
        if (!action.selection) throw std::logic_error("Missing selection history");
        pixel_selection_.swap(*action.selection); return;
    }
    if (action.kind==Kind::Metadata) {
        if (!action.metadata) throw std::logic_error("Missing metadata history");
        std::swap(metadata_,*action.metadata);
        return;
    }
    if (action.kind==Kind::Canvas) {
        std::swap(canvas_,action.canvas);std::swap(canvas_color_,action.canvas_color);return;
    }
    if (action.kind == Kind::DocumentReplace) {
        if (!action.state) throw std::logic_error("Missing archived document state");
        park_layers(layers_);
        const auto restore = [this](DocumentState& state) {
            std::size_t count = 0;
            for (const auto& layer : state.layers)
                if (layer.kind_ == LayerKind::Raster) ++count;
            validate_raster_count(count);
            const std::size_t total = raster_cache_budget_bytes_ / sizeof(Tile);
            const std::size_t share = count == 0U ? 0U : total / count;
            std::size_t extra = count == 0U ? 0U : total % count;
            for (auto& layer : state.layers) {
                if (layer.kind_ != LayerKind::Raster) continue;
                const std::size_t allowance = share + static_cast<std::size_t>(extra != 0U);
                if (extra != 0U) --extra;
                layer.image_->set_cache_byte_limit(allowance * sizeof(Tile));
            }
        };
        restore(*action.state);
        std::swap(width_, action.state->width);
        std::swap(height_, action.state->height);
        std::swap(canvas_,action.state->canvas);
        std::swap(canvas_color_,action.state->canvas_color);
        std::swap(selected_, action.state->selected);
        layers_.swap(action.state->layers);
        pixel_selection_.swap(action.state->selection);
        return;
    }
    if (action.kind == Kind::LayerAdded || action.kind == Kind::LayerRemoved) {
        const bool insertion = (action.kind == Kind::LayerRemoved && undo) ||
                               (action.kind == Kind::LayerAdded && !undo);
        if (insertion) {
            if (!action.layer || action.index > layers_.size() || layers_.size() >= max_layers)
                throw std::logic_error("Invalid archived layer insertion");
            layers_.reserve(layers_.size() + 1U);
            layers_.insert(layers_.begin() + static_cast<std::ptrdiff_t>(action.index),
                           std::move(*action.layer));
            action.layer.reset();
        } else {
            if (action.index >= layers_.size() || action.layer)
                throw std::logic_error("Invalid archived layer removal");
            if (layers_[action.index].image_)
                layers_[action.index].image_->set_cache_byte_limit(sizeof(Tile));
            action.layer = std::make_unique<Layer>(std::move(layers_[action.index]));
            layers_.erase(layers_.begin() + static_cast<std::ptrdiff_t>(action.index));
        }
        selected_ = undo ? action.selected_before : action.selected_after;
        if (action.selection) pixel_selection_.swap(*action.selection);
        rebalance_raster_caches();
        return;
    }
    if (action.kind == Kind::LayerMoved) {
        if (action.index >= layers_.size() || action.other_index >= layers_.size())
            throw std::logic_error("Invalid history layer-move index");
        std::swap(layers_[action.index], layers_[action.other_index]);
        selected_ = undo ? action.selected_before : action.selected_after;
        return;
    }
    if (action.index >= layers_.size()) throw std::logic_error("History layer index no longer exists");
    Layer& layer = layers_[action.index];
    switch (action.kind) {
        case Kind::RasterEdit:
            if (layer.kind_ != LayerKind::Raster ||
                !(undo ? layer.history_.undo(layer.image()) : layer.history_.redo(layer.image())))
                throw std::logic_error("Raster history is no longer synchronized");
            break;
        case Kind::VectorEdit:
            if (layer.kind_ != LayerKind::Vector ||
                !(undo ? layer.undo_vectors() : layer.redo_vectors()))
                throw std::logic_error("Vector history is no longer synchronized");
            break;
        case Kind::RasterReplace:
            if (layer.kind_ != LayerKind::Raster || !action.raster)
                throw std::logic_error("Raster replacement history is incomplete");
            {
                const std::size_t allowance = layer.image_->resident_byte_limit();
                layer.image_->set_cache_byte_limit(sizeof(Tile));
                action.raster->set_cache_byte_limit(allowance);
                layer.image_.swap(action.raster);
                if (action.selection) pixel_selection_.swap(*action.selection);
                if (action.raster_coverage_changed) layer.coverage_mask_.swap(action.coverage_mask);
            }
            break;
        case Kind::Visibility: std::swap(layer.visible_, action.visibility); break;
        case Kind::Opacity: std::swap(layer.opacity_, action.opacity); break;
        case Kind::Blend: std::swap(layer.blend_mode_,action.blend_mode); break;
        case Kind::CoverageMask: layer.coverage_mask_.swap(action.coverage_mask); break;
        case Kind::LayerStyle:
            std::swap(layer.opacity_,action.style.opacity);
            std::swap(layer.blend_mode_,action.style.blend);
            layer.live_effects_.swap(action.style.effects);break;
        case Kind::Rename: layer.name_.swap(action.name); break;
        default: throw std::logic_error("Unsupported history entry kind");
    }
    selected_ = action.index;
}

// Undo the most recent document action and preserve it for a subsequent redo.
bool Document::undo() {
    if (undos_.empty()) return false;
    redos_.emplace_back();
    try { apply_history(undos_.back(), true); }
    catch (...) {
        redos_.pop_back();
        const auto& entry = undos_.back();
        if (entry.kind == HistoryEntry::Kind::RasterEdit && entry.index < layers_.size() &&
            !layers_[entry.index].history_.can_undo()) clear_history();
        throw;
    }
    redos_.back() = std::move(undos_.back());
    undos_.pop_back();
    return true;
}

// Reapply the next action from the invalidated side of the shared timeline.
bool Document::redo() {
    if (redos_.empty()) return false;
    undos_.emplace_back();
    try { apply_history(redos_.back(), false); }
    catch (...) {
        undos_.pop_back();
        const auto& entry = redos_.back();
        if (entry.kind == HistoryEntry::Kind::RasterEdit && entry.index < layers_.size() &&
            !layers_[entry.index].history_.can_redo()) clear_history();
        throw;
    }
    undos_.back() = std::move(redos_.back());
    redos_.pop_back();
    return true;
}

// Present a bounded, newest-first audit trail for the native history viewer.
std::string Document::history_summary() const {
    std::string result = "Undo steps: " + std::to_string(undos_.size()) +
        " | Redo steps: " + std::to_string(redos_.size()) + "\n\n";
    if (undos_.empty() && redos_.empty()) return result + "No history available.";
    for (auto it = undos_.rbegin(); it != undos_.rend(); ++it)
        result += "Undo: " + it->label + "\n";
    for (auto it = redos_.rbegin(); it != redos_.rend(); ++it)
        result += "Redo: " + it->label + "\n";
    return result;
}

// Replace all canvas dimensions and layers without losing the earlier document state.
void Document::replace_content(Document transformed, std::string label) {
    transformed.set_raster_cache_budget_bytes(raster_cache_budget_bytes_);
    park_layers(layers_);
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::DocumentReplace;
    action.label = std::move(label);
    action.state = std::make_unique<DocumentState>();
    action.state->selection=pixel_selection_;
    remember(std::move(action));
    DocumentState& archived = *undos_.back().state;
    archived.width = width_;
    archived.height = height_;
    archived.canvas=canvas_;archived.canvas_color=canvas_color_;
    archived.selected = selected_;
    archived.layers = std::move(layers_);
    archived.selection=std::move(pixel_selection_);
    trim_mask_history();
    trim_raster_history();
    width_ = transformed.width_;
    height_ = transformed.height_;
    canvas_=transformed.canvas_;canvas_color_=transformed.canvas_color_;
    selected_ = transformed.selected_;
    layers_ = std::move(transformed.layers_);
    pixel_selection_=std::move(transformed.pixel_selection_);
}

// Access a checked layer by index.
Layer& Document::layer(std::size_t index) {
    if (index >= layers_.size()) throw std::out_of_range("Invalid layer selection");
    return layers_[index];
}

// Access an immutable checked layer by index.
const Layer& Document::layer(std::size_t index) const {
    if (index >= layers_.size()) throw std::out_of_range("Invalid layer selection");
    return layers_[index];
}

// Change active layer while preserving bottom-to-top ordering.
void Document::select(std::size_t index) {
    static_cast<void>(layer(index));
    selected_ = index;
}

// Insert an independent raster or vector layer directly above the selection.
void Document::add_layer(LayerKind kind, std::string name) {
    if (layers_.size() >= max_layers) throw std::length_error("Maximum layer count exceeded");
    if (kind == LayerKind::Raster) {
        std::size_t raster_count = 1;
        for (const auto& layer : layers_)
            if (layer.kind_ == LayerKind::Raster) ++raster_count;
        validate_raster_count(raster_count);
    }
    Layer fresh(kind, width_, height_, std::move(name));
    fresh.folder_path_=active_layer().folder_path_;
    layers_.reserve(layers_.size() + 1U);
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::LayerAdded;
    action.index = selected_ + 1U;
    action.selected_before = selected_;
    action.selected_after = action.index;
    action.label = kind == LayerKind::Raster ? "Add raster layer" : "Add vector layer";
    remember(std::move(action));
    layers_.insert(layers_.begin() + static_cast<std::ptrdiff_t>(selected_ + 1), std::move(fresh));
    ++selected_;
    rebalance_raster_caches();
}

// Insert a whole image as a new top-left-aligned raster layer without touching existing layers.
void Document::add_raster_image(std::unique_ptr<TiledImage> imported, std::string name,
                                std::optional<SelectionPtr> next_selection) {
    if (next_selection && *next_selection && ((*next_selection)->width()!=width_ || (*next_selection)->height()!=height_))
        throw std::invalid_argument("Inserted layer selection dimensions mismatch");
    if (!imported) throw std::invalid_argument("Missing raster image for insertion");
    if (layers_.size() >= max_layers) throw std::length_error("Maximum layer count exceeded");
    std::size_t raster_count = 1;
    for (const auto& layer : layers_)
        if (layer.kind_ == LayerKind::Raster) ++raster_count;
    validate_raster_count(raster_count);
    Layer next(LayerKind::Raster, width_, height_, std::move(name));
    next.folder_path_=active_layer().folder_path_;
    if (imported->width() == width_ && imported->height() == height_) {
        next.replace_raster(std::move(imported));
    } else {
        auto target = std::make_unique<TiledImage>(width_, height_);
        const auto source_tiles = imported->written_tiles();
        auto scratch = std::make_unique<Tile>();
        for (const auto tile : source_tiles) {
            if (tile.x >= target->tile_columns() || tile.y >= target->tile_rows()) continue;
            *scratch = imported->tile(tile.x, tile.y);
            const int last_column = std::min(tile_side, width_ - tile.x * tile_side);
            const int last_row = std::min(tile_side, height_ - tile.y * tile_side);
            for (int y = 0; y < tile_side; ++y)
                for (int x = 0; x < tile_side; ++x)
                    if (x >= last_column || y >= last_row)
                        (*scratch)[static_cast<std::size_t>(y) * tile_side + static_cast<std::size_t>(x)] = 0;
            if (std::any_of(scratch->begin(), scratch->end(), [](Pixel pixel) { return pixel != 0; }))
                target->write_tile(tile.x, tile.y, *scratch);
        }
        next.replace_raster(std::move(target));
    }
    layers_.reserve(layers_.size() + 1U);
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::LayerAdded;
    action.index = selected_ + 1U;
    action.selected_before = selected_;
    action.selected_after = action.index;
    action.label = "Insert raster layer";
    if (next_selection) action.selection=pixel_selection_;
    remember(std::move(action));
    layers_.insert(layers_.begin() + static_cast<std::ptrdiff_t>(selected_ + 1), std::move(next));
    ++selected_;
    if (next_selection) pixel_selection_=std::move(*next_selection);
    rebalance_raster_caches();
}

// Copy only the materialized, selected raster pixels into a new sparse layer.
// Retain the old immutable mask for undo; preserve an explicit empty mask.
void Document::set_pixel_selection(SelectionPtr mask,bool record) {
    if (mask && (mask->width()!=width_ || mask->height()!=height_)) throw std::invalid_argument("Selection canvas mismatch");
    if (mask==pixel_selection_) return;
    if (record) {
        HistoryEntry action;action.kind=HistoryEntry::Kind::Selection;action.label="Pixel selection";
        action.selection=pixel_selection_;remember(std::move(action));
    }
    pixel_selection_=std::move(mask);
}

void Document::copy_selection_to_layer(Rect selection) {
    if (active_layer().kind() != LayerKind::Raster)
        throw std::invalid_argument("Selection copy requires a raster layer");
    selection = clip_rect(selection, width_, height_);
    if (selection.w == 0 || selection.h == 0)
        throw std::invalid_argument("Cannot copy an empty selection");
    if (layers_.size() >= max_layers) throw std::length_error("Maximum layer count exceeded");
    auto output = std::make_unique<TiledImage>(width_, height_);
    TiledImage& source = active_layer().image();
    const auto end_x = static_cast<std::int64_t>(selection.x) + selection.w;
    const auto end_y = static_cast<std::int64_t>(selection.y) + selection.h;
    auto scratch = std::make_unique<Tile>();
    for (const auto coord : source.written_tiles()) {
        const int left = coord.x * tile_side, top = coord.y * tile_side;
        const int x0 = (std::max)(selection.x, left), y0 = (std::max)(selection.y, top);
        const int x1 = static_cast<int>((std::min)(end_x, static_cast<std::int64_t>(left) + tile_side));
        const int y1 = static_cast<int>((std::min)(end_y, static_cast<std::int64_t>(top) + tile_side));
        if (x0 >= x1 || y0 >= y1) continue;
        scratch->fill(0);
        const auto& previous = source.tile(coord.x, coord.y);
        for (int y = y0; y < y1; ++y) {
            const std::size_t row = static_cast<std::size_t>(y - top) * tile_side;
            const std::size_t x = static_cast<std::size_t>(x0 - left);
            if (!pixel_selection_) std::copy_n(previous.begin() + static_cast<std::ptrdiff_t>(row + x),
                        static_cast<std::size_t>(x1 - x0), scratch->begin() + static_cast<std::ptrdiff_t>(row + x));
            else for (int px=x0;px<x1;++px) {
                const auto i=row+static_cast<std::size_t>(px-left);
                (*scratch)[i]=covered_pixel(previous[i],pixel_selection_->at(px,y));
            }
        }
        if (std::any_of(scratch->begin(), scratch->end(), [](Pixel pixel) { return pixel != 0; }))
            output->write_tile(coord.x, coord.y, *scratch);
    }
    add_raster_image(std::move(output), "Selection copy");
}

// Remove the active layer, keeping the document nonempty.
void Document::remove_active_layer() {
    if (layers_.size() == 1) throw std::logic_error("Cannot remove the last layer");
    if (active_layer().kind_ == LayerKind::Raster)
        active_layer().image_->set_cache_byte_limit(sizeof(Tile));
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::LayerRemoved;
    action.index = selected_;
    action.selected_before = selected_;
    action.selected_after = selected_ == layers_.size() - 1U ? selected_ - 1U : selected_;
    action.label = "Remove layer";
    action.layer = std::make_unique<Layer>(LayerKind::Vector, width_, height_, "History placeholder");
    remember(std::move(action));
    auto& saved = *undos_.back().layer;
    saved = std::move(active_layer());
    trim_mask_history();
    trim_raster_history();
    layers_.erase(layers_.begin() + static_cast<std::ptrdiff_t>(selected_));
    if (selected_ == layers_.size()) --selected_;
    rebalance_raster_caches();
}

// Swap adjacent layers and follow the selected item.
void Document::move_active_layer(bool toward_front) {
    const std::size_t before = selected_;
    const std::size_t after = toward_front ? selected_ + 1U : selected_ == 0U ? 0U : selected_ - 1U;
    if (after == before || after >= layers_.size()) return;
    if (layers_[before].folder_path_!=layers_[after].folder_path_) {
        std::vector<LayerFolderPath> paths;for (const auto& layer:layers_) paths.push_back(layer.folder_path_);
        std::swap(paths[before],paths[after]);validate_layer_folders(paths);
    }
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::LayerMoved;
    action.index = before;
    action.other_index = after;
    action.selected_before = before;
    action.selected_after = after;
    action.label = "Reorder layer";
    remember(std::move(action));
    std::swap(layers_[before], layers_[after]);
    selected_ = after;
}

// Replace one raster plane after checking dimensions; preserve all other layers.
void Document::replace_active_raster(std::unique_ptr<TiledImage> image, std::string label,
                                     std::optional<SelectionPtr> next_selection,
                                     std::optional<SelectionPtr> next_coverage) {
    if (next_selection && *next_selection && ((*next_selection)->width()!=width_ || (*next_selection)->height()!=height_))
        throw std::invalid_argument("Replacement selection dimensions mismatch");
    if (!image || image->width() != width_ || image->height() != height_ ||
        active_layer().kind_ != LayerKind::Raster)
        throw std::invalid_argument("Raster replacement does not fit active layer");
    if (next_coverage && *next_coverage) {
        const auto& mask=**next_coverage;
        if (mask.width()!=width_ || mask.height()!=height_)
            throw std::invalid_argument("Replacement layer mask dimensions mismatch");
        std::size_t blocks=mask.storage_blocks();
        for (std::size_t i=0;i<layers_.size();++i) if (i!=selected_ && layers_[i].coverage_mask_) {
            const auto count=layers_[i].coverage_mask_->storage_blocks();
            if (count>layer_mask_block_limit-blocks) throw std::length_error("Layer mask storage budget exceeded");
            blocks+=count;
        }
    }
    const std::size_t allowance = active_layer().image_->resident_byte_limit();
    image->set_cache_byte_limit(allowance);
    active_layer().image_->set_cache_byte_limit(sizeof(Tile));
    HistoryEntry action;
    action.kind = HistoryEntry::Kind::RasterReplace;
    action.index = selected_;
    action.label = std::move(label);
    action.raster = std::move(image);
    if (next_selection) action.selection=pixel_selection_;
    if (next_coverage) {
        action.raster_coverage_changed=true;action.coverage_mask=active_layer().coverage_mask_;
    }
    remember(std::move(action));
    active_layer().image_.swap(undos_.back().raster);
    if (next_coverage) active_layer().coverage_mask_=std::move(*next_coverage);
    trim_raster_history();
    if (next_selection) pixel_selection_=std::move(*next_selection);
}

// Install structurally validated transformed layers in one transaction.
void Document::replace_layers(std::vector<Layer> layers, std::size_t selected) {
    if (layers.empty() || layers.size() > max_layers || selected >= layers.size())
        throw std::invalid_argument("Invalid replacement layer set");
    std::size_t raster_count = 0;
    for (const auto& layer : layers)
        if (layer.kind_ == LayerKind::Raster) ++raster_count;
    validate_raster_count(raster_count);
    std::size_t mask_blocks=0;
    for (auto& layer : layers) {
        if (layer.canvas_width_!=width_ || layer.canvas_height_!=height_)
            throw std::invalid_argument("Replacement layer canvas mismatch");
        if (layer.coverage_mask_) {
            const auto count=layer.coverage_mask_->storage_blocks();
            if (count>layer_mask_block_limit-mask_blocks) throw std::length_error("Layer mask storage budget exceeded");
            mask_blocks+=count;
        }
        if (layer.kind_ == LayerKind::Raster &&
            (!layer.image_ || layer.image_->width() != width_ || layer.image_->height() != height_))
            throw std::invalid_argument("Replacement raster layer has wrong dimensions");
    }
    std::vector<LayerFolderPath> folders;for (const auto& layer:layers) folders.push_back(layer.folder_path_);
    validate_layer_folders(folders);
    layers_ = std::move(layers);
    selected_ = selected;
    rebalance_raster_caches();
}

// Validate that each raster layer can retain at least one decoded tile.
void Document::validate_raster_count(std::size_t count) const {
    if (count > raster_cache_budget_bytes_ / sizeof(Tile))
        throw std::invalid_argument("Raster layer count exceeds decoded-tile budget");
}

// Divide the budget evenly; unused shares cost no allocation or paging.
void Document::rebalance_raster_caches() {
    std::size_t count = 0;
    for (const auto& layer : layers_)
        if (layer.kind_ == LayerKind::Raster) ++count;
    if (count == 0) return;
    const std::size_t tile_count = raster_cache_budget_bytes_ / sizeof(Tile);
    validate_raster_count(count);
    const std::size_t share = tile_count / count;
    std::size_t extra = tile_count % count;
    for (auto& layer : layers_) {
        if (layer.kind_ != LayerKind::Raster) continue;
        const std::size_t allowed = share + static_cast<std::size_t>(extra != 0);
        if (extra != 0) --extra;
        layer.image_->set_cache_byte_limit(allowed * sizeof(Tile));
    }
}

// Apply a checked aggregate allowance to all raster layers in the document.
void Document::set_raster_cache_budget_bytes(std::size_t bytes) {
    if (bytes < sizeof(Tile)) throw std::invalid_argument("Cache budget is too small");
    const auto previous = raster_cache_budget_bytes_;
    raster_cache_budget_bytes_ = bytes;
    try { rebalance_raster_caches(); }
    catch (...) { raster_cache_budget_bytes_ = previous; throw; }
}

// Sum the tile capacity bounds, excluding undo, display and codec buffers.
std::size_t Document::raster_cache_allowance_bytes() const noexcept {
    std::size_t total = 0;
    for (const auto& layer : layers_) {
        if (layer.kind_ != LayerKind::Raster) continue;
        const auto bytes = layer.image_->resident_byte_limit();
        if (bytes > std::numeric_limits<std::size_t>::max() - total)
            return std::numeric_limits<std::size_t>::max();
        total += bytes;
    }
    return total;
}

namespace {
// Gather the raw layer over the clipped dependency halo, then evaluate the whole ordered stack.
[[nodiscard]] std::vector<Pixel> spatial_layer_pixels(Layer& layer,Rect requested,int width,int height,int halo) {
    const auto region=clip_rect({requested.x-halo,requested.y-halo,requested.w+2*halo,requested.h+2*halo},width,height);
    std::vector<Pixel> pixels(spatial_area_size(region));bool any_source=false;
    // Convert a canvas coordinate into the owned row-major halo buffer.
    const auto index=[&](int x,int y) {return static_cast<std::size_t>(y-region.y)*static_cast<std::size_t>(region.w)+static_cast<std::size_t>(x-region.x);};
    if (layer.kind()==LayerKind::Raster) {
        auto& image=layer.image();
        for (int ty=region.y/tile_side;ty<=(region.y+region.h-1)/tile_side;++ty)
            for (int tx=region.x/tile_side;tx<=(region.x+region.w-1)/tile_side;++tx) {
                if (!image.has_written_tile(tx,ty)) continue;
                any_source=true;const auto& tile=image.tile(tx,ty);
                const auto part=intersect_mask_rect(region,{tx*tile_side,ty*tile_side,tile_side,tile_side});
                for (int y=part.y;y<part.y+part.h;++y)
                    std::copy_n(tile.data()+static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(part.x%tile_side),part.w,pixels.data()+index(part.x,y));
            }
    } else {
        // A layer halo can enlarge the source beyond one tile. Partition it so
        // nested object halos never exceed the existing per-buffer resource limit.
        for (const auto& shape:layer.graphics()) {
            if (!shape.visible) continue;
            const int object_halo=object_spatial_halo(shape);
            const auto part=intersect_mask_rect(region,object_render_bounds(shape,object_halo));
            if (!part.w || !part.h) continue;
            any_source=true;
            for (int y=part.y;y<part.y+part.h;y+=tile_side) for (int x=part.x;x<part.x+part.w;x+=tile_side) {
                const Rect chunk{x,y,std::min(tile_side,part.x+part.w-x),std::min(tile_side,part.y+part.h-y)};
                composite_graphic_region(shape,chunk,std::span<Pixel>(pixels).subspan(index(x,y)),static_cast<std::size_t>(region.w),object_halo);
            }
        }
    }
    std::vector<Pixel> result(static_cast<std::size_t>(requested.w)*static_cast<std::size_t>(requested.h));
    if (!any_source) return result;
    apply_spatial_stack(pixels,region,layer.live_effects());
    for (int y=0;y<requested.h;++y)
        std::copy_n(pixels.data()+index(requested.x,requested.y+y),requested.w,result.data()+static_cast<std::size_t>(y)*static_cast<std::size_t>(requested.w));
    return result;
}
} // namespace

// Composite one image-space pixel through all visible raster and vector layers.
Pixel Document::pixel(int x, int y) {
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return 0;
    Pixel result = x>=canvas_.x && y>=canvas_.y && x<canvas_.x+canvas_.w && y<canvas_.y+canvas_.h?canvas_color_:0;
    for (auto& layer : layers_) {
        if (!layer.visible_ || layer.opacity_ == 0) continue;
        const unsigned coverage=layer.coverage_mask_?layer.coverage_mask_->at(x,y):255U;
        if (coverage==0U) continue;
        const int halo=active_spatial_halo(layer.live_effects_);
        if (halo) {
            const auto p=spatial_layer_pixels(layer,{x,y,1,1},width_,height_,halo).front();
            result=blend_layer_pixel(layer_alpha(p,layer.opacity_,coverage),result,layer.blend_mode_);
        } else if (layer.kind_ == LayerKind::Raster) {
            result = blend_layer_pixel(layer_alpha(apply_live_effects(layer.image().pixel(x,y),layer.live_effects_),layer.opacity_,coverage),result,layer.blend_mode_);
        } else {
            Pixel over = 0;
            for (const auto& shape : layer.graphics_)
                over = composite_graphic(shape,x,y,over);
            result = blend_layer_pixel(layer_alpha(apply_live_effects(over,layer.live_effects_),layer.opacity_,coverage),result,layer.blend_mode_);
        }
    }
    return result;
}

// Render one composite tile using sequential accesses and clipped vector bounds.
void Document::render_tile(int tile_x, int tile_y, Tile& output) {
    if (tile_x < 0 || tile_y < 0 || tile_x >= (width_ + tile_side - 1) / tile_side ||
        tile_y >= (height_ + tile_side - 1) / tile_side)
        throw std::out_of_range("Composite tile outside document");
    output.fill(0);
    const int tile_left = tile_x * tile_side, tile_top = tile_y * tile_side;
    const int columns = std::min(tile_side, width_ - tile_left);
    const int rows = std::min(tile_side, height_ - tile_top);
    if (canvas_color_) {
        const auto area=intersect_mask_rect({tile_left,tile_top,columns,rows},canvas_);
        for (int y=area.y;area.w>0 && y<area.y+area.h;++y)
            std::fill_n(output.begin()+static_cast<std::ptrdiff_t>((y-tile_top)*tile_side+area.x-tile_left),area.w,canvas_color_);
    }
    std::unique_ptr<Tile> vector_scratch;
    for (auto& layer : layers_) {
        if (!layer.visible_ || layer.opacity_ == 0) continue;
        const auto* mask=layer.coverage_mask_.get();
        const auto* block=mask && !mask->rectangular()?mask->coverage_tile(tile_x,tile_y):nullptr;
        if (mask && !mask->rectangular() && !block) continue;
        Rect area{tile_left,tile_top,columns,rows};
        if (mask && mask->rectangular()) area=intersect_mask_rect(area,mask->bounds());
        if (area.w==0 || area.h==0) continue;
        const int halo=active_spatial_halo(layer.live_effects_);
        if (halo) {
            const auto effected=spatial_layer_pixels(layer,area,width_,height_,halo);
            for (int y=0;y<area.h;++y) for (int x=0;x<area.w;++x) {
                const auto index=static_cast<std::size_t>(area.y-tile_top+y)*tile_side+static_cast<std::size_t>(area.x-tile_left+x);
                const unsigned coverage=block?(*block)[index]:255U;
                if (coverage) output[index]=blend_layer_pixel(layer_alpha(effected[static_cast<std::size_t>(y)*static_cast<std::size_t>(area.w)+static_cast<std::size_t>(x)],layer.opacity_,coverage),output[index],layer.blend_mode_);
            }
            continue;
        }
        // Dispatch once per layer/tile; the no-effect path has no per-pixel effect branch.
        const auto compose_tile=[&]<bool WithEffects>(const Tile& original) {
            for (int y = area.y-tile_top; y < area.y-tile_top+area.h; ++y) {
                const auto offset = static_cast<std::size_t>(y) * tile_side;
                for (int x = area.x-tile_left; x < area.x-tile_left+area.w; ++x) {
                    const auto index = offset + static_cast<std::size_t>(x);
                    const unsigned coverage=block?(*block)[index]:255U;
                    if (!coverage) continue;
                    Pixel source=original[index];
                    if constexpr (WithEffects) source=apply_live_effects(source,layer.live_effects_);
                    output[index]=blend_layer_pixel(layer_alpha(source,layer.opacity_,coverage),output[index],layer.blend_mode_);
                }
            }
        };
        const Tile* original=nullptr;
        if (layer.kind_ == LayerKind::Raster) {
            // An unallocated transparent tile cannot affect the current composite.
            if (!layer.image().has_written_tile(tile_x, tile_y)) continue;
            original=&layer.image().tile(tile_x, tile_y);
        } else {
            // Skip empty or spatially disjoint layers without touching a pixel buffer.
            bool overlaps = false;
            const Rect tile_region{tile_left,tile_top,columns,rows};
            for (const auto& shape : layer.graphics_) {
                const int object_halo=object_spatial_halo(shape);
                const auto part=intersect_mask_rect(tile_region,object_render_bounds(shape,object_halo));
                if (!part.w || !part.h || !shape.visible) continue;
                if (!overlaps) {
                    if (!vector_scratch) vector_scratch = std::make_unique<Tile>();
                    vector_scratch->fill(0);
                    overlaps = true;
                }
                composite_graphic_region(shape,tile_region,*vector_scratch,tile_side,object_halo);
            }
            if (!overlaps) continue;
            original=vector_scratch.get();
        }
        if (has_live_effects(layer.live_effects_)) compose_tile.template operator()<true>(*original);
        else compose_tile.template operator()<false>(*original);
    }
}

// Export only occupied image tiles, avoiding a scan of enormous blank canvases.
TiledImage Document::flatten() {
    TiledImage result(width_, height_);
    // Collect tile IDs in contiguous storage, periodically removing duplicates.
    // The staging bound also limits memory for 64 identical fully occupied layers.
    std::vector<std::size_t> candidate;
    candidate.reserve(1024U);
    constexpr std::size_t staging_limit = 262'144U;
    const auto deduplicate = [&candidate]() {
        std::sort(candidate.begin(), candidate.end());
        candidate.erase(std::unique(candidate.begin(), candidate.end()), candidate.end());
    };
    const auto append = [&candidate, &deduplicate](std::size_t id) {
        candidate.push_back(id);
        if (candidate.size() >= staging_limit) deduplicate();
    };
    const int columns = result.tile_columns();
    if (canvas_color_) {
        for (int y=canvas_.y/tile_side;y<=(canvas_.y+canvas_.h-1)/tile_side;++y)
            for (int x=canvas_.x/tile_side;x<=(canvas_.x+canvas_.w-1)/tile_side;++x)
                append(static_cast<std::size_t>(y)*static_cast<std::size_t>(columns)+static_cast<std::size_t>(x));
    }
    for (auto& layer : layers_) {
        if (!layer.visible_ || layer.opacity_ == 0) continue;
        const int halo=active_spatial_halo(layer.live_effects_);
        if (layer.kind_ == LayerKind::Raster) {
            for (const auto tile : layer.image().written_tiles()) {
                if (!halo) {append(static_cast<std::size_t>(tile.y)*static_cast<std::size_t>(columns)+static_cast<std::size_t>(tile.x));continue;}
                const auto region=clip_rect({tile.x*tile_side-halo,tile.y*tile_side-halo,tile_side+2*halo,tile_side+2*halo},width_,height_);
                if (!region.w || !region.h) continue;
                for (int y=region.y/tile_side;y<=(region.y+region.h-1)/tile_side;++y)
                    for (int x=region.x/tile_side;x<=(region.x+region.w-1)/tile_side;++x)
                        append(static_cast<std::size_t>(y)*static_cast<std::size_t>(columns)+static_cast<std::size_t>(x));
            }
        } else {
            for (const auto& shape : layer.graphics_) {
                const std::int64_t padding = static_cast<std::int64_t>(shape.stroke_width) + 1 + halo + object_spatial_halo(shape);
                const std::int64_t left = std::clamp<std::int64_t>(static_cast<std::int64_t>(shape.bounds.x) - padding, 0, width_);
                const std::int64_t top = std::clamp<std::int64_t>(static_cast<std::int64_t>(shape.bounds.y) - padding, 0, height_);
                const std::int64_t right = std::clamp<std::int64_t>(static_cast<std::int64_t>(shape.bounds.x) + shape.bounds.w + padding, 0, width_);
                const std::int64_t bottom = std::clamp<std::int64_t>(static_cast<std::int64_t>(shape.bounds.y) + shape.bounds.h + padding, 0, height_);
                if (left >= right || top >= bottom) continue;
                for (auto y = top / tile_side; y < (bottom + tile_side - 1) / tile_side; ++y)
                    for (auto x = left / tile_side; x < (right + tile_side - 1) / tile_side; ++x)
                        append(static_cast<std::size_t>(y) * static_cast<std::size_t>(columns) +
                               static_cast<std::size_t>(x));
            }
        }
    }
    deduplicate();
    auto composite = std::make_unique<Tile>();
    for (const auto id : candidate) {
        const int tx = static_cast<int>(id % static_cast<std::size_t>(columns));
        const int ty = static_cast<int>(id / static_cast<std::size_t>(columns));
        render_tile(tx, ty, *composite);
        if (std::any_of(composite->begin(), composite->end(), [](Pixel p) { return p != 0; }))
            result.write_tile(tx, ty, *composite);
    }
    return result;
}

// Select the topmost visible vector object at an exact image pixel.
std::optional<std::size_t> Document::hit_graphic(int x, int y) {
    auto& active = active_layer();
    if (!active.visible() || active.kind() != LayerKind::Vector) return std::nullopt;
    for (std::size_t n = active.graphics_.size(); n > 0; --n) {
        if (!active.graphics_[n-1U].locked && (graphic_pixel(active.graphics_[n - 1], x, y) >> 24U) != 0) return n - 1;
    }
    return std::nullopt;
}

} // namespace cs
