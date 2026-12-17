#pragma once

#include "raster.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace cs {

// Stable semantic generator identifiers; zero denotes ordinary editable paths.
enum class ParametricKind : std::uint8_t { None, Rectangle, Ellipse, Polygon, Star, Ring, Arrow, Trapezoid, Cross, Chamfer };
// Display names distinguish generator identity from geometric resemblance.
[[nodiscard]] inline const char* parametric_name(ParametricKind kind) noexcept {
    switch (kind) {
        case ParametricKind::Rectangle:return "Rectangle";
        case ParametricKind::Ellipse:return "Ellipse";
        case ParametricKind::Polygon:return "Regular polygon";
        case ParametricKind::Star:return "Radial star";
        case ParametricKind::Ring:return "Elliptical ring";
        case ParametricKind::Arrow:return "Arrow";
        case ParametricKind::Trapezoid:return "Trapezoid";
        case ParametricKind::Cross:return "Cross";
        case ParametricKind::Chamfer:return "Chamfered rectangle";
        default:return "Ordinary path";
    }
}

// Store finite image-space coordinates; the pixel center is (x+0.5,y+0.5).
struct VectorPoint { double x=0, y=0;
    // Compare exact stored coordinates, not rounded pixel positions.
    bool operator==(const VectorPoint&) const=default;
};
// One contour: polyline or chained cubics (start followed by control/control/end triples).
struct VectorContour { bool cubic=false, closed=false; std::vector<VectorPoint> nodes; };
// A column-vector affine map, in SVG matrix coefficient order.
struct VectorAffine { double a=1,b=0,c=0,d=1,e=0,f=0;
    // Compare all stored transform coefficients exactly.
    bool operator==(const VectorAffine&) const=default;
};
inline constexpr std::size_t vector_node_limit=8192, vector_sample_limit=65536, vector_contour_limit=1024;
// Allow up to 360 polygon sides or outer star points.
inline constexpr unsigned radial_point_limit=360;
inline constexpr double vector_coordinate_limit=200000.0;
inline constexpr double vector_flatness=0.125;

// Check the domain before converting coordinates or allocating sampled geometry.
[[nodiscard]] inline bool valid_vector_point(VectorPoint p) noexcept {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::abs(p.x)<=vector_coordinate_limit && std::abs(p.y)<=vector_coordinate_limit;
}
// Reject nonfinite or practically singular affine maps, using relative determinant scale.
inline void validate_affine(VectorAffine m) {
    const double scale=std::max({std::abs(m.a),std::abs(m.b),std::abs(m.c),std::abs(m.d)});
    if (!std::isfinite(scale) || scale<1e-8 || scale>10000.0 || !std::isfinite(m.e) || !std::isfinite(m.f) ||
        std::abs(m.e)>400000.0 || std::abs(m.f)>400000.0 ||
        !std::isfinite(m.a) || !std::isfinite(m.b) || !std::isfinite(m.c) || !std::isfinite(m.d) ||
        std::abs(m.a*m.d-m.b*m.c)<1e-10*scale*scale) throw std::invalid_argument("Invalid or singular affine transform");
}
// Apply an affine map without rounding editable geometry to integer pixels.
[[nodiscard]] inline VectorPoint affine_point(VectorAffine m,VectorPoint p) {
    const VectorPoint q{m.a*p.x+m.c*p.y+m.e,m.b*p.x+m.d*p.y+m.f};
    if (!valid_vector_point(q)) throw std::invalid_argument("Transformed vector exceeds coordinate budget");
    return q;
}
// Recognize a point on a closed axis-aligned segment without geometric tolerance.
[[nodiscard]] inline bool axis_between(VectorPoint a,VectorPoint p,VectorPoint b) noexcept {
    return (a.x==b.x && p.x==a.x && p.y>=std::min(a.y,b.y) && p.y<=std::max(a.y,b.y)) ||
           (a.y==b.y && p.y==a.y && p.x>=std::min(a.x,b.x) && p.x<=std::max(a.x,b.x));
}
// Check the canonical controls for a monotone rectilinear contour, including closure.
[[nodiscard]] inline bool rectilinear_contour(const VectorContour& c) noexcept {
    if (!c.closed || c.nodes.size()<(c.cubic?4U:3U)) return false;
    const std::size_t stride=c.cubic?3U:1U;
    if ((c.nodes.size()-1U)%stride) return false;
    for (std::size_t i=stride;i<c.nodes.size();i+=stride) {
        const auto a=c.nodes[i-stride],b=c.nodes[i];
        if (!axis_between(a,a,b) || (c.cubic && (!axis_between(a,c.nodes[i-2U],b) || !axis_between(c.nodes[i-2U],c.nodes[i-1U],b)))) return false;
    }
    return axis_between(c.nodes.back(),c.nodes.back(),c.nodes.front());
}
// Calculate squared distance to a bounded segment, including zero-length segments.
[[nodiscard]] inline double segment_distance2(VectorPoint p,VectorPoint a,VectorPoint b) noexcept {
    const double dx=b.x-a.x,dy=b.y-a.y,px=p.x-a.x,py=p.y-a.y;
    const double n=dx*dx+dy*dy;
    const double t=n==0.0?0.0:std::clamp((px*dx+py*dy)/n,0.0,1.0);
    const double u=px-t*dx,v=py-t*dy;
    return u*u+v*v;
}
// Midpoint subdivision preserves the cubic's control hull.
[[nodiscard]] inline VectorPoint vector_mid(VectorPoint a,VectorPoint b) noexcept {return {(a.x+b.x)*0.5,(a.y+b.y)*0.5};}
// Append a chord only when its two inner controls are within the flatness bound.
inline void flatten_cubic(VectorPoint a,VectorPoint b,VectorPoint c,VectorPoint d,
                          std::vector<VectorPoint>& out,std::size_t& total,unsigned depth=0) {
    constexpr double tolerance2=vector_flatness*vector_flatness;
    if (segment_distance2(b,a,d)<=tolerance2 && segment_distance2(c,a,d)<=tolerance2) {
        if (total>=vector_sample_limit) throw std::length_error("Vector tessellation budget exceeded");
        out.push_back(d);++total;return;
    }
    if (depth>=20U) throw std::length_error("Vector subdivision budget exceeded");
    const auto ab=vector_mid(a,b),bc=vector_mid(b,c),cd=vector_mid(c,d);
    const auto abc=vector_mid(ab,bc),bcd=vector_mid(bc,cd),m=vector_mid(abc,bcd);
    flatten_cubic(a,ab,abc,m,out,total,depth+1U);
    flatten_cubic(m,bcd,cd,d,out,total,depth+1U);
}
struct StrokeLineage;
// Immutable canonical controls plus a bounded derived polygonal sampling cache.
class VectorGeometry {
public:
    // Validate all controls and build the cache once, before publication.
    explicit VectorGeometry(std::vector<VectorContour> contours,bool nonzero=false):contours_(std::move(contours)),nonzero_(nonzero) {
        if (contours_.empty() || contours_.size()>vector_contour_limit) throw std::invalid_argument("Invalid contour count");
        double l=vector_coordinate_limit,t=l,r=-l,b=-l;
        samples_.reserve(contours_.size());
        sample_bounds_.reserve(contours_.size());
        arc_lengths_.reserve(contours_.size());
        for (const auto& c:contours_) {
            const auto n=c.nodes.size();
            if (n<2 || (c.closed && !c.cubic && n<3) || (c.cubic && (n<4 || (n-1U)%3U!=0U)) || n>vector_node_limit-node_count_)
                throw std::invalid_argument("Invalid vector contour nodes");
            node_count_+=n;
            for (const auto p:c.nodes) {
                if (!valid_vector_point(p)) throw std::invalid_argument("Invalid vector control coordinate");
                l=std::min(l,p.x);t=std::min(t,p.y);r=std::max(r,p.x);b=std::max(b,p.y);
            }
            auto& line=samples_.emplace_back();
            if (sample_count_>=vector_sample_limit) throw std::length_error("Vector tessellation budget exceeded");
            if (c.cubic) {
                line.push_back(c.nodes.front());++sample_count_;
                for (std::size_t i=1;i<n;i+=3U) flatten_cubic(c.nodes[i-1U],c.nodes[i],c.nodes[i+1U],c.nodes[i+2U],line,sample_count_);
            } else {
                if (n>vector_sample_limit-sample_count_) throw std::length_error("Vector tessellation budget exceeded");
                line=c.nodes;sample_count_+=n;
            }
            SampleBounds box{line.front().x,line.front().y,line.front().x,line.front().y};
            for (const auto p:line) {box.l=std::min(box.l,p.x);box.t=std::min(box.t,p.y);box.r=std::max(box.r,p.x);box.b=std::max(box.b,p.y);}
            sample_bounds_.push_back(box);
            // Prefix arc lengths include the closing segment, and are reused by all stroke samples.
            auto& arc=arc_lengths_.emplace_back();arc.reserve(line.size()+(c.closed?1U:0U));arc.push_back(0.0);
            for (std::size_t i=1;i<line.size();++i) arc.push_back(arc.back()+std::hypot(line[i].x-line[i-1U].x,line[i].y-line[i-1U].y));
            if (c.closed) arc.push_back(arc.back()+std::hypot(line.front().x-line.back().x,line.front().y-line.back().y));
        }
        const int x=static_cast<int>(std::floor(l)),y=static_cast<int>(std::floor(t));
        bounds_={x,y,std::max(1,static_cast<int>(std::ceil(r))-x),std::max(1,static_cast<int>(std::ceil(b))-y)};
        if (bounds_.w>200000 || bounds_.h>200000) throw std::length_error("Vector extent exceeds budget");
    }
    // Borrow original editable contours.
    [[nodiscard]] const std::vector<VectorContour>& contours() const noexcept {return contours_;}
    // Borrow tessellated contours, in identical order.
    [[nodiscard]] const std::vector<std::vector<VectorPoint>>& samples() const noexcept {return samples_;}
    // Borrow prefix lengths, including the closing edge for closed contours.
    [[nodiscard]] const std::vector<std::vector<double>>& arc_lengths() const noexcept {return arc_lengths_;}
    // Return conservative control-hull bounds.
    [[nodiscard]] Rect bounds() const noexcept {return bounds_;}
    // Report canonical point count for aggregate limits.
    [[nodiscard]] std::size_t node_count() const noexcept {return node_count_;}
    // Report cached point count for aggregate limits.
    [[nodiscard]] std::size_t sample_count() const noexcept {return sample_count_;}
    // Identify the winding rule used for fill membership and export.
    [[nodiscard]] bool nonzero() const noexcept {return nonzero_;}
    // Borrow optional immutable source-stroke coordinates retained by Knife.
    [[nodiscard]] const std::shared_ptr<const StrokeLineage>& stroke_lineage() const noexcept {return lineage_;}
    // Identify the explicitly assigned generator, never an inferred geometric type.
    [[nodiscard]] ParametricKind parametric_kind() const noexcept {return parametric_kind_;}
    // True when every contour has a closed fill boundary.
    [[nodiscard]] bool all_closed() const noexcept {
        for (const auto& c:contours_) if (!c.closed) return false;
        return true;
    }
    // Even-odd fill membership, with a half-open crossing rule at vertices.
    [[nodiscard]] bool contains(VectorPoint p) const noexcept {
        if (p.x<bounds_.x || p.y<bounds_.y || p.x>=static_cast<double>(bounds_.x)+bounds_.w || p.y>=static_cast<double>(bounds_.y)+bounds_.h) return false;
        int winding=0;
        bool odd=false;
        for (std::size_t k=0;k<contours_.size();++k) {
            if (!contours_[k].closed) continue;
            const auto& box=sample_bounds_[k];
            if (p.x<box.l || p.x>=box.r || p.y<box.t || p.y>=box.b) continue;
            const auto& v=samples_[k];
            for (std::size_t i=0,j=v.size()-1U;i<v.size();j=i++) {
                const auto a=v[j],b=v[i];
                if ((a.y>p.y)!=(b.y>p.y) && p.x<a.x+(p.y-a.y)*(b.x-a.x)/(b.y-a.y)) {
                    odd=!odd;winding+=b.y>a.y?1:-1;
                }
            }
        }
        return nonzero_?winding!=0:odd;
    }
    // Test a dashed centerline. The nearest periodic intervals suffice per segment.
    [[nodiscard]] bool patterned_stroke_contains(VectorPoint p,double width,double on,double off) const noexcept {
        if (!std::isfinite(width) || !std::isfinite(on) || !std::isfinite(off) || width<=0.0 || on<=0.0 || off<=0.0 || !std::isfinite(on+off)) return false;
        const double r=width*0.5,r2=r*r,period=on+off;
        for (std::size_t k=0;k<samples_.size();++k) {
            const auto& box=sample_bounds_[k];
            if (p.x<box.l-r || p.x>box.r+r || p.y<box.t-r || p.y>box.b+r) continue;
            const auto& v=samples_[k];const auto& lengths=arc_lengths_[k];
            const std::size_t segments=v.size()-1U+(contours_[k].closed?1U:0U);
            for (std::size_t i=0;i<segments;++i) {
                const auto a=v[i],b=v[(i+1U)%v.size()];const double dx=b.x-a.x,dy=b.y-a.y,arc=lengths[i],len=std::hypot(dx,dy);
                if (len==0.0) continue;
                if (p.x>=std::min(a.x,b.x)-r && p.x<=std::max(a.x,b.x)+r && p.y>=std::min(a.y,b.y)-r && p.y<=std::max(a.y,b.y)+r) {
                    const double ux=dx/len,uy=dy/len;
                    const double along=std::clamp((p.x-a.x)*ux+(p.y-a.y)*uy,0.0,len);
                    const double cycle=std::floor((arc+along)/period);
                    for (int j=-1;j<=1;++j) {
                        const double start=(cycle+j)*period;
                        if (start<0.0) continue;
                        const double l=std::max(0.0,start-arc),h=std::min(len,start+on-arc);
                        if (l>h) continue;
                        const double t=std::clamp(along,l,h),ex=p.x-a.x-t*ux,ey=p.y-a.y-t*uy;
                        if (ex*ex+ey*ey<=r2) return true;
                    }
                }
            }
        }
        return false;
    }
    // Test a round-joined, round-capped stroke against the sampled centerline.
    [[nodiscard]] bool stroke_contains(VectorPoint p,double width) const noexcept {
        const double r=width*0.5,r2=r*r;
        for (std::size_t k=0;k<samples_.size();++k) {
            const auto& box=sample_bounds_[k];
            if (p.x<box.l-r || p.x>box.r+r || p.y<box.t-r || p.y>box.b+r) continue;
            const auto& v=samples_[k];
            for (std::size_t i=1;i<v.size();++i) if (segment_distance2(p,v[i-1U],v[i])<=r2) return true;
            if (contours_[k].closed && segment_distance2(p,v.back(),v.front())<=r2) return true;
        }
        return false;
    }
    // Return squared distance to the closest sampled boundary, capped at the supplied radius squared.
    [[nodiscard]] double boundary_distance2(VectorPoint p,double limit) const noexcept {
        double best=limit;
        for (std::size_t k=0;k<samples_.size();++k) {
            const auto& box=sample_bounds_[k];const double dx=std::max({box.l-p.x,0.0,p.x-box.r}),dy=std::max({box.t-p.y,0.0,p.y-box.b});
            if (dx*dx+dy*dy>=best) continue;
            const auto& v=samples_[k];
            for (std::size_t i=1;i<v.size();++i) best=std::min(best,segment_distance2(p,v[i-1U],v[i]));
            if (contours_[k].closed) best=std::min(best,segment_distance2(p,v.back(),v.front()));
            if (best==0.0) return 0.0;
        }
        return best;
    }
private:
    // Bound a sampled contour for conservative rejection of remote queries.
    struct SampleBounds {double l,t,r,b;};
    std::vector<SampleBounds> sample_bounds_;
    std::vector<VectorContour> contours_;
    std::vector<std::vector<VectorPoint>> samples_;
    std::vector<std::vector<double>> arc_lengths_;
    Rect bounds_{};
    std::size_t node_count_=0,sample_count_=0;
    bool nonzero_=false;
    ParametricKind parametric_kind_=ParametricKind::None;
    std::shared_ptr<const StrokeLineage> lineage_;
    // Only the validated lineage factory attaches stroke provenance.
    friend std::shared_ptr<const VectorGeometry> with_stroke_lineage(const VectorGeometry&,StrokeLineage);
    // Only the canonical shape validator may attach an identity before publication.
    friend std::shared_ptr<const VectorGeometry> make_parametric_geometry(std::vector<VectorContour>,bool,ParametricKind);
};
using VectorGeometryPtr=std::shared_ptr<const VectorGeometry>;

// Build immutable path data with validated resource limits.
[[nodiscard]] inline VectorGeometryPtr make_vector_geometry(std::vector<VectorContour> contours,bool nonzero=false) {
    return std::make_shared<const VectorGeometry>(std::move(contours),nonzero);
}
// Construct and validate canonical generator controls before assigning their identity.
[[nodiscard]] VectorGeometryPtr make_parametric_geometry(std::vector<VectorContour> contours,bool nonzero,ParametricKind kind);
// Discard only semantic identity, retaining all original controls and the fill rule.
[[nodiscard]] inline VectorGeometryPtr ordinary_geometry(VectorGeometryPtr geometry) {
    if (!geometry || geometry->parametric_kind()==ParametricKind::None) return geometry;
    return make_vector_geometry(geometry->contours(),geometry->nonzero());
}
// Map all controls once; preserve identity only for a valid affine generator image.
[[nodiscard]] inline VectorGeometryPtr transform_geometry(const VectorGeometry& geometry,VectorAffine m,bool preserve_identity=true) {
    validate_affine(m);auto contours=geometry.contours();
    for (auto& c:contours) for (auto& p:c.nodes) p=affine_point(m,p);
    if (preserve_identity && geometry.parametric_kind()!=ParametricKind::None)
        return make_parametric_geometry(std::move(contours),geometry.nonzero(),geometry.parametric_kind());
    return make_vector_geometry(std::move(contours),geometry.nonzero());
}
// Compose outer(inner(p)) in canonical coefficient order.
[[nodiscard]] inline VectorAffine compose_affine(VectorAffine outer,VectorAffine inner) {
    validate_affine(outer);validate_affine(inner);
    VectorAffine result{outer.a*inner.a+outer.c*inner.b,outer.b*inner.a+outer.d*inner.b,
        outer.a*inner.c+outer.c*inner.d,outer.b*inner.c+outer.d*inner.d,
        outer.a*inner.e+outer.c*inner.f+outer.e,outer.b*inner.e+outer.d*inner.f+outer.f};
    validate_affine(result);return result;
}
// Convert a Win32-style outline stream to canonical cubic contours. The encoding is
// 6=move, 2=line, 4=cubic (three consecutive points), bit 0=close.
[[nodiscard]] inline VectorGeometryPtr decode_font_outline(std::span<const VectorPoint> points,std::span<const std::uint8_t> verbs) {
    if (points.empty() || points.size()!=verbs.size() || points.size()>vector_node_limit) throw std::invalid_argument("Invalid font outline packet");
    std::vector<VectorContour> contours;VectorContour current;current.cubic=true;current.closed=true;
    std::size_t total=0;
    // Finalize a disjoint closed glyph contour and enforce aggregate limits.
    const auto finish=[&]() {
        if (current.nodes.empty()) return;
        if (current.nodes.size()<4U || contours.size()>=vector_contour_limit) throw std::invalid_argument("Invalid font figure");
        contours.push_back(std::move(current));current=VectorContour{true,true,{}};
    };
    for (std::size_t i=0;i<points.size();) {
        const unsigned v=verbs[i],kind=v&~1U;
        if (!valid_vector_point(points[i])) throw std::invalid_argument("Invalid font coordinate");
        if (kind==6U && v==6U) {
            finish();if (++total>vector_node_limit) throw std::length_error("Font outline exceeds point budget");
            current.nodes.push_back(points[i]);++i;continue;
        }
        if (current.nodes.empty() || total>vector_node_limit-3U) throw std::invalid_argument("Invalid font path sequence or budget");
        if (kind==2U) {
            const auto a=current.nodes.back(),b=points[i];
            current.nodes.push_back({(2*a.x+b.x)/3,(2*a.y+b.y)/3});current.nodes.push_back({(a.x+2*b.x)/3,(a.y+2*b.y)/3});current.nodes.push_back(b);
            ++i;total+=3U;if (v&1U) finish();
        } else if (kind==4U && v==4U && points.size()-i>=3U && verbs[i+1U]==4U && (verbs[i+2U]==4U || verbs[i+2U]==5U)) {
            if (!valid_vector_point(points[i+1U]) || !valid_vector_point(points[i+2U])) throw std::invalid_argument("Invalid font control");
            current.nodes.insert(current.nodes.end(),points.begin()+static_cast<std::ptrdiff_t>(i),points.begin()+static_cast<std::ptrdiff_t>(i+3U));
            const bool close=(verbs[i+2U]&1U)!=0U;i+=3U;total+=3U;if (close) finish();
        } else throw std::invalid_argument("Invalid outline vertex type");
    }
    finish();return make_vector_geometry(std::move(contours),true);
}
// A regular polygon inscribed in the selected ellipse (regular for a square box).
[[nodiscard]] inline VectorGeometryPtr polygon_geometry(Rect r,unsigned sides,bool identified=false) {
    if (r.w<1 || r.h<1 || sides<3U || sides>radial_point_limit) throw std::invalid_argument("Invalid polygon dimensions or sides");
    VectorContour c; c.closed=true;c.nodes.reserve(sides);
    for (unsigned i=0;i<sides;++i) {
        const double a=-std::numbers::pi/2.0+2.0*std::numbers::pi*i/sides;
        c.nodes.push_back({r.x+r.w*(0.5+0.5*std::cos(a)),r.y+r.h*(0.5+0.5*std::sin(a))});
    }
    return identified?make_parametric_geometry({std::move(c)},false,ParametricKind::Polygon):make_vector_geometry({std::move(c)});
}
// Construct a rectangle or a cubic rounded rectangle; corner radius is clamped.
[[nodiscard]] inline VectorGeometryPtr rounded_geometry(Rect r,double radius,bool identified=false) {
    if (r.w<1 || r.h<1 || !std::isfinite(radius) || radius<0.0) throw std::invalid_argument("Invalid rounded rectangle");
    const double l=r.x,t=r.y,right=l+r.w,bottom=t+r.h;
    const double q=std::min(radius,0.5*std::min(r.w,r.h));
    VectorContour c;c.closed=true;
    if (q==0) {c.nodes={{l,t},{right,t},{right,bottom},{l,bottom}};return identified?make_parametric_geometry({std::move(c)},false,ParametricKind::Rectangle):make_vector_geometry({std::move(c)});}
    c.cubic=true;constexpr double k=0.5522847498307936;
    c.nodes.push_back({l+q,t});
    // Append an exact straight segment encoded as a cubic.
    const auto line=[&c](VectorPoint p) {const auto a=c.nodes.back();c.nodes.push_back({(2*a.x+p.x)/3,(2*a.y+p.y)/3});c.nodes.push_back({(a.x+2*p.x)/3,(a.y+2*p.y)/3});c.nodes.push_back(p);};
    // Append one corner cubic using its two tangent controls.
    const auto arc=[&c](VectorPoint a,VectorPoint b,VectorPoint end) {c.nodes.push_back(a);c.nodes.push_back(b);c.nodes.push_back(end);};
    line({right-q,t});arc({right-q+k*q,t},{right,t+q-k*q},{right,t+q});
    line({right,bottom-q});arc({right,bottom-q+k*q},{right-q+k*q,bottom},{right-q,bottom});
    line({l+q,bottom});arc({l+q-k*q,bottom},{l,bottom-q+k*q},{l,bottom-q});
    line({l,t+q});arc({l,t+q-k*q},{l+q-k*q,t},{l+q,t});
    return identified?make_parametric_geometry({std::move(c)},false,ParametricKind::Rectangle):make_vector_geometry({std::move(c)});
}
// Construct an ellipse using four tangent-matched cubic arcs.
[[nodiscard]] inline VectorGeometryPtr ellipse_geometry(Rect r,bool identified=false) {
    if (r.w<1 || r.h<1) throw std::invalid_argument("Invalid ellipse dimensions");
    const double x=r.x+r.w/2.0,y=r.y+r.h/2.0,rx=r.w/2.0,ry=r.h/2.0,k=0.5522847498307936;
    VectorContour c;c.cubic=true;c.closed=true;
    c.nodes={{x+rx,y},{x+rx,y+k*ry},{x+k*rx,y+ry},{x,y+ry},{x-k*rx,y+ry},{x-rx,y+k*ry},{x-rx,y},
             {x-rx,y-k*ry},{x-k*rx,y-ry},{x,y-ry},{x+k*rx,y-ry},{x+rx,y-k*ry},{x+rx,y}};
    return identified?make_parametric_geometry({std::move(c)},false,ParametricKind::Ellipse):make_vector_geometry({std::move(c)});
}
} // namespace cs
