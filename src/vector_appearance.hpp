#pragma once

#include "vector_geometry.hpp"
#include "vector_pipe.hpp"
#include <limits>
#include <optional>
#include <utility>

namespace cs {
// Relative width at a normalized 16-bit arc-length position.
struct WidthStop {
    std::uint16_t position=0;double factor=1.0;
    // Compare canonical width profiles without tolerance.
    bool operator==(const WidthStop&) const=default;
};
inline constexpr std::size_t width_stop_limit=64;
// A repeating image pattern with a normalized-to-document affine transform.
struct TexturePattern {VectorTexturePtr image;VectorAffine transform;
    // Compare immutable texture identity and its exact mapping.
    bool operator==(const TexturePattern&) const=default;
};
// Check the pattern transform and payload once at model boundaries.
inline void validate_texture(const TexturePattern& t) {
    if (!t.image) throw std::invalid_argument("Missing vector texture");
    validate_affine(t.transform);
}
// Compare immutable texture sample values and mappings, independent of allocation identity.
[[nodiscard]] inline bool equal_texture_pattern(const std::optional<TexturePattern>& a,
        const std::optional<TexturePattern>& b) noexcept {
    if(!a||!b)return a.has_value()==b.has_value();
    if(a->transform!=b->transform)return false;
    if(a->image==b->image)return true;
    return a->image&&b->image&&a->image->width()==b->image->width()&&a->image->height()==b->image->height()&&
        std::ranges::equal(a->image->pixels(),b->image->pixels());
}
// Sample at a canvas pixel center through the inverse pattern transform.
[[nodiscard]] inline Pixel texture_pixel(const TexturePattern& t,VectorPoint p) noexcept {
    const auto m=t.transform;const double det=m.a*m.d-m.b*m.c,u=p.x-m.e,v=p.y-m.f;
    return t.image->sample((m.d*u-m.c*v)/det,(-m.b*u+m.a*v)/det);
}
// Apply independent alpha coverage to a straight-alpha sample without changing its RGB.
[[nodiscard]] inline Pixel alpha_coverage(Pixel p,double coverage) noexcept {
    const unsigned a=static_cast<unsigned>(std::lround((p>>24U)*std::clamp(coverage,0.0,1.0)));
    return a?((p&0x00ffffffU)|(a<<24U)):0U;
}
// Validate ordered width knots and the seam of a closed centerline.
inline void validate_width_profile(std::span<const WidthStop> stops,bool closed) {
    if (stops.empty()) return;
    if (stops.size()<2U || stops.size()>width_stop_limit || stops.front().position!=0U || stops.back().position!=65535U || (closed && stops.front().factor!=stops.back().factor)) throw std::invalid_argument("Invalid width profile endpoints");
    for (std::size_t i=0;i<stops.size();++i) if (!std::isfinite(stops[i].factor) || stops[i].factor<0.0 || stops[i].factor>1.0 || (i && stops[i-1U].position>=stops[i].position)) throw std::invalid_argument("Invalid width profile knot");
}
// Evaluate one piecewise-linear width factor; an absent profile is uniformly one.
[[nodiscard]] inline double width_factor(std::span<const WidthStop> stops,double position) noexcept {
    if (stops.empty()) return 1.0;
    // Find the upper knot without walking all earlier knots.
    const auto at=std::lower_bound(stops.begin(),stops.end(),position,[](const WidthStop& s,double p){return s.position<p;});
    if (at==stops.begin()) return at->factor;
    if (at==stops.end()) return stops.back().factor;
    const auto before=at-1;
    return std::lerp(before->factor,at->factor,(position-before->position)/(at->position-before->position));
}
// Maximum width-factor discrepancy permitted by the 16-bit position encoding.
inline constexpr double width_slice_error_limit=1.0/4096.0;
// Remap a width profile to a normalized subinterval of an open straight path.
// Reject quantized knots when their piecewise-linear error exceeds the budget.
[[nodiscard]] inline std::vector<WidthStop> slice_width_profile(std::span<const WidthStop> stops,double first,double last) {
    validate_width_profile(stops,false);
    if (!std::isfinite(first) || !std::isfinite(last) || first<0 || last>65535 || !(last>first))
        throw std::invalid_argument("Invalid width profile interval");
    if (stops.empty()) return {};
    if (first==0 && last==65535) return {stops.begin(),stops.end()};
    const double span=last-first;
    std::vector<WidthStop> result;result.reserve(stops.size());
    result.push_back({0,width_factor(stops,first)});
    for (const auto& stop:stops) {
        if (stop.position<=first || stop.position>=last) continue;
        const auto pos=static_cast<std::uint16_t>(std::lround((stop.position-first)/span*65535.0));
        if (pos<=result.back().position || pos>=65535U) throw std::invalid_argument("Knife width knots below storage resolution");
        result.push_back({pos,stop.factor});
    }
    result.push_back({65535,width_factor(stops,last)});
    validate_width_profile(result,false);
    // The difference is piecewise linear, so its maximum is at a union knot.
    const auto verify=[&](double source,double local) {
        if (std::abs(width_factor(stops,source)-width_factor(result,local))>width_slice_error_limit)
            throw std::invalid_argument("Knife width profile exceeds error budget");
    };
    for (const auto& stop:stops) if (stop.position>first && stop.position<last) verify(stop.position,(stop.position-first)/span*65535.0);
    for (const auto& stop:result) verify(std::lerp(first,last,stop.position/65535.0),stop.position);
    return result;
}
// A retained original chord endpoint, with its exact cumulative source length.
struct StrokeSourcePoint {VectorPoint point;double arc;};
// A monotone coordinate correspondence: local coordinate to original arc pixels.
// Open records use fractions; closed records use exact local cumulative arc pixels.
struct StrokePhaseKnot {double local,source;};
// Preceding source contours determine the absolute bitmap pipe ordinal.
struct StrokePriorContour {double length;bool closed;};
// Immutable source-stroke provenance. Open fragments hold one interval; closed
// fragments hold ordered, nonrecursive runs partitioning their local contours.
// Geometry edits rebuild the cache; translations carry the retained coordinates.
struct StrokeLineage {
    double total=0,local_total=1;
    std::size_t contour=0;
    bool exclusive_end=false;
    bool hidden=false; // A winding-only artificial bridge, not a painted stroke.
    std::vector<StrokeLineage> runs;
    std::vector<StrokeSourcePoint> points;
    std::vector<StrokePhaseKnot> map;
    std::vector<StrokePriorContour> prior;
    std::optional<std::vector<WidthStop>> source_width;
    std::vector<WidthStop> local_width;
    std::shared_ptr<const BitmapDeviceProfile> source_device,local_device;
    // Report the half-open retained source interval (original end is inclusive).
    [[nodiscard]] double first() const noexcept {return map.front().source;}
    [[nodiscard]] double last() const noexcept {return map.back().source;}
    // Detect a closed run whose owner traverses the source in reverse.
    [[nodiscard]] bool reversed_local() const noexcept {return !map.empty() && map.front().local>map.back().local;}
    // Return the local interval in owner order, independent of paint order.
    [[nodiscard]] double local_first() const noexcept {return std::min(map.front().local,map.back().local);}
    [[nodiscard]] double local_last() const noexcept {return std::max(map.front().local,map.back().local);}
    // Evaluate the forward map in either local traversal direction.
    [[nodiscard]] double source_at(double x) const noexcept {
        const bool reversed=reversed_local();
        const auto i=std::lower_bound(map.begin(),map.end(),x,
            // Locate the ending local knot in source order.
            [reversed](const StrokePhaseKnot& k,double key){return reversed?k.local>key:k.local<key;});
        if (i==map.begin()) return i->source;
        if (i==map.end()) return map.back().source;
        if (i->local==x) return i->source;
        return std::lerp((i-1)->source,i->source,(x-(i-1)->local)/(i->local-(i-1)->local));
    }
    // Evaluate the inverse map at a retained source distance.
    [[nodiscard]] double local_at(double x) const noexcept {
        const auto i=std::lower_bound(map.begin(),map.end(),x,
            // Locate the ending source knot.
            [](const StrokePhaseKnot& k,double key){return k.source<key;});
        if (i==map.begin()) return i->local;
        if (i==map.end()) return map.back().local;
        if (i->source==x) return i->local;
        return std::lerp((i-1)->local,i->local,(x-(i-1)->source)/(i->source-(i-1)->source));
    }
    // Use the original width field only while the editable fragment profile matches.
    [[nodiscard]] bool original_width(std::span<const WidthStop> width) const noexcept {
        return source_width && std::ranges::equal(width,local_width);
    }
    // Preserve the exact captured input at original stamps until the profile changes.
    [[nodiscard]] bool original_device(const std::shared_ptr<const BitmapDeviceProfile>& device) const noexcept {
        return source_device && device==local_device;
    }
    // Account for serialized logical payload, even where memory is shared.
    [[nodiscard]] std::size_t sample_cost() const noexcept {
        std::size_t cost=points.size()+map.size()+prior.size()+local_width.size()+(source_width?source_width->size():0U)+
            (source_device?source_device->knots.size():0U)+(local_device?local_device->knots.size():0U);
        for (const auto& run:runs) cost+=1U+run.sample_cost();
        return cost;
    }
};
// Upper bound on an original sampled contour's canvas-space arc length.
inline constexpr double stroke_source_length_limit=2.0*vector_coordinate_limit*2.0*vector_sample_limit;
// Evaluate one original sampled chord at a validated absolute source distance.
[[nodiscard]] inline VectorPoint source_chord_point(const StrokeSourcePoint& a,const StrokeSourcePoint& b,double x) noexcept {
    const double t=std::clamp((x-a.arc)/(b.arc-a.arc),0.0,1.0);
    return {std::lerp(a.point.x,b.point.x,t),std::lerp(a.point.y,b.point.y,t)};
}
// Check one leaf replay interval against its owner and the finite record budgets.
inline void validate_stroke_run(const VectorGeometry& geometry,const StrokeLineage& p) {
    if (!p.runs.empty() || p.contour>=geometry.contours().size() || geometry.parametric_kind()!=ParametricKind::None ||
        !(geometry.arc_lengths()[p.contour].back()>0) || p.local_total!=(p.exclusive_end?geometry.arc_lengths()[p.contour].back():1.0) ||
        !(p.total>0 && p.total<=stroke_source_length_limit) ||
        p.points.size()<2U || p.points.size()>vector_sample_limit || p.map.size()<2U || p.map.size()>vector_sample_limit ||
        p.prior.size()>=vector_contour_limit)
        throw std::invalid_argument("Invalid Knife source stroke extent");
    const bool reversed=p.reversed_local();
    if ((reversed || p.hidden) && !p.exclusive_end) throw std::invalid_argument("Reversed open Knife source stroke");
    for (std::size_t i=0;i<p.map.size();++i) {
        const auto k=p.map[i];
        if (!(k.local>=0 && k.local<=p.local_total && k.source>=0 && k.source<=p.total) ||
            (i && !((reversed?k.local<p.map[i-1U].local:k.local>p.map[i-1U].local) && k.source>p.map[i-1U].source)))
            throw std::invalid_argument("Invalid Knife source coordinate map");
    }
    if (!(p.points.front().arc<=p.first() && p.points.back().arc>=p.last() &&
        (p.points[1].arc>p.first() || (p.points.size()>=3U && p.points[1].arc==p.first() && !p.exclusive_end)) && p.points[p.points.size()-2U].arc<p.last()))
        throw std::invalid_argument("Noncanonical Knife source chord range");
    const auto bounds=geometry.bounds();
    // Replay is clipped to the retained arc. Keep its centers within the existing
    // conservative paint bounds, with a one-pixel allowance for tessellation.
    const auto contained=[&](VectorPoint q) noexcept {
        return q.x>=bounds.x-0.5 && q.x<=static_cast<double>(bounds.x)+bounds.w+0.5 &&
            q.y>=bounds.y-0.5 && q.y<=static_cast<double>(bounds.y)+bounds.h+0.5;
    };
    for (std::size_t i=0;i<p.points.size();++i) {
        const auto& b=p.points[i];
        if (!valid_vector_point(b.point) || !(b.arc>=0 && b.arc<=p.total)) throw std::invalid_argument("Invalid Knife source chord");
        if (i) {
            const auto& a=p.points[i-1U];
            const double length=std::hypot(b.point.x-a.point.x,b.point.y-a.point.y);
            const double allowance=64.0*std::numeric_limits<double>::epsilon()*
                std::max({1.0,b.arc,std::abs(a.point.x),std::abs(a.point.y),std::abs(b.point.x),std::abs(b.point.y)});
            if (!(b.arc>a.arc && length>0) || std::abs((b.arc-a.arc)-length)>allowance)
                throw std::invalid_argument("Invalid Knife source chord length");
            if (!contained(source_chord_point(a,b,std::max(a.arc,p.first()))) ||
                !contained(source_chord_point(a,b,std::min(b.arc,p.last()))))
                throw std::invalid_argument("Knife source stroke outside retained path bounds");
        }
    }
    for (const auto& c:p.prior) if (!(c.length>=0 && c.length<=stroke_source_length_limit))
        throw std::invalid_argument("Invalid Knife prior contour length");
    if (p.source_width) validate_width_profile(*p.source_width,false);
    validate_width_profile(p.local_width,false);
    if (p.source_device) p.source_device->validate();
    if (p.local_device) p.local_device->validate();
    if (p.source_device && (!p.local_device || p.source_device->opacity!=p.local_device->opacity ||
        p.source_device->tilt_x!=p.local_device->tilt_x || p.source_device->tilt_y!=p.local_device->tilt_y ||
        p.source_device->velocity!=p.local_device->velocity || p.source_device->rotation!=p.local_device->rotation ||
        p.source_device->incoming_angle!=p.local_device->incoming_angle))
        throw std::invalid_argument("Inconsistent Knife device snapshot channels");
}
// Check a single open interval or a complete partition of compound contour coordinates.
inline void validate_stroke_lineage(const VectorGeometry& geometry,const StrokeLineage& p) {
    if (p.runs.empty()) {
        validate_stroke_run(geometry,p);
        if (geometry.contours().size()!=1U || geometry.contours().front().closed || p.contour || p.exclusive_end ||
            p.map.front().local!=0 || p.map.back().local!=1)
            throw std::invalid_argument("Invalid open Knife source stroke");
        return;
    }
    if (p.runs.size()>vector_node_limit || p.total!=0 || p.local_total!=1 || p.contour || p.exclusive_end || p.hidden ||
        !p.points.empty() || !p.map.empty() || !p.prior.empty() || p.source_width || !p.local_width.empty() || p.source_device || p.local_device)
        throw std::invalid_argument("Invalid compound Knife source stroke");
    // Coverage is validated in local contour order, independently of paint order.
    struct Interval {std::size_t contour;double first,last;};
    std::vector<Interval> intervals;intervals.reserve(p.runs.size());
    std::size_t cost=0;
    for (const auto& run:p.runs) {
        validate_stroke_run(geometry,run);
        const bool closed=geometry.contours()[run.contour].closed;
        if (run.exclusive_end!=closed || run.source_device || run.local_device ||
            (!closed && (run.local_first()!=0 || run.local_last()!=1)))
            throw std::invalid_argument("Invalid compound Knife replay run");
        const auto n=1U+run.sample_cost();
        if (n>1'048'576U-cost) throw std::length_error("Closed Knife replay budget exceeded");
        cost+=n;intervals.push_back({run.contour,run.local_first(),run.local_last()});
    }
    // Order interval starts by contour and local arc to detect holes and overlaps.
    std::sort(intervals.begin(),intervals.end(),[](const Interval& a,const Interval& b){
        return a.contour==b.contour?a.first<b.first:a.contour<b.contour;
    });
    std::size_t i=0;
    for (std::size_t c=0;c<geometry.contours().size();++c) {
        double at=0;
        while (i<intervals.size() && intervals[i].contour==c) {
            if (intervals[i].first!=at) throw std::invalid_argument("Noncontiguous closed Knife replay map");
            at=intervals[i++].last;
        }
        if (at!=(geometry.contours()[c].closed?geometry.arc_lengths()[c].back():1.0)) throw std::invalid_argument("Incomplete compound Knife replay map");
    }
}
// Attach a validated immutable lineage without changing editable controls.
[[nodiscard]] inline VectorGeometryPtr with_stroke_lineage(const VectorGeometry& geometry,StrokeLineage phase) {
    validate_stroke_lineage(geometry,phase);
    auto result=std::make_shared<VectorGeometry>(geometry);
    result->lineage_=std::make_shared<const StrokeLineage>(std::move(phase));
    return result;
}
// Transfer a disjoint contour subset without changing source ordinals or paint order.
[[nodiscard]] inline VectorGeometryPtr subset_stroke_lineage(VectorGeometryPtr target,const VectorGeometry& source,
        std::span<const std::size_t> indices) {
    const auto& phase=source.stroke_lineage();if (!phase) return target;
    if (indices.size()!=target->contours().size() || phase->runs.empty())
        throw std::invalid_argument("Invalid compound stroke subset");
    const auto missing=source.contours().size();
    std::vector<std::size_t> remap(missing,missing);
    for (std::size_t i=0;i<indices.size();++i) {
        if (indices[i]>=missing || remap[indices[i]]!=missing) throw std::invalid_argument("Invalid stroke subset index");
        remap[indices[i]]=i;
    }
    StrokeLineage next;
    for (const auto& run:phase->runs) if (remap[run.contour]!=missing) {
        next.runs.push_back(run);next.runs.back().contour=remap[run.contour];
    }
    if (indices.size()==1U && !target->contours().front().closed) {
        if (next.runs.size()!=1U) throw std::invalid_argument("Invalid open stroke subset");
        return with_stroke_lineage(*target,std::move(next.runs.front()));
    }
    return with_stroke_lineage(*target,std::move(next));
}
// Detect topology-only closure edges that must never become ordinary strokes.
[[nodiscard]] inline bool has_hidden_stroke(const VectorGeometry& geometry) noexcept {
    const auto& phase=geometry.stroke_lineage();
    if (!phase) return false;
    for (const auto& run:phase->runs) if (run.hidden) return true;
    return false;
}
// Do not expose suppressed bridges through an unsupported geometry rebuild.
inline void require_stroke_rebuild_allowed(const VectorGeometry& geometry) {
    if (has_hidden_stroke(geometry)) throw std::invalid_argument("This edit cannot preserve winding-only Knife bridges");
}
// Carry replay across translations and certified similarities. Uniform length
// scaling also applies to the omitted source prefixes and preceding contours.
[[nodiscard]] inline VectorGeometryPtr translate_stroke_lineage(VectorGeometryPtr target,const VectorGeometry& source,VectorAffine m) {
    if (!source.stroke_lineage()) return target;
    const bool translation=m.a==1 && m.b==0 && m.c==0 && m.d==1;
    // These matrix identities certify orthogonal equal-length columns exactly.
    const bool similarity=(m.a==m.d && m.b==-m.c) || (m.a==-m.d && m.b==m.c);
    const double factor=translation?1.0:std::hypot(m.a,m.b);
    // Keep legacy rebuild semantics only when no suppressed bridge would appear.
    const auto unsupported=[&]() {require_stroke_rebuild_allowed(source);return target;};
    if (!similarity || !(factor>0 && std::isfinite(factor))) return unsupported();
    if (!translation) for (std::size_t ci=0;ci<source.contours().size();++ci) {
        const auto& a=source.samples()[ci];const auto& b=target->samples()[ci];
        if (a.size()!=b.size()) return unsupported();
        const auto& x=source.arc_lengths()[ci];const auto& y=target->arc_lengths()[ci];
        for (std::size_t i=0;i<a.size();++i) {
            const auto v=affine_point(m,a[i]);
            const double tolerance=128*std::numeric_limits<double>::epsilon()*
                std::max({1.0,std::abs(v.x),std::abs(v.y),std::abs(m.e),std::abs(m.f),factor*std::abs(a[i].x),factor*std::abs(a[i].y)});
            if (std::hypot(v.x-b[i].x,v.y-b[i].y)>tolerance ||
                std::abs(x[i]*factor-y[i])>tolerance*static_cast<double>(i+1U)) return unsupported();
        }
        const double tolerance=128*std::numeric_limits<double>::epsilon()*std::max({1.0,x.back()*factor,std::abs(m.e),std::abs(m.f)})*static_cast<double>(x.size());
        if (std::abs(x.back()*factor-y.back())>tolerance) return unsupported();
    }
    auto phase=*source.stroke_lineage();
    // Transform one source stream, retaining its original normalized signals.
    const auto carry=[&](StrokeLineage& p) {
        for (auto& point:p.points) {point.point=affine_point(m,point.point);point.arc*=factor;}
        p.total*=factor;
        for (auto& k:p.map) k.source*=factor;
        for (auto& c:p.prior) c.length*=factor;
    };
    if (phase.runs.empty()) carry(phase);
    for (auto& run:phase.runs) {
        carry(run);
        if (!run.exclusive_end) continue; // Open owners retain normalized coordinates.
        const double total=target->arc_lengths()[run.contour].back();
        if (total!=run.local_total) {
            const double tolerance=128*std::numeric_limits<double>::epsilon()*
                std::max({1.0,run.local_total*factor,std::abs(m.e),std::abs(m.f)})*
                static_cast<double>(target->arc_lengths()[run.contour].size());
            if (!(total>0) || std::abs(total-run.local_total*factor)>tolerance) return unsupported();
            for (auto& k:run.map) k.local=std::lerp(0.0,total,k.local/run.local_total);
            run.local_total=total;
        }
    }
    try {return with_stroke_lineage(*target,std::move(phase));}
    catch (const std::invalid_argument&) {return unsupported();}
    catch (const std::length_error&) {return unsupported();}
}
// Compare both ordered sampled traces after a shape-preserving control split.
// A changed tessellation is not treated as identical merely by its total length.
[[nodiscard]] inline bool equivalent_split_trace(const VectorGeometry& a,const VectorGeometry& b,std::size_t ci) noexcept {
    const auto& x=a.arc_lengths()[ci];const auto& y=b.arc_lengths()[ci];
    const auto& xp=a.samples()[ci];const auto& yp=b.samples()[ci];
    const double tolerance=128*std::numeric_limits<double>::epsilon()*
        std::max({1.0,x.back(),y.back(),static_cast<double>(std::abs(a.bounds().x)),static_cast<double>(std::abs(a.bounds().y))})*
        static_cast<double>(std::max(x.size(),y.size()));
    if (!(x.back()>0 && y.back()>0) || std::abs(x.back()-y.back())>tolerance) return false;
    // Compare each vertex to the opposite polyline at the same relative arc.
    const auto verify=[&](const auto& arc,const auto& points,const auto& other,const auto& vertices) noexcept {
        std::size_t j=1;
        for (std::size_t i=0;i<arc.size();++i) {
            const double d=std::lerp(0.0,other.back(),arc[i]/arc.back());
            while (j+1U<other.size() && other[j]<d) ++j;
            const double len=other[j]-other[j-1U];
            const double t=len>0?std::clamp((d-other[j-1U])/len,0.0,1.0):0.0;
            const auto p=vertices[j-1U],q=vertices[j%vertices.size()],v=points[i%points.size()];
            if (std::hypot(v.x-std::lerp(p.x,q.x,t),v.y-std::lerp(p.y,q.y,t))>tolerance) return false;
        }
        return true;
    };
    return verify(x,xp,y,yp) && verify(y,yp,x,xp);
}
// Retain the immutable paint stream across an equivalent sampled control split.
[[nodiscard]] inline VectorGeometryPtr retain_split_lineage(VectorGeometryPtr target,const VectorGeometry& source,std::size_t ci) {
    if (!source.stroke_lineage()) return target;
    if (!equivalent_split_trace(source,*target,ci)) {require_stroke_rebuild_allowed(source);return target;}
    auto phase=*source.stroke_lineage();
    for (auto& run:phase.runs) if (run.contour==ci && run.exclusive_end) {
        const double total=target->arc_lengths()[ci].back();
        if (total!=run.local_total) {
            for (auto& k:run.map) k.local=std::lerp(0.0,total,k.local/run.local_total);
            run.local_total=total;
        }
    }
    return with_stroke_lineage(*target,std::move(phase));
}
// Transform into circular nib coordinates; aspect is the minor/major axis ratio.
struct NibMap {
    double c=1,s=0,aspect=1;
    // Construct a rotation and minor-axis compression from validated parameters.
    [[nodiscard]] static NibMap make(double aspect,double degrees) noexcept {
        const double a=degrees*std::numbers::pi/180.0;return {std::cos(a),std::sin(a),aspect};
    }
    // Map a point into the nib's circular coordinate space.
    [[nodiscard]] VectorPoint inverse(VectorPoint p) const noexcept {return {c*p.x+s*p.y,(-s*p.x+c*p.y)/aspect};}
};
// Traverse sampled centerline pieces split at width knots, with contour-local arc coordinates.
// No temporary path is allocated; a true visitor result stops traversal.
template<class Visitor>
[[nodiscard]] inline bool visit_stroke_intervals(const VectorGeometry& geometry,std::span<const WidthStop> stops,double width,Visitor&& visit) {
    for (std::size_t k=0;k<geometry.samples().size();++k) {
        const auto& line=geometry.samples()[k];const auto& arc=geometry.arc_lengths()[k];const auto total=arc.back();
        if (!(total>0.0)) {
            const double r=0.5*width*width_factor(stops,0);if (visit(line.front(),line.front(),r,r,0.0,0.0)) return true;continue;
        }
        std::size_t knot=1;
        for (std::size_t i=1;i<arc.size();++i) {
            const double length=arc[i]-arc[i-1U];if (!(length>0.0)) continue;
            const auto a=line[i-1U],b=line[i%line.size()];
            const double first=arc[i-1U]/total*65535.0,last=arc[i]/total*65535.0;
            if (!(last>first)) continue;
            double at=first;
            while (at<last) {
                while (knot<stops.size() && stops[knot].position<=at) ++knot;
                const double end=knot<stops.size()?std::min(last,static_cast<double>(stops[knot].position)):last;
                const double u=(at-first)/(last-first),v=(end-first)/(last-first);
                const VectorPoint p{std::lerp(a.x,b.x,u),std::lerp(a.y,b.y,u)},q{std::lerp(a.x,b.x,v),std::lerp(a.y,b.y,v)};
                const double r0=0.5*width*width_factor(stops,at),r1=0.5*width*width_factor(stops,end);
                if (visit(p,q,r0,r1,std::lerp(arc[i-1U],arc[i],u),std::lerp(arc[i-1U],arc[i],v))) return true;
                at=end;
            }
        }
    }
    return false;
}
// Forward declaration for retained source chords (defined after dash clipping).
template<class Visitor>
[[nodiscard]] inline bool visit_replay_intervals(const StrokeLineage&,std::span<const WidthStop>,double,Visitor&&);
// Traverse the leaf interval or ordered compound replay runs without allocation.
template<class Visitor>
[[nodiscard]] inline bool visit_lineage_intervals(const StrokeLineage& p,std::span<const WidthStop> stops,double width,Visitor&& visit) {
    if (p.runs.empty()) return visit_replay_intervals(p,stops,width,visit);
    for (const auto& run:p.runs) if (visit_replay_intervals(run,stops,width,visit)) return true;
    return false;
}
// Visit solid pieces through the original four-argument callback contract.
template<class Visitor>
[[nodiscard]] inline bool visit_stroke_pieces(const VectorGeometry& geometry,std::span<const WidthStop> stops,double width,Visitor&& visit) {
    // Arc coordinates are irrelevant to a continuous solid brush.
    const auto interval=[&](VectorPoint a,VectorPoint b,double r0,double r1,double,double){return visit(a,b,r0,r1);};
    if (const auto& p=geometry.stroke_lineage();p && !p->runs.empty()) return visit_lineage_intervals(*p,stops,width,interval);
    return visit_stroke_intervals(geometry,stops,width,interval);
}
// Absolute canvas-space on/off lengths; zero on denotes a continuous stroke.
struct StrokeDash {double on=0,off=0;};
// One fixed-angle, image-aspect-preserving stamp inside a circular diameter envelope.
struct BitmapStamp {VectorPoint center;double width,height,c,s;std::size_t cell=0;double opacity=1;};
// Return the number of cycles, excluding the duplicate closing endpoint.
[[nodiscard]] inline std::size_t bitmap_arc_count(double length,double step,bool closed,
        std::optional<std::uint32_t> placement={}) noexcept {
    if (!(step>0) || !std::isfinite(step) || !std::isfinite(length) || length<0) return bitmap_stamp_limit+1U;
    if (length==0) return 1;
    if (placement) {
        // Binary-search the first excluded ordinal, including a budget sentinel.
        std::size_t lo=0,hi=bitmap_stamp_limit+1U;
        while (lo<hi) {
            const auto mid=lo+(hi-lo)/2U;const double d=pipe_stamp_distance(mid,step,placement);
            if (closed?d<length:d<=length) lo=mid+1U;else hi=mid;
        }
        return lo;
    }
    const double q=length/step;if (!std::isfinite(q) || q>static_cast<double>(bitmap_stamp_limit)) return bitmap_stamp_limit+1U;
    auto count=static_cast<std::size_t>(closed?std::ceil(q):std::floor(q)+1.0);
    // Correct division rounding against the actual cycle position convention.
    const auto included=[&](std::size_t n){const double d=static_cast<double>(n)*step;return closed?d<length:d<=length;};
    if (count && !included(count-1U)) --count;
    if (included(count)) ++count;
    return count;
}
// Find the first bounded cycle whose arc position is at least the supplied distance.
[[nodiscard]] inline std::size_t bitmap_lower_cycle(double distance,double step,std::size_t count,
        std::optional<std::uint32_t> placement={}) noexcept {
    if (!(distance>0)) return 0;
    if (placement) {
        // The schedule is monotone, so remote query clipping needs no random state.
        std::size_t lo=0,hi=count;
        while (lo<hi) {
            const auto mid=lo+(hi-lo)/2U;
            if (pipe_stamp_distance(mid,step,placement)<distance) lo=mid+1U;else hi=mid;
        }
        return lo;
    }
    const auto q=distance/step;
    auto n=q>=static_cast<double>(count)?count:static_cast<std::size_t>(std::ceil(q));
    if (n && static_cast<double>(n-1U)*step>=distance) --n;
    if (n<count && static_cast<double>(n)*step<distance) ++n;
    return n;
}
// Absolute source ordinal and the retained half-open bitmap cycle range.
struct ReplayCycles {std::size_t offset,first,last,count;};
// Compute the original contour's bounded cycle domain without rephasing a fragment.
[[nodiscard]] inline ReplayCycles replay_cycles(const StrokeLineage& p,double step,
        std::optional<std::uint32_t> placement={}) noexcept {
    constexpr std::size_t invalid=bitmap_stamp_limit+1U;
    if (!(step>0) || !std::isfinite(step)) return {0,0,invalid,invalid};
    std::size_t offset=0;
    for (const auto& c:p.prior) {
        const auto n=bitmap_arc_count(c.length,step,c.closed,placement);
        if (n>bitmap_stamp_limit-offset) return {0,0,invalid,invalid};
        offset+=n;
    }
    const auto count=bitmap_arc_count(p.total,step,p.exclusive_end,placement);
    if (count>bitmap_stamp_limit-offset) return {0,0,invalid,invalid};
    return {offset,bitmap_lower_cycle(p.first(),step,count,placement),
        p.last()==p.total?count:bitmap_lower_cycle(p.last(),step,count,placement),count};
}
// Check the complete object budget before painting or serialization.
[[nodiscard]] inline std::size_t bitmap_stamp_count(const VectorGeometry& geometry,double step,
        std::optional<std::uint32_t> placement={}) noexcept {
    if (!(step>0) || !std::isfinite(step)) return bitmap_stamp_limit+1U;
    if (const auto& phase=geometry.stroke_lineage()) {
        if (phase->runs.empty()) {const auto r=replay_cycles(*phase,step,placement);return r.last-r.first;}
        std::size_t total=0;
        for (const auto& run:phase->runs) {
            if (run.hidden) continue;
            const auto r=replay_cycles(run,step,placement);
            if (r.count>bitmap_stamp_limit || r.last-r.first>bitmap_stamp_limit-total) return bitmap_stamp_limit+1U;
            total+=r.last-r.first;
        }
        return total;
    }
    std::size_t total=0;for (std::size_t k=0;k<geometry.contours().size();++k) {
        const auto n=bitmap_arc_count(geometry.arc_lengths()[k].back(),step,geometry.contours()[k].closed,placement);
        if (n>bitmap_stamp_limit-total) return bitmap_stamp_limit+1U;
        total+=n;
    }
    return total;
}
// Use the persisted vector seed only for pipes with stochastic placement.
[[nodiscard]] inline std::optional<std::uint32_t> bitmap_placement_seed(const BitmapBrush& tip) noexcept {
    if (tip.pipe && tip.pipe->source()->dynamics.random_placement()) return tip.pipe->seed();
    return {};
}
// Validate the immutable tip, spacing and worst-case object work.
inline void validate_bitmap_brush(const BitmapBrush& tip,const VectorGeometry& geometry,int width) {
    if (!tip.image || !std::isfinite(tip.spacing) || tip.spacing<0.1 || tip.spacing>4.0)
        throw std::invalid_argument("Bitmap tip spacing must be 0.1..4 stroke widths");
    if (tip.pipe && (tip.image!=tip.pipe->source()->pipe.cells.front().image || tip.tint!=tip.pipe->source()->pipe.cells.front().mask)) throw std::invalid_argument("Inconsistent vector pipe representative");
    if (tip.device) {
        if (geometry.contours().size()!=1U || geometry.contours().front().closed)
            throw std::invalid_argument("Captured bitmap dynamics require one open contour");
        tip.device->validate();
        if (tip.pipe) {
            const auto& dynamics=tip.pipe->source()->dynamics;
            if ((dynamics.uses(PipeSelect::TiltX) && !tip.device->tilt_x) ||
                (dynamics.uses(PipeSelect::TiltY) && !tip.device->tilt_y) ||
                (dynamics.uses(PipeSelect::Velocity) && !tip.device->velocity))
                throw std::invalid_argument("Missing captured vector pipe signal");
        }
    } else if (tip.pipe && !tip.pipe->source()->dynamics.basic_device_supported())
        throw std::invalid_argument("Vector pipe requires captured device signals");
    if (bitmap_stamp_count(geometry,tip.spacing*width,bitmap_placement_seed(tip))>bitmap_stamp_limit) throw std::length_error("Bitmap stroke stamp budget exceeded");
}
// Visit ordered stamps along each sampled contour; a query culls remote cycles conservatively.
// A stamp diameter is the maximum containing-circle diameter, including nib aspect and angle.
template<class Visitor>
inline void visit_bitmap_stamps(const VectorGeometry& geometry,const BitmapBrush& tip,std::span<const WidthStop> profile,
        double nominal,double diameter,NibMap nib,StrokeDash dash,const VectorPoint* query,Visitor&& visit) {
    const double step=nominal*tip.spacing,iw=tip.image->width(),ih=tip.image->height();
    const auto placement=bitmap_placement_seed(tip);
    const double normalization=std::hypot(iw,ih),wf=iw/normalization,hf=ih/normalization*nib.aspect;
    const double radius=diameter*.5+1e-8;
    // Construct the same stamp for both the ordinary path and a replay interval.
    const auto make_stamp=[&](VectorPoint center,std::size_t ordinal,double angle,double factor,
                              const BitmapDeviceProfile* device,double device_position) {
        const double size=diameter*factor;
        if (!(size>0)) return;
        std::size_t cell=0;double opacity=1,c=nib.c,s=nib.s;
        if (device) {
            const auto k=device->at(device_position);
            opacity=device->opacity.at(k.pressure);
            if (tip.pipe) cell=tip.pipe->select(ordinal,PipeSample{k.pressure,angle,k.velocity,k.tilt_x,k.tilt_y});
            if (device->rotation && k.rotation!=0) {
                const auto twist=NibMap::make(1,k.rotation);
                c=nib.c*twist.c-nib.s*twist.s;s=nib.s*twist.c+nib.c*twist.s;
            }
        } else if (tip.pipe) cell=tip.pipe->select(ordinal,angle,factor);
        const double w=size*(tip.pipe?tip.pipe->width_ratio(cell):wf);
        const double h=size*(tip.pipe?tip.pipe->height_ratio(cell)*nib.aspect:hf);
        if (w>0 && h>0 && opacity>0) visit(BitmapStamp{center,w,h,c,s,cell,opacity});
    };
    // Conservatively prune remote original cycles without changing their order.
    const auto cull=[&](VectorPoint a,VectorPoint b,double arc0,double arc1,std::size_t count,std::size_t& first,std::size_t& last) {
        if (!query) return;
        if (query->x<std::min(a.x,b.x)-radius || query->x>std::max(a.x,b.x)+radius ||
            query->y<std::min(a.y,b.y)-radius || query->y>std::max(a.y,b.y)+radius) {last=first;return;}
        const double dx=b.x-a.x,dy=b.y-a.y,segment=std::hypot(dx,dy);
        if (segment>0) {
            const double ratio=(arc1-arc0)/segment,along=((query->x-a.x)*(dx/segment)+(query->y-a.y)*(dy/segment))*ratio;
            const double margin=radius*ratio+32.0*std::numeric_limits<double>::epsilon()*std::max(1.0,arc1);
            if (std::isfinite(along) && std::isfinite(margin)) {
                first=std::max(first,bitmap_lower_cycle(arc0+along-margin,step,count,placement));
                last=std::min(last,bitmap_lower_cycle(arc0+along+margin,step,count,placement));
            }
        }
    };
    // Emit one original or new-edge run; absolute source ordinals remain unchanged.
    const auto replay=[&](const StrokeLineage& p) {
        if (p.hidden) return;
        const auto cycles=replay_cycles(p,step,placement);
        if (cycles.count>bitmap_stamp_limit || cycles.first==cycles.last) return;
        const bool original_width=p.original_width(profile),original_device=p.original_device(tip.device);
        const auto width=original_width?std::span<const WidthStop>(*p.source_width):profile;
        const auto* device=original_device?p.source_device.get():tip.device.get();
        for (std::size_t i=1;i<p.points.size();++i) {
            const auto& a=p.points[i-1U];const auto& b=p.points[i];
            auto first=std::max(cycles.first,bitmap_lower_cycle(a.arc,step,cycles.count,placement));
            auto last=std::min(cycles.last,b.arc==p.total?cycles.count:bitmap_lower_cycle(b.arc,step,cycles.count,placement));
            cull(a.point,b.point,a.arc,b.arc,cycles.count,first,last);
            if (first>=last) continue;
            const double angle=tip.pipe && tip.pipe->angular()?GihDynamics::direction(b.point.x-a.point.x,b.point.y-a.point.y):0.0;
            for (auto j=first;j<last;++j) {
                const double distance=pipe_stamp_distance(j,step,placement);
                if (dash.on>0 && std::fmod(distance,dash.on+dash.off)>=dash.on) continue;
                const double original=distance/p.total;
                const double local=original_width && (!device || original_device)?0.0:p.local_at(distance)/p.local_total;
                double selected_angle=angle;
                if (device && device->incoming_angle && distance==a.arc && tip.pipe && tip.pipe->angular())
                    selected_angle=i==1U?0.0:GihDynamics::direction(a.point.x-p.points[i-2U].point.x,a.point.y-p.points[i-2U].point.y);
                make_stamp(source_chord_point(a,b,distance),cycles.offset+j,selected_angle,
                    width_factor(width,(original_width?original:local)*65535.0),device,original_device?original:local);
            }
        }
    };
    if (const auto& p=geometry.stroke_lineage()) {
        if (p->runs.empty()) replay(*p);
        else for (const auto& run:p->runs) replay(run);
        return;
    }
    std::size_t offset=0;
    for (std::size_t k=0;k<geometry.contours().size();++k) {
        const auto& line=geometry.samples()[k];const auto& arc=geometry.arc_lengths()[k];const double total=arc.back();
        const auto count=bitmap_arc_count(total,step,geometry.contours()[k].closed,placement);
        // Skip empty profile widths and inactive dash cycles before constructing the stamp.
        const auto emit=[&](VectorPoint center,double distance,std::size_t ordinal,double angle) {
            if (dash.on>0 && std::fmod(distance,dash.on+dash.off)>=dash.on) return;
            const double position=total>0?distance/total:0.0;
            make_stamp(center,offset+ordinal,angle,width_factor(profile,position*65535.0),tip.device.get(),position);
        };
        if (!(total>0)) {emit(line.front(),0,0,0);offset+=count;continue;}
        for (std::size_t i=1;i<arc.size();++i) {
            const double length=arc[i]-arc[i-1U];if (!(length>0)) continue;
            const auto a=line[i-1U],b=line[i%line.size()];
            auto first=bitmap_lower_cycle(arc[i-1U],step,count,placement),last=arc[i]==total?count:bitmap_lower_cycle(arc[i],step,count,placement);
            cull(a,b,arc[i-1U],arc[i],count,first,last);
            if (first>=last) continue;
            const double angle=tip.pipe && tip.pipe->angular()?GihDynamics::direction(b.x-a.x,b.y-a.y):0.0;
            for (auto j=first;j<last;++j) {
                const double distance=pipe_stamp_distance(j,step,placement),t=std::clamp((distance-arc[i-1U])/length,0.0,1.0);
                double selected_angle=angle;
                if (tip.device && tip.device->incoming_angle && distance==arc[i-1U] && tip.pipe && tip.pipe->angular()) {
                    // Skip repeated zero-length anchors; only a preceding positive chord has a direction.
                    auto previous=i-1U;while (previous && arc[previous-1U]==arc[previous]) --previous;
                    selected_angle=previous?GihDynamics::direction(a.x-line[previous-1U].x,a.y-line[previous-1U].y):0.0;
                }
                emit({std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t)},distance,j,selected_angle);
            }
        }
        offset+=count;
    }
}
// Apply stroke alpha to each stamp; tint mode replaces RGB but retains source alpha.
[[nodiscard]] inline Pixel bitmap_stamp_color(Pixel image,Pixel stroke,bool tint) noexcept {
    if (tint) image=(image&0xff000000U)|(stroke&0x00ffffffU);
    return alpha_coverage(image,static_cast<double>(stroke>>24U)/255.0);
}
// Sample one finite stamp without wrapping its image at the edges.
[[nodiscard]] inline Pixel bitmap_stamp_pixel(const BitmapBrush& tip,const BitmapStamp& stamp,VectorPoint p,Pixel stroke) noexcept {
    const double x=p.x-stamp.center.x,y=p.y-stamp.center.y;
    const double u=(stamp.c*x+stamp.s*y)/stamp.width+.5,v=(-stamp.s*x+stamp.c*y)/stamp.height+.5;
    if (!(u>=0 && u<1 && v>=0 && v<1)) return 0;
    if (tip.pipe) {
        const auto& cell=tip.pipe->source()->pipe.cells[stamp.cell];
        const auto color=bitmap_stamp_color(cell.image->sample(u,v),stroke,cell.mask);
        return stamp.opacity==1?color:alpha_coverage(color,stamp.opacity);
    }
    const auto color=bitmap_stamp_color(tip.image->sample(u,v),stroke,tip.tint);
    return stamp.opacity==1?color:alpha_coverage(color,stamp.opacity);
}
// Accumulate overlapping stamps in path order using the existing source-over contract.
[[nodiscard]] inline Pixel bitmap_stroke_pixel(const VectorGeometry& geometry,const BitmapBrush& tip,std::span<const WidthStop> profile,
        double nominal,double diameter,NibMap nib,StrokeDash dash,VectorPoint p,Pixel stroke) noexcept {
    Pixel result=0;
    // The query-pruned visitor preserves the order of every potentially contributing stamp.
    visit_bitmap_stamps(geometry,tip,profile,nominal,diameter,nib,dash,&p,[&](const BitmapStamp& stamp){result=source_over(bitmap_stamp_pixel(tip,stamp,p,stroke),result);});
    return result;
}
// Clip a tapered piece to one active periodic interval without resampling its widths.
template<class Visitor>
[[nodiscard]] inline bool visit_dash_piece(VectorPoint a,VectorPoint b,double r0,double r1,double first,double last,
        double start,double end,Visitor&& visit) {
    const double l=std::max(first,start),h=std::min(last,end);
    if (l>h || !(last>first)) return false;
    const double u=(l-first)/(last-first),v=(h-first)/(last-first);
    const VectorPoint p{std::lerp(a.x,b.x,u),std::lerp(a.y,b.y,u)},q{std::lerp(a.x,b.x,v),std::lerp(a.y,b.y,v)};
    return visit(p,q,std::lerp(r0,r1,u),std::lerp(r0,r1,v));
}
// Enumerate retained original chords with the applicable width field. A changed
// local profile is composed with the inverse phase map rather than replayed stale.
template<class Visitor>
[[nodiscard]] inline bool visit_replay_intervals(const StrokeLineage& p,std::span<const WidthStop> stops,double width,Visitor&& visit) {
    if (p.hidden) return false;
    const bool original=p.original_width(stops);
    const auto profile=original?std::span<const WidthStop>(*p.source_width):stops;
    // Convert each width knot to the common absolute source coordinate.
    const auto coordinate=[&](const WidthStop& k) noexcept {
        return original?static_cast<double>(k.position)/65535.0*p.total:p.source_at(static_cast<double>(k.position)/65535.0*p.local_total);
    };
    // Evaluate the source or edited local width at an absolute source position.
    const auto radius=[&](double x) noexcept {
        return 0.5*width*width_factor(profile,(original?x/p.total:p.local_at(x)/p.local_total)*65535.0);
    };
    for (std::size_t i=1;i<p.points.size();++i) {
        const auto& a=p.points[i-1U];const auto& b=p.points[i];
        double at=std::max(a.arc,p.first());const double last=std::min(b.arc,p.last());
        while (at<last) {
            double end=last;
            if (!profile.empty()) {
                // Width knots are increasing in owner coordinates, not necessarily
                // in the original paint direction after an even-odd chain reversal.
                const auto next_width=[&](auto begin,auto finish) {
                    const auto knot=std::upper_bound(begin,finish,at,
                        // Find the next width breakpoint strictly after this source position.
                        [&](double key,const WidthStop& k){return key<coordinate(k);});
                    if (knot!=finish) end=std::min(end,coordinate(*knot));
                };
                if (!original && p.reversed_local()) next_width(profile.rbegin(),profile.rend());
                else next_width(profile.begin(),profile.end());
                if (!original) {
                    const auto next=std::upper_bound(p.map.begin(),p.map.end(),at,
                        // The inverse map is affine only between these source knots.
                        [](double key,const StrokePhaseKnot& k){return key<k.source;});
                    if (next!=p.map.end()) end=std::min(end,next->source);
                }
            }
            if (!(end>at)) break;
            if (visit(source_chord_point(a,b,at),source_chord_point(a,b,end),radius(at),radius(end),at,end)) return true;
            at=end;
        }
    }
    return false;
}
// Enumerate visible on intervals for SVG, with early termination for export budgets.
template<class Visitor>
[[nodiscard]] inline bool visit_dashed_stroke_pieces(const VectorGeometry& geometry,std::span<const WidthStop> stops,double width,
        StrokeDash dash,Visitor&& visit) {
    if (dash.on==0) return visit_stroke_pieces(geometry,stops,width,visit);
    const double period=dash.on+dash.off;
    if (!(dash.on>0 && dash.off>0 && width>=1.0 && width<=512.0 && period>=width && std::isfinite(period))) throw std::invalid_argument("Invalid custom dash intervals");
    // Each piece uses the original contour phase, independent of width-knot subdivision.
    const auto interval=[&](VectorPoint a,VectorPoint b,double r0,double r1,double first,double last) {
        if (!(last>first)) return false;
        for (double cycle=std::floor(first/period);cycle<=std::floor(last/period);++cycle) {
            const double start=cycle*period;
            if (visit_dash_piece(a,b,r0,r1,first,last,start,start+dash.on,visit)) return true;
        }
        return false;
    };
    if (const auto& p=geometry.stroke_lineage()) return visit_lineage_intervals(*p,stops,width,interval);
    return visit_stroke_intervals(geometry,stops,width,interval);
}
// Test the union of disks whose radius varies linearly over one straight segment.
// Minimize |p-(a+t*(b-a))|^2 - (r0+t*(r1-r0))^2 on t in [0,1].
[[nodiscard]] inline bool tapered_hit(VectorPoint p,VectorPoint a,VectorPoint b,double r0,double r1) noexcept {
    if (!(r0>0.0 || r1>0.0)) return false;
    const double r=std::max(r0,r1);
    if (p.x<std::min(a.x,b.x)-r || p.x>std::max(a.x,b.x)+r || p.y<std::min(a.y,b.y)-r || p.y>std::max(a.y,b.y)+r) return false;
    const double dx=b.x-a.x,dy=b.y-a.y,px=p.x-a.x,py=p.y-a.y,dr=r1-r0;
    const double f0=px*px+py*py-r0*r0,ex=p.x-b.x,ey=p.y-b.y,f1=ex*ex+ey*ey-r1*r1;
    if (f0<=0.0 || f1<=0.0) return true;
    const double quadratic=dx*dx+dy*dy-dr*dr;
    if (!(quadratic>0.0)) return false;
    const double t=(px*dx+py*dy+r0*dr)/quadratic;
    if (!(t>0.0 && t<1.0)) return false;
    const double x=px-dx*t,y=py-dy*t,radius=std::lerp(r0,r1,t);
    return x*x+y*y<=radius*radius;
}
// Evaluate a circular or elliptical variable-width stroke from the same analytic pieces used by SVG.
[[nodiscard]] inline bool profiled_stroke_hit(const VectorGeometry& geometry,VectorPoint p,std::span<const WidthStop> stops,double width,NibMap nib,StrokeDash dash={}) noexcept {
    const auto q=nib.inverse(p);
    // Reject distant pieces in canvas space before the nib transform.
    const auto hit=[&](VectorPoint a,VectorPoint b,double r0,double r1) noexcept {
        const double r=std::max(r0,r1);
        if (p.x<std::min(a.x,b.x)-r || p.x>std::max(a.x,b.x)+r || p.y<std::min(a.y,b.y)-r || p.y>std::max(a.y,b.y)+r) return false;
        return tapered_hit(q,nib.inverse(a),nib.inverse(b),r0,r1);
    };
    if (dash.on==0) return visit_stroke_pieces(geometry,stops,width,hit);
    const double period=dash.on+dash.off;
    if (!(dash.on>0 && dash.off>0 && width>=1.0 && width<=512.0 && period>=width && std::isfinite(period))) return false;
    // Any contributing nib center is at most its maximum major radius from p.
    // Since period >= width and radius <= width/2, at most the nearest three cycles can hit.
    const auto interval=[&](VectorPoint a,VectorPoint b,double r0,double r1,double first,double last) noexcept {
        const double r=std::max(r0,r1);
        if (!(last>first) || !(r>0) || p.x<std::min(a.x,b.x)-r || p.x>std::max(a.x,b.x)+r ||
            p.y<std::min(a.y,b.y)-r || p.y>std::max(a.y,b.y)+r) return false;
        const double dx=b.x-a.x,dy=b.y-a.y,n=dx*dx+dy*dy;
        const double t=n>0?std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/n,0.0,1.0):0.0;
        const double cycle=std::floor(std::lerp(first,last,t)/period);
        for (int j=-1;j<=1;++j) {
            const double start=(cycle+j)*period;
            if (start>=0 && visit_dash_piece(a,b,r0,r1,first,last,start,start+dash.on,hit)) return true;
        }
        return false;
    };
    if (const auto& p=geometry.stroke_lineage()) return visit_lineage_intervals(*p,stops,width,interval);
    return visit_stroke_intervals(geometry,stops,width,interval);
}
// Derive a bounded tangent quadrilateral for the continuous tapered disk envelope.
// End disks cover the rest; when the larger disk encloses the other, there is no quadrilateral.
[[nodiscard]] inline std::optional<std::array<VectorPoint,4>> tapered_quad(VectorPoint a,VectorPoint b,double r0,double r1) noexcept {
    const double dx=b.x-a.x,dy=b.y-a.y,len=std::hypot(dx,dy),dr=r1-r0;
    if (!(len>std::abs(dr))) return std::nullopt;
    const double ux=dx/len,uy=dy/len,k=-dr/len,s=std::sqrt(std::max(0.0,1-k*k));
    const VectorPoint n{k*ux+s*uy,k*uy-s*ux},m{k*ux-s*uy,k*uy+s*ux};
    return std::array<VectorPoint,4>{{{a.x+r0*n.x,a.y+r0*n.y},{b.x+r1*n.x,b.y+r1*n.y},{b.x+r1*m.x,b.y+r1*m.y},{a.x+r0*m.x,a.y+r0*m.y}}};
}
// Measure a feathered fill's inward linear alpha ramp at a point already inside the geometry.
[[nodiscard]] inline double fill_feather_coverage(const VectorGeometry& geometry,VectorPoint p,double radius) noexcept {
    if (!(radius>0.0)) return 1.0;
    if (!has_hidden_stroke(geometry)) return std::sqrt(geometry.boundary_distance2(p,radius*radius))/radius;
    // Ignore canceled artificial bridges, not original interior contour edges.
    // Work in the owner sample domain so feathering follows the fill geometry.
    double best=radius*radius;
    for (const auto& run:geometry.stroke_lineage()->runs) {
        if (run.hidden) continue;
        const auto& arc=geometry.arc_lengths()[run.contour];const auto& points=geometry.samples()[run.contour];
        const double lo=run.local_first(),hi=run.local_last();
        auto i=static_cast<std::size_t>(std::upper_bound(arc.begin(),arc.end(),lo)-arc.begin());
        for (;i<arc.size() && arc[i-1U]<hi;++i) {
            const double a=arc[i-1U],b=arc[i];if (!(b>a)) continue;
            const auto x=points[i-1U],y=points[i%points.size()];
            // Clip each sampled chord to the visible local interval.
            const auto at=[&](double d) noexcept {const double t=(d-a)/(b-a);return VectorPoint{std::lerp(x.x,y.x,t),std::lerp(x.y,y.y,t)};};
            best=std::min(best,segment_distance2(p,at(std::max(lo,a)),at(std::min(hi,b))));
            if (best==0) return 0;
        }
    }
    return std::sqrt(best)/radius;
}
} // namespace cs
