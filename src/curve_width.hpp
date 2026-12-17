#pragma once

#include "vector_appearance.hpp"
#include <numeric>

namespace cs::curve_width {
// Identify a subsegment in the original cubic parameter domain.
struct Range {std::size_t segment;double first,last;};
// Piecewise linear coordinate map: original parameter to sampled arc position.
struct Knot {double x,y;};
// Reproduce the renderer's dyadic tessellation parameter endpoints, not an analytic length estimate.
inline void parameters(VectorPoint a,VectorPoint b,VectorPoint c,VectorPoint d,double lo,double hi,
                       std::vector<double>& out,unsigned depth=0) {
    constexpr double tolerance2=vector_flatness*vector_flatness;
    if (segment_distance2(b,a,d)<=tolerance2 && segment_distance2(c,a,d)<=tolerance2) {
        if (out.size()>=vector_sample_limit || !(hi>out.back())) throw std::length_error("Knife parameter resolution exceeded");
        out.push_back(hi);return;
    }
    if (depth>=20U) throw std::length_error("Knife parameter subdivision budget exceeded");
    const auto ab=vector_mid(a,b),bc=vector_mid(b,c),cd=vector_mid(c,d);
    const auto abc=vector_mid(ab,bc),bcd=vector_mid(bc,cd),m=vector_mid(abc,bcd);
    const double mid=std::midpoint(lo,hi);
    parameters(a,ab,abc,m,lo,mid,out,depth+1U);
    parameters(m,bcd,cd,d,mid,hi,out,depth+1U);
}
// Map every rendered chord endpoint to the original parameter, with normalized arc positions.
[[nodiscard]] inline std::vector<Knot> arc_map(const VectorGeometry& geometry,std::size_t contour,
                                               std::span<const Range> ranges={},double scale=65535.0) {
    if (scale!=1.0 && scale!=65535.0) throw std::invalid_argument("Invalid arc map scale");
    const auto& c=geometry.contours().at(contour);const auto& arc=geometry.arc_lengths().at(contour);
    if (!c.cubic || c.closed || !(arc.back()>0)) throw std::invalid_argument("Width mapping requires a nondegenerate open cubic");
    const auto count=(c.nodes.size()-1U)/3U;
    if (!ranges.empty() && ranges.size()!=count) throw std::invalid_argument("Invalid knife parameter mapping");
    std::vector<double> p;p.reserve(arc.size());
    for (std::size_t i=0;i<count;++i) {
        const Range r=ranges.empty()?Range{i,0,1}:ranges[i];
        if (r.segment>=vector_node_limit || !(r.first>=0 && r.first<r.last && r.last<=1)) throw std::invalid_argument("Invalid knife parameter range");
        const double lo=static_cast<double>(r.segment)+r.first,hi=static_cast<double>(r.segment)+r.last;
        if (p.empty()) p.push_back(lo);
        if (p.back()!=lo) throw std::invalid_argument("Discontinuous knife parameter mapping");
        const auto j=i*3U;
        parameters(c.nodes[j],c.nodes[j+1U],c.nodes[j+2U],c.nodes[j+3U],lo,hi,p);
    }
    if (p.size()!=arc.size()) throw std::logic_error("Knife tessellation map mismatch");
    std::vector<Knot> result;result.reserve(p.size());
    for (std::size_t i=0;i<p.size();++i) {
        const double pos=arc[i]/arc.back()*scale;
        if (i && !(pos>result.back().y)) throw std::invalid_argument("Knife width mapping contains a collapsed chord");
        result.push_back({p[i],pos});
    }
    return result;
}
// Evaluate a continuous piecewise linear map; endpoints must enclose the query.
[[nodiscard]] inline double evaluate(std::span<const Knot> map,double x) {
    if (map.size()<2U || !(x>=map.front().x && x<=map.back().x)) throw std::invalid_argument("Knife coordinate outside mapping");
    // Locate the first knot at or beyond the query.
    const auto at=std::lower_bound(map.begin(),map.end(),x,[](const Knot& k,double key){return k.x<key;});
    if (at==map.begin() || at->x==x) return at->y;
    const auto before=at-1;
    return std::lerp(before->y,at->y,(x-before->x)/(at->x-before->x));
}
// Parameter-to-arc map for a canonical cubic contour and its optional closing edge.
// A split target uses the original parameter domain, with two half segments.
[[nodiscard]] inline std::vector<Knot> split_arc_map(const VectorGeometry& geometry,std::size_t ci,
        std::optional<std::size_t> split) {
    const auto& c=geometry.contours().at(ci);const auto& arc=geometry.arc_lengths().at(ci);
    if (!c.cubic || !(arc.back()>0)) throw std::invalid_argument("Split replay requires a nondegenerate cubic");
    const std::size_t count=(c.nodes.size()-1U)/3U;
    if (split && (*split>=count-1U)) throw std::invalid_argument("Invalid split replay segment");
    std::vector<double> p{0};p.reserve(arc.size());
    for (std::size_t i=0;i<count;++i) {
        double lo=static_cast<double>(i),hi=lo+1;
        if (split) {
            if (i==*split) hi=lo+.5;
            else if (i==*split+1U) {lo-=.5;hi-=1;}
            else if (i>*split+1U) {lo-=1;hi-=1;}
        }
        if (p.back()!=lo) throw std::logic_error("Discontinuous split parameter map");
        const auto j=i*3U;
        parameters(c.nodes[j],c.nodes[j+1U],c.nodes[j+2U],c.nodes[j+3U],lo,hi,p);
    }
    if (c.closed) p.push_back(p.back()+1);
    if (p.size()!=arc.size()) throw std::logic_error("Split replay tessellation mismatch");
    std::vector<Knot> result;result.reserve(p.size());
    for (std::size_t i=0;i<p.size();++i) {
        // A zero implicit closure has no geometric extent; retain its domain separately.
        if (i && arc[i]==arc[i-1U] && !(c.closed && i+1U==p.size()))
            throw std::invalid_argument("Split replay has a collapsed chord");
        result.push_back({p[i],arc[i]});
    }
    return result;
}
// Compose a retained paint interval with an order-preserving old/new arc map.
// Its source coordinates, original chords, signal snapshots and hidden flag stay unchanged.
inline void refine_split_run(StrokeLineage& run,std::span<const Knot> correspondence,double new_total) {
    std::vector<StrokePhaseKnot> refined;
    refined.reserve(run.map.size());
    // Reject rounded or over-budget intervals instead of altering paint ownership.
    const auto add=[&](double local,double source) {
        if (refined.size()>=vector_sample_limit || (!refined.empty() &&
            (!(source>refined.back().source) || !(run.reversed_local()?local<refined.back().local:local>refined.back().local))))
            throw std::length_error("Split replay map resolution exceeded");
        refined.push_back({local,source});
    };
    add(evaluate(correspondence,run.map.front().local),run.first());
    for (std::size_t i=1;i<run.map.size();++i) {
        const auto a=run.map[i-1U],b=run.map[i];
        const double lo=std::min(a.local,b.local),hi=std::max(a.local,b.local);
        // Locate only new breakpoints strictly inside the current interval.
        const auto first=std::upper_bound(correspondence.begin(),correspondence.end(),lo,
            [](double x,const Knot& k){return x<k.x;});
        const auto last=std::lower_bound(first,correspondence.end(),hi,
            [](const Knot& k,double x){return k.x<x;});
        // Evaluate the old source map at the inserted owner knot.
        const auto append=[&](const Knot& k) {
            add(k.y,std::lerp(a.source,b.source,(k.x-a.local)/(b.local-a.local)));
        };
        if (run.reversed_local()) {for (auto j=last;j!=first;) append(*--j);}
        else {for (auto j=first;j!=last;++j) append(*j);}
        add(evaluate(correspondence,b.local),b.source);
    }
    run.map=std::move(refined);run.local_total=new_total;
}
// Retain the source stream even when a shape-preserving cubic split refines tessellation.
// Current edited signals remain functions of the new normalized owner arc.
[[nodiscard]] inline VectorGeometryPtr retain_refined_split(VectorGeometryPtr target,const VectorGeometry& source,
        std::size_t ci,std::size_t segment) {
    if (!source.stroke_lineage() || equivalent_split_trace(source,*target,ci))
        return retain_split_lineage(std::move(target),source,ci);
    if (!source.contours()[ci].cubic) throw std::invalid_argument("Cannot retain a changed linear stroke trace");
    auto old=split_arc_map(source,ci,std::nullopt),next=split_arc_map(*target,ci,segment);
    const bool closed=source.contours()[ci].closed;
    // A common zero closing edge contributes no arc or paint interval.
    if (closed && old.back().y==old[old.size()-2U].y && next.back().y==next[next.size()-2U].y) {
        old.pop_back();next.pop_back();
    }
    if (old.front().x!=next.front().x || old.back().x!=next.back().x)
        throw std::logic_error("Split replay parameter domain mismatch");
    const double old_total=old.back().y,new_total=next.back().y;
    std::vector<Knot> correspondence;correspondence.reserve(old.size()+next.size());
    std::size_t a=0,b=0;
    while (a<old.size() || b<next.size()) {
        const double t=a==old.size()?next[b].x:b==next.size()?old[a].x:std::min(old[a].x,next[b].x);
        const double x=evaluate(old,t),y=evaluate(next,t);
        const Knot k{closed?x:x/old_total,closed?y:y/new_total};
        if (correspondence.size()>=vector_sample_limit || (!correspondence.empty() &&
            !(k.x>correspondence.back().x && k.y>correspondence.back().y)))
            throw std::length_error("Split replay correspondence resolution exceeded");
        correspondence.push_back(k);
        if (a<old.size() && old[a].x==t) ++a;
        if (b<next.size() && next[b].x==t) ++b;
    }
    auto phase=*source.stroke_lineage();
    if (phase.runs.empty()) refine_split_run(phase,correspondence,1);
    else for (auto& run:phase.runs) if (run.contour==ci) refine_split_run(run,correspondence,closed?new_total:1.0);
    return with_stroke_lineage(*target,std::move(phase));
}
// Snapshot a complete ordinary source contour before the first styled split.
[[nodiscard]] inline StrokeLineage full_split_run(const VectorGeometry& geometry,std::size_t ci,
        std::span<const WidthStop> width,std::shared_ptr<const BitmapDeviceProfile> device) {
    StrokeLineage p;p.contour=ci;p.exclusive_end=geometry.contours()[ci].closed;
    const auto& arc=geometry.arc_lengths()[ci];const auto& points=geometry.samples()[ci];
    p.total=arc.back();p.local_total=p.exclusive_end?p.total:1.0;
    if (!(p.total>0)) throw std::invalid_argument("Styled split requires nondegenerate source contours");
    p.map={{0,0},{p.local_total,p.total}};p.points.reserve(arc.size());
    for (std::size_t i=0;i<arc.size();++i) if (p.points.empty() || arc[i]>p.points.back().arc)
        p.points.push_back({points[i%points.size()],arc[i]});
    p.source_width=std::vector<WidthStop>(width.begin(),width.end());p.local_width=*p.source_width;
    p.source_device=device;p.local_device=std::move(device);
    for (std::size_t i=0;i<ci;++i) p.prior.push_back({geometry.arc_lengths()[i].back(),geometry.contours()[i].closed});
    return p;
}
// Preserve all original stamp/dash ordinals when subdividing a compatible uncut path.
[[nodiscard]] inline VectorGeometryPtr retain_initial_split(VectorGeometryPtr target,VectorGeometryPtr source,
        std::size_t ci,std::size_t segment,std::span<const WidthStop> width,std::shared_ptr<const BitmapDeviceProfile> device) {
    source=ordinary_geometry(std::move(source));StrokeLineage phase;
    if (source->contours().size()>1U || source->all_closed()) {
        std::size_t cost=0;
        for (std::size_t i=0;i<source->contours().size();++i) {
            auto run=full_split_run(*source,i,width,{});const auto n=1U+run.sample_cost();
            if (n>1'048'576U-cost) throw std::length_error("Styled split replay budget exceeded");
            cost+=n;phase.runs.push_back(std::move(run));
        }
    } else phase=full_split_run(*source,0,width,std::move(device));
    const auto snapshot=with_stroke_lineage(*source,std::move(phase));
    return retain_refined_split(std::move(target),*snapshot,ci,segment);
}
// Fit the desired width to the existing 16-bit, 64-stop representation.
// A linear difference attains its maximum at a knot of either function.
[[nodiscard]] inline std::vector<WidthStop> fit(std::span<const Knot> desired) {
    if (desired.size()<2U || desired.front().x!=0 || desired.back().x!=65535) throw std::invalid_argument("Invalid desired width domain");
    std::vector<WidthStop> result{{0,desired.front().y},{65535,desired.back().y}};
    result.reserve(width_stop_limit);
    for (;;) {
        double error=0,where=0;
        // Walk both ordered knot streams once instead of searching each desired breakpoint.
        // The global linear-error bound remains identical to the random-access evaluator.
        std::size_t next=1U;
        for (const auto& k:desired) {
            while (next+1U<result.size() && result[next].position<k.x) ++next;
            const auto& a=result[next-1U];const auto& b=result[next];
            const double actual=std::lerp(a.factor,b.factor,(k.x-a.position)/(b.position-a.position));
            const double e=std::abs(k.y-actual);
            if (e>error) {error=e;where=k.x;}
        }
        // Quantized candidate knots are checked independently as well.
        for (const auto& k:result) {
            const double e=std::abs(k.factor-evaluate(desired,k.position));
            if (e>error) {error=e;where=k.position;}
        }
        if (error<=width_slice_error_limit-1e-12) {validate_width_profile(result,false);return result;}
        if (result.size()>=width_stop_limit) throw std::invalid_argument("Knife width mapping exceeds knot budget");
        const auto pos=static_cast<std::uint16_t>(std::lround(where));
        // Preserve the sorted integer knot order.
        const auto at=std::lower_bound(result.begin(),result.end(),pos,[](const WidthStop& k,std::uint16_t key){return k.position<key;});
        if (at==result.end() || at->position==pos) throw std::invalid_argument("Knife width mapping below storage resolution");
        result.insert(at,{pos,evaluate(desired,pos)});
    }
}
// Preserve a continuous width field under a first cubic subdivision, including
// the implicit closing edge. Both maps use the same canonical parameter domain.
[[nodiscard]] inline std::vector<WidthStop> remap_split_profile(std::span<const WidthStop> stops,
        const VectorGeometry& before,const VectorGeometry& after,std::size_t segment) {
    auto old=split_arc_map(before,0,std::nullopt),next=split_arc_map(after,0,segment);
    const bool closed=before.contours().front().closed;
    if (closed && old.back().y==old[old.size()-2U].y && next.back().y==next[next.size()-2U].y) {
        old.pop_back();next.pop_back();
    }
    if (old.front().x!=next.front().x || old.back().x!=next.back().x) throw std::logic_error("Split profile parameter domain mismatch");
    const double old_total=old.back().y,new_total=next.back().y;
    for (auto& k:old) k.y=k.y/old_total*65535.0;
    for (auto& k:next) k.y=k.y/new_total*65535.0;
    std::vector<Knot> desired{{0,width_factor(stops,0)}};std::size_t a=1,b=1,knot=1;
    double x=0,y=0;
    while (a<old.size() || b<next.size()) {
        const double t=a==old.size()?next[b].x:b==next.size()?old[a].x:std::min(old[a].x,next[b].x);
        const double u=evaluate(old,t),v=evaluate(next,t);
        if (!(u>x && v>y)) throw std::invalid_argument("Split profile map below coordinate resolution");
        while (knot<stops.size() && stops[knot].position<u) {
            const double mapped=std::lerp(y,v,(stops[knot].position-x)/(u-x));
            if (!(mapped>desired.back().x && mapped<v)) throw std::invalid_argument("Split profile knot below coordinate resolution");
            desired.push_back({mapped,stops[knot++].factor});
        }
        if (desired.size()>=2U*vector_sample_limit+width_stop_limit) throw std::length_error("Split profile map budget exceeded");
        desired.push_back({v,width_factor(stops,u)});
        if (knot<stops.size() && stops[knot].position==u) ++knot;
        if (a<old.size() && old[a].x==t) ++a;
        if (b<next.size() && next[b].x==t) ++b;
        x=u;y=v;
    }
    auto result=fit(desired);validate_width_profile(result,closed);return result;
}
// Compose original and fragment chord coordinates and insert all original width knots.
[[nodiscard]] inline std::vector<WidthStop> remap(std::span<const WidthStop> stops,std::span<const Knot> source,
                                                 const VectorGeometry& fragment,std::span<const Range> ranges) {
    validate_width_profile(stops,false);if (stops.empty()) return {};
    const auto target=arc_map(fragment,0,ranges);
    // Keep an untouched contour's exact original profile, without resampling.
    if (source.size()==target.size() && std::equal(source.begin(),source.end(),target.begin(),
        // Both parameter and sampled length must match exactly.
        [](const Knot& a,const Knot& b){return a.x==b.x && a.y==b.y;})) return {stops.begin(),stops.end()};
    const double first=target.front().x,last=target.back().x;
    std::vector<double> events;events.reserve(source.size()+target.size());
    for (const auto& k:target) events.push_back(k.x);
    // Skip source knots outside the fragment domain.
    const auto start=std::upper_bound(source.begin(),source.end(),first,[](double key,const Knot& k){return key<k.x;});
    for (auto it=start;it!=source.end() && it->x<last;++it) events.push_back(it->x);
    std::sort(events.begin(),events.end());events.erase(std::unique(events.begin(),events.end()),events.end());
    std::vector<Knot> desired;desired.reserve(events.size()+stops.size());
    double old=evaluate(source,first),pos=0;
    desired.push_back({0,width_factor(stops,old)});
    for (std::size_t i=1;i<events.size();++i) {
        const double next=evaluate(source,events[i]),end=evaluate(target,events[i]);
        if (!(next>old && end>pos)) throw std::invalid_argument("Knife width map below coordinate resolution");
        // Map original profile breakpoints exactly within the common linear interval.
        const auto at=std::upper_bound(stops.begin(),stops.end(),old,[](double key,const WidthStop& k){return key<k.position;});
        for (auto it=at;it!=stops.end() && it->position<next;++it) {
            const double x=std::lerp(pos,end,(it->position-old)/(next-old));
            if (!(x>desired.back().x && x<end)) throw std::invalid_argument("Knife width knots below coordinate resolution");
            desired.push_back({x,it->factor});
        }
        desired.push_back({end,width_factor(stops,next)});old=next;pos=end;
    }
    return fit(desired);
}
// Compose two sampled arc maps and retain every device and mapping breakpoint.
// Pressure/tilt are linear, rotation is circular, and velocity is incoming-step.
// No timestamp or physical arc length is reconstructed from the stored profile.
[[nodiscard]] inline std::shared_ptr<const BitmapDeviceProfile> remap_device(
        const std::shared_ptr<const BitmapDeviceProfile>& profile,std::span<const Knot> source,
        const VectorGeometry& fragment,std::span<const Range> ranges) {
    if (!profile || source.size()<2U || source.front().y!=0 || source.back().y!=1)
        throw std::invalid_argument("Invalid source device arc map");
    const auto target=arc_map(fragment,0,ranges,1.0);
    // Identical maps require neither a copy nor new signal anchors.
    if (source.size()==target.size() && std::equal(source.begin(),source.end(),target.begin(),
        // Compare both coordinate streams exactly.
        [](const Knot& a,const Knot& b){return a.x==b.x && a.y==b.y;})) return profile;
    profile->validate();
    const double first=target.front().x,last=target.back().x;
    // Merge the original and new tessellation parameters inside the retained interval.
    const auto begin=std::upper_bound(source.begin(),source.end(),first,
        // Skip original parameters at or before the fragment origin.
        [](double key,const Knot& k){return key<k.x;});
    const auto end=std::lower_bound(begin,source.end(),last,
        // Exclude the fragment's final parameter, already in the target map.
        [](const Knot& k,double key){return k.x<key;});
    auto out=std::make_shared<BitmapDeviceProfile>();
    out->opacity=profile->opacity;out->tilt_x=profile->tilt_x;out->tilt_y=profile->tilt_y;
    out->velocity=profile->velocity;out->rotation=profile->rotation;out->incoming_angle=profile->incoming_angle;
    out->knots.reserve(std::min(bitmap_device_knot_limit,target.size()+profile->knots.size()+static_cast<std::size_t>(end-begin)));
    // Publish only strictly ordered normalized coordinates within the knot budget.
    const auto append=[&](BitmapDeviceKnot k,double position) {
        if (!(position>=0 && position<=1) || (!out->knots.empty() && !(position>out->knots.back().position)))
            throw std::invalid_argument("Knife device mapping below coordinate resolution");
        if (out->knots.size()>=bitmap_device_knot_limit) throw std::length_error("Knife device knot budget exceeded");
        k.position=position;out->knots.push_back(k);
    };
    double old=evaluate(source,first),pos=0;
    append(profile->at(old),0);
    auto knot=std::upper_bound(profile->knots.begin(),profile->knots.end(),old,
        // Skip signals outside the retained original arc interval.
        [](double key,const BitmapDeviceKnot& k){return key<k.position;});
    auto original=begin;std::size_t dst=1U;
    while (dst<target.size()) {
        const double parameter=original!=end?std::min(original->x,target[dst].x):target[dst].x;
        if (original!=end && original->x==parameter) ++original;
        if (target[dst].x==parameter) ++dst;
        const double next=evaluate(source,parameter),position=evaluate(target,parameter);
        if (!(next>old && position>pos)) throw std::invalid_argument("Knife device map below coordinate resolution");
        // Insert each stored signal breakpoint using its exact original value.
        while (knot!=profile->knots.end() && knot->position<next) {
            const double mapped=std::lerp(pos,position,(knot->position-old)/(next-old));
            if (!(mapped<position)) throw std::invalid_argument("Knife device knots below coordinate resolution");
            append(*knot,mapped);++knot;
        }
        if (knot!=profile->knots.end() && knot->position==next) {append(*knot,position);++knot;}
        else append(profile->at(next),position);
        old=next;pos=position;
    }
    out->validate();return out;
}
// Project a retained endpoint onto the original sampled chord that contains its
// canonical parameter. This also handles nonlinear parameterization of a line.
[[nodiscard]] inline double projected_arc(const VectorGeometry& geometry,std::size_t ci,
        std::span<const Knot> parameters,double t,VectorPoint endpoint) {
    const auto& arc=geometry.arc_lengths()[ci];const auto& points=geometry.samples()[ci];
    const auto i=std::lower_bound(parameters.begin(),parameters.end(),t,
        // Locate the original chord in the canonical parameter domain.
        [](const Knot& k,double key){return k.x<key;});
    if (i==parameters.end()) throw std::invalid_argument("Knife endpoint outside source parameters");
    const auto n=static_cast<std::size_t>(i-parameters.begin());
    if (i->x==t) return arc[n];
    if (!n) throw std::invalid_argument("Knife endpoint before source parameters");
    const auto a=points[n-1U],b=points[n];const double dx=b.x-a.x,dy=b.y-a.y,d=dx*dx+dy*dy;
    if (!(d>0)) throw std::invalid_argument("Collapsed Knife source chord");
    const double u=std::clamp(((endpoint.x-a.x)*dx+(endpoint.y-a.y)*dy)/d,0.0,1.0);
    return std::lerp(arc[n-1U],arc[n],u);
}
// Compose current fragment coordinates with the original sampled stroke. Retain
// exact source chord endpoints and arc distances rather than re-tessellating.
[[nodiscard]] inline VectorGeometryPtr retain_stroke_phase(const VectorGeometry& source,std::size_t ci,
        VectorGeometryPtr fragment,std::span<const Range> ranges,double first,double last,
        std::span<const WidthStop> source_width,std::shared_ptr<const BitmapDeviceProfile> source_device,
        std::span<const WidthStop> local_width,std::shared_ptr<const BitmapDeviceProfile> local_device) {
    const auto& arc=source.arc_lengths().at(ci);const double total=arc.back();
    if (!(total>0) || !(fragment->arc_lengths().front().back()>0))
        throw std::invalid_argument("Knife phase requires nondegenerate source and fragment");
    std::vector<StrokePhaseKnot> current;
    // Reject collapsed coordinate maps instead of assigning ambiguous cycles.
    const auto append=[&](double local,double old) {
        if ((!current.empty() && !(local>current.back().local && old>current.back().source)) || current.size()>=vector_sample_limit)
            throw std::length_error("Knife phase map resolution exceeded");
        current.push_back({local,old});
    };
    if (source.contours()[ci].cubic) {
        const auto original=arc_map(source,ci,{},1.0),target=arc_map(*fragment,0,ranges,1.0);
        const double lo=target.front().x,hi=target.back().x;
        first=projected_arc(source,ci,original,lo,fragment->samples().front().front());
        last=projected_arc(source,ci,original,hi,fragment->samples().front().back());
        std::vector<Knot> restricted{{lo,first}};
        for (std::size_t i=1;i+1U<original.size();++i) if (original[i].x>lo && original[i].x<hi)
            restricted.push_back({original[i].x,arc[i]});
        restricted.push_back({hi,last});
        for (std::size_t i=1;i<restricted.size();++i) if (!(restricted[i].y>restricted[i-1U].y))
            throw std::invalid_argument("Knife source chord projection is not monotone");
        std::size_t a=0,b=0;
        while (a<restricted.size() || b<target.size()) {
            const double x=a==restricted.size()?target[b].x:b==target.size()?restricted[a].x:std::min(restricted[a].x,target[b].x);
            append(evaluate(target,x),evaluate(restricted,x));
            if (a<restricted.size() && restricted[a].x==x) ++a;
            if (b<target.size() && target[b].x==x) ++b;
        }
    } else {
        const auto& local=fragment->arc_lengths().front();
        append(0,first);std::size_t n=1;
        // Original polyline anchors are also fragment anchors, apart from duplicates.
        double previous=first;
        for (const double x:arc) if (x>previous && x<last) {
            while (n+1U<local.size() && local[n]==local[n-1U]) ++n;
            if (n+1U>=local.size()) throw std::invalid_argument("Knife polyline phase anchor mismatch");
            append(local[n++]/local.back(),x);previous=x;
        }
        append(1,last);
    }
    if (!(first>=0 && first<last && last<=total)) throw std::invalid_argument("Invalid Knife source phase interval");
    StrokeLineage p;
    const auto& lineage=source.stroke_lineage();
    const StrokeLineage* previous=lineage.get();
    if (previous && !previous->runs.empty()) {
        // A compound open contour has exactly one complete normalized replay interval.
        const auto it=std::find_if(previous->runs.begin(),previous->runs.end(),
            // Locate the original owner contour without changing paint order.
            [ci](const StrokeLineage& run){return run.contour==ci;});
        if (it==previous->runs.end() || it->exclusive_end) throw std::invalid_argument("Missing open Knife replay contour");
        previous=&*it;
    }
    if (previous) {
        p.total=previous->total;p.prior=previous->prior;
        if (previous->original_width(source_width)) p.source_width=previous->source_width;
        if (previous->original_device(source_device)) p.source_device=previous->source_device;
        // Compose both piecewise-linear maps at every inherited breakpoint.
        const auto push=[&](double x,double y) {
            if (p.map.size()>=vector_sample_limit || (!p.map.empty() && !(x>p.map.back().local && y>p.map.back().source)))
                throw std::length_error("Repeated Knife phase map resolution exceeded");
            p.map.push_back({x,y});
        };
        double start=current.front().source/total;
        push(0,previous->source_at(start));
        for (std::size_t i=1;i<current.size();++i) {
            const auto a=current[i-1U],b=current[i];const double end=b.source/total;
            if (!(end>start)) throw std::invalid_argument("Collapsed repeated Knife phase interval");
            const auto at=std::upper_bound(previous->map.begin(),previous->map.end(),start,
                // Skip inherited knots at or before the current interval start.
                [](double key,const StrokePhaseKnot& k){return key<k.local;});
            for (auto k=at;k!=previous->map.end() && k->local<end;++k)
                push(std::lerp(a.local,b.local,(k->local-start)/(end-start)),k->source);
            push(b.local,previous->source_at(end));start=end;
        }
        const auto begin=std::upper_bound(previous->points.begin(),previous->points.end(),p.first(),
            // Include the original endpoint immediately before or at the retained start.
            [](double key,const StrokeSourcePoint& k){return key<k.arc;});
        const auto end=std::lower_bound(begin,previous->points.end(),p.last(),
            // Include the first endpoint at or beyond the retained end.
            [](const StrokeSourcePoint& k,double key){return k.arc<key;});
        if (begin==previous->points.begin() || end==previous->points.end()) throw std::logic_error("Invalid inherited Knife chord range");
        auto chord_start=begin-1;
        // Retain the incoming chord for an exact angular-dab boundary.
        if (p.source_device && p.source_device->incoming_angle && chord_start!=previous->points.begin() && chord_start->arc==p.first()) --chord_start;
        p.points.assign(chord_start,end+1);
    } else {
        p.total=total;p.map=std::move(current);
        p.source_width=std::vector<WidthStop>(source_width.begin(),source_width.end());p.source_device=std::move(source_device);
        for (std::size_t i=0;i<ci;++i) p.prior.push_back({source.arc_lengths()[i].back(),source.contours()[i].closed});
        const auto begin=std::upper_bound(arc.begin(),arc.end(),first),end=std::lower_bound(begin,arc.end(),last);
        if (begin==arc.begin() || end==arc.end()) throw std::logic_error("Invalid Knife chord range");
        const auto& points=source.samples()[ci];
        auto start=begin-1;
        if (p.source_device && p.source_device->incoming_angle && *start==first && first>0) {
            while (start!=arc.begin() && *start==first) --start;
        }
        for (auto i=start;i!=end+1;++i) if (p.points.empty() || *i>p.points.back().arc)
            p.points.push_back({points[static_cast<std::size_t>(i-arc.begin())],*i});
    }
    if (p.source_width) p.local_width.assign(local_width.begin(),local_width.end());
    if (p.source_device) p.local_device=std::move(local_device);
    return with_stroke_lineage(*fragment,std::move(p));
}
} // namespace cs::curve_width
