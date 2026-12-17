#pragma once

#include "document.hpp"
#include "curve_width.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <span>
#include <stdexcept>
#include <vector>

namespace cs {
// Alignment uses the outer control bounds of each selected object.
enum class VectorAlign { Left, CenterX, Right, Top, CenterY, Bottom, DistributeX, DistributeY };
// Compute a checked integer translation between the corresponding half-open rectangle anchors.
[[nodiscard]] inline Point alignment_delta(Rect source,Rect target,VectorAlign operation) {
    if (source.w<=0 || source.h<=0 || target.w<=0 || target.h<=0 || operation>VectorAlign::Bottom)
        throw std::invalid_argument("Invalid single-object alignment");
    const std::int64_t dx=static_cast<std::int64_t>(target.x)-source.x,dy=static_cast<std::int64_t>(target.y)-source.y;
    const std::int64_t dw=static_cast<std::int64_t>(target.w)-source.w,dh=static_cast<std::int64_t>(target.h)-source.h;
    // Match lround half-away-from-zero for centers without floating point.
    const auto half=[](std::int64_t v) noexcept {return v/2+v%2;};
    std::int64_t x=0,y=0;
    switch (operation) {
        case VectorAlign::Left:x=dx;break;
        case VectorAlign::CenterX:x=half(dx*2+dw);break;
        case VectorAlign::Right:x=dx+dw;break;
        case VectorAlign::Top:y=dy;break;
        case VectorAlign::CenterY:y=half(dy*2+dh);break;
        case VectorAlign::Bottom:y=dy+dh;break;
        default:throw std::invalid_argument("Invalid alignment operation");
    }
    if (x<std::numeric_limits<int>::min() || x>std::numeric_limits<int>::max() ||
        y<std::numeric_limits<int>::min() || y>std::numeric_limits<int>::max()) throw std::overflow_error("Alignment delta outside coordinate range");
    return {static_cast<int>(x),static_cast<int>(y)};
}
// Validate the inclusive contiguous range before modifying a temporary list.
inline void validate_vector_range(std::span<const Graphic> graphics,std::size_t first,std::size_t last,std::size_t minimum=1U) {
    if (first>last || last>=graphics.size() || last-first+1U<minimum) throw std::invalid_argument("Invalid object range");
}
// Replace a contiguous range with one reversible nested object group.
[[nodiscard]] inline std::vector<Graphic> group_range(std::vector<Graphic> graphics,std::size_t first,std::size_t last) {
    validate_vector_range(graphics,first,last,2U);
    const auto begin=graphics.begin()+static_cast<std::ptrdiff_t>(first),end=graphics.begin()+static_cast<std::ptrdiff_t>(last+1U);
    auto group=group_graphic(std::vector<Graphic>(begin,end));
    const auto position=graphics.erase(begin,end);graphics.insert(position,std::move(group));validate_graphics(graphics);return graphics;
}
// Release a group or a Boolean expression back to its editable operands.
[[nodiscard]] inline std::vector<Graphic> release_container(std::vector<Graphic> graphics,std::size_t index) {
    validate_vector_range(graphics,index,index);
    const auto children=graphics[index].children;
    if (!children) throw std::invalid_argument("Select a group or Boolean object");
    if (graphics[index].object_appearance) throw std::invalid_argument("Clear container appearance before releasing its children");
    if (children->size()>max_graphics_per_layer-graphics.size()+1U) throw std::length_error("Too many released objects");
    const auto at=graphics.erase(graphics.begin()+static_cast<std::ptrdiff_t>(index));
    graphics.insert(at,children->begin(),children->end());validate_graphics(graphics);return graphics;
}
// Replace exactly two adjacent shapes with a binary Boolean expression.
[[nodiscard]] inline std::vector<Graphic> boolean_range(std::vector<Graphic> graphics,std::size_t first,PathBoolean op,Pixel fill) {
    if (first>=graphics.size() || graphics.size()-first<2U) throw std::invalid_argument("Select two adjacent closed objects");
    auto combined=boolean_graphic(graphics[first],graphics[first+1U],op,fill);
    graphics[first]=std::move(combined);graphics.erase(graphics.begin()+static_cast<std::ptrdiff_t>(first+1U));validate_graphics(graphics);return graphics;
}
// Combine closed geometry into an editable even-odd compound path.
[[nodiscard]] inline std::vector<Graphic> compound_range(std::vector<Graphic> graphics,std::size_t first,std::size_t last,Pixel fill) {
    validate_vector_range(graphics,first,last,2U);
    std::vector<VectorContour> contours;std::size_t nodes=0;
    for (std::size_t i=first;i<=last;++i) {
        if (graphics[i].typography || graphics[i].object_appearance) throw std::invalid_argument("Convert text and clear object presentation before combining");
        const auto shape=as_vector_path(graphics[i]);
        if (!shape.geometry->all_closed()) throw std::invalid_argument("Compound paths require closed contours");
        if (shape.geometry->node_count()>vector_node_limit-nodes || shape.geometry->contours().size()>vector_contour_limit-contours.size())
            throw std::length_error("Compound path exceeds point or contour budget");
        nodes+=shape.geometry->node_count();contours.insert(contours.end(),shape.geometry->contours().begin(),shape.geometry->contours().end());
    }
    graphics[first]=path_graphic(make_vector_geometry(std::move(contours)),0,fill,1,true);
    graphics.erase(graphics.begin()+static_cast<std::ptrdiff_t>(first+1U),graphics.begin()+static_cast<std::ptrdiff_t>(last+1U));
    validate_graphics(graphics);return graphics;
}
// Break a compound path into separate styled contours; holes become independent fills.
[[nodiscard]] inline std::vector<Graphic> break_compound(std::vector<Graphic> graphics,std::size_t index) {
    validate_vector_range(graphics,index,index);
    const auto& original=graphics[index];
    if (!original.geometry || original.typography || original.object_appearance || original.geometry->contours().size()<2U)
        throw std::invalid_argument("Select a multi-contour path, not editable text");
    if (original.geometry->contours().size()>max_graphics_per_layer-graphics.size()+1U) throw std::length_error("Too many released paths");
    std::vector<Graphic> released;released.reserve(original.geometry->contours().size());
    for (std::size_t ci=0;ci<original.geometry->contours().size();++ci) {
        const auto& contour=original.geometry->contours()[ci];
        auto item=original;item.geometry=make_vector_geometry({contour},original.geometry->nonzero());
        if (const auto& phase=original.geometry->stroke_lineage()) {
            StrokeLineage lineage;
            for (const auto& run:phase->runs) if (run.contour==ci) {
                lineage.runs.push_back(run);lineage.runs.back().contour=0;
            }
            if (!contour.closed) {
                if (lineage.runs.size()!=1U) throw std::invalid_argument("Invalid open replay partition");
                item.geometry=with_stroke_lineage(*item.geometry,std::move(lineage.runs.front()));
            } else item.geometry=with_stroke_lineage(*item.geometry,std::move(lineage));
        }
        item.bounds=item.geometry->bounds();
        if (!contour.closed) item.filled=false;
        released.push_back(std::move(item));
    }
    const auto at=graphics.erase(graphics.begin()+static_cast<std::ptrdiff_t>(index));graphics.insert(at,released.begin(),released.end());
    validate_graphics(graphics);return graphics;
}
// Move a range to aligned bounds or evenly spaced bounding-box centers, retaining z-order.
[[nodiscard]] inline std::vector<Graphic> align_range(std::vector<Graphic> graphics,std::size_t first,std::size_t last,VectorAlign operation) {
    validate_vector_range(graphics,first,last,2U);
    if (operation>VectorAlign::DistributeY) throw std::invalid_argument("Unknown alignment");
    int l=graphics[first].bounds.x,t=graphics[first].bounds.y,r=l,b=t;
    for (std::size_t i=first;i<=last;++i) {
        const auto q=graphics[i].bounds;l=std::min(l,q.x);t=std::min(t,q.y);r=std::max(r,q.x+q.w);b=std::max(b,q.y+q.h);
    }
    if (operation==VectorAlign::DistributeX || operation==VectorAlign::DistributeY) {
        validate_vector_range(graphics,first,last,3U);
        const bool horizontal=operation==VectorAlign::DistributeX;
        // Use doubled centers to retain half-pixel center information before final integer translation.
        const auto center=[&](std::size_t i) {const auto q=graphics[i].bounds;return horizontal?2*q.x+q.w:2*q.y+q.h;};
        std::vector<std::size_t> order(last-first+1U);std::iota(order.begin(),order.end(),first);
        // Keep equal centers in stacking order for deterministic tie handling.
        std::stable_sort(order.begin(),order.end(),[&](std::size_t a,std::size_t z){return center(a)<center(z);});
        const int start=center(order.front()),end=center(order.back());
        for (std::size_t i=1;i+1U<order.size();++i) {
            const int delta=static_cast<int>(std::lround((start+(end-start)*static_cast<double>(i)/static_cast<double>(order.size()-1U)-center(order[i]))/2.0));
            graphics[order[i]]=translate_graphic(std::move(graphics[order[i]]),horizontal?Point{delta,0}:Point{0,delta});
        }
    } else for (std::size_t i=first;i<=last;++i) {
        const auto q=graphics[i].bounds;Point d{};
        switch (operation) {
            case VectorAlign::Left:d.x=l-q.x;break;
            case VectorAlign::CenterX:d.x=static_cast<int>(std::lround((l+r-2*q.x-q.w)*0.5));break;
            case VectorAlign::Right:d.x=r-q.x-q.w;break;
            case VectorAlign::Top:d.y=t-q.y;break;
            case VectorAlign::CenterY:d.y=static_cast<int>(std::lround((t+b-2*q.y-q.h)*0.5));break;
            case VectorAlign::Bottom:d.y=b-q.y-q.h;break;
            case VectorAlign::DistributeX:case VectorAlign::DistributeY:break;
        }
        if (d.x || d.y) graphics[i]=translate_graphic(std::move(graphics[i]),d);
    }
    validate_graphics(graphics);return graphics;
}
// Apply one checked affine operation to all objects in a temporary list.
[[nodiscard]] inline std::vector<Graphic> affine_range(std::vector<Graphic> graphics,std::size_t first,std::size_t last,VectorAffine map) {
    validate_vector_range(graphics,first,last);validate_affine(map);
    for (std::size_t i=first;i<=last;++i) graphics[i]=affine_graphic(std::move(graphics[i]),map);
    validate_graphics(graphics);return graphics;
}
// Replace a control point while keeping the exact cubic sequence and contour type.
[[nodiscard]] inline Graphic move_path_control(Graphic graphic,std::size_t contour,std::size_t index,VectorPoint position) {
    if (graphic.typography) throw std::invalid_argument("Convert text to paths before node editing");
    graphic=as_vector_path(std::move(graphic));auto paths=graphic.geometry->contours();
    if (contour>=paths.size() || index>=paths[contour].nodes.size() || !valid_vector_point(position)) throw std::invalid_argument("Invalid control point");
    if (paths[contour].nodes[index].x==position.x && paths[contour].nodes[index].y==position.y) return graphic;
    require_stroke_rebuild_allowed(*graphic.geometry);
    paths[contour].nodes[index]=position;
    graphic.geometry=make_vector_geometry(std::move(paths),graphic.geometry->nonzero());graphic.bounds=graphic.geometry->bounds();validate_graphic(graphic);return graphic;
}
// Split a cubic exactly at t=1/2, or insert a midpoint on a linear segment.
[[nodiscard]] inline Graphic split_path_segment(Graphic graphic,std::size_t contour,std::size_t segment) {
    if (graphic.typography) throw std::invalid_argument("Convert text to paths before node editing");
    graphic=as_vector_path(std::move(graphic));auto paths=graphic.geometry->contours();
    if (contour>=paths.size()) throw std::out_of_range("Invalid contour index");
    auto& c=paths[contour];auto& v=c.nodes;
    if (c.cubic) {
        if (segment>=(v.size()-1U)/3U) throw std::out_of_range("Invalid cubic segment index");
        const auto i=segment*3U;const auto a=v[i],b=v[i+1U],d=v[i+3U],z=v[i+2U];
        const auto ab=vector_mid(a,b),bc=vector_mid(b,z),cd=vector_mid(z,d),abc=vector_mid(ab,bc),bcd=vector_mid(bc,cd),m=vector_mid(abc,bcd);
        if (v.size()>vector_node_limit-3U) throw std::length_error("Too many path controls");
        v[i+1U]=ab;v[i+2U]=abc;v[i+3U]=m;
        v.insert(v.begin()+static_cast<std::ptrdiff_t>(i+4U),{bcd,cd,d});
    } else {
        if (segment>=v.size() || (!c.closed && segment==v.size()-1U)) throw std::out_of_range("Invalid line segment index");
        const auto m=vector_mid(v[segment],v[(segment+1U)%v.size()]);
        v.insert(v.begin()+static_cast<std::ptrdiff_t>(segment+1U),m);
    }
    auto target=make_vector_geometry(std::move(paths),graphic.geometry->nonzero());
    const auto source=graphic.geometry;
    if (source->stroke_lineage()) target=curve_width::retain_refined_split(std::move(target),*source,contour,segment);
    else if ((graphic.bitmap_brush || graphic.stroke_pattern!=StrokePattern::Solid) && graphic.stroke_placement==StrokePlacement::Center &&
        !equivalent_split_trace(*source,*target,contour) &&
        std::all_of(source->arc_lengths().begin(),source->arc_lengths().end(),
            // Degenerate contours cannot own a nonempty replay interval.
            [](const auto& arc){return arc.back()>0;})) {
        target=curve_width::retain_initial_split(std::move(target),source,contour,segment,graphic.width_profile,
            graphic.bitmap_brush?graphic.bitmap_brush->device:nullptr);
    } else if (!graphic.width_profile.empty() && source->contours().size()==1U && source->contours().front().cubic &&
        !equivalent_split_trace(*source,*target,contour)) {
        graphic.width_profile=curve_width::remap_split_profile(graphic.width_profile,*source,*target,segment);
    }
    graphic.geometry=std::move(target);graphic.bounds=graphic.geometry->bounds();validate_graphic(graphic);return graphic;
}
// Remove a polyline node or one cubic segment while keeping a valid contour.
[[nodiscard]] inline Graphic remove_path_element(Graphic graphic,std::size_t contour,std::size_t index) {
    if (graphic.typography) throw std::invalid_argument("Convert text to paths before node editing");
    graphic=as_vector_path(std::move(graphic));auto paths=graphic.geometry->contours();
    if (contour>=paths.size()) throw std::out_of_range("Invalid contour index");
    require_stroke_rebuild_allowed(*graphic.geometry);
    auto& c=paths[contour];auto& nodes=c.nodes;
    if (c.cubic) {
        const std::size_t count=(nodes.size()-1U)/3U;
        if (count<=1U || index>=count) throw std::invalid_argument("Cannot remove this cubic segment");
        const auto first=nodes.begin()+static_cast<std::ptrdiff_t>(index==0U?0U:3U*index+1U);
        nodes.erase(first,first+3);
    } else {
        if (index>=nodes.size() || nodes.size()<=(c.closed?3U:2U)) throw std::invalid_argument("Cannot remove this polyline node");
        nodes.erase(nodes.begin()+static_cast<std::ptrdiff_t>(index));
    }
    graphic.geometry=make_vector_geometry(std::move(paths),graphic.geometry->nonzero());graphic.bounds=graphic.geometry->bounds();validate_graphic(graphic);return graphic;
}
// Change path closure; invalid closed contour cardinalities are rejected by the factory.
[[nodiscard]] inline Graphic close_vector_path(Graphic graphic,bool closed) {
    if (graphic.typography) throw std::invalid_argument("Convert text to paths before node editing");
    graphic=as_vector_path(std::move(graphic));auto paths=graphic.geometry->contours();
    // Do not rebuild an unchanged closure or reveal hidden winding bridges.
    if (std::all_of(paths.begin(),paths.end(),[closed](const VectorContour& c){return c.closed==closed;})) return graphic;
    require_stroke_rebuild_allowed(*graphic.geometry);
    for (auto& c:paths) c.closed=closed;
    graphic.geometry=make_vector_geometry(std::move(paths),graphic.geometry->nonzero());graphic.bounds=graphic.geometry->bounds();
    if (!closed) graphic.filled=false;
    validate_graphic(graphic);return graphic;
}
// Map each source chord and width breakpoint to its unchanged joined chord.
inline void append_join_width(std::vector<curve_width::Knot>& desired,const Graphic& source,
        const VectorGeometry& joined,std::size_t offset,int nominal_width) {
    const auto& arc=source.geometry->arc_lengths().front();
    const auto& dst=joined.arc_lengths().front();
    const auto& points=source.geometry->samples().front();
    const auto& samples=joined.samples().front();
    if (!(arc.back()>0) || !(dst.back()>0) || offset>dst.size() || arc.size()>dst.size()-offset)
        throw std::invalid_argument("Join width requires nondegenerate matching sampled paths");
    // Merge equal seam coordinates only when the width is continuous there.
    const auto append=[&](double x,double y) {
        if (!desired.empty() && x<=desired.back().x) {
            if (x==desired.back().x && y==desired.back().y) return;
            throw std::invalid_argument("Join width discontinuity or collapsed coordinate");
        }
        desired.push_back({x,y});
    };
    // Normalize absolute source widths into the common nominal diameter.
    const auto normalize=[&](double factor){return (factor*source.stroke_width)/nominal_width;};
    auto knot=source.width_profile.begin();
    double old=0,pos=dst[offset]/dst.back()*65535.0;
    append(pos,normalize(width_factor(source.width_profile,0)));
    if (knot!=source.width_profile.end() && knot->position==0) ++knot;
    for (std::size_t i=0;i<arc.size();++i) {
        if (points[i].x!=samples[offset+i].x || points[i].y!=samples[offset+i].y)
            throw std::invalid_argument("Join changed the source sampled trace");
        const double next=arc[i]/arc.back()*65535.0,end=dst[offset+i]/dst.back()*65535.0;
        if (arc[i]==0 && i==0) continue;
        if (next==old && end==pos) continue;
        if (!(next>old && end>pos)) throw std::invalid_argument("Join width chord below coordinate resolution");
        while (knot!=source.width_profile.end() && knot->position<next) {
            const double x=std::lerp(pos,end,(knot->position-old)/(next-old));
            if (!(x>pos && x<end)) throw std::invalid_argument("Join width breakpoint below coordinate resolution");
            append(x,normalize(knot->factor));++knot;
        }
        append(end,normalize(width_factor(source.width_profile,next)));
        if (knot!=source.width_profile.end() && knot->position==next) ++knot;
        old=next;pos=end;
    }
}
// Elevate an open polyline to cubic segments without rounding control coordinates.
// Repeated endpoint controls trace exactly the same oriented straight segments.
[[nodiscard]] inline VectorContour cubic_join_contour(VectorContour contour){
    if(contour.cubic)return contour;
    if(contour.closed||contour.nodes.size()<2U||contour.nodes.size()-1U>(vector_node_limit-1U)/3U)
        throw std::length_error("Cubic join contour exceeds node budget");
    std::vector<VectorPoint> nodes;nodes.reserve(1U+3U*(contour.nodes.size()-1U));nodes.push_back(contour.nodes.front());
    for(std::size_t i=1;i<contour.nodes.size();++i){nodes.push_back(contour.nodes[i-1U]);nodes.push_back(contour.nodes[i]);nodes.push_back(contour.nodes[i]);}
    contour.nodes=std::move(nodes);contour.cubic=true;return contour;
}
namespace path_join {
// Compare all captured input channels and response settings, independent of allocation.
[[nodiscard]] inline bool same_signals(const BitmapDeviceProfile& a,const BitmapDeviceProfile& b) noexcept {
    return a.opacity==b.opacity && a.tilt_x==b.tilt_x && a.tilt_y==b.tilt_y && a.velocity==b.velocity &&
        a.rotation==b.rotation && a.incoming_angle==b.incoming_angle && std::ranges::equal(a.knots,b.knots,
            // A saved copy of the exact source curve must remain eligible for rejoining.
            [](const BitmapDeviceKnot& x,const BitmapDeviceKnot& y) {
                return x.position==y.position && x.pressure==y.pressure && x.tilt_x==y.tilt_x && x.tilt_y==y.tilt_y &&
                    x.velocity==y.velocity && x.rotation==y.rotation;
            });
}
// Compare one bitmap or the complete retained GIH payload, including rank rules and seed.
[[nodiscard]] inline bool same_tip(const BitmapBrush& a,const BitmapBrush& b) noexcept {
    // Compare the actual sample codes, including transparent pixels.
    const auto same_image=[](const VectorTexturePtr& x,const VectorTexturePtr& y) {
        return x==y || (x && y && x->width()==y->width() && x->height()==y->height() && std::ranges::equal(x->pixels(),y->pixels()));
    };
    if (a.spacing!=b.spacing || a.tint!=b.tint || !same_image(a.image,b.image)) return false;
    if (a.pipe==b.pipe) return true;
    if (!a.pipe || !b.pipe || a.pipe->seed()!=b.pipe->seed()) return false;
    const auto& x=a.pipe->source()->pipe;const auto& y=b.pipe->source()->pipe;
    return x.name==y.name && x.parameters==y.parameters && std::ranges::equal(x.cells,y.cells,
        // Interchange attributes are retained even when two cells render identically.
        [&](const GbrBrush& l,const GbrBrush& r) {
            return l.mask==r.mask && l.name==r.name && l.spacing_percent==r.spacing_percent &&
                l.source_version==r.source_version && same_image(l.image,r.image);
        });
}
// Recombine adjacent intervals of one retained open stroke in increasing source order.
[[nodiscard]] inline StrokeLineage replay(const Graphic& a,const Graphic& b,double seam) {
    const auto& x=*a.geometry->stroke_lineage();const auto& y=*b.geometry->stroke_lineage();
    if (!x.runs.empty() || !y.runs.empty() || x.total!=y.total || x.last()!=y.first() || !(seam>0 && seam<1) ||
        !x.original_width(a.width_profile) || !y.original_width(b.width_profile) || x.source_width!=y.source_width ||
        !std::ranges::equal(x.prior,y.prior,
            // Previous contours determine the absolute ordinal of the first dab.
            [](auto l,auto r){return l.length==r.length && l.closed==r.closed;}))
        throw std::invalid_argument("Join needs adjacent Knife fragments with matching original profiles");
    const auto left=a.bitmap_brush?a.bitmap_brush->device:nullptr,right=b.bitmap_brush?b.bitmap_brush->device:nullptr;
    if (left || right || x.source_device || y.source_device) {
        if (!x.original_device(left) || !y.original_device(right) || !same_signals(*x.source_device,*y.source_device))
            throw std::invalid_argument("Different captured gestures cannot share a replay interval");
    }
    StrokeLineage out=x;
    // The overlap is one vertex, an entire cut chord, or the angular input chord and vertex.
    const auto start=std::lower_bound(x.points.begin(),x.points.end(),y.points.front().arc,
        // Match by source coordinate and then require exact point agreement.
        [](const StrokeSourcePoint& p,double at){return p.arc<at;});
    const auto overlap=static_cast<std::size_t>(x.points.end()-start);
    if (!overlap || overlap>=y.points.size() || !std::equal(start,x.points.end(),y.points.begin(),
        // No snapping of independently transformed endpoints.
        [](const auto& l,const auto& r){return l.arc==r.arc && l.point.x==r.point.x && l.point.y==r.point.y;}))
        throw std::invalid_argument("Knife fragment source chords disagree");
    if (y.points.size()-overlap>vector_sample_limit-x.points.size() || y.map.size()-1U>vector_sample_limit-x.map.size())
        throw std::length_error("Combined stroke replay exceeds the sample budget");
    out.points.insert(out.points.end(),y.points.begin()+static_cast<std::ptrdiff_t>(overlap),y.points.end());
    for (auto& k:out.map) k.local*=seam;
    for (std::size_t i=1;i<y.map.size();++i) out.map.push_back({std::lerp(seam,1.,y.map[i].local),y.map[i].source});
    return out;
}
// Join two local captured signal curves. Preserve incoming speed at a coincident seam.
[[nodiscard]] inline std::shared_ptr<const BitmapDeviceProfile> signals(const BitmapBrush& a,const BitmapBrush& b,
        double end,double start) {
    if (!a.device && !b.device) return {};
    if (!a.device || !b.device || !(end>0 && end<=start && start<1))
        throw std::invalid_argument("Join requires two matching nondegenerate captured strokes");
    const auto& x=*a.device;const auto& y=*b.device;
    if (x.opacity!=y.opacity || x.tilt_x!=y.tilt_x || x.tilt_y!=y.tilt_y || x.velocity!=y.velocity ||
        x.rotation!=y.rotation || x.incoming_angle!=y.incoming_angle)
        throw std::invalid_argument("The device channels and opacity response must match");
    const auto& l=x.knots.back();const auto& r=y.knots.front();
    if (end==start && (l.pressure!=r.pressure || l.tilt_x!=r.tilt_x || l.tilt_y!=r.tilt_y || l.rotation!=r.rotation))
        throw std::invalid_argument("Captured signals are discontinuous at the join");
    if (end!=start && x.velocity) throw std::invalid_argument("A new connector has no recorded velocity");
    if (x.knots.size()+y.knots.size()-static_cast<std::size_t>(end==start)>bitmap_device_knot_limit)
        throw std::length_error("Joined device profile exceeds the knot budget");
    auto out=std::make_shared<BitmapDeviceProfile>(x);
    for (auto& k:out->knots) k.position*=end;
    for (std::size_t i=end==start?1U:0U;i<y.knots.size();++i) {
        auto k=y.knots[i];k.position=std::lerp(start,1.,k.position);out->knots.push_back(k);
    }
    out->validate();return out;
}
} // namespace path_join
// Join two compatible open paths; retain continuous solid profiles within the wire error bound.
[[nodiscard]] inline Graphic join_vector_paths(Graphic a,Graphic b) {
    if (a.typography || b.typography) throw std::invalid_argument("Convert text before joining");
    validate_graphic(a);validate_graphic(b);
    if (!a.visible || a.locked || !b.visible || b.locked) throw std::invalid_argument("Join requires editable paths");
    a=as_vector_path(std::move(a));b=as_vector_path(std::move(b));
    if (a.geometry->contours().size()!=1U || b.geometry->contours().size()!=1U) throw std::invalid_argument("Join requires two single-contour paths");
    const bool retained=static_cast<bool>(a.geometry->stroke_lineage());
    if (retained!=static_cast<bool>(b.geometry->stroke_lineage()) || a.bitmap_brush.has_value()!=b.bitmap_brush.has_value() ||
        ((retained || a.bitmap_brush) && a.stroke_width!=b.stroke_width) ||
        (a.bitmap_brush && !path_join::same_tip(*a.bitmap_brush,*b.bitmap_brush)))
        throw std::invalid_argument("Join requires matching bitmap tips, spacing, width and replay mode");
    require_stroke_rebuild_allowed(*a.geometry);require_stroke_rebuild_allowed(*b.geometry);
    const bool profiled=!a.width_profile.empty() || !b.width_profile.empty() || a.stroke_width!=b.stroke_width;
    // Do not silently discard the second path's independent paint or compositing state.
    if(a.stroke!=b.stroke||a.nib_aspect!=b.nib_aspect||a.nib_angle!=b.nib_angle||
        a.stroke_pattern!=b.stroke_pattern||a.stroke_placement!=b.stroke_placement||
        !equal_texture_pattern(a.stroke_texture,b.stroke_texture)||a.object_appearance||b.object_appearance)
        throw std::invalid_argument("Join requires matching stroke appearance without independent masks/effects");
    if(profiled&&!retained&&!a.bitmap_brush&&(a.stroke_pattern!=StrokePattern::Solid||a.stroke_placement!=StrokePlacement::Center))
        throw std::invalid_argument("Profiled join requires a solid centered stroke");
    auto first=a.geometry->contours().front();auto next=b.geometry->contours().front();
    if (first.closed || next.closed) throw std::invalid_argument("Join requires compatible open paths");
    const bool mixed=first.cubic!=next.cubic;
    if(mixed){first=cubic_join_contour(std::move(first));next=cubic_join_contour(std::move(next));}
    const auto p=first.nodes.back(),q=next.nodes.front();
    if (p.x!=q.x || p.y!=q.y) {
        if (retained) throw std::invalid_argument("Retained stroke endpoints must coincide");
        if (first.cubic) {
            // Exact endpoint controls avoid rounding outside the bridge segment.
            first.nodes.push_back(p);first.nodes.push_back(q);
        }
        first.nodes.push_back(q);
    }
    if (first.nodes.size()>vector_node_limit || next.nodes.size()-1U>vector_node_limit-first.nodes.size()) throw std::length_error("Joined node budget exceeded");
    first.nodes.insert(first.nodes.end(),next.nodes.begin()+1,next.nodes.end());
    auto joined=make_vector_geometry({std::move(first)});
    std::optional<StrokeLineage> phase;
    if (retained || a.bitmap_brush) {
        const auto& arc=joined->arc_lengths().front();
        const auto n=a.geometry->samples().front().size(),m=b.geometry->samples().front().size();
        if (arc.back()<=0 || n>arc.size() || m>arc.size() || n-1U>arc.size()-m)
            throw std::invalid_argument("Invalid join arc mapping");
        const double end=arc[n-1U]/arc.back(),start=arc[arc.size()-m]/arc.back();
        if (retained) phase=path_join::replay(a,b,end);
        if (a.bitmap_brush) a.bitmap_brush->device=path_join::signals(*a.bitmap_brush,*b.bitmap_brush,end,start);
    }
    if (profiled) {
        std::vector<curve_width::Knot> desired;
        const int nominal=std::max(a.stroke_width,b.stroke_width);
        append_join_width(desired,a,*joined,0,nominal);
        if (b.geometry->samples().front().size()>joined->samples().front().size()) throw std::invalid_argument("Join sample mismatch");
        append_join_width(desired,b,*joined,joined->samples().front().size()-b.geometry->samples().front().size(),nominal);
        a.width_profile=curve_width::fit(desired);a.stroke_width=nominal;
    }
    if (phase) {
        phase->local_width=a.width_profile;
        if (a.bitmap_brush) phase->local_device=a.bitmap_brush->device;
        joined=with_stroke_lineage(*joined,std::move(*phase));
    }
    a.geometry=std::move(joined);a.bounds=a.geometry->bounds();validate_graphic(a);return a;
}
} // namespace cs
