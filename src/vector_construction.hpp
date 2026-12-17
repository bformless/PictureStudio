#pragma once

#include <utility>
#include "vector_detail.hpp"
#include "curve_boolean.hpp"
#include "lattice_boolean.hpp"
#include <compare>
#include <map>
#include <istream>
#include <limits>
#include "png_reader.hpp"

namespace cs {
namespace construction {
// Work on sampled polygon coordinates in millionths of a canvas pixel.
inline constexpr long double coordinate_scale=1'000'000.0L;
// The largest grid difference is 4e11, below 2^39 even on MSVC.
static_assert(std::numeric_limits<long double>::radix==2 &&
    vector_coordinate_limit*coordinate_scale*2.0L<=0x1p39L &&
    std::numeric_limits<long double>::digits>=39);
inline constexpr std::size_t edge_limit=1024, slab_limit=32768, work_limit=64'000'000, boundary_limit=65536;
// Integer vertices permit exact matching of independently generated boundary edges.
struct Vertex {
    std::int64_t x=0,y=0;
    auto operator<=>(const Vertex&) const=default;
};
// Convert a bounded coordinate to the construction grid.
[[nodiscard]] inline std::int64_t quantize(long double value) {
    constexpr long double limit=vector_coordinate_limit*coordinate_scale;
    if (!std::isfinite(value) || std::abs(value)>limit+0.5L) throw std::invalid_argument("Construction coordinate exceeds budget");
    return std::llround(value);
}
// Snap input vertices once; the approximation is separate from the exact source controls.
[[nodiscard]] inline Vertex vertex(VectorPoint p) {
    if (!valid_vector_point(p)) throw std::invalid_argument("Invalid construction point");
    return {quantize(p.x*coordinate_scale),quantize(p.y*coordinate_scale)};
}
// Convert an output grid point back to editable image coordinates.
[[nodiscard]] inline VectorPoint point(Vertex p) noexcept {
    return {static_cast<double>(static_cast<long double>(p.x)/coordinate_scale),static_cast<double>(static_cast<long double>(p.y)/coordinate_scale)};
}
// A nonhorizontal directed polygon edge in a particular leaf of a Boolean expression.
struct Edge {
    Vertex lo,hi;
    std::size_t leaf=0;
    int winding=0;
    // Interpolate on the edge without integer products that can overflow.
    [[nodiscard]] long double x_at(long double y) const noexcept {
        const auto x0=static_cast<long double>(lo.x),y0=static_cast<long double>(lo.y);
        return x0+(y-y0)*(static_cast<long double>(hi.x)-x0)/(static_cast<long double>(hi.y)-y0);
    }
};
// A postorder expression node; children have smaller indices than their parent.
struct Expression { bool leaf=false,nonzero=false; std::size_t a=0,b=0; PathBoolean operation=PathBoolean::Union; };
// Collect quantized sampled contours and a compact Boolean expression.
inline std::size_t collect(const Graphic& g,std::vector<Edge>& edges,std::vector<long double>& rows,std::vector<Expression>& expr) {
    if (g.kind==GraphicKind::Boolean) {
        const auto a=collect(g.children->front(),edges,rows,expr),b=collect(g.children->back(),edges,rows,expr);
        expr.push_back({false,false,a,b,g.boolean_op});return expr.size()-1U;
    }
    if (!g.geometry || !g.geometry->all_closed()) throw std::invalid_argument("Construction requires closed paths");
    const auto leaf=expr.size();expr.push_back({true,g.geometry->nonzero(),0,0,PathBoolean::Union});
    for (const auto& contour:g.geometry->samples()) {
        Vertex previous=vertex(contour.back());
        for (const auto p:contour) {
            const auto v=vertex(p);
            if (v!=previous) {
                if (rows.size()>=2U*edge_limit) throw std::length_error("Sampled construction point budget exceeded");
                rows.push_back(static_cast<long double>(previous.y));rows.push_back(static_cast<long double>(v.y));
                if (v.y!=previous.y) {
                    if (edges.size()>=edge_limit) throw std::length_error("Sampled construction edge budget exceeded");
                    if (previous.y<v.y) edges.push_back({previous,v,leaf,1});
                    else edges.push_back({v,previous,leaf,-1});
                }
            }
            previous=v;
        }
    }
    return leaf;
}
// Evaluate the current leaf winding counts in postorder, without rescanning contours.
[[nodiscard]] inline bool occupied(const std::vector<Expression>& expr,const std::vector<int>& winding,std::vector<unsigned char>& values) noexcept {
    for (std::size_t i=0;i<expr.size();++i) {
        const auto& e=expr[i];bool v=false;
        if (e.leaf) v=e.nonzero?winding[i]!=0:(winding[i]%2)!=0;
        else {
            const bool a=values[e.a]!=0,b=values[e.b]!=0;
            switch (e.operation) {
                case PathBoolean::Union:v=a||b;break;
                case PathBoolean::Intersection:v=a&&b;break;
                case PathBoolean::Difference:v=a&&!b;break;
                case PathBoolean::Xor:v=a!=b;break;
            }
        }
        values[i]=static_cast<unsigned char>(v);
    }
    return values.back()!=0;
}
// Store nonhorizontal boundary edges and horizontal interval differences.
class Boundary {
public:
    // Record a directed side; an exactly collapsed segment contributes no edge.
    void side(Vertex a,Vertex b) {
        if (a==b) return;
        if (sides_.size()>=boundary_limit) throw std::length_error("Construction boundary budget exceeded");
        sides_.emplace_back(a,b);
    }
    // Add signed coverage events for a horizontal edge (positive points right).
    void horizontal(std::int64_t y,std::int64_t l,std::int64_t r,int direction) {
        if (l==r) return;
        if (l>r || (direction!=1 && direction!=-1)) throw std::logic_error("Invalid construction interval");
        if (events_>2U*boundary_limit-2U) throw std::length_error("Construction horizontal budget exceeded");
        events_+=2U;
        auto& row=rows_[y];row[l]+=direction;row[r]-=direction;
    }
    // Cancel interior edges, then decompose the balanced directed graph into closed paths.
    [[nodiscard]] VectorGeometryPtr finish() {
        for (const auto& [y,events]:rows_) {
            int coverage=0;std::int64_t last=events.begin()->first;
            for (const auto& [x,delta]:events) {
                if (coverage==1) side({last,y},{x,y});
                else if (coverage==-1) side({x,y},{last,y});
                else if (coverage!=0) throw std::invalid_argument("Overlapping quantized boundaries");
                coverage+=delta;last=x;
            }
            if (coverage!=0) throw std::logic_error("Unbalanced construction row");
        }
        // Each directed side must be consumed once. Balanced degree is a precondition.
        std::map<Vertex,std::vector<std::size_t>> outgoing;
        std::map<Vertex,int> balance;
        for (std::size_t i=0;i<sides_.size();++i) {
            const auto [a,b]=sides_[i];outgoing[a].push_back(i);++balance[a];--balance[b];
        }
        for (const auto& [p,degree]:balance) {static_cast<void>(p);if (degree!=0) throw std::invalid_argument("Unresolved sampled intersection; retain Boolean expression");}
        std::vector<unsigned char> used(sides_.size());std::vector<VectorContour> contours;std::size_t nodes=0;
        for (std::size_t start=0;start<sides_.size();++start) {
            if (used[start]) continue;
            VectorContour c;c.closed=true;const auto first=sides_[start].first;
            std::size_t i=start;Vertex at=first;
            do {
                if (used[i] || sides_[i].first!=at) throw std::logic_error("Invalid construction graph traversal");
                if (nodes+c.nodes.size()>=vector_node_limit) throw std::length_error("Reconstructed path exceeds point budget");
                c.nodes.push_back(point(at));used[i]=1;at=sides_[i].second;
                if (at==first) break;
                const auto found=outgoing.find(at);
                if (found==outgoing.end()) throw std::logic_error("Open construction boundary");
                auto& choices=found->second;
                while (!choices.empty() && used[choices.back()]) choices.pop_back();
                if (choices.empty()) throw std::logic_error("Open construction boundary");
                i=choices.back();choices.pop_back();
            } while (true);
            if (c.nodes.size()<3U) throw std::invalid_argument("Collapsed construction contour");
            if (contours.size()>=vector_contour_limit) throw std::length_error("Reconstructed contour budget exceeded");
            nodes+=c.nodes.size();contours.push_back(std::move(c));
        }
        // Nonzero fill retains the winding of holes and touching directed loops.
        return contours.empty()?VectorGeometryPtr{}:make_vector_geometry(std::move(contours),true);
    }
private:
    std::vector<std::pair<Vertex,Vertex>> sides_;
    std::map<std::int64_t,std::map<std::int64_t,int>> rows_;
    std::size_t events_=0;
};
// Add the intersection event of two nonhorizontal edges if their order reverses.
inline void crossing(const Edge& a,const Edge& b,std::vector<long double>& rows) {
    const auto lo=static_cast<long double>(std::max(a.lo.y,b.lo.y));
    const auto hi=static_cast<long double>(std::min(a.hi.y,b.hi.y));
    if (lo>=hi) return;
    const long double l=a.x_at(lo)-b.x_at(lo),r=a.x_at(hi)-b.x_at(hi);
    if ((l<0 && r>0) || (l>0 && r<0)) {
        if (rows.size()>=slab_limit) throw std::length_error("Construction intersection budget exceeded");
        rows.push_back(lo+(hi-lo)*(-l)/(r-l));
    }
}
// Bound and snap a trapezoid's end intervals before adding its exterior edges.
inline void trapezoid(Boundary& result,const Edge& left,const Edge& right,long double low,long double high) {
    const auto y0=quantize(low),y1=quantize(high);
    auto l0=quantize(left.x_at(low)),r0=quantize(right.x_at(low));
    auto l1=quantize(left.x_at(high)),r1=quantize(right.x_at(high));
    // Independent floating intersections may differ by one grid unit.
    // Collapse only a sub-grid inversion; larger inversions are unresolved topology.
    if (l0>r0) {if (l0-r0>1) throw std::invalid_argument("Unresolved construction crossing");l0=r0;}
    if (l1>r1) {if (l1-r1>1) throw std::invalid_argument("Unresolved construction crossing");l1=r1;}
    if (y0>=y1 || (l0==r0 && l1==r1)) throw std::invalid_argument("Construction feature below grid resolution");
    result.horizontal(y0,l0,r0,1);result.side({r0,y0},{r1,y1});
    result.horizontal(y1,l1,r1,-1);result.side({l1,y1},{l0,y0});
}
// A sortable crossing at the interior of a slab; ties are handled as one event.
struct Crossing {long double x=0;std::size_t edge=0;};
} // namespace construction

// Reconstruct the boundary of the sampled polygonal Boolean set, not analytic cubics.
// Source data remains unchanged; every failure is reported before publication.
[[nodiscard]] inline VectorGeometryPtr materialize_sampled(const Graphic& g) {
    using namespace construction;
    validate_graphic(g);
    if (g.kind!=GraphicKind::Boolean) throw std::invalid_argument("Select a Boolean expression");
    std::vector<Edge> edges;std::vector<long double> rows;std::vector<Expression> expr;
    collect(g,edges,rows,expr);
    if (edges.empty()) return {};
    for (std::size_t i=0;i<edges.size();++i) for (std::size_t j=0;j<i;++j) crossing(edges[i],edges[j],rows);
    std::sort(rows.begin(),rows.end());
    // Merge numerical copies of the same crossing; reject distinct sub-grid slabs.
    std::vector<long double> levels;levels.reserve(rows.size());
    for (const auto y:rows) {
        if (!levels.empty() && std::abs(y-levels.back())<=0.0001L) continue;
        if (!levels.empty() && quantize(y)<=quantize(levels.back())) throw std::invalid_argument("Construction intersections below grid resolution");
        levels.push_back(y);
    }
    if (levels.size()<2U) return {};
    const auto cost=edges.size()*(expr.size()+16U);
    if (levels.size()>work_limit/std::max<std::size_t>(1,cost)) throw std::length_error("Sampled construction work budget exceeded");
    Boundary result;std::vector<Crossing> active;active.reserve(edges.size());
    std::vector<int> winding(expr.size());std::vector<unsigned char> values(expr.size());
    for (std::size_t row=1;row<levels.size();++row) {
        const auto low=levels[row-1U],high=levels[row],mid=std::midpoint(low,high);
        active.clear();std::fill(winding.begin(),winding.end(),0);
        for (std::size_t i=0;i<edges.size();++i) if (mid>static_cast<long double>(edges[i].lo.y) && mid<static_cast<long double>(edges[i].hi.y)) active.push_back({edges[i].x_at(mid),i});
        // Sort by actual crossing coordinate, with stable edge identity for equal positions.
        std::sort(active.begin(),active.end(),[](const Crossing& a,const Crossing& b){return a.x<b.x || (a.x==b.x && a.edge<b.edge);});
        std::optional<std::size_t> left;bool inside=false;
        for (std::size_t i=0;i<active.size();) {
            const std::size_t first=i;const auto x=active[i].x;
            do {const auto& e=edges[active[i].edge];winding[e.leaf]+=e.winding;++i;} while (i<active.size() && std::abs(active[i].x-x)<=0.0001L);
            const bool next=occupied(expr,winding,values);
            if (!inside && next) left=active[first].edge;
            else if (inside && !next) {
                if (!left) throw std::logic_error("Invalid sampled interval state");
                trapezoid(result,edges[*left],edges[active[first].edge],low,high);left.reset();
            }
            inside=next;
        }
        if (inside || left) throw std::invalid_argument("Unclosed sampled fill interval");
        for (const auto w:winding) if (w!=0) throw std::invalid_argument("Unbalanced sampled winding");
    }
    return result.finish();
}

// Freeze bounds-derived linear gradient coordinates before changing a path's bounds.
inline void retain_fill_axis(Graphic& g) {
    if (g.fill_mode==FillMode::Solid || g.fill_mode>=FillMode::Radial || g.gradient_axis) return;
    const auto q=g.bounds;const VectorPoint a{q.x+0.5,q.y+0.5};
    g.gradient_axis=std::array<VectorPoint,2>{a,{a.x+(g.fill_mode==FillMode::Horizontal?std::max(1,q.w-1):0),a.y+(g.fill_mode==FillMode::Vertical?std::max(1,q.h-1):0)}};
}
// Convert an expression to one ordinary editable path while preserving its fill coordinate system.
[[nodiscard]] inline Graphic materialized_graphic(Graphic g,VectorGeometryPtr geometry) {
    if (!geometry) throw std::invalid_argument("Empty construction result");
    if (g.geometry && !geometry->stroke_lineage()) require_stroke_rebuild_allowed(*g.geometry);
    retain_fill_axis(g);g.kind=GraphicKind::VectorPath;g.children.reset();g.geometry=std::move(geometry);g.bounds=g.geometry->bounds();g.boolean_op=PathBoolean::Union;
    validate_graphic(g);return g;
}
// Clip a convex rectangle by a directed line. No infinite coordinates enter the model.
[[nodiscard]] inline VectorGeometryPtr knife_halfplane(Rect bounds,VectorPoint a,VectorPoint b,bool positive) {
    if (!valid_vector_point(a) || !valid_vector_point(b) || segment_distance2(a,b,b)<1e-12) throw std::invalid_argument("Invalid knife line");
    const double r=static_cast<double>(bounds.x)+bounds.w,z=static_cast<double>(bounds.y)+bounds.h;
    const std::array<VectorPoint,4> box{{{static_cast<double>(bounds.x),static_cast<double>(bounds.y)},{r,static_cast<double>(bounds.y)},{r,z},{static_cast<double>(bounds.x),z}}};
    // Signed side of the infinite line; swap sign for the other halfplane.
    const auto side=[&](VectorPoint p){const double cross=(b.x-a.x)*(p.y-a.y)-(b.y-a.y)*(p.x-a.x);return positive?cross:-cross;};
    VectorContour c;c.closed=true;auto p=box.back();double dp=side(p);
    // Do not emit consecutive duplicate vertices at a clipping corner.
    const auto append=[&](VectorPoint q){if (c.nodes.empty() || q.x!=c.nodes.back().x || q.y!=c.nodes.back().y) c.nodes.push_back(q);};
    for (const auto q:box) {
        const double dq=side(q);
        if ((dp>=0)!=(dq>=0)) {const double t=dp/(dp-dq);append({std::lerp(p.x,q.x,t),std::lerp(p.y,q.y,t)});}
        if (dq>=0) append(q);
        p=q;dp=dq;
    }
    if (c.nodes.size()>1U && c.nodes.front().x==c.nodes.back().x && c.nodes.front().y==c.nodes.back().y) c.nodes.pop_back();
    if (c.nodes.size()<3U) return {};
    return make_vector_geometry({std::move(c)});
}
// Cut a closed path or compound expression by a straight line, returning two separate paths.
// Curved operands become sampled boundaries; both nonempty halves are required.
[[nodiscard]] inline std::pair<Graphic,Graphic> knife_closed_sampled(Graphic source,VectorPoint a,VectorPoint b) {
    validate_graphic(source);require_object_editable(source);
    if (source.typography || source.bitmap_brush || !source.width_profile.empty() || source.stroke_pattern!=StrokePattern::Solid || !fillable_graphic(source)) throw std::invalid_argument("Knife requires a closed non-text path");
    if (source.kind!=GraphicKind::Boolean) source=as_vector_path(std::move(source));
    const auto l=knife_halfplane(source.bounds,a,b,true),r=knife_halfplane(source.bounds,a,b,false);
    if (!l || !r) throw std::invalid_argument("Knife line does not divide the selected bounds");
    // Geometry-only operands deliberately ignore appearance; the result gets the original style.
    const auto left=boolean_graphic(source,path_graphic(l,0,0xff000000U,1,true),PathBoolean::Intersection,source.fill);
    const auto right=boolean_graphic(source,path_graphic(r,0,0xff000000U,1,true),PathBoolean::Intersection,source.fill);
    const auto lg=materialize_sampled(left),rg=materialize_sampled(right);
    if (!lg || !rg) throw std::invalid_argument("Knife line does not divide the actual filled set");
    // Copy the style for the first half before consuming the original.
    auto first=materialized_graphic(source,lg);
    return {std::move(first),materialized_graphic(std::move(source),rg)};
}

// A projective map with h33=1; all accepted points stay on the positive side of the horizon.
struct VectorProjective {double a=1,b=0,c=0,d=1,e=0,f=0,g=0,h=0;};
// Validate the matrix and reject singular or excessively ill-conditioned input.
inline void validate_projective(VectorProjective m) {
    for (const auto x:{m.a,m.b,m.c,m.d,m.e,m.f,m.g,m.h}) if (!std::isfinite(x) || std::abs(x)>400000.0) throw std::invalid_argument("Invalid projective coefficient");
    const double det=m.a*(m.d-m.f*m.h)-m.c*(m.b-m.f*m.g)+m.e*(m.b*m.h-m.d*m.g);
    const double s=std::max({1.0,std::abs(m.a),std::abs(m.b),std::abs(m.c),std::abs(m.d),std::abs(m.e*m.g),std::abs(m.e*m.h),std::abs(m.f*m.g),std::abs(m.f*m.h)});
    if (!std::isfinite(det) || std::abs(det)<1e-10*s*s) throw std::invalid_argument("Singular projective transform");
}
// Map a finite point and reject the horizon, extreme magnification and coordinate overflow.
[[nodiscard]] inline VectorPoint projective_point(VectorProjective m,VectorPoint p) {
    const double w=1.0+m.g*p.x+m.h*p.y;
    if (!std::isfinite(w) || w<1e-6) throw std::invalid_argument("Projective horizon intersects the geometry");
    const VectorPoint q{(m.a*p.x+m.c*p.y+m.e)/w,(m.b*p.x+m.d*p.y+m.f)/w};
    if (!valid_vector_point(q)) throw std::invalid_argument("Projective coordinate exceeds budget");
    return q;
}
// Subdivide a projective cubic in source coordinates, testing the transformed control hull.
// Positive homogeneous weights keep the rational curve inside that projected convex hull.
inline void flatten_projective_cubic(VectorProjective m,VectorPoint a,VectorPoint b,VectorPoint c,VectorPoint d,
        std::vector<VectorPoint>& out,std::size_t& total,unsigned depth=0) {
    const auto p=projective_point(m,a),q=projective_point(m,b),r=projective_point(m,c),z=projective_point(m,d);
    if (segment_distance2(q,p,z)<=vector_flatness*vector_flatness && segment_distance2(r,p,z)<=vector_flatness*vector_flatness) {
        if (total>=vector_node_limit) throw std::length_error("Perspective contour point budget exceeded");
        out.push_back(z);++total;return;
    }
    if (depth>=20U) throw std::length_error("Perspective subdivision budget exceeded");
    const auto ab=vector_mid(a,b),bc=vector_mid(b,c),cd=vector_mid(c,d),abc=vector_mid(ab,bc),bcd=vector_mid(bc,cd),mid=vector_mid(abc,bcd);
    flatten_projective_cubic(m,a,ab,abc,mid,out,total,depth+1U);flatten_projective_cubic(m,mid,bcd,cd,d,out,total,depth+1U);
}
// Project solid paths. A homography maps line segments to line segments; rational
// cubics are approximated in target coordinates with a 0.125-pixel control-hull bound.
[[nodiscard]] inline Graphic project_graphic(Graphic g,VectorProjective m) {
    validate_graphic(g);validate_projective(m);require_object_editable(g);
    if (g.typography || g.kind==GraphicKind::Text || g.fill_mode!=FillMode::Solid || g.stroke_pattern!=StrokePattern::Solid || g.fill_texture || g.stroke_texture || g.bitmap_brush || g.fill_feather!=0.0 || !g.width_profile.empty() || g.nib_aspect!=1.0 || g.nib_angle!=0.0)
        throw std::invalid_argument("Perspective requires solid geometry without editable text or dash patterns");
    // Preserve native affine controls for the affine subset.
    if (m.g==0.0 && m.h==0.0) return affine_graphic(std::move(g),{m.a,m.b,m.c,m.d,m.e,m.f},false);
    if (g.object_appearance && g.object_appearance->mask && g.object_appearance->linked)
        throw std::invalid_argument("Unlink the object mask before a non-affine perspective transform");
    if (g.children) {
        auto children=*g.children;for (auto& child:children) child=project_graphic(std::move(child),m);
        const bool group=g.kind==GraphicKind::Group;
        auto result=group?group_graphic(std::exchange(children,{})):boolean_graphic(std::exchange(children[0],{}),std::exchange(children[1],{}),g.boolean_op,g.fill);
        result.visible=g.visible;result.locked=g.locked;result.object_appearance=g.object_appearance;validate_graphic(result);return result;
    }
    g=as_vector_path(std::move(g));require_stroke_rebuild_allowed(*g.geometry);std::vector<VectorContour> contours;contours.reserve(g.geometry->contours().size());std::size_t total=0;
    for (const auto& source:g.geometry->contours()) {
        VectorContour c;c.closed=source.closed;
        if (total>=vector_node_limit) throw std::length_error("Perspective contour point budget exceeded");
        c.nodes.push_back(projective_point(m,source.nodes.front()));++total;
        if (source.cubic) {
            for (std::size_t i=1;i<source.nodes.size();i+=3U) flatten_projective_cubic(m,source.nodes[i-1U],source.nodes[i],source.nodes[i+1U],source.nodes[i+2U],c.nodes,total);
        } else {
            if (source.nodes.size()-1U>vector_node_limit-total) throw std::length_error("Perspective contour point budget exceeded");
            for (std::size_t i=1;i<source.nodes.size();++i) {c.nodes.push_back(projective_point(m,source.nodes[i]));++total;}
        }
        contours.push_back(std::move(c));
    }
    g.geometry=make_vector_geometry(std::move(contours),g.geometry->nonzero());g.bounds=g.geometry->bounds();validate_graphic(g);return g;
}

// Replace an arbitrary selected set at its foremost stack position, retaining all other order.
[[nodiscard]] inline std::pair<std::vector<Graphic>,std::size_t> replace_object_set(std::vector<Graphic> objects,std::span<const std::size_t> ids,Graphic replacement) {
    validate_object_set(objects,ids,2);for (const auto i:ids) require_object_editable(objects[i]);validate_graphic(replacement);
    std::vector<Graphic> result;result.reserve(objects.size()-ids.size()+1U);std::size_t next=0,index=0;
    for (std::size_t i=0;i<objects.size();++i) {
        if (next<ids.size() && ids[next]==i) {++next;if (next==ids.size()) {index=result.size();result.push_back(std::move(replacement));}}
        else result.push_back(std::move(objects[i]));
    }
    validate_graphics(result);return {std::exchange(result,{}),index};
}
// Apply one affine map to an arbitrary sorted set, retaining unselected object order and geometry.
[[nodiscard]] inline std::vector<Graphic> affine_set(std::vector<Graphic> objects,std::span<const std::size_t> ids,VectorAffine m) {
    validate_object_set(objects,ids);validate_affine(m);for (const auto i:ids) require_object_editable(objects[i]);
    for (const auto i:ids) objects[i]=affine_graphic(std::move(objects[i]),m);
    validate_graphics(objects);return objects;
}
// Delete all selected objects as one validated list transaction.
[[nodiscard]] inline std::vector<Graphic> erase_object_set(std::vector<Graphic> objects,std::span<const std::size_t> ids) {
    validate_object_set(objects,ids);for (const auto i:ids) require_object_editable(objects[i]);
    std::size_t out=0,next=0;
    for (std::size_t i=0;i<objects.size();++i) {
        if (next<ids.size() && i==ids[next]) {++next;continue;}
        if (out!=i) objects[out]=std::move(objects[i]);
        ++out;
    }
    objects.resize(out);validate_graphics(objects);return objects;
}
// Duplicate a sorted set immediately above its respective originals, with a common offset.
[[nodiscard]] inline std::pair<std::vector<Graphic>,std::vector<std::size_t>> duplicate_object_set(std::vector<Graphic> objects,std::span<const std::size_t> ids,Point delta) {
    validate_object_set(objects,ids);if (ids.size()>max_graphics_per_layer-objects.size()) throw std::length_error("Duplicate object budget exceeded");
    std::vector<Graphic> result;result.reserve(objects.size()+ids.size());std::vector<std::size_t> selected;selected.reserve(ids.size());
    std::size_t j=0;
    for (std::size_t i=0;i<objects.size();++i) {
        if (j<ids.size() && i==ids[j]) {
            require_object_editable(objects[i]);auto copy=translate_graphic(objects[i],delta);
            result.push_back(std::move(objects[i]));selected.push_back(result.size());result.push_back(std::move(copy));++j;
        } else result.push_back(std::move(objects[i]));
    }
    validate_graphics(result);return {std::exchange(result,{}),std::exchange(selected,{})};
}
// Reorder a selected set by one stacking step, preserving both relative orders.
[[nodiscard]] inline std::pair<std::vector<Graphic>,std::vector<std::size_t>> step_object_set(std::vector<Graphic> objects,std::span<const std::size_t> ids,bool forward) {
    validate_object_set(objects,ids);std::vector<unsigned char> picked(objects.size());
    for (const auto i:ids) {require_object_editable(objects[i]);picked[i]=1;}
    if (forward) {
        for (std::size_t i=objects.size()-1U;i>0;--i) if (picked[i-1U] && !picked[i]) {require_object_editable(objects[i]);std::swap(objects[i-1U],objects[i]);std::swap(picked[i-1U],picked[i]);}
    } else for (std::size_t i=1;i<objects.size();++i) if (picked[i] && !picked[i-1U]) {require_object_editable(objects[i-1U]);std::swap(objects[i-1U],objects[i]);std::swap(picked[i-1U],picked[i]);}
    std::vector<std::size_t> selected;selected.reserve(ids.size());for (std::size_t i=0;i<picked.size();++i) if (picked[i]) selected.push_back(i);
    validate_graphics(objects);return {std::exchange(objects,{}),std::exchange(selected,{})};
}

// Edit the width profile with a triangular brush in normalized arc-length coordinates.
// Relative factors preserve the profile when the nominal peak width is later scaled.
[[nodiscard]] inline Graphic scrub_width(Graphic g,double center,double radius,double delta) {
    require_object_editable(g);
    if (g.typography || g.children || !std::isfinite(center) || center<0.0 || center>100.0 || !std::isfinite(radius) || radius<0.01 || radius>100.0 || !std::isfinite(delta) || std::abs(delta)>256.0) throw std::invalid_argument("Invalid local width parameters");
    if (!g.geometry) g=as_vector_path(std::move(g),true);
    if (g.geometry->contours().size()!=1U) throw std::invalid_argument("Local width requires a single contour");
    const bool closed=g.geometry->contours().front().closed;
    constexpr int extent=65535;const int at=static_cast<int>(std::lround(center*extent/100.0)),reach=std::max(1,static_cast<int>(std::lround(radius*extent/100.0)));
    std::vector<int> positions{0,extent,at};for (const auto& stop:g.width_profile) positions.push_back(stop.position);
    // Add support boundaries and, on closed paths, the antipodal distance breakpoint.
    const auto add=[&](int p){if (closed) {p%=extent;if (p<0) p+=extent;}else p=std::clamp(p,0,extent);positions.push_back(p);};
    add(at-reach);add(at+reach);if (closed) add(at+extent/2);
    std::sort(positions.begin(),positions.end());positions.erase(std::unique(positions.begin(),positions.end()),positions.end());
    if (positions.size()>width_stop_limit) throw std::length_error("Local width knot budget exceeded; reset the profile first");
    std::vector<WidthStop> stops;stops.reserve(positions.size());double peak=0;
    for (const auto p:positions) {
        int distance=std::abs(p-at);if (closed) distance=std::min(distance,extent-distance);
        const double amount=std::max(0.0,1.0-static_cast<double>(distance)/reach);
        const double width=std::clamp(g.stroke_width*width_factor(g.width_profile,p)+delta*amount,0.0,256.0);
        peak=std::max(peak,width);stops.push_back({static_cast<std::uint16_t>(p),width});
    }
    const int nominal=std::max(1,static_cast<int>(std::ceil(peak)));
    for (auto& stop:stops) stop.factor/=nominal;
    if (closed) stops.back().factor=stops.front().factor;
    g.stroke_width=nominal;g.width_profile=std::move(stops);validate_graphic(g);return g;
}
// A canonical rectangular frame in canvas coordinates with two fractional corner radii.
struct RoundedFrame {VectorPoint origin,u,v;double rx=0,ry=0;};
// Map normalized rectangle coordinates without imposing a transform coefficient limit.
[[nodiscard]] inline VectorPoint frame_point(const RoundedFrame& frame,double x,double y) noexcept {
    return {frame.origin.x+x*frame.u.x+y*frame.v.x,frame.origin.y+x*frame.u.y+y*frame.v.y};
}
// Generate the canonical eight cubic segments, or four sharp corners.
[[nodiscard]] inline VectorContour rounded_frame_contour(const RoundedFrame& frame) {
    const double x=frame.rx,y=frame.ry;VectorContour c;c.closed=true;
    if (x==0 && y==0) {c.nodes={frame_point(frame,0,0),frame_point(frame,1,0),frame_point(frame,1,1),frame_point(frame,0,1)};return c;}
    constexpr double k=0.5522847498307936;c.cubic=true;c.nodes.push_back(frame_point(frame,x,0));
    // Append a straight cubic in frame coordinates, retaining its exact-form locus.
    const auto line=[&](double a,double b) {
        const auto p=c.nodes.back(),q=frame_point(frame,a,b);
        c.nodes.push_back({std::lerp(p.x,q.x,1.0/3.0),std::lerp(p.y,q.y,1.0/3.0)});
        c.nodes.push_back({std::lerp(p.x,q.x,2.0/3.0),std::lerp(p.y,q.y,2.0/3.0)});c.nodes.push_back(q);
    };
    // Append one affine image of a tangent-matched quarter-ellipse cubic.
    const auto arc=[&](double a,double b,double d,double e,double f,double g) {
        c.nodes.push_back(frame_point(frame,a,b));c.nodes.push_back(frame_point(frame,d,e));c.nodes.push_back(frame_point(frame,f,g));
    };
    line(1-x,0);arc(1-x+k*x,0,1,y-k*y,1,y);
    line(1,1-y);arc(1,1-y+k*y,1-x+k*x,1,1-x,1);
    line(x,1);arc(x-k*x,1,0,1-y+k*y,0,1-y);
    line(0,y);arc(0,y-k*y,x-k*x,0,x,0);
    return c;
}
// Recognize the affine image of the canonical rectangle by reconstructing its frame.
// A general quadrilateral or edited cubic is rejected rather than silently replaced.
[[nodiscard]] inline RoundedFrame rounded_frame(const VectorGeometry& geometry) {
    if (geometry.contours().size()!=1U) throw std::invalid_argument("Select one canonical rectangle");
    const auto& c=geometry.contours().front();const auto& n=c.nodes;
    if (!c.closed || n.size()!=(c.cubic?25U:4U)) throw std::invalid_argument("Path is not a canonical rectangle");
    constexpr double k=0.5522847498307936;
    // Recover each virtual sharp corner from the corresponding tangent control.
    const auto corner=[&](std::size_t i) {return VectorPoint{n[i].x+(n[i+1U].x-n[i].x)/k,n[i].y+(n[i+1U].y-n[i].y)/k};};
    const auto tl=c.cubic?corner(21):n[0],tr=c.cubic?corner(3):n[1],br=c.cubic?corner(9):n[2],bl=c.cubic?corner(15):n[3];
    RoundedFrame frame{tl,{tr.x-tl.x,tr.y-tl.y},{bl.x-tl.x,bl.y-tl.y}};
    const double lu=std::hypot(frame.u.x,frame.u.y),lv=std::hypot(frame.v.x,frame.v.y);
    const double det=frame.u.x*frame.v.y-frame.u.y*frame.v.x;
    if (lu<1e-6 || lv<1e-6 || std::abs(det)<1e-10*lu*lv) throw std::invalid_argument("Degenerate rectangle frame");
    constexpr double tolerance=1e-8;
    const auto opposite=frame_point(frame,1,1);
    if (std::hypot(opposite.x-br.x,opposite.y-br.y)>tolerance) throw std::invalid_argument("Path is not a parallelogram");
    if (c.cubic) {
        // Solve for fractional radii in the recovered (possibly sheared) frame.
        const VectorPoint a{n[0].x-tl.x,n[0].y-tl.y},b{n[21].x-tl.x,n[21].y-tl.y};
        frame.rx=(a.x*frame.v.y-a.y*frame.v.x)/det;frame.ry=(frame.u.x*b.y-frame.u.y*b.x)/det;
        if (!(frame.rx>0 && frame.ry>0 && frame.rx<=0.5+1e-9 && frame.ry<=0.5+1e-9)) throw std::invalid_argument("Invalid canonical corner radii");
        frame.rx=std::min(frame.rx,0.5);frame.ry=std::min(frame.ry,0.5);
    }
    const auto expected=rounded_frame_contour(frame);
    for (std::size_t i=0;i<n.size();++i) if (std::hypot(expected.nodes[i].x-n[i].x,expected.nodes[i].y-n[i].y)>tolerance)
        throw std::invalid_argument("Path is not an affine canonical rectangle");
    return frame;
}
// Prevent a shape-specific edit from reinterpreting a different explicit generator.
inline void require_parametric_kind(const Graphic& source,ParametricKind expected) {
    const auto kind=graphic_parametric_kind(source);
    if (kind!=ParametricKind::None && kind!=expected) throw std::invalid_argument("Selected object has a different generator identity; convert to paths first");
}
// Inspect a geometric rectangle without mutating its canonical source controls.
[[nodiscard]] inline RoundedFrame graphic_rounded_frame(const Graphic& source) {
    validate_graphic(source);require_object_editable(source);
    require_parametric_kind(source,ParametricKind::Rectangle);
    if (source.typography || source.children) throw std::invalid_argument("Select a geometric rectangle");
    if (source.kind==GraphicKind::Rectangle) return rounded_frame(*rounded_geometry(source.bounds,0));
    if (!source.geometry) throw std::invalid_argument("Select a canonical rectangle");
    return rounded_frame(*source.geometry);
}
// Edit the two radii along the current frame edges in canvas pixels, preserving the frame.
[[nodiscard]] inline Graphic change_corner_radii(Graphic g,double radius_u,double radius_v) {
    auto frame=graphic_rounded_frame(g);
    if (!std::isfinite(radius_u) || !std::isfinite(radius_v) || radius_u<0 || radius_v<0 || (radius_u==0)!=(radius_v==0))
        throw std::invalid_argument("Use two positive radii or two zeros for sharp corners");
    frame.rx=std::min(radius_u/std::hypot(frame.u.x,frame.u.y),0.5);
    frame.ry=std::min(radius_v/std::hypot(frame.v.x,frame.v.y),0.5);
    if ((radius_u>0 && frame.rx<=0) || (radius_v>0 && frame.ry<=0)) throw std::invalid_argument("Corner radii below numeric resolution");
    if (g.kind==GraphicKind::Rectangle) g=as_vector_path(std::move(g));
    retain_fill_axis(g);auto geometry=make_parametric_geometry({rounded_frame_contour(frame)},g.geometry->nonzero(),ParametricKind::Rectangle);
    // The factory rejects a radius that rounds away or cannot be recovered.
    g.geometry=std::move(geometry);g.bounds=g.geometry->bounds();validate_graphic(g);return g;
}
// Preserve the original single-radius clamp while supporting rotated/sheared frames.
[[nodiscard]] inline Graphic change_corner_radius(Graphic g,double radius) {
    const auto frame=graphic_rounded_frame(g);
    if (!std::isfinite(radius) || radius<0) throw std::invalid_argument("Invalid corner radius");
    const double r=std::min(radius,0.5*std::min(std::hypot(frame.u.x,frame.u.y),std::hypot(frame.v.x,frame.v.y)));
    return change_corner_radii(std::move(g),r,r);
}
// Describe an affine image of a unit circle by its center and two semi-axis vectors.
struct ConicFrame {VectorPoint center,u,v;};
// Check the independent finite basis before producing any new controls.
inline void validate_conic_frame(const ConicFrame& frame) {
    if (!valid_vector_point(frame.center) || !std::isfinite(frame.u.x) || !std::isfinite(frame.u.y) ||
        !std::isfinite(frame.v.x) || !std::isfinite(frame.v.y)) throw std::invalid_argument("Invalid parametric frame");
    const double u=std::hypot(frame.u.x,frame.u.y),v=std::hypot(frame.v.x,frame.v.y);
    if (u<1e-6 || v<1e-6 || u>400000 || v>400000 ||
        std::abs(frame.u.x*frame.v.y-frame.u.y*frame.v.x)<1e-10*u*v)
        throw std::invalid_argument("Degenerate parametric frame");
}
// Evaluate one normalized conic coordinate in canvas space.
[[nodiscard]] inline VectorPoint conic_point(const ConicFrame& f,double x,double y) noexcept {
    return {f.center.x+x*f.u.x+y*f.v.x,f.center.y+x*f.u.y+y*f.v.y};
}
// Construct the affine image of the canonical tangent-matched four-cubic ellipse.
[[nodiscard]] inline VectorContour ellipse_frame_contour(const ConicFrame& frame) {
    validate_conic_frame(frame);constexpr double k=0.5522847498307936;
    constexpr std::array<VectorPoint,13> unit{{{1,0},{1,k},{k,1},{0,1},{-k,1},{-1,k},{-1,0},
        {-1,-k},{-k,-1},{0,-1},{k,-1},{1,-k},{1,0}}};
    VectorContour c{true,true,{}};c.nodes.reserve(unit.size());
    for (const auto p:unit) c.nodes.push_back(conic_point(frame,p.x,p.y));
    return c;
}
// Construct an affine regular polygon with the original canonical phase.
[[nodiscard]] inline VectorContour polygon_frame_contour(const ConicFrame& frame,unsigned sides) {
    validate_conic_frame(frame);
    if (sides<3U || sides>radial_point_limit) throw std::invalid_argument("Polygon requires 3..360 sides");
    VectorContour c{false,true,{}};c.nodes.reserve(sides);
    for (unsigned i=0;i<sides;++i) {
        const double a=-std::numbers::pi/2.0+2.0*std::numbers::pi*i/sides;
        c.nodes.push_back(conic_point(frame,std::cos(a),std::sin(a)));
    }
    return c;
}
// Confirm every original node against the reconstructed canonical shape.
inline void verify_frame_nodes(const VectorContour& original,const VectorContour& reconstructed) {
    if (original.nodes.size()!=reconstructed.nodes.size()) throw std::invalid_argument("Invalid canonical shape size");
    for (std::size_t i=0;i<original.nodes.size();++i) {
        const auto a=original.nodes[i],b=reconstructed.nodes[i];
        if (std::hypot(a.x-b.x,a.y-b.y)>1e-7) throw std::invalid_argument("Path is not a canonical affine shape");
    }
}
// Recover ellipse center and semi-axes from opposite cardinal endpoints.
[[nodiscard]] inline ConicFrame ellipse_frame(const VectorGeometry& geometry) {
    if (geometry.contours().size()!=1U) throw std::invalid_argument("Select one canonical ellipse");
    const auto& c=geometry.contours().front();const auto& n=c.nodes;
    if (!c.closed || !c.cubic || n.size()!=13U) throw std::invalid_argument("Select one canonical ellipse");
    const VectorPoint center{std::midpoint(n[0].x,n[6].x),std::midpoint(n[0].y,n[6].y)};
    const ConicFrame f{center,{n[0].x-center.x,n[0].y-center.y},{n[3].x-center.x,n[3].y-center.y}};
    verify_frame_nodes(c,ellipse_frame_contour(f));return f;
}
// Recover the DC and first Fourier coefficients of evenly phased outer vertices.
// Stride is one for polygons and two for alternating-radius stars.
[[nodiscard]] inline ConicFrame radial_outer_frame(const VectorContour& c,std::size_t stride) {
    if ((stride!=1U && stride!=2U) || c.nodes.size()%stride || c.nodes.size()/stride<3U)
        throw std::invalid_argument("Invalid radial vertex stride");
    const auto n=c.nodes.size()/stride;const double count=static_cast<double>(n);ConicFrame f{};
    // Center relative to the first vertex to avoid summing large canvas offsets.
    for (std::size_t i=0;i<n;++i) {
        const auto p=c.nodes[i*stride];f.center.x+=(p.x-c.nodes.front().x)/count;f.center.y+=(p.y-c.nodes.front().y)/count;
    }
    f.center.x+=c.nodes.front().x;f.center.y+=c.nodes.front().y;
    for (std::size_t i=0;i<n;++i) {
        const double a=-std::numbers::pi/2.0+2.0*std::numbers::pi*static_cast<double>(i)/count;
        const auto p=c.nodes[i*stride];const double x=2.0*(p.x-f.center.x)/count,y=2.0*(p.y-f.center.y)/count;
        f.u.x+=x*std::cos(a);f.u.y+=y*std::cos(a);f.v.x+=x*std::sin(a);f.v.y+=y*std::sin(a);
    }
    return f;
}
// Recover a canonical affine regular polygon, then verify every source vertex.
[[nodiscard]] inline ConicFrame polygon_frame(const VectorGeometry& geometry) {
    if (geometry.contours().size()!=1U) throw std::invalid_argument("Select one canonical polygon");
    const auto& c=geometry.contours().front();const auto n=c.nodes.size();
    if (!c.closed || c.cubic || n<3U || n>radial_point_limit) throw std::invalid_argument("Select one canonical polygon");
    const auto f=radial_outer_frame(c,1);verify_frame_nodes(c,polygon_frame_contour(f,static_cast<unsigned>(n)));return f;
}
// Affine alternating-radius radial polygon with a fixed outer vertex phase.
struct StarFrame {ConicFrame frame;unsigned points=5;double inner_ratio=0.4;};
// Build a star in a nonsingular affine frame with 3..360 outer vertices.
[[nodiscard]] inline VectorContour star_frame_contour(const StarFrame& star) {
    validate_conic_frame(star.frame);
    if (star.points<3U || star.points>radial_point_limit || !std::isfinite(star.inner_ratio) || star.inner_ratio<0.01 || star.inner_ratio>0.99)
        throw std::invalid_argument("Star requires 3..360 points and an inner ratio of 0.01..0.99");
    VectorContour c{false,true,{}};c.nodes.reserve(2U*star.points);
    for (unsigned i=0;i<2U*star.points;++i) {
        const double a=-std::numbers::pi/2.0+std::numbers::pi*i/star.points;
        const double r=i%2U?star.inner_ratio:1.0;
        c.nodes.push_back(conic_point(star.frame,r*std::cos(a),r*std::sin(a)));
    }
    return c;
}
// Recover outer basis and the common inner ratio without inverting an ill-conditioned matrix.
[[nodiscard]] inline StarFrame star_frame(const VectorGeometry& geometry) {
    if (geometry.contours().size()!=1U) throw std::invalid_argument("Select one canonical star");
    const auto& c=geometry.contours().front();const auto n=c.nodes.size();
    if (!c.closed || c.cubic || n<6U || n>2U*radial_point_limit || n%2U) throw std::invalid_argument("Select one canonical star");
    const auto f=radial_outer_frame(c,2);validate_conic_frame(f);
    const auto points=static_cast<unsigned>(n/2U);double numerator=0,denominator=0;
    for (unsigned i=1;i<2U*points;i+=2U) {
        const double a=-std::numbers::pi/2.0+std::numbers::pi*i/points;
        const double x=std::cos(a)*f.u.x+std::sin(a)*f.v.x,y=std::cos(a)*f.u.y+std::sin(a)*f.v.y;
        numerator+=(c.nodes[i].x-f.center.x)*x+(c.nodes[i].y-f.center.y)*y;denominator+=x*x+y*y;
    }
    const double ratio=numerator/denominator;
    if (!std::isfinite(ratio) || ratio<0.01-1e-10 || ratio>0.99+1e-10) throw std::invalid_argument("Path is not a canonical star");
    const StarFrame result{f,points,std::clamp(ratio,0.01,0.99)};
    verify_frame_nodes(c,star_frame_contour(result));return result;
}
// Create a recoverable canonical star with persistent generator identity.
[[nodiscard]] inline VectorGeometryPtr star_geometry(const StarFrame& star,bool nonzero=false) {
    return make_parametric_geometry({star_frame_contour(star)},nonzero,ParametricKind::Star);
}
// Inspect an editable star path; arbitrary node-edited paths are rejected.
[[nodiscard]] inline StarFrame graphic_star_frame(const Graphic& source) {
    validate_graphic(source);require_object_editable(source);
    require_parametric_kind(source,ParametricKind::Star);
    if (source.typography || source.children || !source.geometry) throw std::invalid_argument("Select a geometric star");
    return star_frame(*source.geometry);
}
// Replace the canonical star, retaining its fill rule and existing canvas-space appearance.
[[nodiscard]] inline Graphic change_star_frame(Graphic g,const StarFrame& star) {
    static_cast<void>(graphic_star_frame(g));auto geometry=star_geometry(star,g.geometry->nonzero());
    return materialized_graphic(std::move(g),std::move(geometry));
}
// A concentric affine ring with a common inner-to-outer semi-axis ratio.
struct RingFrame {ConicFrame frame;double inner_ratio=0.5;};
// Build two explicit cubic boundaries, with opposing orientation for nonzero fill.
[[nodiscard]] inline std::vector<VectorContour> ring_contours(const RingFrame& ring,bool nonzero) {
    if (!std::isfinite(ring.inner_ratio) || ring.inner_ratio<0.01 || ring.inner_ratio>0.99)
        throw std::invalid_argument("Ring inner ratio must be 0.01..0.99");
    const auto& f=ring.frame;const double r=ring.inner_ratio;
    auto outer=ellipse_frame_contour(f);
    auto inner=ellipse_frame_contour({f.center,{r*f.u.x,r*f.u.y},{r*f.v.x,r*f.v.y}});
    if (nonzero) std::reverse(inner.nodes.begin(),inner.nodes.end());
    std::vector<VectorContour> contours;contours.reserve(2);
    contours.push_back(std::move(outer));contours.push_back(std::move(inner));return contours;
}
// Recover an affine ring and reject arbitrary compound paths rather than changing them.
[[nodiscard]] inline RingFrame ring_frame(const VectorGeometry& geometry) {
    const auto& contours=geometry.contours();
    if (contours.size()!=2U) throw std::invalid_argument("Select one canonical ring");
    const auto& outer=contours[0];const auto& inner=contours[1];
    if (!outer.closed || !outer.cubic || outer.nodes.size()!=13U || !inner.closed || !inner.cubic || inner.nodes.size()!=13U)
        throw std::invalid_argument("Select one canonical ring");
    const auto& n=outer.nodes;
    const VectorPoint center{std::midpoint(n[0].x,n[6].x),std::midpoint(n[0].y,n[6].y)};
    const ConicFrame f{center,{n[0].x-center.x,n[0].y-center.y},{n[3].x-center.x,n[3].y-center.y}};
    validate_conic_frame(f);
    // Recover the common scale by a projection using both independent semi-axes.
    const auto u=inner.nodes[0],v=inner.nodes[geometry.nonzero()?9U:3U];
    const double ratio=((u.x-center.x)*f.u.x+(u.y-center.y)*f.u.y+(v.x-center.x)*f.v.x+(v.y-center.y)*f.v.y)/
        (f.u.x*f.u.x+f.u.y*f.u.y+f.v.x*f.v.x+f.v.y*f.v.y);
    if (!std::isfinite(ratio) || ratio<0.01-1e-10 || ratio>0.99+1e-10) throw std::invalid_argument("Path is not a canonical ring");
    const RingFrame result{f,std::clamp(ratio,0.01,0.99)};
    const auto expected=ring_contours(result,geometry.nonzero());
    verify_frame_nodes(outer,expected[0]);verify_frame_nodes(inner,expected[1]);return result;
}
// Construct a recoverable editable ring with persistent generator identity.
[[nodiscard]] inline VectorGeometryPtr ring_geometry(const RingFrame& ring,bool nonzero=false) {
    return make_parametric_geometry(ring_contours(ring,nonzero),nonzero,ParametricKind::Ring);
}
// Inspect a selected editable ring without modifying its geometry or appearance.
[[nodiscard]] inline RingFrame graphic_ring_frame(const Graphic& source) {
    validate_graphic(source);require_object_editable(source);
    require_parametric_kind(source,ParametricKind::Ring);
    if (source.typography || source.children || !source.geometry) throw std::invalid_argument("Select a geometric ring");
    return ring_frame(*source.geometry);
}
// Replace only canonical geometry while retaining existing canvas-space appearance.
[[nodiscard]] inline Graphic change_ring_frame(Graphic g,const RingFrame& ring) {
    static_cast<void>(graphic_ring_frame(g));auto geometry=ring_geometry(ring,g.geometry->nonzero());
    return materialized_graphic(std::move(g),std::move(geometry));
}
// A closed seven-vertex arrow in an affine frame with independent head and shaft ratios.
struct ArrowFrame {ConicFrame frame;double head_fraction=0.4,shaft_fraction=0.4;};
// Construct the exact normalized arrow polygon before applying the affine basis.
[[nodiscard]] inline VectorContour arrow_frame_contour(const ArrowFrame& arrow) {
    validate_conic_frame(arrow.frame);
    if (!std::isfinite(arrow.head_fraction) || !std::isfinite(arrow.shaft_fraction) ||
        arrow.head_fraction<0.05 || arrow.head_fraction>0.95 || arrow.shaft_fraction<0.05 || arrow.shaft_fraction>0.95)
        throw std::invalid_argument("Arrow head and shaft fractions must be 0.05..0.95");
    const double h=1.0-2.0*arrow.head_fraction,s=arrow.shaft_fraction;
    const std::array<VectorPoint,7> unit{{{-1,-s},{h,-s},{h,-1},{1,0},{h,1},{h,s},{-1,s}}};
    VectorContour c{false,true,{}};c.nodes.reserve(unit.size());
    for (const auto p:unit) c.nodes.push_back(conic_point(arrow.frame,p.x,p.y));
    return c;
}
// Recover canonical parameters after any nonsingular affine transform and verify every vertex.
[[nodiscard]] inline ArrowFrame arrow_frame(const VectorGeometry& geometry) {
    if (geometry.contours().size()!=1U) throw std::invalid_argument("Select one canonical arrow");
    const auto& c=geometry.contours().front();const auto& n=c.nodes;
    if (!c.closed || c.cubic || n.size()!=7U) throw std::invalid_argument("Select one canonical arrow");
    const VectorPoint tail{std::midpoint(n[0].x,n[6].x),std::midpoint(n[0].y,n[6].y)};
    const VectorPoint center{std::midpoint(tail.x,n[3].x),std::midpoint(tail.y,n[3].y)};
    const ConicFrame f{center,{n[3].x-center.x,n[3].y-center.y},{(n[4].x-n[2].x)*0.5,(n[4].y-n[2].y)*0.5}};
    validate_conic_frame(f);
    const VectorPoint neck{std::midpoint(n[2].x,n[4].x),std::midpoint(n[2].y,n[4].y)};
    const double h=((neck.x-center.x)*f.u.x+(neck.y-center.y)*f.u.y)/(f.u.x*f.u.x+f.u.y*f.u.y);
    const double shaft=((n[6].x-tail.x)*f.v.x+(n[6].y-tail.y)*f.v.y)/(f.v.x*f.v.x+f.v.y*f.v.y);
    const double head=(1.0-h)*0.5;
    if (!std::isfinite(head) || !std::isfinite(shaft) || head<0.05-1e-10 || head>0.95+1e-10 || shaft<0.05-1e-10 || shaft>0.95+1e-10)
        throw std::invalid_argument("Path is not a canonical arrow");
    const ArrowFrame result{f,std::clamp(head,0.05,0.95),std::clamp(shaft,0.05,0.95)};
    verify_frame_nodes(c,arrow_frame_contour(result));return result;
}
// Create recoverable arrow geometry with persistent generator identity.
[[nodiscard]] inline VectorGeometryPtr arrow_geometry(const ArrowFrame& arrow,bool nonzero=false) {
    return make_parametric_geometry({arrow_frame_contour(arrow)},nonzero,ParametricKind::Arrow);
}
// Inspect an editable geometric arrow; reject arbitrary edited paths.
[[nodiscard]] inline ArrowFrame graphic_arrow_frame(const Graphic& source) {
    validate_graphic(source);require_object_editable(source);
    require_parametric_kind(source,ParametricKind::Arrow);
    if (source.typography || source.children || !source.geometry) throw std::invalid_argument("Select a geometric arrow");
    return arrow_frame(*source.geometry);
}
// Replace canonical arrow geometry while preserving its existing presentation coordinates.
[[nodiscard]] inline Graphic change_arrow_frame(Graphic g,const ArrowFrame& arrow) {
    static_cast<void>(graphic_arrow_frame(g));auto geometry=arrow_geometry(arrow,g.geometry->nonzero());
    return materialized_graphic(std::move(g),std::move(geometry));
}
// A trapezoid with a centered top edge and one independent width ratio.
struct TrapezoidFrame {ConicFrame frame;double top_ratio=0.6;};
// Map the canonical four corners through the independent affine basis.
[[nodiscard]] inline VectorContour trapezoid_frame_contour(const TrapezoidFrame& shape) {
    validate_conic_frame(shape.frame);
    if (!std::isfinite(shape.top_ratio) || shape.top_ratio<0.05 || shape.top_ratio>2.0)
        throw std::invalid_argument("Trapezoid top ratio must be 0.05..2.0");
    const double r=shape.top_ratio;
    return {false,true,{conic_point(shape.frame,-r,-1),conic_point(shape.frame,r,-1),
                        conic_point(shape.frame,1,1),conic_point(shape.frame,-1,1)}};
}
// Recover the midpoints and half-edges, then verify every canonical corner.
[[nodiscard]] inline TrapezoidFrame trapezoid_frame(const VectorGeometry& geometry) {
    if (geometry.contours().size()!=1U) throw std::invalid_argument("Select one canonical trapezoid");
    const auto& c=geometry.contours().front();const auto& n=c.nodes;
    if (!c.closed || c.cubic || n.size()!=4U) throw std::invalid_argument("Select one canonical trapezoid");
    const VectorPoint top{std::midpoint(n[0].x,n[1].x),std::midpoint(n[0].y,n[1].y)},bottom{std::midpoint(n[2].x,n[3].x),std::midpoint(n[2].y,n[3].y)};
    const VectorPoint center{std::midpoint(top.x,bottom.x),std::midpoint(top.y,bottom.y)};
    const ConicFrame f{center,{(n[2].x-n[3].x)*0.5,(n[2].y-n[3].y)*0.5},{bottom.x-center.x,bottom.y-center.y}};
    validate_conic_frame(f);
    const double ratio=((n[1].x-n[0].x)*f.u.x+(n[1].y-n[0].y)*f.u.y)/(2.0*(f.u.x*f.u.x+f.u.y*f.u.y));
    if (!std::isfinite(ratio) || ratio<0.05-1e-10 || ratio>2.0+1e-10) throw std::invalid_argument("Path is not a canonical trapezoid");
    const TrapezoidFrame result{f,std::clamp(ratio,0.05,2.0)};
    verify_frame_nodes(c,trapezoid_frame_contour(result));return result;
}
// Produce a canonical editable trapezoid with persistent generator identity.
[[nodiscard]] inline VectorGeometryPtr trapezoid_geometry(const TrapezoidFrame& shape,bool nonzero=false) {
    return make_parametric_geometry({trapezoid_frame_contour(shape)},nonzero,ParametricKind::Trapezoid);
}
// Inspect a geometric trapezoid, rejecting text and arbitrary nonparallel edges.
[[nodiscard]] inline TrapezoidFrame graphic_trapezoid_frame(const Graphic& source) {
    validate_graphic(source);require_object_editable(source);
    require_parametric_kind(source,ParametricKind::Trapezoid);
    if (source.typography || source.children || !source.geometry) throw std::invalid_argument("Select a geometric trapezoid");
    return trapezoid_frame(*source.geometry);
}
// Edit the parameters while preserving the original style and canvas-space gradient.
[[nodiscard]] inline Graphic change_trapezoid_frame(Graphic g,const TrapezoidFrame& shape) {
    static_cast<void>(graphic_trapezoid_frame(g));auto geometry=trapezoid_geometry(shape,g.geometry->nonzero());
    return materialized_graphic(std::move(g),std::move(geometry));
}
// A twelve-vertex plus sign in an affine frame with independent arm thicknesses.
struct CrossFrame {ConicFrame frame;double x_ratio=0.4,y_ratio=0.4;};
// Generate the canonical outline; ratios are inner half-width/height over outer half-axes.
[[nodiscard]] inline VectorContour cross_frame_contour(const CrossFrame& cross) {
    validate_conic_frame(cross.frame);
    const double x=cross.x_ratio,y=cross.y_ratio;
    if (!std::isfinite(x) || !std::isfinite(y) || x<0.05 || x>0.95 || y<0.05 || y>0.95)
        throw std::invalid_argument("Cross arm fractions must be 0.05..0.95");
    const std::array<VectorPoint,12> unit{{{-x,-1},{x,-1},{x,-y},{1,-y},{1,y},{x,y},
        {x,1},{-x,1},{-x,y},{-1,y},{-1,-y},{-x,-y}}};
    VectorContour c{false,true,{}};c.nodes.reserve(unit.size());
    for (const auto p:unit) c.nodes.push_back(conic_point(cross.frame,p.x,p.y));
    return c;
}
// Recover the frame from arm midpoints, then verify every canonical vertex.
[[nodiscard]] inline CrossFrame cross_frame(const VectorGeometry& geometry) {
    if (geometry.contours().size()!=1U) throw std::invalid_argument("Select one canonical cross");
    const auto& c=geometry.contours().front();const auto& n=c.nodes;
    if (!c.closed || c.cubic || n.size()!=12U) throw std::invalid_argument("Select one canonical cross");
    const auto top=vector_mid(n[0],n[1]),right=vector_mid(n[3],n[4]);
    const auto bottom=vector_mid(n[6],n[7]),left=vector_mid(n[9],n[10]);
    const auto center=vector_mid(top,bottom);
    const ConicFrame frame{center,{(right.x-left.x)*0.5,(right.y-left.y)*0.5},
        {(bottom.x-top.x)*0.5,(bottom.y-top.y)*0.5}};
    validate_conic_frame(frame);
    const double x=((n[1].x-n[0].x)*frame.u.x+(n[1].y-n[0].y)*frame.u.y)/(2*(frame.u.x*frame.u.x+frame.u.y*frame.u.y));
    const double y=((n[4].x-n[3].x)*frame.v.x+(n[4].y-n[3].y)*frame.v.y)/(2*(frame.v.x*frame.v.x+frame.v.y*frame.v.y));
    if (!std::isfinite(x) || !std::isfinite(y) || x<0.05-1e-10 || x>0.95+1e-10 || y<0.05-1e-10 || y>0.95+1e-10)
        throw std::invalid_argument("Path is not a canonical cross");
    const CrossFrame result{frame,std::clamp(x,0.05,0.95),std::clamp(y,0.05,0.95)};
    verify_frame_nodes(c,cross_frame_contour(result));return result;
}
// Create a cross with validated persistent generator identity.
[[nodiscard]] inline VectorGeometryPtr cross_geometry(const CrossFrame& cross,bool nonzero=false) {
    return make_parametric_geometry({cross_frame_contour(cross)},nonzero,ParametricKind::Cross);
}
// Inspect a canonical cross without silently converting a different generator.
[[nodiscard]] inline CrossFrame graphic_cross_frame(const Graphic& source) {
    validate_graphic(source);require_object_editable(source);require_parametric_kind(source,ParametricKind::Cross);
    if (source.typography || source.children || !source.geometry) throw std::invalid_argument("Select a geometric cross");
    return cross_frame(*source.geometry);
}
// Regenerate a cross while preserving its style and canvas-space paint coordinates.
[[nodiscard]] inline Graphic change_cross_frame(Graphic g,const CrossFrame& cross) {
    static_cast<void>(graphic_cross_frame(g));auto geometry=cross_geometry(cross,g.geometry->nonzero());
    return materialized_graphic(std::move(g),std::move(geometry));
}
// Eight-vertex affine rectangle with independently clipped corners along U and V.
struct ChamferFrame {ConicFrame frame;double x_ratio=.2,y_ratio=.2;};
// Generate a canonical chamfer without degenerating any side or corner.
[[nodiscard]] inline VectorContour chamfer_frame_contour(const ChamferFrame& chamfer) {
    validate_conic_frame(chamfer.frame);
    const double x=chamfer.x_ratio,y=chamfer.y_ratio;
    if (!std::isfinite(x) || !std::isfinite(y) || x<.01 || x>.99 || y<.01 || y>.99)
        throw std::invalid_argument("Chamfer ratios must be .01.. .99");
    const std::array<VectorPoint,8> unit{{{-1+x,-1},{1-x,-1},{1,-1+y},{1,1-y},
        {1-x,1},{-1+x,1},{-1,1-y},{-1,-1+y}}};
    VectorContour c{false,true,{}};c.nodes.reserve(unit.size());
    for (const auto p:unit) c.nodes.push_back(conic_point(chamfer.frame,p.x,p.y));
    return c;
}
// Recover affine axes from midpoints of the four uncut sides and verify every vertex.
[[nodiscard]] inline ChamferFrame chamfer_frame(const VectorGeometry& geometry) {
    if (geometry.contours().size()!=1U) throw std::invalid_argument("Select one canonical chamfered rectangle");
    const auto& c=geometry.contours().front();const auto& n=c.nodes;
    if (!c.closed || c.cubic || n.size()!=8U) throw std::invalid_argument("Select one canonical chamfered rectangle");
    const auto top=vector_mid(n[0],n[1]),right=vector_mid(n[2],n[3]),bottom=vector_mid(n[4],n[5]),left=vector_mid(n[6],n[7]);
    const ConicFrame frame{vector_mid(top,bottom),{(right.x-left.x)*.5,(right.y-left.y)*.5},
        {(bottom.x-top.x)*.5,(bottom.y-top.y)*.5}};
    validate_conic_frame(frame);
    const double x=1-((n[1].x-n[0].x)*frame.u.x+(n[1].y-n[0].y)*frame.u.y)/(2*(frame.u.x*frame.u.x+frame.u.y*frame.u.y));
    const double y=1-((n[3].x-n[2].x)*frame.v.x+(n[3].y-n[2].y)*frame.v.y)/(2*(frame.v.x*frame.v.x+frame.v.y*frame.v.y));
    if (!std::isfinite(x) || !std::isfinite(y) || x<.01-1e-10 || x>.99+1e-10 || y<.01-1e-10 || y>.99+1e-10)
        throw std::invalid_argument("Path is not a canonical chamfered rectangle");
    const ChamferFrame result{frame,std::clamp(x,.01,.99),std::clamp(y,.01,.99)};
    verify_frame_nodes(c,chamfer_frame_contour(result));return result;
}
// Preserve a validated persistent semantic tag, not a geometric guess.
[[nodiscard]] inline VectorGeometryPtr chamfer_geometry(const ChamferFrame& chamfer,bool nonzero=false) {
    return make_parametric_geometry({chamfer_frame_contour(chamfer)},nonzero,ParametricKind::Chamfer);
}
// Inspect or explicitly adopt an editable canonical chamfered rectangle.
[[nodiscard]] inline ChamferFrame graphic_chamfer_frame(const Graphic& source) {
    validate_graphic(source);require_object_editable(source);require_parametric_kind(source,ParametricKind::Chamfer);
    if (source.typography || source.children || !source.geometry) throw std::invalid_argument("Select a geometric chamfered rectangle");
    return chamfer_frame(*source.geometry);
}
// Regenerate geometry while keeping existing appearance and canvas-space gradient anchors.
[[nodiscard]] inline Graphic change_chamfer_frame(Graphic g,const ChamferFrame& chamfer) {
    static_cast<void>(graphic_chamfer_frame(g));auto geometry=chamfer_geometry(chamfer,g.geometry->nonzero());
    return materialized_graphic(std::move(g),std::move(geometry));
}
// Inspect a geometric ellipse without flattening text or containers.
[[nodiscard]] inline ConicFrame graphic_ellipse_frame(const Graphic& source) {
    validate_graphic(source);require_object_editable(source);
    require_parametric_kind(source,ParametricKind::Ellipse);
    if (source.typography || source.children) throw std::invalid_argument("Select a geometric ellipse");
    if (source.kind==GraphicKind::Ellipse) return ellipse_frame(*ellipse_geometry(source.bounds));
    if (!source.geometry) throw std::invalid_argument("Select a canonical ellipse");
    return ellipse_frame(*source.geometry);
}
// Inspect a geometric affine regular polygon; ordinary edited paths are rejected.
[[nodiscard]] inline ConicFrame graphic_polygon_frame(const Graphic& source) {
    validate_graphic(source);require_object_editable(source);
    require_parametric_kind(source,ParametricKind::Polygon);
    if (source.typography || source.children || !source.geometry) throw std::invalid_argument("Select a geometric polygon");
    return polygon_frame(*source.geometry);
}
// Replace the canonical ellipse while preserving all canvas-space appearance coordinates.
[[nodiscard]] inline Graphic change_ellipse_frame(Graphic g,const ConicFrame& frame) {
    static_cast<void>(graphic_ellipse_frame(g));
    if (!g.geometry) g=as_vector_path(std::move(g));
    auto geometry=make_parametric_geometry({ellipse_frame_contour(frame)},g.geometry->nonzero(),ParametricKind::Ellipse);
    return materialized_graphic(std::move(g),std::move(geometry));
}
// Change an affine polygon's frame and side count, retaining its original fill rule.
[[nodiscard]] inline Graphic change_polygon_frame(Graphic g,const ConicFrame& frame,unsigned sides) {
    static_cast<void>(graphic_polygon_frame(g));
    auto geometry=make_parametric_geometry({polygon_frame_contour(frame,sides)},g.geometry->nonzero(),ParametricKind::Polygon);
    return materialized_graphic(std::move(g),std::move(geometry));
}
// Edit the rectangular frame; existing fractional corner radii remain unchanged.
[[nodiscard]] inline Graphic change_rectangle_frame(Graphic g,VectorPoint origin,VectorPoint u,VectorPoint v) {
    auto frame=graphic_rounded_frame(g);frame.origin=origin;frame.u=u;frame.v=v;
    validate_conic_frame({origin,u,v});
    if (!g.geometry) g=as_vector_path(std::move(g));
    auto geometry=make_parametric_geometry({rounded_frame_contour(frame)},g.geometry->nonzero(),ParametricKind::Rectangle);
    return materialized_graphic(std::move(g),std::move(geometry));
}

// Attach an explicitly chosen canonical generator without reconstructing the path.
// A different existing identity must be detached first; no recognition is guessed.
[[nodiscard]] inline Graphic adopt_parametric(Graphic g,ParametricKind kind) {
    validate_graphic(g);require_object_editable(g);
    if (kind==ParametricKind::None || g.kind!=GraphicKind::VectorPath || !g.geometry || g.typography || g.children)
        throw std::invalid_argument("Select an ordinary canonical vector path and a generator");
    require_parametric_kind(g,kind);
    if (g.geometry->parametric_kind()!=kind) {
        require_stroke_rebuild_allowed(*g.geometry);
        g.geometry=make_parametric_geometry(g.geometry->contours(),g.geometry->nonzero(),kind);
    }
    validate_graphic(g);return g;
}
// Drop an explicit generator tag while retaining exact geometry and appearance.
[[nodiscard]] inline Graphic detach_parametric(Graphic g) {
    validate_graphic(g);require_object_editable(g);
    if (g.kind!=GraphicKind::VectorPath || !g.geometry || g.geometry->parametric_kind()==ParametricKind::None || g.typography)
        throw std::invalid_argument("Select an explicitly identified generator path");
    g.geometry=ordinary_geometry(std::move(g.geometry));validate_graphic(g);return g;
}
// Decode a small PNG tile after checking its dimensions and file budget before the full decoder.
[[nodiscard]] inline VectorTexturePtr read_vector_texture(std::istream& input) {
    std::array<unsigned char,24> header{};input.read(reinterpret_cast<char*>(header.data()),static_cast<std::streamsize>(header.size()));
    constexpr std::array<unsigned char,16> expected{137,80,78,71,13,10,26,10,0,0,0,13,73,72,68,82};
    if (!input || !std::equal(expected.begin(),expected.end(),header.begin())) throw std::invalid_argument("Texture import requires a small PNG file");
    // Decode the big-endian IHDR dimensions without relying on native byte order.
    const auto dimension=[&](std::size_t i){return (static_cast<std::uint32_t>(header[i])<<24U)|(static_cast<std::uint32_t>(header[i+1U])<<16U)|(static_cast<std::uint32_t>(header[i+2U])<<8U)|header[i+3U];};
    const auto w=dimension(16),h=dimension(20);
    if (!w || !h || w>texture_side_limit || h>texture_side_limit) throw std::invalid_argument("Texture PNG dimensions must be 1..256 pixels");
    input.seekg(0,std::ios::end);const auto size=input.tellg();
    if (!input || size<0 || size>16*1024*1024) throw std::invalid_argument("Texture PNG exceeds the 16 MiB file limit");
    input.seekg(0,std::ios::beg);if (!input) throw std::runtime_error("Cannot rewind texture PNG");
    auto loaded=read_png_stream(input,4U*bytes_per_mib);
    if (!loaded.image || loaded.image->width()!=static_cast<int>(w) || loaded.image->height()!=static_cast<int>(h)) throw std::runtime_error("Texture PNG dimensions changed");
    std::vector<Pixel> pixels;pixels.reserve(static_cast<std::size_t>(w)*h);
    for (unsigned y=0;y<h;++y) for (unsigned x=0;x<w;++x) pixels.push_back(loaded.image->pixel(static_cast<int>(x),static_cast<int>(y)));
    return std::make_shared<const VectorTexture>(w,h,std::move(pixels));
}
// Store a closest-point projection along one sampled contour.
struct ArcProjection {VectorPoint point{};double arc=0,distance2=std::numeric_limits<double>::infinity();};
// Locate a path point in arc-length coordinates; zero-length segments remain safe.
[[nodiscard]] inline ArcProjection project_to_contour(const VectorGeometry& geometry,std::size_t contour,VectorPoint p) {
    if (contour>=geometry.samples().size() || !valid_vector_point(p)) throw std::invalid_argument("Invalid contour projection");
    const auto& line=geometry.samples()[contour];const auto& arc=geometry.arc_lengths()[contour];ArcProjection best;
    for (std::size_t i=1;i<arc.size();++i) {
        const auto a=line[i-1U],b=line[i%line.size()];const double dx=b.x-a.x,dy=b.y-a.y,n=dx*dx+dy*dy;
        const double t=n>0.0?std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/n,0.0,1.0):0.0;
        const VectorPoint q{std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t)};const double x=p.x-q.x,y=p.y-q.y,d=x*x+y*y;
        if (d<best.distance2) best={q,std::lerp(arc[i-1U],arc[i],t),d};
    }
    return best;
}
// Append a distinct path point without exceeding the canonical node budget.
inline void append_distinct(std::vector<VectorPoint>& out,VectorPoint p) {
    if (!out.empty() && out.back().x==p.x && out.back().y==p.y) return;
    if (out.size()>=vector_node_limit || !valid_vector_point(p)) throw std::length_error("Redrawn path exceeds point budget");
    out.push_back(p);
}
// Replace the nearest arc between two anchored ends with a freehand gesture.
// Other contours retain canonical controls; the modified contour becomes a polyline.
[[nodiscard]] inline Graphic redraw_path(Graphic g,std::span<const VectorPoint> draft,double tolerance) {
    require_object_editable(g);
    if (g.typography || g.children || draft.size()<2U || draft.size()>vector_node_limit || !std::isfinite(tolerance) || tolerance<=0.0 || tolerance>256.0) throw std::invalid_argument("Invalid redraw gesture");
    for (const auto p:draft) if (!valid_vector_point(p)) throw std::invalid_argument("Invalid redraw point");
    if (!g.geometry) g=as_vector_path(std::move(g));
    std::size_t selected=0;ArcProjection a,b;
    double best=std::numeric_limits<double>::infinity();
    for (std::size_t i=0;i<g.geometry->contours().size();++i) {
        const auto p=project_to_contour(*g.geometry,i,draft.front()),q=project_to_contour(*g.geometry,i,draft.back());
        if (p.distance2<=tolerance*tolerance && q.distance2<=tolerance*tolerance && p.distance2+q.distance2<best) {a=p;b=q;selected=i;best=p.distance2+q.distance2;}
    }
    if (!std::isfinite(best)) throw std::invalid_argument("Both redraw endpoints must touch the same contour");
    auto contours=g.geometry->contours();auto& c=contours[selected];const auto& line=g.geometry->samples()[selected];const auto& arc=g.geometry->arc_lengths()[selected];
    const double total=arc.back();if (!(total>0.0)) throw std::invalid_argument("Cannot redraw a degenerate contour");
    bool reverse=false;double removed=0;
    if (c.closed) {
        if (g.bitmap_brush || !g.width_profile.empty() || g.stroke_pattern!=StrokePattern::Solid) throw std::invalid_argument("Reset the width profile and dashes before redrawing a closed contour");
        if (a.arc==total) a.arc=0;
        if (b.arc==total) b.arc=0;
        removed=b.arc-a.arc;if (removed<0) removed+=total;
        if (removed>total/2) {std::swap(a,b);removed=total-removed;reverse=true;}
    } else {if (a.arc>b.arc) {std::swap(a,b);reverse=true;}removed=b.arc-a.arc;}
    if (!(removed>1e-8)) throw std::invalid_argument("Redraw endpoints are indistinguishable along the path");
    std::vector<VectorPoint> nodes;
    if (!c.closed) for (std::size_t i=0;i<line.size();++i) if (arc[i]<a.arc) append_distinct(nodes,line[i]);
    append_distinct(nodes,a.point);
    for (std::size_t i=1;i+1U<draft.size();++i) append_distinct(nodes,draft[reverse?draft.size()-1U-i:i]);
    append_distinct(nodes,b.point);
    if (!c.closed) {for (std::size_t i=0;i<line.size();++i) if (arc[i]>b.arc) append_distinct(nodes,line[i]);}
    else {
        std::vector<std::pair<double,std::size_t>> tail;
        for (std::size_t i=0;i<line.size();++i) {double d=arc[i]-b.arc;if (d<=0.0) d+=total;if (d<total-removed) tail.emplace_back(d,i);}
        std::sort(tail.begin(),tail.end());for (const auto& item:tail) append_distinct(nodes,line[item.second]);
        if (nodes.size()>1U && nodes.front().x==nodes.back().x && nodes.front().y==nodes.back().y) nodes.pop_back();
    }
    require_stroke_rebuild_allowed(*g.geometry);retain_fill_axis(g);c.cubic=false;c.nodes=std::move(nodes);g.geometry=make_vector_geometry(std::move(contours),g.geometry->nonzero());g.bounds=g.geometry->bounds();validate_graphic(g);return g;
}
namespace construction {
// Scalar Bernstein evaluation by De Casteljau avoids unstable power-basis evaluation.
[[nodiscard]] inline double cubic_value(const std::array<double,4>& d,double t) noexcept {
    const double a=std::lerp(d[0],d[1],t),b=std::lerp(d[1],d[2],t),c=std::lerp(d[2],d[3],t);
    return std::lerp(std::lerp(a,b,t),std::lerp(b,c,t),t);
}
// Signed-distance tolerance in canvas pixels, not in line-length-dependent units.
inline constexpr double knife_epsilon=1e-9;
// Classify a distance with a small explicit near-line band.
[[nodiscard]] inline int knife_sign(double value) noexcept {
    return value>knife_epsilon?1:value < -knife_epsilon?-1:0;
}
// A cubic's crossing parameters and sides just inside the two endpoints.
struct CubicCrossings {std::vector<double> cuts;int first=0,last=0;};
// Isolate roots on monotonic intervals; retain only side-changing roots.
[[nodiscard]] inline CubicCrossings cubic_crossings(const std::array<double,4>& d) {
    if (std::all_of(d.begin(),d.end(),[](double x){return knife_sign(x)==0;}))
        throw std::invalid_argument("Knife coincides with a cubic or is below distance resolution");
    const double u=d[1]-d[0],v=d[2]-d[1],w=d[3]-d[2];
    const double a=u-2*v+w,b=2*(v-u),c=u;
    std::vector<double> extrema{0,1};
    // Retain distinct interior stationary parameters only.
    const auto add=[&](double t){if (t>0 && t<1) extrema.push_back(t);};
    if (a==0.0) {if (b!=0.0) add(-c/b);}
    else {
        const double disc=std::fma(b,b,-4*a*c);
        if (disc>=0.0) {
            const double q=-0.5*(b+std::copysign(std::sqrt(disc),b));
            if (q==0.0) add(-b/(2*a));else {add(q/a);add(c/q);}
        }
    }
    std::sort(extrema.begin(),extrema.end());extrema.erase(std::unique(extrema.begin(),extrema.end()),extrema.end());
    std::vector<double> roots{0};
    for (std::size_t i=1;i<extrema.size();++i) {
        double lo=extrema[i-1U],hi=extrema[i];
        const double dl=cubic_value(d,lo),dh=cubic_value(d,hi);
        const int sl=knife_sign(dl),sh=knife_sign(dh);
        // A near-zero nonzero extremum with opposing signs may hide two close roots.
        if (i>1U && sl==0 && dl!=0.0 && knife_sign(cubic_value(d,extrema[i-2U]))*dl<0.0 && sh*dl<0.0)
            throw std::invalid_argument("Knife crossing pair is below distance resolution");
        if (sl*sh<0) {
            // Fixed iteration limit and representable-midpoint termination bound all work.
            for (unsigned j=0;j<64U;++j) {
                const double mid=std::midpoint(lo,hi);if (mid==lo || mid==hi) break;
                const double value=cubic_value(d,mid);
                if (value==0.0) {lo=hi=mid;break;}
                if ((value>0)==(sl>0)) lo=mid;else hi=mid;
            }
            const double t=std::midpoint(lo,hi);
            if (!(t>roots.back() && t<1) || std::abs(cubic_value(d,t))>knife_epsilon)
                throw std::invalid_argument("Unresolved cubic knife crossing");
            roots.push_back(t);
        }
        if (i+1U<extrema.size() && sh==0) roots.push_back(extrema[i]);
    }
    roots.push_back(1);
    CubicCrossings result;
    for (std::size_t i=1;i<roots.size();++i) {
        if (roots[i]-roots[i-1U]<1e-12) throw std::invalid_argument("Knife crossings are below parameter resolution");
        const int sign=knife_sign(cubic_value(d,std::midpoint(roots[i-1U],roots[i])));
        if (!sign) throw std::invalid_argument("Knife interval is below distance resolution");
        if (!result.first) result.first=sign;
        if (result.last && result.last!=sign) result.cuts.push_back(roots[i-1U]);
        result.last=sign;
    }
    return result;
}
// Divide a cubic without flattening its geometry; both halves share the same endpoint.
[[nodiscard]] inline std::pair<std::array<VectorPoint,4>,std::array<VectorPoint,4>> subdivide_cubic(const std::array<VectorPoint,4>& p,double t) {
    if (!(t>0 && t<1)) throw std::invalid_argument("Invalid cubic subdivision parameter");
    // Interpolate one control level in canvas coordinates.
    const auto mix=[t](VectorPoint a,VectorPoint b){return VectorPoint{std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t)};};
    const auto a=mix(p[0],p[1]),b=mix(p[1],p[2]),c=mix(p[2],p[3]);
    const auto d=mix(a,b),e=mix(b,c),m=mix(d,e);
    return {{p[0],a,d,m},{m,e,c,p[3]}};
}
// A straight knife expressed in normalized canvas coordinates.
struct KnifeLine {
    VectorPoint origin;
    double dx,dy;
    VectorPoint terminal; // Original endpoint for exact predicates.
    // Signed perpendicular distance in pixels.
    [[nodiscard]] double distance(VectorPoint p) const noexcept {
        return dx*(p.y-origin.y)-dy*(p.x-origin.x);
    }
    // Coordinate along the directed cutting line.
    [[nodiscard]] double along(VectorPoint p) const noexcept {
        return dx*(p.x-origin.x)+dy*(p.y-origin.y);
    }
};
// Validate the endpoints before normalizing the knife direction.
[[nodiscard]] inline KnifeLine make_knife_line(VectorPoint a,VectorPoint b) {
    if (!valid_vector_point(a) || !valid_vector_point(b)) throw std::invalid_argument("Invalid knife line");
    const double length=std::hypot(b.x-a.x,b.y-a.y);
    if (length<1e-6) throw std::invalid_argument("Invalid knife line");
    return {a,(b.x-a.x)/length,(b.y-a.y)/length,b};
}
// Prove coincidence with the original unnormalized binary64 knife line.
// A near-zero computed distance alone is not evidence of collinearity.
[[nodiscard]] inline bool exactly_on_knife(VectorPoint a,VectorPoint b,
        const std::array<VectorPoint,4>& controls,curve_boolean::Budget& budget) {
    const auto [line,curve]=curve_contact::integer_pair({a,a,b,b},controls);
    for (const auto& p:curve) if (curve_contact::determinant(line[0],line[3],p,budget).sign()) return false;
    return true;
}
// Encode a line as an exact-form cubic, including the end point.
[[nodiscard]] inline std::array<VectorPoint,4> line_cubic(VectorPoint a,VectorPoint b) noexcept {
    return {a,{std::lerp(a.x,b.x,1.0/3.0),std::lerp(a.y,b.y,1.0/3.0)},
        {std::lerp(a.x,b.x,2.0/3.0),std::lerp(a.y,b.y,2.0/3.0)},b};
}
// A certified on-line arc covers the interval between these original anchors.
struct KnifeCoincidentSpan {VectorPoint first,last;};
// A maximal oriented chain on one side of the knife; endpoints are cut events.
struct KnifeChain {
    int side=0;
    std::vector<VectorPoint> nodes;
    std::vector<curve_width::Range> ranges;
    std::size_t source_contour=0;
    std::vector<KnifeCoincidentSpan> coincident;
    bool off_line=false;
};
// Detect candidates before dispatch; only exact determinants authorize coincidence.
[[nodiscard]] inline bool closed_knife_coincidence_candidate(const VectorGeometry& geometry,const KnifeLine& line) noexcept {
    for (const auto& c:geometry.contours()) {
        if (!c.closed) continue;
        const auto& n=c.nodes;
        // A collapsed span is not a boundary interval.
        const auto candidate=[&](VectorPoint a,VectorPoint b,VectorPoint d,VectorPoint e) {
            return !(curve_boolean::equal(a,b) && curve_boolean::equal(a,d) && curve_boolean::equal(a,e)) &&
                !knife_sign(line.distance(a)) && !knife_sign(line.distance(b)) &&
                !knife_sign(line.distance(d)) && !knife_sign(line.distance(e));
        };
        if (c.cubic) {
            for (std::size_t i=1;i<n.size();i+=3U) if (candidate(n[i-1U],n[i],n[i+1U],n[i+2U])) return true;
        } else for (std::size_t i=1;i<n.size();++i) if (candidate(n[i-1U],n[i-1U],n[i],n[i])) return true;
        if (candidate(n.back(),n.back(),n.front(),n.front())) return true;
    }
    return false;
}
// Bound temporary control storage before extending a chain.
inline void append_knife_nodes(std::vector<VectorPoint>& dst,std::span<const VectorPoint> src) {
    if (src.size()>vector_node_limit-dst.size()) throw std::length_error("Knife contour exceeds control budget");
    dst.insert(dst.end(),src.begin(),src.end());
}
// Merge consecutive chains without losing source parameters or exact line coverage.
inline void merge_knife_chains(KnifeChain& a,KnifeChain&& b) {
    if (a.side!=b.side || !curve_boolean::equal(a.nodes.back(),b.nodes.front()))
        throw std::logic_error("Discontinuous knife chain merge");
    append_knife_nodes(a.nodes,std::span<const VectorPoint>(b.nodes).subspan(1));
    a.ranges.insert(a.ranges.end(),b.ranges.begin(),b.ranges.end());
    a.coincident.insert(a.coincident.end(),b.coincident.begin(),b.coincident.end());
    a.off_line|=b.off_line;
}
// Partition a cyclic contour into maximal side chains without flattening cubics.
// A non-null exact budget enables retained coincidence in the winding route only.
[[nodiscard]] inline std::vector<KnifeChain> knife_chains(const VectorContour& contour,const KnifeLine& line,bool provenance=false,
        curve_boolean::Budget* coincidence_budget=nullptr) {
    std::vector<KnifeChain> chains;
    std::size_t controls=0;
    // Append a cubic to the current side run, starting a new run at a crossing.
    const auto append=[&](const std::array<VectorPoint,4>& p,int side,curve_width::Range range) {
        if (chains.empty() || chains.back().side!=side) {
            if (controls>=2U*vector_node_limit) throw std::length_error("Knife chain budget exceeded");
            chains.push_back({side,{p[0]},{},0,{},false});++controls;
        }
        if (controls>2U*vector_node_limit-3U) throw std::length_error("Knife chain budget exceeded");
        append_knife_nodes(chains.back().nodes,std::span<const VectorPoint>(p).subspan(1));controls+=3U;
        if (provenance) chains.back().ranges.push_back(range);
        if (!side) chains.back().coincident.push_back({p.front(),p.back()});
        else chains.back().off_line=true;
    };
    // Split a canonical cubic at each isolated side-changing root.
    const auto curve=[&](std::array<VectorPoint,4> p,std::size_t segment) {
        if (std::all_of(p.begin()+1,p.end(),[&p](VectorPoint q){return q.x==p[0].x && q.y==p[0].y;})) return;
        const std::array<double,4> d{line.distance(p[0]),line.distance(p[1]),line.distance(p[2]),line.distance(p[3])};
        if (coincidence_budget && std::all_of(d.begin(),d.end(),
                // Only near-line hulls require the exact determinant predicate.
                [](double v){return knife_sign(v)==0;})) {
            if (!exactly_on_knife(line.origin,line.terminal,p,*coincidence_budget))
                throw std::invalid_argument("Closed Knife cubic below distance resolution");
            // Along a nonconstant line, a dominant coordinate is injective.
            // Continuity and exact scalar nonnegativity prove anchor coverage.
            const auto coordinate=[&](VectorPoint q){return std::abs(line.dx)>=std::abs(line.dy)?q.x:q.y;};
            const double first=coordinate(p.front()),last=coordinate(p.back());
            const double lo=std::min(first,last),hi=std::max(first,last);
            if (!(hi>lo) || ((coordinate(p[1])<lo || coordinate(p[1])>hi || coordinate(p[2])<lo || coordinate(p[2])>hi) &&
                    !curve_contact::anchor_extent(p,std::abs(line.dx)<std::abs(line.dy),*coincidence_budget)))
                throw std::invalid_argument("Closed Knife on-line cubic extent is unresolved");
            append(p,0,{segment,0,1});return;
        }
        const auto roots=cubic_crossings(d);
        int side=roots.first;double previous=0;
        for (const double t:roots.cuts) {
            const auto [left,right]=subdivide_cubic(p,(t-previous)/(1-previous));
            append(left,side,{segment,previous,t});p=right;side=-side;previous=t;
        }
        append(p,side,{segment,previous,1});
    };
    // Classify and split a straight segment without solving a cubic equation.
    const auto straight=[&](VectorPoint a,VectorPoint b,std::size_t segment) {
        if (a.x==b.x && a.y==b.y) return;
        const double da=line.distance(a),db=line.distance(b);
        const int sa=knife_sign(da),sb=knife_sign(db);
        if (!sa && !sb) {
            if (!coincidence_budget || !exactly_on_knife(line.origin,line.terminal,{a,a,b,b},*coincidence_budget))
                throw std::invalid_argument("Knife coincidence is unresolved");
            append(line_cubic(a,b),0,{segment,0,1});return;
        }
        if (sa*sb<0) {
            const double t=da/(da-db);const VectorPoint p{std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t)};
            append(line_cubic(a,p),sa,{segment,0,t});append(line_cubic(p,b),sb,{segment,t,1});
        } else append(line_cubic(a,b),sa?sa:sb,{segment,0,1});
    };
    const auto& nodes=contour.nodes;
    if (contour.cubic) {
        for (std::size_t i=1;i<nodes.size();i+=3U) curve({nodes[i-1U],nodes[i],nodes[i+1U],nodes[i+2U]},(i-1U)/3U);
    } else for (std::size_t i=1;i<nodes.size();++i) straight(nodes[i-1U],nodes[i],i-1U);
    // Closed cubic contours can also have an implicit straight closing edge.
    straight(nodes.back(),nodes.front(),(nodes.size()-1U)/(contour.cubic?3U:1U));
    if (chains.empty()) throw std::invalid_argument("Degenerate closed knife contour");
    if (std::any_of(chains.begin(),chains.end(),
            // An exact coincident chain has no signed side yet.
            [](const KnifeChain& c){return !c.side;})) {
        // Retain every original on-line arc with its cyclic predecessor.
        // Entirely on-line contours use a deterministic provisional side.
        int side=1;
        for (auto i=chains.rbegin();i!=chains.rend();++i) if (i->side) {side=i->side;break;}
        std::vector<KnifeChain> merged;merged.reserve(chains.size());
        for (auto& c:chains) {
            if (c.side) side=c.side;else c.side=side;
            if (!merged.empty() && merged.back().side==side) merge_knife_chains(merged.back(),std::move(c));
            else merged.push_back(std::move(c));
        }
        chains=std::move(merged);
    }
    if (chains.size()>1U && chains.front().side==chains.back().side) {
        auto tail=std::move(chains.back());chains.pop_back();
        merge_knife_chains(tail,std::move(chains.front()));
        chains.front()=std::move(tail);
    }
    if (chains.size()>1U && chains.size()%2U!=0U) throw std::logic_error("Unbalanced cyclic knife sides");
    return chains;
}
// One chain endpoint on the knife; even IDs are starts and odd IDs are ends.
struct KnifeEndpoint {double position;std::size_t id;};
// Pair sorted knife events, rejecting ambiguous contacts and incompatible orientations.
[[nodiscard]] inline std::vector<std::size_t> knife_partners(const std::vector<KnifeChain>& chains,const KnifeLine& line,bool nonzero) {
    std::vector<KnifeEndpoint> endpoints;endpoints.reserve(2U*chains.size());
    for (std::size_t i=0;i<chains.size();++i) {
        const auto& n=chains[i].nodes;
        if (std::abs(line.distance(n.front()))>knife_epsilon || std::abs(line.distance(n.back()))>knife_epsilon)
            throw std::invalid_argument("Knife endpoint exceeds distance resolution");
        endpoints.push_back({line.along(n.front()),2U*i});endpoints.push_back({line.along(n.back()),2U*i+1U});
    }
    std::sort(endpoints.begin(),endpoints.end(),[](const KnifeEndpoint& a,const KnifeEndpoint& b){return a.position<b.position;});
    std::vector<std::size_t> partner(endpoints.size());
    for (std::size_t i=0;i<endpoints.size();++i) {
        if (i && endpoints[i].position-endpoints[i-1U].position<=2*knife_epsilon)
            throw std::invalid_argument("Coincident knife crossings have unresolved topology");
        if (i%2U==0U) {
            const auto a=endpoints[i].id,b=endpoints[i+1U].id;
            if (nonzero && a%2U==b%2U) throw std::invalid_argument("Overlapping nonzero knife intervals require Boolean reconstruction");
            partner[a]=b;partner[b]=a;
        }
    }
    return partner;
}
// Connect adjacent crossing events and traverse the resulting degree-two graph.
// Even-odd fill permits reversal; nonzero fill must retain the original orientation.
inline void close_knife_chains(const std::vector<KnifeChain>& chains,const KnifeLine& line,bool nonzero,
        std::vector<VectorContour>& output,std::size_t& total) {
    const auto partner=knife_partners(chains,line,nonzero);
    // Read a chain endpoint without copying its canonical controls.
    const auto point_at=[&](std::size_t id){const auto& n=chains[id/2U].nodes;return id%2U?n.back():n.front();};
    std::vector<unsigned char> used(chains.size());
    for (std::size_t i=0;i<chains.size();++i) {
        if (used[i]) continue;
        if (output.size()>=vector_contour_limit) throw std::length_error("Knife contour budget exceeded");
        VectorContour c{true,true,{point_at(2U*i)}};
        const std::size_t first=2U*i;std::size_t at=first;
        do {
            const auto index=at/2U;const auto& n=chains[index].nodes;
            if (used[index] || (nonzero && at%2U)) throw std::logic_error("Invalid knife chain traversal");
            used[index]=1;
            if (at%2U) {
                if (n.size()-1U>vector_node_limit-c.nodes.size()) throw std::length_error("Knife contour exceeds control budget");
                c.nodes.insert(c.nodes.end(),n.rbegin()+1,n.rend());
            } else append_knife_nodes(c.nodes,std::span<const VectorPoint>(n).subspan(1));
            const auto next=partner[at^1U];
            if (next==first) break; // The implicit closing edge lies on the knife.
            const auto connector=line_cubic(c.nodes.back(),point_at(next));
            append_knife_nodes(c.nodes,std::span<const VectorPoint>(connector).subspan(1));at=next;
        } while (true);
        if (c.nodes.size()>vector_node_limit-total) throw std::length_error("Knife geometry exceeds control budget");
        total+=c.nodes.size();output.push_back(std::move(c));
    }
}
// Prove a nonempty sampled interior by a bounded scanline witness away from vertices.
// This is an existence check for the renderer's polygon cache, not an analytic area bound.
[[nodiscard]] inline bool knife_has_interior(const VectorGeometry& geometry) {
    std::vector<double> rows;rows.reserve(geometry.sample_count());
    for (const auto& contour:geometry.samples()) for (const auto p:contour) rows.push_back(p.y);
    std::sort(rows.begin(),rows.end());rows.erase(std::unique(rows.begin(),rows.end()),rows.end());
    std::vector<std::pair<double,int>> events;events.reserve(geometry.sample_count());
    std::size_t work=0;
    if (rows.size()<2U) return false;
    for (std::size_t probe=0;probe+1U<rows.size();++probe) {
        // Begin at the middle slab; test all other slabs in cyclic order if needed.
        const std::size_t i=(probe+(rows.size()-1U)/2U)%(rows.size()-1U);
        if (rows[i+1U]-rows[i]<=2*knife_epsilon) continue;
        if (geometry.sample_count()>work_limit-work) throw std::length_error("Knife interior witness work budget exceeded");
        work+=geometry.sample_count();events.clear();
        const double y=std::midpoint(rows[i],rows[i+1U]);
        for (const auto& contour:geometry.samples()) {
            auto a=contour.back();
            for (const auto b:contour) {
                if ((a.y>y)!=(b.y>y)) events.emplace_back(std::lerp(a.x,b.x,(y-a.y)/(b.y-a.y)),b.y>a.y?1:-1);
                a=b;
            }
        }
        std::sort(events.begin(),events.end());int winding=0;
        for (std::size_t j=0;j+1U<events.size();++j) {
            winding+=events[j].second;
            const bool inside=geometry.nonzero()?winding!=0:(winding%2)!=0;
            if (inside && events[j+1U].first-events[j].first>2*knife_epsilon) {
                if (geometry.sample_count()>work_limit-work) throw std::length_error("Knife interior witness work budget exceeded");
                work+=geometry.sample_count();
                if (geometry.contains({std::midpoint(events[j].first,events[j+1U].first),y})) return true;
            }
        }
    }
    return false;
}
// Clip ordinary closed canonical contours while retaining their original cubic arcs.
[[nodiscard]] inline std::pair<VectorGeometryPtr,VectorGeometryPtr> clip_closed_curves(const VectorGeometry& geometry,const KnifeLine& line,bool require_two=true) {
    std::array<std::vector<VectorContour>,2> closed;
    std::array<std::vector<KnifeChain>,2> chains;
    std::array<std::size_t,2> total{},pending{};
    if (!geometry.all_closed()) throw std::invalid_argument("Knife requires closed contours");
    for (const auto& contour:geometry.contours()) {
        auto runs=knife_chains(contour,line);
        if (runs.size()==1U) {
            const std::size_t side=runs.front().side>0?0U:1U;
            if (contour.nodes.size()>vector_node_limit-total[side]) throw std::length_error("Knife geometry exceeds control budget");
            total[side]+=contour.nodes.size();closed[side].push_back(contour);
        } else for (auto& run:runs) {
            const std::size_t side=run.side>0?0U:1U;
            if (run.nodes.size()>vector_node_limit-pending[side]) throw std::length_error("Knife chain budget exceeded");
            pending[side]+=run.nodes.size();chains[side].push_back(std::move(run));
        }
    }
    for (std::size_t side=0;side<2U;++side) {
        close_knife_chains(chains[side],line,geometry.nonzero(),closed[side],total[side]);
        if (require_two && closed[side].empty()) throw std::invalid_argument("Knife does not divide the selected contours");
    }
    VectorGeometryPtr positive,negative;
    if (!closed[0].empty()) positive=make_vector_geometry(std::move(closed[0]),geometry.nonzero());
    if (!closed[1].empty()) negative=make_vector_geometry(std::move(closed[1]),geometry.nonzero());
    if (positive && negative && (!knife_has_interior(*positive) || !knife_has_interior(*negative)))
        throw std::invalid_argument("Knife halves require resolvable filled interiors");
    return {std::move(positive),std::move(negative)};
}
// Extract anchors from contours known by construction to consist only of straight arcs.
// This restores the original editable polygon representation after cubic-form traversal.
[[nodiscard]] inline VectorGeometryPtr straight_anchors(VectorGeometryPtr geometry) {
    if (!geometry) return {};
    auto contours=geometry->contours();
    for (auto& c:contours) {
        if (!c.cubic) continue;
        std::vector<VectorPoint> points;points.reserve((c.nodes.size()+2U)/3U);
        for (std::size_t i=0;i<c.nodes.size();i+=3U) append_distinct(points,c.nodes[i]);
        if (points.size()>1U && curve_boolean::equal(points.front(),points.back())) points.pop_back();
        if (points.size()<3U) throw std::invalid_argument("Degenerate straight arrangement boundary");
        c.cubic=false;c.nodes=std::move(points);
    }
    return make_vector_geometry(std::move(contours),geometry->nonzero());
}
// Clip a straight nonlattice arrangement while retaining the original line representation.
// First reconstruct the actual filled set, including overlapping nonzero contours.
[[nodiscard]] inline std::pair<VectorGeometryPtr,VectorGeometryPtr> clip_straight_arrangement(
        const VectorGeometry& geometry,const KnifeLine& line) {
    curve_boolean::Budget budget;
    auto boundary=straight_anchors(curve_boolean::materialize_transverse(geometry,nullptr,PathBoolean::Union,budget));
    if (!boundary) return {};
    if (boundary->nonzero()!=geometry.nonzero())
        boundary=make_vector_geometry(boundary->contours(),geometry.nonzero());
    // Do not classify nonzero near-line distances as exact vertex contacts.
    for (const auto& c:boundary->contours()) for (const auto p:c.nodes) {
        const double d=line.distance(p);
        if (d!=0.0 && std::abs(d)<=knife_epsilon) throw std::invalid_argument("Knife vertex lies below distance resolution");
    }
    auto halves=clip_closed_curves(*boundary,line,false);
    return {straight_anchors(std::move(halves.first)),straight_anchors(std::move(halves.second))};
}
// Retain the established curve clipping route. Overlapping nonzero winding intervals
// can first be normalized into the boundary of the actual filled set.
[[nodiscard]] inline std::pair<VectorGeometryPtr,VectorGeometryPtr> clip_resolved_curves(
        const VectorGeometry& geometry,const KnifeLine& line,bool require_two=true) {
    try {return clip_closed_curves(geometry,line,require_two);}
    catch (const std::invalid_argument&) {
        curve_boolean::Budget budget;
        auto boundary=curve_boolean::materialize_transverse(geometry,nullptr,PathBoolean::Union,budget);
        if (!boundary) {
            if (require_two) throw std::invalid_argument("Knife requires a nonempty filled set");
            return {};
        }
        return clip_closed_curves(*boundary,line,require_two);
    }
}
// Add a width knot at a mapped arc position, checking shared endpoints exactly.
inline void append_width_knot(std::vector<curve_width::Knot>& desired,double x,double y) {
    if (!desired.empty()) {
        if (x==desired.back().x && y==desired.back().y) return;
        if (!(x>desired.back().x)) throw std::invalid_argument("Closed knife width mapping below resolution");
    }
    if (desired.size()>=4U*vector_sample_limit) throw std::length_error("Closed knife width mapping budget exceeded");
    desired.push_back({x,y});
}
// Compose source and destination renderer arc coordinates for one retained subarc.
// Every source/target chord break and original width knot enters the error oracle.
inline void append_retained_width(std::vector<curve_width::Knot>& desired,
        std::span<const WidthStop> stops,std::span<const curve_width::Knot> source,
        std::span<const curve_width::Knot> target,curve_width::Range range,std::size_t segment,bool reversed=false) {
    const double lo=static_cast<double>(range.segment)+range.first,hi=static_cast<double>(range.segment)+range.last;
    const double s0=reversed?hi:lo,s1=reversed?lo:hi;
    const double t0=static_cast<double>(segment),t1=t0+1;
    if (!(hi>lo)) throw std::invalid_argument("Collapsed closed knife parameter interval");
    std::vector<double> events{0,1};
    // Map interior chord knots to destination traversal order, including reversed source arcs.
    const auto add=[&](std::span<const curve_width::Knot> map,double from,double to) {
        const auto first=std::upper_bound(map.begin(),map.end(),std::min(from,to),
            // Locate the first interior parameter knot.
            [](double key,const curve_width::Knot& k){return key<k.x;});
        for (auto it=first;it!=map.end() && it->x<std::max(from,to);++it)
            events.push_back((it->x-from)/(to-from));
    };
    add(source,s0,s1);add(target,t0,t1);
    std::sort(events.begin(),events.end());events.erase(std::unique(events.begin(),events.end()),events.end());
    double old=curve_width::evaluate(source,s0),pos=curve_width::evaluate(target,t0);
    append_width_knot(desired,pos,width_factor(stops,old));
    for (std::size_t i=1;i<events.size();++i) {
        const double next=curve_width::evaluate(source,std::lerp(s0,s1,events[i]));
        const double end=curve_width::evaluate(target,std::lerp(t0,t1,events[i]));
        if (!(end>pos && (reversed?next<old:next>old))) throw std::invalid_argument("Closed knife arc map below resolution");
        // Insert each original width breakpoint in destination order.
        const auto insert=[&](const WidthStop& k) {
            append_width_knot(desired,std::lerp(pos,end,(k.position-old)/(next-old)),k.factor);
        };
        if (reversed) {
            auto it=std::lower_bound(stops.begin(),stops.end(),old,
                // Exclude the already emitted starting knot.
                [](const WidthStop& k,double key){return k.position<key;});
            while (it!=stops.begin()) {--it;if (it->position<=next) break;insert(*it);}
        } else {
            const auto first=std::upper_bound(stops.begin(),stops.end(),old,
                // Exclude the already emitted starting knot.
                [](double key,const WidthStop& k){return key<k.position;});
            for (auto it=first;it!=stops.end() && it->position<next;++it) insert(*it);
        }
        append_width_knot(desired,end,width_factor(stops,next));old=next;pos=end;
    }
}
// An explicit open cubic cycle shares the closed contour's sampled arc coordinates.
// The sole allowable extra closed-cache element is its redundant zero-length seam.
inline void verify_closed_arc_map(const VectorGeometry& closed,const VectorGeometry& open,std::size_t contour=0) {
    const auto& a=closed.arc_lengths().at(contour);const auto& b=open.arc_lengths().front();
    if ((a.size()!=b.size() && a.size()!=b.size()+1U) || !std::equal(b.begin(),b.end(),a.begin()) || a.back()!=b.back())
        throw std::invalid_argument("Closed knife sampled arc map mismatch");
}
// Encode the complete original cycle as an open cubic stream with an explicit seam.
[[nodiscard]] inline VectorGeometryPtr open_cubic_cycle(const VectorContour& c,bool nonzero) {
    VectorContour open{true,false,{c.nodes.front()}};
    if (c.cubic) open.nodes=c.nodes;
    else for (std::size_t i=1;i<c.nodes.size();++i) {
        const auto p=line_cubic(c.nodes[i-1U],c.nodes[i]);append_knife_nodes(open.nodes,std::span<const VectorPoint>(p).subspan(1));
    }
    if (!curve_boolean::equal(open.nodes.back(),open.nodes.front())) {
        const auto p=line_cubic(open.nodes.back(),open.nodes.front());append_knife_nodes(open.nodes,std::span<const VectorPoint>(p).subspan(1));
    }
    return make_vector_geometry({std::move(open)},nonzero);
}
// A canonical retained subarc identifies its original contour and parameter range.
struct ClosedSourceRange {std::size_t contour;curve_width::Range range;bool reversed=false;};
// Paint ordering is independent of the reconstructed boundary's seam and topology.
struct OrderedKnifeRun {std::size_t order;StrokeLineage run;};
// Trim inherited source chords to the newly retained half-open interval.
inline void trim_closed_source(StrokeLineage& run,const StrokeLineage& original) {
    const auto begin=std::upper_bound(original.points.begin(),original.points.end(),run.first(),
        // Include the chord crossing the start of the retained interval.
        [](double key,const StrokeSourcePoint& k){return key<k.arc;});
    const auto end=std::lower_bound(begin,original.points.end(),run.last(),
        // Include the chord endpoint enclosing the retained end.
        [](const StrokeSourcePoint& k,double key){return k.arc<key;});
    if (begin==original.points.begin() || end==original.points.end()) throw std::invalid_argument("Invalid closed Knife inherited chord extent");
    run.points.assign(begin-1,end+1);
}
// Compose an inherited closed run with a map from the new component to the old
// contour's sampled arc. Keep original chord endpoints and paint order exactly.
[[nodiscard]] inline StrokeLineage compose_closed_run(const StrokeLineage& current,const StrokeLineage& original,
        double first,double last,std::span<const WidthStop> old_width,std::span<const WidthStop> new_width) {
    StrokeLineage run;run.total=original.total;run.local_total=current.local_total;run.exclusive_end=true;run.hidden=original.hidden;run.prior=original.prior;
    if (original.original_width(old_width)) {
        run.source_width=original.source_width;run.local_width.assign(new_width.begin(),new_width.end());
    }
    if (original.local_total!=current.total) throw std::invalid_argument("Closed Knife source arc extent mismatch");
    std::vector<double> events{first,last};
    for (const auto& k:current.map) if (k.source>first && k.source<last) events.push_back(k.source);
    for (const auto& k:original.map) {
        const double x=k.local;
        if (x>first && x<last) events.push_back(x);
    }
    std::sort(events.begin(),events.end());events.erase(std::unique(events.begin(),events.end()),events.end());
    if (events.size()>vector_sample_limit) throw std::length_error("Closed Knife composed map budget exceeded");
    // Store knots in ascending original paint order, even after two reversals.
    if (original.reversed_local()) std::reverse(events.begin(),events.end());
    const bool reversed=current.reversed_local()!=original.reversed_local();
    for (const double x:events) {
        const double local=current.local_at(x);
        const double arc=original.source_at(x);
        if (!run.map.empty() && !((reversed?local<run.map.back().local:local>run.map.back().local) && arc>run.map.back().source)) {
            // Normalization can map two coincident representable breakpoints to
            // the same pair. Retain one; do not merge distinct source intervals.
            if (local==run.map.back().local && arc==run.map.back().source) continue;
            throw std::invalid_argument("Closed Knife composed map below resolution");
        }
        run.map.push_back({local,arc});
    }
    trim_closed_source(run,original);return run;
}
// Compose the original-direction fragment map with the actual reversed owner's
// sampled parameter map. Use both sets of tessellation knots; never assume that
// reverse traversal produces the same floating-point cumulative chord lengths.
inline void reverse_closed_local_map(StrokeLineage& current,const VectorGeometry& fragment,
        std::span<const curve_width::Knot> target_map,std::size_t at,std::size_t end) {
    const auto forward=curve_width::arc_map(fragment,0,{},1.0);
    std::vector<curve_width::Knot> inverse;inverse.reserve(forward.size());
    for (const auto& k:forward) inverse.push_back({k.y,k.x});
    const double lo=static_cast<double>(at),hi=static_cast<double>(end);
    std::vector<double> events;events.reserve(current.map.size()+target_map.size());
    for (const auto& k:current.map) events.push_back(k.local);
    for (const auto& k:target_map) if (k.x>lo && k.x<hi)
        events.push_back(curve_width::evaluate(forward,hi-k.x));
    std::sort(events.begin(),events.end());events.erase(std::unique(events.begin(),events.end()),events.end());
    if (events.size()>vector_sample_limit) throw std::length_error("Reversed Knife map budget exceeded");
    std::vector<StrokePhaseKnot> mapped;mapped.reserve(events.size());
    for (const double x:events) {
        const double local=curve_width::evaluate(target_map,hi-curve_width::evaluate(inverse,x));
        const double source=current.source_at(x);
        if (!mapped.empty() && !(local<mapped.back().local && source>mapped.back().source)) {
            if (local==mapped.back().local && source==mapped.back().source) continue;
            throw std::invalid_argument("Reversed Knife map below coordinate resolution");
        }
        mapped.push_back({local,source});
    }
    current.map=std::move(mapped);
}
// A cut-line piece either replays one common seam cycle or stays unpainted.
struct KnifeSeamPiece {
    VectorPoint first{},last{};
    double start=0,end=0,total=0;
    std::size_t order=0;
    bool hidden=true;
};
// A winding-preserving halfplane closure, in original contour order.
struct WindingKnifePlan {
    std::vector<std::size_t> next,from,to;
    std::vector<VectorPoint> events;
    std::vector<KnifeSeamPiece> seams;
    std::vector<std::size_t> owner;
};
// Paint consecutive eligible intervals as one ascending, end-exclusive seam.
inline void paint_winding_knife_seams(WindingKnifePlan& plan,const KnifeLine& line,const std::vector<bool>& paint) {
    const auto count=plan.events.size(),n=plan.next.size();
    // Consecutive filled intervals share one ascending, end-exclusive seam
    // cycle, including when their owning original contours change.
    for (std::size_t i=0;i+1U<count;) {
        if (!paint[i]) {plan.owner[i]=n;++i;continue;}
        auto j=i+1U;while (j+1U<count && paint[j]) ++j;
        const auto first=plan.events[i],last=plan.events[j];
        const double total=std::hypot(last.x-first.x,last.y-first.y),base=line.along(first),extent=line.along(last)-base;
        if (!(total>0 && extent>0)) throw std::invalid_argument("Collapsed winding Knife seam");
        // Evaluate each event at its relative projected distance on the seam.
        const auto distance=[&](std::size_t k){return k==i?0.0:k==j?total:(line.along(plan.events[k])-base)/extent*total;};
        for (auto k=i;k<j;++k) {
            const double start=distance(k),end=distance(k+1U);
            if (!(start>=0 && end>start && end<=total)) throw std::invalid_argument("Unresolved winding Knife seam extent");
            plan.seams[k]={first,last,start,end,total,i,false};
        }
        i=j;
    }
}
// Build successor links between retained runs of each original closed contour.
inline void link_winding_knife_chains(const std::vector<KnifeChain>& chains,WindingKnifePlan& plan) {
    const auto n=chains.size();plan.next.resize(n);plan.from.resize(n);plan.to.resize(n);
    for (std::size_t i=0;i<n;) {
        auto j=i+1U;
        while (j<n && chains[j].source_contour==chains[i].source_contour) {plan.next[j-1U]=j;++j;}
        plan.next[j-1U]=i;i=j;
    }
}
// Pair each retained chain with the next chain of its own cyclic source. Split
// bridges at every distinct event, accumulate signed multiplicities, and assign
// one paint owner to each filled interval. No original contour arc is removed.
[[nodiscard]] inline WindingKnifePlan winding_knife_plan(const std::vector<KnifeChain>& chains,const KnifeLine& line,bool nonzero,curve_boolean::Budget& budget) {
    WindingKnifePlan plan;
    const auto n=chains.size();link_winding_knife_chains(chains,plan);
    if (!n) return plan;
    std::vector<KnifeEndpoint> endpoints;endpoints.reserve(2U*n);
    for (std::size_t i=0;i<n;++i) {
        const auto& c=chains[i];
        if (std::abs(line.distance(c.nodes.front()))>knife_epsilon || std::abs(line.distance(c.nodes.back()))>knife_epsilon)
            throw std::invalid_argument("Winding Knife endpoint exceeds distance resolution");
        endpoints.push_back({line.along(c.nodes.front()),2U*i});endpoints.push_back({line.along(c.nodes.back()),2U*i+1U});
    }
    // Sort exact event locations along the line, with deterministic tie order.
    std::sort(endpoints.begin(),endpoints.end(),[](const KnifeEndpoint& a,const KnifeEndpoint& b){
        return a.position==b.position?a.id<b.id:a.position<b.position;
    });
    std::vector<std::size_t> event_index(2U*n);
    for (std::size_t i=0;i<endpoints.size();++i) {
        const auto e=endpoints[i];const auto& points=chains[e.id/2U].nodes;
        const auto point=e.id%2U?points.back():points.front();
        if (i && e.position-endpoints[i-1U].position<=2*knife_epsilon) {
            if (!curve_boolean::equal(point,plan.events.back())) throw std::invalid_argument("Winding Knife events below resolution");
        } else plan.events.push_back(point);
        event_index[e.id]=plan.events.size()-1U;
    }
    const auto count=plan.events.size();
    if (count>vector_node_limit) throw std::length_error("Winding Knife event budget exceeded");
    plan.owner.assign(count,n);plan.seams.resize(count);
    std::vector<int> delta(count);
    for (std::size_t i=0;i<n;++i) {
        const auto a=event_index[2U*i+1U],b=event_index[2U*plan.next[i]];
        plan.from[i]=a;plan.to[i]=b;
        if (a==b) continue;
        const auto lo=std::min(a,b),hi=std::max(a,b);const int sign=a<b?1:-1;
        delta[lo]+=sign;delta[hi]-=sign;
        budget.take(hi-lo);
        for (auto k=lo;k<hi;++k) if (plan.owner[k]==n) plan.owner[k]=i;
    }
    int winding=0;std::vector<bool> paint(count,false);
    for (std::size_t i=0;i<count;++i) {
        winding+=delta[i];paint[i]=nonzero?winding!=0:winding%2!=0;
        if (paint[i] && (i+1U==count || plan.owner[i]==n)) throw std::logic_error("Unbalanced winding Knife seam");
    }
    if (winding!=0) throw std::logic_error("Unbalanced winding Knife intervals");
    paint_winding_knife_seams(plan,line,paint);
    return plan;
}
// Resolve both halfplanes on the same line-event partition. Original on-line
// arcs contribute oriented winding and coverage, but are never synthetic seams.
// Net directed edge multiplicity gives the adjacent winding (up to side sign).
[[nodiscard]] inline std::array<WindingKnifePlan,2> coincident_winding_knife_plans(
        const std::array<std::vector<KnifeChain>,2>& halves,const std::array<std::vector<KnifeChain>,2>& whole,
        const KnifeLine& line,bool nonzero,curve_boolean::Budget& budget) {
    std::vector<VectorPoint> events;
    // Bound the shared partition before storing an endpoint.
    const auto add=[&](VectorPoint p) {
        if (std::abs(line.distance(p))>knife_epsilon) throw std::invalid_argument("Knife event exceeds distance resolution");
        if (events.size()>=4U*vector_node_limit) throw std::length_error("Coincident Knife event budget exceeded");
        budget.take();events.push_back(p);
    };
    for (std::size_t side=0;side<2U;++side) {
        for (const auto& c:halves[side]) {add(c.nodes.front());add(c.nodes.back());}
        for (const auto* group:{&halves[side],&whole[side]}) for (const auto& c:*group)
            for (const auto& span:c.coincident) {add(span.first);add(span.last);}
    }
    // Order events by the same projection used to create each seam.
    const auto less=[&](VectorPoint a,VectorPoint b){return line.along(a)<line.along(b);};
    std::sort(events.begin(),events.end(),less);
    std::size_t count=0;
    for (const auto p:events) {
        if (count && line.along(p)-line.along(events[count-1U])<=2*knife_epsilon) {
            if (!curve_boolean::equal(p,events[count-1U])) throw std::invalid_argument("Coincident Knife events below resolution");
        } else events[count++]=p;
    }
    events.resize(count);
    if (count>vector_node_limit) throw std::length_error("Coincident Knife partition budget exceeded");
    // Every queried point was inserted above; no tolerance-based snapping.
    const auto event=[&](VectorPoint p) {
        const auto i=std::lower_bound(events.begin(),events.end(),p,less);
        if (i==events.end() || !curve_boolean::equal(*i,p)) throw std::logic_error("Missing Knife event");
        return static_cast<std::size_t>(i-events.begin());
    };
    std::array<WindingKnifePlan,2> plans;
    std::array<std::vector<bool>,2> occupied,original;
    for (std::size_t side=0;side<2U;++side) {
        const auto& chains=halves[side];auto& plan=plans[side];const auto n=chains.size();
        link_winding_knife_chains(chains,plan);plan.events=events;
        plan.owner.assign(count,n);plan.seams.resize(count);
        std::vector<int> delta(count),coverage(count);
        // Add an oriented interval by difference updates; reversed spans negate winding.
        const auto accumulate=[&](std::size_t a,std::size_t b,bool retained) {
            if (a==b) return;
            const auto lo=std::min(a,b),hi=std::max(a,b);const int sign=a<b?1:-1;
            delta[lo]+=sign;delta[hi]-=sign;
            if (retained) {++coverage[lo];--coverage[hi];}
        };
        for (std::size_t i=0;i<n;++i) {
            const auto a=event(chains[i].nodes.back()),b=event(chains[plan.next[i]].nodes.front());
            plan.from[i]=a;plan.to[i]=b;accumulate(a,b,false);
            const auto lo=std::min(a,b),hi=std::max(a,b);budget.take(hi-lo);
            for (auto k=lo;k<hi;++k) if (plan.owner[k]==n) plan.owner[k]=i;
        }
        for (const auto* group:{&chains,&whole[side]}) for (const auto& c:*group)
            for (const auto& span:c.coincident) accumulate(event(span.first),event(span.last),true);
        occupied[side].resize(count);original[side].resize(count);int winding=0,covered=0;
        for (std::size_t i=0;i<count;++i) {
            winding+=delta[i];covered+=coverage[i];
            if (covered<0) throw std::logic_error("Unbalanced Knife original coverage");
            occupied[side][i]=nonzero?winding!=0:winding%2!=0;original[side][i]=covered!=0;
        }
        if (winding || covered) throw std::logic_error("Unbalanced Knife line partition");
    }
    for (std::size_t side=0;side<2U;++side) {
        auto& plan=plans[side];std::vector<bool> paint(count);
        for (std::size_t i=0;i<count;++i) {
            // A new seam belongs only to a cut through the actual filled set,
            // and cannot duplicate an original retained interval on this side.
            paint[i]=occupied[0][i] && occupied[1][i] && !original[side][i];
            if (paint[i] && (i+1U==count || plan.owner[i]==plan.next.size()))
                throw std::logic_error("Missing coincident Knife seam owner");
        }
        paint_winding_knife_seams(plan,line,paint);
    }
    return plans;
}
// Retain the source phase on every original subarc. New closing edges have their
// own zero-based, end-exclusive phase; they paint after retained source runs.
inline void closed_component_runs(const Graphic& source,const std::vector<VectorGeometryPtr>& open_cycles,
        const VectorGeometry& target,std::span<const std::optional<ClosedSourceRange>> ranges,
        std::span<const WidthStop> new_width,std::size_t contour,std::vector<OrderedKnifeRun>& out,std::size_t& cost,
        const VectorGeometry* phase_reference,std::span<const std::size_t> phase_indices,
        std::span<const KnifeSeamPiece> seams={}) {
    if (!seams.empty() && seams.size()!=ranges.size()) throw std::logic_error("Invalid Knife seam map");
    auto target_map=curve_width::arc_map(target,0,{},1.0);
    const auto& target_arc=target.arc_lengths().front();
    // Use the actual prefix lengths, not a division/multiplication round trip.
    for (std::size_t i=0;i<target_map.size();++i) target_map[i].y=target_arc[i];
    const auto& nodes=target.contours().front().nodes;const auto& inherited=source.geometry->stroke_lineage();
    const auto old_count=inherited?inherited->runs.size():open_cycles.size();
    // Charge each stored run before adding it to the result, even if its data is shared.
    const auto add=[&](std::size_t order,StrokeLineage run) {
        run.contour=contour;run.exclusive_end=true;run.local_total=target_arc.back();
        const auto n=1U+run.sample_cost();
        if (out.size()>=vector_node_limit || n>1'048'576U-cost) throw std::length_error("Closed Knife phase storage budget exceeded");
        cost+=n;out.push_back({order,std::move(run)});
    };
    for (std::size_t at=0;at<ranges.size();) {
        std::size_t end=at+1U;
        if (!ranges[at]) {
            const auto a=nodes[3U*at],b=nodes[3U*end];const double length=std::hypot(b.x-a.x,b.y-a.y);
            if (!(length>0)) throw std::invalid_argument("Collapsed Knife connector phase");
            StrokeLineage run;run.total=length;run.points={{a,0},{b,length}};
            run.map={{curve_width::evaluate(target_map,static_cast<double>(at)),0},
                {curve_width::evaluate(target_map,static_cast<double>(end)),length}};
            std::size_t order=old_count;
            if (!seams.empty()) {
                const auto& seam=seams[at];run.hidden=seam.hidden;
                if (!seam.hidden) {
                    const bool reversed=std::hypot(a.x-seam.first.x,a.y-seam.first.y)>std::hypot(b.x-seam.first.x,b.y-seam.first.y);
                    run.total=seam.total;run.points={{seam.first,0},{seam.last,seam.total}};
                    if (reversed) std::reverse(run.map.begin(),run.map.end());
                    run.map[0].source=seam.start;run.map[1].source=seam.end;order+=seam.order;
                }
            }
            // A uniform connector is also exactly reproducible after another cut.
            if (new_width.empty()) run.source_width.emplace();
            add(order,std::move(run));at=end;continue;
        }
        const auto ci=ranges[at]->contour;const bool reversed=ranges[at]->reversed;
        // A seam, orientation change or other source contour starts a separate map.
        for (;end<ranges.size() && ranges[end] && ranges[end]->contour==ci && ranges[end]->reversed==reversed;++end) {
            const auto a=ranges[end-1U]->range,b=ranges[end]->range;
            if (reversed?static_cast<double>(a.segment)+a.first!=static_cast<double>(b.segment)+b.last:
                static_cast<double>(a.segment)+a.last!=static_cast<double>(b.segment)+b.first) break;
        }
        std::vector<curve_width::Range> retained;retained.reserve(end-at);
        for (auto i=at;i<end;++i) retained.push_back(ranges[i]->range);
        const auto first_node=nodes.begin()+static_cast<std::ptrdiff_t>(at*3U);
        const auto last_node=nodes.begin()+static_cast<std::ptrdiff_t>(end*3U+1U);
        std::vector<VectorPoint> controls(first_node,last_node);
        if (reversed) {std::reverse(controls.begin(),controls.end());std::reverse(retained.begin(),retained.end());}
        const auto fragment=make_vector_geometry({{true,false,std::move(controls)}});
        const auto mapped=curve_width::retain_stroke_phase(*open_cycles.at(ci),0,fragment,retained,0,0,
            source.width_profile,{},new_width,{});
        auto current=*mapped->stroke_lineage();current.local_total=target_arc.back();
        if (reversed) reverse_closed_local_map(current,*fragment,target_map,at,end);
        else {
            const double lo=curve_width::evaluate(target_map,static_cast<double>(at)),hi=curve_width::evaluate(target_map,static_cast<double>(end));
            for (auto& k:current.map) k.local=std::lerp(lo,hi,k.local);
        }
        if (!inherited) {
            const auto& reference=phase_reference?*phase_reference:*source.geometry;
            const auto original_index=phase_reference?phase_indices[ci]:ci;
            for (std::size_t i=0;i<original_index;++i)
                current.prior.push_back({reference.arc_lengths()[i].back(),reference.contours()[i].closed});
            add(ci,std::move(current));
        } else {
            if (inherited->runs.empty()) throw std::invalid_argument("Closed Knife requires closed source phase");
            // Intersect in the old local arc domain; disjoint old runs partition it.
            for (std::size_t i=0;i<inherited->runs.size();++i) {
                const auto& old=inherited->runs[i];if (old.contour!=ci) continue;
                const double first=std::max(current.first(),old.local_first());
                const double last=std::min(current.last(),old.local_last());
                if (last>first) add(i,compose_closed_run(current,old,first,last,source.width_profile,new_width));
            }
        }
        at=end;
    }
}
// Validate the full contour partition and publish its deterministic paint order.
[[nodiscard]] inline VectorGeometryPtr attach_closed_runs(VectorGeometryPtr geometry,std::vector<OrderedKnifeRun> ordered) {
    // Preserve original source contour/paint order, then new connector order.
    std::stable_sort(ordered.begin(),ordered.end(),[](const OrderedKnifeRun& a,const OrderedKnifeRun& b){
        return a.order!=b.order?a.order<b.order:a.run.first()<b.run.first();
    });
    StrokeLineage lineage;lineage.runs.reserve(ordered.size());
    for (auto& entry:ordered) lineage.runs.push_back(std::move(entry.run));
    return with_stroke_lineage(*geometry,std::move(lineage));
}
// Reconstruct each connected half-plane component while retaining source stroke
// phase for simple oriented boundaries. Profiled results stay separate; ordinary
// styled results retain the existing two compound-half object contract.
[[nodiscard]] inline std::vector<Graphic> knife_profiled_closed(Graphic source,VectorPoint a,VectorPoint b,bool compound=false,
        bool require_two=true,const VectorGeometry* phase_reference=nullptr,std::span<const std::size_t> phase_indices={},bool replay=true,bool winding_clip=false) {
    validate_graphic(source);require_object_editable(source);
    if (!source.geometry || !source.geometry->all_closed() || source.typography || source.children ||
        (!compound && (source.geometry->contours().size()!=1U || source.width_profile.empty())) ||
        (compound && !source.width_profile.empty()))
        throw std::invalid_argument("Styled closed knife requires compatible simple contours");
    if (phase_reference) {
        if (phase_indices.size()!=source.geometry->contours().size()) throw std::invalid_argument("Invalid closed Knife phase indices");
        for (const auto i:phase_indices) if (i>=phase_reference->contours().size() || !phase_reference->contours()[i].closed)
            throw std::invalid_argument("Invalid closed Knife phase reference");
    }
    curve_boolean::Budget budget;std::size_t vertices=0;
    // Exclude self-intersections and ambiguous winding before retaining stroke ownership.
    if (!winding_clip) static_cast<void>(curve_boolean::prepare(*source.geometry,vertices,budget,vector_node_limit/3U));
    if (winding_clip && !replay) throw std::invalid_argument("Winding Knife requires retained phase");
    const auto line=make_knife_line(a,b);
    const bool phase=replay && (winding_clip || source.bitmap_brush || source.stroke_pattern!=StrokePattern::Solid || source.geometry->stroke_lineage());
    if (!replay && source.geometry->stroke_lineage()) throw std::invalid_argument("Cannot discard a retained closed Knife phase");
    const auto& originals=source.geometry->contours();
    std::vector<VectorGeometryPtr> open_cycles;open_cycles.reserve(originals.size());
    std::vector<curve_width::Knot> source_map;
    std::array<std::vector<KnifeChain>,2> halves;
    std::array<std::vector<KnifeChain>,2> whole;
    std::size_t total_nodes=0;
    for (std::size_t ci=0;ci<originals.size();++ci) {
        const auto& original=originals[ci];
        // A nonzero near-line anchor must not be reinterpreted as an exact cut contact.
        for (std::size_t i=0;i<original.nodes.size();i+=original.cubic?3U:1U) {
            const double d=line.distance(original.nodes[i]);
            if (std::abs(d)<=knife_epsilon && (d!=0 || winding_clip) &&
                !exactly_on_knife(a,b,{original.nodes[i],original.nodes[i],original.nodes[i],original.nodes[i]},budget))
                throw std::invalid_argument("Styled knife anchor below resolution");
        }
        auto open=open_cubic_cycle(original,source.geometry->nonzero());
        verify_closed_arc_map(*source.geometry,*open,ci);
        if (!source.width_profile.empty()) source_map=curve_width::arc_map(*open,0);
        open_cycles.push_back(std::move(open));
        auto runs=knife_chains(original,line,true,winding_clip?&budget:nullptr);
        for (auto& run:runs) {
            run.source_contour=ci;const auto side=run.side>0?0U:1U;
            if (runs.size()==1U) whole[side].push_back(std::move(run));else halves[side].push_back(std::move(run));
        }
    }
    bool coincidence=false;std::array<bool,2> off_line{};
    for (std::size_t side=0;side<2U;++side) for (const auto* group:{&halves[side],&whole[side]}) for (const auto& c:*group) {
        coincidence|=!c.coincident.empty();off_line[side]|=c.off_line;
    }
    if (coincidence) {
        if (source.stroke_placement!=StrokePlacement::Center)
            throw std::invalid_argument("Coincident Knife requires centered stroke ownership");
        if (require_two && !(off_line[0] && off_line[1])) throw std::invalid_argument("Knife does not divide off-line geometry");
        // A wholly on-line contour cannot manufacture an extra cut half.
        if (!off_line[0] && off_line[1]) {
            for (auto& c:whole[0]) {c.side=-1;whole[1].push_back(std::move(c));}
            whole[0].clear();
        }
    }
    const auto shared=coincidence?coincident_winding_knife_plans(halves,whole,line,source.geometry->nonzero(),budget):std::array<WindingKnifePlan,2>{};
    std::vector<Graphic> output;std::size_t phase_cost=0;
    for (std::size_t side=0;side<2U;++side) {
        const auto& chains=halves[side];
        if (chains.empty() && whole[side].empty()) {
            if (require_two) throw std::invalid_argument("Knife does not divide the styled contours");
            continue;
        }
        const auto partner=winding_clip?std::vector<std::size_t>{}:knife_partners(chains,line,source.geometry->nonzero());
        const auto local=winding_clip && !coincidence?winding_knife_plan(chains,line,source.geometry->nonzero(),budget):WindingKnifePlan{};
        const auto& winding=coincidence?shared[side]:local;
        std::vector<bool> used(chains.size());
        std::vector<VectorContour> contours;std::vector<OrderedKnifeRun> ordered;
        // Release one completed oriented component, preserving width and optional replay.
        const auto finish=[&](VectorContour c,std::vector<std::optional<ClosedSourceRange>> ranges,bool curved,std::span<const KnifeSeamPiece> seams={}) {
            if (c.nodes.size()>vector_node_limit-total_nodes) throw std::length_error("Styled knife output budget exceeded");
            total_nodes+=c.nodes.size();
            const auto target_open=make_vector_geometry({c},source.geometry->nonzero());
            c.closed=true;auto geometry=make_vector_geometry({std::move(c)},source.geometry->nonzero());
            if (!curved) geometry=straight_anchors(std::move(geometry));
            verify_closed_arc_map(*geometry,*target_open);
            if (!winding_clip && !knife_has_interior(*geometry)) throw std::invalid_argument("Styled knife component has no resolved interior");
            if (winding_clip && !compound && source.filled && !knife_has_interior(*geometry)) throw std::invalid_argument("Winding Knife half has no resolved interior");
            std::vector<WidthStop> width;
            if (!source.width_profile.empty()) {
                const auto target_map=curve_width::arc_map(*target_open,0);
                std::vector<curve_width::Knot> desired;
                for (std::size_t i=0;i<ranges.size();++i) {
                    if (ranges[i]) {
                        append_retained_width(desired,source.width_profile,source_map,target_map,ranges[i]->range,i,ranges[i]->reversed);
                    }
                    else {
                        // Interpolate across a complete connector, including its
                        // elementary seam pieces, before fitting the local field.
                        auto end=i+1U;while (end<ranges.size() && !ranges[end]) ++end;
                        const auto& next=ranges[end%ranges.size()];
                        if (!next || desired.empty()) throw std::logic_error("Invalid profiled knife connector provenance");
                        const double start=static_cast<double>(next->range.segment)+(next->reversed?next->range.last:next->range.first);
                        append_width_knot(desired,curve_width::evaluate(target_map,static_cast<double>(end)),
                            width_factor(source.width_profile,curve_width::evaluate(source_map,start)));
                        i=end-1U;
                    }
                }
                if (desired.empty() || desired.front().y!=desired.back().y) throw std::logic_error("Profiled knife seam mismatch");
                width=curve_width::fit(desired);
            }
            if (compound) {
                if (contours.size()>=vector_contour_limit) throw std::length_error("Styled knife contour budget exceeded");
                if (phase) closed_component_runs(source,open_cycles,*target_open,ranges,width,contours.size(),ordered,phase_cost,phase_reference,phase_indices,seams);
                contours.push_back(geometry->contours().front());
            } else {
                if (output.size()>=max_graphics_per_layer) throw std::length_error("Styled knife object budget exceeded");
                if (phase) {
                    std::vector<OrderedKnifeRun> runs;
                    closed_component_runs(source,open_cycles,*target_open,ranges,width,0,runs,phase_cost,phase_reference,phase_indices,seams);
                    geometry=attach_closed_runs(std::move(geometry),std::move(runs));
                }
                // The old profile is still structurally valid on a single closed contour.
                auto g=materialized_graphic(source,std::move(geometry));g.width_profile=std::move(width);
                validate_graphic(g);output.push_back(std::move(g));
            }
        };
        for (const auto& chain:whole[side]) {
            std::vector<std::optional<ClosedSourceRange>> ranges;
            for (const auto& range:chain.ranges) ranges.emplace_back(ClosedSourceRange{chain.source_contour,range});
            finish({true,false,chain.nodes},std::move(ranges),originals[chain.source_contour].cubic);
        }
        for (std::size_t first=0;first<chains.size();++first) {
            if (used[first]) continue;
            VectorContour c{true,false,{chains[first].nodes.front()}};
            std::vector<std::optional<ClosedSourceRange>> ranges;std::vector<KnifeSeamPiece> seams;bool curved=false;
            auto at=2U*first;
            do {
                const auto index=at/2U;const bool reversed=at%2U!=0U;
                if (used[index] || (reversed && source.geometry->nonzero())) throw std::logic_error("Styled knife chain traversal failed");
                used[index]=true;const auto& chain=chains[index];curved|=originals[chain.source_contour].cubic;
                if (chain.ranges.size()!=(chain.nodes.size()-1U)/3U || !curve_boolean::equal(c.nodes.back(),reversed?chain.nodes.back():chain.nodes.front()))
                    throw std::logic_error("Invalid styled knife provenance");
                if (reversed) {
                    if (chain.nodes.size()-1U>vector_node_limit-c.nodes.size()) throw std::length_error("Knife contour exceeds control budget");
                    c.nodes.insert(c.nodes.end(),chain.nodes.rbegin()+1,chain.nodes.rend());
                    for (auto r=chain.ranges.rbegin();r!=chain.ranges.rend();++r) ranges.emplace_back(ClosedSourceRange{chain.source_contour,*r,true});
                } else {
                    append_knife_nodes(c.nodes,std::span<const VectorPoint>(chain.nodes).subspan(1));
                    for (const auto& range:chain.ranges) ranges.emplace_back(ClosedSourceRange{chain.source_contour,range});
                }
                if (winding_clip) {
                    seams.resize(ranges.size());
                    at=2U*winding.next[index];
                    const auto from=winding.from[index],to=winding.to[index];
                    for (auto k=from;k!=to;) {
                        const auto j=from<to?k+1U:k-1U,element=std::min(k,j);
                        const auto connector=line_cubic(c.nodes.back(),winding.events[j]);
                        append_knife_nodes(c.nodes,std::span<const VectorPoint>(connector).subspan(1));ranges.emplace_back(std::nullopt);
                        auto seam=winding.seams[element];seam.hidden=winding.owner[element]!=index;seams.push_back(seam);k=j;
                    }
                } else {
                    at=partner[at^1U];
                    const auto& next=chains[at/2U].nodes;
                    const auto connector=line_cubic(c.nodes.back(),at%2U?next.back():next.front());
                    append_knife_nodes(c.nodes,std::span<const VectorPoint>(connector).subspan(1));ranges.emplace_back(std::nullopt);
                }
            } while (at!=2U*first);
            finish(std::move(c),std::move(ranges),curved,seams);
        }
        if (compound) {
            auto geometry=make_vector_geometry(std::move(contours),source.geometry->nonzero());
            if ((!winding_clip || source.filled) && !knife_has_interior(*geometry)) throw std::invalid_argument("Styled knife half has no resolved interior");
            if (phase) geometry=attach_closed_runs(std::move(geometry),std::move(ordered));
            output.push_back(materialized_graphic(source,std::move(geometry)));
        }
    }
    validate_graphics(output);return output;
}
// Declare strict convexity certification shared with Boolean intersection.
[[nodiscard]] inline std::optional<std::vector<KnifeLine>> convex_clip_lines(const VectorGeometry& geometry,std::size_t limit=64U);

// Split a certified convex polygon with one directed line. A shared crossing is
// constructed once for both halves; no lattice quantization or cubic conversion.
// A disengaged result denotes an unresolved numerical case, not an empty set.
[[nodiscard]] inline std::optional<std::pair<VectorGeometryPtr,VectorGeometryPtr>>
clip_convex_polygon(VectorGeometryPtr geometry,const KnifeLine& line) {
    const auto& nodes=geometry->contours().front().nodes;
    std::vector<double> distances;distances.reserve(nodes.size());
    bool positive=false,negative=false;
    for (const auto p:nodes) {
        const double d=line.distance(p);
        // Do not silently classify a near-line nonzero distance as a vertex hit.
        if (d!=0.0 && std::abs(d)<=knife_epsilon) return std::nullopt;
        positive|=d>0.0;negative|=d<0.0;distances.push_back(d);
    }
    if (!negative) return std::pair{std::move(geometry),VectorGeometryPtr{}};
    if (!positive) return std::pair{VectorGeometryPtr{},std::move(geometry)};
    std::array<VectorContour,2> parts{{{false,true,{}},{false,true,{}}}};
    for (auto& part:parts) part.nodes.reserve(nodes.size()+1U);
    for (std::size_t i=0;i<nodes.size();++i) {
        const auto j=(i+1U)%nodes.size();
        const double da=distances[i],db=distances[j];
        if (da>=0.0) parts[0].nodes.push_back(nodes[i]);
        if (da<=0.0) parts[1].nodes.push_back(nodes[i]);
        if ((da>0.0 && db<0.0) || (da<0.0 && db>0.0)) {
            const double t=da/(da-db);
            const VectorPoint p{std::lerp(nodes[i].x,nodes[j].x,t),std::lerp(nodes[i].y,nodes[j].y,t)};
            if (!(t>0.0 && t<1.0) || !valid_vector_point(p) ||
                std::abs(line.distance(p))>knife_epsilon ||
                curve_boolean::equal(p,nodes[i]) || curve_boolean::equal(p,nodes[j])) return std::nullopt;
            parts[0].nodes.push_back(p);parts[1].nodes.push_back(p);
        }
    }
    // Reject numerically collapsed cuts instead of publishing degenerate geometry.
    std::array<VectorGeometryPtr,2> result;
    for (std::size_t i=0;i<parts.size();++i) {
        if (parts[i].nodes.size()<3U) return std::nullopt;
        result[i]=make_vector_geometry({std::move(parts[i])},geometry->nonzero());
        if (!knife_has_interior(*result[i])) return std::nullopt;
    }
    return std::pair{std::move(result[0]),std::move(result[1])};
}
} // namespace construction

// Declare the later curve-preserving Boolean materializer for the Knife route.
[[nodiscard]] inline VectorGeometryPtr materialize_curved(const Graphic& g);

// A solid stroke also needs original ownership when the fill boundary is complex.
[[nodiscard]] inline bool complex_stroked_knife(const Graphic& source,const VectorGeometry& geometry) {
    if ((source.stroke>>24U)==0U) return false;
    try {
        curve_boolean::Budget budget;std::size_t vertices=0;
        static_cast<void>(curve_boolean::prepare(geometry,vertices,budget,vector_node_limit/3U));
        return false;
    } catch (const std::invalid_argument&) {return true;}
    catch (const std::length_error&) {return true;}
}

// Preserve closed cubics and straight polygon boundaries; retain the sampled fallback.
[[nodiscard]] inline std::pair<Graphic,Graphic> knife_closed(Graphic source,VectorPoint a,VectorPoint b) {
    validate_graphic(source);require_object_editable(source);
    if (source.typography || !source.width_profile.empty() || !fillable_graphic(source))
        throw std::invalid_argument("Knife requires a closed non-text path");
    if (source.kind!=GraphicKind::Boolean) source=as_vector_path(std::move(source));
    const bool phase=source.geometry && (source.bitmap_brush || source.stroke_pattern!=StrokePattern::Solid || source.geometry->stroke_lineage());
    if (source.geometry && source.stroke_placement==StrokePlacement::Center &&
            construction::closed_knife_coincidence_candidate(*source.geometry,construction::make_knife_line(a,b))) {
        auto parts=construction::knife_profiled_closed(source,a,b,true,true,nullptr,{},true,true);
        return {std::move(parts[0]),std::move(parts[1])};
    }
    if (source.geometry && (phase || complex_stroked_knife(source,*source.geometry))) {
        if (phase) try {
            auto parts=construction::knife_profiled_closed(source,a,b,true);
            return {std::move(parts[0]),std::move(parts[1])};
        } catch (const std::invalid_argument&) {
            // Complex winding boundaries may still have isolated Knife events.
        } catch (const std::length_error&) {
            // The winding-only route has an independent bounded work budget.
        }
        try {
            auto parts=construction::knife_profiled_closed(source,a,b,true,true,nullptr,{},true,true);
            return {std::move(parts[0]),std::move(parts[1])};
        } catch (const std::invalid_argument&) {if (source.geometry->stroke_lineage()) throw;}
        catch (const std::length_error&) {if (source.geometry->stroke_lineage()) throw;}
    }
    // Ordinary cubics keep their established analytic-subdivision route.
    if (!source.geometry || std::none_of(source.geometry->contours().begin(),source.geometry->contours().end(),
            // A straight canonical contour needs no numerical root isolation.
            [](const VectorContour& c){return c.cubic;})) {
        std::optional<std::pair<VectorGeometryPtr,VectorGeometryPtr>> exact;
        try {
            curve_boolean::Budget budget;
            const auto geometry=source.geometry?std::optional<VectorGeometryPtr>{source.geometry}:lattice_boolean::materialize_expression(source,budget);
            if (geometry) {
                if (!*geometry) throw std::invalid_argument("Knife line does not divide the actual filled set");
                exact=lattice_boolean::knife_adaptive(**geometry,a,b,budget);
            }
        } catch (const std::length_error&) {
            // Preserve the existing bounded sampled route for larger arrangements.
        }
        if (exact) {
            if (!exact->first || !exact->second) throw std::invalid_argument("Knife line does not divide the actual filled set");
            auto first=materialized_graphic(source,std::move(exact->first));
            return {std::move(first),materialized_graphic(std::move(source),std::move(exact->second))};
        }
        // A certified convex polygon does not require an exact lattice crossing.
        if (source.geometry && construction::convex_clip_lines(*source.geometry,radial_point_limit)) {
            const auto halves=construction::clip_convex_polygon(source.geometry,construction::make_knife_line(a,b));
            if (halves) {
                if (!halves->first || !halves->second) throw std::invalid_argument("Knife line does not divide the actual filled set");
                auto first=materialized_graphic(source,halves->first);
                return {std::move(first),materialized_graphic(std::move(source),halves->second)};
            }
        }
        const auto line=construction::make_knife_line(a,b);
        // Reconstruct a regular nonlattice polygon arrangement, or materialize a
        // Boolean expression analytically, before using the legacy sampled route.
        std::optional<std::pair<VectorGeometryPtr,VectorGeometryPtr>> resolved;
        try {
            if (source.geometry) resolved=construction::clip_straight_arrangement(*source.geometry,line);
            else {
                const auto boundary=materialize_curved(source);
                if (boundary) {
                    // Straight boundaries need no cubic-form output.
                    const bool curved=std::any_of(boundary->contours().begin(),boundary->contours().end(),
                        // Select the representation of the reconstructed boundary.
                        [](const VectorContour& c){return c.cubic;});
                    resolved=curved?construction::clip_resolved_curves(*boundary,line,false):construction::clip_straight_arrangement(*boundary,line);
                } else resolved=std::pair<VectorGeometryPtr,VectorGeometryPtr>{};
            }
        } catch (const std::invalid_argument&) {
            // Preserve the established sampled fallback for unsupported arrangements.
        } catch (const std::length_error&) {
            // Keep the existing independent sampled work budget.
        }
        if (resolved) {
            if (!resolved->first || !resolved->second) throw std::invalid_argument("Knife line does not divide the actual filled set");
            auto first=materialized_graphic(source,std::move(resolved->first));
            return {std::move(first),materialized_graphic(std::move(source),std::move(resolved->second))};
        }
        // Patterned strokes cannot use a sampled boundary with artificial seams.
        if (source.bitmap_brush || source.stroke_pattern!=StrokePattern::Solid)
            throw std::invalid_argument("Patterned knife requires a resolved boundary");
        return knife_closed_sampled(std::move(source),a,b);
    }
    const auto [positive,negative]=construction::clip_resolved_curves(*source.geometry,construction::make_knife_line(a,b));
    // Copy the style for the first half before consuming the original.
    auto first=materialized_graphic(source,positive);
    return {std::move(first),materialized_graphic(std::move(source),negative)};
}

// Split open canonical contours at each crossing of a straight knife line.
// Preserve cubic controls by bounded numerical root isolation and exact-form subdivision.
// Styled open fragments retain the original sampled stroke and absolute phase.
[[nodiscard]] inline std::vector<Graphic> knife_open(Graphic source,VectorPoint a,VectorPoint b,bool require_crossing=true,
        const VectorGeometry* phase_reference=nullptr,std::span<const std::size_t> phase_indices={}) {
    validate_graphic(source);require_object_editable(source);
    if (source.typography || source.children || !valid_vector_point(a) || !valid_vector_point(b) || segment_distance2(a,b,b)<1e-12) throw std::invalid_argument("Invalid open-path knife input");
    if (!source.geometry) source=as_vector_path(std::move(source));
    for (const auto& c:source.geometry->contours()) {
        if (c.closed) throw std::invalid_argument("Separate open and closed contours before a line cut");
    }
    const double length=std::hypot(b.x-a.x,b.y-a.y),dx=(b.x-a.x)/length,dy=(b.y-a.y)/length;
    // Signed perpendicular distance in pixels.
    const auto distance=[&](VectorPoint p){return dx*(p.y-a.y)-dy*(p.x-a.x);};
    if (phase_reference && phase_indices.size()!=source.geometry->contours().size()) throw std::invalid_argument("Invalid Knife contour lineage indices");
    const bool phase=source.bitmap_brush || source.stroke_pattern!=StrokePattern::Solid || source.geometry->stroke_lineage();
    std::vector<Graphic> result;bool divided=false;
    curve_boolean::Budget coincidence_budget;
    for (std::size_t ci=0;ci<source.geometry->contours().size();++ci) {
        const auto& contour=source.geometry->contours()[ci];
        const auto& lengths=source.geometry->arc_lengths()[ci];double profile_start=0,phase_start=0;
        const bool device=source.bitmap_brush && source.bitmap_brush->device;
        const bool profiled=device || !source.width_profile.empty();
        if (profiled && !(lengths.back()>0)) throw std::invalid_argument("Knife width interval has zero length");
        const auto& line=contour.nodes;std::vector<VectorPoint> nodes{line.front()};int previous_side=0;
        const bool profiled_cubic=contour.cubic && profiled;
        const bool tracked_cubic=contour.cubic && (profiled || phase);
        const auto source_map=contour.cubic && !source.width_profile.empty()?curve_width::arc_map(*source.geometry,ci):std::vector<curve_width::Knot>{};
        const auto device_map=contour.cubic && device?curve_width::arc_map(*source.geometry,ci,{},1.0):std::vector<curve_width::Knot>{};
        std::vector<curve_width::Range> ranges;
        // Release one complete nondegenerate fragment and remap its original width interval.
        const auto finish=[&](double profile_end=0.0,double phase_end=0.0){
            if (nodes.size()<(contour.cubic?4U:2U)) throw std::invalid_argument("Knife produced a degenerate fragment");
            if (result.size()>=max_graphics_per_layer) throw std::length_error("Knife fragment limit exceeded");
            auto g=source;g.geometry=make_vector_geometry({{contour.cubic,false,std::move(nodes)}},source.geometry->nonzero());
            if (profiled_cubic) {
                if (!source.width_profile.empty()) g.width_profile=curve_width::remap(source.width_profile,source_map,*g.geometry,ranges);
                if (device) g.bitmap_brush->device=curve_width::remap_device(source.bitmap_brush->device,device_map,*g.geometry,ranges);
            } else {
                if (!source.width_profile.empty()) g.width_profile=slice_width_profile(source.width_profile,profile_start,profile_end);
                if (device) g.bitmap_brush->device=slice_bitmap_device(source.bitmap_brush->device,profile_start/65535.0,profile_end/65535.0);
            }
            if (phase) {
                const auto& original=phase_reference?*phase_reference:*source.geometry;
                const auto original_index=phase_reference?phase_indices[ci]:ci;
                g.geometry=curve_width::retain_stroke_phase(original,original_index,g.geometry,ranges,phase_start,phase_end,
                    source.width_profile,device?source.bitmap_brush->device:std::shared_ptr<const BitmapDeviceProfile>{},
                    g.width_profile,device?g.bitmap_brush->device:std::shared_ptr<const BitmapDeviceProfile>{});
            }
            ranges.clear();profile_start=profile_end;phase_start=phase_end;
            g.bounds=g.geometry->bounds();g.filled=false;validate_graphic(g);result.push_back(std::move(g));nodes.clear();
        };
        if (contour.cubic) {
            for (std::size_t i=1;i<line.size();i+=3U) {
                std::array<VectorPoint,4> p{line[i-1U],line[i],line[i+1U],line[i+2U]};
                // Skip collapsed segments, just as for duplicate polyline vertices.
                if (std::all_of(p.begin()+1,p.end(),[&](VectorPoint q){return q.x==p[0].x && q.y==p[0].y;})) continue;
                const std::array<double,4> d{distance(p[0]),distance(p[1]),distance(p[2]),distance(p[3])};
                // Keep a coincident run with its preceding fragment. A leading
                // run joins the first off-line fragment; no cut is made until
                // two nonzero sides differ. Preserve the full source range.
                if (std::all_of(d.begin(),d.end(),[](double v){return construction::knife_sign(v)==0;}) &&
                        construction::exactly_on_knife(a,b,p,coincidence_budget)) {
                    nodes.insert(nodes.end(),p.begin()+1,p.end());
                    if (tracked_cubic) ranges.push_back({(i-1U)/3U,0,1});
                    continue;
                }
                const auto roots=construction::cubic_crossings(d);
                if (previous_side && roots.first!=previous_side) {finish();nodes.push_back(p[0]);divided=true;}
                double previous=0;
                for (const double t:roots.cuts) {
                    const auto [left,right]=construction::subdivide_cubic(p,(t-previous)/(1-previous));
                    nodes.insert(nodes.end(),left.begin()+1,left.end());
                    if (tracked_cubic) ranges.push_back({(i-1U)/3U,previous,t});
                    finish();nodes.push_back(right[0]);p=right;previous=t;divided=true;
                }
                nodes.insert(nodes.end(),p.begin()+1,p.end());
                if (tracked_cubic) ranges.push_back({(i-1U)/3U,previous,1});
                previous_side=roots.last;
            }
        } else for (std::size_t i=1;i<line.size();++i) {
            const auto p=line[i-1U],q=line[i];if (p.x==q.x && p.y==q.y) continue;
            const double dp=distance(p),dq=distance(q);const int sp=construction::knife_sign(dp),sq=construction::knife_sign(dq);
            if (!sp && !sq) {
                if (!construction::exactly_on_knife(a,b,{p,p,q,q},coincidence_budget))
                    throw std::invalid_argument("Knife segment is below distance resolution");
                append_distinct(nodes,q);continue;
            }
            const int start_side=sp?sp:sq;
            if (previous_side && start_side!=previous_side) {finish(!profiled?0.0:lengths[i-1U]/lengths.back()*65535.0,lengths[i-1U]);append_distinct(nodes,p);divided=true;}
            if (sp*sq<0) {
                const double t=dp/(dp-dq);const VectorPoint cut{std::lerp(p.x,q.x,t),std::lerp(p.y,q.y,t)};
                const double cut_arc=std::lerp(lengths[i-1U],lengths[i],t);
                append_distinct(nodes,cut);finish(!profiled?0.0:cut_arc/lengths.back()*65535.0,cut_arc);append_distinct(nodes,cut);divided=true;
            }
            append_distinct(nodes,q);previous_side=sq?sq:sp;
        }
        finish(65535.0,lengths.back());
    }
    if (require_crossing && !divided) throw std::invalid_argument("Knife does not cross the selected paths");
    validate_graphics(result);return result;
}

// Cut a mixed unfilled contour set without converting its canonical cubic controls.
// Closed contours stay compound per halfplane; open contours split at every crossing.
[[nodiscard]] inline std::vector<Graphic> knife_path(Graphic source,VectorPoint a,VectorPoint b) {
    validate_graphic(source);require_object_editable(source);
    if (fillable_graphic(source)) {
        if (!source.width_profile.empty()) {
            try {return construction::knife_profiled_closed(source,a,b);}
            catch (const std::invalid_argument&) {
                // Preserve independent winding and stroke ownership on complex inputs.
            } catch (const std::length_error&) {
                // Try the bounded winding route independently of arrangement certification.
            }
            try {return construction::knife_profiled_closed(source,a,b,false,true,nullptr,{},true,true);}
            catch (const std::invalid_argument&) {
                if (source.geometry->stroke_lineage() || (!source.bitmap_brush && source.stroke_pattern==StrokePattern::Solid)) throw;
            } catch (const std::length_error&) {
                if (source.geometry->stroke_lineage() || (!source.bitmap_brush && source.stroke_pattern==StrokePattern::Solid)) throw;
            }
            return construction::knife_profiled_closed(std::move(source),a,b,false,true,nullptr,{},false);
        }
        auto parts=knife_closed(std::move(source),a,b);
        std::vector<Graphic> result;result.reserve(2);
        result.push_back(std::move(parts.first));result.push_back(std::move(parts.second));validate_graphics(result);return result;
    }
    if (source.typography || source.children)
        throw std::invalid_argument("Knife requires an ordinary geometric path");
    if (!source.geometry) source=as_vector_path(std::move(source));
    const auto& contours=source.geometry->contours();
    if (std::none_of(contours.begin(),contours.end(),[](const VectorContour& c){return c.closed;}))
        return knife_open(std::move(source),a,b);
    if (!source.width_profile.empty()) throw std::invalid_argument("Profile knife requires a single open contour");
    const auto line=construction::make_knife_line(a,b);
    std::vector<VectorContour> closed,open;std::vector<std::size_t> open_indices,closed_indices;
    for (std::size_t i=0;i<contours.size();++i) {
        const auto& c=contours[i];(c.closed?closed:open).push_back(c);(c.closed?closed_indices:open_indices).push_back(i);
    }
    const auto closed_geometry=subset_stroke_lineage(make_vector_geometry(std::move(closed),source.geometry->nonzero()),*source.geometry,closed_indices);
    const auto open_count=open.size();
    const auto open_geometry=subset_stroke_lineage(make_vector_geometry(std::move(open),source.geometry->nonzero()),*source.geometry,open_indices);
    auto result=knife_open(materialized_graphic(source,open_geometry),a,b,false,source.geometry.get(),open_indices);
    const bool phase=source.bitmap_brush || source.stroke_pattern!=StrokePattern::Solid || source.geometry->stroke_lineage();
    const bool coincidence=construction::closed_knife_coincidence_candidate(*closed_geometry,line);
    if (coincidence) {
        auto parts=construction::knife_profiled_closed(materialized_graphic(source,closed_geometry),a,b,true,false,
            source.geometry.get(),closed_indices,true,true);
        if (parts.size()!=2U && result.size()==open_count) throw std::invalid_argument("Knife does not divide the mixed contours");
        result.insert(result.end(),std::make_move_iterator(parts.begin()),std::make_move_iterator(parts.end()));
        validate_graphics(result);return result;
    }
    if (phase || complex_stroked_knife(source,*closed_geometry)) {
        std::optional<std::vector<Graphic>> closed_parts;
        if (phase) try {
            closed_parts=construction::knife_profiled_closed(materialized_graphic(source,closed_geometry),a,b,true,false,
                source.geometry.get(),closed_indices);
        } catch (const std::invalid_argument&) {
            // Legacy fallback for closed boundaries without certified provenance.
        } catch (const std::length_error&) {
            // The original clipping route has an independent work budget.
        }
        if (!closed_parts) {
            try {closed_parts=construction::knife_profiled_closed(materialized_graphic(source,closed_geometry),a,b,true,false,
                source.geometry.get(),closed_indices,true,true);}
            catch (const std::invalid_argument&) { /* Keep the established geometry fallback. */ }
            catch (const std::length_error&) { /* Keep the established geometry fallback. */ }
        }
        if (closed_parts) {
            if (closed_parts->size()!=2U && result.size()==open_count)
                throw std::invalid_argument("Knife does not divide the mixed contours");
            result.insert(result.end(),std::make_move_iterator(closed_parts->begin()),std::make_move_iterator(closed_parts->end()));
            validate_graphics(result);return result;
        }
    }
    if (source.geometry->stroke_lineage()) throw std::invalid_argument("Mixed Knife cannot discard retained stroke phase");
    auto [positive,negative]=construction::clip_closed_curves(*closed_geometry,line,false);
    if (!(positive && negative) && result.size()==open_count)
        throw std::invalid_argument("Knife does not divide the mixed contours");
    if (positive) result.push_back(materialized_graphic(source,std::move(positive)));
    if (negative) result.push_back(materialized_graphic(std::move(source),std::move(negative)));
    validate_graphics(result);return result;
}

namespace construction {
// Return the oriented edges of a strictly convex, single polygonal contour.
// Testing every vertex against every edge also excludes star polygons and self crossings.
[[nodiscard]] inline std::optional<std::vector<KnifeLine>> convex_clip_lines(const VectorGeometry& geometry,std::size_t limit) {
    if (geometry.contours().size()!=1U) return std::nullopt;
    const auto& c=geometry.contours().front();const auto n=c.nodes.size();
    if (c.cubic || !c.closed || n<3U || n>limit) return std::nullopt;
    std::vector<KnifeLine> edges;edges.reserve(n);int orientation=0;
    for (std::size_t i=0;i<n;++i) {
        const auto j=(i+1U)%n;
        if (std::hypot(c.nodes[j].x-c.nodes[i].x,c.nodes[j].y-c.nodes[i].y)<1e-6) return std::nullopt;
        const auto edge=make_knife_line(c.nodes[i],c.nodes[j]);
        for (std::size_t k=0;k<n;++k) if (k!=i && k!=j) {
            const int sign=knife_sign(edge.distance(c.nodes[k]));
            if (!sign || (orientation && sign!=orientation)) return std::nullopt;
            orientation=sign;
        }
        edges.push_back(orientation>0?edge:make_knife_line(c.nodes[j],c.nodes[i]));
    }
    return edges;
}
// Clip a closed canonical path to a strict convex polygon, retaining cubic subsegments.
[[nodiscard]] inline VectorGeometryPtr intersect_convex(VectorGeometryPtr source,std::span<const KnifeLine> edges) {
    for (const auto& edge:edges) {
        bool strictly_out=false,strictly_in=false;
        for (const auto& c:source->contours()) for (const auto q:c.nodes) {
            const double d=edge.distance(q);strictly_out|=d<0;strictly_in|=d>0;
        }
        // The Bezier convex-hull property proves these two trivial halfplane cases.
        if (!strictly_out) continue;
        if (!strictly_in) return {};
        auto [inside,outside]=clip_closed_curves(*source,edge,false);
        if (!inside) return {};
        source=std::move(inside);
    }
    return source;
}
// A strict gap between conservative integer bounds proves geometric disjointness.
[[nodiscard]] inline bool separated_bounds(Rect a,Rect b) noexcept {
    return a.x+a.w<b.x || b.x+b.w<a.x || a.y+a.h<b.y || b.y+b.h<a.y;
}
// Finite canonical control extrema in document coordinates, without integer rounding.
struct ControlExtent {double low,high;};
// Compute the control hull along one coordinate axis.
[[nodiscard]] inline ControlExtent control_extent(const VectorGeometry& geometry,bool vertical) noexcept {
    ControlExtent extent{vector_coordinate_limit,-vector_coordinate_limit};
    for (const auto& c:geometry.contours()) for (const auto& p:c.nodes) {
        const double v=vertical?p.y:p.x;extent.low=std::min(extent.low,v);extent.high=std::max(extent.high,v);
    }
    return extent;
}
// Test for a nonconstant curve or chord entirely contained in the separating plane.
[[nodiscard]] inline bool boundary_span(const VectorGeometry& geometry,bool vertical,double plane) noexcept {
    // Select the separating coordinate.
    const auto axis=[vertical](VectorPoint p){return vertical?p.y:p.x;};
    // Select the tangential coordinate.
    const auto along=[vertical](VectorPoint p){return vertical?p.x:p.y;};
    for (const auto& c:geometry.contours()) {
        const std::size_t stride=c.cubic?3U:1U;
        for (std::size_t i=stride;i<c.nodes.size();i+=stride) {
            const auto first=c.nodes[i-stride];bool on=axis(first)==plane,nonconstant=false;
            for (std::size_t j=i-stride+1U;j<=i;++j) {
                on=on && axis(c.nodes[j])==plane;nonconstant=nonconstant || along(c.nodes[j])!=along(first);
            }
            if (on && nonconstant) return true;
        }
        if (c.closed && axis(c.nodes.front())==plane && axis(c.nodes.back())==plane &&
            along(c.nodes.front())!=along(c.nodes.back())) return true;
    }
    return false;
}
// Positive Bernstein weights exclude any interior contact with an extreme plane
// unless all controls of a segment lie on it. Without boundary spans, a shared
// support plane therefore permits only isolated point contacts, not shared arcs.
[[nodiscard]] inline bool separated_or_point_contact(const VectorGeometry& a,const VectorGeometry& b) noexcept {
    if (separated_bounds(a.bounds(),b.bounds())) return true;
    for (const bool vertical:{false,true}) {
        const auto x=control_extent(a,vertical),y=control_extent(b,vertical);
        if (x.high<y.low || y.high<x.low) return true;
        if (x.high==y.low && !boundary_span(a,vertical,x.high) && !boundary_span(b,vertical,x.high)) return true;
        if (y.high==x.low && !boundary_span(a,vertical,y.high) && !boundary_span(b,vertical,y.high)) return true;
    }
    return false;
}
// Reconstruct supported curve arrangements; an engaged null pointer denotes an empty set.
[[nodiscard]] inline std::optional<VectorGeometryPtr> materialize_curved_node(const Graphic& g,curve_boolean::Budget& budget) {
    if (g.geometry) return g.geometry;
    if (g.kind!=GraphicKind::Boolean || !g.children) return std::nullopt;
    auto a=materialize_curved_node(g.children->front(),budget),b=materialize_curved_node(g.children->back(),budget);
    if (!a || !b) return std::nullopt;
    if (!*a || !*b) {
        if (g.boolean_op==PathBoolean::Intersection) return VectorGeometryPtr{};
        if (g.boolean_op==PathBoolean::Difference) return *a;
        return *a?*a:*b;
    }
    // A union A = A intersection A = A; A minus A and A xor A are empty.
    if (curve_boolean::equivalent_fill(**a,**b,budget)) {
        if (g.boolean_op==PathBoolean::Difference || g.boolean_op==PathBoolean::Xor) return VectorGeometryPtr{};
        return *a;
    }
    if (separated_or_point_contact(**a,**b)) {
        if (g.boolean_op==PathBoolean::Intersection) return VectorGeometryPtr{};
        if (g.boolean_op==PathBoolean::Difference) return *a;
        if ((*a)->nonzero()!=(*b)->nonzero()) return curve_boolean::materialize(**a,**b,g.boolean_op,budget);
        auto contours=(*a)->contours();const auto& other=(*b)->contours();
        if (other.size()>vector_contour_limit-contours.size() || (*b)->node_count()>vector_node_limit-(*a)->node_count())
            throw std::length_error("Curve-preserving Boolean geometry exceeds budget");
        contours.insert(contours.end(),other.begin(),other.end());return make_vector_geometry(std::move(contours),(*a)->nonzero());
    }
    // Exact straight-edge arrangements precede numerical curved reconstruction.
    if (auto exact=lattice_boolean::materialize_adaptive(**a,**b,g.boolean_op,budget)) return std::move(*exact);
    if (g.boolean_op==PathBoolean::Intersection) {
        if (const auto edges=convex_clip_lines(**b)) {
            if (convex_clip_lines(**a)) {
                auto polygon=*a;bool resolved=true;
                for (const auto& edge:*edges) {
                    const auto halves=clip_convex_polygon(polygon,edge);
                    if (!halves) {resolved=false;break;}
                    polygon=halves->first;
                    if (!polygon) return VectorGeometryPtr{};
                }
                if (resolved) return polygon;
            }
            return intersect_convex(*a,*edges);
        }
        if (const auto edges=convex_clip_lines(**a)) return intersect_convex(*b,*edges);
    }
    return curve_boolean::materialize(**a,**b,g.boolean_op,budget);
}
} // namespace construction
// Explicitly reject unsupported topology instead of silently flattening analytic curves.
[[nodiscard]] inline VectorGeometryPtr materialize_curved(const Graphic& g) {
    validate_graphic(g);
    if (g.kind!=GraphicKind::Boolean) throw std::invalid_argument("Select a Boolean expression");
    // A single exact partition also handles partial coincidences and vertex contacts
    // in the rectilinear subset without entering the curved intersection solver.
    if (rectilinear_expression(g)) return materialize_orthogonal(g);
    curve_boolean::Budget budget;auto result=construction::materialize_curved_node(g,budget);
    if (!result) throw std::invalid_argument("Curve-preserving Boolean topology unsupported; use the sampled command explicitly");
    return std::move(*result);
}

// Apply a compact smooth displacement to sampled contours. Split straight edges
// inside the brush so an edge can bend even when its endpoints lie outside.
[[nodiscard]] inline Graphic reshape_sampled_path(Graphic g,VectorPoint center,VectorPoint delta,double radius) {
    require_object_editable(g);
    if (g.typography || g.children || !valid_vector_point(center) || !valid_vector_point(delta) || !std::isfinite(radius) || radius<1.0 || radius>256.0) throw std::invalid_argument("Invalid sampled reshape brush");
    if (!g.geometry) g=as_vector_path(std::move(g));
    if (delta.x==0.0 && delta.y==0.0) return g;
    auto contours=g.geometry->contours();bool changed=false;
    // Smooth displacement vanishes with zero first derivative at the brush edge.
    const auto deform=[&](VectorPoint p){const double q=std::hypot(p.x-center.x,p.y-center.y)/radius;if (q<1.0) {const double w=(1-q)*(1-q)*(1+2*q);p.x+=delta.x*w;p.y+=delta.y*w;}return p;};
    const double step=std::clamp(radius/(8.0+4.0*std::sqrt(std::hypot(delta.x,delta.y))),0.0625,2.0);
    for (std::size_t k=0;k<contours.size();++k) {
        auto& c=contours[k];const auto& line=g.geometry->samples()[k];const auto n=line.size();
        bool hit=false;
        for (std::size_t i=1;i<n+static_cast<std::size_t>(c.closed);++i) if (segment_distance2(center,line[i-1U],line[i%n])<radius*radius) {hit=true;break;}
        if (!hit) continue;
        changed=true;std::vector<VectorPoint> nodes;append_distinct(nodes,deform(line.front()));
        for (std::size_t i=1;i<n+static_cast<std::size_t>(c.closed);++i) {
            const auto a=line[i-1U],b=line[i%n];const double dx=b.x-a.x,dy=b.y-a.y,len=std::hypot(dx,dy);
            if (len>0.0 && segment_distance2(center,a,b)<radius*radius) {
                const double t=((center.x-a.x)*dx+(center.y-a.y)*dy)/(len*len);
                const double cx=a.x+t*dx-center.x,cy=a.y+t*dy-center.y;
                const double span=std::sqrt(std::max(0.0,radius*radius-cx*cx-cy*cy))/len;
                const double lo=std::clamp(t-span,0.0,1.0),hi=std::clamp(t+span,0.0,1.0);
                const auto pieces=static_cast<std::size_t>(std::ceil((hi-lo)*len/step));
                if (pieces>=vector_node_limit) throw std::length_error("Reshape sampling budget exceeded");
                for (std::size_t j=0;j<=pieces;++j) {const double u=pieces?std::lerp(lo,hi,static_cast<double>(j)/static_cast<double>(pieces)):lo;append_distinct(nodes,deform({std::lerp(a.x,b.x,u),std::lerp(a.y,b.y,u)}));}
            }
            append_distinct(nodes,deform(b));
        }
        if (c.closed && nodes.size()>1U && nodes.front().x==nodes.back().x && nodes.front().y==nodes.back().y) nodes.pop_back();
        c.cubic=false;c.nodes=std::move(nodes);
    }
    if (!changed) return g;
    require_stroke_rebuild_allowed(*g.geometry);retain_fill_axis(g);g.geometry=make_vector_geometry(std::move(contours),g.geometry->nonzero());g.bounds=g.geometry->bounds();validate_graphic(g);return g;
}
} // namespace cs
