#pragma once

#include "curve_boolean.hpp"
#include <compare>
#include <iterator>
#include <map>
#include <set>

namespace cs::lattice_boolean {
// Exact binary lattice. All coordinates, determinants and doubled midpoints fit int64_t.
inline constexpr std::int64_t scale=1024;
inline constexpr std::int64_t grid_limit=204800000, finest_scale=1LL<<30;
static_assert(vector_coordinate_limit*scale<=grid_limit);
// Doubled midpoint predicates need at most sixteen squared grid extents.
static_assert(16LL*grid_limit*grid_limit<std::numeric_limits<std::int64_t>::max());
// An exact lattice vertex or displacement, ordered lexicographically.
struct Point {
    std::int64_t x=0,y=0;
    // Compare coordinates in lexicographic order for map and set keys.
    auto operator<=>(const Point&) const=default;
};
// One directed segment, with the original operand winding retained.
using Edge=std::pair<Point,Point>;
// Convert only exactly representable source vertices; never snap.
[[nodiscard]] inline std::optional<Point> grid(VectorPoint p,std::int64_t factor=scale) noexcept {
    if (!valid_vector_point(p)) return {};
    if (factor<scale || factor>finest_scale || (factor&(factor-1))!=0) return {};
    const double x=p.x*static_cast<double>(factor),y=p.y*static_cast<double>(factor);
    if (std::abs(x)>grid_limit || std::abs(y)>grid_limit || std::trunc(x)!=x || std::trunc(y)!=y) return {};
    return Point{static_cast<std::int64_t>(x),static_cast<std::int64_t>(y)};
}
// Restore an exact binary coordinate.
[[nodiscard]] inline VectorPoint vector_point(Point p,std::int64_t factor=scale) noexcept {
    return {static_cast<double>(p.x)/static_cast<double>(factor),static_cast<double>(p.y)/static_cast<double>(factor)};
}
// Subtract lattice coordinates in the bounded arithmetic domain.
[[nodiscard]] inline Point sub(Point a,Point b) noexcept {return {a.x-b.x,a.y-b.y};}
// Exact signed orientation determinant for bounded lattice displacements.
[[nodiscard]] inline std::int64_t cross(Point a,Point b) noexcept {return a.x*b.y-a.y*b.x;}
// Check the closed interval of a collinear segment.
[[nodiscard]] inline bool between(const Edge& e,Point p) noexcept {
    return p>=std::min(e.first,e.second) && p<=std::max(e.first,e.second);
}
// Collect closed straight paths; reject unsupported cubics and off-grid controls.
[[nodiscard]] inline bool collect(const VectorGeometry& g,std::vector<Edge>& edges,std::int64_t factor=scale) {
    for (const auto& c:g.contours()) {
        if (c.cubic || !c.closed) return false;
        auto previous=grid(c.nodes.back(),factor);if (!previous) return false;
        for (const auto p:c.nodes) {
            const auto v=grid(p,factor);if (!v) return false;
            if (*previous!=*v) {
                if (edges.size()>=curve_boolean::segment_limit) return false;
                edges.emplace_back(*previous,*v);
            }
            previous=v;
        }
    }
    return true;
}
// Split collinear overlaps and point intersections exactly. A nonlattice crossing
// is not rounded: return false and leave the caller's analytic fallback available.
[[nodiscard]] inline bool intersect(const Edge& a,const Edge& b,std::vector<Point>& ca,std::vector<Point>& cb) {
    const auto d=sub(a.second,a.first),e=sub(b.second,b.first),q=sub(b.first,a.first);
    auto den=cross(d,e),t=cross(q,e),u=cross(q,d);
    if (!den) {
        if (u) return true;
        for (const auto p:{a.first,a.second}) if (between(b,p)) cb.push_back(p);
        for (const auto p:{b.first,b.second}) if (between(a,p)) ca.push_back(p);
        return true;
    }
    if (den<0) {den=-den;t=-t;u=-u;}
    if (t<0 || t>den || u<0 || u>den) return true;
    const auto divisor=std::gcd(t,den);t/=divisor;den/=divisor;
    // Reduced denominator must divide both displacements; divide before multiplying.
    if (d.x%den || d.y%den) return false;
    const Point p{a.first.x+(d.x/den)*t,a.first.y+(d.y/den)*t};
    ca.push_back(p);cb.push_back(p);return true;
}
// Sign of a + epsilon*b for a positive infinitesimal epsilon.
[[nodiscard]] inline int sign(std::int64_t a,std::int64_t b) noexcept {
    return a<0?-1:a>0?1:b<0?-1:b>0?1:0;
}
// Exact winding immediately beside an atomic edge. The midpoint is represented
// doubled; symbolic perturbation avoids an arbitrary spatial epsilon at vertices.
[[nodiscard]] inline bool filled(std::span<const Edge> edges,bool nonzero,Point midpoint2,Point normal,curve_boolean::Budget& budget) {
    int winding=0;
    for (const auto& e:edges) {
        budget.take();
        const int a=sign(2*e.first.y-midpoint2.y,-normal.y),b=sign(2*e.second.y-midpoint2.y,-normal.y);
        if ((a<=0)==(b<=0)) continue;
        const auto d=sub(e.second,e.first);
        const Point q{midpoint2.x-2*e.first.x,midpoint2.y-2*e.first.y};
        const int side=sign(cross(d,q),cross(d,normal));
        if (a<=0 && b>0 && side>0) ++winding;
        else if (b<=0 && a>0 && side<0) --winding;
    }
    return nonzero?winding!=0:winding%2!=0;
}
// Partition nonzero vectors into the two angular half-planes, starting at +x.
[[nodiscard]] inline bool lower(Point p) noexcept {return p.y<0 || (p.y==0 && p.x<0);}
// Exact counterclockwise angular ordering; collinear same-direction vectors tie.
[[nodiscard]] inline bool angle_less(Point a,Point b) noexcept {
    if (lower(a)!=lower(b)) return !lower(a);
    return cross(a,b)>0;
}
// Follow the filled face on the left; a clockwise predecessor of the incoming
// reverse direction keeps point contacts as separate loops where appropriate.
[[nodiscard]] inline VectorGeometryPtr assemble(const std::vector<Edge>& edges,std::int64_t factor=scale) {
    std::map<Point,std::vector<std::size_t>> outgoing;
    for (std::size_t i=0;i<edges.size();++i) outgoing[edges[i].first].push_back(i);
    for (auto& [p,ids]:outgoing) {
        // Sort by exact angular order about this graph vertex.
        std::sort(ids.begin(),ids.end(),[&](std::size_t a,std::size_t b){return angle_less(sub(edges[a].second,p),sub(edges[b].second,p));});
    }
    std::vector<std::size_t> next(edges.size());std::vector<bool> assigned(edges.size());
    for (std::size_t i=0;i<edges.size();++i) {
        const auto& e=edges[i];const auto it=outgoing.find(e.second);
        if (it==outgoing.end()) throw std::logic_error("Open exact Boolean boundary");
        const auto& ids=it->second;const auto reverse=sub(e.first,e.second);
        // Locate the first outgoing direction at or counterclockwise from reverse.
        const auto pos=std::lower_bound(ids.begin(),ids.end(),reverse,[&](std::size_t j,Point direction){return angle_less(sub(edges[j].second,e.second),direction);});
        const auto j=pos==ids.begin()?ids.back():*(pos-1);
        if (assigned[j]) throw std::logic_error("Ambiguous exact Boolean boundary");
        assigned[j]=true;next[i]=j;
    }
    std::vector<bool> used(edges.size());std::vector<VectorContour> contours;
    for (std::size_t i=0;i<edges.size();++i) {
        if (used[i]) continue;
        VectorContour c{false,true,{}};auto j=i;
        do {
            if (used[j]) throw std::logic_error("Invalid exact Boolean cycle");
            used[j]=true;c.nodes.push_back(vector_point(edges[j].first,factor));j=next[j];
        } while (j!=i);
        if (c.nodes.size()<3U || contours.size()>=vector_contour_limit) throw std::length_error("Exact Boolean contour limit");
        contours.push_back(std::move(c));
    }
    return contours.empty()?VectorGeometryPtr{}:make_vector_geometry(std::move(contours),true);
}
// Split every edge at exact pairwise intersections, including coincident intervals.
[[nodiscard]] inline bool arrangement_cuts(std::span<const Edge> edges,
        std::vector<std::vector<Point>>& cuts,curve_boolean::Budget& budget) {
    for (std::size_t i=0;i<edges.size();++i) {
        cuts[i].push_back(edges[i].first);cuts[i].push_back(edges[i].second);
        for (std::size_t j=0;j<i;++j) {
            budget.take();if (!intersect(edges[i],edges[j],cuts[i],cuts[j])) return false;
        }
    }
    return true;
}
// Insert one canonical nonzero atomic edge, respecting the arrangement budget.
inline void insert_atomic(std::set<Edge>& atomic,Point a,Point b,curve_boolean::Budget& budget) {
    budget.take();if (a==b) return;
    if (b<a) std::swap(a,b);
    atomic.emplace(a,b);
    if (atomic.size()>vector_node_limit) throw std::length_error("Exact Boolean edge limit");
}
// Deduplicate all intervals between consecutive cut vertices.
[[nodiscard]] inline std::set<Edge> atomic_edges(std::vector<std::vector<Point>>& cuts,curve_boolean::Budget& budget) {
    std::set<Edge> atomic;
    for (auto& points:cuts) {
        std::sort(points.begin(),points.end());points.erase(std::unique(points.begin(),points.end()),points.end());
        for (std::size_t i=1;i<points.size();++i) insert_atomic(atomic,points[i-1U],points[i],budget);
    }
    return atomic;
}
// Arrange all operand segments, including self-intersections and overlaps.
// Null optional means unsupported input; engaged null means the empty set.
[[nodiscard]] inline std::optional<VectorGeometryPtr> materialize(const VectorGeometry& a,const VectorGeometry& b,PathBoolean op,curve_boolean::Budget& budget,std::int64_t factor=scale) {
    std::vector<Edge> edges;if (!collect(a,edges,factor)) return {};
    const auto middle=edges.size();if (!collect(b,edges,factor)) return {};
    const std::span<const Edge> all(edges);const auto first=all.first(middle),second=all.subspan(middle);
    std::vector<std::vector<Point>> cuts(edges.size());
    if (!arrangement_cuts(all,cuts,budget)) return {};
    const auto atomic=atomic_edges(cuts,budget);
    std::vector<Edge> boundary;boundary.reserve(atomic.size());
    for (const auto& e:atomic) {
        const auto d=sub(e.second,e.first);const Point m{e.first.x+e.second.x,e.first.y+e.second.y};
        const Point left{-d.y,d.x},right{d.y,-d.x};
        const bool l=curve_boolean::boolean_value(op,filled(first,a.nonzero(),m,left,budget),filled(second,b.nonzero(),m,left,budget));
        const bool r=curve_boolean::boolean_value(op,filled(first,a.nonzero(),m,right,budget),filled(second,b.nonzero(),m,right,budget));
        if (l!=r) boundary.push_back(l?e:Edge{e.second,e.first});
    }
    return assemble(boundary,factor);
}
// Determine the largest power-of-two lattice with the existing signed arithmetic bound.
[[nodiscard]] inline std::int64_t adaptive_factor(double magnitude) noexcept {
    if (!(magnitude>=0 && magnitude<=vector_coordinate_limit)) return scale;
    auto factor=scale;
    while (factor<finest_scale && magnitude*static_cast<double>(factor*2)<=grid_limit) factor*=2;
    return factor;
}
// Bound all canonical nodes, including extrema not represented in rounded pixel bounds.
[[nodiscard]] inline double magnitude(const VectorGeometry& geometry) noexcept {
    double result=0;
    for (const auto& c:geometry.contours()) for (const auto p:c.nodes)
        result=std::max({result,std::abs(p.x),std::abs(p.y)});
    return result;
}
// Use a finer exact grid when safe, without rounding any input or crossing.
[[nodiscard]] inline std::optional<VectorGeometryPtr> materialize_adaptive(const VectorGeometry& a,const VectorGeometry& b,
        PathBoolean op,curve_boolean::Budget& budget) {
    return materialize(a,b,op,budget,adaptive_factor(std::max(magnitude(a),magnitude(b))));
}
// Materialize a validated closed Boolean tree using only exact polygon arrangements.
// A null optional propagates unsupported geometry; a null pointer denotes emptiness.
[[nodiscard]] inline std::optional<VectorGeometryPtr> materialize_expression(const Graphic& graphic,curve_boolean::Budget& budget) {
    budget.take();
    if (graphic.geometry) return graphic.geometry;
    if (graphic.kind!=GraphicKind::Boolean || !graphic.children || graphic.children->size()!=2U) return {};
    const auto left=materialize_expression(graphic.children->front(),budget);
    const auto right=materialize_expression(graphic.children->back(),budget);
    if (!left || !right) return {};
    if (!*left || !*right) {
        if (graphic.boolean_op==PathBoolean::Intersection) return VectorGeometryPtr{};
        if (graphic.boolean_op==PathBoolean::Difference) return *left;
        return *left?*left:*right;
    }
    return lattice_boolean::materialize_adaptive(**left,**right,graphic.boolean_op,budget);
}
// Split an edge at the infinite knife line without snapping off-grid intersections.
// A collinear edge contributes both endpoints; a tangent contributes one.
[[nodiscard]] inline bool knife_cut(const Edge& edge,Point origin,Point direction,
        std::vector<Point>& cuts,std::set<Point>& events) {
    const auto da=cross(direction,sub(edge.first,origin));
    const auto db=cross(direction,sub(edge.second,origin));
    if (!da) events.insert(edge.first);
    if (!db) events.insert(edge.second);
    if (!da || !db || (da<0)==(db<0)) return true;
    auto t=da,den=da-db;
    if (den<0) {den=-den;t=-t;}
    const auto divisor=std::gcd(t,den);t/=divisor;den/=divisor;
    const auto d=sub(edge.second,edge.first);
    if (d.x%den || d.y%den) return false;
    const Point p{edge.first.x+(d.x/den)*t,edge.first.y+(d.y/den)*t};
    cuts.push_back(p);events.insert(p);return true;
}
// Determine the exact side of a doubled midpoint plus a positive infinitesimal.
[[nodiscard]] inline int knife_side(Point origin,Point direction,Point midpoint2,Point normal) noexcept {
    return sign(cross(direction,{midpoint2.x-2*origin.x,midpoint2.y-2*origin.y}),cross(direction,normal));
}
// Partition a closed straight filled set by an infinite line, preserving real
// boundary edges only. An absent optional means the exact subset is unsupported.
// A present pair may contain an empty half. The first half is on the left.
[[nodiscard]] inline std::optional<std::pair<VectorGeometryPtr,VectorGeometryPtr>> knife(
        const VectorGeometry& geometry,VectorPoint a,VectorPoint b,curve_boolean::Budget& budget,std::int64_t factor=scale) {
    const auto origin=grid(a,factor),end=grid(b,factor);
    if (!origin || !end) return {};
    if (*origin==*end) throw std::invalid_argument("Invalid knife line");
    const auto direction=sub(*end,*origin);
    std::vector<Edge> edges;if (!collect(geometry,edges,factor)) return {};
    std::vector<std::vector<Point>> cuts(edges.size());
    if (!arrangement_cuts(edges,cuts,budget)) return {};
    std::set<Point> events;
    for (std::size_t i=0;i<edges.size();++i) {
        budget.take();if (!knife_cut(edges[i],*origin,direction,cuts[i],events)) return {};
    }
    auto atomic=atomic_edges(cuts,budget);
    // Lexicographic order is monotonic on a nondegenerate straight line.
    if (!events.empty()) {
        auto previous=events.begin();
        for (auto it=std::next(previous);it!=events.end();++it) {
            insert_atomic(atomic,*previous,*it,budget);previous=it;
        }
    }
    std::array<std::vector<Edge>,2> boundary;
    for (const auto& e:atomic) {
        const auto d=sub(e.second,e.first);const Point m{e.first.x+e.second.x,e.first.y+e.second.y};
        const Point left{-d.y,d.x},right{d.y,-d.x};
        const bool l=filled(edges,geometry.nonzero(),m,left,budget),r=filled(edges,geometry.nonzero(),m,right,budget);
        const int sl=knife_side(*origin,direction,m,left),sr=knife_side(*origin,direction,m,right);
        for (std::size_t side=0;side<2U;++side) {
            const int wanted=side==0U?1:-1;
            const bool inside_left=l && sl==wanted,inside_right=r && sr==wanted;
            if (inside_left!=inside_right) boundary[side].push_back(inside_left?e:Edge{e.second,e.first});
        }
    }
    return std::pair{assemble(boundary[0],factor),assemble(boundary[1],factor)};
}
// Choose a safe exact lattice for both the closed geometry and the knife endpoints.
[[nodiscard]] inline std::optional<std::pair<VectorGeometryPtr,VectorGeometryPtr>> knife_adaptive(
        const VectorGeometry& geometry,VectorPoint a,VectorPoint b,curve_boolean::Budget& budget) {
    if (!valid_vector_point(a)||!valid_vector_point(b)) return {};
    const auto factor=adaptive_factor(std::max({magnitude(geometry),std::abs(a.x),std::abs(a.y),std::abs(b.x),std::abs(b.y)}));
    return knife(geometry,a,b,budget,factor);
}
} // namespace cs::lattice_boolean
