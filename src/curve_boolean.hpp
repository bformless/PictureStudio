#pragma once

#include "document.hpp"
#include "curve_contact.hpp"
#include <limits>
#include <numeric>

namespace cs::curve_boolean {
// Conservative numerical bands in canvas pixels and unit segment parameters.
inline constexpr double spatial_band=1e-8, parameter_band=2e-6;
inline constexpr std::size_t segment_limit=512, visit_limit=2'000'000;
using Curve=std::array<VectorPoint,4>;

// Prove identity of the complete canonical contour stream and its fill rule.
// This also permits independently allocated exact clones, not merely shared pointers.
[[nodiscard]] inline bool identical_fill(const VectorGeometry& a,const VectorGeometry& b) noexcept {
    if (&a==&b) return true;
    if (a.nonzero()!=b.nonzero() || a.node_count()!=b.node_count() || a.contours().size()!=b.contours().size()) return false;
    for (std::size_t i=0;i<a.contours().size();++i) {
        const auto& x=a.contours()[i];const auto& y=b.contours()[i];
        if (x.cubic!=y.cubic || x.closed!=y.closed || x.nodes.size()!=y.nodes.size()) return false;
        // Exact controls imply identical canonical curves and deterministic cached fill membership.
        for (std::size_t j=0;j<x.nodes.size();++j)
            if (x.nodes[j].x!=y.nodes[j].x || x.nodes[j].y!=y.nodes[j].y) return false;
    }
    return true;
}

// Subtract two planar vectors.
[[nodiscard]] inline VectorPoint sub(VectorPoint a,VectorPoint b) noexcept {return {a.x-b.x,a.y-b.y};}
// Evaluate the oriented planar determinant.
[[nodiscard]] inline double cross(VectorPoint a,VectorPoint b) noexcept {return a.x*b.y-a.y*b.x;}
// Evaluate the Euclidean scalar product.
[[nodiscard]] inline double dot(VectorPoint a,VectorPoint b) noexcept {return a.x*b.x+a.y*b.y;}
// Interpolate two controls in the original coordinate system.
[[nodiscard]] inline VectorPoint mix(VectorPoint a,VectorPoint b,double t) noexcept {return {std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t)};}
// Compare exact shared endpoints, not approximate spatial neighbors.
[[nodiscard]] inline bool equal(VectorPoint a,VectorPoint b) noexcept {return a.x==b.x && a.y==b.y;}
// Divide a canonical cubic at an interior parameter.
[[nodiscard]] inline std::pair<Curve,Curve> split(const Curve& p,double t) noexcept {
    const auto a=mix(p[0],p[1],t),b=mix(p[1],p[2],t),c=mix(p[2],p[3],t);
    const auto d=mix(a,b,t),e=mix(b,c,t),m=mix(d,e,t);
    return {{p[0],a,d,m},{m,e,c,p[3]}};
}
// Evaluate a cubic without power-basis cancellation.
[[nodiscard]] inline VectorPoint value(const Curve& p,double t) noexcept {return split(p,t).first.back();}
// Evaluate the quadratic first derivative in Bernstein form.
[[nodiscard]] inline VectorPoint derivative(const Curve& p,double t) noexcept {
    const auto a=mix(sub(p[1],p[0]),sub(p[2],p[1]),t),b=mix(sub(p[2],p[1]),sub(p[3],p[2]),t);
    const auto d=mix(a,b,t);return {3*d.x,3*d.y};
}
// Bound each component of the second derivative on the complete parameter domain.
[[nodiscard]] inline double curvature_bound(const Curve& p) noexcept {
    const auto a=sub(sub(p[2],p[1]),sub(p[1],p[0])),b=sub(sub(p[3],p[2]),sub(p[2],p[1]));
    return 6*std::max({std::abs(a.x),std::abs(a.y),std::abs(b.x),std::abs(b.y)});
}
// Encode a line in cubic form without changing its mathematical locus.
[[nodiscard]] inline Curve line(VectorPoint a,VectorPoint b) noexcept {return {a,mix(a,b,1.0/3.0),mix(a,b,2.0/3.0),b};}
// Extract an original subarc by De Casteljau subdivision.
[[nodiscard]] inline Curve portion(const Curve& p,double a,double b) noexcept {
    const auto left=b==1?p:split(p,b).first;return a==0?left:split(left,a/b).second;
}
// A padded axis-aligned control-hull box.
struct Box {double l,t,r,b;};
// Bound every point of the cubic using its Bernstein control hull.
[[nodiscard]] inline Box bounds(const Curve& p) noexcept {
    Box b{p[0].x,p[0].y,p[0].x,p[0].y};for(const auto q:p) {b.l=std::min(b.l,q.x);b.r=std::max(b.r,q.x);b.t=std::min(b.t,q.y);b.b=std::max(b.b,q.y);}return b;
}
// Prove separation with a numerical clearance band.
[[nodiscard]] inline bool disjoint(Box a,Box b) noexcept {return a.r+spatial_band<b.l || b.r+spatial_band<a.l || a.b+spatial_band<b.t || b.b+spatial_band<a.t;}
// Test whether a query lies outside the padded control box.
[[nodiscard]] inline bool outside(Box a,VectorPoint p) noexcept {return p.x<a.l-spatial_band || p.x>a.r+spatial_band || p.y<a.t-spatial_band || p.y>a.b+spatial_band;}
// Limit all quadratic and recursive work in one arrangement.
struct Budget {std::size_t visits=0;
    // Reject rather than degrade to an uncertified approximation.
    void take(std::size_t count=1U) {
        if (count>visit_limit-visits) throw std::length_error("Curved Boolean work budget exceeded");
        visits+=count;
    }
};
// Opposite axis-aligned supporting half-planes exclude all interior contacts.
// A nonconstant coordinate is strictly inside its half-plane for 0<t<1
// because all cubic Bernstein coefficients are positive there. Do not merge
// endpoint graph IDs: isolated noncrossing contacts retain distinct cycles.
[[nodiscard]] inline bool supporting_axis_contact(const Curve& a,const Curve& b) noexcept {
    const auto x=bounds(a),y=bounds(b);
    return (x.l<x.r && y.l<y.r && (x.r==y.l || y.r==x.l)) ||
           (x.t<x.b && y.t<y.b && (x.b==y.t || y.b==x.t));
}
// Prove two convex control hulls separated along a candidate axis.
[[nodiscard]] inline bool axis_separated(const Curve& a,const Curve& b,VectorPoint axis) noexcept {
    const double n=std::hypot(axis.x,axis.y);if(n<=spatial_band) return false;
    axis={axis.x/n,axis.y/n};double ah=0,al=0,bl=dot(sub(b[0],a[0]),axis),bh=bl;
    for(auto p:a) {const auto d=dot(sub(p,a[0]),axis);al=std::min(al,d);ah=std::max(ah,d);}
    for(auto p:b) {const auto d=dot(sub(p,a[0]),axis);bl=std::min(bl,d);bh=std::max(bh,d);}
    return ah+spatial_band<bl || bh+spatial_band<al;
}
// Candidate separating axes include all possible hull-edge normals.
[[nodiscard]] inline bool hulls_separated(const Curve& a,const Curve& b) noexcept {
    if(disjoint(bounds(a),bounds(b))) return true;
    for(const auto* p:{&a,&b}) for(std::size_t i=0;i<4;++i) for(std::size_t j=i+1;j<4;++j) {
        const auto d=sub((*p)[j],(*p)[i]);if(axis_separated(a,b,{-d.y,d.x})) return true;
    }
    return false;
}
// Prove disjoint curves even when the unsplit control hulls overlap.
// A negative result means unresolved, not necessarily a geometric intersection.
[[nodiscard]] inline bool curves_separated(const Curve& a,const Curve& b,Budget& budget) {
    struct Pair {Curve a,b;unsigned depth;}; // One product of parameter intervals.
    std::vector<Pair> stack{{a,b,0}};
    while(!stack.empty()) {
        // Own the popped value: a reference would dangle after pop_back or reallocation.
        budget.take();const Pair c=stack.back();stack.pop_back();
        if(hulls_separated(c.a,c.b)) continue;
        if(c.depth>=48U) return false;
        const auto x=bounds(c.a),y=bounds(c.b);
        if(std::max(x.r-x.l,x.b-x.t)>=std::max(y.r-y.l,y.b-y.t)) {
            const auto [l,r]=split(c.a,.5);
            stack.push_back({r,c.b,c.depth+1U});stack.push_back({l,c.b,c.depth+1U});
        } else {
            const auto [l,r]=split(c.b,.5);
            stack.push_back({c.a,r,c.depth+1U});stack.push_back({c.a,l,c.depth+1U});
        }
    }
    return true;
}
// Prove adjacent arcs meet only at their shared endpoint using a separating line.
[[nodiscard]] inline bool adjacent(const Curve& a,const Curve& b) noexcept {
    const auto vertex=a[3];if(!equal(vertex,b[0])) return false;
    // A separating normal must place all noncoincident controls on strict opposite sides.
    const auto test=[&](VectorPoint normal) {
        const auto n=std::hypot(normal.x,normal.y);if(n<=spatial_band) return false;
        normal={normal.x/n,normal.y/n};
        for(auto p:a) if(!equal(p,vertex) && dot(sub(p,vertex),normal)>=-spatial_band) return false;
        for(auto p:b) if(!equal(p,vertex) && dot(sub(p,vertex),normal)<=spatial_band) return false;
        return true;
    };
    for(auto p:a) for(auto q:b) {
        const auto u=sub(vertex,p),v=sub(q,vertex);const auto nu=std::hypot(u.x,u.y),nv=std::hypot(v.x,v.y);
        if(nu>spatial_band && nv>spatial_band && test({u.x/nu+v.x/nv,u.y/nu+v.y/nv})) return true;
    }
    return false;
}
// Certify an individual arc injective by strict monotonicity of chord projection.
[[nodiscard]] inline bool monotone(const Curve& p) noexcept {
    auto d=sub(p[3],p[0]);const auto n=std::hypot(d.x,d.y);if(n<=spatial_band) return false;
    d={d.x/n,d.y/n};for(std::size_t i=1;i<4;++i) if(!equal(p[i],p[i-1]) && dot(sub(p[i],p[i-1]),d)<=spatial_band) return false;
    return true;
}
// Read an exact cubic arc, representing an implicit closing chord by repeated endpoints.
[[nodiscard]] inline Curve cyclic_cubic_arc(const VectorContour& contour,std::size_t index) noexcept {
    const auto start=index*3U;
    if (start+3U<contour.nodes.size())
        return {contour.nodes[start],contour.nodes[start+1U],contour.nodes[start+2U],contour.nodes[start+3U]};
    const auto a=contour.nodes.back(),b=contour.nodes.front();
    return {a,a,b,b};
}
// Canonicalize an exact rectilinear contour, preserving backtracking and winding.
// A monotone axis-aligned cubic is tessellated by the existing cache as its chord.
[[nodiscard]] inline std::optional<VectorContour> rectilinear_cycle(const VectorContour& source,Budget& budget) {
    if (!source.closed || source.nodes.empty() || (source.cubic && (source.nodes.size()<4U || (source.nodes.size()-1U)%3U!=0U))) return {};
    VectorContour result{false,true,{source.nodes.front()}};const std::size_t stride=source.cubic?3U:1U;
    for (std::size_t i=stride;i<source.nodes.size();i+=stride) {
        budget.take();const auto a=source.nodes[i-stride],b=source.nodes[i];
        if (!axis_between(a,a,b)) return {};
        if (source.cubic && (!axis_between(a,source.nodes[i-2U],b) || !axis_between(source.nodes[i-2U],source.nodes[i-1U],b))) return {};
        if (equal(a,b)) continue;
        auto& v=result.nodes;
        if (v.size()>1U && axis_between(v[v.size()-2U],v.back(),b)) v.back()=b;
        else v.push_back(b);
    }
    auto& v=result.nodes;
    if (!axis_between(v.back(),v.back(),v.front())) return {};
    if (v.size()>1U && equal(v.front(),v.back())) v.pop_back();
    // The implicit closing edge may continue the first or the last run.
    if (v.size()>2U && axis_between(v[v.size()-2U],v.back(),v.front())) v.pop_back();
    if (v.size()>2U && axis_between(v.back(),v.front(),v[1])) v.erase(v.begin());
    if (v.size()<3U) return {};
    return result;
}
// Compare closed contour streams with an arbitrary cyclic start, optionally reversed.
// A canonical explicit chord with repeated endpoints is equivalent to an implicit chord.
[[nodiscard]] inline bool cyclic_contour_equal_raw(const VectorContour& a,const VectorContour& b,bool reverse,Budget& budget) {
    if (!a.closed || !b.closed || a.cubic!=b.cubic || a.nodes.empty() || b.nodes.empty() ||
        (a.cubic && (a.nodes.size()<4U || b.nodes.size()<4U || (a.nodes.size()-1U)%3U!=0U || (b.nodes.size()-1U)%3U!=0U))) return false;
    const bool ac=equal(a.nodes.front(),a.nodes.back()),bc=equal(b.nodes.front(),b.nodes.back());
    if (a.cubic && (!ac || !bc)) {
        const auto count=(a.nodes.size()-1U)/3U+static_cast<std::size_t>(!ac);
        if (count!=(b.nodes.size()-1U)/3U+static_cast<std::size_t>(!bc) || count==0) return false;
        for (std::size_t start=0;start<count;++start) {
            budget.take();
            const auto first=cyclic_cubic_arc(b,start);
            if (!equal(a.nodes.front(),first[reverse?3U:0U])) continue;
            bool match=true;
            for (std::size_t j=0;j<count && match;++j) {
                budget.take();
                const auto x=cyclic_cubic_arc(a,j),y=cyclic_cubic_arc(b,reverse?(start+count-j)%count:(start+j)%count);
                for (std::size_t k=0;k<4;++k) if (!equal(x[k],y[reverse?3U-k:k])) {match=false;break;}
            }
            if (match) return true;
        }
        return false;
    }
    const auto n=a.nodes.size()-static_cast<std::size_t>(ac);
    if (n!=b.nodes.size()-static_cast<std::size_t>(bc) || n==0) return false;
    const std::size_t stride=a.cubic?3U:1U;
    for (std::size_t start=0;start<n;start+=stride) {
        budget.take();
        if (!equal(a.nodes.front(),b.nodes[start])) continue;
        bool match=true;
        for (std::size_t j=1;j<n;++j) {
            budget.take();
            const auto k=reverse?(start+n-j)%n:(start+j)%n;
            if (!equal(a.nodes[j],b.nodes[k])) {match=false;break;}
        }
        if (match) return true;
    }
    return false;
}
// Subdivide on a fixed binary grid only when every integer midpoint is exact.
// This proves equality of the analytic subarcs, not merely nearby sample points.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> exact_half_grid(const Curve& p) noexcept {
    using IntegerPoint=std::array<std::int64_t,2>;
    constexpr double scale=1048576.0; // 2^20; coordinate budget bounds sums below 2^40.
    std::array<IntegerPoint,4> v{};
    for (std::size_t i=0;i<v.size();++i) {
        if (!valid_vector_point(p[i])) return {};
        const std::array<double,2> scaled{p[i].x*scale,p[i].y*scale};
        for (std::size_t j=0;j<2U;++j) {
            if (std::trunc(scaled[j])!=scaled[j]) return {};
            v[i][j]=static_cast<std::int64_t>(scaled[j]);
        }
    }
    // Refuse half-grid values instead of rounding a control to a nearby curve.
    const auto midpoint=[](IntegerPoint a,IntegerPoint b,IntegerPoint& out) noexcept {
        for (std::size_t j=0;j<2U;++j) {
            const auto sum=a[j]+b[j];
            if (sum%2!=0) return false;
            out[j]=sum/2;
        }
        return true;
    };
    IntegerPoint a{},b{},c{},d{},e{},m{};
    if (!midpoint(v[0],v[1],a) || !midpoint(v[1],v[2],b) || !midpoint(v[2],v[3],c) ||
        !midpoint(a,b,d) || !midpoint(b,c,e) || !midpoint(d,e,m)) return {};
    // Convert exact bounded grid integers back to binary64 without rounding.
    const auto point=[](IntegerPoint q) noexcept -> VectorPoint {
        return {static_cast<double>(q[0])/scale,static_cast<double>(q[1])/scale};
    };
    return std::pair<Curve,Curve>{{p[0],point(a),point(d),point(m)},{point(m),point(e),point(c),p[3]}};
}
// Certify a+b=2*m using normalized binary64 dyadic significands.
// A unique lowest nonzero exponent cannot cancel higher multiples of two.
// At most three signed 53-bit magnitudes are accumulated, within int64_t.
[[nodiscard]] inline bool exact_midpoint(double a,double b,double& m) noexcept {
    if (!std::isfinite(a) || !std::isfinite(b)) return false;
    m=std::midpoint(a,b);
    using curve_contact::dyadic;
    std::array terms{dyadic(a),dyadic(b),dyadic(m)};
    ++terms[2].exponent;terms[2].negative=!terms[2].negative;
    int least=std::numeric_limits<int>::max();
    unsigned nonzero=0;
    for (const auto& t:terms) if (t.magnitude) {least=std::min(least,t.exponent);++nonzero;}
    if (!nonzero) return true;
    std::int64_t sum=0;unsigned low=0;curve_contact::Dyadic high{};
    for (const auto& t:terms) if (t.magnitude) {
        if (t.exponent==least) {sum+=t.negative?-static_cast<std::int64_t>(t.magnitude):static_cast<std::int64_t>(t.magnitude);++low;}
        else high=t;
    }
    if (low==nonzero) return sum==0;
    if (low==1U || !sum) return false;
    // Exactly one higher term remains; compare its normalized opposite.
    const auto magnitude=static_cast<std::uint64_t>(sum<0?-sum:sum);
    const auto zeros=static_cast<unsigned>(std::countr_zero(magnitude));
    return (sum<0)!=high.negative && (magnitude>>zeros)==high.magnitude && least+static_cast<int>(zeros)==high.exponent;
}
// Subdivide any finite, bounded binary64 curve if all six de Casteljau midpoints are exact.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> exact_half(const Curve& p) noexcept {
    if (const auto grid=exact_half_grid(p)) return grid;
    for (const auto q:p) if (!valid_vector_point(q)) return {};
    // Refuse an unrepresentable midpoint rather than perturbing the analytic curve.
    const auto mid=[](VectorPoint a,VectorPoint b,VectorPoint& out) noexcept {
        return exact_midpoint(a.x,b.x,out.x) && exact_midpoint(a.y,b.y,out.y);
    };
    VectorPoint a{},b{},c{},d{},e{},m{};
    if (!mid(p[0],p[1],a) || !mid(p[1],p[2],b) || !mid(p[2],p[3],c) ||
        !mid(a,b,d) || !mid(b,c,e) || !mid(d,e,m)) return {};
    return std::pair<Curve,Curve>{{p[0],a,d,m},{m,e,c,p[3]}};
}
// Borrow one forward or reversed cubic cycle, including the implicit closing chord.
struct CubicCycle {
    const VectorContour& contour;
    std::size_t count,start;
    bool reverse;
    // Index is relative to the chosen cyclic start; count is always positive.
    [[nodiscard]] Curve arc(std::size_t index) const noexcept {
        auto p=cyclic_cubic_arc(contour,reverse?(start+count-index)%count:(start+index)%count);
        if (reverse) std::reverse(p.begin(),p.end());
        return p;
    }
};
// Consume exactly one original curve or a dyadically subdivided sequence.
// A failed comparison discards its cursor; recursion and all work are bounded.
[[nodiscard]] inline bool consume_subdivision(const Curve& p,const CubicCycle& cycle,
    std::size_t& cursor,Budget& budget,unsigned depth=0) {
    budget.take();
    if (cursor>=cycle.count) return false;
    const auto q=cycle.arc(cursor);
    if (!equal(p[0],q[0])) return false;
    bool same=true;
    for (std::size_t i=1;i<4U;++i) if (!equal(p[i],q[i])) {same=false;break;}
    if (same) {++cursor;return true;}
    if (depth>=16U || equal(p[3],q[3])) return false;
    const auto half=exact_half(p);
    if (!half) return false;
    // At least two remaining arcs are needed to represent a split.
    if (cycle.count-cursor<2U) return false;
    return consume_subdivision(half->first,cycle,cursor,budget,depth+1U) &&
        consume_subdivision(half->second,cycle,cursor,budget,depth+1U);
}
// Match a complete original cycle against a dyadically refined cycle.
// Both cycles may begin at arbitrary anchors; orientation is explicit.
[[nodiscard]] inline bool refined_cycle_equal(const VectorContour& a,const VectorContour& b,bool reverse,Budget& budget) {
    if (!a.closed || !b.closed || !a.cubic || !b.cubic || a.nodes.size()<4U || b.nodes.size()<4U ||
        (a.nodes.size()-1U)%3U!=0U || (b.nodes.size()-1U)%3U!=0U) return false;
    const auto ac=(a.nodes.size()-1U)/3U+static_cast<std::size_t>(!equal(a.nodes.front(),a.nodes.back()));
    const auto bc=(b.nodes.size()-1U)/3U+static_cast<std::size_t>(!equal(b.nodes.front(),b.nodes.back()));
    if (!ac || ac>=bc) return false;
    const CubicCycle original{a,ac,0,false};
    for (std::size_t start=0;start<bc;++start) {
        budget.take();
        const CubicCycle refined{b,bc,start,reverse};
        if (!equal(original.arc(0)[0],refined.arc(0)[0])) continue;
        std::size_t cursor=0;
        bool match=true;
        for (std::size_t j=0;j<ac;++j) if (!consume_subdivision(original.arc(j),refined,cursor,budget)) {
            match=false;break;
        }
        if (match && cursor==bc) return true;
    }
    return false;
}
// Compare two complete control arrays without a numerical tolerance.
[[nodiscard]] inline bool equal_curve(const Curve& a,const Curve& b) noexcept {
    for (std::size_t i=0;i<a.size();++i) if (!equal(a[i],b[i])) return false;
    return true;
}
// Find an exact positive square or cube root, bounded by the parameter grid.
// Products remain below 2^60 because each candidate is at most 2^20.
[[nodiscard]] inline std::optional<std::int64_t> exact_parameter_root(std::int64_t value,unsigned degree) noexcept {
    if (value<=0 || degree<1U || degree>3U) return {};
    if (degree==1U) return value<=1048576?std::optional<std::int64_t>(value):std::nullopt;
    std::int64_t low=1,high=1048576;
    while (low<=high) {
        const auto mid=low+(high-low)/2;
        const auto power=degree==2U?mid*mid:mid*mid*mid;
        if (power==value) return mid;
        if (power<value) low=mid+1;else high=mid-1;
    }
    return {};
}
// Exact control coordinates on the existing bounded binary grid.
using GridPoint=std::array<std::int64_t,2>;
using GridCurve=std::array<GridPoint,4>;
inline constexpr std::int64_t rational_grid_limit=1048576;
// Grid ordinates are bounded by M=coordinate_limit*grid_limit. The difference
// controls are bounded by 2*M, first differences by 4*M, and derivative
// coefficients by 16*M. These integers fit int64 and binary64 exactly.
static_assert(std::numeric_limits<long double>::radix==2 &&
    std::numeric_limits<long double>::digits>=42 &&
    16.0L*vector_coordinate_limit*static_cast<long double>(rational_grid_limit)<=0x1p42L);
// Convert without snapping; coordinate bounds also protect integer products.
[[nodiscard]] inline std::optional<GridCurve> grid_curve(const Curve& c) noexcept {
    GridCurve out{};
    for (std::size_t i=0;i<c.size();++i) {
        if (!valid_vector_point(c[i])) return {};
        const std::array<double,2> a{c[i].x*rational_grid_limit,c[i].y*rational_grid_limit};
        for (std::size_t j=0;j<2U;++j) {
            if (std::trunc(a[j])!=a[j]) return {};
            out[i][j]=static_cast<std::int64_t>(a[j]);
        }
    }
    return out;
}
// Subdivide using exact rational arithmetic; never round an intermediate control.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> exact_grid_split(const Curve& p,
    std::int64_t num,std::int64_t den) noexcept {
    if (num<=0 || num>=den || den>rational_grid_limit) return {};
    const auto v=grid_curve(p);if (!v) return {};
    // Convex integer weights bound each product and sum by 200000 * 2^40.
    const auto lerp_exact=[&](GridPoint a,GridPoint b,GridPoint& out) noexcept {
        for (std::size_t j=0;j<2U;++j) {
            const auto x=(den-num)*a[j]+num*b[j];
            if (x%den) return false;
            out[j]=x/den;
        }
        return true;
    };
    GridPoint a{},b{},c{},d{},e{},m{};
    if (!lerp_exact((*v)[0],(*v)[1],a) || !lerp_exact((*v)[1],(*v)[2],b) || !lerp_exact((*v)[2],(*v)[3],c) ||
        !lerp_exact(a,b,d) || !lerp_exact(b,c,e) || !lerp_exact(d,e,m)) return {};
    // Grid coordinates are exactly representable in binary64.
    const auto point=[](GridPoint x) noexcept -> VectorPoint {
        return {static_cast<double>(x[0])/rational_grid_limit,static_cast<double>(x[1])/rational_grid_limit};
    };
    return std::pair<Curve,Curve>{{p[0],point(a),point(d),point(m)},{point(m),point(e),point(c),p[3]}};
}
// Infer a rational prefix parameter from the first nonzero control difference.
// If the first k controls coincide, the first nonzero difference scales by t^k.
[[nodiscard]] inline std::optional<Curve> exact_prefix_remainder(const Curve& p,const Curve& prefix) noexcept {
    if (!equal(p[0],prefix[0])) return {};
    const auto pv=grid_curve(p),qv=grid_curve(prefix);
    if (!pv || !qv) {
        const auto half=exact_half(p);
        if (half && equal_curve(half->first,prefix)) return half->second;
        return {};
    }
    const auto& v=*pv;const auto& q=*qv;
    unsigned degree=1;
    while (degree<4U && v[degree]==v[0]) {
        if (q[degree]!=v[0]) return {};
        ++degree;
    }
    if (degree==4U) return {};
    const auto axis=v[degree][0]!=v[0][0]?0U:1U;
    auto den=v[degree][axis]-v[0][axis],num=q[degree][axis]-v[0][axis];
    if (den<0) {den=-den;num=-num;}
    if (num<=0 || num>=den) return {};
    const auto divisor=std::gcd(num,den);num/=divisor;den/=divisor;
    const auto nr=exact_parameter_root(num,degree),dr=exact_parameter_root(den,degree);
    if (!nr || !dr) return {};
    const auto pieces=exact_grid_split(p,*nr,*dr);
    if (!pieces || !equal_curve(pieces->first,prefix)) return {};
    return pieces->second;
}
// Match cycles with different rational subdivisions by consuming a common prefix
// at each step. Each accepted split consumes at least one original arc.
[[nodiscard]] inline bool rational_cycle_equal(const VectorContour& a,const VectorContour& b,bool reverse,Budget& budget) {
    if (!a.closed || !b.closed || !a.cubic || !b.cubic || a.nodes.size()<4U || b.nodes.size()<4U ||
        (a.nodes.size()-1U)%3U!=0U || (b.nodes.size()-1U)%3U!=0U) return false;
    const auto ac=(a.nodes.size()-1U)/3U+static_cast<std::size_t>(!equal(a.nodes.front(),a.nodes.back()));
    const auto bc=(b.nodes.size()-1U)/3U+static_cast<std::size_t>(!equal(b.nodes.front(),b.nodes.back()));
    if (!ac || !bc) return false;
    // Consume a pair of cycles from one exact common anchor.
    const auto match=[&](std::size_t begin,std::size_t start) {
        const CubicCycle first{a,ac,begin,false},second{b,bc,start,reverse};
        auto p=first.arc(0),q=second.arc(0);
        std::size_t i=0,j=0;
        while (i<ac && j<bc) {
            budget.take();
            if (equal_curve(p,q)) {
                ++i;++j;if (i<ac) p=first.arc(i);if (j<bc) q=second.arc(j);
            } else if (const auto rest=exact_prefix_remainder(p,q)) {
                p=*rest;++j;if (j<bc) q=second.arc(j);
            } else if (const auto tail=exact_prefix_remainder(q,p)) {
                q=*tail;++i;if (i<ac) p=first.arc(i);
            } else break;
        }
        return i==ac && j==bc;
    };
    // Preserve the allocation-free common first-anchor path.
    const auto first_anchor=a.nodes.front();
    if (!valid_vector_point(first_anchor)) return false;
    for (std::size_t start=0;start<bc;++start) {
        budget.take();const auto p=CubicCycle{b,bc,start,reverse}.arc(0)[0];
        if (equal(first_anchor,p) && match(0,start)) return true;
    }
    if (ac==1U) return false;
    // A cubic lies inside its control hull. Reject a strictly separated point
    // before allocating or sorting the other anchors; equal traces cannot exclude it.
    const auto origin=b.nodes.front();
    const bool left=first_anchor.x<origin.x,below=first_anchor.y<origin.y;
    bool outside_x=first_anchor.x!=origin.x,outside_y=first_anchor.y!=origin.y;
    for (const auto p:b.nodes) {
        if (!outside_x && !outside_y) break;
        budget.take();
        outside_x=outside_x && (left?first_anchor.x<p.x:first_anchor.x>p.x);
        outside_y=outside_y && (below?first_anchor.y<p.y:first_anchor.y>p.y);
    }
    if (outside_x || outside_y) return false;
    // Index other exact anchors once to avoid quadratic scans of unrelated curves.
    using Anchor=std::pair<std::pair<double,double>,std::size_t>;
    std::vector<Anchor> anchors;anchors.reserve(bc);
    for (std::size_t start=0;start<bc;++start) {
        budget.take();const auto p=CubicCycle{b,bc,start,reverse}.arc(0)[0];
        if (!valid_vector_point(p)) return false;
        anchors.push_back({{p.x,p.y},start});
    }
    std::sort(anchors.begin(),anchors.end());
    for (std::size_t begin=1;begin<ac;++begin) {
        const auto anchor=CubicCycle{a,ac,begin,false}.arc(0)[0];
        budget.take();if (!valid_vector_point(anchor)) return false;
        const std::pair<double,double> key{anchor.x,anchor.y};
        for (auto at=std::lower_bound(anchors.begin(),anchors.end(),Anchor{key,0U});at!=anchors.end() && at->first==key;++at) {
            budget.take();if (match(begin,at->second)) return true;
        }
    }
    return false;
}
// Retain the exact stream check and allow proven rational, dyadic or straight-axis refinements.
[[nodiscard]] inline bool cyclic_contour_equal(const VectorContour& a,const VectorContour& b,bool reverse,Budget& budget) {
    if (cyclic_contour_equal_raw(a,b,reverse,budget)) return true;
    if (rational_cycle_equal(a,b,reverse,budget)) return true;
    if (refined_cycle_equal(a,b,reverse,budget) || refined_cycle_equal(b,a,reverse,budget)) return true;
    const auto x=rectilinear_cycle(a,budget),y=rectilinear_cycle(b,budget);
    return x && y && cyclic_contour_equal_raw(*x,*y,reverse,budget);
}
// Match complete contour multisets. Even-odd ignores each orientation; nonzero
// requires one common orientation sign so every winding number changes equally.
[[nodiscard]] inline bool equivalent_fill(const VectorGeometry& a,const VectorGeometry& b,Budget& budget) {
    if (identical_fill(a,b)) return true;
    if (a.nonzero()!=b.nonzero() || !a.all_closed() || !b.all_closed() || a.contours().size()!=b.contours().size()) return false;
    // Every accepted match proves equality; incomplete refinement recognition may reject a valid match.
    const auto match=[&](bool reverse) {
        std::vector<bool> used(b.contours().size(),false);
        for (const auto& x:a.contours()) {
            bool found=false;
            for (std::size_t j=0;j<b.contours().size();++j) {
                budget.take();
                if (used[j]) continue;
                const auto& y=b.contours()[j];
                if (cyclic_contour_equal(x,y,reverse,budget) || (!a.nonzero() && cyclic_contour_equal(x,y,!reverse,budget))) {
                    used[j]=true;found=true;break;
                }
            }
            if (!found) return false;
        }
        return true;
    };
    return match(false) || (a.nonzero() && match(true));
}
// A canonical input arc with a contour index and start/end graph vertices.
struct Arc {Curve p;std::size_t contour,first,last;};
// A certified simple contour represented by a contiguous arc range.
struct Contour {std::size_t begin,end;int orientation=0;bool forward=false,active=false,interior=false,exterior=false;};
// One operand with simple non-touching contours and its original fill rule.
struct Operand {std::vector<Arc> arcs;std::vector<Contour> contours;bool nonzero=false;};
// Bound the complete prepared operand, not just individual intersecting arcs.
[[nodiscard]] inline Box operand_bounds(const Operand& o) noexcept {
    Box box=bounds(o.arcs.front().p);
    for (const auto& arc:o.arcs) {const auto q=bounds(arc.p);box.l=std::min(box.l,q.l);box.r=std::max(box.r,q.r);box.t=std::min(box.t,q.t);box.b=std::max(box.b,q.b);}
    return box;
}
// Do not omit crossing endpoints in mixed-side operands. Require a global supporting plane.
[[nodiscard]] inline bool external_axis_contact(const Operand& a,const Operand& b) noexcept {
    if (a.arcs.empty() || b.arcs.empty()) return false;
    const auto x=operand_bounds(a),y=operand_bounds(b);
    return x.r==y.l || y.r==x.l || x.b==y.t || y.b==x.t;
}
// Use exact integer support predicates for dyadic-grid control hulls, never snapping.
using SupportPoint=std::pair<std::int64_t,std::int64_t>;
inline constexpr std::int64_t support_scale=1024;
static_assert(vector_coordinate_limit*support_scale<=205000000.0);
// Return an exact bounded lattice point or decline the certificate.
[[nodiscard]] inline std::optional<SupportPoint> support_point(VectorPoint p) noexcept {
    if (!valid_vector_point(p)) return {};
    const double x=p.x*support_scale,y=p.y*support_scale;
    if (std::trunc(x)!=x || std::trunc(y)!=y) return {};
    return SupportPoint{static_cast<std::int64_t>(x),static_cast<std::int64_t>(y)};
}
// Subtract two bounded support coordinates.
[[nodiscard]] inline SupportPoint support_sub(SupportPoint a,SupportPoint b) noexcept {return {a.first-b.first,a.second-b.second};}
// Exact determinant; absolute value is bounded by 2*(410000000)^2 < INT64_MAX.
[[nodiscard]] inline std::int64_t support_cross(SupportPoint a,SupportPoint b) noexcept {return a.first*b.second-a.second*b.first;}
// Collect controls and construct a counterclockwise convex hull by monotone chains.
[[nodiscard]] inline std::vector<SupportPoint> support_hull(const Operand& o) {
    std::vector<SupportPoint> points;points.reserve(4U*o.arcs.size());
    for (const auto& arc:o.arcs) for (const auto p:arc.p) {
        const auto q=support_point(p);if (!q) return {};points.push_back(*q);
    }
    std::sort(points.begin(),points.end());points.erase(std::unique(points.begin(),points.end()),points.end());
    if (points.size()<3) return {};
    std::vector<SupportPoint> hull;hull.reserve(points.size()*2U);
    // Remove non-left turns, including collinear interior vertices.
    const auto append=[&](SupportPoint p,std::size_t floor) {
        while (hull.size()>=floor+2U && support_cross(support_sub(hull.back(),hull[hull.size()-2U]),support_sub(p,hull.back()))<=0) hull.pop_back();
        hull.push_back(p);
    };
    for (auto p:points) append(p,0);
    const auto floor=hull.size()-1U;
    for (std::size_t i=points.size()-1U;i>0;--i) append(points[i-1U],floor);
    hull.pop_back();return hull.size()<3?std::vector<SupportPoint>{}:hull;
}
// Collect conservative exact coordinate intervals of arcs wholly on a support line.
// A curve lies in the convex hull of its controls; positive interval overlap is
// deliberately not certified, even if the actual traced sets might be disjoint.
[[nodiscard]] inline std::vector<std::pair<std::int64_t,std::int64_t>> support_intervals(
        const Operand& o,SupportPoint axis,std::int64_t plane) {
    std::vector<std::pair<std::int64_t,std::int64_t>> out;
    for (const auto& arc:o.arcs) {
        std::int64_t lo=std::numeric_limits<std::int64_t>::max(),hi=std::numeric_limits<std::int64_t>::min();
        bool all=true;
        for (const auto p:arc.p) {
            const auto q=support_point(p);
            if (!q || support_cross(axis,*q)!=plane) {all=false;break;}
            const auto x=axis.first!=0?q->first:q->second;
            lo=std::min(lo,x);hi=std::max(hi,x);
        }
        if (all) out.emplace_back(lo,hi);
    }
    std::sort(out.begin(),out.end());return out;
}
// Check interval intersections in sorted order; a single common point is safe.
[[nodiscard]] inline bool support_interiors_disjoint(const Operand& a,const Operand& b,
        SupportPoint axis,std::int64_t plane) {
    const auto x=support_intervals(a,axis,plane),y=support_intervals(b,axis,plane);
    std::size_t i=0,j=0;
    while (i<x.size() && j<y.size()) {
        if (std::max(x[i].first,y[j].first)<std::min(x[i].second,y[j].second)) return false;
        if (x[i].second<y[j].second) ++i;else ++j;
    }
    return true;
}
// Certify disjoint interiors, with at most isolated boundary contacts. For a
// nonconstant projection, positive Bernstein weights exclude interior points
// from the supporting line. Line arcs may meet only at isolated points.
// This optional certificate has a separate bounded work cap; failure falls back.
[[nodiscard]] inline bool exact_external_support(const Operand& a,const Operand& b) {
    if (a.arcs.empty() || b.arcs.empty()) return false;
    const auto ha=support_hull(a);if (ha.empty()) return false;
    const auto hb=support_hull(b);if (hb.empty()) return false;
    constexpr std::size_t cap=65536;
    std::size_t work=0;
    // Project one hull on a directed support axis.
    const auto interval=[](const std::vector<SupportPoint>& h,SupportPoint axis) {
        auto low=support_cross(axis,h.front()),high=low;
        for (const auto& p:h) {const auto v=support_cross(axis,p);low=std::min(low,v);high=std::max(high,v);}
        return std::pair{low,high};
    };
    for (const auto* h:{&ha,&hb}) for (std::size_t i=0;i<h->size();++i) {
        const auto axis=support_sub((*h)[(i+1U)%h->size()],(*h)[i]);
        if (ha.size()+hb.size()>cap-work) return false;
        work+=ha.size()+hb.size();
        const auto x=interval(ha,axis),y=interval(hb,axis);
        if (x.second<y.first || y.second<x.first) return true;
        if (x.second==y.first || y.second==x.first) {
            const auto plane=x.second==y.first?x.second:y.second;
            // Account for every control inspection before constructing the intervals.
            const auto arcs=a.arcs.size()+b.arcs.size();
            if (arcs>(cap-work)/4U) return false;
            work+=4U*arcs;
            if (support_interiors_disjoint(a,b,axis,plane)) return true;
        }
    }
    return false;
}
// Integral of x dy - y dx: three-point Gauss-Legendre is exact for degree five.
[[nodiscard]] inline double signed_area(const Curve& p,VectorPoint origin) noexcept {
    constexpr double q=0.38729833462074168852;
    return (5*cross(sub(value(p,.5-q),origin),derivative(p,.5-q))+8*cross(sub(value(p,.5),origin),derivative(p,.5))+5*cross(sub(value(p,.5+q),origin),derivative(p,.5+q)))/18;
}
// A chord contributes to winding using the half-open ray-crossing convention.
[[nodiscard]] inline int chord_winding(VectorPoint a,VectorPoint b,VectorPoint q) noexcept {
    if((a.y>q.y)==(b.y>q.y)) return 0;
    return q.x<a.x+(q.y-a.y)*(b.x-a.x)/(b.y-a.y)?(b.y>a.y?1:-1):0;
}
// Replace a cubic by its chord only when its hull cannot contain the query.
[[nodiscard]] inline int winding(const Curve& p,VectorPoint q,Budget& budget,unsigned depth=0) {
    budget.take();if(outside(bounds(p),q)) return chord_winding(p[0],p[3],q);
    if(depth>=48) throw std::invalid_argument("Curved Boolean membership is unresolved near a boundary");
    const auto [a,b]=split(p,.5);return winding(a,q,budget,depth+1)+winding(b,q,budget,depth+1);
}
// Evaluate the winding of one certified contour at a remote point.
[[nodiscard]] inline int contour_winding(const Operand& o,const Contour& c,VectorPoint q,Budget& budget) {
    int w=0;for(auto i=c.begin;i<c.end;++i) w+=winding(o.arcs[i].p,q,budget);return w;
}
// Interpret winding under the operand's fill rule.
[[nodiscard]] inline bool filled(bool nonzero,int w) noexcept {return nonzero?w!=0:w%2!=0;}
// Evaluate membership without using the renderer's polygon cache.
[[nodiscard]] inline bool contains(const Operand& o,VectorPoint q,Budget& budget) {
    int w=0;for(const auto& c:o.contours) w+=contour_winding(o,c,q,budget);return filled(o.nonzero,w);
}
// Test the geometric image of an exact straight cubic (defined below).
[[nodiscard]] inline bool straight_line_trace(const Curve& p) noexcept;
// Refine a nonmonotone cubic only through certified exact grid subdivisions.
// This accepts additional regular arcs without replacing them by polygonal chords.
inline void append_injective_arcs(const Curve& p,std::vector<Curve>& curves,Budget& budget,unsigned depth=0,std::size_t limit=segment_limit) {
    budget.take();
    if (equal(p[0],p[1]) && equal(p[0],p[2]) && equal(p[0],p[3])) return;
    if (monotone(p)) {
        if (curves.size()>=limit) throw std::length_error("Curved Boolean segment budget exceeded");
        curves.push_back(p);return;
    }
    // A stationary or out-of-order control sequence may still traverse a line
    // monotonically. Replace only this certified trace, not a curved arc.
    if (straight_line_trace(p)) {
        if (curves.size()>=limit) throw std::length_error("Curved Boolean segment budget exceeded");
        curves.push_back({p.front(),p.front(),p.back(),p.back()});return;
    }
    if (depth>=8U) throw std::invalid_argument("Curved Boolean arc is not certified injective");
    const auto parts=exact_half(p);
    if (!parts) throw std::invalid_argument("Curved Boolean arc cannot be subdivided exactly within grid budget");
    append_injective_arcs(parts->first,curves,budget,depth+1U,limit);
    append_injective_arcs(parts->second,curves,budget,depth+1U,limit);
}
// Exact weak support handles tangential joins that have no strict separator.
[[nodiscard]] inline bool weak_endpoint_support(const Curve& a,const Curve& b,VectorPoint vertex) noexcept;
// Adjacent arcs must have just one known common endpoint, not a closed two-edge loop.
[[nodiscard]] inline bool certified_adjacent(const Curve& a,const Curve& b) noexcept {
    return equal(a.back(),b.front()) && !equal(a.front(),b.back()) &&
        (adjacent(a,b) || weak_endpoint_support(a,b,a.back()));
}
// Prove simple, mutually non-touching input contours or reject unsupported geometry.
[[nodiscard]] inline Operand prepare(const VectorGeometry& geometry,std::size_t& vertices,Budget& budget,std::size_t limit=segment_limit) {
    if (limit<3U || limit>vector_node_limit) throw std::invalid_argument("Invalid curve preparation budget");
    Operand o;o.nonzero=geometry.nonzero();
    for(const auto& c:geometry.contours()) {
        if(!c.closed) throw std::invalid_argument("Curved Boolean requires closed contours");
        const auto begin=o.arcs.size();std::vector<Curve> curves;
        // Retain exact cubic controls or certified subdivisions; never flatten.
        const auto append=[&](const Curve& p) {append_injective_arcs(p,curves,budget,0,limit);};
        if(c.cubic) for(std::size_t i=1;i<c.nodes.size();i+=3) append({c.nodes[i-1],c.nodes[i],c.nodes[i+1],c.nodes[i+2]});
        else for(std::size_t i=1;i<c.nodes.size();++i) append(line(c.nodes[i-1],c.nodes[i]));
        if(!equal(c.nodes.back(),c.nodes.front())) append(line(c.nodes.back(),c.nodes.front()));
        if(curves.size()==2) {const auto [a,b]=split(curves[0],.5);const auto [d,e]=split(curves[1],.5);curves={a,b,d,e};}
        if(curves.size()<3 || curves.size()>limit-begin) throw std::invalid_argument("Unsupported curved Boolean contour size");
        const auto origin=curves.front().front();double area=0,extent=0;
        for(std::size_t i=0;i<curves.size();++i) {
            const auto& p=curves[i];if(!monotone(p)) throw std::invalid_argument("Curved Boolean arc is not certified injective");
            if(!certified_adjacent(p,curves[(i+1)%curves.size()])) throw std::invalid_argument("Curved Boolean adjacent arcs are not separated");
            area+=signed_area(p,origin);for(auto q:p) extent=std::max(extent,std::hypot(q.x-origin.x,q.y-origin.y));
            o.arcs.push_back({p,o.contours.size(),vertices+i,vertices+(i+1)%curves.size()});
        }
        if(std::abs(area)<=spatial_band*extent*static_cast<double>(curves.size())) throw std::invalid_argument("Curved Boolean orientation is unresolved");
        vertices+=curves.size();o.contours.push_back({begin,o.arcs.size(),area>0?1:-1,false,false});
    }
    // The pair predicate and cumulative work budget are shared by both scans.
    const auto certify_pair=[&](std::size_t i,std::size_t j) {
        budget.take();const auto& a=o.arcs[i];const auto& b=o.arcs[j];
        if(a.last==b.first || b.last==a.first) return;
        if(!hulls_separated(a.p,b.p) && !curves_separated(a.p,b.p,budget))
            throw std::invalid_argument("Curved Boolean input curves may self-intersect or touch");
    };
    if (o.arcs.size()<=segment_limit) {
        for (std::size_t i=0;i<o.arcs.size();++i) for (std::size_t j=i+1;j<o.arcs.size();++j) certify_pair(i,j);
    } else {
        // Large Knife-only certifications use the control-hull bounding boxes.
        // Sorting by the left endpoint excludes all later pairs once the
        // current right bound plus the existing clearance has been passed.
        struct SweepArc {std::size_t index;Box box;};
        std::vector<SweepArc> ordered;ordered.reserve(o.arcs.size());
        for (std::size_t i=0;i<o.arcs.size();++i) ordered.push_back({i,bounds(o.arcs[i].p)});
        std::sort(ordered.begin(),ordered.end(),
            // Stable coordinate order is sufficient; pair order has no semantic role.
            [](const SweepArc& a,const SweepArc& b){return a.box.l<b.box.l;});
        for (std::size_t i=0;i<ordered.size();++i) for (std::size_t j=i+1U;j<ordered.size();++j) {
            if (ordered[i].box.r+spatial_band<ordered[j].box.l) break;
            if (disjoint(ordered[i].box,ordered[j].box)) budget.take();
            else certify_pair(ordered[i].index,ordered[j].index);
        }
    }
    for(std::size_t i=0;i<o.contours.size();++i) {
        auto& c=o.contours[i];int w=0;const auto q=o.arcs[c.begin].p[0];
        for(std::size_t j=0;j<o.contours.size();++j) if(i!=j) w+=contour_winding(o,o.contours[j],q,budget);
        c.exterior=filled(o.nonzero,w);c.interior=filled(o.nonzero,w+c.orientation);
        c.active=c.exterior!=c.interior;c.forward=c.interior==(c.orientation>0);
    }
    return o;
}
// A numerically isolated transverse intersection and its contraction neighborhood.
struct Root {double t,u,r;VectorPoint p;};
// Solve the 2-by-2 Newton correction and bound its inverse row norms.
[[nodiscard]] inline bool correction(VectorPoint a,VectorPoint b,VectorPoint f,double& dt,double& du,double& norm) noexcept {
    const auto det=cross(a,b);const auto scale=std::hypot(a.x,a.y)*std::hypot(b.x,b.y);
    if(scale<=spatial_band || std::abs(det)<=1e-8*scale) return false;
    dt=cross(f,b)/det;du=cross(f,a)/det;
    norm=std::max(std::abs(b.x)+std::abs(b.y),std::abs(a.x)+std::abs(a.y))/std::abs(det);
    return std::isfinite(dt) && std::isfinite(du) && std::isfinite(norm);
}
// Certify a unique interior root with a local inverse-Jacobian contraction test.
[[nodiscard]] inline std::optional<Root> isolate(const Curve& a,const Curve& b,double t,double u) noexcept {
    double dt=0,du=0,norm=0;
    for(unsigned i=0;i<20;++i) {
        if(!correction(derivative(a,t),derivative(b,u),sub(value(a,t),value(b,u)),dt,du,norm)) return std::nullopt;
        t-=dt;u-=du;if(!(t>parameter_band && t<1-parameter_band && u>parameter_band && u<1-parameter_band)) return std::nullopt;
        if(std::max(std::abs(dt),std::abs(du))<1e-13) break;
    }
    const auto pa=value(a,t),pb=value(b,u);
    if(!correction(derivative(a,t),derivative(b,u),sub(pa,pb),dt,du,norm)) return std::nullopt;
    const double r=parameter_band;
    // The global second-derivative bound controls Jacobian variation in the root box.
    // Additional spatial clearance guards finite-precision residual evaluation.
    if(norm*(curvature_bound(a)+curvature_bound(b))*r>=.25 ||
       std::max(std::abs(dt),std::abs(du))+norm*spatial_band>=r*.25 ||
       std::hypot(pa.x-pb.x,pa.y-pb.y)>spatial_band) return std::nullopt;
    return Root{t,u,r,mix(pa,pb,.5)};
}
// A subdivision cell in both original parameter intervals.
struct Cell {Curve a,b;double t0,t1,u0,u1;unsigned depth;};
// Isolate all intersections by control-hull exclusion and bounded subdivision.
[[nodiscard]] inline std::vector<Root> roots(const Curve& a,const Curve& b,Budget& budget) {
    std::vector<Root> found;std::vector<Cell> stack{{a,b,0,1,0,1,0}};
    while(!stack.empty()) {
        budget.take();
        // Own the cell before removing its storage from the stack.
        const Cell c=stack.back();stack.pop_back();if(disjoint(bounds(c.a),bounds(c.b))) continue;
        // Every point of this cell lies in an already isolated unique-root neighborhood.
        const auto covered=[&](const Root& r){return c.t0>=r.t-r.r && c.t1<=r.t+r.r && c.u0>=r.u-r.r && c.u1<=r.u+r.r;};
        if(std::any_of(found.begin(),found.end(),covered)) continue;
        const double tw=c.t1-c.t0,uw=c.u1-c.u0;
        if(tw<=1e-4 && uw<=1e-4) {
            if(const auto r=isolate(a,b,std::midpoint(c.t0,c.t1),std::midpoint(c.u0,c.u1))) {
                // Root neighborhoods must be disjoint; reject numerically clustered roots.
                bool known=false;for(const auto& old:found) {
                    const double d=std::max(std::abs(old.t-r->t),std::abs(old.u-r->u));
                    if(d<parameter_band*.1) {known=true;break;}
                    if(d<2*parameter_band) throw std::invalid_argument("Curved Boolean intersections are too close");
                }
                if(!known) {if(found.size()>=9) throw std::invalid_argument("Curved Boolean intersection limit exceeded");found.push_back(*r);}
                if(std::any_of(found.begin(),found.end(),covered)) continue;
            }
        }
        if(c.depth>=64) throw std::invalid_argument("Curved Boolean contact, endpoint or intersection is unresolved");
        if(tw>=uw) {const auto [l,r]=split(c.a,.5);const double m=std::midpoint(c.t0,c.t1);
            stack.push_back({r,c.b,m,c.t1,c.u0,c.u1,c.depth+1});stack.push_back({l,c.b,c.t0,m,c.u0,c.u1,c.depth+1});}
        else {const auto [l,r]=split(c.b,.5);const double m=std::midpoint(c.u0,c.u1);
            stack.push_back({c.a,r,c.t0,c.t1,m,c.u1,c.depth+1});stack.push_back({c.a,l,c.t0,c.t1,c.u0,m,c.depth+1});}
    }
    return found;
}
// A split event on one source arc with a shared output vertex.
struct Cut {double t;std::size_t vertex;VectorPoint p;};
// A classified boundary fragment, oriented with the operand interior on its left.
struct Fragment {Curve p;std::size_t first,last;bool other_inside,second;};
// Split and classify each active input arc by the other operand's canonical winding.
inline void fragments(const Operand& o,const Operand& other,std::vector<std::vector<Cut>>& cuts,bool second,const std::vector<std::size_t>& shared,std::vector<Fragment>& result,Budget& budget,bool outside_other=false) {
    for(std::size_t i=0;i<o.arcs.size();++i) {
        const auto& a=o.arcs[i];const auto& c=o.contours[a.contour];
        if(!c.active || shared[a.contour]!=std::numeric_limits<std::size_t>::max()) continue;
        auto& list=cuts[i];list.push_back({0,a.first,a.p[0]});list.push_back({1,a.last,a.p[3]});
        // Sort by original curve parameter, independent of graph vertex allocation.
        std::sort(list.begin(),list.end(),[](const Cut& x,const Cut& y){return x.t<y.t;});
        for(std::size_t j=1;j<list.size();++j) {
            const auto x=list[j-1],y=list[j];if(y.t-x.t<=parameter_band) throw std::invalid_argument("Curved Boolean fragment is below parameter resolution");
            const bool inside=!outside_other && contains(other,value(a.p,std::midpoint(x.t,y.t)),budget);
            auto p=portion(a.p,x.t,y.t);p[0]=x.p;p[3]=y.p;
            if(result.size()>=vector_node_limit/3) throw std::length_error("Curved Boolean fragment budget exceeded");
            if(c.forward) result.push_back({p,x.vertex,y.vertex,inside,second});
            else {std::reverse(p.begin(),p.end());result.push_back({p,y.vertex,x.vertex,inside,second});}
        }
    }
}
// Select directed boundary fragments and traverse a degree-one-in/out graph.
inline void assemble(const std::vector<Fragment>& fragments,std::size_t vertices,PathBoolean op,bool swapped,std::vector<VectorContour>& output,std::size_t& nodes,
        const std::vector<std::size_t>* contacts=nullptr) {
    constexpr auto none=std::numeric_limits<std::size_t>::max();
    std::vector<Fragment> edges;std::vector<std::size_t> next(vertices,none),incoming(vertices,none);
    for(auto f:fragments) {
        const bool second=f.second!=swapped;
        const bool keep=op==PathBoolean::Union?!f.other_inside:op==PathBoolean::Intersection?f.other_inside:(second==f.other_inside);
        if(!keep) continue;
        if(op==PathBoolean::Difference && second) {std::reverse(f.p.begin(),f.p.end());std::swap(f.first,f.last);}
        if(next[f.first]!=none || incoming[f.last]!=none) throw std::invalid_argument("Curved Boolean boundary has ambiguous junctions");
        next[f.first]=edges.size();incoming[f.last]=edges.size();edges.push_back(f);
    }
    if (contacts) {
        // At a certified isolated contact, preserve complete original cycles.
        // Only a unique unmatched incoming/outgoing pair needs a cross-operand join.
        if (contacts->size()!=vertices) throw std::logic_error("Invalid contact graph");
        std::vector<std::size_t> needs_in(vertices,none),needs_out(vertices,none);
        for (std::size_t i=0;i<vertices;++i) {
            if ((next[i]==none)==(incoming[i]==none)) continue;
            const auto group=(*contacts)[i];
            if (group>=vertices) throw std::logic_error("Invalid contact representative");
            auto& slot=incoming[i]==none?needs_in[group]:needs_out[group];
            if (slot!=none) throw std::invalid_argument("Ambiguous contact boundary junction");
            slot=i;
        }
        for (std::size_t i=0;i<vertices;++i) {
            const auto from=needs_out[i],to=needs_in[i];
            if ((from==none)!=(to==none)) throw std::invalid_argument("Unbalanced contact boundary");
            if (from==none) continue;
            auto& edge=edges[incoming[from]];
            if (!equal(edge.p.back(),edges[next[to]].p.front())) throw std::logic_error("Nonidentical contact endpoints");
            edge.last=to;incoming[to]=incoming[from];incoming[from]=none;
        }
    }
    for(std::size_t i=0;i<vertices;++i) if((next[i]==none)!=(incoming[i]==none)) throw std::invalid_argument("Curved Boolean boundary is unbalanced");
    std::vector<bool> used(edges.size());
    for(std::size_t i=0;i<edges.size();++i) {
        if(used[i]) continue;
        VectorContour c{true,true,{edges[i].p[0]}};if(nodes>=vector_node_limit) throw std::length_error("Curved Boolean node budget exceeded");++nodes;
        auto k=i;do {
            if(used[k] || nodes>vector_node_limit-3) throw std::invalid_argument("Curved Boolean traversal or node budget failed");
            used[k]=true;const auto& e=edges[k];c.nodes.insert(c.nodes.end(),e.p.begin()+1,e.p.end());nodes+=3;k=next[e.last];
        } while(k!=i);
        if(!equal(c.nodes.front(),c.nodes.back()) || output.size()>=vector_contour_limit) throw std::invalid_argument("Curved Boolean contour did not close within budget");
        output.push_back(std::move(c));
    }
}
// Evaluate the Boolean result on either side of a coincident closed boundary.
[[nodiscard]] inline bool boolean_value(PathBoolean op,bool a,bool b) {
    switch(op) {
    case PathBoolean::Union:return a||b;
    case PathBoolean::Intersection:return a&&b;
    case PathBoolean::Difference:return a&&!b;
    case PathBoolean::Xor:return a!=b;
    }
    throw std::invalid_argument("Invalid curved Boolean operation");
}
// Match complete canonical contours only, after both operands passed simplicity checks.
// Such a contour cannot meet any nonmatching contour of either operand.
[[nodiscard]] inline std::pair<std::vector<std::size_t>,std::vector<std::size_t>> shared_contours(
    const VectorGeometry& a,const VectorGeometry& b,Budget& budget) {
    constexpr auto none=std::numeric_limits<std::size_t>::max();
    std::vector<std::size_t> first(a.contours().size(),none),second(b.contours().size(),none);
    for(std::size_t i=0;i<first.size();++i) for(std::size_t j=0;j<second.size();++j) {
        budget.take();if(second[j]!=none) continue;
        const auto& x=a.contours()[i];const auto& y=b.contours()[j];
        if(cyclic_contour_equal(x,y,false,budget) || cyclic_contour_equal(x,y,true,budget)) {
            first[i]=j;second[j]=i;break;
        }
    }
    return {std::move(first),std::move(second)};
}
// Emit a coincident contour once if and only if result membership changes across it.
// Orient it so the filled result lies on the left, as required by nonzero output.
inline void append_shared(const Operand& a,const Operand& b,const std::vector<std::size_t>& shared,
    PathBoolean op,std::vector<VectorContour>& output,std::size_t& nodes) {
    constexpr auto none=std::numeric_limits<std::size_t>::max();
    for(std::size_t i=0;i<shared.size();++i) {
        if(shared[i]==none) continue;
        const auto& x=a.contours[i];const auto& y=b.contours[shared[i]];
        const bool interior=boolean_value(op,x.interior,y.interior),exterior=boolean_value(op,x.exterior,y.exterior);
        if(interior==exterior) continue;
        const auto count=1U+3U*(x.end-x.begin);
        if(count>vector_node_limit-nodes || output.size()>=vector_contour_limit)
            throw std::length_error("Curved Boolean coincident contour budget exceeded");
        VectorContour c{true,true,{a.arcs[x.begin].p[0]}};c.nodes.reserve(count);
        for(auto k=x.begin;k<x.end;++k) {
            const auto& p=a.arcs[k].p;c.nodes.insert(c.nodes.end(),p.begin()+1,p.end());
        }
        if(interior!=(x.orientation>0)) std::reverse(c.nodes.begin(),c.nodes.end());
        nodes+=count;output.push_back(std::move(c));
    }
}
// A strict exact prefix on either orientation of a regular cubic.
// Return the two pieces in the original curve's direction.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> shared_prefix_split(Curve long_arc,Curve short_arc) noexcept {
    for (unsigned i=0;i<2U;++i) {
        for (unsigned j=0;j<2U;++j) {
            if (const auto rest=exact_prefix_remainder(long_arc,short_arc)) {
                auto first=short_arc,second=*rest;
                if (i) {std::reverse(first.begin(),first.end());std::reverse(second.begin(),second.end());std::swap(first,second);}
                return std::pair{first,second};
            }
            std::reverse(short_arc.begin(),short_arc.end());
        }
        std::reverse(long_arc.begin(),long_arc.end());
    }
    return {};
}
// Certify an axis-aligned monotone trace using only exact coordinate comparisons.
[[nodiscard]] inline bool axis_line_trace(const Curve& p) noexcept {
    return !equal(p.front(),p.back()) && axis_between(p.front(),p[1],p.back()) &&
        axis_between(p[1],p[2],p.back());
}
// Reduce a nonzero grid displacement to its signed primitive direction.
// The coordinate domain bounds all differences well below INT64_MAX.
[[nodiscard]] inline GridPoint primitive_direction(GridPoint a,GridPoint b) noexcept {
    const auto dx=b[0]-a[0],dy=b[1]-a[1];
    const auto d=std::gcd(dx,dy);
    return d?GridPoint{dx/d,dy/d}:GridPoint{};
}
// Multiply two bounded nonnegative grid differences exactly in two 64-bit limbs.
// Each difference is < 2^39. The middle sum therefore fits in 40 bits.
[[nodiscard]] inline std::array<std::uint64_t,2> grid_product(std::uint64_t a,std::uint64_t b) noexcept {
    constexpr std::uint64_t mask=0xffffffffULL;
    const auto low=(a&mask)*(b&mask);
    const auto middle=(a>>32U)*(b&mask)+(b>>32U)*(a&mask);
    const auto sum=low+(middle<<32U);
    return {(a>>32U)*(b>>32U)+(middle>>32U)+static_cast<std::uint64_t>(sum<low),sum};
}
// Certify the exact oriented line trace, including stationary interior tangents.
// The scalar Bernstein derivative is nonnegative iff d0,d2 >= 0 and either
// d1 >= 0 or d1^2 <= d0*d2. The endpoint displacement excludes an identically
// zero derivative, hence its integral is strictly increasing on every interval.
[[nodiscard]] inline bool grid_line_trace(const GridCurve& p) noexcept {
    const auto dir=primitive_direction(p.front(),p.back());
    if (dir==GridPoint{}) return false;
    const GridPoint reverse{-dir[0],-dir[1]};
    const std::size_t k=dir[0]!=0?0U:1U;
    std::array<std::int64_t,3> d{};
    for (std::size_t i=0;i<d.size();++i) {
        const auto step=primitive_direction(p[i],p[i+1U]);
        if (step!=GridPoint{} && step!=dir && step!=reverse) return false;
        d[i]=(p[i+1U][k]-p[i][k])*(dir[k]>0?1:-1);
    }
    if (d[0]<0 || d[2]<0) return false;
    if (d[1]>=0) return true;
    const auto n=static_cast<std::uint64_t>(-d[1]);
    return grid_product(n,n)<=grid_product(static_cast<std::uint64_t>(d[0]),static_cast<std::uint64_t>(d[2]));
}
// Accept an exact straight trace without rounding the coordinates.
[[nodiscard]] inline bool straight_line_trace(const Curve& p) noexcept {
    if (axis_line_trace(p)) return true;
    const auto g=grid_curve(p);return g && grid_line_trace(*g);
}
// An exact shared trace, including different parameterizations of a straight segment.
[[nodiscard]] inline bool shared_arc_equal(const Curve& a,Curve b) noexcept {
    if (equal_curve(a,b)) return true;
    if (((equal(a.front(),b.front()) && equal(a.back(),b.back())) ||
         (equal(a.front(),b.back()) && equal(a.back(),b.front()))) &&
        straight_line_trace(a) && straight_line_trace(b)) return true;
    std::reverse(b.begin(),b.end());return equal_curve(a,b);
}
// Split a positively overlapping Cartesian trace at an exact source endpoint.
// The two monotone cubics preserve the locus, not the original parameterization.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> axis_overlap_split(const Curve& p,const Curve& q) noexcept {
    if (!axis_line_trace(p) || !axis_line_trace(q)) return {};
    const bool vertical=p.front().x==p.back().x;
    if (vertical ? (q.front().x!=p.front().x || q.back().x!=p.front().x) :
                   (q.front().y!=p.front().y || q.back().y!=p.front().y)) return {};
    // Select the varying coordinate on the certified common axis.
    const auto coord=[vertical](VectorPoint v) noexcept {return vertical?v.y:v.x;};
    if (!(std::max(std::min(coord(p.front()),coord(p.back())),std::min(coord(q.front()),coord(q.back()))) <
          std::min(std::max(coord(p.front()),coord(p.back())),std::max(coord(q.front()),coord(q.back()))))) return {};
    for (const auto endpoint:{q.front(),q.back()}) {
        if (equal(endpoint,p.front()) || equal(endpoint,p.back()) || !axis_between(p.front(),endpoint,p.back())) continue;
        return std::pair{Curve{p.front(),p.front(),endpoint,endpoint},Curve{endpoint,endpoint,p.back(),p.back()}};
    }
    return {};
}
// Split collinear straight traces at an opposing exact endpoint.
// The Cartesian fast path also handles points outside the binary grid.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> straight_overlap_split(const Curve& p,const Curve& q) noexcept {
    if (const auto split=axis_overlap_split(p,q)) return split;
    if (axis_line_trace(p) && axis_line_trace(q)) return {};
    const auto a=grid_curve(p),b=grid_curve(q);
    if (!a || !b || !grid_line_trace(*a) || !grid_line_trace(*b)) return {};
    const auto dir=primitive_direction(a->front(),a->back());
    const GridPoint reverse{-dir[0],-dir[1]};
    const auto other=primitive_direction(b->front(),b->back());
    if (other!=dir && other!=reverse) return {};
    // Parallelism is insufficient: both traces must occupy the same support line.
    const auto offset=primitive_direction(a->front(),b->front());
    if (offset!=GridPoint{} && offset!=dir && offset!=reverse) return {};
    const std::size_t k=dir[0]!=0?0U:1U;
    const auto lo=std::min(a->front()[k],a->back()[k]),hi=std::max(a->front()[k],a->back()[k]);
    for (const auto i:{0U,3U}) {
        const auto v=(*b)[i][k];
        if (v<=lo || v>=hi) continue;
        const auto e=q[i];
        return std::pair{Curve{p.front(),p.front(),e,e},Curve{e,e,p.back(),p.back()}};
    }
    return {};
}
// Check endpoint equality before attempting rational arithmetic.
[[nodiscard]] inline bool shared_anchor(const Curve& a,const Curve& b) noexcept {
    return equal(a.front(),b.front()) || equal(a.front(),b.back()) || equal(a.back(),b.front()) || equal(a.back(),b.back());
}
// Power coefficients are exact integers; sums are bounded by 12 * 200000 * 2^20.
[[nodiscard]] inline GridCurve power_coefficients(const GridCurve& p) noexcept {
    GridCurve c{};
    for (std::size_t j=0;j<2U;++j) {
        c[0][j]=p[0][j];c[1][j]=3*(p[1][j]-p[0][j]);
        c[2][j]=3*(p[2][j]-2*p[1][j]+p[0][j]);
        c[3][j]=p[3][j]-3*p[2][j]+3*p[1][j]-p[0][j];
    }
    return c;
}
// Try bounded rational convergents of an approximate interior parameter.
// A proposal alone proves nothing: require an exact split and a matching arc.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> certified_overlap_split(
    const Curve& p,const Curve& q,long double t,VectorPoint endpoint) noexcept {
    if (!(t>0 && t<1)) return {};
    std::int64_t n0=0,n1=1,d0=1,d1=0;
    for (unsigned step=0;step<48U;++step) {
        const auto whole=std::floor(t);
        if (!(whole>=0 && whole<=rational_grid_limit)) break;
        const auto k=static_cast<std::int64_t>(whole);
        const auto n=k*n1+n0,d=k*d1+d0;
        if (d>rational_grid_limit || n>rational_grid_limit) break;
        if (const auto split=exact_grid_split(p,n,d);split && equal(split->first.back(),endpoint)) {
            for (const auto* part:{&split->first,&split->second}) {
                if (shared_arc_equal(*part,q) || shared_prefix_split(*part,q) || shared_prefix_split(q,*part)) return split;
            }
        }
        const auto rest=t-whole;
        if (!(rest>0)) break;
        n0=n1;n1=n;d0=d1;d1=d;t=1/rest;
    }
    return {};
}
// Discover an interior overlap of regular degree-two or degree-three arcs.
// For q(u)=p(a+b*u), leading coefficients scale by b^degree. The next
// coefficient proposes a. A rounded proposal cannot certify a false match.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> interior_shared_split(const Curve& p,const Curve& q) noexcept {
    const auto box=bounds(p);
    if (disjoint(box,bounds(q))) return {};
    const bool front=!equal(p.front(),q.front()) && !equal(p.back(),q.front()) && !outside(box,q.front());
    const bool back=!equal(p.front(),q.back()) && !equal(p.back(),q.back()) && !outside(box,q.back());
    if (!front && !back) return {};
    const auto pg=grid_curve(p),qg=grid_curve(q);if (!pg || !qg) return {};
    const auto pc=power_coefficients(*pg),qc=power_coefficients(*qg);
    constexpr GridPoint zero{};
    const unsigned degree=pc[3]!=zero?3U:pc[2]!=zero?2U:1U;
    if (degree==1U || (qc[3]!=zero?3U:qc[2]!=zero?2U:1U)!=degree) return {};
    const auto axis=std::abs(pc[degree][0])>=std::abs(pc[degree][1])?0U:1U;
    const auto pl=pc[degree][axis],ql=qc[degree][axis];
    if (!ql || (degree==2U && (pl<0)!=(ql<0))) return {};
    const auto gcd=std::gcd(pl,ql);
    const auto nr=exact_parameter_root(std::abs(ql/gcd),degree),dr=exact_parameter_root(std::abs(pl/gcd),degree);
    if (!nr || !dr) return {};
    const auto magnitude=static_cast<long double>(*nr)/static_cast<long double>(*dr);
    for (const int sign:{1,-1}) {
        if (degree==3U && (sign<0)!=((pl<0)!=(ql<0))) continue;
        const auto b=sign*magnitude;
        const auto factor=degree==3U?b*b:b;
        // Power coefficients are also within the exact conversion bound above.
        const auto a=(static_cast<long double>(qc[degree-1U][axis])/factor-static_cast<long double>(pc[degree-1U][axis]))/
            (static_cast<long double>(degree)*static_cast<long double>(pl));
        if (front) if (const auto pieces=certified_overlap_split(p,q,a,q.front())) return pieces;
        if (back) if (const auto pieces=certified_overlap_split(p,q,a+b,q.back())) return pieces;
    }
    return {};
}
// Replace one regular arc by two trace-equivalent pieces without changing contour membership.
inline void split_shared_arc(Operand& o,std::size_t index,const std::pair<Curve,Curve>& pieces) {
    if (o.arcs.size()>=segment_limit) throw std::length_error("Shared curve subdivision budget exceeded");
    const auto contour=o.arcs[index].contour;
    o.arcs[index].p=pieces.first;
    o.arcs.insert(o.arcs.begin()+static_cast<std::ptrdiff_t>(index+1U),{pieces.second,contour,0,0});
    ++o.contours[contour].end;
    for (std::size_t i=contour+1U;i<o.contours.size();++i) {++o.contours[i].begin;++o.contours[i].end;}
}
// Align provably identical subarcs, including interior overlaps and reversed traversal.
// Rational splits retain exact subcurve controls; Cartesian splits retain the exact line locus.
[[nodiscard]] inline bool align_shared_arcs(Operand& a,Operand& b,Budget& budget) {
    bool changed=true,found=false;
    while (changed) {
        changed=false;
        for (std::size_t i=0;i<a.arcs.size() && !changed;++i) {
            if (!a.contours[a.arcs[i].contour].active) continue;
            for (std::size_t j=0;j<b.arcs.size();++j) {
                budget.take();
                if (!b.contours[b.arcs[j].contour].active) continue;
                const auto& p=a.arcs[i].p;const auto& q=b.arcs[j].p;
                if (shared_anchor(p,q)) {
                    if (shared_arc_equal(p,q)) {found=true;continue;}
                    if (const auto pieces=shared_prefix_split(p,q)) {split_shared_arc(a,i,*pieces);changed=true;break;}
                    if (const auto pieces=shared_prefix_split(q,p)) {split_shared_arc(b,j,*pieces);changed=true;break;}
                }
                if (const auto pieces=straight_overlap_split(p,q)) {split_shared_arc(a,i,*pieces);changed=true;break;}
                if (const auto pieces=straight_overlap_split(q,p)) {split_shared_arc(b,j,*pieces);changed=true;break;}
                if (const auto pieces=interior_shared_split(p,q)) {split_shared_arc(a,i,*pieces);changed=true;break;}
                if (const auto pieces=interior_shared_split(q,p)) {split_shared_arc(b,j,*pieces);changed=true;break;}
            }
        }
    }
    return found;
}
// Rebuild endpoint identities after exact subdivisions.
inline void index_shared_arcs(Operand& o,std::size_t& vertices) {
    for (const auto& c:o.contours) {
        const auto count=c.end-c.begin;
        if (count>vector_node_limit-vertices) throw std::length_error("Shared curve vertex budget exceeded");
        for (std::size_t i=0;i<count;++i) {
            auto& arc=o.arcs[c.begin+i];arc.first=vertices+i;arc.last=vertices+(i+1U)%count;
        }
        vertices+=count;
    }
}
// Exact signed determinant on the bounded rational grid, defined below.
[[nodiscard]] inline int grid_cross_sign(GridPoint a,GridPoint b) noexcept;
// Full-grid supporting halfplanes for contacts below the coarse support grid.
// Only signs of exact bounded products are required, not their magnitude.
[[nodiscard]] inline bool grid_endpoint_support(const Curve& a,const Curve& b,VectorPoint vertex) noexcept {
    const auto av=grid_curve(a),bv=grid_curve(b),v=grid_curve(Curve{vertex,vertex,vertex,vertex});
    if (!av || !bv || !v) return false;
    GridCurve p=*av,q=*bv;
    for (std::size_t i=0;i<4U;++i) for (std::size_t k=0;k<2U;++k) {
        p[i][k]-=v->front()[k];q[i][k]-=v->front()[k];
    }
    for (const auto* set:{&p,&q}) for (const auto& axis:*set) {
        if (axis==GridPoint{}) continue;
        int al=0,ah=0,bl=0,bh=0;
        for (std::size_t i=0;i<4U;++i) {
            const int x=grid_cross_sign(axis,p[i]),y=grid_cross_sign(axis,q[i]);
            al=std::min(al,x);ah=std::max(ah,x);bl=std::min(bl,y);bh=std::max(bh,y);
        }
        if ((al<0 && ah==0 && bl==0 && bh>0) || (al==0 && ah>0 && bl<0 && bh==0)) return true;
        // If exactly one trace lies on the plane, all contacts of the other
        // must be known common endpoints. Positive interior Bernstein weights
        // exclude every other point of that other trace from the plane.
        if (al==0 && ah==0 && ((bl==0)!=(bh==0)) &&
            (grid_cross_sign(axis,q.front())!=0 || equal(b.front(),a.front()) || equal(b.front(),a.back())) &&
            (grid_cross_sign(axis,q.back())!=0 || equal(b.back(),a.front()) || equal(b.back(),a.back()))) return true;
        if (bl==0 && bh==0 && ((al==0)!=(ah==0)) &&
            (grid_cross_sign(axis,p.front())!=0 || equal(a.front(),b.front()) || equal(a.front(),b.back())) &&
            (grid_cross_sign(axis,p.back())!=0 || equal(a.back(),b.front()) || equal(a.back(),b.back()))) return true;
    }
    return false;
}
// Certify opposite closed supporting halfplanes at an exact common endpoint.
// A nonconstant Bernstein projection is strictly inside its halfplane for every
// interior parameter, even when the first derivative lies on the support line.
[[nodiscard]] inline bool weak_endpoint_support(const Curve& a,const Curve& b,VectorPoint vertex) noexcept {
    const auto v=support_point(vertex);if (!v) return grid_endpoint_support(a,b,vertex);
    std::array<SupportPoint,4> p{},q{};
    for (std::size_t i=0;i<4U;++i) {
        const auto x=support_point(a[i]),y=support_point(b[i]);if (!x || !y) return grid_endpoint_support(a,b,vertex);
        p[i]=support_sub(*x,*v);q[i]=support_sub(*y,*v);
    }
    // Any feasible separating direction has an extreme ray along a control vector.
    for (const auto* set:{&p,&q}) for (const auto& axis:*set) {
        if (axis.first==0 && axis.second==0) continue;
        std::int64_t al=0,ah=0,bl=0,bh=0;
        for (std::size_t i=0;i<4U;++i) {
            const auto x=support_cross(axis,p[i]),y=support_cross(axis,q[i]);
            al=std::min(al,x);ah=std::max(ah,x);bl=std::min(bl,y);bh=std::max(bh,y);
        }
        if ((al<0 && ah==0 && bl==0 && bh>0) || (al==0 && ah>0 && bl<0 && bh==0)) return true;
        // If exactly one arc is on the plane, the other meets it only at
        // its endpoints. Both possible contacts must already be known.
        if (al==0 && ah==0 && ((bl==0)!=(bh==0))) {
            if ((support_cross(axis,q.front())!=0 || equal(b.front(),a.front()) || equal(b.front(),a.back())) &&
                (support_cross(axis,q.back())!=0 || equal(b.back(),a.front()) || equal(b.back(),a.back()))) return true;
        }
        if (bl==0 && bh==0 && ((al==0)!=(ah==0))) {
            if ((support_cross(axis,p.front())!=0 || equal(a.front(),b.front()) || equal(a.front(),b.back())) &&
                (support_cross(axis,p.back())!=0 || equal(a.back(),b.front()) || equal(a.back(),b.back()))) return true;
        }
    }
    return false;
}
// Two grid-exact cubics with the same affine coordinate and a strict interior
// order in the transverse coordinate can meet only at corresponding endpoints.
[[nodiscard]] inline bool ordered_affine_graphs(const Curve& a,Curve b) noexcept {
    const auto p=grid_curve(a);if (!p) return false;
    for (std::size_t axis=0;axis<2U;++axis) {
        const auto step=(*p)[1][axis]-(*p)[0][axis];
        if (!step || (*p)[2][axis]-(*p)[1][axis]!=step || (*p)[3][axis]-(*p)[2][axis]!=step) continue;
        auto q=grid_curve(b);if (!q) return false;
        if ((*p)[0][axis]==(*q)[3][axis] && (*p)[3][axis]==(*q)[0][axis]) std::reverse(q->begin(),q->end());
        bool same=true;std::int64_t low=0,high=0;
        for (std::size_t i=0;i<4U;++i) {
            same=same && (*p)[i][axis]==(*q)[i][axis];
            const auto d=(*p)[i][1U-axis]-(*q)[i][1U-axis];low=std::min(low,d);high=std::max(high,d);
        }
        if (same && ((low==0 && high>0) || (high==0 && low<0))) return true;
    }
    return false;
}
// Compare exact signed grid products without overflowing a signed limb.
[[nodiscard]] inline int grid_cross_sign(GridPoint a,GridPoint b) noexcept {
    const bool neg1=(a[0]<0)!=(b[1]<0),neg2=(a[1]<0)!=(b[0]<0);
    const auto magnitude=[](std::int64_t x) noexcept {
        return static_cast<std::uint64_t>(x<0?-x:x);
    }; // Inputs are bounded grid differences, never INT64_MIN.
    const auto p=grid_product(magnitude(a[0]),magnitude(b[1]));
    const auto q=grid_product(magnitude(a[1]),magnitude(b[0]));
    const std::array<std::uint64_t,2> zero{};
    if (p==zero) return q==zero?0:(neg2?1:-1);
    if (q==zero) return neg1?-1:1;
    if (neg1!=neg2) return neg1?-1:1;
    return p==q?0:((p>q)!=neg1?1:-1);
}
// Prove that all controls occupy one straight line, including retraces with
// coincident endpoints. Axis-aligned input needs no grid representation.
[[nodiscard]] inline bool collinear_controls(const Curve& p) noexcept {
    bool vertical=true,horizontal=true;
    for (const auto& q:p) {vertical&=q.x==p.front().x;horizontal&=q.y==p.front().y;}
    if (vertical || horizontal) return true;
    const auto g=grid_curve(p);if (!g) return false;
    GridPoint axis{};
    for (std::size_t i=1;i<4U;++i) {
        const GridPoint d{(*g)[i][0]-g->front()[0],(*g)[i][1]-g->front()[1]};
        if (axis==GridPoint{}) axis=d;
        else if (grid_cross_sign(axis,d)!=0) return false;
    }
    return true;
}
// Aligned cubics with a common strictly monotone projected coordinate.
// Signed transverse differences are measured in one nonzero component.
struct ProjectedGraph {std::array<std::int64_t,4> difference;bool reversed;};
// Certify equal projection and weakly monotone projected controls. The
// nonconstant Bernstein derivative is strictly signed in the open interval,
// so any intersection must occur at equal aligned parameters.
[[nodiscard]] inline std::optional<ProjectedGraph> common_projected_graph(const Curve& a,const Curve& b) noexcept {
    const auto p=grid_curve(a),q=grid_curve(b);if (!p || !q) return {};
    for (bool reverse:{false,true}) {
        GridPoint axis{};std::array<GridPoint,4> d{};
        for (std::size_t i=0;i<4U;++i) {
            const auto v=(*q)[reverse?3U-i:i];
            d[i]={(*p)[i][0]-v[0],(*p)[i][1]-v[1]};
            if (axis==GridPoint{} && d[i]!=GridPoint{}) axis=d[i];
        }
        if (axis==GridPoint{}) continue;
        bool parallel=true;for (const auto& v:d) if (grid_cross_sign(axis,v)!=0) {parallel=false;break;}
        if (!parallel) continue;
        int direction=0;bool monotone=true;
        for (std::size_t i=1;i<4U;++i) {
            const GridPoint step{(*p)[i][0]-(*p)[i-1U][0],(*p)[i][1]-(*p)[i-1U][1]};
            const int sign=grid_cross_sign(axis,step);
            if (!sign) continue;
            if (direction && direction!=sign) {monotone=false;break;}
            direction=sign;
        }
        if (!monotone || !direction) continue;
        ProjectedGraph result{{},reverse};const std::size_t k=axis[0]!=0?0U:1U;
        for (std::size_t i=0;i<4U;++i) result.difference[i]=d[i][k];
        return result;
    }
    return {};
}
// A nonzero one-sided Bernstein difference excludes all interior equality.
[[nodiscard]] inline bool ordered_projected_graphs(const Curve& a,const Curve& b) noexcept {
    const auto g=common_projected_graph(a,b);if (!g) return false;
    const auto [low,high]=std::minmax_element(g->difference.begin(),g->difference.end());
    return (*low>=0 && *high>0) || (*high<=0 && *low<0);
}
// Prove that endpoint-sharing arcs have no other contact. Use exact support or
// bounded exact subdivisions; no approximate coordinates are merged.
[[nodiscard]] inline bool isolated_shared_endpoints(const Curve& a,const Curve& b,Budget& budget,unsigned depth=0) {
    budget.take();
    const unsigned contacts=static_cast<unsigned>(equal(a.front(),b.front()))+static_cast<unsigned>(equal(a.front(),b.back()))+
        static_cast<unsigned>(equal(a.back(),b.front()))+static_cast<unsigned>(equal(a.back(),b.back()));
    if (!contacts) return hulls_separated(a,b) || curves_separated(a,b,budget);
    if (supporting_axis_contact(a,b) || ordered_affine_graphs(a,b) || ordered_projected_graphs(a,b)) return true;
    if (contacts==1U && straight_line_trace(a) && straight_line_trace(b) &&
        !straight_overlap_split(a,b) && !straight_overlap_split(b,a) && !shared_arc_equal(a,b)) {
        // Both Cartesian traces are already certified; for mixed/diagonal cases
        // demand the common grid, so an unavailable overlap test cannot certify.
        if ((axis_line_trace(a) && axis_line_trace(b)) || (grid_curve(a) && grid_curve(b))) return true;
    }
    if (contacts==1U || contacts==2U) {
        auto p=a,q=b;
        if (equal(p.front(),q.front()) || equal(p.front(),q.back())) std::reverse(p.begin(),p.end());
        if (equal(p.back(),q.back())) std::reverse(q.begin(),q.end());
        if (weak_endpoint_support(p,q,p.back()) || (contacts==1U && adjacent(p,q))) return true;
    }
    if (contacts>2U || depth>=3U) return false;
    // Only exact subarcs are admitted to a certificate.
    const auto x=exact_half(a),y=exact_half(b);
    if (!x || !y) return false;
    return isolated_shared_endpoints(x->first,y->first,budget,depth+1U) && isolated_shared_endpoints(x->first,y->second,budget,depth+1U) &&
        isolated_shared_endpoints(x->second,y->first,budget,depth+1U) && isolated_shared_endpoints(x->second,y->second,budget,depth+1U);
}
// Return the filled side of an operation at a directed boundary, or no boundary.
[[nodiscard]] inline int shared_boundary_side(PathBoolean op,bool left_a,bool right_a,bool left_b,bool right_b) {
    const bool left=boolean_value(op,left_a,left_b),right=boolean_value(op,right_a,right_b);
    return left==right?0:left?1:-1;
}
// Reconstruct arrangements with verified complete or aligned rational shared arcs.
// An unengaged optional means no matching arc was discovered, not an empty result.
[[nodiscard]] inline std::optional<VectorGeometryPtr> materialize_shared_arcs(const Operand& first,const Operand& second,PathBoolean op,Budget& budget) {
    auto a=first,b=second;
    if (!align_shared_arcs(a,b,budget)) return {};
    constexpr auto none=std::numeric_limits<std::size_t>::max();
    std::vector<std::size_t> sa(a.arcs.size(),none),sb(b.arcs.size(),none);bool found=false;
    for (std::size_t i=0;i<a.arcs.size();++i) {
        if (!a.contours[a.arcs[i].contour].active) continue;
        for (std::size_t j=0;j<b.arcs.size();++j) {
            budget.take();
            if (!b.contours[b.arcs[j].contour].active || !shared_arc_equal(a.arcs[i].p,b.arcs[j].p)) continue;
            if (sa[i]!=none || sb[j]!=none) throw std::invalid_argument("Ambiguous coincident curve multiplicity");
            sa[i]=j;sb[j]=i;found=true;
        }
    }
    if (!found) return {};
    std::size_t vertices=0;index_shared_arcs(a,vertices);index_shared_arcs(b,vertices);
    std::vector<std::size_t> representative(vertices);std::iota(representative.begin(),representative.end(),0U);
    // Resolve a canonical endpoint representative with path compression.
    const auto root=[&](std::size_t id) {
        while (representative[id]!=id) {representative[id]=representative[representative[id]];id=representative[id];}
        return id;
    };
    // Merge only exactly coincident source endpoints, never near misses.
    const auto join=[&](std::size_t x,std::size_t y){representative[root(y)]=root(x);};
    std::vector<std::vector<Cut>> ca(a.arcs.size()),cb(b.arcs.size());
    for (std::size_t i=0;i<a.arcs.size();++i) for (std::size_t j=0;j<b.arcs.size();++j) {
        budget.take();const auto& x=a.arcs[i];const auto& y=b.arcs[j];
        if (!a.contours[x.contour].active || !b.contours[y.contour].active) continue;
        if (equal(x.p.front(),y.p.front())) join(x.first,y.first);
        if (equal(x.p.front(),y.p.back())) join(x.first,y.last);
        if (equal(x.p.back(),y.p.front())) join(x.last,y.first);
        if (equal(x.p.back(),y.p.back())) join(x.last,y.last);
        // Simplicity within each operand rules out another interior contact
        // on a shared arc with a different arc of the opposite operand.
        if (sa[i]!=none || sb[j]!=none) continue;
        if (hulls_separated(x.p,y.p)) continue;
        if (shared_anchor(x.p,y.p)) {
            if (!isolated_shared_endpoints(x.p,y.p,budget)) throw std::invalid_argument("Shared-curve endpoint topology is unresolved");
            continue;
        }
        for (const auto& r:roots(x.p,y.p,budget)) {
            if (vertices>=vector_node_limit) throw std::length_error("Shared curve vertex budget exceeded");
            ca[i].push_back({r.t,vertices,r.p});cb[j].push_back({r.u,vertices,r.p});++vertices;
        }
    }
    // Map original endpoint IDs; intersection IDs are already common to both operands.
    for (auto* operand:{&a,&b}) for (auto& arc:operand->arcs) {arc.first=root(arc.first);arc.last=root(arc.last);}
    // Build selected edges once; assemble with Union as the identity selector.
    std::vector<Fragment> selected;
    const auto append=[&](Curve p,std::size_t start,std::size_t end,int side) {
        if (!side) return;
        if (selected.size()>=vector_node_limit/3U) throw std::length_error("Shared curve fragment budget exceeded");
        if (side<0) {std::reverse(p.begin(),p.end());std::swap(start,end);}
        selected.push_back({p,start,end,false,false});
    };
    // Classify all unmatched fragments from their two adjacent face memberships.
    const auto unmatched=[&](const Operand& o,const Operand& other,std::vector<std::vector<Cut>>& cuts,const std::vector<std::size_t>& matches,bool is_second) {
        for (std::size_t i=0;i<o.arcs.size();++i) {
            const auto& arc=o.arcs[i];const auto& contour=o.contours[arc.contour];
            if (!contour.active || matches[i]!=none) continue;
            auto& list=cuts[i];list.push_back({0,arc.first,arc.p.front()});list.push_back({1,arc.last,arc.p.back()});
            // Sort split events by original parameter before classifying each open fragment.
            std::sort(list.begin(),list.end(),[](const Cut& x,const Cut& y){return x.t<y.t;});
            for (std::size_t k=1;k<list.size();++k) {
                const auto x=list[k-1U],y=list[k];
                if (y.t-x.t<=parameter_band) throw std::invalid_argument("Shared curve fragment below resolution");
                const bool inside=contains(other,value(arc.p,std::midpoint(x.t,y.t)),budget);
                const bool left=contour.forward,right=!left;
                const int side=is_second?shared_boundary_side(op,inside,inside,left,right):shared_boundary_side(op,left,right,inside,inside);
                auto p=portion(arc.p,x.t,y.t);p.front()=x.p;p.back()=y.p;
                append(p,x.vertex,y.vertex,side);
            }
        }
    };
    unmatched(a,b,ca,sa,false);unmatched(b,a,cb,sb,true);
    // Emit a coincident boundary at most once, using both contours' orientations.
    for (std::size_t i=0;i<a.arcs.size();++i) if (sa[i]!=none) {
        const auto& x=a.arcs[i];const auto& y=b.arcs[sa[i]];
        const bool same=equal(x.p.front(),y.p.front());
        const bool left_a=a.contours[x.contour].forward,left_b=b.contours[y.contour].forward==same;
        append(x.p,x.first,x.last,shared_boundary_side(op,left_a,!left_a,left_b,!left_b));
    }
    std::vector<VectorContour> output;std::size_t nodes=0;
    assemble(selected,vertices,PathBoolean::Union,false,output,nodes);
    return output.empty()?VectorGeometryPtr{}:make_vector_geometry(std::move(output),true);
}
// Propose a rational parameter by monotone chord projection, then certify it
// with exact grid subdivision and full two-dimensional endpoint equality.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> rational_endpoint_split(
    const Curve& p,VectorPoint endpoint) noexcept {
    if (equal(p.front(),endpoint) || equal(p.back(),endpoint) || outside(bounds(p),endpoint) ||
        !valid_vector_point(endpoint)) return {};
    constexpr double scale=rational_grid_limit;
    const double ex=endpoint.x*scale,ey=endpoint.y*scale;
    if (std::trunc(ex)!=ex || std::trunc(ey)!=ey) return {};
    const auto grid=grid_curve(p);if (!grid) return {};
    const GridPoint e{static_cast<std::int64_t>(ex),static_cast<std::int64_t>(ey)};
    // A linear coordinate determines the unique rational parameter exactly.
    for (std::size_t j=0;j<2U;++j) {
        const auto step=(*grid)[1][j]-(*grid)[0][j];
        if (!step || (*grid)[2][j]-(*grid)[1][j]!=step || (*grid)[3][j]-(*grid)[2][j]!=step) continue;
        auto n=e[j]-(*grid)[0][j],d=(*grid)[3][j]-(*grid)[0][j];
        if (d<0) {n=-n;d=-d;}
        if (n<=0 || n>=d) return {};
        const auto divisor=std::gcd(n,d);n/=divisor;d/=divisor;
        const auto pieces=exact_grid_split(p,n,d);
        return pieces && equal(pieces->first.back(),endpoint)?pieces:std::nullopt;
    }
    // An exact chord half-plane excludes off-curve endpoints without iteration.
    // This also rejects points off a straight arc on the support grid.
    const auto a=support_point(p[0]),b=support_point(p[3]),c1=support_point(p[1]),c2=support_point(p[2]),q=support_point(endpoint);
    if (a && b && c1 && c2 && q) {
        const auto dir=support_sub(*b,*a);
        const auto u=support_cross(dir,support_sub(*c1,*a)),v=support_cross(dir,support_sub(*c2,*a)),w=support_cross(dir,support_sub(*q,*a));
        if ((u>=0 && v>=0 && w<0) || (u<=0 && v<=0 && w>0)) return {};
    }
    const long double dx=static_cast<long double>(p.back().x)-p.front().x;
    const long double dy=static_cast<long double>(p.back().y)-p.front().y;
    // Project relative to the first anchor; floating point only proposes a root.
    const auto project=[&](VectorPoint v) noexcept {
        return (static_cast<long double>(v.x)-p.front().x)*dx+(static_cast<long double>(v.y)-p.front().y)*dy;
    };
    const std::array<long double,4> c{0,project(p[1]),project(p[2]),project(p[3])};
    const auto target=project(endpoint);
    if (!(target>0 && target<c[3] && c[0]<=c[1] && c[1]<=c[2] && c[2]<=c[3])) return {};
    long double lo=0,hi=1;
    for (unsigned i=0;i<56U;++i) {
        const auto t=std::midpoint(lo,hi),u=1-t;
        const auto value=3*u*u*t*c[1]+3*u*t*t*c[2]+t*t*t*c[3];
        if (value<target) lo=t;else hi=t;
    }
    auto t=std::midpoint(lo,hi);
    std::int64_t n0=0,n1=1,d0=1,d1=0;
    // Test only bounded continued-fraction convergents; no rounded split is accepted.
    for (unsigned step=0;step<48U;++step) {
        const auto whole=std::floor(t);
        if (!(whole>=0 && whole<=rational_grid_limit)) break;
        const auto k=static_cast<std::int64_t>(whole);
        const auto n=k*n1+n0,d=k*d1+d0;
        if (d>rational_grid_limit || n>rational_grid_limit) break;
        if (const auto pieces=exact_grid_split(p,n,d);pieces && equal(pieces->first.back(),endpoint)) return pieces;
        const auto rest=t-whole;
        if (!(rest>0)) break;
        n0=n1;n1=n;d0=d1;d1=d;t=1/rest;
    }
    return {};
}
// Check either endpoint of the second arc for a certified interior contact.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> endpoint_contact_split(const Curve& p,const Curve& q) noexcept {
    if (auto pieces=rational_endpoint_split(p,q.front())) return pieces;
    return rational_endpoint_split(p,q.back());
}
// Preserve both original arc directions when publishing a certified common split.
using ContactSplits=std::pair<std::pair<Curve,Curve>,std::pair<Curve,Curve>>;
// Propose stationary contacts in the overlap of two different affine coordinate
// intervals. The proposal is floating point; acceptance requires exact grid splits.
[[nodiscard]] inline std::optional<ContactSplits> unequal_interval_contact(const Curve& p,const Curve& q) noexcept {
    for (std::size_t axis=0;axis<2U;++axis) {
        // Read a common Cartesian coordinate in each original parameterization.
        const auto coord=[axis](VectorPoint v) noexcept {return axis==0U?v.x:v.y;};
        // Test an exactly affine, nonconstant coordinate on the certified grid.
        const auto linear=[&](const Curve& c) noexcept {
            const auto step=coord(c[1])-coord(c[0]);
            return step!=0 && coord(c[2])-coord(c[1])==step && coord(c[3])-coord(c[2])==step;
        };
        if (!linear(p) || !linear(q)) continue;
        const long double p0=coord(p.front()),p1=coord(p.back()),q0=coord(q.front()),q1=coord(q.back());
        const auto lo=std::max(std::min(p0,p1),std::min(q0,q1)),hi=std::min(std::max(p0,p1),std::max(q0,q1));
        if (!(lo<hi) || (std::min(p0,p1)==std::min(q0,q1) && std::max(p0,p1)==std::max(q0,q1))) continue;
        if (!grid_curve(p) || !grid_curve(q)) continue;
        const auto dp=p1-p0,dq=q1-q0;
        // Derivative of the transverse coordinate with respect to the common axis.
        const auto slope=[axis](const Curve& c,long double t,long double dx) noexcept {
            // Promote before subtraction; exact binary grid controls are retained.
            const auto ordinate=[axis](VectorPoint v) noexcept -> long double {return axis==0U?v.y:v.x;};
            const auto a=ordinate(c[1])-ordinate(c[0]),b=ordinate(c[2])-ordinate(c[1]),d=ordinate(c[3])-ordinate(c[2]);
            const auto u=1-t;
            return 3*(u*u*a+2*u*t*b+t*t*d)/dx;
        };
        // The derivative difference is quadratic in the normalized overlap coordinate.
        const auto difference=[&](long double z) noexcept {
            const auto x=lo+(hi-lo)*z;
            return slope(p,(x-p0)/dp,dp)-slope(q,(x-q0)/dq,dq);
        };
        const auto C=difference(0),mid=difference(0.5L),end=difference(1);
        const auto A=2*(end+C-2*mid),B=end-C-A;
        // Reconstruct a bounded rational parameter on p, then independently solve q
        // at the exact shared vertex. No approximate split can enter the arrangement.
        const auto certify=[&](long double z) noexcept -> std::optional<ContactSplits> {
            if (!(z>0 && z<1)) return {};
            auto t=(lo+(hi-lo)*z-p0)/dp;
            if (!(t>0 && t<1)) return {};
            std::int64_t n0=0,n1=1,d0=1,d1=0;
            for (unsigned i=0;i<48U;++i) {
                const auto whole=std::floor(t);
                if (!(whole>=0 && whole<=rational_grid_limit)) break;
                const auto k=static_cast<std::int64_t>(whole),n=k*n1+n0,den=k*d1+d0;
                if (den>rational_grid_limit || n>rational_grid_limit) break;
                if (const auto first=exact_grid_split(p,n,den)) {
                    const auto vertex=first->first.back();
                    const auto second=rational_endpoint_split(q,vertex);
                    if (second && equal(vertex,second->first.back())) return ContactSplits{*first,*second};
                }
                const auto rest=t-whole;if (!(rest>0)) break;
                n0=n1;n1=n;d0=d1;d1=den;t=1/rest;
            }
            return {};
        };
        if (A==0) {
            if (B!=0) if (auto result=certify(-C/B)) return result;
        } else {
            const auto disc=B*B-4*A*C;
            if (disc>=0) {
                const auto h=-0.5L*(B+std::copysign(std::sqrt(disc),B));
                if (h!=0) {
                    if (auto result=certify(h/A)) return result;
                    if (auto result=certify(C/h)) return result;
                }
            }
            // A rounded double root may have a slightly negative discriminant.
            if (auto result=certify(-B/(2*A))) return result;
        }
    }
    return {};
}
// Propose stationary or sign-changing scalar cubic roots. Every returned split
// must pass the caller's independent exact coordinate predicate. This is not a
// root-completeness certificate: subsequent isolation still proves separation.
template<class Certify>
[[nodiscard]] inline std::optional<ContactSplits> propose_scalar_contacts(const std::array<long double,4>& d,Certify&& certify) noexcept {
    const auto e0=d[1]-d[0],e1=d[2]-d[1],e2=d[3]-d[2];
    const long double A=e0-2*e1+e2,B=2*(e1-e0),C=e0;
    std::array<long double,4> partition{0,1,1,1};std::size_t size=2;
    // At most two distinct derivative roots can partition a cubic.
    const auto add=[&](long double t) noexcept {
        if (t>0 && t<1 && size<partition.size()) partition[size++]=t;
    };
    if (A==0) {if (B!=0) add(-C/B);}
    else {
        const auto disc=B*B-4*A*C;
        if (disc>0) {
            const auto h=-0.5L*(B+std::copysign(std::sqrt(disc),B));
            if (h!=0) {add(h/A);add(C/h);}
        } else add(-B/(2*A));
    }
    std::sort(partition.begin(),partition.end());
    // De Casteljau evaluation supplies root proposals, never a topology predicate.
    const auto evaluate=[&](long double t) noexcept {
        const auto x=std::lerp(d[0],d[1],t);
        const auto y=std::lerp(d[1],d[2],t);
        const auto z=std::lerp(d[2],d[3],t);
        return std::lerp(std::lerp(x,y,t),std::lerp(y,z,t),t);
    };
    for (std::size_t i=1;i+1U<size;++i) if (auto result=certify(partition[i])) return result;
    for (std::size_t i=1;i<size;++i) {
        auto l=partition[i-1U],r=partition[i];const auto left=evaluate(l),right=evaluate(r);
        if (left==0 || right==0 || std::signbit(left)==std::signbit(right)) continue;
        for (unsigned j=0;j<64U;++j) {
            const auto mid=std::midpoint(l,r);if (mid==l || mid==r) break;
            const auto f=evaluate(mid);if (f==0) {l=r=mid;break;}
            if (std::signbit(f)==std::signbit(left)) l=mid;else r=mid;
        }
        if (auto result=certify(std::midpoint(l,r))) return result;
    }
    return {};
}
// Propose all isolated roots of the scalar transverse cubic, including stationary
// contacts. Only an exact rational subdivision with a shared vertex is accepted.
[[nodiscard]] inline std::optional<ContactSplits> projected_contact_split(const Curve& p,const Curve& q) noexcept {
    const auto g=common_projected_graph(p,q);if (!g) return {};
    const auto& d=g->difference;const auto [low,high]=std::minmax_element(d.begin(),d.end());
    if (*low>=0 || *high<=0) return {};
    // Recover bounded rational candidates from a numerical root proposal.
    const auto certify=[&](long double t) noexcept -> std::optional<ContactSplits> {
        if (!(t>0 && t<1)) return {};
        std::int64_t n0=0,n1=1,d0=1,d1=0;
        for (unsigned i=0;i<48U;++i) {
            const auto whole=std::floor(t);if (!(whole>=0 && whole<=rational_grid_limit)) break;
            const auto k=static_cast<std::int64_t>(whole),n=k*n1+n0,den=k*d1+d0;
            if (den>rational_grid_limit || n>rational_grid_limit) break;
            if (n>0 && n<den) {
                const auto a=exact_grid_split(p,n,den),b=exact_grid_split(q,g->reversed?den-n:n,den);
                if (a && b && equal(a->first.back(),b->first.back())) return ContactSplits{*a,*b};
            }
            const auto rest=t-whole;if (!(rest>0)) break;
            n0=n1;n1=n;d0=d1;d1=den;t=1/rest;
        }
        return {};
    };
    std::array<long double,4> proposal{};
    for (std::size_t i=0;i<4U;++i) proposal[i]=static_cast<long double>(d[i]);
    return propose_scalar_contacts(proposal,certify);
}
// A straight trace and a cubic need not share an affine parameterization.
// Propose a root of det(line direction, cubic(t)-line origin); accept only
// exact grid subdivision and an exact interior point on the finite line trace.
[[nodiscard]] inline std::optional<ContactSplits> line_curve_contact(const Curve& p,const Curve& q) noexcept {
    if (!straight_line_trace(q) || straight_line_trace(p)) return {};
    const auto a=grid_curve(p),b=grid_curve(q);if (!a || !b) return {};
    const auto axis=primitive_direction(b->front(),b->back());if (axis==GridPoint{}) return {};
    std::array<long double,4> d{};int lo=0,hi=0;
    for (std::size_t i=0;i<4U;++i) {
        const GridPoint v{(*a)[i][0]-b->front()[0],(*a)[i][1]-b->front()[1]};
        const int sign=grid_cross_sign(axis,v);lo=std::min(lo,sign);hi=std::max(hi,sign);
        // Only a numerical proposal; signed 80-bit determinants may be rounded.
        d[i]=static_cast<long double>(axis[0])*static_cast<long double>(v[1])-
            static_cast<long double>(axis[1])*static_cast<long double>(v[0]);
        if (!sign) d[i]=0;
    }
    if (lo>=0 || hi<=0) return {};
    // Recover exact bounded rational candidates from the scalar root proposal.
    const auto certify=[&](long double t) noexcept -> std::optional<ContactSplits> {
        if (!(t>0 && t<1)) return {};
        std::int64_t n0=0,n1=1,d0=1,d1=0;
        for (unsigned i=0;i<48U;++i) {
            const auto whole=std::floor(t);if (!(whole>=0 && whole<=rational_grid_limit)) break;
            const auto k=static_cast<std::int64_t>(whole),n=k*n1+n0,den=k*d1+d0;
            if (den>rational_grid_limit || n>rational_grid_limit) break;
            if (const auto parts=exact_grid_split(p,n,den)) {
                const auto e=parts->first.back();const auto eg=grid_curve(Curve{e,e,e,e});
                if (eg && primitive_direction(b->front(),eg->front())==axis && primitive_direction(eg->front(),b->back())==axis) {
                    const std::pair<Curve,Curve> line_parts{{q.front(),q.front(),e,e},{e,e,q.back(),q.back()}};
                    return ContactSplits{*parts,line_parts};
                }
            }
            const auto rest=t-whole;if (!(rest>0)) break;
            n0=n1;n1=n;d0=d1;d1=den;t=1/rest;
        }
        return {};
    };
    return propose_scalar_contacts(d,certify);
}
// Find an interior stationary contact when both cubics share a linear coordinate.
// Floating roots only propose parameters; exact grid splits certify the vertex.
[[nodiscard]] inline std::optional<ContactSplits> interior_contact_split(const Curve& p,const Curve& q) noexcept {
    for (std::size_t axis=0;axis<2U;++axis) {
        // Read a Cartesian coordinate without changing the source frame.
        const auto coord=[axis](VectorPoint v) noexcept {return axis==0U?v.x:v.y;};
        const double step=coord(p[1])-coord(p[0]);
        if (step==0 || coord(p[2])-coord(p[1])!=step || coord(p[3])-coord(p[2])!=step) continue;
        const bool reversed=coord(p[0])==coord(q[3]) && coord(p[3])==coord(q[0]);
        auto aligned=q;if (reversed) std::reverse(aligned.begin(),aligned.end());
        bool same=true;
        for (std::size_t i=0;i<4U;++i) same=same && coord(p[i])==coord(aligned[i]);
        if (!same) continue;
        const auto a=grid_curve(p),b=grid_curve(aligned);if (!a || !b) continue;
        std::array<std::int64_t,4> d{};
        for (std::size_t i=0;i<4U;++i) d[i]=(*a)[i][1U-axis]-(*b)[i][1U-axis];
        // Strictly one-sided Bernstein coefficients exclude interior equality.
        const auto [low,high]=std::minmax_element(d.begin(),d.end());
        if (*low>=0 || *high<=0) continue;
        const auto e0=d[1]-d[0],e1=d[2]-d[1],e2=d[3]-d[2];
        // Grid differences and the quadratic derivative coefficients fit int64.
        const auto aa=e0-2*e1+e2,bb=2*(e1-e0),cc=e0;
        // Check a bounded rational convergent against both original cubics.
        const auto certify=[&](long double t) noexcept -> std::optional<ContactSplits> {
            if (!(t>0 && t<1)) return {};
            std::int64_t n0=0,n1=1,d0=1,d1=0;
            for (unsigned i=0;i<48U;++i) {
                const auto whole=std::floor(t);
                if (!(whole>=0 && whole<=rational_grid_limit)) break;
                const auto k=static_cast<std::int64_t>(whole);
                const auto n=k*n1+n0,den=k*d1+d0;
                if (den>rational_grid_limit || n>rational_grid_limit) break;
                if (n>0 && n<den) {
                    const auto first=exact_grid_split(p,n,den);
                    if (first) {
                        const auto second=exact_grid_split(q,reversed?den-n:n,den);
                        if (second && equal(first->first.back(),second->first.back())) return ContactSplits{*first,*second};
                    }
                }
                const auto rest=t-whole;if (!(rest>0)) break;
                n0=n1;n1=n;d0=d1;d1=den;t=1/rest;
            }
            return {};
        };
        if (!aa) {
            if (bb) if (auto result=certify(-static_cast<long double>(cc)/static_cast<long double>(bb))) return result;
        } else {
            // Explicit exact conversions on the bounded grid, including MSVC binary64.
            const long double A=static_cast<long double>(aa),B=static_cast<long double>(bb),C=static_cast<long double>(cc);
            const long double discriminant=B*B-4*A*C;
            if (discriminant>=0) {
                const auto h=-0.5L*(B+std::copysign(std::sqrt(discriminant),B));
                if (h!=0) {
                    if (auto result=certify(h/A)) return result;
                    if (auto result=certify(C/h)) return result;
                }
            }
            // A rounded double root may have a slightly negative discriminant.
            if (auto result=certify(-B/(2*A))) return result;
        }
    }
    if (auto result=unequal_interval_contact(p,q)) return result;
    if (auto result=projected_contact_split(p,q)) return result;
    if (auto result=line_curve_contact(p,q)) return result;
    if (auto result=line_curve_contact(q,p)) return ContactSplits{result->second,result->first};
    return {};
}
// Align exact midpoint and rational endpoint contacts without snapping.
// A split is only a contact candidate; subsequent isolation proves topology.
inline bool align_contact_points(Operand& a,Operand& b,Budget& budget) {
    bool any=false,changed=true;
    while (changed) {
        changed=false;
        for (std::size_t i=0;i<a.arcs.size() && !changed;++i) {
            if (!a.contours[a.arcs[i].contour].active) continue;
            for (std::size_t j=0;j<b.arcs.size();++j) {
                budget.take();
                if (!b.contours[b.arcs[j].contour].active) continue;
                const auto& p=a.arcs[i].p;const auto& q=b.arcs[j].p;
                if (disjoint(bounds(p),bounds(q))) continue;
                if (shared_anchor(p,q)) any=true;
                const auto x=exact_half(p),y=exact_half(q);
                const bool split_p=x && (equal(x->first.back(),q.front()) || equal(x->first.back(),q.back()) ||
                    (y && equal(x->first.back(),y->first.back())));
                const bool split_q=y && (equal(y->first.back(),p.front()) || equal(y->first.back(),p.back()) ||
                    (x && equal(y->first.back(),x->first.back())));
                if (split_p || split_q) {
                    if (split_p) split_shared_arc(a,i,*x);
                    if (split_q) split_shared_arc(b,j,*y);
                } else if (const auto pieces=endpoint_contact_split(p,q)) {
                    split_shared_arc(a,i,*pieces);
                } else if (const auto pieces=endpoint_contact_split(q,p)) {
                    split_shared_arc(b,j,*pieces);
                } else if (const auto both=interior_contact_split(p,q)) {
                    split_shared_arc(a,i,both->first);split_shared_arc(b,j,both->second);
                } else continue;
                any=changed=true;break;
            }
        }
    }
    return any;
}
// Keep the fast exact endpoint/midpoint lookup. Otherwise check bounded arc
// pairs for rational endpoint contacts before copying or aligning operands.
[[nodiscard]] inline bool contact_candidate(const Operand& a,const Operand& b,Budget& budget) {
    using Key=std::pair<double,double>;
    std::vector<Key> keys;keys.reserve(2U*a.arcs.size());
    for (const auto& arc:a.arcs) if (a.contours[arc.contour].active) {
        keys.emplace_back(arc.p.front().x,arc.p.front().y);
        if (const auto halves=exact_half(arc.p)) keys.emplace_back(halves->first.back().x,halves->first.back().y);
    }
    std::sort(keys.begin(),keys.end());
    // Search only exact coordinates, not nearby numerical roots.
    const auto has=[&](VectorPoint p){return std::binary_search(keys.begin(),keys.end(),Key{p.x,p.y});};
    for (const auto& arc:b.arcs) if (b.contours[arc.contour].active) {
        if (has(arc.p.front())) return true;
        if (const auto halves=exact_half(arc.p);halves && has(halves->first.back())) return true;
    }
    for (const auto& x:a.arcs) if (a.contours[x.contour].active) {
        for (const auto& y:b.arcs) {
            budget.take();
            if (!b.contours[y.contour].active || disjoint(bounds(x.p),bounds(y.p))) continue;
            if (endpoint_contact_split(x.p,y.p) || endpoint_contact_split(y.p,x.p) || interior_contact_split(x.p,y.p)) return true;
        }
    }
    return false;
}
// Reconstruct simple operands with isolated endpoint contacts and other transverse
// roots. Separate touching cycles are retained; only unbalanced vertices are joined.
// A missing optional means the ordinary analytic path should be used instead.
[[nodiscard]] inline std::optional<VectorGeometryPtr> materialize_contacts(const Operand& first,const Operand& second,PathBoolean op,Budget& budget) {
    if (!contact_candidate(first,second,budget)) return {};
    auto a=first,b=second;
    if (!align_contact_points(a,b,budget)) return {};
    std::size_t vertices=0;index_shared_arcs(a,vertices);index_shared_arcs(b,vertices);
    std::vector<std::size_t> representatives(vertices);std::iota(representatives.begin(),representatives.end(),0U);
    // Resolve only exact endpoint equivalence classes.
    const auto root=[&](std::size_t i) {while (representatives[i]!=i) {representatives[i]=representatives[representatives[i]];i=representatives[i];}return i;};
    const auto merge=[&](std::size_t i,std::size_t j) {representatives[root(j)]=root(i);}; // Merge a certified identical point.
    std::vector<std::vector<Cut>> ca(a.arcs.size()),cb(b.arcs.size());
    for (std::size_t i=0;i<a.arcs.size();++i) for (std::size_t j=0;j<b.arcs.size();++j) {
        budget.take();const auto& x=a.arcs[i];const auto& y=b.arcs[j];
        if (!a.contours[x.contour].active || !b.contours[y.contour].active || hulls_separated(x.p,y.p)) continue;
        if (shared_arc_equal(x.p,y.p)) throw std::invalid_argument("Coincident contact subarc requires shared-edge arrangement");
        if (shared_anchor(x.p,y.p)) {
            if (!isolated_shared_endpoints(x.p,y.p,budget)) throw std::invalid_argument("Curved endpoint contact is unresolved");
            if (equal(x.p.front(),y.p.front())) merge(x.first,y.first);
            if (equal(x.p.front(),y.p.back())) merge(x.first,y.last);
            if (equal(x.p.back(),y.p.front())) merge(x.last,y.first);
            if (equal(x.p.back(),y.p.back())) merge(x.last,y.last);
            continue;
        }
        for (const auto& r:roots(x.p,y.p,budget)) {
            if (vertices>=vector_node_limit) throw std::length_error("Curved contact vertex budget exceeded");
            ca[i].push_back({r.t,vertices,r.p});cb[j].push_back({r.u,vertices,r.p});representatives.push_back(vertices++);
        }
    }
    for (auto& i:representatives) i=root(i);
    constexpr auto none=std::numeric_limits<std::size_t>::max();
    const std::vector<std::size_t> sa(a.contours.size(),none),sb(b.contours.size(),none);
    std::vector<Fragment> all;fragments(a,b,ca,false,sa,all,budget);fragments(b,a,cb,true,sb,all,budget);
    std::vector<VectorContour> output;std::size_t nodes=0;
    if (op==PathBoolean::Xor) {
        assemble(all,vertices,PathBoolean::Difference,false,output,nodes,&representatives);
        assemble(all,vertices,PathBoolean::Difference,true,output,nodes,&representatives);
    } else assemble(all,vertices,op,false,output,nodes,&representatives);
    return output.empty()?VectorGeometryPtr{}:make_vector_geometry(std::move(output),true);
}
// Reconstruct supported transverse and complete coincident contour arrangements.
// Unsupported partial contacts never flatten silently.
[[nodiscard]] inline VectorGeometryPtr materialize_simple(const VectorGeometry& first,const VectorGeometry& second,PathBoolean op,Budget& budget,
        const Operand& a,const Operand& b,std::size_t vertices) {
    const bool certified=exact_external_support(a,b);
    const bool external_contact=external_axis_contact(a,b);
    constexpr auto none=std::numeric_limits<std::size_t>::max();
    const auto [sa,sb]=certified?std::pair{std::vector<std::size_t>(first.contours().size(),none),std::vector<std::size_t>(second.contours().size(),none)}:shared_contours(first,second,budget);
    // Complete contour sharing has its own existing route; partial sharing uses
    // exact arc alignment and explicit two-sided boundary classification.
    if (!certified && std::none_of(sa.begin(),sa.end(),[](std::size_t i){return i!=std::numeric_limits<std::size_t>::max();})) {
        if (auto shared=materialize_shared_arcs(a,b,op,budget)) return std::move(*shared);
        // Preserve the established axis-contact certificate for non-dyadic ellipses.
        if (!external_contact) {
            if (auto contacts=materialize_contacts(a,b,op,budget)) return std::move(*contacts);
        }
    }
    std::vector<std::vector<Cut>> ca(a.arcs.size()),cb(b.arcs.size());
    if (!certified) for(std::size_t i=0;i<a.arcs.size();++i) for(std::size_t j=0;j<b.arcs.size();++j) {
        budget.take();
        const auto ai=a.arcs[i].contour,bi=b.arcs[j].contour;
        if(sa[ai]!=none || sb[bi]!=none || !a.contours[ai].active || !b.contours[bi].active) continue;
        if(hulls_separated(a.arcs[i].p,b.arcs[j].p) || (external_contact && supporting_axis_contact(a.arcs[i].p,b.arcs[j].p))) continue;
        for(const auto& r:roots(a.arcs[i].p,b.arcs[j].p,budget)) {
            if(vertices>=vector_node_limit) throw std::length_error("Curved Boolean vertex budget exceeded");
            ca[i].push_back({r.t,vertices,r.p});cb[j].push_back({r.u,vertices,r.p});++vertices;
        }
    }
    std::vector<Fragment> all;fragments(a,b,ca,false,sa,all,budget,certified);fragments(b,a,cb,true,sb,all,budget,certified);
    std::vector<VectorContour> output;std::size_t nodes=0;
    if(op==PathBoolean::Xor) {assemble(all,vertices,PathBoolean::Difference,false,output,nodes);assemble(all,vertices,PathBoolean::Difference,true,output,nodes);}
    else assemble(all,vertices,op,false,output,nodes);
    append_shared(a,b,sa,op,output,nodes);
    return output.empty()?VectorGeometryPtr{}:make_vector_geometry(std::move(output),true);
}
// A source arc with stable original vertex IDs and an operand index.
struct ArrangementArc {Curve p;std::size_t first,last;std::array<int,2> count;};
// Collect injective arcs without imposing simplicity or nonintersecting contours.
inline void arrangement_arcs(const VectorGeometry& geometry,std::size_t operand,
        std::vector<ArrangementArc>& arcs,std::size_t& vertices,Budget& budget,bool extended=false) {
    for (const auto& c:geometry.contours()) {
        if (!c.closed) throw std::invalid_argument("Arrangement requires closed contours");
        std::vector<Curve> curves;
        // A collinear retrace has the same oriented winding contribution as
        // its endpoint chord at every off-trace query. This reduction is only
        // valid for filled-set reconstruction, never for stroke provenance.
        const auto append=[&](const Curve& p) {
            // Non-grid collinear cubics can have different parameterizations
            // even when injective. Reduce their filled winding to the same
            // endpoint chord using exact binary64 determinants, never snapping.
            if (extended && ((!grid_curve(p) && curve_contact::collinear(p,budget)) ||
                (!monotone(p) && !straight_line_trace(p) && (collinear_controls(p) || curve_contact::collinear(p,budget))))) {
                budget.take();
                if (!equal(p.front(),p.back())) append_injective_arcs({p.front(),p.front(),p.back(),p.back()},curves,budget);
            } else append_injective_arcs(p,curves,budget);
        };
        if (c.cubic) {
            for (std::size_t i=1;i<c.nodes.size();i+=3U)
                append({c.nodes[i-1U],c.nodes[i],c.nodes[i+1U],c.nodes[i+2U]});
        } else {
            for (std::size_t i=1;i<c.nodes.size();++i)
                append_injective_arcs(extended?Curve{c.nodes[i-1U],c.nodes[i-1U],c.nodes[i],c.nodes[i]}:line(c.nodes[i-1U],c.nodes[i]),curves,budget);
        }
        if (!equal(c.nodes.back(),c.nodes.front()))
            append_injective_arcs(extended?Curve{c.nodes.back(),c.nodes.back(),c.nodes.front(),c.nodes.front()}:line(c.nodes.back(),c.nodes.front()),curves,budget);
        if (curves.size()==2U) {
            const auto [a,b]=split(curves[0],.5);const auto [d,e]=split(curves[1],.5);
            curves={a,b,d,e};
        }
        if (extended && curves.empty()) continue; // An entirely retraced contour has no filled interior.
        if (curves.size()<3U || curves.size()>segment_limit-arcs.size())
            throw std::invalid_argument("Unsupported transverse arrangement size");
        for (std::size_t i=0;i<curves.size();++i) {
            const auto next=(i+1U)%curves.size();
            if (!monotone(curves[i]) || (!extended && !certified_adjacent(curves[i],curves[next])))
                throw std::invalid_argument("Transverse arrangement requires regular arcs and isolated adjacent endpoints");
            arcs.push_back({curves[i],vertices+i,vertices+next,operand==0?std::array<int,2>{1,0}:std::array<int,2>{0,1}});
        }
        vertices+=curves.size();
    }
}
// Split a certified straight trace at an exact interior endpoint. No inverse
// cubic parameter is required because the locus, rather than its speed, matters.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> trace_endpoint_split(const Curve& p,const Curve& q) noexcept {
    if (!straight_line_trace(p)) return {};
    const auto g=grid_curve(p);
    for (const auto e:{q.front(),q.back()}) {
        if (equal(e,p.front()) || equal(e,p.back())) continue;
        bool inside=axis_between(p.front(),e,p.back());
        if (!inside && g) {
            const auto point=grid_curve(Curve{e,e,e,e});
            if (point) {
                const auto dir=primitive_direction(g->front(),g->back());
                inside=dir!=GridPoint{} && primitive_direction(g->front(),point->front())==dir &&
                    primitive_direction(point->front(),g->back())==dir;
            }
        }
        if (inside) return std::pair{Curve{p.front(),p.front(),e,e},Curve{e,e,p.back(),p.back()}};
    }
    return {};
}
// Find a common point with a dyadic parameter on one arc and a bounded
// rational parameter on the other. Exact-grid subdivisions, hull exclusion and
// a depth cap bound proposal work. Never accept a near miss as a shared vertex.
[[nodiscard]] inline std::optional<ContactSplits> dyadic_contact_split(const Curve& p,const Curve& q,Budget& budget) {
    if (!grid_curve(p) || !grid_curve(q)) return {};
    // Search one original parameter domain, using exact dyadic control hulls.
    const auto find=[&](const Curve& a,const Curve& b) -> std::optional<ContactSplits> {
        struct Search {Curve curve;std::int64_t lower,den;}; // Cell [lower/den,(lower+1)/den].
        std::vector<Search> stack{{a,0,1}};
        constexpr std::int64_t max_den=128;
        while (!stack.empty()) {
            budget.take();const auto cell=stack.back();stack.pop_back();
            if (hulls_separated(cell.curve,b)) continue;
            const auto halves=exact_half(cell.curve);if (!halves) continue;
            const auto den=2*cell.den,num=2*cell.lower+1;
            const auto point=halves->first.back();
            if (!outside(bounds(b),point)) {
                // The original (not recursively rounded) controls must split
                // exactly, and both generated endpoints must agree bit-for-bit.
                const auto second=rational_endpoint_split(b,point);
                if (second) if (const auto first=exact_grid_split(a,num,den);first && equal(first->first.back(),point))
                    return ContactSplits{*first,*second};
            }
            if (den<max_den) {
                stack.push_back({halves->second,num,den});
                stack.push_back({halves->first,num-1,den});
            }
        }
        return {};
    };
    if (auto result=find(p,q)) return result;
    if (auto result=find(q,p)) return ContactSplits{result->second,result->first};
    return {};
}
// Compute the maximal denominator of an exact grid subdivision. For a reduced
// n/d, the first, second and third forward differences must be divisible by
// d, d^2 and d^3 respectively. This is necessary and sufficient for all six
// intermediate De Casteljau controls to stay on the original integer grid.
// This helper is used only for noncollinear cubics (nonzero second difference).
[[nodiscard]] inline std::int64_t subdivision_lattice(const GridCurve& p,Budget& budget) {
    std::array<std::int64_t,3> g{};
    for (std::size_t k=0;k<2U;++k) {
        const auto a=p[1][k]-p[0][k],b=p[2][k]-p[1][k],c=p[3][k]-p[2][k];
        for (const auto v:{a,b,c}) g[0]=std::gcd(g[0],v);
        g[1]=std::gcd(g[1],b-a);g[1]=std::gcd(g[1],c-b);
        g[2]=std::gcd(g[2],c-2*b+a);
    }
    if (!g[0] || !g[1]) return 0;
    std::int64_t remaining=std::gcd(std::gcd(g[0],g[1]),g[2]),den=1;
    // Factor only primes common to every nonzero difference order. All values
    // fit signed 64 bits by the canvas/grid bounds; charge each trial division.
    const auto factor=[&](std::int64_t prime) {
        unsigned exponent=std::numeric_limits<unsigned>::max();
        for (std::size_t i=0;i<g.size();++i) if (g[i]) {
            auto value=g[i];unsigned count=0;
            while (value%prime==0) {value/=prime;++count;budget.take();}
            exponent=std::min(exponent,count/static_cast<unsigned>(i+1U));
        }
        while (exponent>0) {
            --exponent;
            if (den>rational_grid_limit/prime) throw std::length_error("Exact subdivision lattice exceeds denominator limit");
            den*=prime;
        }
    };
    for (std::int64_t prime=2;prime<=remaining/prime;prime+=prime==2?1:2) {
        budget.take();
        if (remaining%prime) continue;
        do {remaining/=prime;budget.take();} while (remaining%prime==0);
        factor(prime);
    }
    if (remaining>1) factor(remaining);
    return den;
}
// Prove monotonicity of the chord projection in exact grid arithmetic.
// A nonzero chord and nonnegative Bernstein derivative coefficients imply
// strict increase throughout the interior, even with stationary endpoints.
[[nodiscard]] inline bool grid_chord_monotone(const GridCurve& p) noexcept {
    const GridPoint direction{p.back()[0]-p.front()[0],p.back()[1]-p.front()[1]};
    if (direction==GridPoint{}) return false;
    const GridPoint normal{direction[1],-direction[0]};
    for (std::size_t i=1;i<4U;++i) {
        const GridPoint d{p[i][0]-p[i-1U][0],p[i][1]-p[i-1U][1]};
        if (grid_cross_sign(normal,d)<0) return false;
    }
    return true;
}
// Find an exact interior vertex on the other curve's subdivision lattice.
// The certified strictly monotone chord projection permits integer-sign binary
// search; a matching projection alone is never accepted as point identity.
[[nodiscard]] inline std::optional<std::pair<Curve,Curve>> lattice_vertex_split(const Curve& p,
        const GridCurve& grid,std::int64_t den,VectorPoint vertex,Budget& budget) {
    const auto v=grid_curve(Curve{vertex,vertex,vertex,vertex});if (!v) return {};
    const GridPoint direction{grid.back()[0]-grid.front()[0],grid.back()[1]-grid.front()[1]};
    const GridPoint normal{direction[1],-direction[0]};
    std::int64_t lo=1,hi=den-1;
    while (lo<=hi) {
        budget.take();const auto mid=std::midpoint(lo,hi);const auto parts=exact_grid_split(p,mid,den);
        if (!parts) throw std::logic_error("Invalid exact subdivision lattice");
        const auto point=grid_curve(parts->first);if (!point) throw std::logic_error("Invalid grid subdivision vertex");
        const GridPoint d{point->back()[0]-v->front()[0],point->back()[1]-v->front()[1]};
        const int order=grid_cross_sign(normal,d);
        if (!order) return equal(parts->first.back(),vertex)?parts:std::nullopt;
        if (order<0) lo=mid+1;else hi=mid-1;
    }
    return {};
}
// Enumerate the smaller exact subdivision lattice, including non-dyadic
// rational parameters. Every proposal uses a proven common grid vertex; the
// subsequent arrangement isolation still has to certify all remaining roots.
[[nodiscard]] inline std::optional<ContactSplits> rational_lattice_contact(const Curve& p,const Curve& q,Budget& budget) {
    const auto a=grid_curve(p),b=grid_curve(q);
    if (!a || !b || !grid_chord_monotone(*a) || !grid_chord_monotone(*b) || collinear_controls(p) || collinear_controls(q)) return {};
    const auto pd=subdivision_lattice(*a,budget),qd=subdivision_lattice(*b,budget);
    if (pd<2 || qd<2) return {};
    // Prefer the smaller candidate set; keep the operand directions unchanged.
    const auto find=[&](const Curve& first,const Curve& second,const GridCurve& grid,std::int64_t x,std::int64_t y)
            -> std::optional<ContactSplits> {
        const auto box=bounds(second);
        for (std::int64_t n=1;n<x;++n) {
            budget.take();const auto parts=exact_grid_split(first,n,x);
            if (!parts) throw std::logic_error("Invalid exact subdivision lattice");
            const auto v=parts->first.back();if (outside(box,v)) continue;
            if (const auto other=lattice_vertex_split(second,grid,y,v,budget)) return ContactSplits{*parts,*other};
        }
        return {};
    };
    if (pd<=qd) return find(p,q,*b,pd,qd);
    if (const auto other=find(q,p,*a,qd,pd)) return ContactSplits{other->second,other->first};
    return {};
}
// Replace one regular arc with two certified trace-equivalent pieces.
inline void split_arrangement_arc(std::vector<ArrangementArc>& arcs,std::size_t i,
        const std::pair<Curve,Curve>& parts,std::size_t& vertices) {
    if (arcs.size()>=segment_limit || vertices>=vector_node_limit) throw std::length_error("Arrangement alignment budget exceeded");
    if (!monotone(parts.first) || !monotone(parts.second) || !equal(parts.first.front(),arcs[i].p.front()) ||
        !equal(parts.second.back(),arcs[i].p.back()) || !equal(parts.first.back(),parts.second.front()))
        throw std::invalid_argument("Arrangement alignment requires injective pieces");
    const auto old=arcs[i];const auto vertex=vertices++;
    arcs[i]={parts.first,old.first,vertex,old.count};
    arcs.push_back({parts.second,vertex,old.last,old.count});
}
// Discover exact shared subarcs and contact endpoints across both operands and
// within each operand. Every successful pass increases the bounded arc count.
inline void align_arrangement(std::vector<ArrangementArc>& arcs,std::size_t& vertices,Budget& budget) {
    for (;;) {
        bool changed=false;
        for (std::size_t i=0;i<arcs.size() && !changed;++i) for (std::size_t j=i+1U;j<arcs.size();++j) {
            budget.take();const auto p=arcs[i].p,q=arcs[j].p;
            if (disjoint(bounds(p),bounds(q)) || shared_arc_equal(p,q)) continue;
            // Prefer a certified common subarc before isolated point contacts.
            const auto candidate=[&budget](const Curve& a,const Curve& b) -> std::optional<std::pair<Curve,Curve>> {
                if (shared_anchor(a,b)) if (const auto split=shared_prefix_split(a,b)) return split;
                if (const auto split=straight_overlap_split(a,b)) return split;
                if (const auto split=interior_shared_split(a,b)) return split;
                if (const auto split=trace_endpoint_split(a,b)) return split;
                // Extended straight traces are represented by repeated endpoints.
                // A finite exact endpoint on that trace needs no rational parameter.
                if (equal(a[0],a[1]) && equal(a[2],a[3]) && !equal(a[0],a[3])) {
                    const bool y=a[0].x==a[3].x;
                    // Read a nonconstant trace coordinate.
                    const auto get=[y](VectorPoint p){return y?p.y:p.x;};
                    const auto lo=std::min(get(a[0]),get(a[3])),hi=std::max(get(a[0]),get(a[3]));
                    for (const auto endpoint:{b.front(),b.back()}) if (get(endpoint)>lo && get(endpoint)<hi) {
                        const auto [p,q]=curve_contact::integer_pair(a,Curve{endpoint,endpoint,endpoint,endpoint});
                        if (!curve_contact::determinant(p[0],p[3],q[0],budget).sign())
                            return std::pair{Curve{a[0],a[0],endpoint,endpoint},Curve{endpoint,endpoint,a[3],a[3]}};
                    }
                }
                return endpoint_contact_split(a,b);
            };
            if (const auto split=candidate(p,q)) {split_arrangement_arc(arcs,i,*split,vertices);changed=true;break;}
            if (const auto split=candidate(q,p)) {split_arrangement_arc(arcs,j,*split,vertices);changed=true;break;}
            const auto a=exact_half(p),b=exact_half(q);
            if (a && b && equal(a->first.back(),b->first.back())) {
                split_arrangement_arc(arcs,i,*a,vertices);split_arrangement_arc(arcs,j,*b,vertices);changed=true;break;
            }
            if (const auto both=interior_contact_split(p,q)) {
                split_arrangement_arc(arcs,i,both->first,vertices);split_arrangement_arc(arcs,j,both->second,vertices);changed=true;break;
            }
        }
        if (!changed) return;
    }
}
// Combine exactly identical loci into a single oriented arc with signed winding
// multiplicities. Opposite traversals cancel independently in each operand.
inline void combine_arrangement_arcs(std::vector<ArrangementArc>& arcs,Budget& budget) {
    std::vector<ArrangementArc> combined;combined.reserve(arcs.size());
    for (const auto& a:arcs) {
        bool found=false;
        for (auto& b:combined) {
            budget.take();if (!shared_anchor(a.p,b.p) || !shared_arc_equal(a.p,b.p)) continue;
            const int direction=equal(a.p.front(),b.p.front())?1:-1;
            for (std::size_t k=0;k<2U;++k) b.count[k]+=direction*a.count[k];
            found=true;break;
        }
        if (!found) combined.push_back(a);
    }
    // Zero multiplicities have no contribution to either winding rule.
    std::erase_if(combined,[](const ArrangementArc& a){return a.count[0]==0 && a.count[1]==0;});
    arcs=std::move(combined);
}
// At certified shared endpoints, keep already balanced original cycles separate.
// Connect only unmatched vertices at exactly the same coordinate, then use the
// angular face-boundary traversal to resolve transverse multi-edge junctions.
inline void join_arrangement_contacts(std::vector<Fragment>& edges,std::size_t vertices,std::size_t exact_vertices) {
    // Pair each exact endpoint with its original vertex identity.
    struct Endpoint {VectorPoint point;std::size_t id;};
    std::vector<int> balance(vertices);
    for (const auto& e:edges) {++balance[e.first];--balance[e.last];}
    std::vector<Endpoint> pending;pending.reserve(vertices);
    std::vector<bool> seen(vertices);
    // Record each unbalanced endpoint once; balanced vertices retain their IDs.
    const auto add=[&](std::size_t id,VectorPoint p) {
        if (balance[id]==0 || seen[id]) return;
        if (id>=exact_vertices) throw std::invalid_argument("Unbalanced numerical arrangement root");
        pending.push_back({p,id});seen[id]=true;
    };
    for (const auto& e:edges) {add(e.first,e.p.front());add(e.last,e.p.back());}
    // Group exact coordinates independently of their original contour IDs.
    std::sort(pending.begin(),pending.end(),[](const Endpoint& a,const Endpoint& b){
        return std::pair{a.point.x,a.point.y}<std::pair{b.point.x,b.point.y};});
    std::vector<std::size_t> representative(vertices);std::iota(representative.begin(),representative.end(),0U);
    for (std::size_t i=0;i<pending.size();) {
        std::size_t j=i+1U;int total=balance[pending[i].id];
        while (j<pending.size() && equal(pending[i].point,pending[j].point)) {
            total+=balance[pending[j].id];representative[pending[j].id]=pending[i].id;++j;
        }
        if (total!=0) throw std::invalid_argument("Unbalanced exact arrangement contact");
        i=j;
    }
    for (auto& e:edges) {e.first=representative[e.first];e.last=representative[e.last];}
}
// An outgoing or reversed incoming boundary ray at a shared vertex.
struct BoundaryRay {double angle;std::size_t edge;bool outgoing;};
// Return the exact local angular order of two near-coincident outward rays.
// A zero result is deliberately unresolved, never an approximate tie-break.
[[nodiscard]] inline int certified_ray_order(Curve a,Curve b) noexcept {
    if (!equal(a.front(),b.front())) return 0;
    const auto p=grid_curve(a),q=grid_curve(b);if (!p || !q) return 0;
    // Extract the first nonzero exact endpoint jet direction.
    const auto tangent=[](const GridCurve& c) noexcept {
        for (std::size_t i=1;i<4U;++i) {
            const GridPoint d{c[i][0]-c[0][0],c[i][1]-c[0][1]};if (d!=GridPoint{}) return d;
        }
        return GridPoint{};
    };
    const auto d=tangent(*p),e=tangent(*q);if (d==GridPoint{} || e==GridPoint{}) return 0;
    const int cross=grid_cross_sign(d,e);if (cross) return -cross;
    const std::size_t axis=d[0]?0U:1U;
    if ((d[axis]>0)!=(e[axis]>0)) return 0;
    // The first nonzero transverse Bernstein control gives the strict local
    // sign relative to the common tangent. Unlike a common-parameter test,
    // opposite local sides also certify unequal-speed and stationary branches.
    const auto side=[&](const GridCurve& c) noexcept {
        for (std::size_t i=1;i<4U;++i) {
            const GridPoint v{c[i][0]-c[0][0],c[i][1]-c[0][1]};
            const int sign=grid_cross_sign(d,v);if (sign) return sign;
        }
        return 0;
    };
    const int left=side(*p),right=side(*q);
    if (left!=right) return left<right?-1:1;
    const auto graph=common_projected_graph(a,b);if (!graph || graph->reversed) return 0;
    const auto [low,high]=std::minmax_element(graph->difference.begin(),graph->difference.end());
    if (!((*low>=0 && *high>0) || (*high<=0 && *low<0))) return 0;
    // At equal monotone projection the nonzero transverse Bernstein difference
    // has a constant sign. Its determinant with the common outward tangent
    // fixes the local cyclic order, including stationary endpoint derivatives.
    for (std::size_t i=1;i<4U;++i) {
        const GridPoint difference{(*p)[i][0]-(*q)[i][0],(*p)[i][1]-(*q)[i][1]};
        if (difference!=GridPoint{}) return grid_cross_sign(d,difference);
    }
    return 0;
}
// Refine only numerically ambiguous angular clusters using pairwise exact
// certificates. Unique tournament ranks prove a consistent total order.
inline void refine_arrangement_ring(std::vector<BoundaryRay>& ring,const std::vector<Fragment>& edges) {
    constexpr double band=1e-8;
    constexpr std::size_t cluster_limit=64;
    // Compute a cyclic angle gap, including the atan2 branch seam.
    const auto gap=[](double a,double b) noexcept {
        const double value=b-a;return value<0?value+2*std::numbers::pi:value;
    };
    bool ambiguous=false;double largest=-1;std::size_t seam=0;
    for (std::size_t i=0;i<ring.size();++i) {
        const auto j=(i+1U)%ring.size();const double d=gap(ring[i].angle,ring[j].angle);
        if (d<=band) ambiguous=true;
        // Equal angles at both ends have one full cyclic wrap, not an all-zero circle.
        const double cyclic=i+1U==ring.size()?ring.front().angle-ring.back().angle+2*std::numbers::pi:d;
        if (cyclic>largest) {largest=cyclic;seam=j;}
    }
    if (!ambiguous) return;
    std::rotate(ring.begin(),ring.begin()+static_cast<std::ptrdiff_t>(seam),ring.end());
    // Orient every compared curve away from the shared vertex.
    const auto outward=[&](const BoundaryRay& ray) {
        auto p=edges[ray.edge].p;if (!ray.outgoing) std::reverse(p.begin(),p.end());return p;
    };
    for (std::size_t first=0;first<ring.size();) {
        std::size_t last=first+1U;
        while (last<ring.size() && gap(ring[last-1U].angle,ring[last].angle)<=band) ++last;
        const auto n=last-first;
        if (n>cluster_limit) throw std::length_error("Arrangement angular cluster budget exceeded");
        if (n>1U) {
            std::array<std::size_t,cluster_limit> rank{};
            for (std::size_t i=0;i<n;++i) for (std::size_t j=i+1U;j<n;++j) {
                const int order=certified_ray_order(outward(ring[first+i]),outward(ring[first+j]));
                if (!order) throw std::invalid_argument("Uncertified tangential arrangement junction");
                ++rank[order<0?j:i];
            }
            std::array<BoundaryRay,cluster_limit> sorted{};std::array<bool,cluster_limit> used{};
            for (std::size_t i=0;i<n;++i) {
                if (rank[i]>=n || used[rank[i]]) throw std::invalid_argument("Inconsistent tangential arrangement order");
                used[rank[i]]=true;sorted[rank[i]]=ring[first+i];
            }
            for (std::size_t i=0;i<n;++i) ring[first+i]=sorted[i];
        }
        first=last;
    }
}
// Pair incoming and outgoing rays around each vertex, keeping the filled face left.
// A clockwise turn from a reversed incoming ray meets its outgoing face boundary.
[[nodiscard]] inline VectorGeometryPtr assemble_arrangement(const std::vector<Fragment>& edges,std::size_t vertices,bool extended=false) {
    constexpr auto none=std::numeric_limits<std::size_t>::max();
    std::vector<std::vector<BoundaryRay>> rays(vertices);
    for (std::size_t i=0;i<edges.size();++i) {
        const auto& e=edges[i];
        // Use the first nonzero control displacement as the endpoint tangent.
        const auto angle=[](const Curve& p,bool reverse) {
            const auto origin=p[reverse?3U:0U];
            for (std::size_t j=1;j<4U;++j) {
                const auto d=sub(p[reverse?3U-j:j],origin);
                if (equal(d,{0,0})) continue;
                if (std::hypot(d.x,d.y)<=spatial_band) throw std::invalid_argument("Arrangement tangent below resolution");
                return std::atan2(d.y,d.x);
            }
            throw std::invalid_argument("Collapsed arrangement tangent");
        };
        rays[e.first].push_back({angle(e.p,false),i,true});
        rays[e.last].push_back({angle(e.p,true),i,false});
    }
    std::vector<std::size_t> next(edges.size(),none);
    for (auto& ring:rays) {
        if (ring.empty()) continue;
        if (ring.size()%2U || (!extended && ring.size()>4U)) throw std::invalid_argument("Unbalanced or multiple arrangement junction");
        // Sort rays by geometric direction, not by operand or insertion order.
        std::sort(ring.begin(),ring.end(),[](const BoundaryRay& a,const BoundaryRay& b){return a.angle<b.angle;});
        if (extended && ring.size()>2U) refine_arrangement_ring(ring,edges);
        for (std::size_t i=0;i<ring.size();++i) {
            const auto& a=ring[i];const auto& b=ring[(i+1U)%ring.size()];
            const double gap=b.angle-a.angle+(i+1U==ring.size()?2*std::numbers::pi:0.0);
            if (a.outgoing==b.outgoing || (!extended && ring.size()>2U && gap<=1e-8))
                throw std::invalid_argument("Unresolved transverse arrangement junction");
            if (!b.outgoing) next[b.edge]=a.edge;
        }
    }
    std::vector<VectorContour> output;std::vector<bool> used(edges.size());std::size_t nodes=0;
    for (std::size_t i=0;i<edges.size();++i) {
        if (used[i]) continue;
        if (nodes>=vector_node_limit || output.size()>=vector_contour_limit)
            throw std::length_error("Arrangement output budget exceeded");
        VectorContour c{true,true,{edges[i].p[0]}};++nodes;
        auto k=i;
        do {
            if (k==none || used[k] || nodes>vector_node_limit-3U || !equal(c.nodes.back(),edges[k].p[0]))
                throw std::invalid_argument("Arrangement traversal failed");
            const auto& e=edges[k];used[k]=true;
            c.nodes.insert(c.nodes.end(),e.p.begin()+1,e.p.end());nodes+=3U;k=next[k];
        } while (k!=i);
        if (!equal(c.nodes.front(),c.nodes.back())) throw std::logic_error("Arrangement boundary did not close");
        output.push_back(std::move(c));
    }
    return output.empty()?VectorGeometryPtr{}:make_vector_geometry(std::move(output),true);
}
// Evaluate the two one-sided windings of a regular source arc at an interior point.
// Rotate its strictly increasing chord projection to +Y. The source arc then
// contributes +1 on its left and 0 on its right; all other contributions agree.
[[nodiscard]] inline std::array<int,2> arrangement_right_winding(const std::vector<ArrangementArc>& arcs,
        std::size_t own,VectorPoint q,Budget& budget) {
    const auto& p=arcs[own].p;
    const auto chord=sub(p[3],p[0]);const double norm=std::hypot(chord.x,chord.y);
    const VectorPoint d{chord.x/norm,chord.y/norm};
    if (dot(sub(p[0],q),d)>=-spatial_band || dot(sub(p[3],q),d)<=spatial_band)
        throw std::invalid_argument("Arrangement classification point is near an endpoint");
    std::array<int,2> w{};
    for (std::size_t j=0;j<arcs.size();++j) {
        if (j==own) continue;
        Curve rotated;
        for (std::size_t k=0;k<4U;++k) {
            const auto v=sub(arcs[j].p[k],q);
            rotated[k]={d.y*v.x-d.x*v.y,dot(d,v)};
        }
        const int n=winding(rotated,{0,0},budget);
        for (std::size_t k=0;k<2U;++k) w[k]+=arcs[j].count[k]*n;
    }
    return w;
}
// Reconstruct regular transverse intersections and optionally certified shared
// arcs/contacts. Unresolved intersections remain errors, never snapped roots.
[[nodiscard]] inline VectorGeometryPtr materialize_arrangement(const VectorGeometry& first,
        const VectorGeometry* second,PathBoolean op,Budget& budget,bool extended) {
    std::vector<ArrangementArc> arcs;std::size_t vertices=0;
    arrangement_arcs(first,0,arcs,vertices,budget,extended);
    if (second) arrangement_arcs(*second,1,arcs,vertices,budget,extended);
    if (extended) {align_arrangement(arcs,vertices,budget);combine_arrangement_arcs(arcs,budget);}
    std::size_t exact_vertices=vertices;
    std::vector<std::vector<Cut>> cuts;
    // A previously unresolved pair may reveal an exact additional contact.
    // Discard all provisional numeric IDs and restart with the certified split.
    // The existing arc, vertex and cumulative visit limits bound every retry.
    for (;;) {
        exact_vertices=vertices;cuts.assign(arcs.size(),{});bool changed=false;
        for (std::size_t i=0;i<arcs.size() && !changed;++i) {
            const auto& a=arcs[i];cuts[i].push_back({0,a.first,a.p[0]});cuts[i].push_back({1,a.last,a.p[3]});
            for (std::size_t j=i+1U;j<arcs.size();++j) {
                budget.take();const auto& b=arcs[j];
                if ((!extended && (a.last==b.first || b.last==a.first)) || hulls_separated(a.p,b.p)) continue;
                try {
                    if (extended && (curve_contact::graph_noncrossing(a.p,b.p,budget) ||
                        curve_contact::line_noncrossing(a.p,b.p,budget) || curve_contact::line_noncrossing(b.p,a.p,budget))) continue;
                    if (extended && shared_anchor(a.p,b.p)) {
                        if (!isolated_shared_endpoints(a.p,b.p,budget)) throw std::invalid_argument("Unresolved shared arrangement endpoint");
                        continue;
                    }
                    for (const auto& r:roots(a.p,b.p,budget)) {
                        if (vertices>=vector_node_limit/3U) throw std::length_error("Arrangement vertex budget exceeded");
                        cuts[i].push_back({r.t,vertices,r.p});cuts[j].push_back({r.u,vertices,r.p});++vertices;
                    }
                } catch (const std::invalid_argument&) {
                    if (!extended) throw;
                    // Algebraic tangencies may not admit a rational split on the
                    // control lattice. Prove noncrossing without inventing a vertex.
                    if (curve_contact::projected_noncrossing(a.p,b.p,budget) ||
                        curve_contact::affine_graph_noncrossing(a.p,b.p,budget) ||
                        curve_contact::affine_graph_noncrossing(b.p,a.p,budget) ||
                        curve_contact::quadratic_graph_noncrossing(a.p,b.p,budget) ||
                        curve_contact::quadratic_graph_noncrossing(b.p,a.p,budget)) continue;
                    auto contact=dyadic_contact_split(a.p,b.p,budget);
                    if (!contact) contact=rational_lattice_contact(a.p,b.p,budget);
                    if (!contact) throw;
                    vertices=exact_vertices;
                    split_arrangement_arc(arcs,i,contact->first,vertices);
                    split_arrangement_arc(arcs,j,contact->second,vertices);
                    changed=true;break;
                }
            }
        }
        if (!changed) break;
        align_arrangement(arcs,vertices,budget);combine_arrangement_arcs(arcs,budget);
    }
    std::vector<Fragment> edges;
    for (std::size_t i=0;i<arcs.size();++i) {
        auto& list=cuts[i];const auto& a=arcs[i];
        // Process fragments in original parameter order; never merge nearby roots.
        std::sort(list.begin(),list.end(),[](const Cut& x,const Cut& y){return x.t<y.t;});
        for (std::size_t j=1;j<list.size();++j) {
            budget.take();const auto x=list[j-1U],y=list[j];
            if (y.t-x.t<=2*parameter_band) throw std::invalid_argument("Clustered arrangement intersections");
            // Isolated noncrossing contacts do not split the boundary, but a
            // classification probe exactly at one can be undecidable. Try
            // distinct interior dyadic probes; no crossing pair was omitted.
            std::optional<std::array<int,2>> classified;
            constexpr std::array<double,7> probes{0.5,0.25,0.75,0.125,0.375,0.625,0.875};
            for (const double t:probes) {
                try {classified=arrangement_right_winding(arcs,i,value(a.p,std::lerp(x.t,y.t,t)),budget);break;}
                catch (const std::invalid_argument&) {if (!extended) throw;}
            }
            if (!classified) throw std::invalid_argument("Unresolved arrangement fragment classification");
            auto w=*classified;
            // Evaluate the set on either side under each original fill rule.
            const auto filled_result=[&](const std::array<int,2>& counts) {
                const bool av=filled(first.nonzero(),counts[0]);
                return second?boolean_value(op,av,filled(second->nonzero(),counts[1])):av;
            };
            const bool right=filled_result(w);
            for (std::size_t k=0;k<2U;++k) w[k]+=a.count[k];
            const bool left=filled_result(w);
            if (left==right) continue;
            if (edges.size()>=vector_node_limit/3U) throw std::length_error("Arrangement fragment budget exceeded");
            auto p=portion(a.p,x.t,y.t);p[0]=x.p;p[3]=y.p;
            if (left) edges.push_back({p,x.vertex,y.vertex,false,false});
            else {std::reverse(p.begin(),p.end());edges.push_back({p,y.vertex,x.vertex,false,false});}
        }
    }
    if (extended) join_arrangement_contacts(edges,vertices,exact_vertices);
    return assemble_arrangement(edges,vertices,extended);
}
// Keep the established regular arrangement fast path; use exact alignment only
// after it rejects the input, with the same cumulative work budget.
[[nodiscard]] inline VectorGeometryPtr materialize_transverse(const VectorGeometry& first,
        const VectorGeometry* second,PathBoolean op,Budget& budget) {
    try {return materialize_arrangement(first,second,op,budget,false);}
    catch (const std::invalid_argument&) {return materialize_arrangement(first,second,op,budget,true);}
}
// Keep the established simple/contact solver first, then use the appropriate
// arrangement fallback without weakening the cumulative work budget.
[[nodiscard]] inline VectorGeometryPtr materialize(const VectorGeometry& first,const VectorGeometry& second,PathBoolean op,Budget& budget) {
    std::size_t vertices=0;Operand a,b;
    try {a=prepare(first,vertices,budget);b=prepare(second,vertices,budget);}
    catch (const std::invalid_argument&) {return materialize_transverse(first,&second,op,budget);}
    try {return materialize_simple(first,second,op,budget,a,b,vertices);}
    catch (const std::invalid_argument&) {return materialize_arrangement(first,&second,op,budget,true);}
}
} // namespace cs::curve_boolean
