#pragma once

#include "vector_geometry.hpp"
#include <bit>
#include <cstdint>
#include <limits>

namespace cs::curve_contact {
// Signed exact integers for predicates on finite binary64 control coordinates.
// This type is intentionally limited to the small-degree polynomial predicates below.
class Integer {
public:
    // Zero has no limbs and no sign.
    Integer() = default;
    // Construct an exact shifted unsigned significand with an optional sign.
    Integer(std::uint64_t magnitude,unsigned shift,bool negative=false) {
        if (!magnitude) return;
        const auto whole=shift/32U,part=shift%32U;
        if (whole+3U>limit) throw std::length_error("Exact contact integer budget exceeded");
        limbs_.assign(whole,0);
        limbs_.push_back(static_cast<std::uint32_t>(magnitude<<part));
        limbs_.push_back(static_cast<std::uint32_t>(part?magnitude>>(32U-part):magnitude>>32U));
        if (part) limbs_.push_back(static_cast<std::uint32_t>(magnitude>>(64U-part)));
        negative_=negative;normalize();
    }
    // Return the mathematical sign, independent of limb capacity.
    [[nodiscard]] int sign() const noexcept {return limbs_.empty()?0:negative_?-1:1;}
    // Negate without changing magnitude or introducing negative zero.
    [[nodiscard]] Integer negated() const {auto a=*this;if (a.sign()) a.negative_=!a.negative_;return a;}
    // Add signed magnitudes exactly, charging the shared operation budget.
    template<class Budget> [[nodiscard]] static Integer add(const Integer& a,const Integer& b,Budget& budget) {
        budget.take(1U+std::max(a.limbs_.size(),b.limbs_.size())/8U);
        if (!a.sign()) return b;
        if (!b.sign()) return a;
        Integer out;
        if (a.negative_==b.negative_) {
            const auto n=std::max(a.limbs_.size(),b.limbs_.size());
            if (n>=limit) throw std::length_error("Exact contact sum budget exceeded");
            out.limbs_.reserve(n+1U);out.negative_=a.negative_;std::uint64_t carry=0;
            for (std::size_t i=0;i<n;++i) {
                const std::uint64_t x=i<a.limbs_.size()?a.limbs_[i]:0U,y=i<b.limbs_.size()?b.limbs_[i]:0U;
                const auto sum=x+y+carry;out.limbs_.push_back(static_cast<std::uint32_t>(sum));carry=sum>>32U;
            }
            if (carry) out.limbs_.push_back(static_cast<std::uint32_t>(carry));
        } else {
            const auto order=compare_magnitude(a,b);if (!order) return out;
            const auto& big=order>0?a:b;const auto& small_value=order>0?b:a;
            out.negative_=big.negative_;out.limbs_.reserve(big.limbs_.size());std::uint64_t borrow=0;
            for (std::size_t i=0;i<big.limbs_.size();++i) {
                const std::uint64_t x=big.limbs_[i],y=(i<small_value.limbs_.size()?small_value.limbs_[i]:0ULL)+borrow;
                out.limbs_.push_back(static_cast<std::uint32_t>(x-y));borrow=x<y?1U:0U;
            }
        }
        out.normalize();return out;
    }
    // Subtract exact signed integers.
    template<class Budget> [[nodiscard]] static Integer sub(const Integer& a,const Integer& b,Budget& budget) {return add(a,b.negated(),budget);}
    // Schoolbook base-2^32 multiplication; each accumulation fits uint64_t.
    template<class Budget> [[nodiscard]] static Integer mul(const Integer& a,const Integer& b,Budget& budget) {
        if (!a.sign() || !b.sign()) {budget.take();return {};}
        const auto n=a.limbs_.size(),m=b.limbs_.size();
        if (n>limit-m) throw std::length_error("Exact contact product budget exceeded");
        budget.take(1U+n*m/16U);
        Integer out;out.negative_=a.negative_!=b.negative_;out.limbs_.assign(n+m,0);
        for (std::size_t i=0;i<n;++i) {
            std::uint64_t carry=0;
            for (std::size_t j=0;j<m;++j) {
                const std::uint64_t v=static_cast<std::uint64_t>(a.limbs_[i])*b.limbs_[j]+out.limbs_[i+j]+carry;
                out.limbs_[i+j]=static_cast<std::uint32_t>(v);carry=v>>32U;
            }
            out.limbs_[i+m]=static_cast<std::uint32_t>(carry);
        }
        out.normalize();return out;
    }
    // Scale by a small unsigned integer without a general multiplication.
    template<class Budget> [[nodiscard]] Integer times(unsigned n,Budget& budget) const {
        if (!n || !sign()) {budget.take();return {};}
        if (limbs_.size()>=limit) throw std::length_error("Exact contact scale budget exceeded");
        budget.take(1U+limbs_.size()/8U);
        Integer out;out.negative_=negative_;out.limbs_.reserve(limbs_.size()+1U);std::uint64_t carry=0;
        for (const auto x:limbs_) {
            const auto v=static_cast<std::uint64_t>(x)*n+carry;
            out.limbs_.push_back(static_cast<std::uint32_t>(v));carry=v>>32U;
        }
        if (carry) out.limbs_.push_back(static_cast<std::uint32_t>(carry));
        return out;
    }
    // Return the exponent of two dividing this nonzero magnitude.
    [[nodiscard]] unsigned low_zero_bits() const noexcept {
        unsigned n=0;for (const auto x:limbs_) {if (x) return n+static_cast<unsigned>(std::countr_zero(x));n+=32U;}
        return n;
    }
    // Divide exactly by a known common power of two, retaining the sign.
    void remove_twos(unsigned n) noexcept {
        if (!n || !sign()) return;
        const auto whole=static_cast<std::size_t>(n/32U);const unsigned part=n%32U;
        for (auto i=whole;i<limbs_.size();++i) {
            const auto upper=part && i+1U<limbs_.size()?limbs_[i+1U]<<(32U-part):0U;
            limbs_[i-whole]=(limbs_[i]>>part)|upper;
        }
        limbs_.resize(limbs_.size()-whole);normalize();
    }
    // Recognize a unit magnitude without converting arbitrary integers.
    [[nodiscard]] bool unit() const noexcept {return limbs_.size()==1U && limbs_[0]==1U;}
    // Compute the positive odd gcd after a polynomial's common twos are removed.
    template<class Budget> [[nodiscard]] static Integer odd_gcd(Integer a,Integer b,Budget& budget) {
        a.negative_=false;b.negative_=false;
        if (!a.sign()) {b.remove_twos(b.low_zero_bits());return b;}
        if (!b.sign()) {a.remove_twos(a.low_zero_bits());return a;}
        a.remove_twos(a.low_zero_bits());b.remove_twos(b.low_zero_bits());
        while (!a.unit() && !b.unit()) {
            const auto order=compare_magnitude(a,b);
            if (!order) return a;
            if (order>0) {a=sub(a,b,budget);a.remove_twos(a.low_zero_bits());}
            else {b=sub(b,a,budget);b.remove_twos(b.low_zero_bits());}
        }
        return Integer(1,0);
    }
    // Divide by a proven positive exact divisor. Long division is bounded by
    // both the limb limit and the same arrangement work budget.
    template<class Budget> void divide_exact(const Integer& divisor,Budget& budget) {
        if (!sign() || divisor.unit()) return;
        if (divisor.sign()<=0) throw std::logic_error("Invalid exact contact content divisor");
        if (divisor.limbs_.size()==1U) {
            budget.take(1U+limbs_.size());std::uint64_t remainder=0;
            for (auto i=limbs_.size();i>0;--i) {
                const auto v=(remainder<<32U)|limbs_[i-1U];
                limbs_[i-1U]=static_cast<std::uint32_t>(v/divisor.limbs_[0]);remainder=v%divisor.limbs_[0];
            }
            if (remainder) throw std::logic_error("Inexact contact content division");
            normalize();return;
        }
        Integer remainder;std::vector<std::uint32_t> quotient(limbs_.size());
        // Scan binary digits from high to low, keeping remainder below divisor.
        for (auto i=limbs_.size();i>0;--i) for (unsigned bit=32U;bit>0;--bit) {
            budget.take(1U+remainder.limbs_.size()/8U);
            std::uint64_t carry=(limbs_[i-1U]>>(bit-1U))&1U;
            for (auto& x:remainder.limbs_) {const auto v=2ULL*x+carry;x=static_cast<std::uint32_t>(v);carry=v>>32U;}
            if (carry) remainder.limbs_.push_back(static_cast<std::uint32_t>(carry));
            if (compare_magnitude(remainder,divisor)>=0) {
                remainder=sub(remainder,divisor,budget);quotient[i-1U]|=std::uint32_t{1}<<(bit-1U);
            }
        }
        if (remainder.sign()) throw std::logic_error("Inexact contact content division");
        limbs_=std::move(quotient);normalize();
    }
private:
    static constexpr std::size_t limit=1024U;
    std::vector<std::uint32_t> limbs_;
    bool negative_=false;
    // Compare normalized magnitudes, most significant limb first.
    [[nodiscard]] static int compare_magnitude(const Integer& a,const Integer& b) noexcept {
        if (a.limbs_.size()!=b.limbs_.size()) return a.limbs_.size()>b.limbs_.size()?1:-1;
        for (auto i=a.limbs_.size();i>0;--i) if (a.limbs_[i-1U]!=b.limbs_[i-1U]) return a.limbs_[i-1U]>b.limbs_[i-1U]?1:-1;
        return 0;
    }
    // Remove redundant high limbs and canonicalize zero.
    void normalize() noexcept {while (!limbs_.empty() && !limbs_.back()) limbs_.pop_back();if (limbs_.empty()) negative_=false;}
};
// Exact decomposition of a finite binary64 value into significand times 2^exponent.
struct Dyadic {
    std::uint64_t magnitude;
    int exponent;
    bool negative;
};
// Extract binary64 bits without floating arithmetic or rounding.
[[nodiscard]] inline Dyadic dyadic(double x) noexcept {
    static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559);
    const auto bits=std::bit_cast<std::uint64_t>(x);
    const auto e=static_cast<int>((bits>>52U)&0x7ffU);
    auto m=(bits&0x000fffffffffffffULL)|(e?0x0010000000000000ULL:0ULL);
    if (!m) return {0,0,false};
    const auto zeros=static_cast<unsigned>(std::countr_zero(m));m>>=zeros;
    return {m,(e?e-1075:-1074)+static_cast<int>(zeros),(bits>>63U)!=0};
}
using Curve=std::array<VectorPoint,4>;
using IPoint=std::array<Integer,2>;
using ICurve=std::array<IPoint,4>;
// Encode both curves at a common dyadic scale; all coordinate operations are exact.
[[nodiscard]] inline std::pair<ICurve,ICurve> integer_pair(const Curve& a,const Curve& b) {
    int e=0;bool any=false;
    for (const auto* c:{&a,&b}) for (const auto p:*c) for (const auto v:{p.x,p.y}) {
        if (!std::isfinite(v)) throw std::invalid_argument("Nonfinite exact contact control");
        const auto d=dyadic(v);if (d.magnitude && (!any || d.exponent<e)) {e=d.exponent;any=true;}
    }
    // Convert each binary64 control at the selected common exponent.
    const auto convert=[e](const Curve& c) {
        ICurve out;
        for (std::size_t i=0;i<c.size();++i) {
            const std::array<double,2> coordinates{c[i].x,c[i].y};
            for (std::size_t k=0;k<2U;++k) {
                const auto d=dyadic(coordinates[k]);
                if (d.magnitude) out[i][k]=Integer(d.magnitude,static_cast<unsigned>(d.exponent-e),d.negative);
            }
        }
        return out;
    };
    return {convert(a),convert(b)};
}
// Signed exact area of the triangle with three integer control points.
template<class Budget> [[nodiscard]] inline Integer determinant(const IPoint& a,const IPoint& b,const IPoint& c,Budget& budget) {
    const auto x=Integer::sub(b[0],a[0],budget),y=Integer::sub(b[1],a[1],budget);
    const auto u=Integer::sub(c[0],a[0],budget),v=Integer::sub(c[1],a[1],budget);
    return Integer::sub(Integer::mul(x,v,budget),Integer::mul(y,u,budget),budget);
}
using Polynomial=std::vector<Integer>; // Ascending powers, degree <= 9, no trailing zeros.
// Drop zero highest coefficients; an empty polynomial is identically zero.
inline void trim(Polynomial& p) {while (!p.empty() && !p.back().sign()) p.pop_back();}
// Remove a positive common factor without changing any polynomial sign.
inline void remove_common_twos(Polynomial& p) noexcept {
    unsigned n=std::numeric_limits<unsigned>::max();
    for (const auto& x:p) if (x.sign()) n=std::min(n,x.low_zero_bits());
    if (n==std::numeric_limits<unsigned>::max() || !n) return;
    for (auto& x:p) x.remove_twos(n);
}
// Primitive pseudo-remainders avoid exponential coefficient growth. Every
// removed content is positive, so Sturm variation and root multiplicity agree.
template<class Budget> inline void primitive(Polynomial& p,Budget& budget) {
    remove_common_twos(p);Integer content;
    for (const auto& x:p) if (x.sign()) {
        content=Integer::odd_gcd(std::move(content),x,budget);
        if (content.unit()) return;
    }
    if (!content.sign()) return;
    for (auto& x:p) x.divide_exact(content,budget);
}
// Convert a scalar cubic's four Bernstein coefficients to powers exactly.
template<class Budget> [[nodiscard]] inline Polynomial powers(const std::array<Integer,4>& d,Budget& budget) {
    const auto a=Integer::sub(d[1],d[0],budget),b=Integer::sub(d[2],d[1],budget),c=Integer::sub(d[3],d[2],budget);
    Polynomial p{d[0],a.times(3,budget),Integer::sub(b,a,budget).times(3,budget),
        Integer::add(Integer::sub(c,b,budget),Integer::sub(a,b,budget),budget)};
    trim(p);return p;
}
// Form an exact derivative of a degree-at-most-three polynomial.
template<class Budget> [[nodiscard]] inline Polynomial derivative(const Polynomial& p,Budget& budget) {
    Polynomial out;for (std::size_t i=1;i<p.size();++i) out.push_back(p[i].times(static_cast<unsigned>(i),budget));
    trim(out);return out;
}
// Evaluate the sign immediately inside the unit interval at either endpoint.
// At 1, the first nonzero Taylor coefficient has the extra (-1)^order sign.
template<class Budget> [[nodiscard]] inline int endpoint_sign(Polynomial p,bool right,Budget& budget) {
    if (!right) {for (const auto& x:p) if (x.sign()) return x.sign();return 0;}
    int direction=1;
    while (!p.empty()) {
        Integer sum;for (const auto& x:p) sum=Integer::add(sum,x,budget);
        if (sum.sign()) return direction*sum.sign();
        p=derivative(p,budget);direction=-direction;
    }
    return 0;
}
// Return the negative Euclidean remainder multiplied by a strictly positive integer.
// Pseudo-division uses |leading divisor| to preserve every Sturm sign.
template<class Budget> [[nodiscard]] inline Polynomial negative_remainder(Polynomial a,const Polynomial& b,Budget& budget) {
    if (b.empty()) throw std::logic_error("Zero exact contact divisor");
    if (b.size()==1U) return {};
    const auto lead=b.back().sign()>0?b.back():b.back().negated();
    while (a.size()>=b.size()) {
        const auto shift=a.size()-b.size();const auto factor=b.back().sign()>0?a.back():a.back().negated();
        for (auto& x:a) x=Integer::mul(x,lead,budget);
        for (std::size_t i=0;i<b.size();++i) a[shift+i]=Integer::sub(a[shift+i],Integer::mul(b[i],factor,budget),budget);
        trim(a);primitive(a,budget);
    }
    for (auto& x:a) x=x.negated();
    return a;
}
// Exact root count and a nonzero scalar multiple of gcd(P,P').
struct SturmResult {int roots;Polynomial gcd;};
// Count distinct open-interval roots using an exact Sturm sequence, including repeated roots.
template<class Budget> [[nodiscard]] inline SturmResult sturm_result(const Polynomial& p,Budget& budget) {
    if (p.empty()) throw std::logic_error("Zero exact contact polynomial");
    std::array<int,2> last{},changes{};
    // Add the signs of one Sturm polynomial at 0+ and 1-.
    const auto count=[&](const Polynomial& value) {
        for (std::size_t i=0;i<2U;++i) {
            const auto s=endpoint_sign(value,i!=0U,budget);
            if (s && last[i] && last[i]!=s) ++changes[i];
            if (s) last[i]=s;
        }
    };
    auto a=p,b=derivative(a,budget);primitive(a,budget);primitive(b,budget);count(a);
    while (!b.empty()) {count(b);auto c=negative_remainder(a,b,budget);a=std::move(b);b=std::move(c);}
    const auto n=changes[0]-changes[1];
    if (n<0 || static_cast<std::size_t>(n)>=p.size()) throw std::logic_error("Invalid exact contact root count");
    return {n,std::move(a)};
}
// Expose the distinct-root count for the scalar contact predicate.
template<class Budget> [[nodiscard]] inline int distinct_roots(const Polynomial& p,Budget& budget) {return sturm_result(p,budget).roots;}
// Each gcd with the derivative reduces every multiplicity by one. The
// alternating sum of distinct root counts is the number of odd roots.
template<class Budget> [[nodiscard]] inline bool no_odd_roots(Polynomial p,Budget& budget) {
    if (p.empty()) return false;
    int odd=0,sign=1;
    while (p.size()>1U) {
        auto r=sturm_result(p,budget);odd+=sign*r.roots;sign=-sign;
        if (r.gcd.empty() || r.gcd.size()>=p.size()) throw std::logic_error("Invalid exact contact gcd degree");
        p=std::move(r.gcd);
    }
    return odd==0;
}
// Prove a nonzero cubic never changes sign in the open interval.
// Equal one-sided endpoint signs and at most one distinct interior root suffice.
template<class Budget> [[nodiscard]] inline bool noncrossing(const std::array<Integer,4>& d,Budget& budget) {
    bool positive=false,negative=false;
    for (const auto& x:d) {positive|=x.sign()>0;negative|=x.sign()<0;}
    if (!positive || !negative) return positive || negative;
    const auto p=powers(d,budget);
    if (p.empty()) return false;
    return endpoint_sign(p,false,budget)==endpoint_sign(p,true,budget) && distinct_roots(p,budget)<=1;
}
// Certify nonnegative scalar Bernstein cubic on the closed unit interval.
// A positive one-sided sign and no odd interior roots exclude negative values.
template<class Budget> [[nodiscard]] inline bool nonnegative_cubic(const std::array<Integer,4>& d,Budget& budget) {
    if (d.front().sign()<0 || d.back().sign()<0) return false;
    if (std::all_of(d.begin(),d.end(),
            // The Bernstein basis is nonnegative on the unit interval.
            [](const Integer& v){return v.sign()>=0;})) return true;
    const auto p=powers(d,budget);
    return p.empty() || (endpoint_sign(p,false,budget)>0 && no_odd_roots(p,budget));
}
// Prove that a scalar cubic covers exactly its nondegenerate anchor interval.
// Controls outside that interval are permitted if the actual trace stays inside.
template<class Budget> [[nodiscard]] inline bool anchor_extent(const Curve& curve,bool y,Budget& budget) {
    const auto encoded=integer_pair(curve,curve).first;
    const std::size_t k=y?1U:0U;
    const auto delta=Integer::sub(encoded.back()[k],encoded.front()[k],budget);
    if (!delta.sign()) return false;
    const auto& lo=encoded[delta.sign()>0?0U:3U][k];
    const auto& hi=encoded[delta.sign()>0?3U:0U][k];
    std::array<Integer,4> lower,upper;
    for (std::size_t i=0;i<4U;++i) {
        lower[i]=Integer::sub(encoded[i][k],lo,budget);
        upper[i]=Integer::sub(hi,encoded[i][k],budget);
    }
    return nonnegative_cubic(lower,budget) && nonnegative_cubic(upper,budget);
}
// Check coordinate monotonicity of a Bernstein control stream.
[[nodiscard]] inline bool monotone_coordinate(const Curve& p,bool y) noexcept {
    // Select the scalar graph coordinate.
    const auto get=[y](VectorPoint v){return y?v.y:v.x;};
    const double first=get(p.front()),last=get(p.back());if (first==last) return false;
    for (std::size_t i=1;i<4U;++i) if (first<last?get(p[i])<get(p[i-1U]):get(p[i])>get(p[i-1U])) return false;
    return true;
}
// Certify noncrossing graph contacts with exactly matching monotone Cartesian
// parameter coordinates, without imposing any fixed coordinate lattice.
template<class Budget> [[nodiscard]] inline bool graph_noncrossing(const Curve& a,const Curve& other,Budget& budget) {
    for (const bool y:{false,true}) {
        auto b=other;
        if (!monotone_coordinate(a,y)) continue;
        // Read the shared graph coordinate, independent of the ordinate.
        const auto get=[y](VectorPoint p){return y?p.y:p.x;};
        if (get(a.front())==get(b.back()) && get(a.back())==get(b.front())) std::reverse(b.begin(),b.end());
        bool same=true;for (std::size_t i=0;i<4U;++i) same&=get(a[i])==get(b[i]);
        if (!same) continue;
        const auto [p,q]=integer_pair(a,b);std::array<Integer,4> d;
        const auto axis=y?0U:1U;for (std::size_t i=0;i<4U;++i) d[i]=Integer::sub(p[i][axis],q[i][axis],budget);
        return noncrossing(d,budget);
    }
    return false;
}
// Subtract two exact coordinate vectors.
template<class Budget> [[nodiscard]] inline IPoint subtract(const IPoint& a,const IPoint& b,Budget& budget) {
    return {Integer::sub(a[0],b[0],budget),Integer::sub(a[1],b[1],budget)};
}
// Exact signed cross product in the shared coordinate scale.
template<class Budget> [[nodiscard]] inline Integer cross(const IPoint& a,const IPoint& b,Budget& budget) {
    return Integer::sub(Integer::mul(a[0],b[1],budget),Integer::mul(a[1],b[0],budget),budget);
}
// Test an exact zero coordinate vector.
[[nodiscard]] inline bool zero(const IPoint& v) noexcept {return !v[0].sign() && !v[1].sign();}
// Certify shared monotone projection for arbitrary binary64 controls, including
// non-Cartesian axes and nonaffine shared parameter coordinates.
template<class Budget> [[nodiscard]] inline bool projected_noncrossing(const Curve& a,Curve b,Budget& budget) {
    const auto [p,initial]=integer_pair(a,b);auto q=initial;
    for (unsigned orientation=0;orientation<2U;++orientation) {
        if (orientation) std::reverse(q.begin(),q.end());
        std::array<IPoint,4> diffs;IPoint axis;
        for (std::size_t i=0;i<4U;++i) {diffs[i]=subtract(q[i],p[i],budget);if (zero(axis) && !zero(diffs[i])) axis=diffs[i];}
        if (zero(axis)) continue;
        bool parallel=true;for (const auto& d:diffs) if (cross(axis,d,budget).sign()) {parallel=false;break;}
        if (!parallel) continue;
        int direction=0;bool monotone=true;
        for (std::size_t i=1;i<4U;++i) {
            const auto sign=cross(axis,subtract(p[i],p[i-1U],budget),budget).sign();
            if (sign && direction && sign!=direction) {monotone=false;break;}
            if (sign) direction=sign;
        }
        if (!monotone || !direction) continue;
        std::array<Integer,4> d;const auto coordinate=axis[0].sign()?0U:1U;
        for (std::size_t i=0;i<4U;++i) d[i]=diffs[i][coordinate];
        if (noncrossing(d,budget)) return true;
    }
    return false;
}
// Multiply bounded-degree polynomials without changing their relative scale.
template<class Budget> [[nodiscard]] inline Polynomial product(const Polynomial& a,const Polynomial& b,Budget& budget) {
    if (a.empty() || b.empty()) return {};
    if (a.size()+b.size()>11U) throw std::length_error("Exact contact degree budget exceeded");
    Polynomial out(a.size()+b.size()-1U);
    for (std::size_t i=0;i<a.size();++i) for (std::size_t j=0;j<b.size();++j)
        out[i+j]=Integer::add(out[i+j],Integer::mul(a[i],b[j],budget),budget);
    trim(out);return out;
}
// Subtract a polynomial times an exact constant from another polynomial.
template<class Budget> inline void subtract_scaled(Polynomial& a,const Polynomial& b,const Integer& scale,Budget& budget) {
    if (a.size()<b.size()) a.resize(b.size());
    for (std::size_t i=0;i<b.size();++i) a[i]=Integer::sub(a[i],Integer::mul(b[i],scale,budget),budget);
    trim(a);
}
// Compute a nonzero scalar multiple of the polynomial GCD over the rationals.
// The GCD of two zero polynomials is represented by the empty polynomial.
template<class Budget> [[nodiscard]] inline Polynomial polynomial_gcd(Polynomial a,Polynomial b,Budget& budget) {
    if (a.size()<b.size()) std::swap(a,b);
    primitive(a,budget);primitive(b,budget);
    while (!b.empty()) {
        auto r=negative_remainder(a,b,budget);a=std::move(b);b=std::move(r);
    }
    return a;
}
// Determine whether two exact polynomials share an open-unit-interval root.
// A zero polynomial imposes no restriction; two zeros share every parameter.
template<class Budget> [[nodiscard]] inline bool common_open_root(Polynomial a,Polynomial b,Budget& budget) {
    const auto gcd=polynomial_gcd(std::move(a),std::move(b),budget);
    return gcd.empty() || (gcd.size()>1U && distinct_roots(gcd,budget)>0);
}
// Check the implicit polynomial at both closed-interval endpoints.
template<class Budget> [[nodiscard]] inline bool nonzero_endpoints(const Polynomial& p,Budget& budget) {
    if (p.empty() || !p.front().sign()) return false;
    Integer last;for (const auto& c:p) last=Integer::add(last,c,budget);
    return last.sign()!=0;
}
// Test whether an owner endpoint is visited at any interior parameter of B.
template<class Budget> [[nodiscard]] inline bool endpoint_visited(Polynomial x,Polynomial y,
        const Integer& px,const Integer& py,Budget& budget) {
    if (x.empty()) x.resize(1U);
    if (y.empty()) y.resize(1U);
    x[0]=Integer::sub(x[0],px,budget);y[0]=Integer::sub(y[0],py,budget);
    trim(x);trim(y);
    return common_open_root(std::move(x),std::move(y),budget);
}
// Certify noncrossing contact with a cubic graph whose projection is affine.
// Substitute the other curve's arbitrary cubic projection into its ordinate;
// the degree-nine exact polynomial detects irrational even-order contacts.
template<class Budget> [[nodiscard]] inline bool affine_graph_noncrossing(const Curve& graph,const Curve& other,Budget& budget) {
    const auto [a,b]=integer_pair(graph,other);
    const auto d0=subtract(subtract(a[2],a[1],budget),subtract(a[1],a[0],budget),budget);
    const auto d1=subtract(subtract(a[3],a[2],budget),subtract(a[2],a[1],budget),budget);
    const auto axis=zero(d0)?d1:d0;
    if (zero(axis) || cross(d0,d1,budget).sign()) return false;
    auto delta=cross(axis,subtract(a[3],a[0],budget),budget);
    const int direction=delta.sign();if (!direction) return false;
    if (direction<0) delta=delta.negated();
    std::array<Integer,4> projection,ordinate,base;
    bool enclosed=true;
    const auto coord=axis[0].sign()?0U:1U;
    for (std::size_t i=0;i<4U;++i) {
        auto v=cross(axis,subtract(b[i],a[0],budget),budget);
        if (direction<0) v=v.negated();
        // The hull is a cheap endpoint exclusion, not a prerequisite.
        if (v.sign()<=0 || Integer::sub(delta,v,budget).sign()<=0) enclosed=false;
        projection[i]=std::move(v);
        ordinate[i]=Integer::sub(b[i][coord],a[0][coord],budget);
        base[i]=Integer::sub(a[i][coord],a[0][coord],budget);
    }
    const auto x=powers(projection,budget),y=powers(ordinate,budget),p=powers(base,budget);
    const auto delta2=Integer::mul(delta,delta,budget),delta3=Integer::mul(delta2,delta,budget);
    Polynomial f=y;for (auto& v:f) v=Integer::mul(v,delta3,budget);
    auto power=x;
    for (std::size_t i=1;i<p.size();++i) {
        const auto scale=i==1U?Integer::mul(p[i],delta2,budget):i==2U?Integer::mul(p[i],delta,budget):p[i];
        subtract_scaled(f,power,scale,budget);
        if (i+1U<p.size()) power=product(power,x,budget);
    }
    if (!nonzero_endpoints(f,budget)) return false;
    if (!enclosed && (endpoint_visited(x,y,Integer{},Integer{},budget) ||
            endpoint_visited(x,y,delta,base.back(),budget))) return false;
    remove_common_twos(f);return no_odd_roots(std::move(f),budget);
}
// Certify regular noncrossing contacts for a cubic with quadratic projection.
// Eliminate its parameter using X=A*s*s+B*s and a cubic ordinate.
// Exact endpoint exclusion and local singularity classification remove the
// need for global projection monotonicity or a constant branch separator.
template<class Budget> [[nodiscard]] inline bool quadratic_graph_noncrossing(const Curve& graph,const Curve& other,Budget& budget) {
    const auto [a,b]=integer_pair(graph,other);
    const auto d0=subtract(subtract(a[2],a[1],budget),subtract(a[1],a[0],budget),budget);
    const auto d1=subtract(subtract(a[3],a[2],budget),subtract(a[2],a[1],budget),budget);
    const auto axis=subtract(d1,d0,budget);
    if (zero(axis)) return false;
    auto delta=cross(axis,subtract(a[3],a[0],budget),budget);
    const int direction=delta.sign();
    if (direction<0) delta=delta.negated();
    const auto coord=axis[0].sign()?0U:1U;
    std::array<Integer,4> gx,gy,bx,by;
    bool enclosed=direction!=0;
    for (std::size_t i=0;i<4U;++i) {
        auto x=cross(axis,subtract(a[i],a[0],budget),budget);
        auto v=cross(axis,subtract(b[i],a[0],budget),budget);
        if (direction<0) {x=x.negated();v=v.negated();}
        if (v.sign()<=0 || Integer::sub(delta,v,budget).sign()<=0) enclosed=false;
        gx[i]=std::move(x);bx[i]=std::move(v);
        gy[i]=Integer::sub(a[i][coord],a[0][coord],budget);
        by[i]=Integer::sub(b[i][coord],a[0][coord],budget);
    }
    const auto x=powers(gx,budget),y=powers(gy,budget);
    if (x.size()!=3U || y.size()!=4U) return false;
    const auto& A=x[2];const auto& B=x[1];
    const auto a2=Integer::mul(A,A,budget),ab=Integer::mul(A,B,budget),b2=Integer::mul(B,B,budget);
    // Y*A^2=R(X)+S(X)*s with R linear and S affine in X.
    const auto r=Integer::sub(Integer::mul(A,y[2],budget),Integer::mul(B,y[3],budget),budget);
    const auto s0=Integer::add(Integer::sub(Integer::mul(a2,y[1],budget),Integer::mul(ab,y[2],budget),budget),Integer::mul(b2,y[3],budget),budget);
    const auto s1=Integer::mul(A,y[3],budget);
    int branch=0;bool regular_hull=true;
    for (const auto& v:bx) {
        const auto sign=Integer::add(s0,Integer::mul(s1,v,budget),budget).sign();
        if (!sign || (branch && sign!=branch)) {regular_hull=false;break;}
        branch=sign;
    }
    const auto X=powers(bx,budget),Y=powers(by,budget);
    Polynomial S{s0};subtract_scaled(S,X,s1.negated(),budget);
    auto V=Y;for (auto& v:V) v=Integer::mul(v,a2,budget);
    subtract_scaled(V,X,r,budget);
    // F=A*V^2+B*V*S-X*S^2. If S!=0 at a zero of F, (X,V/S) are
    // local coordinates and F/S^2=A*s^2+B*s-X has nonzero gradient.
    auto F=product(V,V,budget);for (auto& v:F) v=Integer::mul(v,A,budget);
    subtract_scaled(F,product(V,S,budget),B.negated(),budget);
    subtract_scaled(F,product(X,product(S,S,budget),budget),Integer(1,0),budget);
    if (!nonzero_endpoints(F,budget)) return false;
    if (!enclosed && (endpoint_visited(X,Y,gx.front(),gy.front(),budget) ||
            endpoint_visited(X,Y,gx.back(),gy.back(),budget))) return false;
    remove_common_twos(F);
    if (!regular_hull) {
        // S=V=0 is the only possible singular point. At S=0, F=A*V^2;
        // gcd(S,V) also retains the minimum of their local root orders.
        auto singular=polynomial_gcd(S,V,budget);
        if (singular.empty()) return false;
        if (singular.size()>1U && distinct_roots(singular,budget)>0) {
            // D=B^2+4*A*X at X=-s0/s1 distinguishes the three real cases.
            // D<0 has no real owner parameter. D=0 gives an ordinary cusp:
            // 4*A*F=(2*A*V+B*S)^2-D*S^2 and S is proportional to D.
            // Its sign distinguishes the two local components at the cusp.
            const auto numerator=Integer::sub(Integer::mul(b2,s1,budget),
                Integer::mul(A,s0,budget).times(4U,budget),budget);
            if (numerator.sign()*s1.sign()>0) {
                // A real node has two regular local branches. Exclude an
                // out-of-domain node, or certify even minimum branch order.
                Polynomial owner{s0};subtract_scaled(owner,x,s1.negated(),budget);
                const bool outside=nonzero_endpoints(owner,budget) && distinct_roots(owner,budget)==0;
                // The two analytic factors V-s_+(X)*S and V-s_-(X)*S
                // are related to (V,S) by a locally invertible matrix.
                // Their minimum order equals ord(gcd(V,S)). If that and
                // the sum of orders (ord F) are even, both orders are even.
                if (!outside && !no_odd_roots(std::move(singular),budget)) return false;
            }
        }
    }
    return no_odd_roots(std::move(F),budget);
}
// Certify a noncrossing interior contact with a finite straight segment.
// A strict projection enclosure excludes endpoint/interior junctions, which
// must still enter the ordinary arrangement splitter.
template<class Budget> [[nodiscard]] inline bool line_noncrossing(const Curve& line,const Curve& curve,Budget& budget) {
    const bool y=line.front().x==line.back().x;
    if (!monotone_coordinate(line,y)) return false;
    // Select a nonconstant line coordinate for the enclosure test.
    const auto get=[y](VectorPoint v){return y?v.y:v.x;};
    const double lo=std::min(get(line.front()),get(line.back())),hi=std::max(get(line.front()),get(line.back()));
    for (const auto p:curve) if (!(get(p)>lo && get(p)<hi)) return false;
    const auto [p,q]=integer_pair(line,curve);
    if (determinant(p[0],p[3],p[1],budget).sign() || determinant(p[0],p[3],p[2],budget).sign()) return false;
    std::array<Integer,4> d;for (std::size_t i=0;i<4U;++i) d[i]=determinant(p[0],p[3],q[i],budget);
    if (!d.front().sign() || !d.back().sign()) return false;
    return noncrossing(d,budget);
}
// Prove an exact collinear trace, including backtracking, on an arbitrary binary64 support line.
template<class Budget> [[nodiscard]] inline bool collinear(const Curve& p,Budget& budget) {
    std::size_t end=3U;
    while (end && p[end].x==p[0].x && p[end].y==p[0].y) --end;
    if (!end) return true;
    const auto encoded=integer_pair(p,p).first;
    for (std::size_t i=1;i<4U;++i) if (i!=end && determinant(encoded[0],encoded[end],encoded[i],budget).sign()) return false;
    return true;
}
} // namespace cs::curve_contact
