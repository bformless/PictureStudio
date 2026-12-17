#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace cs {
// Three monotone response knots at normalized inputs 0, 0.5 and 1.
struct PressureCurve {
    double minimum=0,midpoint=.5,maximum=1;
    // Exact preference comparison; the identity preserves legacy brush behavior.
    bool operator==(const PressureCurve&) const=default;
    // Validate before a curve can enter gesture state or a persisted record.
    void validate() const {
        if (!(minimum>=0 && minimum<=midpoint && midpoint<=maximum && maximum<=1))
            throw std::invalid_argument("Pressure response knots must be finite, monotone and in [0,1]");
    }
    // Evaluate a validated curve and input; preserve the identity without arithmetic.
    [[nodiscard]] double at(double pressure) const noexcept {
        if (*this==PressureCurve{}) return pressure;
        return pressure<=.5?std::lerp(minimum,midpoint,2*pressure):std::lerp(midpoint,maximum,2*pressure-1);
    }
};
// Separate appearance modulation from the raw device signal used for GIH rank selection.
struct PressureResponse {
    PressureCurve diameter,opacity;
    // Compare the entire reusable response preference.
    bool operator==(const PressureResponse&) const=default;
    // Enforce both channel contracts before use.
    void validate() const {diameter.validate();opacity.validate();}
};
// Reject invalid device pressure before any gesture state or pixels change.
inline void validate_brush_pressure(double pressure) {
    if (!(pressure>=0 && pressure<=1)) throw std::invalid_argument("Brush pressure must be normalized to [0,1]");
}
// Quantize a validated size factor to discrete pixel extent; zero means no footprint.
[[nodiscard]] inline int pressure_extent(int nominal,double factor) noexcept {
    return factor==0?0:std::max(1,static_cast<int>(std::lround(static_cast<double>(nominal)*factor)));
}
// Modulate existing quantized coverage; the identity preserves legacy bytes.
[[nodiscard]] inline unsigned pressure_coverage(unsigned coverage,double factor) noexcept {
    return factor==1?coverage:static_cast<unsigned>(std::lround(static_cast<double>(coverage)*factor));
}
// A missing or out-of-domain rotation is not a usable sensor sample.
[[nodiscard]] inline bool valid_pen_rotation(double degrees) noexcept {return degrees>=0 && degrees<360;}
// Interpolate the shortest circular arc; exact half turns use positive rotation.
[[nodiscard]] inline double interpolate_pen_rotation(double a,double b,double t) noexcept {
    if (t==0) return a;
    if (t==1) return b;
    double delta=b-a;
    if (delta>180) delta-=360;
    if (delta<=-180) delta+=360;
    double angle=a+delta*t;
    if (angle<0) angle+=360;
    if (angle>=360) angle-=360;
    return angle;
}
} // namespace cs
