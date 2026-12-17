#pragma once

#include "raster.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace cs {

// A checked pixel size, relative to the original canvas during one resize operation.
struct ResizeDimensions { int width=0, height=0; };

// Round a positive rational to the nearest pixel (ties up), with a one-pixel minimum.
[[nodiscard]] inline std::optional<int> resize_ratio_dimension(int source, int numerator, int denominator) noexcept {
    if (source<1 || source>max_dimension || numerator<1 || numerator>max_dimension ||
        denominator<1 || denominator>max_dimension) return {};
    const auto product=static_cast<std::int64_t>(source)*numerator;
    const auto rounded=std::max<std::int64_t>(1,(product+denominator/2)/denominator);
    if (rounded>max_dimension) return {};
    return static_cast<int>(rounded);
}

// Exact whole percentages from 1/100 to 100 times the original.
inline constexpr int resize_percent_min=1,resize_percent_max=10000;
// Each axis is rounded independently, with positive half ties rounded up.
[[nodiscard]] inline std::optional<ResizeDimensions> resize_preset(ResizeDimensions original,int percent) noexcept {
    if (!valid_image_dimensions(original.width,original.height) ||
        percent<resize_percent_min || percent>resize_percent_max) return {};
    const auto w=resize_ratio_dimension(original.width,percent,100);
    const auto h=resize_ratio_dimension(original.height,percent,100);
    if (!w || !h || !valid_image_dimensions(*w,*h)) return {};
    return ResizeDimensions{*w,*h};
}

// Apply a custom percentage to both original axes, rejecting overflow before narrowing.
[[nodiscard]] inline std::optional<ResizeDimensions> resize_percentage(ResizeDimensions original,double percent) noexcept {
    if (!std::isfinite(percent) || percent!=std::trunc(percent) ||
        percent<resize_percent_min || percent>resize_percent_max) return {};
    return resize_preset(original,static_cast<int>(percent));
}

// Calculate the dependent dimension from the original aspect ratio, not a rounded intermediate.
[[nodiscard]] inline std::optional<ResizeDimensions> resize_locked(ResizeDimensions original,int edited,bool width) noexcept {
    if (!valid_image_dimensions(original.width,original.height) || edited<1 || edited>max_dimension) return {};
    const auto other=width?resize_ratio_dimension(original.height,edited,original.width):
                           resize_ratio_dimension(original.width,edited,original.height);
    if (!other) return {};
    const ResizeDimensions result=width?ResizeDimensions{edited,*other}:ResizeDimensions{*other,edited};
    if (!valid_image_dimensions(result.width,result.height)) return {};
    return result;
}

// Find the largest permissible edited axis; the dependent rounded dimension is monotonic.
[[nodiscard]] inline int resize_slider_limit(ResizeDimensions original,bool width,bool constrain) noexcept {
    if (!constrain) return max_dimension;
    if (!valid_image_dimensions(original.width,original.height)) return 1;
    int lo=1,hi=max_dimension;
    while (lo<hi) {
        const int mid=lo+(hi-lo+1)/2;
        if (resize_locked(original,mid,width)) lo=mid;
        else hi=mid-1;
    }
    return lo;
}

inline constexpr int resize_slider_steps=1000;

// A logarithmic drag range covers both tiny images and large enlargements.
[[nodiscard]] inline int resize_slider_dimension(int position,int maximum) noexcept {
    maximum=std::clamp(maximum,1,max_dimension);
    if (position<=0 || maximum==1) return 1;
    if (position>=resize_slider_steps) return maximum;
    return std::clamp(static_cast<int>(std::lround(std::exp(std::log(static_cast<double>(maximum))*
        (static_cast<double>(position)/resize_slider_steps)))),1,maximum);
}

// Place the drag thumb near an exact numeric dimension without altering that dimension.
[[nodiscard]] inline int resize_slider_position(int dimension,int maximum) noexcept {
    maximum=std::clamp(maximum,1,max_dimension);
    if (dimension<=1 || maximum==1) return 0;
    if (dimension>=maximum) return resize_slider_steps;
    return std::clamp(static_cast<int>(std::lround(resize_slider_steps*
        std::log(static_cast<double>(dimension))/std::log(static_cast<double>(maximum)))),0,resize_slider_steps);
}

} // namespace cs
