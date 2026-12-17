#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include "raster.hpp"
#include "viewport_zoom.hpp"

namespace cs {

inline constexpr int dock_min_width=180,dock_max_width=600,dock_default_width=264;
inline constexpr unsigned dock_panel_count=9;

// Store the per-user dock settings independently of any document.
struct DockPreferences {
    bool classic=true,panels=true;
    unsigned panel=0;
    int width=dock_default_width;
    // Compare the entire staged configuration before persistence.
    bool operator==(const DockPreferences&) const=default;
};

// Encode an explicitly versioned DWORD with a validated panel and requested width.
[[nodiscard]] constexpr std::uint32_t encode_dock_preferences(DockPreferences prefs) {
    if (prefs.panel>=dock_panel_count||prefs.width<dock_min_width||prefs.width>dock_max_width)
        throw std::invalid_argument("Invalid dock preferences");
    return 0x43530000U|(static_cast<std::uint32_t>(prefs.width)<<6U)|
        (prefs.classic?16U:0U)|(prefs.panels?32U:0U)|prefs.panel;
}

// Reject unknown versions and invalid fields instead of applying partial settings.
[[nodiscard]] constexpr DockPreferences decode_dock_preferences(std::uint32_t value) {
    if ((value&0xffff0000U)!=0x43530000U) throw std::invalid_argument("Unknown dock preference version");
    const DockPreferences prefs{(value&16U)!=0U,(value&32U)!=0U,value&15U,static_cast<int>((value>>6U)&1023U)};
    if (encode_dock_preferences(prefs)!=value) throw std::invalid_argument("Invalid dock preference record");
    return prefs;
}

// Describe the classic and wide editor layouts in physical client pixels.
struct StudioLayout {
    int top{}, bottom{}, canvas_right{}, panel_left{}, panel_right{}, tools_left{}, tools_right{};
};

// Reserve the right-hand tool palette separately from the properties panel.
[[nodiscard]] constexpr StudioLayout studio_layout(int width, int height, int scroll_w,
    int scroll_h, int status, bool classic, bool panels,int dock_width=dock_default_width) noexcept {
    width=std::max(0,width); height=std::max(0,height);
    scroll_w=std::clamp(scroll_w,0,width); scroll_h=std::clamp(scroll_h,0,height);
    status=std::clamp(status,0,height-scroll_h);
    const int top=std::min(classic?104:180,height-scroll_h-status);
    const int bottom=height-scroll_h-status;
    const int available=width-scroll_w;
    const int tools=classic && panels?std::min(136,available/3):0;
    const int properties=panels?std::min(std::clamp(dock_width,dock_min_width,dock_max_width),(available-tools)/2):0;
    const int panel_right=width-tools;
    const int panel_left=panel_right-properties;
    return {top,bottom,panel_left-scroll_w,panel_left,panel_right,panel_right,width};
}

// Describe one two-column square tool cell, or an empty cell if it cannot fit.
struct StudioCell { int x{},y{},side{}; };

// Keep all fifteen actions inside the dock at the supported minimum window size.
[[nodiscard]] constexpr StudioCell studio_tool_cell(StudioLayout layout,int index) noexcept {
    constexpr int gap=4, margin=4, rows=8;
    if (index<0 || index>=15) return {};
    const int width=layout.tools_right-layout.tools_left;
    const int height=layout.bottom-layout.top;
    const int side=std::min({64,(width-2*margin-gap)/2,(height-2*margin-(rows-1)*gap)/rows});
    if (side<24) return {};
    return {layout.tools_left+(width-2*side-gap)/2+(index%2)*(side+gap),
        layout.top+margin+(index/2)*(side+gap),side};
}

// Validate a nonempty half-open region without overflowing signed coordinates.
[[nodiscard]] constexpr bool studio_region(Rect r,int width,int height) noexcept {
    return width>0 && height>0 && r.x>=0 && r.y>=0 && r.w>0 && r.h>0 &&
        r.x<=width && r.y<=height && r.w<=width-r.x && r.h<=height-r.y;
}

// Center a selected source rectangle; preserve the aspect ratio and zoom limits.
[[nodiscard]] inline std::optional<ViewportZoom> fit_region(Rect region,int viewport_w,
    int viewport_h,int viewport_top) noexcept {
    if (region.w<=0 || region.h<=0 || viewport_w<=32 || viewport_h<=32) return std::nullopt;
    const double scale=std::clamp(std::min((viewport_w-32.0)/region.w,
        (viewport_h-32.0)/region.h),min_viewport_zoom,max_viewport_zoom);
    // Bound the viewport transform before converting to the integer display coordinates.
    const auto origin=[](double value) noexcept {
        return static_cast<int>(std::clamp(std::round(value),-100'000'000.0,100'000'000.0));
    };
    return ViewportZoom{scale,origin(viewport_w/2.0-(region.x+region.w/2.0)*scale),
        origin(viewport_top+viewport_h/2.0-(region.y+region.h/2.0)*scale)};
}

// Snap a bounded image-space coordinate to the nearest grid intersection.
[[nodiscard]] constexpr int snap_grid(int coordinate,int step) noexcept {
    if (step<=0) return coordinate;
    const std::int64_t magnitude=coordinate<0?-static_cast<std::int64_t>(coordinate):coordinate;
    const auto rounded=((magnitude+step/2)/step)*step;
    return static_cast<int>(std::clamp(coordinate<0?-rounded:rounded,
        static_cast<std::int64_t>((std::numeric_limits<int>::min)()),
        static_cast<std::int64_t>((std::numeric_limits<int>::max)())));
}

// Pick a visible grid interval that avoids a dense overlay at low zoom.
[[nodiscard]] inline int display_grid_step(int step,double scale) noexcept {
    if (step<=0 || !std::isfinite(scale) || scale<=0.0) return 0;
    while (step*scale<8.0 && step<=max_dimension/2) step*=2;
    return step*scale>=8.0?step:0;
}

} // namespace cs
