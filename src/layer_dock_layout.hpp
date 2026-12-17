#pragma once

#include <algorithm>

namespace cs {

// Describe a bounded layer dock that never overlaps the canvas scrollbar or status strip.
struct LayerDockLayout {
    int list_top = 0;
    int list_height = 0;
    int buttons_y = 0;
    bool show_buttons = false;
};

// Fit a scrollable layer list and four rows of actions into the usable client height.
[[nodiscard]] constexpr LayerDockLayout layer_dock_layout(int list_top, int bottom) noexcept {
    constexpr int margin = 8;
    constexpr int actions_height = 128; // Four 29-pixel rows on a 33-pixel pitch.
    constexpr int gap = 4;
    constexpr int minimum_list = 40;
    const int usable = (std::max)(0, bottom - list_top - margin);
    const bool buttons = usable >= actions_height + gap + minimum_list;
    const int list_height = buttons ? usable - actions_height - gap : usable;
    return {list_top, list_height, list_top + list_height + gap, buttons};
}

} // namespace cs
