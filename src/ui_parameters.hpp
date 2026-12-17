#pragma once

#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace cs {

// Describe a native input independently of its platform widget.
struct UiField {
    enum class Kind { Number, Choice, Check, IntegerSlider };
    std::wstring label;
    Kind kind=Kind::Number;
    std::vector<std::wstring> choices;
    int first=0,last=0,units=1;
};

// A freely editable finite numerical value; the caller checks its domain.
[[nodiscard]] inline UiField ui_number(std::wstring label) {
    return {std::move(label),UiField::Kind::Number,{},0,0};
}
// A closed ordered enumeration with the original numerical identifiers.
[[nodiscard]] inline UiField ui_choice(std::wstring label,std::vector<std::wstring> choices,int first=0) {
    if (choices.empty() || choices.size()>256U || first>std::numeric_limits<int>::max()-static_cast<int>(choices.size()-1U))
        throw std::invalid_argument("Invalid parameter choices");
    const int last=first+static_cast<int>(choices.size()-1U);
    return {std::move(label),UiField::Kind::Choice,std::move(choices),first,last};
}
// A two-state setting with explicit checked and unchecked values.
[[nodiscard]] inline UiField ui_check(std::wstring label) {
    return {std::move(label),UiField::Kind::Check,{},0,1};
}
// A bounded integer setting with a trackbar and synchronized numeric input.
[[nodiscard]] inline UiField ui_slider(std::wstring label,int first,int last) {
    if (first< -100000 || first>last || last>100000) throw std::invalid_argument("Invalid slider bounds");
    return {std::move(label),UiField::Kind::IntegerSlider,{},first,last};
}
// Offer a drag interval without narrowing the accepted typed domain.
[[nodiscard]] inline UiField ui_drag(std::wstring label,int low,int high,int units=1) {
    if (units<1 || units>1000000) throw std::invalid_argument("Invalid slider scale");
    auto field=ui_slider(std::move(label),low,high);
    field.kind=UiField::Kind::Number;field.units=units;
    return field;
}
// Bound the visual thumb before conversion; exact text remains authoritative.
[[nodiscard]] inline int ui_thumb(const UiField& field,double value) noexcept {
    if (!std::isfinite(value) || value<=double(field.first)/field.units) return field.first;
    if (value>=double(field.last)/field.units) return field.last;
    return static_cast<int>(std::round(value*field.units));
}
// Reject invalid initial and committed values; never silently round enum IDs.
[[nodiscard]] inline bool ui_field_accepts(const UiField& field,double value) noexcept {
    if (!std::isfinite(value)) return false;
    if (field.kind==UiField::Kind::Number) return true;
    return value>=field.first && value<=field.last && value==std::trunc(value);
}
// Map a widget index back to the existing model ID with a checked boundary.
[[nodiscard]] inline std::optional<double> ui_choice_value(const UiField& field,std::size_t index) noexcept {
    if (field.kind!=UiField::Kind::Choice || index>=field.choices.size()) return std::nullopt;
    return static_cast<double>(field.first)+static_cast<double>(index);
}
// Shared names keep native lists and model enum ordering explicit.
[[nodiscard]] inline UiField ui_blend() {
    return ui_choice(L"Blend mode",{L"Normal",L"Multiply",L"Screen",L"Overlay",L"Darken",L"Lighten",L"Hard light",L"Difference",L"Exclusion",L"Color dodge",L"Color burn",L"Soft light",L"Hue",L"Saturation",L"Color",L"Luminosity"});
}
// Match the existing point-effect identifiers without changing stored values.
[[nodiscard]] inline UiField ui_point_effect() {
    return ui_choice(L"Effect",{L"Grayscale",L"Invert",L"Sepia",L"Brighten",L"Darken",L"Contrast",L"Desaturate",L"Saturate"});
}
// Spatial kinds begin at one; zero is the first point-effect identifier.
[[nodiscard]] inline UiField ui_spatial_effect() {
    return ui_choice(L"Spatial effect",{L"Box blur",L"Outer glow",L"Drop shadow",L"Inner glow",L"Inner shadow"},1);
}
// Specify alignment independently of the text content.
[[nodiscard]] inline UiField ui_alignment() {
    return ui_choice(L"Alignment",{L"Start / left",L"Center",L"End / right"});
}
// Choose a numbered slot or entry without typing a numeric command.
[[nodiscard]] inline UiField ui_slots(std::wstring label,std::size_t count) {
    if (!count || count>256U) throw std::invalid_argument("Invalid slot count");
    std::vector<std::wstring> names;names.reserve(count);
    for (std::size_t i=0;i<count;++i) names.push_back(std::to_wstring(i+1U));
    return ui_choice(std::move(label),std::move(names),1);
}

} // namespace cs
