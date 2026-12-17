#pragma once

#include "document.hpp"
#include "rich_text_spans.hpp"
#include <array>
#include <cmath>
#include <optional>
#include <string_view>

namespace cs {
// Return the UTF-16 and byte boundaries used by the source editor, including empty drafts.
[[nodiscard]] inline TextClusterBoundaries editor_boundaries(const std::string& text) {
    return text.empty()?TextClusterBoundaries{{0},{0}}:text_cluster_boundaries(text);
}
// Check UTF-16 replacement length without wrapping unsigned offsets or sizes.
[[nodiscard]] inline constexpr bool editor_replacement_fits(std::size_t length,std::size_t first,std::size_t last,std::size_t inserted) noexcept {
    constexpr std::size_t limit=4096;
    return length<=limit && first<=last && last<=length && inserted<=limit-(length-(last-first));
}
// Convert the document em size (96 px/in) to the Rich Edit unit (1440 twips/in).
[[nodiscard]] inline int editor_size_twips(double height) {
    if (!std::isfinite(height) || height<1 || height>512) throw std::invalid_argument("Font size must be 1..512 document px");
    return static_cast<int>(std::lround(15.0*height));
}
// Normalize native paragraph separators without changing grapheme indices.
[[nodiscard]] inline std::wstring editor_newlines(std::wstring_view text) {
    std::wstring out;out.reserve(text.size());
    for (std::size_t i=0;i<text.size();++i) {
        if (text[i]==L'\r' || text[i]==L'\n') {
            out.push_back(L'\r');if (text[i]==L'\r' && i+1U<text.size() && text[i+1U]==L'\n') ++i;
        } else out.push_back(text[i]);
    }
    return out;
}
// Return the paragraph character defaults without consulting range overrides.
[[nodiscard]] inline TextCharacterStyle editor_default_style(const VectorTypography& t) {
    return {t.family,t.height,t.weight,t.italic,t.underline,t.strikeout};
}
// Move an interior caret to the next grapheme boundary; expand a nonempty selection.
// This is used for explicit programmatic replacement, not an OS-wide IME policy.
[[nodiscard]] inline std::pair<unsigned,unsigned> editor_safe_selection(std::span<const unsigned> offsets,unsigned first,unsigned last) {
    if (offsets.empty()||offsets.front()!=0U||first>last||last>offsets.back()||
        std::adjacent_find(offsets.begin(),offsets.end(),std::greater_equal<unsigned>())!=offsets.end())
        throw std::invalid_argument("Invalid editor selection");
    if (first==last) {const auto at=*std::lower_bound(offsets.begin(),offsets.end(),first);return {at,at};}
    const auto [a,b]=expand_text_range(offsets,first,last);return {offsets[a],offsets[b]};
}
// Return the insertion style immediately before a caret (the first grapheme at zero).
[[nodiscard]] inline TextCharacterStyle editor_caret_style(const VectorTypography& t,std::span<const unsigned> offsets,unsigned caret) {
    static_cast<void>(editor_safe_selection(offsets,caret,caret));
    validate_text_spans(t.spans,offsets.size()-1U);
    if (offsets.size()==1U) return editor_default_style(t);
    const auto at=std::lower_bound(offsets.begin(),offsets.end(),caret);
    const auto index=at==offsets.begin()?0U:static_cast<unsigned>(at-offsets.begin()-1);
    return text_style_at(t,index);
}
// Summarize a projected style field across default gaps and explicit grapheme runs.
template<class T,class Project> [[nodiscard]] inline std::optional<T> editor_common_field(const VectorTypography& t,
    std::span<const unsigned> offsets,unsigned first,unsigned last,Project project) {
    if (first==last) {
        return std::optional<T>{std::in_place,project(editor_caret_style(t,offsets,first))};
    }
    static_cast<void>(editor_safe_selection(offsets,first,last));
    const auto [a,b]=expand_text_range(offsets,first,last);
    validate_text_spans(t.spans,offsets.size()-1U);
    const T value=project(text_style_at(t,a));const T base=project(editor_default_style(t));unsigned covered=a;
    for (const auto& span:t.spans) {
        if (span.last<=a) continue;
        if (span.first>=b) break;
        if ((covered<span.first&&base!=value)||project(span.style)!=value) return std::nullopt;
        covered=std::min(span.last,b);
    }
    if (covered<b&&base!=value) return std::nullopt;
    return std::optional<T>{std::in_place,value};
}
// An empty result means mixed families rather than a chosen first character.
[[nodiscard]] inline std::optional<std::string> editor_common_family(const VectorTypography& t,std::span<const unsigned> offsets,unsigned first,unsigned last) {
    // Select only the family field; weight, size and decoration do not affect it.
    return editor_common_field<std::string>(t,offsets,first,last,[](const TextCharacterStyle& style){return style.family;});
}
// Distinguish mixed ink from a common explicit color or common inherited fill.
[[nodiscard]] inline std::optional<std::optional<Pixel>> editor_common_ink(const VectorTypography& t,std::span<const unsigned> offsets,unsigned first,unsigned last) {
    // Preserve the inner null that means object fill inheritance.
    return editor_common_field<std::optional<Pixel>>(t,offsets,first,last,[](const TextCharacterStyle& style){return style.color;});
}
// Report the precise common em size; an empty optional denotes a mixed selection.
[[nodiscard]] inline std::optional<double> editor_selection_size(const VectorTypography& t,std::span<const unsigned> offsets,unsigned first,unsigned last) {
    // Use the same validated mixed-field reduction as family and ink.
    return editor_common_field<double>(t,offsets,first,last,[](const TextCharacterStyle& style){return style.height;});
}
// Report the uniform or mixed state of each character toggle over a selection.
enum class EditorToggle { Off, On, Mixed };
using EditorToggles=std::array<EditorToggle,4>;

// Encode bold, italic, underline and strikeout in a common order.
[[nodiscard]] inline unsigned editor_toggle_bits(const TextCharacterStyle& style) noexcept {
    return (style.weight>=600U?1U:0U)|(style.italic?2U:0U)|(style.underline?4U:0U)|(style.strikeout?8U:0U);
}

// Convert the intersection and union of selected attributes into tri-state values.
[[nodiscard]] inline EditorToggles editor_toggle_summary(unsigned intersection,unsigned combined) noexcept {
    EditorToggles result{};
    for (unsigned i=0;i<result.size();++i) {
        const unsigned bit=1U<<i;
        result[i]=(intersection&bit)?EditorToggle::On:(combined&bit)?EditorToggle::Mixed:EditorToggle::Off;
    }
    return result;
}

// Summarize a single effective caret or insertion style.
[[nodiscard]] inline EditorToggles editor_style_toggles(const TextCharacterStyle& style) noexcept {
    const unsigned bits=editor_toggle_bits(style);return editor_toggle_summary(bits,bits);
}

// Traverse canonical runs and default gaps, including partial grapheme selections.
[[nodiscard]] inline EditorToggles editor_selection_toggles(const VectorTypography& t,std::span<const unsigned> offsets,unsigned first,unsigned last) {
    if (first==last) return editor_style_toggles(editor_caret_style(t,offsets,first));
    static_cast<void>(editor_safe_selection(offsets,first,last));
    const auto [a,b]=expand_text_range(offsets,first,last);
    validate_text_spans(t.spans,offsets.size()-1U);
    const unsigned base=editor_toggle_bits(editor_default_style(t));
    unsigned intersection=15U,combined=0U,covered=a;
    // Include a nonempty interval's effective flags in both reductions.
    const auto include=[&](unsigned bits) noexcept {intersection&=bits;combined|=bits;};
    for (const auto& span:t.spans) {
        if (span.last<=a) continue;
        if (span.first>=b) break;
        if (covered<span.first) include(base);
        include(editor_toggle_bits(span.style));covered=std::min(span.last,b);
    }
    if (covered<b) include(base);
    return editor_toggle_summary(intersection,combined);
}

// A partial character patch changes only explicitly present fields, including false.
struct EditorStylePatch {
    std::optional<std::string> family;
    std::optional<std::optional<Pixel>> color; // Engaged inner null clears an explicit range ink.
    std::optional<double> height;
    std::optional<unsigned> weight;
    std::optional<bool> italic,underline,strikeout;
    // Distinguish an empty patch from explicit false or zero values.
    [[nodiscard]] bool empty() const noexcept {return !family && !color && !height && !weight && !italic && !underline && !strikeout;}
};
// Select a subset of font fields so a family change cannot flatten mixed size or decoration.
enum class EditorFontScope : unsigned { Family, FamilySize, All };
// Convert a selected font into the explicitly requested patch.
[[nodiscard]] inline EditorStylePatch editor_font_patch(const TextCharacterStyle& style,EditorFontScope scope) {
    validate_text_character_style(style);
    if (static_cast<unsigned>(scope)>static_cast<unsigned>(EditorFontScope::All)) throw std::invalid_argument("Invalid font patch scope");
    EditorStylePatch patch;patch.family=style.family;
    if (scope!=EditorFontScope::Family) patch.height=style.height;
    if (scope==EditorFontScope::All) {patch.weight=style.weight;patch.italic=style.italic;patch.underline=style.underline;patch.strikeout=style.strikeout;}
    return patch;
}
// Apply only explicit character fields; validate before committing the new style.
inline void editor_patch_style(TextCharacterStyle& attrs,const EditorStylePatch& patch) {
    if (patch.empty()) return;
    auto next=attrs;
    if (patch.family) next.family=*patch.family;
    if (patch.color) next.color=*patch.color;
    if (patch.height) next.height=*patch.height;
    if (patch.weight) next.weight=*patch.weight;
    if (patch.italic) next.italic=*patch.italic;
    if (patch.underline) next.underline=*patch.underline;
    if (patch.strikeout) next.strikeout=*patch.strikeout;
    validate_text_character_style(next);attrs=std::move(next);
}
// Account for pending insertion formatting only when the native selection is collapsed.
[[nodiscard]] inline EditorToggles editor_effective_toggles(const VectorTypography& t,std::span<const unsigned> offsets,
    unsigned first,unsigned last,const EditorStylePatch& pending) {
    if (first!=last) return editor_selection_toggles(t,offsets,first,last);
    auto attrs=editor_caret_style(t,offsets,first);editor_patch_style(attrs,pending);return editor_style_toggles(attrs);
}

// A click on a mixed or off attribute sets it on; a uniform on state sets it off.
[[nodiscard]] inline EditorStylePatch editor_toggle_patch(unsigned attribute,EditorToggle state) {
    EditorStylePatch patch;const bool enabled=state!=EditorToggle::On;
    switch (attribute) {
        case 0:patch.weight=enabled?700U:400U;break;
        case 1:patch.italic=enabled;break;
        case 2:patch.underline=enabled;break;
        case 3:patch.strikeout=enabled;break;
        default:throw std::invalid_argument("Invalid character toggle");
    }
    return patch;
}

// Change paragraph defaults only when the entire document is explicitly selected.
// Explicit range ink is not a paragraph default and must remain a span.
inline void editor_patch_defaults(VectorTypography& t,const EditorStylePatch& patch) {
    if (patch.color) throw std::invalid_argument("Range ink is not a paragraph default");
    auto attrs=editor_default_style(t);editor_patch_style(attrs,patch);
    t.family=std::move(attrs.family);t.height=attrs.height;t.weight=attrs.weight;
    t.italic=attrs.italic;t.underline=attrs.underline;t.strikeout=attrs.strikeout;
}
// Apply a validated partial patch over selected graphemes, retaining unrelated attributes.
inline void editor_patch_range(VectorTypography& t,unsigned count,unsigned first,unsigned last,const EditorStylePatch& patch) {
    validate_text_spans(t.spans,count);
    if (first>=last || last>count) throw std::invalid_argument("Invalid text format range");
    const auto original=editor_default_style(t);auto base=original;
    const bool all=first==0 && last==count && !patch.color;if (all) editor_patch_style(base,patch);
    std::vector<TextStyleSpan> next;next.reserve(t.spans.size()+2U);
    unsigned at=0;std::size_t index=0;
    // Traverse canonical style intervals rather than allocating per-character records.
    while (at<count) {
        while (index<t.spans.size() && t.spans[index].last<=at) ++index;
        const bool explicit_style=index<t.spans.size() && t.spans[index].first<=at;
        unsigned end=index==t.spans.size()?count:(explicit_style?t.spans[index].last:t.spans[index].first);
        if (at<first) end=std::min(end,first);else if (at<last) end=std::min(end,last);
        auto attrs=explicit_style?t.spans[index].style:original;
        if (at>=first && at<last) editor_patch_style(attrs,patch);
        if (attrs!=base) append_text_span(next,{at,end,std::move(attrs)});
        at=end;
    }
    if (all) {
        t.family=std::move(base.family);t.height=base.height;t.weight=base.weight;
        t.italic=base.italic;t.underline=base.underline;t.strikeout=base.strikeout;
    }
    t.spans=std::move(next);
}
// Preserve the existing size-only interface and semantics.
inline void editor_resize_range(VectorTypography& t,unsigned count,unsigned first,unsigned last,double height) {
    static_cast<void>(editor_size_twips(height));EditorStylePatch patch;patch.height=height;
    editor_patch_range(t,count,first,last,patch);
}
// The result of a source replacement, including the new grapheme interval.
struct EditorReplacement {std::vector<TextStyleSpan> spans;unsigned first=0,last=0;};
// Remap unchanged text around a single edit; prefer the native post-edit caret to
// disambiguate identical adjacent characters. Changed graphemes inherit insertion style.
[[nodiscard]] inline EditorReplacement editor_replace(const std::string& before,const std::string& after,const VectorTypography& t,
    unsigned caret,const std::optional<double>& pending_size,const EditorStylePatch& pending={},
    std::optional<std::pair<unsigned,unsigned>> prior={}) {
    const auto a=editor_boundaries(before),b=editor_boundaries(after);
    const auto old_count=static_cast<unsigned>(a.bytes.size()-1U),new_count=static_cast<unsigned>(b.bytes.size()-1U);
    validate_text_spans(t.spans,old_count);
    if (caret>b.utf16.back()) throw std::invalid_argument("Invalid text replacement caret");
    if (before==after) return {t.spans,0,0};
    // Compare full grapheme byte sequences without copying them.
    const auto equal=[&](unsigned i,unsigned j) {
        return std::string_view(before).substr(a.bytes[i],a.bytes[i+1U]-a.bytes[i])==std::string_view(after).substr(b.bytes[j],b.bytes[j+1U]-b.bytes[j]);
    };
    unsigned suffix=0,prefix=0;
    while (suffix<old_count && suffix<new_count && equal(old_count-1U-suffix,new_count-1U-suffix)) ++suffix;
    const auto c=std::lower_bound(b.utf16.begin(),b.utf16.end(),caret);
    const auto tail=new_count-static_cast<unsigned>(c-b.utf16.begin());
    if (tail<=suffix) suffix=tail;
    // Retain a nonoverlapping equal prefix after resolving the suffix.
    while (prefix<old_count-suffix && prefix<new_count-suffix && equal(prefix,prefix)) ++prefix;
    // A verified previous selection or caret disambiguates replacements containing equal text.
    // Use it only when the observed caret, unchanged graphemes and both boundaries agree.
    if (prior && prior->first<=prior->second && prior->second<=a.utf16.back()) {
        const auto [first,last]=*prior;
        if (b.utf16.back()>=a.utf16.back()-(last-first)) {
            const unsigned inserted=b.utf16.back()-(a.utf16.back()-(last-first));
            if (first<=b.utf16.back() && inserted<=b.utf16.back()-first && caret==first+inserted) {
                // Return an exact grapheme index, not an expanded partial-cluster boundary.
                const auto exact=[](std::span<const unsigned> offsets,unsigned value)->std::optional<unsigned> {
                    const auto it=std::lower_bound(offsets.begin(),offsets.end(),value);
                    if (it==offsets.end() || *it!=value) return std::nullopt;
                    return static_cast<unsigned>(it-offsets.begin());
                };
                const auto ap=exact(a.utf16,first),bp=exact(b.utf16,first),ae=exact(a.utf16,last),be=exact(b.utf16,caret);
                if (ap && bp && ae && be && *ap==*bp && old_count-*ae==new_count-*be) {
                    bool same=true;
                    for (unsigned i=0;i<*ap && same;++i) same=equal(i,i);
                    for (unsigned i=0;i<old_count-*ae && same;++i) same=equal(*ae+i,*be+i);
                    if (same) {prefix=*ap;suffix=old_count-*ae;}
                }
            }
        }
    }
    const unsigned old_tail=old_count-suffix,new_tail=new_count-suffix;
    EditorReplacement result;result.first=prefix;result.last=new_tail;result.spans.reserve(t.spans.size()+1U);
    for (const auto& span:t.spans) if (span.first<prefix)
        append_text_span(result.spans,{span.first,std::min(span.last,prefix),span.style});
    if (prefix<new_tail) {
        const unsigned inherited=prefix<old_tail?prefix:(prefix?prefix-1U:0U);
        auto attrs=old_count?text_style_at(t,std::min(inherited,old_count-1U)):editor_default_style(t);
        if (pending_size) {static_cast<void>(editor_size_twips(*pending_size));attrs.height=*pending_size;}
        editor_patch_style(attrs,pending);
        if (attrs!=editor_default_style(t)) append_text_span(result.spans,{prefix,new_tail,std::move(attrs)});
    }
    for (const auto& span:t.spans) if (span.last>old_tail)
        append_text_span(result.spans,{std::max(span.first,old_tail)-old_tail+new_tail,span.last-old_tail+new_tail,span.style});
    validate_text_spans(result.spans,new_count);return result;
}
// Apply the Text Studio outline as an exterior band of the requested document width.
// Existing objects are not migrated on load; only an explicitly accepted studio edit changes placement.
inline void editor_outside_outline(Graphic& g,int width,Pixel stroke,bool enabled,bool replace_texture) {
    if (!g.typography || !g.geometry || !g.geometry->all_closed() || width<1 || width>256) throw std::invalid_argument("Invalid text outline");
    g.stroke_width=width;g.stroke=enabled?stroke:0;
    if (enabled) g.stroke_placement=StrokePlacement::Outside;
    if (replace_texture) g.stroke_texture.reset();
}
} // namespace cs
