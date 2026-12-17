#pragma once

#include "vector_detail.hpp"
#include "rich_text_spans.hpp"

namespace cs {
// Return byte offsets of Unicode scalar boundaries in a validated, bounded UTF-8 string.
[[nodiscard]] inline std::vector<std::size_t> text_scalar_boundaries(const std::string& text) {
    if (text.empty() || text.size()>max_text_bytes || !valid_utf8(text) || text.find('\0')!=std::string::npos)
        throw std::invalid_argument("Invalid text range source");
    std::vector<std::size_t> offsets;offsets.reserve(text.size()+1U);
    for (std::size_t i=0;i<text.size();) {
        offsets.push_back(i);const unsigned lead=static_cast<unsigned char>(text[i]);
        i+=lead<0x80U?1U:lead<0xe0U?2U:lead<0xf0U?3U:4U;
    }
    offsets.push_back(text.size());return offsets;
}
// Require an editable linked root and preserve the existing run-count contract.
inline void require_linked_text_root(const Graphic& root) {
    validate_graphic(root);require_object_editable(root);
    if (!root.live_text || !root.children) throw std::invalid_argument("Select a linked text group");
}
// Count Unicode scalars across direct runs, excluding the geometric guide.
[[nodiscard]] inline std::size_t linked_scalar_count(const Graphic& root) {
    require_linked_text_root(root);std::size_t count=0;
    for (std::size_t i=1;i<root.children->size();++i) count+=text_scalar_boundaries(root.children->at(i).text).size()-1U;
    return count;
}
// Segment the whole group, including clusters that span existing style-run boundaries.
[[nodiscard]] inline std::vector<std::size_t> linked_grapheme_boundaries(const Graphic& root) {
    require_linked_text_root(root);std::size_t bytes=0;
    for (std::size_t i=1;i<root.children->size();++i) bytes+=root.children->at(i).text.size();
    if (bytes>64U*max_text_bytes) throw std::length_error("Linked text exceeds grapheme budget");
    std::string text;text.reserve(bytes);
    for (std::size_t i=1;i<root.children->size();++i) text+=root.children->at(i).text;
    return grapheme_boundaries(text);
}
// Enumerate safe internal UTF-16 split offsets in a run, considering the full
// linked paragraph context (including regional indicators and ZWJ sequences).
[[nodiscard]] inline std::vector<unsigned> linked_split_positions(std::span<const std::string_view> runs,std::size_t selected) {
    if (runs.empty() || runs.size()>64U || selected>=runs.size()) throw std::invalid_argument("Invalid linked run index");
    std::string full;std::size_t prefix=0;
    for (std::size_t i=0;i<runs.size();++i) {
        const std::string_view text=runs[i];
        if (text.empty() || text.size()>max_text_bytes || text.find('\0')!=std::string_view::npos || !valid_utf8(std::string(text)))
            throw std::invalid_argument("Invalid linked run text");
        if (i<selected) for (const unsigned char c:text) if ((c&0xc0U)!=0x80U) ++prefix;
        full.append(text);
    }
    const auto boundaries=grapheme_boundaries(full);const std::string_view text=runs[selected];
    std::vector<unsigned> result;unsigned utf16=0;std::size_t scalar=prefix;
    for (std::size_t offset=0;offset<text.size();) {
        const auto lead=static_cast<unsigned char>(text[offset]);
        offset+=lead<0x80U?1U:lead<0xe0U?2U:lead<0xf0U?3U:4U;
        utf16+=lead<0xf0U?1U:2U;++scalar;
        if (offset<text.size() && std::binary_search(boundaries.begin(),boundaries.end(),scalar)) result.push_back(utf16);
    }
    return result;
}
// A scalar position in a direct linked run; both indices are zero-based except the guide at child zero.
struct LinkedScalarPosition {std::size_t run,scalar;};
// Locate one existing scalar without crossing a UTF-8 byte boundary.
[[nodiscard]] inline LinkedScalarPosition linked_scalar_at(const Graphic& root,std::size_t index) {
    require_linked_text_root(root);
    for (std::size_t i=1;i<root.children->size();++i) {
        const auto count=text_scalar_boundaries(root.children->at(i).text).size()-1U;
        if (index<count) return {i,index};
        index-=count;
    }
    throw std::invalid_argument("Invalid linked group scalar index");
}
// Restyle one complete logical run without splitting its bidi or cluster context.
template<class Rebuild>
[[nodiscard]] inline std::optional<Graphic> capture_linked_run_range(const Graphic& original,std::size_t first,std::size_t last,
        const TextCharacterStyle& requested,Rebuild& rebuild) {
    const auto& before=*original.typography;
    if(!original.visible||!original.filled||original.fill_mode!=FillMode::Solid||original.fill_texture)
        throw std::invalid_argument("Paragraph range ink requires a visible solid-filled text run");
    const auto boundaries=grapheme_boundaries(original.text);
    const auto a=std::lower_bound(boundaries.begin(),boundaries.end(),first);
    const auto b=std::lower_bound(boundaries.begin(),boundaries.end(),last);
    if(first>=last||a==boundaries.end()||b==boundaries.end()||*a!=first||*b!=last)
        throw std::invalid_argument("Text range divides a paragraph grapheme");
    auto draft=original;auto& style=*draft.typography;
    style.spans=format_text_span(original.text,before.spans,static_cast<unsigned>(a-boundaries.begin()),
        static_cast<unsigned>(b-boundaries.begin()),requested);
    if(style.spans==before.spans)return {};
    style.guide_offset=0;style.shaped_glyphs.reset();style.paint_layers.reset();
    validate_typography(style);const auto expected=style;
    // The font engine captures the whole logical source once; independent paint remains unchanged.
    auto result=rebuild(std::move(draft),original.text);validate_graphic(result);
    if(result.text!=original.text||!result.typography||!result.typography->shaped_glyphs||
        result.fill!=original.fill||result.stroke!=original.stroke||result.stroke_width!=original.stroke_width||
        result.filled!=original.filled||result.fill_mode!=original.fill_mode||result.fill_end!=original.fill_end||
        result.gradient_stops!=original.gradient_stops||result.gradient_axis!=original.gradient_axis||
        result.stroke_pattern!=original.stroke_pattern||result.stroke_placement!=original.stroke_placement||
        result.fill_transform!=original.fill_transform||result.nib_aspect!=original.nib_aspect||result.nib_angle!=original.nib_angle||
        result.fill_feather!=original.fill_feather||result.fill_texture!=original.fill_texture||result.stroke_texture!=original.stroke_texture||
        result.object_appearance!=original.object_appearance||result.visible!=original.visible||result.locked!=original.locked)
        throw std::invalid_argument("Paragraph range capture changed independent appearance");
    const auto& t=*result.typography;
    if(t.family!=expected.family||t.height!=expected.height||t.weight!=expected.weight||t.italic!=expected.italic||
        t.underline!=expected.underline||t.strikeout!=expected.strikeout||t.tracking!=expected.tracking||
        t.line_spacing!=expected.line_spacing||t.wrap_width!=expected.wrap_width||t.right_to_left!=expected.right_to_left||
        t.antialias!=expected.antialias||t.spans!=expected.spans||t.guide!=expected.guide||
        t.placement!=expected.placement||t.alignment!=expected.alignment||t.baseline_offset!=expected.baseline_offset)
        throw std::invalid_argument("Paragraph range capture changed unrelated text attributes");
    return result;
}
// Validate the paragraph boundaries before acquiring a font. Preserve each independent run and mask.
template<class Rebuild>
[[nodiscard]] inline Graphic format_linked_paragraph_range(const Graphic& root,std::size_t first,std::size_t last,
        const TextCharacterStyle& requested,Rebuild&& rebuild) {
    const auto bounds=linked_grapheme_boundaries(root);
    if (first>=last || !std::binary_search(bounds.begin(),bounds.end(),first) ||
        !std::binary_search(bounds.begin(),bounds.end(),last))
        throw std::invalid_argument("Text range divides a paragraph grapheme");
    validate_text_character_style(requested);
    const auto& source=*root.children;
    // A group boundary can differ from a local grapheme break (e.g. regional indicators).
    struct Range {std::size_t run,begin,end;};
    std::vector<Range> ranges;
    std::size_t offset=0;
    for (std::size_t i=1;i<source.size() && offset<last;++i) {
        const auto& g=source[i];const auto local=grapheme_boundaries(g.text);
        const auto end=offset+local.back();
        if (first<end) {
            const auto lo=std::max(offset,first)-offset,hi=std::min(end,last)-offset;
            if (!g.visible || !g.filled || g.fill_mode!=FillMode::Solid || g.fill_texture ||
                !std::binary_search(local.begin(),local.end(),lo) || !std::binary_search(local.begin(),local.end(),hi))
                throw std::invalid_argument("Range requires visible solid text with complete local graphemes");
            ranges.push_back({i,lo,hi});
        }
        offset=end;
    }
    std::optional<std::vector<Graphic>> staged;
    for (const auto range:ranges) {
        if (auto changed=capture_linked_run_range(source[range.run],range.begin,range.end,requested,rebuild)) {
            if (!staged) staged=source;
            staged->at(range.run)=std::move(*changed);
        }
    }
    if (!staged) return root;
    return reflow_existing_live_text(root,std::move(*staged),*root.live_text);
}
// Restyle an inclusive run span with half-open scalar endpoints; one staged reflow.
template<class Rebuild>
[[nodiscard]] inline Graphic format_linked_span(const Graphic& root,LinkedScalarPosition first,LinkedScalarPosition last,Rebuild&& rebuild) {
    require_linked_text_root(root);const auto& source=*root.children;
    if (first.run==0 || last.run>=source.size() || first.run>last.run)
        throw std::invalid_argument("Invalid linked text run span");
    const auto first_count=text_scalar_boundaries(source[first.run].text).size()-1U;
    const auto last_count=text_scalar_boundaries(source[last.run].text).size()-1U;
    if (first.scalar>=first_count || last.scalar==0 || last.scalar>last_count || (first.run==last.run && first.scalar>=last.scalar))
        throw std::invalid_argument("Invalid text scalar range");
    // Existing run boundaries are not necessarily full-paragraph grapheme boundaries.
    // Reject partial clusters before invoking the font capture callback.
    std::size_t first_global=first.scalar,last_global=last.scalar;
    for (std::size_t i=1;i<last.run;++i) {
        const auto count=text_scalar_boundaries(source[i].text).size()-1U;
        if (i<first.run) first_global+=count;
        last_global+=count;
    }
    const auto boundaries=linked_grapheme_boundaries(root);
    if (!std::binary_search(boundaries.begin(),boundaries.end(),first_global) ||
        !std::binary_search(boundaries.begin(),boundaries.end(),last_global))
        throw std::invalid_argument("Text range divides a paragraph grapheme");
    const std::size_t extra=static_cast<std::size_t>(first.scalar!=0)+static_cast<std::size_t>(last.scalar!=last_count);
    if (extra>65U-source.size()) throw std::length_error("Linked run limit reached");
    for (std::size_t i=first.run;i<=last.run;++i) {
        const auto& g=source[i];require_object_editable(g);
        if (!g.typography || !g.typography->shaped_glyphs) throw std::invalid_argument("Linked run has no cached glyphs");
    }
    std::vector<Graphic> children;children.reserve(source.size()+extra);
    children.insert(children.end(),source.begin(),source.begin()+static_cast<std::ptrdiff_t>(first.run));
    for (std::size_t i=first.run;i<=last.run;++i) {
        const auto& original=source[i];const auto offsets=text_scalar_boundaries(original.text);const auto count=offsets.size()-1U;
        const auto a=i==first.run?first.scalar:0U,b=i==last.run?last.scalar:count;
        // Reject failed or inconsistent font capture before publishing a document edit.
        const auto append=[&](std::size_t begin,std::size_t end,bool selected) {
            if (begin==end) return;
            const auto text=original.text.substr(offsets[begin],offsets[end]-offsets[begin]);
            auto draft=original;
            if (!draft.typography->spans.empty()) draft.typography->spans=slice_text_spans(original.text,draft.typography->spans,offsets[begin],offsets[end]);
            draft.text=text;
            const auto ink=draft.fill;const auto expected=*draft.typography;
            auto fragment=rebuild(std::move(draft),text,selected);validate_graphic(fragment);
            if (fragment.text!=text || !fragment.typography || !fragment.typography->shaped_glyphs || !fragment.visible || fragment.locked || fragment.object_appearance!=original.object_appearance)
                throw std::invalid_argument("Text range font capture returned an incompatible fragment");
            // Font capture may change glyphs and selected ink, not the independent paint model.
            if(fragment.stroke!=original.stroke||fragment.stroke_width!=original.stroke_width||fragment.filled!=original.filled||
                fragment.fill_mode!=original.fill_mode||fragment.fill_end!=original.fill_end||fragment.gradient_stops!=original.gradient_stops||
                fragment.gradient_axis!=original.gradient_axis||fragment.stroke_pattern!=original.stroke_pattern||fragment.stroke_placement!=original.stroke_placement||
                fragment.fill_transform!=original.fill_transform||fragment.nib_aspect!=original.nib_aspect||fragment.nib_angle!=original.nib_angle||
                fragment.fill_feather!=original.fill_feather||fragment.fill_texture!=original.fill_texture||fragment.stroke_texture!=original.stroke_texture)
                throw std::invalid_argument("Text range capture changed independent paint attributes");
            if (!selected) {
                const auto& t=*fragment.typography;
                if (fragment.fill!=ink || t.family!=expected.family || t.height!=expected.height || t.weight!=expected.weight ||
                    t.italic!=expected.italic || t.underline!=expected.underline || t.strikeout!=expected.strikeout ||
                    t.tracking!=expected.tracking || t.line_spacing!=expected.line_spacing || t.antialias!=expected.antialias ||
                    t.right_to_left!=expected.right_to_left || t.wrap_width!=expected.wrap_width || t.spans!=expected.spans)
                    throw std::invalid_argument("Text range capture changed unselected character attributes");
            }
            children.push_back(std::move(fragment));
        };
        append(0,a,false);append(a,b,true);append(b,count,false);
    }
    children.insert(children.end(),source.begin()+static_cast<std::ptrdiff_t>(last.run+1U),source.end());
    return reflow_existing_live_text(root,std::move(children),*root.live_text);
}
// Restyle a half-open scalar interval in one direct linked run.
template<class Rebuild>
[[nodiscard]] inline Graphic format_linked_range(const Graphic& root,std::size_t run,std::size_t first,std::size_t last,Rebuild&& rebuild) {
    return format_linked_span(root,{run,first},{run,last},std::forward<Rebuild>(rebuild));
}
// Restyle a half-open scalar interval across an entire linked group, retaining run boundaries.
template<class Rebuild>
[[nodiscard]] inline Graphic format_linked_group_range(const Graphic& root,std::size_t first,std::size_t last,Rebuild&& rebuild) {
    if (first>=last) throw std::invalid_argument("Invalid linked group scalar range");
    const auto a=linked_scalar_at(root,first);auto b=linked_scalar_at(root,last-1U);++b.scalar;
    return format_linked_span(root,a,b,std::forward<Rebuild>(rebuild));
}
// Combine compatible linked runs into one logical paragraph, preserving
// effective character styles even where a grapheme crosses a former run boundary.
[[nodiscard]] inline Graphic linked_paragraph_draft(const Graphic& root,bool rtl) {
    require_linked_text_root(root);const auto& children=*root.children;
    auto draft=children.at(1);const auto& base=*draft.typography;
    // Track effective styles by byte interval before recomputing global segmentation.
    struct StyledBytes {std::size_t end;TextCharacterStyle style;};
    std::vector<StyledBytes> styles;std::string text;
    for (std::size_t i=1;i<children.size();++i) {
        const auto& g=children[i];require_object_editable(g);
        if (!g.typography || !g.typography->shaped_glyphs || !g.filled || g.stroke!=0 ||
            g.fill_mode!=FillMode::Solid || g.fill_texture || g.stroke_texture || g.bitmap_brush || g.object_appearance ||
            g.fill_feather!=0 || !g.width_profile.empty()) throw std::invalid_argument("Paragraph shaping requires compatible unadorned runs");
        const auto& t=*g.typography;validate_path_text_attributes(t);
        if (g.text.find_first_of("\r\n\t")!=std::string::npos) throw std::invalid_argument("Linked path paragraph requires a single logical line");
        if (t.tracking!=base.tracking || t.line_spacing!=base.line_spacing || t.antialias!=base.antialias)
            throw std::invalid_argument("Paragraph shaping requires matching paragraph metrics");
        if (g.text.size()>max_text_bytes-text.size()) throw std::length_error("Linked paragraph text budget exceeded");
        const auto offsets=text_cluster_boundaries(g.text).bytes;
        for (std::size_t n=1;n<offsets.size();++n) {
            auto style=text_style_at(t,static_cast<unsigned>(n-1U));
            // Preserve each run's implicit ink relative to the paragraph default.
            if (!style.color && g.fill!=draft.fill) style.color=g.fill;
            const auto end=text.size()+offsets[n];
            if (!styles.empty() && styles.back().style==style) styles.back().end=end;
            else styles.push_back({end,std::move(style)});
        }
        text+=g.text;
    }
    const auto full=text_cluster_boundaries(text);
    if (full.utf16.back()>4096U) throw std::length_error("Linked paragraph UTF-16 budget exceeded");
    const TextCharacterStyle default_style{base.family,base.height,base.weight,base.italic,base.underline,base.strikeout};
    std::vector<TextStyleSpan> spans;std::size_t at=0;
    for (std::size_t i=1;i<full.bytes.size();++i) {
        if (at>=styles.size() || styles[at].end<full.bytes[i]) throw std::invalid_argument("Conflicting styles within a paragraph grapheme");
        if (!(styles[at].style==default_style)) append_text_span(spans,{static_cast<unsigned>(i-1U),static_cast<unsigned>(i),styles[at].style});
        if (styles[at].end==full.bytes[i]) ++at;
    }
    draft.text=std::move(text);auto& style=*draft.typography;style.spans=std::move(spans);style.right_to_left=rtl;
    style.guide_offset=0;style.alignment=0;style.shaped_glyphs.reset();style.paint_layers.reset();validate_typography(style);return draft;
}
// Shape the entire paragraph exactly once, then reflow atomically from the cached glyphs.
template<class Rebuild>
[[nodiscard]] inline Graphic shape_linked_paragraph(const Graphic& root,bool rtl,Rebuild&& rebuild) {
    auto draft=linked_paragraph_draft(root,rtl);const auto text=draft.text;const auto expected=*draft.typography;
    const auto ink=draft.fill;auto run=rebuild(std::move(draft),text);validate_graphic(run);
    if (run.text!=text || !run.typography || !run.typography->shaped_glyphs || run.typography->right_to_left!=rtl ||
        run.typography->spans!=expected.spans || run.typography->family!=expected.family || run.typography->height!=expected.height ||
        run.typography->weight!=expected.weight || run.typography->italic!=expected.italic ||
        run.typography->underline!=expected.underline || run.typography->strikeout!=expected.strikeout || run.typography->tracking!=expected.tracking ||
        run.typography->line_spacing!=expected.line_spacing || run.typography->antialias!=expected.antialias ||
        run.fill!=ink || !run.filled || run.stroke!=0 || run.fill_mode!=FillMode::Solid || run.fill_texture || run.stroke_texture ||
        run.object_appearance || run.bitmap_brush || run.fill_feather!=0 || !run.width_profile.empty() || run.locked || !run.visible)
        throw std::invalid_argument("Paragraph capture returned incompatible text or appearance");
    validate_path_text_attributes(*run.typography);
    return reflow_existing_live_text(root,{root.children->front(),std::move(run)},*root.live_text);
}
} // namespace cs
