#pragma once

#include "grapheme.hpp"
#include <algorithm>
#include <string_view>
#include <utility>

namespace cs {
// Locate byte and UTF-16 boundaries for every extended grapheme of bounded text.
struct TextClusterBoundaries {
    std::vector<std::size_t> bytes;
    std::vector<unsigned> utf16;
};
// Compute both encodings from the same validated scalar stream without normalization.
[[nodiscard]] inline TextClusterBoundaries text_cluster_boundaries(const std::string& text) {
    if (text.empty() || text.size()>max_text_bytes || text.find('\0')!=std::string::npos || !valid_utf8(text))
        throw std::invalid_argument("Invalid rich text source");
    const auto clusters=grapheme_boundaries(text);
    TextClusterBoundaries result;result.bytes.reserve(clusters.size());result.utf16.reserve(clusters.size());
    std::size_t byte=0,scalar=0;unsigned utf16=0;
    for (const auto boundary:clusters) {
        while (scalar<boundary) {
            utf16+=grapheme_detail::next_scalar(text,byte)>0xffffU?2U:1U;++scalar;
        }
        result.bytes.push_back(byte);result.utf16.push_back(utf16);
    }
    return result;
}
// Expand nonempty UTF-16 selection endpoints to whole displayed graphemes.
[[nodiscard]] inline std::pair<unsigned,unsigned> expand_text_range(std::span<const unsigned> positions,unsigned first,unsigned last) {
    if (positions.size()<2U || positions.front()!=0U || first>=last || last>positions.back() ||
        std::adjacent_find(positions.begin(),positions.end(),std::greater_equal<unsigned>())!=positions.end())
        throw std::invalid_argument("Invalid displayed text range");
    return {static_cast<unsigned>(std::upper_bound(positions.begin(),positions.end(),first)-positions.begin()-1),
            static_cast<unsigned>(std::lower_bound(positions.begin(),positions.end(),last)-positions.begin())};
}
// Check ordering, canonical adjacency, character bounds and supported character attributes.
inline void validate_text_spans(std::span<const TextStyleSpan> spans,std::size_t clusters) {
    if (spans.size()>rich_text_span_limit) throw std::length_error("Rich text span budget exceeded");
    unsigned end=0;const TextStyleSpan* previous=nullptr;
    for (const auto& span:spans) {
        if (span.first<end || span.first>=span.last || span.last>clusters ||
            (previous && end==span.first && previous->style==span.style))
            throw std::invalid_argument("Invalid or noncanonical rich text span");
        validate_text_character_style(span.style);end=span.last;previous=&span;
    }
}
// Borrow the effective attributes at a grapheme index, using the paragraph default in gaps.
[[nodiscard]] inline TextCharacterStyle text_style_at(const VectorTypography& typography,unsigned cluster) {
    const auto at=std::upper_bound(typography.spans.begin(),typography.spans.end(),cluster,
        [](unsigned index,const TextStyleSpan& span){return index<span.first;});
    if (at!=typography.spans.begin()) {
        const auto& span=*std::prev(at);if (cluster<span.last) return span.style;
    }
    return {typography.family,typography.height,typography.weight,typography.italic,typography.underline,typography.strikeout};
}
// Append an ordered, nonempty span, coalescing equal neighbors and enforcing the limit.
inline void append_text_span(std::vector<TextStyleSpan>& result,TextStyleSpan span) {
    if (span.first==span.last) return;
    if (!result.empty() && result.back().last==span.first && result.back().style==span.style) result.back().last=span.last;
    else {
        if (result.size()>=rich_text_span_limit) throw std::length_error("Rich text span budget exceeded");
        result.push_back(std::move(span));
    }
}
// Replace or clear attributes on a half-open extended-grapheme interval; source remains immutable.
[[nodiscard]] inline std::vector<TextStyleSpan> format_text_span(const std::string& text,std::span<const TextStyleSpan> source,
    unsigned first,unsigned last,const std::optional<TextCharacterStyle>& style) {
    const auto count=text_cluster_boundaries(text).bytes.size()-1U;validate_text_spans(source,count);
    if (first>=last || last>count) throw std::invalid_argument("Invalid rich text interval");
    if (style) validate_text_character_style(*style);
    std::vector<TextStyleSpan> result;result.reserve(std::min(rich_text_span_limit,source.size()+2U));
    for (const auto& span:source) {
        if (span.first>=first) break;
        append_text_span(result,{span.first,std::min(span.last,first),span.style});
    }
    if (style) append_text_span(result,{first,last,*style});
    for (const auto& span:source) if (span.last>last)
        append_text_span(result,{std::max(span.first,last),span.last,span.style});
    return result;
}
// Slice explicit styles at complete local grapheme boundaries, rebasing to the fragment.
// Reject changed segmentation in the isolated fragment instead of assigning styles ambiguously.
[[nodiscard]] inline std::vector<TextStyleSpan> slice_text_spans(const std::string& text,std::span<const TextStyleSpan> source,
    std::size_t first_byte,std::size_t last_byte) {
    if (source.empty()) return {};
    const auto offsets=text_cluster_boundaries(text).bytes;validate_text_spans(source,offsets.size()-1U);
    const auto first=std::lower_bound(offsets.begin(),offsets.end(),first_byte),last=std::lower_bound(offsets.begin(),offsets.end(),last_byte);
    if (first==offsets.end() || last==offsets.end() || *first!=first_byte || *last!=last_byte || first>=last)
        throw std::invalid_argument("Text fragment divides a locally formatted grapheme");
    const auto local=text_cluster_boundaries(text.substr(first_byte,last_byte-first_byte)).bytes;
    if (local.size()!=static_cast<std::size_t>(last-first)+1U) throw std::invalid_argument("Text fragment changes grapheme segmentation");
    for (std::size_t i=0;i<local.size();++i) if (local[i]!=first[static_cast<std::ptrdiff_t>(i)]-first_byte)
        throw std::invalid_argument("Text fragment changes grapheme segmentation");
    const auto a=static_cast<unsigned>(first-offsets.begin()),b=static_cast<unsigned>(last-offsets.begin());
    std::vector<TextStyleSpan> result;result.reserve(source.size());
    for (const auto& span:source) {
        const auto lo=std::max(a,span.first),hi=std::min(b,span.last);
        if (lo<hi) append_text_span(result,{lo-a,hi-a,span.style});
    }
    return result;
}
// Retain styles in equal grapheme prefixes and suffixes after a text replacement.
// New or changed graphemes use the paragraph default, avoiding ambiguous partial-cluster styles.
[[nodiscard]] inline std::vector<TextStyleSpan> remap_text_spans(const std::string& before,const std::string& after,
    std::span<const TextStyleSpan> source) {
    const auto a=text_cluster_boundaries(before).bytes,b=text_cluster_boundaries(after).bytes;
    const auto old_count=a.size()-1U,new_count=b.size()-1U;validate_text_spans(source,old_count);
    // Compare complete grapheme byte sequences without allocating temporary strings.
    const auto equal=[&](std::size_t i,std::size_t j){return std::string_view(before).substr(a[i],a[i+1U]-a[i])==std::string_view(after).substr(b[j],b[j+1U]-b[j]);};
    std::size_t prefix=0,suffix=0;
    while (prefix<old_count && prefix<new_count && equal(prefix,prefix)) ++prefix;
    while (suffix<old_count-prefix && suffix<new_count-prefix && equal(old_count-1U-suffix,new_count-1U-suffix)) ++suffix;
    std::vector<TextStyleSpan> result;result.reserve(source.size());
    for (const auto& span:source) if (span.first<prefix)
        append_text_span(result,{span.first,static_cast<unsigned>(std::min<std::size_t>(span.last,prefix)),span.style});
    const auto old_tail=old_count-suffix,new_tail=new_count-suffix;
    for (const auto& span:source) if (span.last>old_tail) {
        const auto first=std::max<std::size_t>(span.first,old_tail)-old_tail+new_tail;
        const auto last=span.last-old_tail+new_tail;
        append_text_span(result,{static_cast<unsigned>(first),static_cast<unsigned>(last),span.style});
    }
    return result;
}
} // namespace cs
