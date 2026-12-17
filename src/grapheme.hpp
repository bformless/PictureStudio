#pragma once

#include "document.hpp"
#include "grapheme_data.hpp"
#include <algorithm>
#include <iterator>
#include <stdexcept>

namespace cs::grapheme_detail {
// Ordinals correspond to the generated Unicode 17.0.0 property table.
enum class Gcb : std::uint8_t {Other,CR,LF,Control,Extend,ZWJ,RI,SpacingMark,Prepend,L,V,T,LV,LVT};
enum class Incb : std::uint8_t {Other,Consonant,Linker,Extend};
// Return the property of one scalar; absent ranges have ordinal zero.
template<std::size_t N>
[[nodiscard]] inline std::uint8_t property(const CodeRange (&ranges)[N],std::uint32_t cp) noexcept {
    // Search sorted, disjoint closed intervals by their upper endpoint.
    const auto it=std::lower_bound(std::begin(ranges),std::end(ranges),cp,[](const CodeRange& r,std::uint32_t value){return r.last<value;});
    return it!=std::end(ranges) && it->first<=cp?it->value:std::uint8_t{0};
}
// All three properties required by default extended grapheme boundaries.
struct ScalarProperties {Gcb gcb;Incb incb;bool ep;};
// Classify a scalar, using the Hangul syllable decomposition formula.
[[nodiscard]] inline ScalarProperties classify(std::uint32_t cp) noexcept {
    const auto g=cp>=0xac00U && cp<=0xd7a3U?((cp-0xac00U)%28U==0U?Gcb::LV:Gcb::LVT):static_cast<Gcb>(property(gcb_ranges,cp));
    return {g,static_cast<Incb>(property(incb_ranges,cp)),property(ep_ranges,cp)!=0U};
}
// Decode one scalar from a previously validated UTF-8 byte stream.
[[nodiscard]] inline std::uint32_t next_scalar(const std::string& text,std::size_t& offset) noexcept {
    const auto lead=static_cast<unsigned char>(text[offset++]);
    if (lead<0x80U) return lead;
    const unsigned extra=lead<0xe0U?1U:lead<0xf0U?2U:3U;
    std::uint32_t cp=lead & (extra==1U?0x1fU:extra==2U?0x0fU:0x07U);
    for (unsigned i=0;i<extra;++i) cp=(cp<<6U)|(static_cast<unsigned char>(text[offset++])&0x3fU);
    return cp;
}
// CR, LF and Control terminate a cluster except for CR LF (GB3).
[[nodiscard]] inline bool control(Gcb g) noexcept {return g==Gcb::CR || g==Gcb::LF || g==Gcb::Control;}
// Track exactly the left-context suffixes required by GB9c, GB11, GB12/13.
struct Context {
    Gcb previous=Gcb::Other;
    unsigned indic=0; // 0: none, 1: consonant without linker, 2: with linker.
    bool ep_extend=false,ep_zwj=false,odd_ri=false;
    // Evaluate the UAX #29 rev.47 rules in their normative order.
    [[nodiscard]] bool breaks(ScalarProperties p) const noexcept {
        const auto g=p.gcb;
        if (previous==Gcb::CR && g==Gcb::LF) return false;
        if (control(previous) || control(g)) return true;
        if (previous==Gcb::L && (g==Gcb::L || g==Gcb::V || g==Gcb::LV || g==Gcb::LVT)) return false;
        if ((previous==Gcb::LV || previous==Gcb::V) && (g==Gcb::V || g==Gcb::T)) return false;
        if ((previous==Gcb::LVT || previous==Gcb::T) && g==Gcb::T) return false;
        if (g==Gcb::Extend || g==Gcb::ZWJ || g==Gcb::SpacingMark || previous==Gcb::Prepend) return false;
        if (indic==2U && p.incb==Incb::Consonant) return false;
        if (ep_zwj && p.ep) return false;
        if (previous==Gcb::RI && g==Gcb::RI && odd_ri) return false;
        return true;
    }
    // Advance suffix state without rescanning preceding scalars.
    void push(ScalarProperties p) noexcept {
        if (p.incb==Incb::Consonant) indic=1U;
        else if (p.incb==Incb::Linker) {if (indic!=0U) indic=2U;}
        else if (p.incb!=Incb::Extend) indic=0U;
        ep_zwj=p.gcb==Gcb::ZWJ && ep_extend;
        if (p.ep) ep_extend=true;
        else if (p.gcb!=Gcb::Extend) ep_extend=false;
        odd_ri=p.gcb==Gcb::RI && !odd_ri;
        previous=p.gcb;
    }
};
} // namespace cs::grapheme_detail

namespace cs {
// Return Unicode 17 default extended grapheme boundaries in scalar units.
// Accept valid UTF-8, including NUL, within the full linked-group byte budget.
[[nodiscard]] inline std::vector<std::size_t> grapheme_boundaries(const std::string& text) {
    if (text.size()>64U*max_text_bytes || !valid_utf8(text)) throw std::invalid_argument("Invalid grapheme text source");
    std::vector<std::size_t> result{0};
    grapheme_detail::Context context;
    std::size_t count=0;
    for (std::size_t offset=0;offset<text.size();++count) {
        const auto p=grapheme_detail::classify(grapheme_detail::next_scalar(text,offset));
        if (count!=0U && context.breaks(p)) result.push_back(count);
        context.push(p);
    }
    if (count!=0U) result.push_back(count);
    return result;
}
} // namespace cs
