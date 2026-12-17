#pragma once

#include <algorithm>
#include <array>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace cs {
// Browsing categories are presentation metadata, not Unicode general categories.
enum class SymbolGroup {All, Currency, Legal, FaithAstrology, Math, Punctuation, Other, Emoji};
// Borrow generated static ASCII code points and descriptions.
struct SymbolEntry {std::string_view codes,name;SymbolGroup group;};
#include "western_symbol_data.hpp"
// The restricted picker does not expose empty emoji or astrology categories.
inline constexpr std::array<SymbolGroup,6> western_symbol_groups{SymbolGroup::All,SymbolGroup::Currency,
    SymbolGroup::Legal,SymbolGroup::Math,SymbolGroup::Punctuation,SymbolGroup::Other};
inline constexpr std::array<std::string_view,6> western_symbol_group_names{
    "All Western symbols","Currencies","Legal / trademark","Mathematics","Punctuation","Accented letters / other"};
inline constexpr std::size_t symbol_query_limit=128;
inline constexpr std::size_t symbol_sequence_limit=32;

// Reject invalid scalars, noncharacters, and controls unsuitable for text insertion.
[[nodiscard]] constexpr bool insertable_symbol_scalar(std::uint32_t x) noexcept {
    return x>=0x20U && x<=0x10ffffU && !(x>=0x7fU && x<=0x9fU) &&
        !(x>=0xd800U && x<=0xdfffU) && !(x>=0xfdd0U && x<=0xfdefU) && (x&0xffffU)<0xfffeU;
}
// Encode a validated scalar into standard UTF-8 bytes.
inline void append_symbol_scalar(std::string& out,std::uint32_t x) {
    if (!insertable_symbol_scalar(x)) throw std::invalid_argument("Not an insertable Unicode scalar");
    // Append a single unsigned octet through the char representation.
    const auto byte=[&out](std::uint32_t b) {out.push_back(static_cast<char>(static_cast<unsigned char>(b)));};
    if (x<0x80U) byte(x);
    else if (x<0x800U) {byte(0xc0U|(x>>6U));byte(0x80U|(x&0x3fU));}
    else if (x<0x10000U) {byte(0xe0U|(x>>12U));byte(0x80U|((x>>6U)&0x3fU));byte(0x80U|(x&0x3fU));}
    else {byte(0xf0U|(x>>18U));byte(0x80U|((x>>12U)&0x3fU));byte(0x80U|((x>>6U)&0x3fU));byte(0x80U|(x&0x3fU));}
}
// Accept hexadecimal scalars separated by spaces, with optional U+ prefixes.
[[nodiscard]] inline std::string symbol_text(std::string_view input) {
    if (input.size()>symbol_sequence_limit*9U) throw std::invalid_argument("Unicode sequence is too long");
    std::string out;out.reserve(input.size());std::size_t count=0;
    while (!input.empty()) {
        const auto start=input.find_first_not_of(" \t");if (start==std::string_view::npos) break;
        input.remove_prefix(start);const auto end=input.find_first_of(" \t");auto token=input.substr(0,end);
        if (token.starts_with("U+") || token.starts_with("u+")) token.remove_prefix(2);
        if (token.empty() || token.size()>6U || ++count>symbol_sequence_limit) throw std::invalid_argument("Enter up to 32 Unicode hexadecimal scalars");
        std::uint32_t cp=0;const auto result=std::from_chars(token.data(),token.data()+token.size(),cp,16);
        if (result.ec!=std::errc{} || result.ptr!=token.data()+token.size()) throw std::invalid_argument("Invalid Unicode hexadecimal code");
        append_symbol_scalar(out,cp);
        if (end==std::string_view::npos) break;
        input.remove_prefix(end);
    }
    if (out.empty()) throw std::invalid_argument("Choose a symbol or enter a Unicode code");
    return out;
}
// Map only printable Windows-1252 bytes to legacy zero-prefixed Alt codes.
[[nodiscard]] constexpr std::optional<unsigned> symbol_alt_1252(std::uint32_t cp) noexcept {
    if ((cp>=0x20U && cp<=0x7eU) || (cp>=0xa0U && cp<=0xffU)) return cp;
    constexpr std::array<std::uint32_t,32> high{
        0x20ac,0,0x201a,0x0192,0x201e,0x2026,0x2020,0x2021,0x02c6,0x2030,0x0160,0x2039,0x0152,0,0x017d,0,
        0,0x2018,0x2019,0x201c,0x201d,0x2022,0x2013,0x2014,0x02dc,0x2122,0x0161,0x203a,0x0153,0,0x017e,0x0178};
    if (cp) for (std::size_t i=0;i<high.size();++i) if (high[i]==cp) return static_cast<unsigned>(i)+128U;
    return std::nullopt;
}
// Permit one visible Western scalar; blanks and discretionary hyphens are not symbols.
[[nodiscard]] constexpr bool western_symbol_scalar(std::uint32_t cp) noexcept {
    return cp!=0x20U && cp!=0xa0U && cp!=0xadU && symbol_alt_1252(cp).has_value();
}
// Accept a single code with optional U+ and surrounding ASCII spaces or tabs.
[[nodiscard]] inline std::string western_symbol_text(std::string_view input) {
    if (input.size()>symbol_sequence_limit*9U) throw std::invalid_argument("Western symbol code is too long");
    const auto first=input.find_first_not_of(" \t"),last=input.find_last_not_of(" \t");
    if (first==std::string_view::npos) throw std::invalid_argument("Enter one visible ASCII / Windows-1252 code");
    auto token=input.substr(first,last-first+1U);
    if (token.starts_with("U+") || token.starts_with("u+")) token.remove_prefix(2);
    std::uint32_t cp=0;
    if (token.empty() || token.size()>6U) throw std::invalid_argument("Enter one visible ASCII / Windows-1252 code");
    const auto r=std::from_chars(token.data(),token.data()+token.size(),cp,16);
    if (r.ec!=std::errc{} || r.ptr!=token.data()+token.size() || !western_symbol_scalar(cp))
        throw std::invalid_argument("Only one visible ASCII / Windows-1252 character is allowed in this picker");
    std::string out;append_symbol_scalar(out,cp);return out;
}
// A multi-code-point sequence has no single legacy Alt code.
[[nodiscard]] inline std::string symbol_shortcut(std::string_view codes) {
    if (codes.empty()) return "No universal ALT code";
    std::uint32_t cp=0;const auto result=std::from_chars(codes.data(),codes.data()+codes.size(),cp,16);
    if (result.ec==std::errc{} && result.ptr==codes.data()+codes.size()) {
        if (const auto alt=symbol_alt_1252(cp)) {
            auto digits=std::to_string(*alt);digits.insert(0,4U-digits.size(),'0');return "ALT+"+digits;
        }
    }
    return "No universal ALT code";
}
// Display each scalar explicitly; never present hexadecimal as a universal shortcut.
[[nodiscard]] inline std::string symbol_unicode_label(std::string_view codes) {
    std::string out="U+";out.reserve(codes.size()*2U+2U);
    for (const char c:codes) {if (c==' ') out+=" U+";else out+=c;}
    return out;
}
// Locale-independent ASCII fold for Unicode metadata searches.
[[nodiscard]] constexpr char symbol_fold(char c) noexcept {return c>='a' && c<='z'?static_cast<char>(c-'a'+'A'):c;}
// Check case-insensitive ASCII substrings without allocating a lowercased copy.
[[nodiscard]] inline bool symbol_contains(std::string_view haystack,std::string_view needle) noexcept {
    if (needle.empty()) return true;
    // Compare one metadata character case-insensitively.
    return std::search(haystack.begin(),haystack.end(),needle.begin(),needle.end(),[](char a,char b){return symbol_fold(a)==symbol_fold(b);})!=haystack.end();
}
// Match a complete scalar token, allowing leading zeroes in the query.
[[nodiscard]] inline bool symbol_has_code(std::string_view codes,std::string_view word) noexcept {
    if (word.empty() || word.size()>6U) return false;
    std::uint32_t wanted=0;const auto r=std::from_chars(word.data(),word.data()+word.size(),wanted,16);
    if (r.ec!=std::errc{} || r.ptr!=word.data()+word.size()) return false;
    while (!codes.empty()) {
        const auto end=codes.find(' ');const auto token=codes.substr(0,end);
        std::uint32_t cp=0;const auto c=std::from_chars(token.data(),token.data()+token.size(),cp,16);
        if (c.ec==std::errc{} && c.ptr==token.data()+token.size() && cp==wanted) return true;
        if (end==std::string_view::npos) break;
        codes.remove_prefix(end+1U);
    }
    return false;
}
// Search by name, exact U+ code, or known legacy Alt code. All words must match.
[[nodiscard]] inline bool symbol_matches(const SymbolEntry& entry,std::string_view query) {
    while (!query.empty()) {
        const auto start=query.find_first_not_of(" \t");if (start==std::string_view::npos) return true;
        query.remove_prefix(start);const auto end=query.find_first_of(" \t");auto word=query.substr(0,end);
        const bool alt=word.size()>=4U && symbol_contains(word.substr(0,4),"ALT+");
        const bool code=word.starts_with("U+") || word.starts_with("u+");
        if (code) word.remove_prefix(2);
        if (word.empty() || !(alt?symbol_contains(symbol_shortcut(entry.codes),word):code?symbol_has_code(entry.codes,word):symbol_contains(entry.name,word) || symbol_has_code(entry.codes,word))) return false;
        if (end==std::string_view::npos) break;
        query.remove_prefix(end);
    }
    return true;
}
// Search the compact Western repertoire without scanning the legacy Unicode metadata.
[[nodiscard]] inline std::vector<std::size_t> find_western_symbols(SymbolGroup group,std::string_view query) {
    if (query.size()>symbol_query_limit || std::find(western_symbol_groups.begin(),western_symbol_groups.end(),group)==western_symbol_groups.end())
        throw std::invalid_argument("Invalid Western symbol filter");
    std::vector<std::size_t> matches;
    for (std::size_t i=0;i<std::size(western_symbol_catalog);++i) {
        const auto& entry=western_symbol_catalog[i];
        if ((group==SymbolGroup::All || group==entry.group) && symbol_matches(entry,query)) matches.push_back(i);
    }
    return matches;
}
// Put the keyboard code and Unicode scalar before potentially long descriptive names.
[[nodiscard]] inline std::string western_symbol_row(const SymbolEntry& entry) {
    return symbol_text(entry.codes)+"   "+symbol_shortcut(entry.codes)+"   "+symbol_unicode_label(entry.codes)+"   "+std::string(entry.name);
}
} // namespace cs
