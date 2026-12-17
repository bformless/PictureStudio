#pragma once

#include "western_symbol_catalog.hpp"

namespace cs {
// Preserve the historical unrestricted metadata API for regression and compatibility.
inline constexpr std::array<std::string_view,8> symbol_group_names{
    "All entries","Currencies","Legal / trademark","Faith / astrology","Mathematics","Punctuation","Other Unicode symbols","Emoji 17 (all)"};
#include "unicode_symbol_data.hpp"
inline constexpr std::size_t symbol_page_size=200;
// Cache compact result indices; the GUI materializes only one page of labels.
[[nodiscard]] inline std::vector<std::size_t> find_symbols(SymbolGroup group,std::string_view query) {
    if (query.size()>symbol_query_limit || static_cast<unsigned>(group)>=symbol_group_names.size()) throw std::invalid_argument("Invalid symbol filter");
    std::vector<std::size_t> matches;
    for (std::size_t i=0;i<std::size(symbol_catalog);++i) {
        const auto& entry=symbol_catalog[i];
        if ((group==SymbolGroup::All || group==entry.group) && symbol_matches(entry,query)) matches.push_back(i);
    }
    return matches;
}
// Create a complete searchable list-row description only for a displayed item.
[[nodiscard]] inline std::string symbol_row(const SymbolEntry& entry) {
    return symbol_text(entry.codes)+"   "+std::string(entry.name)+"   ["+symbol_unicode_label(entry.codes)+"]   "+symbol_shortcut(entry.codes);
}
} // namespace cs
