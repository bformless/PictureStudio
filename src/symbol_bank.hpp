#pragma once

#include "vector_detail.hpp"
#include <array>
#include <iosfwd>

namespace cs {
// An immutable named vector definition, independent of any open document.
struct SymbolDefinition {
    std::string name;
    std::shared_ptr<const Graphic> source;
};
// Fixed slots share the same aggregate geometry and texture budgets as a vector layer.
using SymbolBank=std::array<std::optional<SymbolDefinition>,8>;

// Validate a reusable definition and its display-safe bounded UTF-8 name.
inline void validate_symbol_definition(const SymbolDefinition& symbol) {
    if (!symbol.source || symbol.name.empty() || symbol.name.size()>128U || !valid_utf8(symbol.name) ||
        std::any_of(symbol.name.begin(),symbol.name.end(),[](unsigned char ch){return ch<32U || ch==127U;}))
        throw std::invalid_argument("Invalid symbol definition or name");
    validate_graphic(*symbol.source);require_object_editable(*symbol.source);
}
// Check the total logical resource budget before storing or exporting any definitions.
inline void validate_symbol_bank(const SymbolBank& bank) {
    std::vector<Graphic> roots;roots.reserve(bank.size());
    for (const auto& entry:bank) if (entry) {validate_symbol_definition(*entry);roots.push_back(*entry->source);}
    validate_graphics(roots);
}
// Capture one editable object/group; immutable geometry remains shared.
[[nodiscard]] inline SymbolDefinition capture_symbol(const Graphic& source,std::string name) {
    SymbolDefinition result{std::move(name),std::make_shared<const Graphic>(source)};
    validate_symbol_definition(result);return result;
}
// Insert an independent editable snapshot at its requested geometry origin.
// A new copy relocates even unlinked masks, but retains their future unlink semantics.
[[nodiscard]] inline Graphic place_symbol(const SymbolDefinition& symbol,Point origin) {
    validate_symbol_definition(symbol);
    if (origin.x<-200000 || origin.x>200000 || origin.y<-200000 || origin.y>200000)
        throw std::invalid_argument("Symbol origin outside coordinate budget");
    const auto& g=*symbol.source;
    const Point delta{origin.x-g.bounds.x,origin.y-g.bounds.y};
    if (!delta.x && !delta.y) return g;
    return translate_graphic(g,delta,true);
}
// Write a bounded, versioned library with the existing vector codec and checksum.
void write_symbol_bank(std::ostream& stream,const SymbolBank& bank);
// Decode into a detached, fully validated bank before publication.
[[nodiscard]] SymbolBank read_symbol_bank(std::istream& stream);
} // namespace cs
