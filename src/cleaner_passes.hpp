#ifndef PICTURESTUDIO_CLEANER_PASSES_HPP
#define PICTURESTUDIO_CLEANER_PASSES_HPP
#include <optional>
#include <stdexcept>
#include <string_view>

namespace cs::cleaner {
inline constexpr unsigned pass_limit=100;
// Reject empty, partial, signed and out-of-range input without truncation.
[[nodiscard]] constexpr std::optional<unsigned> pass_count(std::wstring_view text) noexcept {
    if (text.empty() || text.size()>3) return {};
    unsigned value=0;
    for (const auto digit:text) {
        if (digit<L'0' || digit>L'9') return {};
        value=value*10U+static_cast<unsigned>(digit-L'0');
    }
    if (!value || value>pass_limit) return {};
    return value;
}
// A pass is a complete transformation of one immutable input.
struct Repetition {
    unsigned passes=1;
    bool stop_unchanged=true;
    // Validate non-UI callers before any image work.
    constexpr void validate() const {
        if (!passes || passes>pass_limit) throw std::invalid_argument("Choose 1 to 100 Cleaner passes");
    }
    // A fixed point requires identical output samples, not equal edit counts.
    [[nodiscard]] constexpr bool finished(unsigned completed,bool changed) const noexcept {
        return completed>=passes || (stop_unchanged && !changed);
    }
};
} // namespace cs::cleaner
#endif
