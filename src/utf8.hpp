#pragma once
#include <string_view>
#include <string>

namespace cs {
// Reject malformed, overlong, out-of-range and surrogate UTF-8 sequences.
[[nodiscard]] inline bool valid_utf8(std::string_view value) noexcept {
    for (std::size_t i = 0; i < value.size();) {
        const auto lead = static_cast<unsigned char>(value[i]);
        if (lead < 0x80U) { ++i; continue; }
        if (lead < 0xC2U || lead > 0xF4U) return false;
        const int n = lead < 0xE0U ? 1 : lead < 0xF0U ? 2 : 3;
        if (i + static_cast<std::size_t>(n) >= value.size()) return false;
        const unsigned second = static_cast<unsigned char>(value[i + 1]);
        if (second < 0x80U || second > 0xBFU || (lead == 0xE0U && second < 0xA0U) ||
            (lead == 0xEDU && second >= 0xA0U) || (lead == 0xF0U && second < 0x90U) ||
            (lead == 0xF4U && second >= 0x90U)) return false;
        for (int j = 2; j <= n; ++j) {
            const unsigned next = static_cast<unsigned char>(value[i + static_cast<std::size_t>(j)]);
            if (next < 0x80U || next > 0xBFU) return false;
        }
        i += static_cast<std::size_t>(n) + 1U;
    }
    return true;
}

} // namespace cs
