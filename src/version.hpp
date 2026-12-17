#pragma once
#include "product_version.h"
#include <string>

namespace cs {
// Expand the shared resource literals before adding the wide prefix.
#define BPS_WIDEN_RAW(s) L##s
#define BPS_WIDEN(s) BPS_WIDEN_RAW(s)
inline constexpr wchar_t program_name[]=BPS_WIDEN(BPS_PRODUCT);
inline constexpr wchar_t program_version[]=BPS_WIDEN(BPS_DISPLAY);
#undef BPS_WIDEN
#undef BPS_WIDEN_RAW
// Compose one product identification for the main window and help.
[[nodiscard]] inline std::wstring program_identity() {
    return std::wstring(program_name)+L" "+program_version;
}
// Match the product and copyright fields in Explorer.
[[nodiscard]] inline std::wstring about_text() {
    return program_identity()+L"\n" BPS_COPYRIGHT;
}
}
