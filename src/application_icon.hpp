#pragma once

#include <windows.h>
#include "application_icon_resource.h"

namespace cs {
// Borrow the linked icon group or the shared stock application icon.
[[nodiscard]] inline HICON application_icon(HINSTANCE instance) noexcept {
    if (instance) {
        const HICON icon=LoadIconW(instance,MAKEINTRESOURCEW(PICTURESTUDIO_APP_ICON_ID));
        if (icon) return icon;
    }
    return LoadIconW(nullptr,IDI_APPLICATION);
}
} // namespace cs
