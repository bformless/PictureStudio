#pragma once

#include "raster.hpp"

#include <functional>
#include <stop_token>

namespace cs {

// Unsharp-mask RGB in premultiplied space while preserving the source alpha.
// Sigma must lie in (0,16]; strength must lie in (0,3].
[[nodiscard]] TiledImage sharpen_image(TiledImage& source, double sigma, double strength,
    std::stop_token stop = {}, const std::function<void(unsigned)>& progress = {},
    unsigned worker_limit = 0);

} // namespace cs
