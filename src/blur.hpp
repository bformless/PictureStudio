#pragma once

#include "raster.hpp"

#include <cstddef>
#include <functional>
#include <stop_token>

namespace cs {

enum class BlurMode { Box, Gaussian, FractionalBox };

// Compute an independent alpha-correct blurred raster; never mutate the source.
// Progress callbacks may run on worker threads and must be thread-safe.
[[nodiscard]] TiledImage blur_image(TiledImage& source, BlurMode mode, double amount,
                                    unsigned worker_limit = 0,
                                    std::stop_token stop = {},
                                    const std::function<void(unsigned)>& progress = {});

} // namespace cs
