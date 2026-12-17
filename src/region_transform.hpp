#pragma once

#include "raster.hpp"

#include <functional>
#include <stop_token>

namespace cs {

// Describe lossless axis-aligned orientation changes for a rectangular selection.
enum class RegionOrientation { Normal, FlipHorizontal, FlipVertical, RotateClockwise,
                               RotateCounterclockwise, RotateHalfTurn };

// Find the smallest rectangle containing visible (nonzero-alpha) raster pixels.
[[nodiscard]] Rect raster_alpha_bounds(TiledImage& image, std::stop_token stop = {});

// Extract a selection into its own origin-aligned, sparse raster without flattening.
[[nodiscard]] TiledImage extract_raster_region(TiledImage& source, Rect selection,
                                              std::stop_token stop = {});

// Place source pixels into an independently owned canvas, clipping either boundary.
[[nodiscard]] TiledImage place_raster_region(TiledImage& source, Rect selection,
                                             int width, int height, Point destination,
                                             std::stop_token stop = {});

// Find all nonzero sample words, including RGB at alpha zero.
[[nodiscard]] Rect raster_sample_bounds(TiledImage& image, std::stop_token stop = {});

// Find nonzero complete sample words only within the clipped source region.
[[nodiscard]] Rect raster_sample_bounds_in(TiledImage& image, Rect region, std::stop_token stop = {});
// Bound nonzero alpha within the requested region without changing hidden RGB samples.
[[nodiscard]] Rect raster_alpha_bounds_in(TiledImage& image, Rect region, std::stop_token stop = {},
    const PixelSelection* mask=nullptr);

// Translate to a checked canvas without discarding any nonzero sample.
[[nodiscard]] TiledImage translate_raster(TiledImage& source, int width, int height, Point delta,
                                          std::stop_token stop = {});

// Translate without changing the canvas; reject a move that would lose samples.
[[nodiscard]] inline TiledImage translate_raster(TiledImage& source, Point delta,
                                                std::stop_token stop = {}) {
    return translate_raster(source,source.width(),source.height(),delta,stop);
}

// Remove selected pixels in a new image, leaving source and its undo state unchanged.
[[nodiscard]] TiledImage clear_raster_region(TiledImage& source, Rect selection,
                                             std::stop_token stop = {});

// Transform a selection on the same canvas, erasing its original region before compositing.
// Straight-alpha channels are interpolated through premultiplied-alpha weights.
[[nodiscard]] TiledImage transform_raster_region(TiledImage& source, Rect selection, Rect target,
    std::stop_token stop = {}, const std::function<void(unsigned)>& progress = {},
    RegionOrientation orientation = RegionOrientation::Normal);

} // namespace cs
