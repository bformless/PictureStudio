#pragma once

#include "raster.hpp"

#include <array>
#include <functional>
#include <limits>
#include <span>
#include <stop_token>

namespace cs {

enum class Effect { Grayscale, Invert, Sepia, Brighten, Darken, Contrast, Desaturate, Saturate };

enum class RetroComputerProfile { Arcade256, C64Like, AtariSTLike, AmigaLike };
enum class RetroDitherMode { None, Ordered, FloydSteinberg };

// Configure an indexed-color retro-computer simulation with optional pixelation and dithering.
struct RetroComputerSettings {
    RetroComputerProfile profile = RetroComputerProfile::Arcade256;
    RetroDitherMode dither = RetroDitherMode::Ordered;
    unsigned pixel_size = 2;       // Logical source pixels per output block, 1..16.
    unsigned color_count = 256;    // Used by adaptive profiles within their profile-specific limit.
    double dither_strength = 100; // 0..100 percent.
};

// Validate user settings before processing any image pixels.
void validate_retro_computer(const RetroComputerSettings& settings);
// Render a full indexed-color retro interpretation, preserving per-pixel straight alpha.
[[nodiscard]] TiledImage retro_computer_image(
    TiledImage& source, const RetroComputerSettings& settings,
    std::stop_token stop = {}, const std::function<void(unsigned)>& progress = {});
// Render a bounded 1:1 preview using the identical retro shader as the full image.
void retro_computer_preview(TiledImage& source, Rect region, std::span<Pixel> output,
                            const RetroComputerSettings& settings);
// Bounded responsive preview with a crop-local approximation of the final global palette.
void retro_computer_preview_fast(TiledImage& source, Rect region, std::span<Pixel> output,
                                 const RetroComputerSettings& settings,std::stop_token stop={});

// Configure a CMYK-like subtractive screen over an 8-bit straight-alpha raster.
struct ColorHalftoneSettings {
    double radius = 8;                       // Maximum dot radius, 4..127 image pixels.
    std::array<double, 4> angles{108, 162, 90, 45}; // Cyan, magenta, yellow, black; degrees.
    double strength = 100;                  // Blend with source, 0..100 percent.
    int softness = 10;                   // Dot-edge transition, tenths of a pixel, 0..40.
};

// Validate user settings before processing image data.
void validate_color_halftone(const ColorHalftoneSettings& settings);
// Render an independent sparse raster with unchanged per-pixel alpha.
[[nodiscard]] TiledImage color_halftone_image(
    TiledImage& source, const ColorHalftoneSettings& settings,
    std::stop_token stop = {}, const std::function<void(unsigned)>& progress = {},
    unsigned worker_limit = 0);
// Render a bounded 1:1 image-region preview with the same raster algorithm.
void color_halftone_preview(TiledImage& source, Rect region,
                            std::span<Pixel> output, const ColorHalftoneSettings& settings,std::stop_token stop={});

// Apply one deterministic non-destructive-to-alpha pixel effect.
[[nodiscard]] Pixel apply_effect(Pixel pixel, Effect effect) noexcept;
// Limit artistic strength in tenths of the legacy effect; directional effects may extrapolate.
[[nodiscard]] constexpr int point_effect_limit(Effect effect) noexcept {
    switch (effect) {
        case Effect::Brighten: case Effect::Darken: case Effect::Contrast:
        case Effect::Saturate: return 100;
        case Effect::Desaturate: return 40;
        default: return 10;
    }
}
// Evaluate one strength-adjusted point effect, preserving alpha and legacy strength 1.0.
[[nodiscard]] Pixel apply_effect_amount(Pixel pixel, Effect effect, int tenths) noexcept;
// Transform independent written tiles on bounded workers without sharing mutable cache references.
[[nodiscard]] TiledImage point_effect_image(TiledImage& source, Effect effect,
    std::stop_token stop = {}, const std::function<void(unsigned)>& progress = {}, unsigned worker_limit = 0, int tenths = 10);

// Filter allocated raster tiles only, recording an optional bounded undo transaction.
[[nodiscard]] bool filter_image(TiledImage& image, EditHistory& history, Effect effect);
// Build an independently owned connected-area fill; cancellation leaves source unchanged.
// The temporary raster uses the source's cache allowance and spills tiles to disk.
[[nodiscard]] TiledImage bucket_fill_image(TiledImage& source, Point seed, Pixel fill,
    std::stop_token stop = {}, const std::function<void(unsigned)>& progress = {},
    const PixelSelection* mask=nullptr);
// Preserve reversible direct raster fills; SIZE_MAX means no artificial pixel cap.
// A caller-supplied limit is checked before any source pixel is changed.
[[nodiscard]] bool bucket_fill(TiledImage& image, EditHistory& history, Point seed,
    Pixel fill, std::size_t maximum_pixels = std::numeric_limits<std::size_t>::max());

} // namespace cs
