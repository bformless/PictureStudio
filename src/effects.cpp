#include "effects.hpp"
#include "selection_ops.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <exception>
#include <mutex>
#include <thread>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

namespace cs {
namespace {

// Return a byte-clamped integer without floating-point color drift.
[[nodiscard]] unsigned clamped(int color) noexcept {
    return static_cast<unsigned>(std::clamp(color, 0, 255));
}

struct Rgb8 { unsigned r{}, g{}, b{}; };

struct BlockAverage {
    unsigned r{};
    unsigned g{};
    unsigned b{};
    bool empty = true;
};

struct WeightedColor {
    unsigned r{};
    unsigned g{};
    unsigned b{};
    std::uint32_t weight{};
};

struct QuantBox {
    std::size_t begin{};
    std::size_t end{};
    unsigned min_r{};
    unsigned max_r{};
    unsigned min_g{};
    unsigned max_g{};
    unsigned min_b{};
    unsigned max_b{};
    std::uint64_t weight{};
};

[[nodiscard]] constexpr unsigned snap_to_levels(unsigned value, unsigned levels) noexcept {
    if (levels <= 1U) return 0U;
    const unsigned level = (value * (levels - 1U) + 127U) / 255U;
    return (level * 255U + (levels - 1U) / 2U) / (levels - 1U);
}

[[nodiscard]] constexpr unsigned snap_to_bits(unsigned value, unsigned bits) noexcept {
    return bits >= 8U ? value : snap_to_levels(value, 1U << bits);
}

[[nodiscard]] constexpr unsigned square_distance(unsigned a, unsigned b) noexcept {
    const int delta = static_cast<int>(a) - static_cast<int>(b);
    return static_cast<unsigned>(delta * delta);
}

// Fixed 16-color Commodore-64-inspired palette.
constexpr std::array<Rgb8, 16> c64_palette{{
    {0x00U, 0x00U, 0x00U}, {0xFFU, 0xFFU, 0xFFU}, {0x88U, 0x00U, 0x00U}, {0xAAU, 0xFFU, 0xEEU},
    {0xCCU, 0x44U, 0xCCU}, {0x00U, 0xCCU, 0x55U}, {0x00U, 0x00U, 0xAAU}, {0xEEU, 0xEEU, 0x77U},
    {0xDDU, 0x88U, 0x55U}, {0x66U, 0x44U, 0x00U}, {0xFFU, 0x77U, 0x77U}, {0x33U, 0x33U, 0x33U},
    {0x77U, 0x77U, 0x77U}, {0xAAU, 0xFFU, 0x66U}, {0x00U, 0x88U, 0xFFU}, {0xBBU, 0xBBU, 0xBBU}
}};

struct RetroProfileSpec {
    unsigned max_colors{};
    unsigned master_bits{};
    bool fixed_palette = false;
};

[[nodiscard]] RetroProfileSpec retro_profile_spec(RetroComputerProfile profile) noexcept {
    switch (profile) {
        case RetroComputerProfile::Arcade256: return {256U, 5U, false};
        case RetroComputerProfile::C64Like: return {16U, 0U, true};
        case RetroComputerProfile::AtariSTLike: return {16U, 3U, false};
        case RetroComputerProfile::AmigaLike: return {32U, 4U, false};
    }
    return {256U, 5U, false};
}

// Compute the alpha-weighted average source color of one pixelated block.
template <class Fetch>
[[nodiscard]] BlockAverage sample_block(Fetch& fetch, Rect region,
                                        int start_x, int start_y, unsigned pixel_size) {
    const int first_x = std::max(start_x, region.x);
    const int first_y = std::max(start_y, region.y);
    const int last_x = std::min(start_x + static_cast<int>(pixel_size), region.x + region.w);
    const int last_y = std::min(start_y + static_cast<int>(pixel_size), region.y + region.h);
    if (first_x >= last_x || first_y >= last_y) return {};
    std::uint64_t alpha_sum = 0;
    std::uint64_t red = 0;
    std::uint64_t green = 0;
    std::uint64_t blue = 0;
    for (int y = first_y; y < last_y; ++y) {
        for (int x = first_x; x < last_x; ++x) {
            const Pixel pixel = fetch(x, y);
            const unsigned alpha = (pixel >> 24U) & 255U;
            alpha_sum += alpha;
            red += static_cast<std::uint64_t>((pixel >> 16U) & 255U) * alpha;
            green += static_cast<std::uint64_t>((pixel >> 8U) & 255U) * alpha;
            blue += static_cast<std::uint64_t>(pixel & 255U) * alpha;
        }
    }
    if (alpha_sum == 0U) return {};
    return {
        static_cast<unsigned>((red + alpha_sum / 2U) / alpha_sum),
        static_cast<unsigned>((green + alpha_sum / 2U) / alpha_sum),
        static_cast<unsigned>((blue + alpha_sum / 2U) / alpha_sum),
        false
    };
}

// Fill one rectangular output block while preserving each original pixel's alpha.
template <class Fetch, class Store>
void write_block(Fetch& fetch, Store& store, Rect region,
                 int start_x, int start_y, unsigned pixel_size, Rgb8 mapped) {
    const int first_x = std::max(start_x, region.x);
    const int first_y = std::max(start_y, region.y);
    const int last_x = std::min(start_x + static_cast<int>(pixel_size), region.x + region.w);
    const int last_y = std::min(start_y + static_cast<int>(pixel_size), region.y + region.h);
    for (int y = first_y; y < last_y; ++y) {
        for (int x = first_x; x < last_x; ++x) {
            const Pixel original = fetch(x, y);
            const unsigned alpha = (original >> 24U) & 255U;
            if (alpha == 0U) continue;
            store(x - region.x, y - region.y, rgba(mapped.r, mapped.g, mapped.b, alpha));
        }
    }
}

void compute_box_bounds(QuantBox& box, const std::vector<WeightedColor>& colors) {
    box.min_r = box.min_g = box.min_b = 255U;
    box.max_r = box.max_g = box.max_b = 0U;
    box.weight = 0U;
    for (std::size_t i = box.begin; i < box.end; ++i) {
        const auto& color = colors[i];
        box.min_r = std::min(box.min_r, color.r);
        box.max_r = std::max(box.max_r, color.r);
        box.min_g = std::min(box.min_g, color.g);
        box.max_g = std::max(box.max_g, color.g);
        box.min_b = std::min(box.min_b, color.b);
        box.max_b = std::max(box.max_b, color.b);
        box.weight += color.weight;
    }
}

[[nodiscard]] bool split_box(QuantBox& box, std::vector<WeightedColor>& colors, QuantBox& right) {
    if (box.end - box.begin < 2U) return false;
    const unsigned range_r = box.max_r - box.min_r;
    const unsigned range_g = box.max_g - box.min_g;
    const unsigned range_b = box.max_b - box.min_b;
    if (range_r == 0U && range_g == 0U && range_b == 0U) return false;
    const auto by_red = [](const WeightedColor& a, const WeightedColor& b) {
        return a.r < b.r || (a.r == b.r && (a.g < b.g || (a.g == b.g && a.b < b.b)));
    };
    const auto by_green = [](const WeightedColor& a, const WeightedColor& b) {
        return a.g < b.g || (a.g == b.g && (a.r < b.r || (a.r == b.r && a.b < b.b)));
    };
    const auto by_blue = [](const WeightedColor& a, const WeightedColor& b) {
        return a.b < b.b || (a.b == b.b && (a.r < b.r || (a.r == b.r && a.g < b.g)));
    };
    auto begin = colors.begin() + static_cast<std::ptrdiff_t>(box.begin);
    auto end = colors.begin() + static_cast<std::ptrdiff_t>(box.end);
    if (range_r >= range_g && range_r >= range_b) std::sort(begin, end, by_red);
    else if (range_g >= range_b) std::sort(begin, end, by_green);
    else std::sort(begin, end, by_blue);
    const std::uint64_t half = box.weight / 2U;
    std::uint64_t accumulated = 0U;
    std::size_t split = box.begin;
    for (; split < box.end; ++split) {
        accumulated += colors[split].weight;
        if (accumulated >= half) {
            ++split;
            break;
        }
    }
    if (split <= box.begin || split >= box.end) return false;
    right = {split, box.end};
    box.end = split;
    compute_box_bounds(box, colors);
    compute_box_bounds(right, colors);
    return true;
}

[[nodiscard]] std::vector<Rgb8> adaptive_palette(
    const std::vector<WeightedColor>& histogram, unsigned target_colors, unsigned snap_bits) {
    if (histogram.empty() || target_colors == 0U) return {};
    std::vector<WeightedColor> colors = histogram;
    std::vector<QuantBox> boxes;
    boxes.reserve(target_colors);
    boxes.push_back({0U, colors.size()});
    compute_box_bounds(boxes.front(), colors);
    while (boxes.size() < target_colors) {
        auto best = boxes.end();
        std::uint64_t best_score = 0U;
        for (auto it = boxes.begin(); it != boxes.end(); ++it) {
            const unsigned span = std::max({it->max_r - it->min_r, it->max_g - it->min_g, it->max_b - it->min_b});
            if (it->end - it->begin < 2U || span == 0U) continue;
            const std::uint64_t score = static_cast<std::uint64_t>(span) * it->weight;
            if (score >= best_score) {
                best_score = score;
                best = it;
            }
        }
        if (best == boxes.end()) break;
        QuantBox right{};
        if (!split_box(*best, colors, right)) break;
        boxes.push_back(right);
    }
    std::vector<Rgb8> palette;
    palette.reserve(boxes.size());
    for (const auto& box : boxes) {
        std::uint64_t red = 0U, green = 0U, blue = 0U, weight = 0U;
        for (std::size_t i = box.begin; i < box.end; ++i) {
            red += static_cast<std::uint64_t>(colors[i].r) * colors[i].weight;
            green += static_cast<std::uint64_t>(colors[i].g) * colors[i].weight;
            blue += static_cast<std::uint64_t>(colors[i].b) * colors[i].weight;
            weight += colors[i].weight;
        }
        if (weight == 0U) continue;
        const Rgb8 color{
            snap_to_bits(static_cast<unsigned>((red + weight / 2U) / weight), snap_bits),
            snap_to_bits(static_cast<unsigned>((green + weight / 2U) / weight), snap_bits),
            snap_to_bits(static_cast<unsigned>((blue + weight / 2U) / weight), snap_bits)
        };
        const bool exists = std::any_of(palette.begin(), palette.end(), [color](const Rgb8& other) {
            return other.r == color.r && other.g == color.g && other.b == color.b;
        });
        if (!exists) palette.push_back(color);
    }
    if (palette.empty()) palette.push_back({0U, 0U, 0U});
    return palette;
}

// Enumerate only pixelation blocks touched by written source tiles in row-major order.
class ActiveRetroBlocks {
public:
    ActiveRetroBlocks(TiledImage& source, unsigned pixel_size)
        : pixel_size_(static_cast<int>(pixel_size)), image_width_(source.width()),
          image_height_(source.height()), tile_rows_(static_cast<std::size_t>(source.tile_rows())) {
        for (const Point point : source.written_tiles())
            tile_rows_[static_cast<std::size_t>(point.y)].push_back(point.x);
    }

    // Produce sorted, merged block intervals for one logical pixelation row.
    void ranges(int block_y, std::vector<std::pair<int, int>>& intervals) const {
        intervals.clear();
        const int first_y = block_y * pixel_size_;
        const int last_y = std::min(image_height_ - 1, first_y + pixel_size_ - 1);
        const int first_tile_y = first_y / tile_side;
        const int last_tile_y = last_y / tile_side;
        for (int ty = first_tile_y; ty <= last_tile_y; ++ty) {
            for (const int tx : tile_rows_[static_cast<std::size_t>(ty)]) {
                const int left = tx * tile_side / pixel_size_;
                const int right = (std::min(image_width_, (tx + 1) * tile_side) - 1) / pixel_size_;
                intervals.emplace_back(left, right);
            }
        }
        std::sort(intervals.begin(), intervals.end());
        std::size_t write = 0U;
        for (const auto& range : intervals) {
            if (write == 0U || intervals[write - 1U].second + 1 < range.first)
                intervals[write++] = range;
            else
                intervals[write - 1U].second = std::max(intervals[write - 1U].second, range.second);
        }
        intervals.resize(write);
    }

private:
    int pixel_size_{};
    int image_width_{};
    int image_height_{};
    std::vector<std::vector<int>> tile_rows_;
};

// Return the exact output tile set affected by block-aligned written input tiles.
[[nodiscard]] std::vector<Point> retro_output_tiles(TiledImage& source, unsigned pixel_size) {
    const int side = static_cast<int>(pixel_size);
    const int columns = source.tile_columns();
    std::vector<std::size_t> ids;
    const auto written = source.written_tiles();
    ids.reserve(written.size() * 4U);
    for (const Point tile : written) {
        const int sx0 = tile.x * tile_side, sy0 = tile.y * tile_side;
        const int sx1 = std::min(source.width(), sx0 + tile_side) - 1;
        const int sy1 = std::min(source.height(), sy0 + tile_side) - 1;
        const int x0 = (sx0 / side) * side;
        const int y0 = (sy0 / side) * side;
        const int x1 = std::min(source.width() - 1, ((sx1 / side) + 1) * side - 1);
        const int y1 = std::min(source.height() - 1, ((sy1 / side) + 1) * side - 1);
        for (int ty = y0 / tile_side; ty <= y1 / tile_side; ++ty)
            for (int tx = x0 / tile_side; tx <= x1 / tile_side; ++tx)
                ids.push_back(static_cast<std::size_t>(ty) * static_cast<std::size_t>(columns) +
                              static_cast<std::size_t>(tx));
    }
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    std::vector<Point> result;
    result.reserve(ids.size());
    for (const auto id : ids)
        result.push_back({static_cast<int>(id % static_cast<std::size_t>(columns)),
                          static_cast<int>(id / static_cast<std::size_t>(columns))});
    return result;
}

// Map alpha-averaged RGB samples into a shared, bounded palette histogram bin.
[[nodiscard]] constexpr std::size_t retro_histogram_bin(
    BlockAverage sample, unsigned bits) noexcept {
    const unsigned mask = (1U << bits) - 1U;
    const unsigned r = (sample.r * mask + 127U) / 255U;
    const unsigned g = (sample.g * mask + 127U) / 255U;
    const unsigned b = (sample.b * mask + 127U) / 255U;
    return (static_cast<std::size_t>(r) << (bits * 2U)) |
           (static_cast<std::size_t>(g) << bits) | b;
}

// Restore palette samples from full-range bins, not from truncated bin indices.
[[nodiscard]] std::vector<WeightedColor> retro_weighted_colors(
    const std::vector<std::uint32_t>& histogram, unsigned bits) {
    const unsigned mask = (1U << bits) - 1U;
    std::vector<WeightedColor> result;
    result.reserve(1024U);
    for (std::size_t index = 0; index < histogram.size(); ++index) {
        const std::uint32_t weight = histogram[index];
        if (weight == 0U) continue;
        const unsigned r = static_cast<unsigned>((index >> (bits * 2U)) & mask);
        const unsigned g = static_cast<unsigned>((index >> bits) & mask);
        const unsigned b = static_cast<unsigned>(index & mask);
        result.push_back({(r * 255U + mask / 2U) / mask,
                          (g * 255U + mask / 2U) / mask,
                          (b * 255U + mask / 2U) / mask, weight});
    }
    return result;
}

[[nodiscard]] std::vector<WeightedColor> build_histogram(
    TiledImage& source, Rect region, const RetroComputerSettings& settings, std::stop_token stop) {
    const RetroProfileSpec spec = retro_profile_spec(settings.profile);
    const unsigned bits = spec.master_bits == 0U ? 4U : spec.master_bits;
    const std::size_t size = static_cast<std::size_t>(1U) << (bits * 3U);
    std::vector<std::uint32_t> histogram(size, 0U);
    auto fetch = [&source](int x, int y) { return source.pixel(x, y); };
    const int blocks_y = (region.h + static_cast<int>(settings.pixel_size) - 1) /
                         static_cast<int>(settings.pixel_size);
    const ActiveRetroBlocks active(source, settings.pixel_size);
    std::vector<std::pair<int, int>> spans;
    for (int by = 0; by < blocks_y; ++by) {
        if (stop.stop_requested()) throw std::runtime_error("Retro conversion cancelled");
        active.ranges(by, spans);
        for (const auto& [first, last] : spans) {
            for (int bx = first; bx <= last; ++bx) {
                const BlockAverage sample = sample_block(fetch, region,
                    region.x + bx * static_cast<int>(settings.pixel_size),
                    region.y + by * static_cast<int>(settings.pixel_size), settings.pixel_size);
                if (sample.empty) continue;
                ++histogram[retro_histogram_bin(sample, bits)];
            }
        }
    }
    return retro_weighted_colors(histogram, bits);
}

[[nodiscard]] std::vector<Rgb8> make_retro_palette(
    TiledImage& source, Rect region, const RetroComputerSettings& settings, std::stop_token stop) {
    const RetroProfileSpec spec = retro_profile_spec(settings.profile);
    if (spec.fixed_palette) return {c64_palette.begin(), c64_palette.end()};
    const unsigned requested = std::min(settings.color_count, spec.max_colors);
    return adaptive_palette(build_histogram(source, region, settings, stop), requested, spec.master_bits);
}

[[nodiscard]] Rgb8 nearest_palette_color(const std::vector<Rgb8>& palette, double red, double green, double blue) {
    const unsigned r = static_cast<unsigned>(std::clamp(std::lround(red), 0L, 255L));
    const unsigned g = static_cast<unsigned>(std::clamp(std::lround(green), 0L, 255L));
    const unsigned b = static_cast<unsigned>(std::clamp(std::lround(blue), 0L, 255L));
    std::size_t best = 0U;
    unsigned best_error = std::numeric_limits<unsigned>::max();
    for (std::size_t i = 0; i < palette.size(); ++i) {
        const auto& color = palette[i];
        const unsigned error = square_distance(r, color.r) + square_distance(g, color.g) + square_distance(b, color.b);
        if (error < best_error) {
            best_error = error;
            best = i;
            if (error == 0U) break;
        }
    }
    return palette[best];
}

[[nodiscard]] double ordered_dither_delta(int block_x, int block_y, double strength, std::size_t palette_size) noexcept {
    static constexpr std::array<int, 16> bayer4x4{0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};
    const int rank = bayer4x4[static_cast<std::size_t>(block_y & 3) * 4U + static_cast<std::size_t>(block_x & 3)];
    const double centered = (static_cast<double>(rank) - 7.5) / 7.5;
    const double amplitude = std::max(8.0, 192.0 / std::sqrt(static_cast<double>(std::max<std::size_t>(palette_size, 1U))));
    return centered * amplitude * static_cast<double>(strength) / 100.0;
}

struct DiffusionError {
    double r = 0.0;
    double g = 0.0;
    double b = 0.0;
};

// Share the full-image renderer between preview mode and full output generation.
template <class Fetch, class Store>
void render_retro_region(Fetch& fetch, Store& store, Rect sample_bounds, Rect write_bounds,
                         const RetroComputerSettings& settings, const std::vector<Rgb8>& palette,
                         std::stop_token stop, const std::function<void(unsigned)>& progress) {
    const int first_block_x = write_bounds.x / static_cast<int>(settings.pixel_size);
    const int first_block_y = write_bounds.y / static_cast<int>(settings.pixel_size);
    const int last_block_x = (write_bounds.x + write_bounds.w - 1) / static_cast<int>(settings.pixel_size);
    const int last_block_y = (write_bounds.y + write_bounds.h - 1) / static_cast<int>(settings.pixel_size);
    const int blocks_x = last_block_x - first_block_x + 1;
    const int blocks_y = last_block_y - first_block_y + 1;
    if (blocks_x <= 0 || blocks_y <= 0) return;
    const bool ordered = settings.dither == RetroDitherMode::Ordered && settings.dither_strength != 0U;
    const bool diffuse = settings.dither == RetroDitherMode::FloydSteinberg && settings.dither_strength != 0U;
    std::vector<DiffusionError> current;
    std::vector<DiffusionError> next;
    if (diffuse) {
        current.assign(static_cast<std::size_t>(blocks_x + 2), {});
        next.assign(static_cast<std::size_t>(blocks_x + 2), {});
    }
    const double strength_scale = static_cast<double>(settings.dither_strength) / 100.0;
    for (int by = 0; by < blocks_y; ++by) {
        if (stop.stop_requested()) throw std::runtime_error("Retro conversion cancelled");
        if (diffuse) std::fill(next.begin(), next.end(), DiffusionError{});
        const int global_by = first_block_y + by;
        for (int bx = 0; bx < blocks_x; ++bx) {
            const int global_bx = first_block_x + bx;
            const int start_x = global_bx * static_cast<int>(settings.pixel_size);
            const int start_y = global_by * static_cast<int>(settings.pixel_size);
            const BlockAverage block = sample_block(fetch, sample_bounds, start_x, start_y, settings.pixel_size);
            if (block.empty) continue;
            double red = static_cast<double>(block.r);
            double green = static_cast<double>(block.g);
            double blue = static_cast<double>(block.b);
            if (ordered) {
                const double delta = ordered_dither_delta(global_bx, global_by, settings.dither_strength, palette.size());
                red = std::clamp(red + delta, 0.0, 255.0);
                green = std::clamp(green + delta, 0.0, 255.0);
                blue = std::clamp(blue + delta, 0.0, 255.0);
            } else if (diffuse) {
                const DiffusionError& error = current[static_cast<std::size_t>(bx + 1)];
                red = std::clamp(red + error.r, 0.0, 255.0);
                green = std::clamp(green + error.g, 0.0, 255.0);
                blue = std::clamp(blue + error.b, 0.0, 255.0);
            }
            const Rgb8 mapped = nearest_palette_color(palette, red, green, blue);
            write_block(fetch, store, write_bounds, start_x, start_y, settings.pixel_size, mapped);
            if (diffuse) {
                const double err_r = (red - static_cast<double>(mapped.r)) * strength_scale;
                const double err_g = (green - static_cast<double>(mapped.g)) * strength_scale;
                const double err_b = (blue - static_cast<double>(mapped.b)) * strength_scale;
                auto add = [&](std::vector<DiffusionError>& row, int index, double factor) {
                    row[static_cast<std::size_t>(index)].r += err_r * factor;
                    row[static_cast<std::size_t>(index)].g += err_g * factor;
                    row[static_cast<std::size_t>(index)].b += err_b * factor;
                };
                add(current, bx + 2, 7.0 / 16.0);
                add(next, bx, 3.0 / 16.0);
                add(next, bx + 1, 5.0 / 16.0);
                add(next, bx + 2, 1.0 / 16.0);
            }
        }
        if (diffuse) current.swap(next);
        if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(by + 1) * 100U /
                                               static_cast<unsigned>(blocks_y)));
    }
}

// Preserve global Floyd-Steinberg error propagation while skipping empty block spans.
template <class Fetch, class Store>
void render_retro_diffusion(Fetch& fetch, Store& store, TiledImage& source,
                            Rect output_region, const RetroComputerSettings& settings,
                            const std::vector<Rgb8>& palette, std::stop_token stop,
                            const std::function<void(unsigned)>& progress) {
    const int side = static_cast<int>(settings.pixel_size);
    const int block_columns = (source.width() + side - 1) / side;
    const int last_row = (output_region.y + output_region.h - 1) / side;
    const Rect entire{0, 0, source.width(), source.height()};
    std::vector<DiffusionError> current(static_cast<std::size_t>(block_columns + 2));
    std::vector<DiffusionError> next(current.size());
    const ActiveRetroBlocks active(source, settings.pixel_size);
    std::vector<std::pair<int, int>> spans;
    const double strength_scale = static_cast<double>(settings.dither_strength) / 100.0;
    for (int by = 0; by <= last_row; ++by) {
        if (stop.stop_requested()) throw std::runtime_error("Retro conversion cancelled");
        std::fill(next.begin(), next.end(), DiffusionError{});
        active.ranges(by, spans);
        for (const auto& [first, last] : spans) {
            for (int bx = first; bx <= last; ++bx) {
                const int start_x = bx * side, start_y = by * side;
                const BlockAverage block = sample_block(fetch, entire, start_x, start_y, settings.pixel_size);
                if (block.empty) continue;
                const auto& error = current[static_cast<std::size_t>(bx + 1)];
                const double red = std::clamp(static_cast<double>(block.r) + error.r, 0.0, 255.0);
                const double green = std::clamp(static_cast<double>(block.g) + error.g, 0.0, 255.0);
                const double blue = std::clamp(static_cast<double>(block.b) + error.b, 0.0, 255.0);
                const Rgb8 mapped = nearest_palette_color(palette, red, green, blue);
                write_block(fetch, store, output_region, start_x, start_y, settings.pixel_size, mapped);
                const double dr = (red - static_cast<double>(mapped.r)) * strength_scale;
                const double dg = (green - static_cast<double>(mapped.g)) * strength_scale;
                const double db = (blue - static_cast<double>(mapped.b)) * strength_scale;
                const auto add = [&](std::vector<DiffusionError>& row, int index, double weight) {
                    auto& dst = row[static_cast<std::size_t>(index)];
                    dst.r += dr * weight;
                    dst.g += dg * weight;
                    dst.b += db * weight;
                };
                add(current, bx + 2, 7.0 / 16.0);
                add(next, bx, 3.0 / 16.0);
                add(next, bx + 1, 5.0 / 16.0);
                add(next, bx + 2, 1.0 / 16.0);
            }
        }
        current.swap(next);
        if (progress) progress(static_cast<unsigned>(
            (static_cast<std::uint64_t>(by) + 1U) * 100U /
            (static_cast<std::uint64_t>(last_row) + 1U)));
    }
}

// Convert circular dot radii to the coverage of a normalized square screen cell.
[[nodiscard]] double dot_coverage(double radius) noexcept {
    if (radius <= 0.5) return std::numbers::pi_v<double> * radius * radius;
    const double square = radius * radius;
    const double corner = std::sqrt(square - 0.25);
    return std::numbers::pi_v<double> * square -
        4.0 * (square * std::acos(0.5 / radius) - 0.5 * corner);
}

// Keep one reusable halftone kernel, with coverage-calibrated dot radii.
struct HalftoneKernel {
    struct Screen { double cos_angle{}, sin_angle{}; };
    std::array<Screen, 4> screens{};
    std::array<double, 256> radii{};
    double pitch{};
    double edge_width{};
    unsigned strength{};

    // Precompute trigonometry and coverage thresholds once per rendered region.
    explicit HalftoneKernel(const ColorHalftoneSettings& settings) {
        pitch = std::sqrt(2.0) * static_cast<double>(settings.radius);
        edge_width = static_cast<double>(settings.softness) / 10.0;
        strength = static_cast<unsigned>(std::lround(settings.strength*10.0));
        for (std::size_t channel = 0; channel < screens.size(); ++channel) {
            const double angle = static_cast<double>(settings.angles[channel]) *
                std::numbers::pi_v<double> / 180.0;
            screens[channel] = {std::cos(angle), std::sin(angle)};
        }
        radii.front() = 0.0;
        radii.back() = static_cast<double>(settings.radius);
        for (unsigned ink = 1; ink < 255U; ++ink) {
            double low = 0.0;
            double high = 1.0 / std::sqrt(2.0);
            const double wanted = static_cast<double>(ink) / 255.0;
            for (unsigned step = 0; step < 22U; ++step) {
                const double mid = (low + high) * 0.5;
                if (dot_coverage(mid) < wanted) low = mid;
                else high = mid;
            }
            radii[ink] = (low + high) * 0.5 * pitch;
        }
    }
};

// Cache small screen cells without dynamic allocations or global state.
struct ScreenCache {
    struct Entry {
        int x = (std::numeric_limits<int>::min)();
        int y = (std::numeric_limits<int>::min)();
        unsigned char ink = 0;
    };
    std::array<Entry, 128> entries{};
};

// Sample five alpha-weighted positions to estimate a screen cell's average ink.
template <class Fetch>
[[nodiscard]] unsigned sample_screen_cell(Fetch& source, int image_width, int image_height,
                                          const HalftoneKernel& kernel, unsigned channel,
                                          int cell_x, int cell_y) {
    const auto& screen = kernel.screens[channel];
    const double u = (static_cast<double>(cell_x) + 0.5) * kernel.pitch;
    const double v = (static_cast<double>(cell_y) + 0.5) * kernel.pitch;
    const double center_x = u * screen.cos_angle - v * screen.sin_angle;
    const double center_y = u * screen.sin_angle + v * screen.cos_angle;
    const double step = kernel.pitch * 0.25;
    const std::array<double, 5> offset_x{0.0, step, -step, 0.0, 0.0};
    const std::array<double, 5> offset_y{0.0, 0.0, 0.0, step, -step};
    std::uint64_t accumulated_alpha = 0;
    std::uint64_t red = 0, green = 0, blue = 0;
    for (std::size_t n = 0; n < offset_x.size(); ++n) {
        const double dx = offset_x[n] * screen.cos_angle - offset_y[n] * screen.sin_angle;
        const double dy = offset_x[n] * screen.sin_angle + offset_y[n] * screen.cos_angle;
        const int sx = std::clamp(static_cast<int>(std::floor(center_x + dx)), 0, image_width - 1);
        const int sy = std::clamp(static_cast<int>(std::floor(center_y + dy)), 0, image_height - 1);
        const Pixel pixel = source(sx, sy);
        const unsigned alpha = (pixel >> 24U) & 255U;
        accumulated_alpha += alpha;
        red += static_cast<std::uint64_t>((pixel >> 16U) & 255U) * alpha;
        green += static_cast<std::uint64_t>((pixel >> 8U) & 255U) * alpha;
        blue += static_cast<std::uint64_t>(pixel & 255U) * alpha;
    }
    if (accumulated_alpha == 0U) return 0U;
    const auto rounded = [accumulated_alpha](std::uint64_t total) -> unsigned {
        return static_cast<unsigned>((total + accumulated_alpha / 2U) / accumulated_alpha);
    };
    const unsigned r = rounded(red);
    const unsigned g = rounded(green);
    const unsigned b = rounded(blue);
    const unsigned highest = std::max({r, g, b});
    if (channel == 3U) return 255U - highest;
    if (highest == 0U) return 0U;
    const unsigned component = channel == 0U ? r : channel == 1U ? g : b;
    return (255U * (highest - component) + highest / 2U) / highest;
}

// Resolve a cached cell and produce its antialiased ink contribution.
template <class Fetch>
[[nodiscard]] unsigned screen_ink(Fetch& source, int image_width, int image_height,
                                   const HalftoneKernel& kernel, ScreenCache& cache,
                                   unsigned channel, double px, double py) {
    const auto& screen = kernel.screens[channel];
    const double u = (px * screen.cos_angle + py * screen.sin_angle) / kernel.pitch;
    const double v = (-px * screen.sin_angle + py * screen.cos_angle) / kernel.pitch;
    const double fu = std::floor(u);
    const double fv = std::floor(v);
    const int cell_x = static_cast<int>(fu);
    const int cell_y = static_cast<int>(fv);
    constexpr std::uint32_t hash_mask = 127U;
    const auto hash = (static_cast<std::uint32_t>(cell_x) * 0x9E3779B9U) ^
                      (static_cast<std::uint32_t>(cell_y) * 0x85EBCA6BU);
    auto& entry = cache.entries[hash & hash_mask];
    if (entry.x != cell_x || entry.y != cell_y) {
        entry.ink = static_cast<unsigned char>(
            sample_screen_cell(source, image_width, image_height, kernel, channel, cell_x, cell_y));
        entry.x = cell_x;
        entry.y = cell_y;
    }
    if (entry.ink == 0U || entry.ink == 255U) return entry.ink;
    const double dx = (u - fu - 0.5) * kernel.pitch;
    const double dy = (v - fv - 0.5) * kernel.pitch;
    const double squared = dx * dx + dy * dy;
    const double radius = kernel.radii[entry.ink];
    if (kernel.edge_width == 0.0) return squared < radius * radius ? 255U : 0U;
    const double inner = std::max(0.0, radius - kernel.edge_width * 0.5);
    const double outer = radius + kernel.edge_width * 0.5;
    if (squared <= inner * inner) return 255U;
    if (squared >= outer * outer) return 0U;
    const double strength = (outer - std::sqrt(squared)) / (outer - inner);
    return static_cast<unsigned>(std::clamp(std::lround(strength * 255.0), 0L, 255L));
}

// Use one identical shader for tile-based full images and interactive previews.
template <class Fetch>
void render_halftone_region(Fetch& source, int image_width, int image_height,
                            Rect region, const HalftoneKernel& kernel,
                            const Pixel* input, std::size_t input_stride,
                            Pixel* output, std::size_t output_stride,std::stop_token stop) {
    std::array<ScreenCache, 4> caches{};
    const unsigned original_weight = 1000U - kernel.strength;
    for (int y = 0; y < region.h; ++y) {
        if (stop.stop_requested()) throw std::runtime_error("Color halftone cancelled");
        for (int x = 0; x < region.w; ++x) {
            const std::size_t input_index = static_cast<std::size_t>(y) * input_stride +
                                             static_cast<std::size_t>(x);
            const std::size_t output_index = static_cast<std::size_t>(y) * output_stride +
                                              static_cast<std::size_t>(x);
            const Pixel original = input ? input[input_index] : source(region.x + x, region.y + y);
            if ((original >> 24U) == 0U || kernel.strength == 0U) {
                output[output_index] = original;
                continue;
            }
            const double px = static_cast<double>(region.x + x) + 0.5;
            const double py = static_cast<double>(region.y + y) + 0.5;
            const unsigned cyan = screen_ink(source, image_width, image_height, kernel, caches[0], 0U, px, py);
            const unsigned magenta = screen_ink(source, image_width, image_height, kernel, caches[1], 1U, px, py);
            const unsigned yellow = screen_ink(source, image_width, image_height, kernel, caches[2], 2U, px, py);
            const unsigned black = screen_ink(source, image_width, image_height, kernel, caches[3], 3U, px, py);
            const unsigned key = 255U - black;
            const auto mix = [original_weight, &kernel](unsigned original_color, unsigned ink) -> unsigned {
                return (original_color * original_weight + ink * kernel.strength + 500U) / 1000U;
            };
            const unsigned red = mix((original >> 16U) & 255U, ((255U - cyan) * key + 127U) / 255U);
            const unsigned green = mix((original >> 8U) & 255U, ((255U - magenta) * key + 127U) / 255U);
            const unsigned blue = mix(original & 255U, ((255U - yellow) * key + 127U) / 255U);
            output[output_index] = rgba(red, green, blue, (original >> 24U) & 255U);
        }
    }
}

// Copy an edge-clipped, tile-sized working set and halo into one reusable contiguous buffer.
void snapshot_halftone_source(TiledImage& source, Rect region, int halo,
                              Rect& bounds, std::vector<Pixel>& pixels) {
    const int x0 = std::max(0, region.x - halo);
    const int y0 = std::max(0, region.y - halo);
    const int x1 = std::min(source.width(), region.x + region.w + halo);
    const int y1 = std::min(source.height(), region.y + region.h + halo);
    bounds = {x0, y0, x1 - x0, y1 - y0};
    pixels.resize(static_cast<std::size_t>(bounds.w) * static_cast<std::size_t>(bounds.h));
    for (int y = y0; y < y1; ++y) {
        Pixel* row = pixels.data() + static_cast<std::size_t>(y - y0) * static_cast<std::size_t>(bounds.w);
        int x = x0;
        while (x < x1) {
            const Tile& tile = source.tile(x / tile_side, y / tile_side);
            const int n = std::min(x1 - x, tile_side - x % tile_side);
            const Pixel* input = tile.data() + static_cast<std::size_t>(y % tile_side) * tile_side +
                                 static_cast<std::size_t>(x % tile_side);
            std::copy_n(input, static_cast<std::size_t>(n), row + (x - x0));
            x += n;
        }
    }
}

} // namespace

// Accept bounded decimal tenths while tolerating only binary representation error.
[[nodiscard]] static bool valid_decimal_tenth(double value,double low,double high) noexcept {
    if (!std::isfinite(value) || value<low || value>high) return false;
    const double scaled=value*10.0;
    return std::abs(scaled-std::round(scaled))<1e-8;
}

void validate_retro_computer(const RetroComputerSettings& settings) {
    const RetroProfileSpec spec = retro_profile_spec(settings.profile);
    if (settings.pixel_size < 1U || settings.pixel_size > 16U ||
        !valid_decimal_tenth(settings.dither_strength,0.0,100.0) || settings.color_count < 2U ||
        settings.color_count > spec.max_colors) {
        throw std::invalid_argument("Invalid retro-computer pixel size, palette size or dithering strength");
    }
}

TiledImage retro_computer_image(TiledImage& source, const RetroComputerSettings& settings,
                                std::stop_token stop, const std::function<void(unsigned)>& progress) {
    validate_retro_computer(settings);
    if (stop.stop_requested()) throw std::runtime_error("Retro conversion cancelled");
    const Rect entire{0, 0, source.width(), source.height()};
    TiledImage result = empty_raster_like(source);
    const auto tiles = retro_output_tiles(source, settings.pixel_size);
    if (tiles.empty()) {
        if (progress) progress(100U);
        return result;
    }
    const auto palette = make_retro_palette(source, entire, settings, stop);
    const bool diffuse = settings.dither == RetroDitherMode::FloydSteinberg &&
                         settings.dither_strength != 0U;
    if (diffuse) {
        auto fetch = [&source](int x, int y) { return source.pixel(x, y); };
        auto store = [&result](int x, int y, Pixel pixel) { result.set_pixel(x, y, pixel); };
        render_retro_diffusion(fetch, store, source, entire, settings, palette, stop, progress);
        return result;
    }
    const unsigned hardware = std::max(1U, std::thread::hardware_concurrency());
    const unsigned workers = static_cast<unsigned>(std::min<std::size_t>(
        std::min(hardware, 8U), (tiles.size() + 3U) / 4U));
    std::atomic<std::size_t> next{0U}, completed{0U};
    std::atomic<bool> failed{false};
    std::mutex read_mutex, write_mutex, error_mutex, progress_mutex;
    unsigned reported = 0U;
    std::exception_ptr first_error;
    const auto process = [&]() {
        try {
            std::vector<Pixel> pixels;
            Rect bounds{};
            auto output = std::make_unique<Tile>();
            while (!stop.stop_requested() && !failed.load(std::memory_order_relaxed)) {
                const std::size_t i = next.fetch_add(1U, std::memory_order_relaxed);
                if (i >= tiles.size()) break;
                const Point location = tiles[i];
                const Rect region{location.x * tile_side, location.y * tile_side,
                    std::min(tile_side, source.width() - location.x * tile_side),
                    std::min(tile_side, source.height() - location.y * tile_side)};
                {
                    std::lock_guard guard(read_mutex);
                    snapshot_halftone_source(source, region, static_cast<int>(settings.pixel_size) + 1,
                                             bounds, pixels);
                }
                const auto fetch = [&pixels, &bounds](int x, int y) -> Pixel {
                    if (x < bounds.x || y < bounds.y || x >= bounds.x + bounds.w || y >= bounds.y + bounds.h)
                        throw std::logic_error("Retro snapshot halo insufficient");
                    return pixels[static_cast<std::size_t>(y - bounds.y) *
                                  static_cast<std::size_t>(bounds.w) + static_cast<std::size_t>(x - bounds.x)];
                };
                output->fill(0);
                auto store = [&output](int x, int y, Pixel value) {
                    (*output)[static_cast<std::size_t>(y) * tile_side + static_cast<std::size_t>(x)] = value;
                };
                render_retro_region(fetch, store, entire, region, settings, palette, stop, {});
                if (stop.stop_requested()) break;
                if (std::any_of(output->begin(), output->end(), [](Pixel value) { return value != 0U; })) {
                    std::lock_guard guard(write_mutex);
                    result.write_tile(location.x, location.y, *output);
                }
                const std::size_t done = completed.fetch_add(1U, std::memory_order_relaxed) + 1U;
                if (progress) {
                    const unsigned percentage = static_cast<unsigned>(
                        static_cast<std::uint64_t>(done) * 100U / tiles.size());
                    std::lock_guard guard(progress_mutex);
                    if (percentage > reported) {
                        reported = percentage;
                        progress(percentage);
                    }
                }
            }
        } catch (...) {
            std::lock_guard guard(error_mutex);
            if (!first_error) first_error = std::current_exception();
            failed.store(true, std::memory_order_relaxed);
        }
    };
    std::vector<std::thread> threads;
    threads.reserve(workers);
    try {
        for (unsigned i = 1U; i < workers; ++i) threads.emplace_back(process);
    } catch (...) {
        for (auto& thread : threads) thread.join();
        throw;
    }
    process();
    for (auto& thread : threads) thread.join();
    if (first_error) std::rethrow_exception(first_error);
    if (stop.stop_requested()) throw std::runtime_error("Retro conversion cancelled");
    return result;
}

void retro_computer_preview(TiledImage& source, Rect region, std::span<Pixel> output,
                            const RetroComputerSettings& settings) {
    validate_retro_computer(settings);
    if (region.w <= 0 || region.h <= 0 || region.x < 0 || region.y < 0 ||
        static_cast<std::int64_t>(region.x) + region.w > source.width() ||
        static_cast<std::int64_t>(region.y) + region.h > source.height() ||
        static_cast<std::uint64_t>(region.w) * static_cast<std::uint64_t>(region.h) > output.size()) {
        throw std::invalid_argument("Invalid retro preview region or output size");
    }
    std::fill(output.begin(), output.end(), Pixel{0});
    const Rect entire{0, 0, source.width(), source.height()};
    const auto palette = make_retro_palette(source, entire, settings, {});
    auto fetch = [&source](int x, int y) { return source.pixel(x, y); };
    auto store = [&output, &region](int x, int y, Pixel value) {
        output[static_cast<std::size_t>(y) * static_cast<std::size_t>(region.w) + static_cast<std::size_t>(x)] = value;
    };
    if (settings.dither == RetroDitherMode::FloydSteinberg && settings.dither_strength != 0U)
        render_retro_diffusion(fetch, store, source, region, settings, palette, {}, {});
    else
        render_retro_region(fetch, store, entire, region, settings, palette, {}, {});
}

// Build a palette from the visible preview crop, avoiding full-image scans on UI input.
[[nodiscard]] static std::vector<Rgb8> local_retro_palette(
    TiledImage& source, Rect region, const RetroComputerSettings& settings,std::stop_token stop) {
    const RetroProfileSpec spec = retro_profile_spec(settings.profile);
    if (spec.fixed_palette) return {c64_palette.begin(), c64_palette.end()};
    const unsigned bits = spec.master_bits;
    std::vector<std::uint32_t> bins(static_cast<std::size_t>(1U) << (bits * 3U), 0U);
    const int side = static_cast<int>(settings.pixel_size);
    const int first_x = region.x / side, first_y = region.y / side;
    const int last_x = (region.x + region.w - 1) / side;
    const int last_y = (region.y + region.h - 1) / side;
    const Rect entire{0, 0, source.width(), source.height()};
    auto fetch = [&source](int x, int y) { return source.pixel(x, y); };
    for (int by = first_y; by <= last_y; ++by) {
        if (stop.stop_requested()) throw std::runtime_error("Retro preview cancelled");
        for (int bx = first_x; bx <= last_x; ++bx) {
            const BlockAverage sample = sample_block(fetch, entire, bx * side, by * side, settings.pixel_size);
            if (sample.empty) continue;
            ++bins[retro_histogram_bin(sample, bits)];
        }
    }
    return adaptive_palette(retro_weighted_colors(bins, bits),
                            std::min(settings.color_count, spec.max_colors), bits);
}

// Preview only the requested square using a local palette; full rendering uses a global palette.
void retro_computer_preview_fast(TiledImage& source, Rect region, std::span<Pixel> output,
                                 const RetroComputerSettings& settings,std::stop_token stop) {
    validate_retro_computer(settings);
    if (region.w <= 0 || region.h <= 0 || region.x < 0 || region.y < 0 ||
        static_cast<std::int64_t>(region.x) + region.w > source.width() ||
        static_cast<std::int64_t>(region.y) + region.h > source.height() ||
        static_cast<std::uint64_t>(region.w) * static_cast<std::uint64_t>(region.h) > output.size())
        throw std::invalid_argument("Invalid fast retro preview region");
    std::fill(output.begin(), output.end(), Pixel{0});
    if (stop.stop_requested()) throw std::runtime_error("Retro preview cancelled");
    const auto palette = local_retro_palette(source, region, settings,stop);
    const Rect entire{0, 0, source.width(), source.height()};
    auto fetch = [&source](int x, int y) { return source.pixel(x, y); };
    auto store = [&output, &region](int x, int y, Pixel value) {
        output[static_cast<std::size_t>(y) * static_cast<std::size_t>(region.w) +
               static_cast<std::size_t>(x)] = value;
    };
    render_retro_region(fetch, store, entire, region, settings, palette, stop, {});
}

// Calculate RGB effects with fixed coefficients, leaving straight alpha untouched.
Pixel apply_effect(Pixel pixel, Effect effect) noexcept {
    const unsigned alpha = (pixel >> 24U) & 255U;
    if (alpha == 0) return pixel;
    const int r = static_cast<int>((pixel >> 16U) & 255U);
    const int g = static_cast<int>((pixel >> 8U) & 255U);
    const int b = static_cast<int>(pixel & 255U);
    const int gray = (77 * r + 150 * g + 29 * b + 128) >> 8;
    switch (effect) {
        case Effect::Grayscale: return rgba(clamped(gray), clamped(gray), clamped(gray), alpha);
        case Effect::Invert: return rgba(clamped(255 - r), clamped(255 - g), clamped(255 - b), alpha);
        case Effect::Brighten: return rgba(clamped(r + 24), clamped(g + 24), clamped(b + 24), alpha);
        case Effect::Darken: return rgba(clamped(r - 24), clamped(g - 24), clamped(b - 24), alpha);
        case Effect::Contrast:
            return rgba(clamped((r - 128) * 11 / 10 + 128), clamped((g - 128) * 11 / 10 + 128),
                        clamped((b - 128) * 11 / 10 + 128), alpha);
        case Effect::Desaturate:
            return rgba(clamped((3 * r + gray) / 4), clamped((3 * g + gray) / 4),
                        clamped((3 * b + gray) / 4), alpha);
        case Effect::Saturate:
            return rgba(clamped((5 * r - gray + 2) / 4), clamped((5 * g - gray + 2) / 4),
                        clamped((5 * b - gray + 2) / 4), alpha);
        case Effect::Sepia:
            return rgba(clamped((393 * r + 769 * g + 189 * b + 500) / 1000),
                        clamped((349 * r + 686 * g + 168 * b + 500) / 1000),
                        clamped((272 * r + 534 * g + 131 * b + 500) / 1000), alpha);
    }
    return pixel;
}

// Scale the legacy RGB delta before clipping, with explicit signed nearest rounding.
Pixel apply_effect_amount(Pixel pixel, Effect effect, int tenths) noexcept {
    if ((pixel>>24U)==0U || tenths<=0) return pixel;
    tenths=std::min(tenths,point_effect_limit(effect));
    if (tenths==10) return apply_effect(pixel,effect);
    const Pixel target=apply_effect(pixel,effect);
    const int gray=(77*static_cast<int>((pixel>>16U)&255U)+150*static_cast<int>((pixel>>8U)&255U)+29*static_cast<int>(pixel&255U)+128)/256;
    // Scale directional effects before clipping, retaining the exact legacy anchor.
    const auto channel=[&](unsigned shift) noexcept {
        const int from=static_cast<int>((pixel>>shift)&255U);
        int delta=static_cast<int>((target>>shift)&255U)-from,denom=10;
        switch (effect) {
            case Effect::Brighten:delta=24;break;
            case Effect::Darken:delta=-24;break;
            case Effect::Contrast:delta=from-128;denom=100;break;
            case Effect::Saturate:delta=from-gray;denom=40;break;
            case Effect::Desaturate:delta=gray-from;denom=40;break;
            default:break;
        }
        const int scaled=delta*tenths;
        return clamped(from+(scaled>=0?(scaled+denom/2)/denom:(scaled-denom/2)/denom));
    };
    return rgba(channel(16),channel(8),channel(0),pixel>>24U);
}

// Parallelize independent pixel transforms while serializing only tile-cache access.
TiledImage point_effect_image(TiledImage& source, Effect effect, std::stop_token stop,
                              const std::function<void(unsigned)>& progress, unsigned worker_limit,int tenths) {
    if (tenths<0 || tenths>point_effect_limit(effect)) throw std::invalid_argument("Point effect amount outside range");
    if (stop.stop_requested()) throw std::runtime_error("Pixel effect cancelled");
    TiledImage result = empty_raster_like(source);
    const std::vector<Point> tiles = source.written_tiles();
    if (tiles.empty()) {
        if (progress) progress(100U);
        return result;
    }
    const unsigned concurrency = worker_limit == 0U ?
        std::max(1U, std::thread::hardware_concurrency()) : worker_limit;
    // A few tiles are faster without starting additional operating-system threads.
    const unsigned workers = static_cast<unsigned>(std::min<std::size_t>(
        std::min(concurrency, 8U), (tiles.size() + 3U) / 4U));
    std::atomic<std::size_t> next{0U};
    std::atomic<std::size_t> finished{0U};
    std::atomic<bool> failed{false};
    std::mutex read_mutex, write_mutex, error_mutex, progress_mutex;
    std::exception_ptr first_error;
    unsigned last_progress = 0U;
    const auto run = [&]() {
        try {
            auto input = std::make_unique<Tile>();
            auto output = std::make_unique<Tile>();
            while (!stop.stop_requested() && !failed.load(std::memory_order_relaxed)) {
                const std::size_t i = next.fetch_add(1U, std::memory_order_relaxed);
                if (i >= tiles.size()) break;
                const Point point = tiles[i];
                {
                    std::lock_guard guard(read_mutex);
                    *input = source.tile(point.x, point.y);
                }
                bool occupied = false;
                for (std::size_t k = 0; k < tile_pixels; ++k) {
                    const Pixel value = apply_effect_amount((*input)[k], effect,tenths);
                    (*output)[k] = value;
                    occupied |= value != 0U;
                }
                if (occupied) {
                    std::lock_guard guard(write_mutex);
                    result.write_tile(point.x, point.y, *output);
                }
                const std::size_t count = finished.fetch_add(1U, std::memory_order_relaxed) + 1U;
                if (progress) {
                    const unsigned percentage = static_cast<unsigned>(
                        static_cast<std::uint64_t>(count) * 100U / tiles.size());
                    std::lock_guard guard(progress_mutex);
                    if (percentage > last_progress) {
                        last_progress = percentage;
                        progress(percentage);
                    }
                }
            }
        } catch (...) {
            std::lock_guard guard(error_mutex);
            if (!first_error) first_error = std::current_exception();
            failed.store(true, std::memory_order_relaxed);
        }
    };
    std::vector<std::thread> threads;
    threads.reserve(workers);
    try {
        for (unsigned i = 1U; i < workers; ++i) threads.emplace_back(run);
    } catch (...) {
        for (auto& thread : threads) thread.join();
        throw;
    }
    run();
    for (auto& thread : threads) thread.join();
    if (first_error) std::rethrow_exception(first_error);
    if (stop.stop_requested()) throw std::runtime_error("Pixel effect cancelled");
    return result;
}

// Update only materialized image tiles and preserve erase/undo semantics.
bool filter_image(TiledImage& image, EditHistory& history, Effect effect) {
    const auto tiles = image.written_tiles();
    if (tiles.empty()) return false;
    history.begin();
    try {
        // Reuse one heap tile across the batch to avoid large stack frames.
        auto changed = std::make_unique<Tile>();
        for (const auto point : tiles) {
            *changed = image.tile(point.x, point.y);
            bool dirty = false;
            for (Pixel& color : *changed) {
                const Pixel next = apply_effect(color, effect);
                dirty |= next != color;
                color = next;
            }
            if (dirty) {
                history.touch(image, point.x * tile_side, point.y * tile_side);
                image.write_tile(point.x, point.y, *changed);
            }
        }
        return history.commit(image);
    } catch (...) {
        history.abandon();
        throw;
    }
}

// Carry an isolated candidate and the distinct tiles altered by its connected fill.
struct PreparedFill {
    TiledImage raster;
    std::vector<Point> changed_tiles;
};

// Copy only written tiles, then visit connected scanline spans in the private candidate.
// The changed color doubles as the visited marker; no per-pixel queue or hash set is needed.
[[nodiscard]] static PreparedFill prepare_bucket_fill(TiledImage& source, Point seed, Pixel fill,
    std::uint64_t maximum_pixels, std::stop_token stop,
    const std::function<void(unsigned)>& progress,const PixelSelection* mask=nullptr) {
    if (mask) validate_selection_image(source,*mask);
    if (!source.contains(seed.x, seed.y))
        throw std::invalid_argument("Fill seed lies outside raster");
    if (maximum_pixels == 0U) throw std::invalid_argument("Fill pixel limit must be positive");
    if (stop.stop_requested()) throw std::runtime_error("Bucket fill cancelled");
    const Pixel original_color = source.pixel(seed.x, seed.y);
    PreparedFill prepared{empty_raster_like(source), {}};
    // A bounded scratch tile remains on the stack-free heap even for large documents.
    auto scratch = std::make_unique<Tile>();
    const auto written = source.written_tiles();
    unsigned reported = 0U;
    for (std::size_t i = 0; i < written.size(); ++i) {
        if (stop.stop_requested()) throw std::runtime_error("Bucket fill cancelled");
        const Point point = written[i];
        *scratch = source.tile(point.x, point.y);
        if (std::any_of(scratch->begin(), scratch->end(), [](Pixel p) { return p != 0U; }))
            prepared.raster.write_tile(point.x, point.y, *scratch);
        if (progress) {
            const unsigned next = static_cast<unsigned>((i + 1U) * 25U / written.size());
            if (next > reported) { reported = next; progress(reported); }
        }
    }
    if (original_color != fill && (!mask || mask->at(seed.x,seed.y)!=0)) {
        const auto tile_count = static_cast<std::size_t>(source.tile_columns()) *
                                static_cast<std::size_t>(source.tile_rows());
        std::vector<std::uint8_t> touched(tile_count, 0U);
        // A run contributes at most one seed to each unvisited adjacent row segment.
        std::vector<Point> frontier;
        frontier.push_back(seed);
        const std::uint64_t area = static_cast<std::uint64_t>(source.width()) *
                                   static_cast<std::uint64_t>(source.height());
        std::uint64_t changed = 0;
        const auto matches = [&](int x, int y) {
            return (!mask || mask->at(x,y)!=0) && prepared.raster.pixel(x, y) == original_color;
        };
        while (!frontier.empty()) {
            if (stop.stop_requested()) throw std::runtime_error("Bucket fill cancelled");
            const Point point = frontier.back();
            frontier.pop_back();
            if (!matches(point.x, point.y)) continue;
            int left = point.x;
            while (left > 0 && matches(left - 1, point.y)) --left;
            int right = point.x;
            while (right < source.width() - 1 && matches(right + 1, point.y)) ++right;
            const auto span = static_cast<std::uint64_t>(right - left + 1);
            if (changed + span > maximum_pixels)
                throw std::length_error("Fill exceeds requested pixel limit");
            changed += span;
            // Record each touched tile once, independently of the number of filled pixels.
            for (int tx = left / tile_side; tx <= right / tile_side; ++tx) {
                const auto tile_id = static_cast<std::size_t>(point.y / tile_side) *
                                     static_cast<std::size_t>(source.tile_columns()) +
                                     static_cast<std::size_t>(tx);
                if (touched[tile_id] == 0U) {
                    touched[tile_id] = 1U;
                    prepared.changed_tiles.push_back({tx, point.y / tile_side});
                }
            }
            prepared.raster.fill_row(point.y, left, right + 1, fill);
            // Scan neighbor rows only over the newly covered span; do not bridge diagonals.
            for (const int dy : {-1, 1}) {
                const int y = point.y + dy;
                if (y < 0 || y >= source.height()) continue;
                for (int x = left; x <= right;) {
                    if (!matches(x, y)) { ++x; continue; }
                    frontier.push_back({x, y});
                    do { ++x; } while (x <= right && matches(x, y));
                }
            }
            if (progress) {
                const unsigned next = 25U + static_cast<unsigned>(changed * 74U / area);
                if (next > reported) { reported = next; progress(reported); }
            }
        }
    }
    if (fill == 0U) {
        // Drop fully erased tiles so later rendering and saves remain sparse.
        for (const Point tile : prepared.changed_tiles) {
            if (stop.stop_requested()) throw std::runtime_error("Bucket fill cancelled");
            const Tile& pixels = prepared.raster.tile(tile.x, tile.y);
            if (std::all_of(pixels.begin(), pixels.end(), [](Pixel pixel) { return pixel == 0U; }))
                prepared.raster.discard_tile(tile.x, tile.y);
        }
    }
    if (stop.stop_requested()) throw std::runtime_error("Bucket fill cancelled");
    if (progress) progress(100U);
    return prepared;
}

// Return the independently computed raster for GUI-level atomic document replacement.
TiledImage bucket_fill_image(TiledImage& source, Point seed, Pixel fill,
    std::stop_token stop, const std::function<void(unsigned)>& progress,const PixelSelection* mask) {
    auto prepared=prepare_bucket_fill(source, seed, fill,
        std::numeric_limits<std::uint64_t>::max(), stop, progress,mask);
    // Hard masks already constrain every span; blend soft coverage only once after traversal.
    if (mask && !mask->rectangular() && !prepared.changed_tiles.empty())
        return merge_selected_pixels(source,prepared.raster,*mask,stop);
    return std::move(prepared.raster);
}

// Commit a prepared fill to local raster history before moving its pixels into place.
// An explicit pixel cap is enforced during preparation, before any source mutation.
bool bucket_fill(TiledImage& image, EditHistory& history, Point seed, Pixel fill,
                 std::size_t maximum_pixels) {
    if (!image.contains(seed.x, seed.y)) return false;
    if (maximum_pixels == 0U) throw std::invalid_argument("Fill pixel limit must be positive");
    if (image.pixel(seed.x, seed.y) == fill) return false;
    auto prepared = prepare_bucket_fill(image, seed, fill, maximum_pixels, {}, {});
    history.begin();
    try {
        for (const Point coord : prepared.changed_tiles)
            history.touch(image, coord.x * tile_side, coord.y * tile_side);
        const bool undoable = history.commit(prepared.raster);
        image = std::move(prepared.raster);
        return undoable;
    } catch (...) {
        history.cancel_unapplied();
        throw;
    }
}

// Reject invalid values rather than silently clipping a requested artistic effect.
void validate_color_halftone(const ColorHalftoneSettings& settings) {
    if (!valid_decimal_tenth(settings.radius,4.0,127.0) || !valid_decimal_tenth(settings.strength,0.0,100.0) || settings.softness < 0 || settings.softness > 40 ||
        !std::all_of(settings.angles.begin(), settings.angles.end(),
                     [](double degrees) { return valid_decimal_tenth(degrees,-360.0,360.0); })) {
        throw std::invalid_argument("Invalid color-halftone radius, angle, strength or softness");
    }
}

// Parallelize self-contained screen tiles after snapshotting the necessary source halo.
TiledImage color_halftone_image(TiledImage& source, const ColorHalftoneSettings& settings,
                                std::stop_token stop, const std::function<void(unsigned)>& progress,
                                unsigned worker_limit) {
    validate_color_halftone(settings);
    if (stop.stop_requested()) throw std::runtime_error("Color halftone cancelled");
    const HalftoneKernel kernel(settings);
    TiledImage result = empty_raster_like(source);
    const auto tiles = source.written_tiles();
    if (tiles.empty()) {
        if (progress) progress(100U);
        return result;
    }
    const unsigned concurrency = worker_limit == 0U ?
        std::max(1U, std::thread::hardware_concurrency()) : worker_limit;
    const unsigned workers = static_cast<unsigned>(std::min<std::size_t>(
        std::min(concurrency, 8U), (tiles.size() + 1U) / 2U));
    // 2 * radius + 2 is a strict superset of every sample-center and antialias offset.
    const int halo = static_cast<int>(std::ceil(2.0 * settings.radius)) + 2;
    std::atomic<std::size_t> next{0U}, completed{0U};
    std::atomic<bool> failed{false};
    std::mutex read_mutex, write_mutex, error_mutex, progress_mutex;
    std::exception_ptr first_error;
    unsigned reported = 0U;
    const auto process = [&]() {
        try {
            std::vector<Pixel> pixels;
            Rect bounds{};
            auto output = std::make_unique<Tile>();
            while (!stop.stop_requested() && !failed.load(std::memory_order_relaxed)) {
                const std::size_t i = next.fetch_add(1U, std::memory_order_relaxed);
                if (i >= tiles.size()) break;
                const Point location = tiles[i];
                const Rect region{location.x * tile_side, location.y * tile_side,
                    std::min(tile_side, source.width() - location.x * tile_side),
                    std::min(tile_side, source.height() - location.y * tile_side)};
                {
                    std::lock_guard guard(read_mutex);
                    snapshot_halftone_source(source, region, halo, bounds, pixels);
                }
                output->fill(0);
                const auto fetch = [&pixels, &bounds](int x, int y) -> Pixel {
                    if (x < bounds.x || y < bounds.y || x >= bounds.x + bounds.w || y >= bounds.y + bounds.h)
                        throw std::logic_error("Color Halftone snapshot halo insufficient");
                    return pixels[static_cast<std::size_t>(y - bounds.y) *
                                  static_cast<std::size_t>(bounds.w) + static_cast<std::size_t>(x - bounds.x)];
                };
                render_halftone_region(fetch, source.width(), source.height(), region, kernel,
                                       nullptr, 0U, output->data(), tile_side,stop);
                if (stop.stop_requested()) break;
                if (std::any_of(output->begin(), output->end(), [](Pixel value) { return value != 0U; })) {
                    std::lock_guard guard(write_mutex);
                    result.write_tile(location.x, location.y, *output);
                }
                const std::size_t done = completed.fetch_add(1U, std::memory_order_relaxed) + 1U;
                if (progress) {
                    const unsigned percentage = static_cast<unsigned>(
                        static_cast<std::uint64_t>(done) * 100U / tiles.size());
                    std::lock_guard guard(progress_mutex);
                    if (percentage > reported) {
                        reported = percentage;
                        progress(percentage);
                    }
                }
            }
        } catch (...) {
            std::lock_guard guard(error_mutex);
            if (!first_error) first_error = std::current_exception();
            failed.store(true, std::memory_order_relaxed);
        }
    };
    std::vector<std::thread> threads;
    threads.reserve(workers);
    try {
        for (unsigned i = 1U; i < workers; ++i) threads.emplace_back(process);
    } catch (...) {
        for (auto& thread : threads) thread.join();
        throw;
    }
    process();
    for (auto& thread : threads) thread.join();
    if (first_error) std::rethrow_exception(first_error);
    if (stop.stop_requested()) throw std::runtime_error("Color halftone cancelled");
    return result;
}

// Generate a 1:1 crop with coordinates identical to the final image shader.
void color_halftone_preview(TiledImage& source, Rect region, std::span<Pixel> output,
                            const ColorHalftoneSettings& settings,std::stop_token stop) {
    validate_color_halftone(settings);
    if (region.w <= 0 || region.h <= 0 || region.x < 0 || region.y < 0 ||
        static_cast<std::int64_t>(region.x) + region.w > source.width() ||
        static_cast<std::int64_t>(region.y) + region.h > source.height() ||
        static_cast<std::uint64_t>(region.w) * static_cast<std::uint64_t>(region.h) > output.size()) {
        throw std::invalid_argument("Invalid color-halftone preview region or output size");
    }
    const HalftoneKernel kernel(settings);
    auto fetch = [&source](int x, int y) { return source.pixel(x, y); };
    render_halftone_region(fetch, source.width(), source.height(), region, kernel,
                           nullptr, 0U, output.data(), static_cast<std::size_t>(region.w),stop);
}

} // namespace cs
