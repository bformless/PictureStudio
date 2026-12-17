#include "blur.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <stdexcept>
#include <thread>
#include <vector>

namespace cs {
namespace {

// Describe a premultiplied pixel for spatial convolution without alpha halos.
struct LinearPixel { double r{}, g{}, b{}, a{}; };

// Convert straight ARGB channels into premultiplied, normalized components.
[[nodiscard]] LinearPixel premultiply(Pixel p) noexcept {
    const double alpha = static_cast<double>((p >> 24U) & 255U) / 255.0;
    return {static_cast<double>((p >> 16U) & 255U) * alpha,
            static_cast<double>((p >> 8U) & 255U) * alpha,
            static_cast<double>(p & 255U) * alpha, alpha};
}

// Quantize convolution results to straight alpha with an explicit rounding policy.
[[nodiscard]] Pixel unpremultiply(const LinearPixel& p) noexcept {
    if (!(p.a > 0.0)) return 0;
    const auto byte = [](double value) -> unsigned {
        return static_cast<unsigned>(std::clamp(std::lround(value), 0L, 255L));
    };
    return rgba(byte(p.r / p.a), byte(p.g / p.a), byte(p.b / p.a), byte(255.0 * p.a));
}

// Create a normalized odd-length box or Gaussian convolution kernel.
[[nodiscard]] std::vector<double> make_kernel(BlurMode mode, double amount) {
    if (!std::isfinite(amount) || amount <= 0.0 || amount > 16.0)
        throw std::invalid_argument("Blur amount must be finite and in (0,16]");
    const int radius = mode == BlurMode::Gaussian ?
        static_cast<int>(std::ceil(3.0 * amount)) : static_cast<int>(std::ceil(amount));
    std::vector<double> weights(static_cast<std::size_t>(2 * radius + 1));
    for (int x = -radius; x <= radius; ++x) {
        const double distance = static_cast<double>(x);
        weights[static_cast<std::size_t>(x + radius)] = mode == BlurMode::Box ? 1.0 :
            mode == BlurMode::FractionalBox ? std::clamp(amount + 1.0 - std::abs(distance), 0.0, 1.0) :
            std::exp(-0.5 * (distance / amount) * (distance / amount));
    }
    const double sum = std::accumulate(weights.begin(), weights.end(), 0.0);
    for (double& weight : weights) weight /= sum;
    return weights;
}

// Fill a reusable edge-clamped tile-and-halo buffer under the caller's source lock.
void snapshot(TiledImage& source, int tile_x, int tile_y,
              int columns, int rows, int radius, std::vector<Pixel>& result) {
    const int width = columns + 2 * radius, height = rows + 2 * radius;
    result.resize(static_cast<std::size_t>(width) * static_cast<std::size_t>(height));
    for (int y = 0; y < height; ++y) {
        const int sy = std::clamp(tile_y * tile_side + y - radius, 0, source.height() - 1);
        Pixel* destination = result.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(width);
        int x = 0;
        while (x < width) {
            const int sx = tile_x * tile_side + x - radius;
            if (sx < 0 || sx >= source.width()) {
                const int count = sx < 0 ? std::min(width - x, -sx) : width - x;
                const int bx = sx < 0 ? 0 : source.width() - 1;
                const Tile& tile = source.tile(bx / tile_side, sy / tile_side);
                const Pixel border = tile[static_cast<std::size_t>(sy % tile_side) * tile_side +
                                          static_cast<std::size_t>(bx % tile_side)];
                std::fill_n(destination + x, static_cast<std::size_t>(count), border);
                x += count;
            } else {
                const int count = std::min({width - x, source.width() - sx, tile_side - sx % tile_side});
                const Tile& tile = source.tile(sx / tile_side, sy / tile_side);
                const Pixel* begin = tile.data() + static_cast<std::size_t>(sy % tile_side) * tile_side +
                                     static_cast<std::size_t>(sx % tile_side);
                std::copy_n(begin, static_cast<std::size_t>(count), destination + x);
                x += count;
            }
        }
    }
}

// Reuse the horizontal convolution buffer across tiles owned by one worker.
void convolve(const std::vector<Pixel>& source, int columns, int rows,
              const std::vector<double>& weights, Tile& destination,
              std::vector<LinearPixel>& horizontal) {
    const int radius = static_cast<int>(weights.size() / 2U);
    const int source_width = columns + 2 * radius;
    const int source_height = rows + 2 * radius;
    horizontal.resize(static_cast<std::size_t>(source_height) * static_cast<std::size_t>(columns));
    for (int y = 0; y < source_height; ++y) {
        for (int x = 0; x < columns; ++x) {
            LinearPixel total{};
            const Pixel* begin = source.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(source_width) +
                                 static_cast<std::size_t>(x);
            for (std::size_t k = 0; k < weights.size(); ++k) {
                const LinearPixel p = premultiply(begin[k]);
                const double weight = weights[k];
                total.r += p.r * weight;
                total.g += p.g * weight;
                total.b += p.b * weight;
                total.a += p.a * weight;
            }
            horizontal[static_cast<std::size_t>(y) * static_cast<std::size_t>(columns) +
                       static_cast<std::size_t>(x)] = total;
        }
    }
    destination.fill(0);
    for (int y = 0; y < rows; ++y) {
        for (int x = 0; x < columns; ++x) {
            LinearPixel total{};
            for (std::size_t k = 0; k < weights.size(); ++k) {
                const LinearPixel& p = horizontal[(static_cast<std::size_t>(y) + k) * static_cast<std::size_t>(columns) +
                                                   static_cast<std::size_t>(x)];
                const double weight = weights[k];
                total.r += p.r * weight;
                total.g += p.g * weight;
                total.b += p.b * weight;
                total.a += p.a * weight;
            }
            destination[static_cast<std::size_t>(y) * static_cast<std::size_t>(tile_side) +
                        static_cast<std::size_t>(x)] = unpremultiply(total);
        }
    }
}

} // namespace

// Bound scratch residency per worker and serialize access only to mutable tile caches.
TiledImage blur_image(TiledImage& source, BlurMode mode, double amount, unsigned worker_limit,
                      std::stop_token stop, const std::function<void(unsigned)>& progress) {
    const std::vector<double> kernel = make_kernel(mode, amount);
    const int radius = static_cast<int>(kernel.size() / 2U);
    const int columns = source.tile_columns(), rows = source.tile_rows();
    TiledImage destination = empty_raster_like(source);
    // The blur kernel cannot affect tiles farther than one neighbor from written input.
    std::vector<std::size_t> ids;
    const auto written = source.written_tiles();
    ids.reserve(written.size() * 9U);
    for (const Point p : written) {
        for (int dy = -1; dy <= 1; ++dy) {
            const int ty = p.y + dy;
            if (ty < 0 || ty >= rows) continue;
            for (int dx = -1; dx <= 1; ++dx) {
                const int tx = p.x + dx;
                if (tx >= 0 && tx < columns)
                    ids.push_back(static_cast<std::size_t>(ty) * static_cast<std::size_t>(columns) +
                                  static_cast<std::size_t>(tx));
            }
        }
    }
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    const std::size_t count = ids.size();
    if (stop.stop_requested()) throw std::runtime_error("Blur cancelled");
    if (count == 0U) {
        if (progress) progress(100U);
        return destination;
    }
    const unsigned hardware = std::max(1U, std::thread::hardware_concurrency());
    const unsigned requested = worker_limit == 0 ? hardware : worker_limit;
    const unsigned workers = static_cast<unsigned>(std::min<std::size_t>(std::min(requested, 16U), count));
    std::atomic<std::size_t> next{0};
    std::atomic<std::size_t> done{0};
    unsigned reported = 0U;
    std::mutex source_mutex, destination_mutex, failure_mutex, progress_mutex;
    std::exception_ptr error;
    std::atomic<bool> failed{false};
    // Each worker owns reusable heap scratch; mutable source and output caches are separately locked.
    const auto process = [&]() {
        try {
            auto output = std::make_unique<Tile>();
            std::vector<Pixel> input;
            std::vector<LinearPixel> horizontal;
            while (!failed.load(std::memory_order_relaxed) && !stop.stop_requested()) {
                const std::size_t id = next.fetch_add(1, std::memory_order_relaxed);
                if (id >= count) break;
                const std::size_t tile_id = ids[id];
                const int tx = static_cast<int>(tile_id % static_cast<std::size_t>(columns));
                const int ty = static_cast<int>(tile_id / static_cast<std::size_t>(columns));
                const int w = std::min(tile_side, source.width() - tx * tile_side);
                const int h = std::min(tile_side, source.height() - ty * tile_side);
                {
                    std::lock_guard lock(source_mutex);
                    snapshot(source, tx, ty, w, h, radius, input);
                }
                convolve(input, w, h, kernel, *output, horizontal);
                if (stop.stop_requested()) break;
                if (std::any_of(output->begin(), output->end(), [](Pixel p) { return p != 0; })) {
                    std::lock_guard lock(destination_mutex);
                    destination.write_tile(tx, ty, *output);
                }
                const std::size_t processed = done.fetch_add(1, std::memory_order_relaxed) + 1U;
                const unsigned percent = static_cast<unsigned>(
                    static_cast<std::uint64_t>(processed) * 100ULL / static_cast<std::uint64_t>(count));
                if (progress) {
                    std::lock_guard lock(progress_mutex);
                    if (percent > reported) {
                        reported = percent;
                        progress(percent);
                    }
                }
            }
        } catch (...) {
            { std::lock_guard lock(failure_mutex); if (!error) error = std::current_exception(); }
            failed.store(true, std::memory_order_relaxed);
        }
    };
    std::vector<std::thread> threads;
    const std::size_t background_workers = workers > 1U ?
        static_cast<std::size_t>(workers) - std::size_t{1} : std::size_t{0};
    threads.reserve(background_workers);
    try {
        for (unsigned i = 1; i < workers; ++i) threads.emplace_back(process);
    } catch (...) {
        for (auto& worker : threads) worker.join();
        throw;
    }
    process();
    for (auto& worker : threads) worker.join();
    if (error) std::rethrow_exception(error);
    if (stop.stop_requested()) throw std::runtime_error("Blur cancelled");
    return destination;
}

} // namespace cs
