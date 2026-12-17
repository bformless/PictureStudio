#include "sharpen.hpp"

#include "blur.hpp"

#include <algorithm>
#include <atomic>
#include <exception>
#include <mutex>
#include <thread>
#include <vector>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>

namespace cs {
namespace {

// Apply a bounded unsharp mask in premultiplied 8-bit RGB coordinates.
[[nodiscard]] Pixel sharpen_pixel(Pixel input, Pixel blurred, double strength) noexcept {
    const unsigned a = (input >> 24U) & 255U;
    if (a == 0U) return input;
    const double alpha = static_cast<double>(a) / 255.0;
    const double blur_alpha = static_cast<double>((blurred >> 24U) & 255U) / 255.0;
    const auto channel = [&](unsigned shift) -> unsigned {
        const double direct = alpha * static_cast<double>((input >> shift) & 255U);
        const double low_pass = blur_alpha * static_cast<double>((blurred >> shift) & 255U);
        const double next = std::clamp(direct + strength * (direct - low_pass), 0.0, alpha * 255.0);
        return static_cast<unsigned>(std::clamp(std::lround(next / alpha), 0L, 255L));
    };
    return rgba(channel(16U), channel(8U), channel(0U), a);
}

} // namespace

// Keep the premultiplied low-pass step and parallelize only independent written tiles.
TiledImage sharpen_image(TiledImage& source, double sigma, double strength,
                         std::stop_token stop, const std::function<void(unsigned)>& progress,
                         unsigned worker_limit) {
    if (!std::isfinite(sigma) || !std::isfinite(strength) ||
        sigma <= 0.0 || sigma > 16.0 || strength <= 0.0 || strength > 3.0)
        throw std::invalid_argument("Invalid unsharp-mask parameters");
    const unsigned concurrency = worker_limit == 0U ?
        std::max(1U, std::thread::hardware_concurrency()) : worker_limit;
    TiledImage low_pass = blur_image(source, BlurMode::Gaussian, sigma, concurrency, stop,
        [&](unsigned percent) { if (progress) progress(percent / 2U); });
    TiledImage result = empty_raster_like(source);
    const auto tiles = source.written_tiles();
    if (tiles.empty()) {
        if (progress) progress(100U);
        return result;
    }
    // Nonempty tiles guarantee at least one worker; avoid the ceiling-division overflow.
    const std::size_t workers = std::min<std::size_t>(
        std::min(concurrency, 8U), 1U + (tiles.size() - 1U) / 4U);
    std::atomic<std::size_t> next{0U}, completed{0U};
    std::atomic<bool> failed{false};
    std::mutex source_mutex, blurred_mutex, result_mutex, error_mutex, progress_mutex;
    unsigned reported = 50U;
    std::exception_ptr first_error;
    const auto process = [&]() {
        try {
            auto original = std::make_unique<Tile>();
            auto blurred = std::make_unique<Tile>();
            auto output = std::make_unique<Tile>();
            while (!stop.stop_requested() && !failed.load(std::memory_order_relaxed)) {
                const std::size_t i = next.fetch_add(1U, std::memory_order_relaxed);
                if (i >= tiles.size()) break;
                const Point tile = tiles[i];
                {
                    std::lock_guard guard(source_mutex);
                    *original = source.tile(tile.x, tile.y);
                }
                {
                    std::lock_guard guard(blurred_mutex);
                    *blurred = low_pass.tile(tile.x, tile.y);
                }
                bool occupied = false;
                for (std::size_t k = 0; k < tile_pixels; ++k) {
                    const Pixel value = sharpen_pixel((*original)[k], (*blurred)[k], strength);
                    (*output)[k] = value;
                    occupied |= value != 0U;
                }
                if (occupied) {
                    std::lock_guard guard(result_mutex);
                    result.write_tile(tile.x, tile.y, *output);
                }
                const std::size_t done = completed.fetch_add(1U, std::memory_order_relaxed) + 1U;
                if (progress) {
                    const unsigned percent = 50U + static_cast<unsigned>(
                        static_cast<std::uint64_t>(done) * 50U / tiles.size());
                    std::lock_guard guard(progress_mutex);
                    if (percent > reported) {
                        reported = percent;
                        progress(percent);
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
    threads.reserve(workers - 1U);
    try {
        for (std::size_t i = 1U; i < workers; ++i) threads.emplace_back(process);
    } catch (...) {
        for (auto& thread : threads) thread.join();
        throw;
    }
    process();
    for (auto& thread : threads) thread.join();
    if (first_error) std::rethrow_exception(first_error);
    if (stop.stop_requested()) throw std::runtime_error("Sharpening cancelled");
    return result;
}

} // namespace cs
