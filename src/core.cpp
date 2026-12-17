#include "core.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <limits>
#include <numeric>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace bps {
namespace {
constexpr std::size_t tile_bytes = tile_count * sizeof(Pixel);
constexpr double max_channel = 65535.0;

// Convert finite floating-point channel computations to the unsigned 16-bit domain.
[[nodiscard]] std::uint16_t channel(double value) noexcept {
    return static_cast<std::uint16_t>(std::lround(std::clamp(value, 0.0, max_channel)));
}
// Convert an image tile index into one planar tile coordinate.
[[nodiscard]] int tx_from(std::size_t index, int columns) noexcept {
    return static_cast<int>(index % static_cast<std::size_t>(columns));
}
// Test whether a pixel lies in an already-clipped image rectangle.
[[nodiscard]] bool within(int x, int y, Rect r) noexcept {
    return x >= r.x && y >= r.y && x < r.x + r.w && y < r.y + r.h;
}
// Check cancellation without modifying the source or a published destination.
void cancellation(std::stop_token stop) {
    if (stop.stop_requested()) throw std::runtime_error("Processing cancelled");
}
// Clip a non-empty selection, or default to the whole image.
[[nodiscard]] Rect region(Rect selection, int w, int h) noexcept {
    return selection.w <= 0 || selection.h <= 0 ? Rect{0, 0, w, h} : intersect(selection, w, h);
}
// Apply a monotonic color adjustment without changing alpha.
[[nodiscard]] Pixel point_effect(Pixel pixel, Effect effect, int amount) noexcept {
    if (pixel.a == 0 || amount == 0) return pixel;
    double r = pixel.r, g = pixel.g, b = pixel.b;
    const double t = static_cast<double>(amount) / 100.0;
    const double luma = 0.2126 * r + 0.7152 * g + 0.0722 * b;
    switch (effect) {
    case Effect::Darken: r *= (1 - t); g *= (1 - t); b *= (1 - t); break;
    case Effect::Lighten: r += (max_channel - r) * t; g += (max_channel - g) * t; b += (max_channel - b) * t; break;
    case Effect::Grayscale: r += (luma - r) * t; g += (luma - g) * t; b += (luma - b) * t; break;
    case Effect::Sepia: {
        const double sr = std::min(max_channel, 0.393 * r + 0.769 * g + 0.189 * b);
        const double sg = std::min(max_channel, 0.349 * r + 0.686 * g + 0.168 * b);
        const double sb = std::min(max_channel, 0.272 * r + 0.534 * g + 0.131 * b);
        r += (sr - r) * t; g += (sg - g) * t; b += (sb - b) * t; break;
    }
    case Effect::Saturate: r += (r - luma) * t; g += (g - luma) * t; b += (b - luma) * t; break;
    case Effect::Desaturate: r += (luma - r) * t; g += (luma - g) * t; b += (luma - b) * t; break;
    case Effect::Contrast: {
        const double scale = t >= 0 ? 1.0 + 2.0 * t : 1.0 + t;
        r = (r - 32767.5) * scale + 32767.5;
        g = (g - 32767.5) * scale + 32767.5;
        b = (b - 32767.5) * scale + 32767.5;
        break;
    }
    case Effect::Brightness: r += t * max_channel; g += t * max_channel; b += t * max_channel; break;
    default: break;
    }
    return {channel(r), channel(g), channel(b), pixel.a};
}
struct Premul { double r{}, g{}, b{}, a{}; };
// Apply premultiplication before spatial filtering to prevent alpha halos.
[[nodiscard]] Premul premul(Pixel p) noexcept {
    const double a = static_cast<double>(p.a) / max_channel;
    return {static_cast<double>(p.r) * a, static_cast<double>(p.g) * a,
            static_cast<double>(p.b) * a, static_cast<double>(p.a)};
}
// Recover straight-alpha integer channels after filtering.
[[nodiscard]] Pixel unpremul(Premul p) noexcept {
    if (p.a <= 0.00001) return {};
    const double scale = max_channel / p.a;
    return {channel(p.r * scale), channel(p.g * scale), channel(p.b * scale), channel(p.a)};
}
// Build a normalized one-dimensional Gaussian or box kernel.
[[nodiscard]] std::vector<double> kernel(Effect effect, int amount) {
    const bool box = effect == Effect::Soften || effect == Effect::StrongSoften;
    double sigma = 0.0;
    int radius = 0;
    if (box) radius = std::clamp((amount + 3) / 4 * (effect == Effect::StrongSoften ? 2 : 1), 1, 24);
    else {
        sigma = effect == Effect::GaussianBlur ? std::max(0.3, amount * 0.4) :
                effect == Effect::Sharpen ? 1.0 : 2.0;
        radius = std::clamp(static_cast<int>(std::ceil(sigma * 3.0)), 1, 48);
    }
    std::vector<double> weights(static_cast<std::size_t>(radius * 2 + 1), 1.0);
    if (!box) {
        for (int i = -radius; i <= radius; ++i)
            weights[static_cast<std::size_t>(i + radius)] = std::exp(-(static_cast<double>(i) * i) / (2.0 * sigma * sigma));
    }
    const double sum = std::accumulate(weights.begin(), weights.end(), 0.0);
    for (double& weight : weights) weight /= sum;
    return weights;
}
// Bound worker count and dispatch independent tile computations with exception propagation.
template <typename F>
void tiles_parallel(const Image& source, unsigned requested, std::stop_token stop,
                    const std::function<void(unsigned)>& progress, F&& work,
                    const std::vector<std::uint64_t>* selected=nullptr) {
    const std::size_t total=selected?selected->size():static_cast<std::size_t>(source.columns())*static_cast<std::size_t>(source.rows());
    if (!total) {cancellation(stop);if (progress) progress(100U);cancellation(stop);return;}
    const unsigned hc = std::thread::hardware_concurrency();
    const unsigned threads = std::min<unsigned>(16U, std::max(1U, requested ? requested : (hc ? hc : 4U)));
    const unsigned active = std::min<unsigned>(threads, static_cast<unsigned>(total));
    std::atomic<std::size_t> next{0}, completed{0};
    std::atomic<bool> failed{false};
    std::exception_ptr error;
    std::mutex error_mutex,progress_mutex;
    unsigned last_progress=0;
    // Claim disjoint work indices; retain the first exception across workers.
    const auto execute = [&] {
        while (!failed.load(std::memory_order_relaxed)) {
            if (stop.stop_requested()) return;
            const std::size_t index = next.fetch_add(1, std::memory_order_relaxed);
            if (index >= total) return;
            const std::size_t id=selected?static_cast<std::size_t>((*selected)[index]):index;
            try {
                work(tx_from(id, source.columns()), static_cast<int>(id / static_cast<std::size_t>(source.columns())));
                const std::size_t done = completed.fetch_add(1, std::memory_order_relaxed) + 1U;
                if (progress) {
                    const auto percent=static_cast<unsigned>(100ULL*done/total);
                    std::scoped_lock lock(progress_mutex);
                    if (percent>last_progress) {progress(percent);last_progress=percent;}
                }
            } catch (...) {
                std::scoped_lock lock(error_mutex);
                if (!error) error = std::current_exception();
                failed.store(true, std::memory_order_relaxed);
                return;
            }
        }
    };
    std::vector<std::jthread> workers;
    workers.reserve(active);
    for (unsigned i = 1; i < active; ++i) workers.emplace_back(execute);
    execute();
    workers.clear();
    if (error) std::rethrow_exception(error);
    cancellation(stop);
}
// Collect a union of clipped output tile rectangles in one bounded logical grid.
// A null optional means all output tiles; an empty vector means no material work.
class CandidateTiles {
    int columns_,rows_;
    std::vector<unsigned char> present_;
    std::size_t count_{};
public:
    // Allocate one byte per logical destination tile (at most 391 squared).
    explicit CandidateTiles(const Image& image):columns_(image.columns()),rows_(image.rows()),
        present_(static_cast<std::size_t>(columns_)*static_cast<std::size_t>(rows_)) {}
    // Add a known in-bounds stored tile identifier.
    void add(std::uint64_t id) {
        if (id>=present_.size()) throw std::logic_error("Invalid candidate tile identifier");
        auto& bit=present_[static_cast<std::size_t>(id)];if (!bit) {bit=1;++count_;}
    }
    // Add every tile intersecting an already clipped half-open rectangle.
    void add(Rect area) {
        if (area.w<=0 || area.h<=0) return;
        if (area.x<0 || area.y<0 || area.x+area.w>columns_*tile_size || area.y+area.h>rows_*tile_size)
            throw std::logic_error("Invalid candidate rectangle");
        for (int y=area.y/tile_size;y<=(area.y+area.h-1)/tile_size;++y)
            for (int x=area.x/tile_size;x<=(area.x+area.w-1)/tile_size;++x)
                add(static_cast<std::uint64_t>(y)*static_cast<unsigned>(columns_)+static_cast<unsigned>(x));
    }
    // Test whether sparse enumeration can no longer save any work.
    [[nodiscard]] bool full() const noexcept {return count_==present_.size();}
    // Return sorted unique identifiers, or use ordinary dense traversal.
    [[nodiscard]] std::optional<std::vector<std::uint64_t>> finish() const {
        if (full()) return std::nullopt;
        std::vector<std::uint64_t> ids;ids.reserve(count_);
        for (std::size_t i=0;i<present_.size();++i) if (present_[i]) ids.push_back(i);
        return ids;
    }
};
// Compute the valid visible rectangle of one stored source tile.
[[nodiscard]] Rect visible_tile(const Image& image,std::uint64_t id) noexcept {
    const int x=static_cast<int>(id%static_cast<unsigned>(image.columns()))*tile_size;
    const int y=static_cast<int>(id/static_cast<unsigned>(image.columns()))*tile_size;
    return {x,y,std::min(tile_size,image.width()-x),std::min(tile_size,image.height()-y)};
}
// Clip a rectangle against a second known in-bounds rectangle.
[[nodiscard]] Rect overlap(Rect a,Rect b) noexcept {
    const int x=std::max(a.x,b.x),y=std::max(a.y,b.y);
    return {x,y,std::max(0,std::min(a.x+a.w,b.x+b.w)-x),std::max(0,std::min(a.y+a.h,b.y+b.h)-y)};
}
// Preserve all stored tiles and add only kernel support inside the edit area.
[[nodiscard]] std::optional<std::vector<std::uint64_t>> effect_tiles(const Image& source,Rect area,int radius,
    std::stop_token stop) {
    cancellation(stop);auto ids=source.stored_tiles();
    if (ids.size()==static_cast<std::size_t>(source.columns())*static_cast<std::size_t>(source.rows())) return std::nullopt;
    if (!radius || area.w<=0 || area.h<=0 || ids.empty()) return ids;
    CandidateTiles selected(source);
    for (auto id:ids) {
        cancellation(stop);selected.add(id);
        const auto r=visible_tile(source,id);
        selected.add(overlap({r.x-radius,r.y-radius,r.w+2*radius,r.h+2*radius},area));
        if (selected.full()) return std::nullopt;
    }
    return selected.finish();
}
// Select stored tiles plus any part of the selection where virtual zero changes.
[[nodiscard]] std::optional<std::vector<std::uint64_t>> background_tiles(const Image& source,Rect area,bool expands,
    std::stop_token stop) {
    cancellation(stop);auto ids=source.stored_tiles();
    if (ids.size()==static_cast<std::size_t>(source.columns())*static_cast<std::size_t>(source.rows())) return std::nullopt;
    if (!expands || area.w<=0 || area.h<=0) return ids;
    CandidateTiles selected(source);selected.add(area);
    if (selected.full()) return std::nullopt;
    for (auto id:ids) {cancellation(stop);selected.add(id);}
    return selected.finish();
}
// Match the existing bilinear inverse pixel-center coordinate calculation exactly.
[[nodiscard]] double inverse_sample(int destination,int source_size,int destination_size) noexcept {
    return (static_cast<double>(destination)+0.5)*source_size/destination_size-0.5;
}
// Find the first output sample satisfying a monotonic support predicate.
template<class Predicate> [[nodiscard]] int lower_coordinate(int count,Predicate predicate) {
    int lo=0,hi=count;
    while (lo<hi) {const int mid=lo+(hi-lo)/2;if (predicate(mid)) hi=mid;else lo=mid+1;}
    return lo;
}
// Return the conservative exact interval of destinations referencing a source interval.
// Zero-weight edge references are included, so no contributing sample can be missed.
[[nodiscard]] std::pair<int,int> resize_support(int start,int end,int source_size,int destination_size) {
    // Find the first right-hand sample that could reach the source interval.
    const int first=lower_coordinate(destination_size,[&](int d) {
        const int base=static_cast<int>(std::floor(inverse_sample(d,source_size,destination_size)));
        return std::clamp(base+1,0,source_size-1)>=start;
    });
    // Find the first left-hand sample entirely beyond the source interval.
    const int last=lower_coordinate(destination_size,[&](int d) {
        const int base=static_cast<int>(std::floor(inverse_sample(d,source_size,destination_size)));
        return std::clamp(base,0,source_size-1)>=end;
    });
    return {first,last};
}
// Map stored source tile footprints through bilinear support, not through the whole canvas.
[[nodiscard]] std::optional<std::vector<std::uint64_t>> resize_tiles(const Image& source,const Image& output,
    std::stop_token stop) {
    cancellation(stop);const auto ids=source.stored_tiles();
    if (ids.empty()) return std::vector<std::uint64_t>{};
    if (ids.size()==static_cast<std::size_t>(source.columns())*static_cast<std::size_t>(source.rows())) return std::nullopt;
    CandidateTiles selected(output);
    // Precompute independent axis intervals once per source tile coordinate.
    std::vector<std::pair<int,int>> xs(static_cast<std::size_t>(source.columns())),ys(static_cast<std::size_t>(source.rows()));
    for (int x=0;x<source.columns();++x) xs[static_cast<std::size_t>(x)]=resize_support(x*tile_size,std::min(source.width(),(x+1)*tile_size),source.width(),output.width());
    for (int y=0;y<source.rows();++y) ys[static_cast<std::size_t>(y)]=resize_support(y*tile_size,std::min(source.height(),(y+1)*tile_size),source.height(),output.height());
    for (auto id:ids) {
        cancellation(stop);
        const auto [x0,x1]=xs[static_cast<std::size_t>(id%static_cast<unsigned>(source.columns()))];
        const auto [y0,y1]=ys[static_cast<std::size_t>(id/static_cast<unsigned>(source.columns()))];
        selected.add({x0,y0,x1-x0,y1-y0});
        if (selected.full()) return std::nullopt;
    }
    return selected.finish();
}
// Process one image tile using a separable alpha-aware spatial filter.
void blur_tile(const Image& source, int tx, int ty, const std::vector<double>& weights,
               Tile& destination, Effect effect, int amount, Rect selection,std::stop_token stop) {
    const int start_x = tx * tile_size, start_y = ty * tile_size;
    const int w = std::min(tile_size, source.width() - start_x);
    const int h = std::min(tile_size, source.height() - start_y);
    const int radius = static_cast<int>(weights.size() / 2U);
    std::vector<Pixel> row(static_cast<std::size_t>(w + radius * 2));
    std::vector<Premul> horizontal(static_cast<std::size_t>(h + radius * 2) * static_cast<std::size_t>(w));
    for (int yy = -radius; yy < h + radius; ++yy) {
        cancellation(stop);source.read_clamped(start_y + yy, start_x - radius, row);
        Premul* target = horizontal.data() + static_cast<std::size_t>(yy + radius) * static_cast<std::size_t>(w);
        for (int x = 0; x < w; ++x) {
            Premul v{};
            for (int k = -radius; k <= radius; ++k) {
                const Premul p = premul(row[static_cast<std::size_t>(x + k + radius)]);
                const double a = weights[static_cast<std::size_t>(k + radius)];
                v.r += p.r * a; v.g += p.g * a; v.b += p.b * a; v.a += p.a * a;
            }
            target[x] = v;
        }
    }
    const bool sharp = effect == Effect::Sharpen || effect == Effect::StrongSharpen;
    const double strength = static_cast<double>(amount) / 100.0 * (effect == Effect::StrongSharpen ? 2.0 : 1.0);
    for (int y = 0; y < h; ++y) {
        cancellation(stop);
        for (int x = 0; x < w; ++x) {
            if (!within(start_x + x, start_y + y, selection)) continue;
            Premul v{};
            for (int k = -radius; k <= radius; ++k) {
                const Premul& p = horizontal[static_cast<std::size_t>(y + k + radius) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)];
                const double a = weights[static_cast<std::size_t>(k + radius)];
                v.r += p.r * a; v.g += p.g * a; v.b += p.b * a; v.a += p.a * a;
            }
            const std::size_t index = static_cast<std::size_t>(y) * tile_size + static_cast<std::size_t>(x);
            const Pixel smooth = unpremul(v);
            if (!sharp) destination[index] = smooth;
            else {
                const Pixel old = destination[index];
                if (old.a == 0) continue;
                destination[index] = {
                    channel(static_cast<double>(old.r) + (static_cast<double>(old.r) - smooth.r) * strength),
                    channel(static_cast<double>(old.g) + (static_cast<double>(old.g) - smooth.g) * strength),
                    channel(static_cast<double>(old.b) + (static_cast<double>(old.b) - smooth.b) * strength), old.a};
            }
        }
    }
}
// Encode one unsigned integer in a fixed little-endian native-file header.
void write_u32(std::ostream& output, std::uint32_t n) {
    const std::array<char, 4> bytes = {static_cast<char>(n & 255U), static_cast<char>((n >> 8U) & 255U),
                                       static_cast<char>((n >> 16U) & 255U), static_cast<char>((n >> 24U) & 255U)};
    output.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
}
// Decode one unsigned integer with explicit truncation checks.
[[nodiscard]] std::uint32_t read_u32(std::istream& input) {
    std::array<unsigned char, 4> bytes{};
    if (!input.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size())))
        throw std::runtime_error("Truncated native image");
    return static_cast<std::uint32_t>(bytes[0]) | (static_cast<std::uint32_t>(bytes[1]) << 8U) |
           (static_cast<std::uint32_t>(bytes[2]) << 16U) | (static_cast<std::uint32_t>(bytes[3]) << 24U);
}
} // namespace

// Alpha-composite in the stored RGB transfer domain for display only.
std::uint32_t display_bgra(Pixel p, Pixel matte) noexcept {
    constexpr std::uint64_t maximum = 65535ULL;
    const std::uint64_t alpha = p.a;
    const std::uint64_t inverse_alpha = maximum - alpha;
    const auto blend = [alpha, inverse_alpha](std::uint16_t front, std::uint16_t back) {
        const std::uint64_t weighted = static_cast<std::uint64_t>(front) * alpha +
                                       static_cast<std::uint64_t>(back) * inverse_alpha + 32767ULL;
        return reduce8(static_cast<std::uint16_t>(weighted / maximum));
    };
    return 0xFF000000U | (static_cast<std::uint32_t>(blend(p.r, matte.r)) << 16U) |
           (static_cast<std::uint32_t>(blend(p.g, matte.g)) << 8U) | blend(p.b, matte.b);
}
// Return the image-bounded intersection without signed overflow.
Rect intersect(Rect rectangle, int width, int height) noexcept {
    const std::int64_t left = std::clamp<std::int64_t>(rectangle.x, 0, width);
    const std::int64_t top = std::clamp<std::int64_t>(rectangle.y, 0, height);
    const std::int64_t right = std::clamp<std::int64_t>(static_cast<std::int64_t>(rectangle.x) + rectangle.w, 0, width);
    const std::int64_t bottom = std::clamp<std::int64_t>(static_cast<std::int64_t>(rectangle.y) + rectangle.h, 0, height);
    return {static_cast<int>(left), static_cast<int>(top), static_cast<int>(std::max<std::int64_t>(0, right - left)),
            static_cast<int>(std::max<std::int64_t>(0, bottom - top))};
}

// Establish dimensions and limit the sparse cache; no full-image allocation is made.
Image::Image(int width, int height, std::size_t cache_mib) : width_(width), height_(height) {
    if (width <= 0 || height <= 0 || width > max_dimension || height > max_dimension ||
        static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(height) > max_pixels)
        throw std::invalid_argument("Unsupported image dimensions");
    set_cache_mib(cache_mib);
}
// Release the spill file owned by this raster only.
Image::~Image() {
    std::scoped_lock lock(mutex_);
    if (disk_.is_open()) disk_.close();
    if (!temp_path_.empty()) { std::error_code error; std::filesystem::remove(temp_path_, error); }
}
// Report cache occupancy under the same lock as its writes.
std::size_t Image::resident_tiles() const {
    std::scoped_lock lock(mutex_);
    return resident_.size();
}
// Resize the LRU residency budget without discarding modified tiles.
void Image::set_cache_mib(std::size_t mib) {
    if (mib < 1U || mib > 2048U) throw std::invalid_argument("Cache size must be 1..2048 MiB");
    std::scoped_lock lock(mutex_);
    capacity_ = std::max<std::size_t>(1, mib * 1024ULL * 1024ULL / tile_bytes);
    while (resident_.size() > capacity_) evict();
}
// Map validated tile coordinates into the image's sparse tile map.
std::uint64_t Image::key(int tx, int ty) const {
    if (tx < 0 || ty < 0 || tx >= columns() || ty >= rows())
        throw std::out_of_range("Tile coordinates");
    return static_cast<std::uint64_t>(ty) * static_cast<unsigned>(columns()) + static_cast<unsigned>(tx);
}
// Create an exclusive temporary spill file in the operating system's temporary directory.
void Image::initialize_disk() const {
    if (disk_.is_open()) return;
    const auto directory = std::filesystem::temp_directory_path();
    std::random_device randomness;
    for (unsigned attempt = 0; attempt < 64; ++attempt) {
        const auto number = static_cast<std::uint64_t>(randomness()) << 32U | randomness();
        const auto path = directory / ("bps-" + std::to_string(number) + "-" + std::to_string(attempt) + ".tmp");
        if (std::filesystem::exists(path)) continue;
        disk_.open(path, std::ios::in | std::ios::out | std::ios::binary | std::ios::trunc);
        if (disk_.is_open()) { temp_path_ = path; return; }
    }
    throw std::runtime_error("Cannot allocate image tile spill file");
}
// Restore an on-disk tile with strict I/O failure handling.
void Image::read_disk(std::uint64_t slot, Tile& destination) const {
    if (!disk_.is_open()) throw std::runtime_error("Missing tile spill store");
    disk_.clear();
    disk_.seekg(static_cast<std::streamoff>(slot * tile_bytes));
    if (!disk_.read(reinterpret_cast<char*>(destination.data()), static_cast<std::streamsize>(tile_bytes)))
        throw std::runtime_error("Reading tile spill file failed");
}
// Persist dirty tile data before it may be evicted from RAM.
void Image::write_disk(std::uint64_t slot, const Tile& source) const {
    initialize_disk();
    disk_.clear();
    disk_.seekp(static_cast<std::streamoff>(slot * tile_bytes));
    if (!disk_.write(reinterpret_cast<const char*>(source.data()), static_cast<std::streamsize>(tile_bytes)))
        throw std::runtime_error("Writing tile spill file failed");
    // The subsequent seekg/seekp synchronizes fstream directions; disk data is temporary.
}
// Persist and evict the least recently used resident tile.
void Image::evict() const {
    if (lru_.empty()) throw std::logic_error("Empty tile cache");
    const auto id = lru_.back();
    auto it = resident_.find(id);
    if (it == resident_.end()) throw std::logic_error("Invalid LRU entry");
    if (it->second.dirty) {
        auto position = positions_.find(id);
        if (position == positions_.end()) {
            const std::uint64_t slot = next_position_;
            write_disk(slot, *it->second.pixels);
            positions_.emplace(id, slot);
            ++next_position_;
        } else write_disk(position->second, *it->second.pixels);
    }
    resident_.erase(it);
    lru_.pop_back();
}
// Allocate or load a tile and refresh its LRU position; caller holds the cache lock.
Image::Entry& Image::obtain(std::uint64_t id) const {
    auto present = resident_.find(id);
    if (present != resident_.end()) {
        lru_.splice(lru_.begin(), lru_, present->second.recent);
        return present->second;
    }
    auto fresh = std::make_unique<Tile>(tile_count);
    auto disk_position = positions_.find(id);
    if (disk_position != positions_.end()) read_disk(disk_position->second, *fresh);
    if (resident_.size() >= capacity_) evict();
    lru_.push_front(id);
    try {
        auto [it, inserted] = resident_.try_emplace(id);
        if (!inserted) throw std::logic_error("Tile collision");
        it->second.pixels = std::move(fresh);
        it->second.recent = lru_.begin();
        return it->second;
    } catch (...) { lru_.pop_front(); throw; }
}
// Enumerate stored tile identifiers under the cache lock without reading pixel data.
std::vector<std::uint64_t> Image::stored_tiles() const {
    std::scoped_lock lock(mutex_);std::vector<std::uint64_t> ids;
    ids.reserve(positions_.size()+resident_.size());
    for (const auto& entry:positions_) ids.push_back(entry.first);
    for (const auto& [id,entry]:resident_) if (entry.dirty && !positions_.contains(id)) ids.push_back(id);
    std::sort(ids.begin(),ids.end());return ids;
}
// Copy an independent tile without exposing the cache's evictable memory.
void Image::read_tile(int tx, int ty, Tile& destination) const {
    const auto id = key(tx, ty);
    if (destination.size() != tile_count) destination.resize(tile_count);
    std::scoped_lock lock(mutex_);
    if (!resident_.contains(id) && !positions_.contains(id)) {
        std::fill(destination.begin(), destination.end(), Pixel{});
        return;
    }
    const Tile& source = *obtain(id).pixels;
    std::copy(source.begin(), source.end(), destination.begin());
}
// Replace a complete tile with its own value buffer, preserving cache coherence.
void Image::write_tile(int tx, int ty, const Tile& source) {
    if (source.size() != tile_count) throw std::invalid_argument("Invalid tile size");
    const auto id = key(tx, ty);
    std::scoped_lock lock(mutex_);
    Entry& entry = obtain(id);
    std::copy(source.begin(), source.end(), entry.pixels->begin());
    entry.dirty = true;
}
// Gather contiguous pixels while holding the cache lock only once.
void Image::read_row(int y, int x, std::span<Pixel> destination) const {
    if (y < 0 || y >= height_ || x < 0 || static_cast<std::int64_t>(x) + static_cast<std::int64_t>(destination.size()) > width_)
        throw std::out_of_range("Image row extent");
    std::scoped_lock lock(mutex_);
    int current_x = x;
    std::size_t copied = 0;
    while (copied < destination.size()) {
        const int tile_x = current_x / tile_size;
        const std::size_t offset = static_cast<std::size_t>(current_x % tile_size);
        const auto count = std::min(destination.size() - copied, static_cast<std::size_t>(tile_size) - offset);
        const auto id = static_cast<std::uint64_t>(y / tile_size) * static_cast<unsigned>(columns()) +
                        static_cast<unsigned>(tile_x);
        if (!resident_.contains(id) && !positions_.contains(id))
            std::fill_n(destination.data() + copied, count, Pixel{});
        else {
            const auto& pixels = *obtain(id).pixels;
            std::copy_n(pixels.data() + static_cast<std::size_t>(y % tile_size) * tile_size + offset,
                        count, destination.data() + copied);
        }
        current_x += static_cast<int>(count);
        copied += count;
    }
}
// Generate padded convolution rows by edge replication without pixel-level locks.
void Image::read_clamped(int y, int x, std::span<Pixel> destination) const {
    if (destination.empty()) return;
    const int cy = std::clamp(y, 0, height_ - 1);
    const std::int64_t start = static_cast<std::int64_t>(x);
    const std::int64_t end = start + static_cast<std::int64_t>(destination.size());
    const int left = static_cast<int>(std::clamp<std::int64_t>(start, 0, width_));
    const int right = static_cast<int>(std::clamp<std::int64_t>(end, 0, width_));
    if (right > left) read_row(cy, left, destination.subspan(static_cast<std::size_t>(left - start),
                                                           static_cast<std::size_t>(right - left)));
    if (start < 0) {
        Pixel first{}; read_row(cy, 0, std::span<Pixel>(&first, 1));
        const std::size_t n = static_cast<std::size_t>(std::min<std::int64_t>(-start, static_cast<std::int64_t>(destination.size())));
        std::fill_n(destination.begin(), n, first);
    }
    if (end > width_) {
        Pixel last{}; read_row(cy, width_ - 1, std::span<Pixel>(&last, 1));
        const std::size_t n = static_cast<std::size_t>(std::min<std::int64_t>(end - width_, static_cast<std::int64_t>(destination.size())));
        std::fill(destination.end() - static_cast<std::ptrdiff_t>(n), destination.end(), last);
    }
}
// Read one image sample with bounds validation.
Pixel Image::at(int x, int y) const {
    Pixel p{};
    read_row(y, x, std::span<Pixel>(&p, 1));
    return p;
}
// Update one image sample while preserving other samples in the same tile.
void Image::set(int x, int y, Pixel sample) {
    if (x < 0 || y < 0 || x >= width_ || y >= height_) throw std::out_of_range("Image pixel coordinate");
    const auto id = key(x / tile_size, y / tile_size);
    std::scoped_lock lock(mutex_);
    Entry& entry = obtain(id);
    (*entry.pixels)[static_cast<std::size_t>(y % tile_size) * tile_size + static_cast<std::size_t>(x % tile_size)] = sample;
    entry.dirty = true;
}

// Return the bounded UI parameter contract for every supported operation.
Parameter parameter(Effect effect) noexcept {
    switch (effect) {
    case Effect::Contrast: case Effect::Brightness: return {-100, 100, 0};
    case Effect::Saturate: return {0, 200, 0};
    case Effect::Soften: case Effect::StrongSoften: case Effect::GaussianBlur: return {0, 40, 0};
    case Effect::Sharpen: case Effect::StrongSharpen: return {0, 300, 0};
    default: return {0, 100, 0};
    }
}
// Supply the stable ASCII labels used for effect selection and test diagnostics.
const char* effect_name(Effect effect) noexcept {
    constexpr std::array<const char*, 13> names = {"Darken", "Lighten", "Grayscale", "Sepia", "Saturate",
        "Desaturate", "Contrast", "Brightness", "Soften", "Strong soften", "Gaussian blur", "Sharpen", "Strong sharpen"};
    const auto index=static_cast<std::size_t>(effect);
    return index<names.size()?names[index]:"Unknown effect";
}
// Produce a distinct 64-bit output raster, using at most 16 independent tile workers.
std::unique_ptr<Image> adjust(const Image& source, Effect effect, int amount, Rect selection,
                              unsigned workers, std::stop_token stop,
                              const std::function<void(unsigned)>& progress) {
    if (static_cast<unsigned>(effect)>static_cast<unsigned>(Effect::StrongSharpen)) throw std::invalid_argument("Invalid effect");
    const Parameter limits = parameter(effect);
    if (amount < limits.minimum || amount > limits.maximum) throw std::invalid_argument("Effect value outside slider range");
    auto output = std::make_unique<Image>(source.width(), source.height(),
                                         std::max<std::size_t>(1, source.cache_limit_bytes() / (1024ULL * 1024ULL)));
    const Rect area = region(selection, source.width(), source.height());
    const bool spatial = effect >= Effect::Soften;
    const auto weights = spatial && amount != 0 ? kernel(effect, amount) : std::vector<double>{};
    // Only smoothing can create nonzero pixels in a previously virtual tile.
    const int radius=effect<Effect::Sharpen?static_cast<int>(weights.size()/2U):0;
    const auto candidates=effect_tiles(source,area,radius,stop);
    // Evaluate the identical tile operation over its proven support.
    tiles_parallel(source, workers, stop, progress, [&](int tx, int ty) {
        cancellation(stop);
        Tile pixels; source.read_tile(tx, ty, pixels);
        if (area.w > 0 && area.h > 0) {
            const int x0 = tx * tile_size, y0 = ty * tile_size;
            const int w = std::min(tile_size, source.width() - x0);
            const int h = std::min(tile_size, source.height() - y0);
            if (amount != 0 && spatial && x0 < area.x + area.w && y0 < area.y + area.h && x0 + w > area.x && y0 + h > area.y)
                blur_tile(source, tx, ty, weights, pixels, effect, amount, area,stop);
            else if (!spatial) {
                for (int y = 0; y < h; ++y)
                    for (int x = 0; x < w; ++x)
                        if (within(x0 + x, y0 + y, area)) {
                            Pixel& p = pixels[static_cast<std::size_t>(y) * tile_size + static_cast<std::size_t>(x)];
                            p = point_effect(p, effect, amount);
                        }
            }
        }
        output->write_tile(tx, ty, pixels);
    },candidates?&*candidates:nullptr);
    return output;
}
// Replace color-matching pixels, treating tolerance as a per-channel eight-bit difference.
std::unique_ptr<Image> change_background(const Image& source, Pixel sample, Pixel replacement,
                                         int tolerance, Rect selection, std::stop_token stop) {
    if (tolerance < 0 || tolerance > 255) throw std::invalid_argument("Background tolerance must be 0..255");
    const unsigned bound = static_cast<unsigned>(tolerance) * 257U;
    const Rect area = region(selection, source.width(), source.height());
    auto output = std::make_unique<Image>(source.width(), source.height(),
        std::max<std::size_t>(1, source.cache_limit_bytes() / (1024ULL * 1024ULL)));
    const bool expands=replacement!=Pixel{} && sample.r<=bound && sample.g<=bound && sample.b<=bound;
    const auto candidates=background_tiles(source,area,expands,stop);
    // Visit virtual tiles only where the actual replacement can change them.
    tiles_parallel(source, 0, stop, {}, [&](int tx, int ty) {
        Tile pixels; source.read_tile(tx, ty, pixels);
        const int x0 = tx * tile_size, y0 = ty * tile_size;
        const int w = std::min(tile_size, source.width() - x0);
        const int h = std::min(tile_size, source.height() - y0);
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                if (!within(x0 + x, y0 + y, area)) continue;
                Pixel& p = pixels[static_cast<std::size_t>(y) * tile_size + static_cast<std::size_t>(x)];
                const auto diff = [](std::uint16_t a, std::uint16_t b) noexcept -> unsigned { return a > b ? static_cast<unsigned>(a - b) : static_cast<unsigned>(b - a); };
                if (diff(p.r, sample.r) <= bound && diff(p.g, sample.g) <= bound && diff(p.b, sample.b) <= bound)
                    p = replacement;
            }
        output->write_tile(tx, ty, pixels);
    },candidates?&*candidates:nullptr);
    return output;
}
// Resize with pixel-center mapping and straight-alpha reconstruction after premultiplication.
std::unique_ptr<Image> resize(const Image& source, int width, int height, std::stop_token stop,
                              const std::function<void(unsigned)>& progress) {
    auto output = std::make_unique<Image>(width, height,
        std::max<std::size_t>(1, source.cache_limit_bytes() / (1024ULL * 1024ULL)));
    const int source_w = source.width(), source_h = source.height();
    const auto candidates=resize_tiles(source,*output,stop);
    // Reuse the original bilinear interpolation on all potentially nonzero tiles.
    tiles_parallel(*output, 0, stop, progress, [&](int tx, int ty) {
        Tile pixels(tile_count);
        const int x0 = tx * tile_size, y0 = ty * tile_size;
        const int w = std::min(tile_size, width - x0), h = std::min(tile_size, height - y0);
        std::vector<int> left(static_cast<std::size_t>(w)), right(static_cast<std::size_t>(w));
        std::vector<double> fx(static_cast<std::size_t>(w));
        int min_x = source_w - 1, max_x = 0;
        for (int x = 0; x < w; ++x) {
            const double sx = inverse_sample(x+x0,source_w,width);
            const int lx = static_cast<int>(std::floor(sx));
            left[static_cast<std::size_t>(x)] = std::clamp(lx, 0, source_w - 1);
            right[static_cast<std::size_t>(x)] = std::clamp(lx + 1, 0, source_w - 1);
            fx[static_cast<std::size_t>(x)] = std::clamp(sx - lx, 0.0, 1.0);
            min_x = std::min(min_x, left[static_cast<std::size_t>(x)]);
            max_x = std::max(max_x, right[static_cast<std::size_t>(x)]);
        }
        std::vector<Pixel> row0(static_cast<std::size_t>(max_x - min_x + 1));
        std::vector<Pixel> row1(row0.size());
        for (int y = 0; y < h; ++y) {
            cancellation(stop);
            const double sy = inverse_sample(y+y0,source_h,height);
            const int ly = static_cast<int>(std::floor(sy));
            const int sy0 = std::clamp(ly, 0, source_h - 1), sy1 = std::clamp(ly + 1, 0, source_h - 1);
            const double fy = std::clamp(sy - ly, 0.0, 1.0);
            source.read_row(sy0, min_x, row0);
            source.read_row(sy1, min_x, row1);
            for (int x = 0; x < w; ++x) {
                const std::size_t ix0 = static_cast<std::size_t>(left[static_cast<std::size_t>(x)] - min_x);
                const std::size_t ix1 = static_cast<std::size_t>(right[static_cast<std::size_t>(x)] - min_x);
                const double ax = fx[static_cast<std::size_t>(x)];
                const auto p00 = premul(row0[ix0]), p01 = premul(row0[ix1]);
                const auto p10 = premul(row1[ix0]), p11 = premul(row1[ix1]);
                const auto blend = [ax, fy](double a, double b, double c, double d) noexcept {
                    return (1.0 - fy) * ((1.0 - ax) * a + ax * b) + fy * ((1.0 - ax) * c + ax * d);
                };
                pixels[static_cast<std::size_t>(y) * tile_size + static_cast<std::size_t>(x)] = unpremul({
                    blend(p00.r, p01.r, p10.r, p11.r), blend(p00.g, p01.g, p10.g, p11.g),
                    blend(p00.b, p01.b, p10.b, p11.b), blend(p00.a, p01.a, p10.a, p11.a)});
            }
        }
        output->write_tile(tx, ty, pixels);
    },candidates?&*candidates:nullptr);
    return output;
}
namespace {
// Map stored source tile support to output tiles; absent RGBA16 samples are all zero.
// A clipped orthogonal tile rectangle intersects at most four output tiles.
template<class Map>
[[nodiscard]] std::optional<std::vector<std::uint64_t>> mapped_tiles(const Image& source,const Image& output,
                                                                      std::stop_token stop,Map&& map) {
    cancellation(stop);
    const auto ids=source.stored_tiles();
    const auto total=static_cast<std::size_t>(output.columns())*static_cast<std::size_t>(output.rows());
    // Avoid a candidate list if the upper bound is at least the dense traversal size.
    if (ids.size()>=(total+3U)/4U) return std::nullopt;
    std::vector<std::uint64_t> selected;selected.reserve(ids.size()*4U);
    for (const auto id:ids) {
        cancellation(stop);
        const int x=static_cast<int>(id%static_cast<unsigned>(source.columns()))*tile_size;
        const int y=static_cast<int>(id/static_cast<unsigned>(source.columns()))*tile_size;
        const auto r=map(Rect{x,y,std::min(tile_size,source.width()-x),std::min(tile_size,source.height()-y)});
        if (r.w<=0 || r.h<=0) continue;
        for (int ty=r.y/tile_size;ty<=(r.y+r.h-1)/tile_size;++ty)
            for (int tx=r.x/tile_size;tx<=(r.x+r.w-1)/tile_size;++tx)
                selected.push_back(static_cast<std::uint64_t>(ty)*static_cast<unsigned>(output.columns())+static_cast<unsigned>(tx));
    }
    std::sort(selected.begin(),selected.end());selected.erase(std::unique(selected.begin(),selected.end()),selected.end());
    return selected;
}
} // namespace
// Mirror or rotate while caching source tiles within one output tile to avoid per-pixel locks.
std::unique_ptr<Image> transform(const Image& source, Transform operation, std::stop_token stop) {
    if (operation<Transform::FlipHorizontal || operation>Transform::RotateRight) throw std::invalid_argument("Invalid image transform");
    const bool rotate = operation == Transform::RotateLeft || operation == Transform::RotateRight;
    auto output = std::make_unique<Image>(rotate ? source.height() : source.width(),
                                          rotate ? source.width() : source.height(),
                                          std::max<std::size_t>(1, source.cache_limit_bytes() / (1024ULL * 1024ULL)));
    // Map a source support rectangle with exact half-open integer coordinates.
    const auto candidates=mapped_tiles(source,*output,stop,[&](Rect r) {
        switch (operation) {
        case Transform::FlipHorizontal:return Rect{source.width()-r.x-r.w,r.y,r.w,r.h};
        case Transform::FlipVertical:return Rect{r.x,source.height()-r.y-r.h,r.w,r.h};
        case Transform::RotateRight:return Rect{source.height()-r.y-r.h,r.x,r.h,r.w};
        case Transform::RotateLeft:return Rect{r.y,source.width()-r.x-r.w,r.h,r.w};
        }
        throw std::logic_error("Invalid image transform");
    });
    // Copy exact source codes to each independent destination tile.
    tiles_parallel(*output, 0, stop, {}, [&](int tx, int ty) {
        Tile pixels(tile_count);
        std::unordered_map<std::uint64_t, Tile> cached;
        const int x0 = tx * tile_size, y0 = ty * tile_size;
        const int w = std::min(tile_size, output->width() - x0), h = std::min(tile_size, output->height() - y0);
        for (int y = 0; y < h; ++y) {
            cancellation(stop);
            for (int x = 0; x < w; ++x) {
                const int px = x0 + x, py = y0 + y;
                int sx = px, sy = py;
                switch (operation) {
                case Transform::FlipHorizontal: sx = source.width() - 1 - px; break;
                case Transform::FlipVertical: sy = source.height() - 1 - py; break;
                case Transform::RotateRight: sx = py; sy = source.height() - 1 - px; break;
                case Transform::RotateLeft: sx = source.width() - 1 - py; sy = px; break;
                }
                const auto id = static_cast<std::uint64_t>(sy / tile_size) * static_cast<unsigned>(source.columns()) +
                                static_cast<unsigned>(sx / tile_size);
                auto it = cached.find(id);
                if (it == cached.end()) {
                    Tile tile; source.read_tile(sx / tile_size, sy / tile_size, tile);
                    it = cached.emplace(id, std::move(tile)).first;
                }
                pixels[static_cast<std::size_t>(y) * tile_size + static_cast<std::size_t>(x)] =
                    it->second[static_cast<std::size_t>(sy % tile_size) * tile_size + static_cast<std::size_t>(sx % tile_size)];
            }
        }
        output->write_tile(tx, ty, pixels);
    },candidates?&*candidates:nullptr);
    return output;
}
// Crop pixels into an independently owned raster, without discarding the caller's image.
std::unique_ptr<Image> crop(const Image& source, Rect requested, std::stop_token stop) {
    const Rect clipped = intersect(requested, source.width(), source.height());
    if (clipped.w <= 0 || clipped.h <= 0) throw std::invalid_argument("Empty crop rectangle");
    auto output = std::make_unique<Image>(clipped.w, clipped.h,
        std::max<std::size_t>(1, source.cache_limit_bytes() / (1024ULL * 1024ULL)));
    // Intersect source support with the crop before translating to output coordinates.
    const auto candidates=mapped_tiles(source,*output,stop,[&](Rect r) {
        r.x-=clipped.x;r.y-=clipped.y;return intersect(r,clipped.w,clipped.h);
    });
    // Copy exact row segments within each independent destination tile.
    tiles_parallel(*output, 0, stop, {}, [&](int tx, int ty) {
        Tile pixels(tile_count);
        const int x0 = tx * tile_size, y0 = ty * tile_size;
        const int w = std::min(tile_size, output->width() - x0), h = std::min(tile_size, output->height() - y0);
        std::vector<Pixel> row(static_cast<std::size_t>(w));
        for (int y = 0; y < h; ++y) {
            cancellation(stop);
            source.read_row(clipped.y + y0 + y, clipped.x + x0, row);
            std::copy(row.begin(), row.end(), pixels.data() + static_cast<std::size_t>(y) * tile_size);
        }
        output->write_tile(tx, ty, pixels);
    },candidates?&*candidates:nullptr);
    return output;
}
// Downsample by nearest-neighbor sampling into a strictly bounded viewport preview.
Preview make_preview(const Image& image, int max_side, std::stop_token stop) {
    if (max_side < 1 || max_side > 4096) throw std::invalid_argument("Invalid preview side length");
    const double scale = std::min(1.0, static_cast<double>(max_side) / std::max(image.width(), image.height()));
    Preview preview;
    preview.width = std::max(1, static_cast<int>(std::lround(image.width() * scale)));
    preview.height = std::max(1, static_cast<int>(std::lround(image.height() * scale)));
    preview.bgra.resize(static_cast<std::size_t>(preview.width) * static_cast<std::size_t>(preview.height));
    std::vector<Pixel> row(static_cast<std::size_t>(image.width()));
    for (int y = 0; y < preview.height; ++y) {
        cancellation(stop);
        const int sy = std::min(image.height() - 1, static_cast<int>(
            (static_cast<std::int64_t>(2 * y + 1) * image.height()) / (2 * static_cast<std::int64_t>(preview.height))));
        image.read_row(sy, 0, row);
        for (int x = 0; x < preview.width; ++x) {
            const int sx = std::min(image.width() - 1, static_cast<int>(
                (static_cast<std::int64_t>(2 * x + 1) * image.width()) / (2 * static_cast<std::int64_t>(preview.width))));
            const Pixel p = row[static_cast<std::size_t>(sx)];
            preview.bgra[static_cast<std::size_t>(y) * static_cast<std::size_t>(preview.width) + static_cast<std::size_t>(x)] =
                (static_cast<std::uint32_t>(reduce8(p.a)) << 24U) |
                (static_cast<std::uint32_t>(reduce8(p.r)) << 16U) |
                (static_cast<std::uint32_t>(reduce8(p.g)) << 8U) | reduce8(p.b);
        }
    }
    return preview;
}

namespace {
// Encode explicit little-endian channels; never persist native object representation.
void encode_native_row(std::span<const Pixel> row,std::span<char> bytes) noexcept {
    for (std::size_t x=0;x<row.size();++x) {
        const Pixel p=row[x];const std::array<std::uint16_t,4> channels{p.r,p.g,p.b,p.a};
        for (std::size_t c=0;c<channels.size();++c) {
            bytes[x*8U+c*2U]=static_cast<char>(channels[c]&255U);
            bytes[x*8U+c*2U+1U]=static_cast<char>(channels[c]>>8U);
        }
    }
}
// Restore every sample including hidden RGB under zero alpha.
void decode_native_row(std::span<const unsigned char> bytes,std::span<Pixel> row) noexcept {
    for (std::size_t x=0;x<row.size();++x) {
        // Decode the channel at a previously checked byte offset.
        const auto channel16=[&](std::size_t c) noexcept {
            const auto i=x*8U+c*2U;return static_cast<std::uint16_t>(static_cast<unsigned>(bytes[i])|(static_cast<unsigned>(bytes[i+1U])<<8U));
        };
        row[x]={channel16(0),channel16(1),channel16(2),channel16(3)};
    }
}
// Determine the valid part of a logical tile, excluding edge padding from the file format.
[[nodiscard]] Rect native_tile_rect(const Image& image,int tx,int ty) noexcept {
    const int x=tx*tile_size,y=ty*tile_size;return {x,y,std::min(tile_size,image.width()-x),std::min(tile_size,image.height()-y)};
}
// Reserve a unique sibling directory atomically before opening any output file.
[[nodiscard]] std::filesystem::path reserve_native_staging(const std::filesystem::path& filename) {
    const auto parent=filename.has_parent_path()?filename.parent_path():std::filesystem::path(".");
    std::random_device random;
    for (unsigned attempt=0;attempt<64U;++attempt) {
        const auto name=".bps-native-"+std::to_string(random())+"-"+std::to_string(random())+"-"+std::to_string(attempt);
        const auto path=parent/name;
        std::error_code ec;if (std::filesystem::create_directory(path,ec)) return path;
        if (ec && ec!=std::errc::file_exists) throw std::filesystem::filesystem_error("Cannot reserve native image staging",path,ec);
    }
    throw std::runtime_error("Cannot reserve native image staging directory");
}
// Get the size of the already opened stream, not a second path lookup.
[[nodiscard]] std::uint64_t native_stream_size(std::istream& in) {
    in.seekg(0,std::ios::end);const auto end=in.tellg();
    if (end<0) throw std::runtime_error("Cannot determine native image size");
    in.seekg(0,std::ios::beg);if (!in) throw std::runtime_error("Cannot seek native image");
    return static_cast<std::uint64_t>(end);
}
// Write one dense legacy image in exactly the original row-major format.
void write_dense_native(const Image& image,std::ostream& out,std::stop_token stop) {
    std::vector<Pixel> row(static_cast<std::size_t>(image.width()));std::vector<char> bytes(row.size()*8U);
    for (int y=0;y<image.height();++y) {
        cancellation(stop);image.read_row(y,0,row);encode_native_row(row,bytes);
        if (!out.write(bytes.data(),static_cast<std::streamsize>(bytes.size()))) throw std::runtime_error("Native image write failure");
    }
}
// Write sorted sparse records, with one tile and one encoded row as scratch.
void write_sparse_native(const Image& image,std::ostream& out,std::span<const std::uint64_t> ids,std::stop_token stop) {
    write_u32(out,static_cast<std::uint32_t>(ids.size()));Tile tile(tile_count);std::array<char,tile_size*8U> bytes{};
    for (const auto id:ids) {
        cancellation(stop);const int tx=static_cast<int>(id%static_cast<unsigned>(image.columns())),ty=static_cast<int>(id/static_cast<unsigned>(image.columns()));
        const auto rect=native_tile_rect(image,tx,ty);image.read_tile(tx,ty,tile);
        write_u32(out,static_cast<unsigned>(tx));write_u32(out,static_cast<unsigned>(ty));
        const auto row_bytes=static_cast<std::size_t>(rect.w)*8U;
        for (int y=0;y<rect.h;++y) {
            encode_native_row(std::span<const Pixel>(tile).subspan(static_cast<std::size_t>(y)*tile_size,static_cast<std::size_t>(rect.w)),std::span<char>(bytes).first(row_bytes));
            if (!out.write(bytes.data(),static_cast<std::streamsize>(row_bytes))) throw std::runtime_error("Native tile write failure");
        }
    }
}
// Read dense legacy rows in bounded strips of at most 16 tiles (8 MiB), even at maximum width.
void read_dense_native(Image& output,std::istream& in,std::uint64_t file_bytes,std::stop_token stop) {
    const auto w=static_cast<unsigned>(output.width()),h=static_cast<unsigned>(output.height());
    if (file_bytes!=20ULL+static_cast<std::uint64_t>(w)*h*8U) throw std::runtime_error("Native image file size mismatch");
    constexpr int strip_limit=16;
    const int strip_columns=std::min(strip_limit,output.columns());
    std::vector<Tile> strip(static_cast<std::size_t>(strip_columns),Tile(tile_count));
    std::vector<unsigned char> bytes(static_cast<std::size_t>(strip_columns)*tile_size*8U);
    std::vector<Pixel> row(static_cast<std::size_t>(strip_columns)*tile_size);
    for (int ty=0;ty<output.rows();++ty) {
        const int rows=std::min(tile_size,output.height()-ty*tile_size);
        for (int first=0;first<output.columns();first+=strip_columns) {
            cancellation(stop);const int columns=std::min(strip_columns,output.columns()-first),x0=first*tile_size;
            const int width=std::min(columns*tile_size,output.width()-x0);const auto row_bytes=static_cast<std::size_t>(width)*8U;
            for (int tx=0;tx<columns;++tx) std::fill(strip[static_cast<std::size_t>(tx)].begin(),strip[static_cast<std::size_t>(tx)].end(),Pixel{});
            for (int y=0;y<rows;++y) {
                cancellation(stop);
                const auto offset=20ULL+(static_cast<std::uint64_t>(ty*tile_size+y)*w+static_cast<unsigned>(x0))*8U;
                if (strip_columns<output.columns()) in.seekg(static_cast<std::streamoff>(offset));
                if (!in.read(reinterpret_cast<char*>(bytes.data()),static_cast<std::streamsize>(row_bytes))) throw std::runtime_error("Native pixel data truncated");
                decode_native_row(std::span<const unsigned char>(bytes).first(row_bytes),std::span<Pixel>(row).first(static_cast<std::size_t>(width)));
                for (int tx=0;tx<columns;++tx) {
                    const int count=std::min(tile_size,width-tx*tile_size);
                    std::copy_n(row.data()+tx*tile_size,count,strip[static_cast<std::size_t>(tx)].data()+static_cast<std::size_t>(y)*tile_size);
                }
            }
            for (int tx=0;tx<columns;++tx) {
                const auto& tile=strip[static_cast<std::size_t>(tx)];
                // Leave truly zero tiles virtual, retaining nonzero hidden channels.
                if (std::any_of(tile.begin(),tile.end(),[](Pixel p) noexcept {return p!=Pixel{};})) output.write_tile(first+tx,ty,tile);
            }
        }
    }
    if (in.peek()!=std::char_traits<char>::eof() || in.bad()) throw std::runtime_error("Native image trailing data or read failure");
}
// Restore strictly ordered V2 records; reject duplicates, invalid extents and extra bytes.
void read_sparse_native(Image& output,std::istream& in,std::uint64_t file_bytes,std::stop_token stop) {
    const auto records=read_u32(in);const auto total=static_cast<std::uint64_t>(output.columns())*static_cast<unsigned>(output.rows());
    if (records>total || file_bytes<24ULL+static_cast<std::uint64_t>(records)*16U) throw std::runtime_error("Invalid native tile record count");
    Tile tile(tile_count);std::array<unsigned char,tile_size*8U> bytes{};std::uint64_t consumed=24,previous=0;
    for (std::uint32_t i=0;i<records;++i) {
        cancellation(stop);
        if (consumed>file_bytes || file_bytes-consumed<8U) throw std::runtime_error("Native tile header truncated");
        const auto tx=read_u32(in),ty=read_u32(in);consumed+=8U;
        if (tx>=static_cast<unsigned>(output.columns()) || ty>=static_cast<unsigned>(output.rows())) throw std::runtime_error("Native tile coordinate outside canvas");
        const auto id=static_cast<std::uint64_t>(ty)*static_cast<unsigned>(output.columns())+tx;
        if (i && id<=previous) throw std::runtime_error("Native tile records not strictly ordered");
        previous=id;const auto rect=native_tile_rect(output,static_cast<int>(tx),static_cast<int>(ty));
        const auto row_bytes=static_cast<std::size_t>(rect.w)*8U;const auto payload=static_cast<std::uint64_t>(row_bytes)*static_cast<unsigned>(rect.h);
        if (consumed>file_bytes || payload>file_bytes-consumed) throw std::runtime_error("Native tile data truncated");
        std::fill(tile.begin(),tile.end(),Pixel{});
        for (int y=0;y<rect.h;++y) {
            if (!in.read(reinterpret_cast<char*>(bytes.data()),static_cast<std::streamsize>(row_bytes))) throw std::runtime_error("Native tile data truncated");
            decode_native_row(std::span<const unsigned char>(bytes).first(row_bytes),std::span<Pixel>(tile).subspan(static_cast<std::size_t>(y)*tile_size,static_cast<std::size_t>(rect.w)));
        }
        consumed+=payload;
        // Reject no valid visible data merely because alpha is zero.
        if (std::any_of(tile.begin(),tile.end(),[](Pixel p) noexcept {return p!=Pixel{};})) output.write_tile(static_cast<int>(tx),static_cast<int>(ty),tile);
    }
    if (consumed!=file_bytes || in.bad()) throw std::runtime_error("Native image trailing data or read failure");
}
} // namespace

// Embed a complete sparse V2 image with its exact byte length in a sequential container.
void write_native_sparse_record(const Image& image,std::ostream& out,std::stop_token stop) {
    cancellation(stop);
    const auto ids=image.stored_tiles();std::uint64_t bytes=24U;
    for (const auto id:ids) {
        cancellation(stop);
        const auto r=native_tile_rect(image,static_cast<int>(id%static_cast<unsigned>(image.columns())),static_cast<int>(id/static_cast<unsigned>(image.columns())));
        bytes+=8ULL+static_cast<std::uint64_t>(r.w)*static_cast<unsigned>(r.h)*8U;
    }
    write_u32(out,static_cast<std::uint32_t>(bytes));write_u32(out,static_cast<std::uint32_t>(bytes>>32U));
    out.write("BPSR16\r\n",8);write_u32(out,2U);write_u32(out,static_cast<unsigned>(image.width()));write_u32(out,static_cast<unsigned>(image.height()));
    write_sparse_native(image,out,ids,stop);cancellation(stop);
    if (!out) throw std::runtime_error("Native raster record write failed");
}
// Restore one length-delimited sparse record without consuming the next record.
std::unique_ptr<Image> read_native_sparse_record(std::istream& in,std::uint64_t& remaining,std::stop_token stop,std::size_t cache_mib) {
    cancellation(stop);
    if (remaining<32U) throw std::runtime_error("Truncated native raster record");
    const auto low=read_u32(in),high=read_u32(in);
    const auto bytes=(static_cast<std::uint64_t>(high)<<32U)|low;
    if (bytes<24U || bytes>remaining-8U) throw std::runtime_error("Invalid native raster record length");
    std::array<char,8> signature{};
    if (!in.read(signature.data(),8) || signature!=std::array<char,8>{'B','P','S','R','1','6','\r','\n'}) throw std::runtime_error("Unknown embedded native image header");
    const auto version=read_u32(in),w=read_u32(in),h=read_u32(in);
    if (version!=2U || !w || !h || w>max_dimension || h>max_dimension || static_cast<std::uint64_t>(w)*h>max_pixels)
        throw std::runtime_error("Unsupported embedded native dimensions/version");
    auto output=std::make_unique<Image>(static_cast<int>(w),static_cast<int>(h),cache_mib);
    read_sparse_native(*output,in,bytes,stop);cancellation(stop);remaining-=8U+bytes;return output;
}
// Save lossless RGBA16 samples in V1 or bounded sparse V2 without modifying the source.
void write_native(const Image& image,const std::filesystem::path& filename,std::stop_token stop,NativeLayout layout) {
    cancellation(stop);
    if (static_cast<unsigned>(layout)>static_cast<unsigned>(NativeLayout::Automatic)) throw std::invalid_argument("Invalid native image layout");
    const auto ids=layout==NativeLayout::LegacyDense?std::vector<std::uint64_t>{}:image.stored_tiles();
    const auto dense_size=20ULL+static_cast<std::uint64_t>(image.width())*static_cast<unsigned>(image.height())*8U;
    std::uint64_t sparse_size=24U;
    for (const auto id:ids) {
        cancellation(stop);const int tx=static_cast<int>(id%static_cast<unsigned>(image.columns())),ty=static_cast<int>(id/static_cast<unsigned>(image.columns()));
        const auto r=native_tile_rect(image,tx,ty);sparse_size+=8ULL+static_cast<std::uint64_t>(r.w)*static_cast<unsigned>(r.h)*8U;
    }
    const bool sparse=layout==NativeLayout::Sparse || (layout==NativeLayout::Automatic && sparse_size<dense_size);
    const auto directory=reserve_native_staging(filename);const auto temp=directory/"image.bpsr";
    try {
        std::ofstream out(temp,std::ios::binary|std::ios::trunc);
        if (!out) throw std::runtime_error("Cannot create temporary native image");
        out.write("BPSR16\r\n",8);write_u32(out,sparse?2U:1U);
        write_u32(out,static_cast<unsigned>(image.width()));write_u32(out,static_cast<unsigned>(image.height()));
        if (sparse) write_sparse_native(image,out,ids,stop);else write_dense_native(image,out,stop);
        cancellation(stop);out.close();if (!out) throw std::runtime_error("Finalizing native image failed");
        cancellation(stop);std::filesystem::rename(temp,filename);
        std::error_code ec;std::filesystem::remove(directory,ec);
    } catch (...) {
        std::error_code ec;std::filesystem::remove(temp,ec);std::filesystem::remove(directory,ec);throw;
    }
}
// Restore V1 or V2 with bounded staging and strict structural size checks.
std::unique_ptr<Image> read_native(const std::filesystem::path& filename,std::stop_token stop,std::size_t cache_mib) {
    cancellation(stop);std::ifstream in(filename,std::ios::binary);
    if (!in) throw std::runtime_error("Cannot open native image");
    const auto bytes=native_stream_size(in);std::array<char,8> signature{};
    if (!in.read(signature.data(),8) || signature!=std::array<char,8>{'B','P','S','R','1','6','\r','\n'}) throw std::runtime_error("Unknown native image header");
    const auto version=read_u32(in),w=read_u32(in),h=read_u32(in);
    if ((version!=1U && version!=2U) || !w || !h || w>max_dimension || h>max_dimension || static_cast<std::uint64_t>(w)*h>max_pixels)
        throw std::runtime_error("Unsupported native dimensions/version");
    auto output=std::make_unique<Image>(static_cast<int>(w),static_cast<int>(h),cache_mib);
    if (version==1U) read_dense_native(*output,in,bytes,stop);else {
        read_sparse_native(*output,in,bytes,stop);
        if (in.peek()!=std::char_traits<char>::eof() || in.bad()) throw std::runtime_error("Native image trailing data or read failure");
    }
    cancellation(stop);return output;
}
} // namespace bps
