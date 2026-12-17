#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <list>
#include <memory>
#include <stop_token>
#include <functional>
#include <unordered_map>
#include <vector>

namespace cs {

// Accept exactly representable half-percentage points; reject NaN and infinity.
[[nodiscard]] constexpr bool valid_half_percent(double value,double minimum=0.0) noexcept {
    return value>=0.0 && value>=minimum && value<=100.0 && value*2.0==static_cast<unsigned>(value*2.0);
}

using Pixel = std::uint32_t; // ARGB numeric layout, independent of host byte order.
inline constexpr std::size_t bytes_per_mib = 1024U * 1024U;
inline constexpr std::size_t max_fixed_cache_mib = 2048U;
inline constexpr int tile_side = 256;
inline constexpr std::size_t tile_pixels = tile_side * tile_side;
inline constexpr int max_dimension = 100'000;
// Bound logical area independently of the resident tile cache.
inline constexpr std::uint64_t max_pixels = static_cast<std::uint64_t>(max_dimension) * max_dimension;

// Validate square and rectangular canvases without overflowing 32-bit intermediates.
[[nodiscard]] constexpr bool valid_image_dimensions(int width, int height) noexcept {
    return width > 0 && height > 0 && width <= max_dimension && height <= max_dimension &&
           static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(height) <= max_pixels;
}

struct Point { int x{}, y{}; };
struct Rect { int x{}, y{}, w{}, h{}; };

// Return a packed straight-alpha ARGB pixel.
[[nodiscard]] constexpr Pixel rgba(unsigned r, unsigned g, unsigned b, unsigned a = 255) noexcept {
    return ((a & 255U) << 24U) | ((r & 255U) << 16U) | ((g & 255U) << 8U) | (b & 255U);
}

// Return a source-over blend in straight-alpha ARGB, rounded to 8 bits.
[[nodiscard]] Pixel source_over(Pixel source, Pixel destination) noexcept;

using Tile = std::array<Pixel, tile_pixels>;

enum class CacheBudgetMode : std::uint8_t { Fixed, HalfAvailable, HalfAvailableReserved };

// Describe a decoded-tile cache allowance, not a process-wide RAM limit.
struct CacheBudgetPolicy {
    CacheBudgetMode mode = CacheBudgetMode::Fixed;
    std::size_t fixed_mib = 256;
};

// Resolve a bounded tile cache allowance from available RAM; reserved mode leaves 1 GiB unused.
[[nodiscard]] std::size_t resolve_tile_budget_bytes(CacheBudgetPolicy policy,
                                                    std::uint64_t available_physical_bytes = 0);


// Own a sparse, disk-spillable raster with bounded decoded tile residency.
class TiledImage {
public:
    explicit TiledImage(int width, int height, std::size_t cache_tiles = 256);
    ~TiledImage();
    TiledImage(const TiledImage&) = delete;
    TiledImage& operator=(const TiledImage&) = delete;
    TiledImage(TiledImage&&) noexcept;
    TiledImage& operator=(TiledImage&&) noexcept;

    [[nodiscard]] int width() const noexcept { return width_; }
    [[nodiscard]] int height() const noexcept { return height_; }
    [[nodiscard]] int tile_columns() const noexcept { return tile_columns_; }
    [[nodiscard]] int tile_rows() const noexcept { return (height_ + tile_side - 1) / tile_side; }
    [[nodiscard]] bool contains(int x, int y) const noexcept;
    [[nodiscard]] Pixel pixel(int x, int y);
    void set_pixel(int x, int y, Pixel value);
    // Overwrite a checked half-open row span with one tile lookup per segment.
    void fill_row(int y, int first_x, int end_x, Pixel value);
    [[nodiscard]] const Tile& tile(int tile_x, int tile_y);
    // Query only tiles containing written content, without faulting the disk-backed cache.
    [[nodiscard]] bool has_written_tile(int tile_x, int tile_y) const noexcept;
    void write_tile(int tile_x, int tile_y, const Tile& pixels);
    // Release a checked tile from RAM and logical disk backing, preserving LRU invariants.
    void discard_tile(int tile_x, int tile_y);
    [[nodiscard]] std::vector<Point> written_tiles() const;
    [[nodiscard]] std::size_t resident_tile_count() const noexcept { return cache_.size(); }
    [[nodiscard]] std::size_t resident_byte_limit() const noexcept { return capacity_ * sizeof(Tile); }
    // Report allocated disk records, including reusable vacancies, for storage diagnostics.
    [[nodiscard]] std::uint64_t backing_slot_count() const noexcept { return next_slot_; }
    // Restrict decoded tiles to the whole-tile portion of a byte allowance.
    void set_cache_byte_limit(std::size_t bytes);
    // Flush older dirty tiles in an exclusive worker without shrinking the active allowance.
    void prepare_history_storage(std::stop_token stop = {});
    // Retain the legacy API with a fixed maximum of 2 GiB.
    void set_cache_megabytes(std::size_t megabytes);

private:
    struct DiskStore;
    struct Resident {
        Tile pixels{};
        bool dirty = false;
        std::list<std::size_t>::iterator recent;
    };

    int width_;
    int height_;
    int tile_columns_;
    std::size_t capacity_;
    std::list<std::size_t> usage_;
    std::unordered_map<std::size_t, Resident> cache_;
    std::unordered_map<std::size_t, std::uint64_t> slots_;
    std::vector<std::uint64_t> free_slots_;
    std::uint64_t next_slot_ = 0;
    std::unique_ptr<DiskStore> store_;

    // Materialize a tile, evicting the least recently used tile when necessary.
    Resident& access(std::size_t tile_id, bool full_overwrite = false);
    // Persist and remove the oldest tile while preserving stored image content.
    void evict_one();
    // Translate validated tile coordinates to a stable dense identifier.
    [[nodiscard]] std::size_t key(int tile_x, int tile_y) const;
};

// Create an empty raster with the dimensions and cache allowance of another raster.
[[nodiscard]] TiledImage empty_raster_like(const TiledImage& source);

struct TileDelta {
    int tile_x{};
    int tile_y{};
    Tile before{};
    Tile after{};
};

// Store reversible raster edits within an explicit bounded memory budget.
class EditHistory {
public:
    explicit EditHistory(std::size_t byte_limit = 96ULL * 1024 * 1024);
    // Start one logically atomic raster edit.
    void begin();
    // Capture each affected tile before its first modification.
    void touch(TiledImage& image, int x, int y);
    // Commit edited tile states and report whether undo is available.
    [[nodiscard]] bool commit(TiledImage& image);
    // Drop the unfinished edit, without reverting its image pixels.
    void abandon() noexcept;
    // Cancel an edit that has not altered the source, retaining earlier undo history.
    void cancel_unapplied() noexcept;
    // Restore the previous transaction if available.
    [[nodiscard]] bool undo(TiledImage& image);
    // Reapply a previously undone transaction.
    [[nodiscard]] bool redo(TiledImage& image);
    // Discard saved transactions, e.g. after a dimension change.
    void clear() noexcept;
    [[nodiscard]] bool can_undo() const noexcept { return !undos_.empty(); }
    [[nodiscard]] bool can_redo() const noexcept { return !redos_.empty(); }
    [[nodiscard]] bool last_commit_changed() const noexcept { return last_commit_changed_; }
    [[nodiscard]] bool last_commit_evicted() const noexcept { return last_commit_evicted_; }
    // Remove invalidated local redo transactions after a document-wide edit.
    void discard_redo() noexcept { redos_.clear(); }
    [[nodiscard]] bool active() const noexcept { return editing_; }
    [[nodiscard]] bool truncated() const noexcept { return truncated_; }

private:
    using Edit = std::vector<TileDelta>;
    std::vector<Edit> undos_;
    std::vector<Edit> redos_;
    Edit pending_;
    std::unordered_map<std::size_t, std::size_t> touched_;
    std::size_t byte_limit_;
    bool editing_ = false;
    bool truncated_ = false;
    bool last_commit_changed_ = false;
    bool last_commit_evicted_ = false;

    // Keep the newer history within the memory limit.
    [[nodiscard]] bool trim();
};

// Apply raster tools while registering reversible changes.
class PixelSelection;
class Painter {
public:
    // Borrow the optional immutable canvas selection for the complete stroke.
    Painter(TiledImage& image, EditHistory& history, const PixelSelection* mask=nullptr) : image_(image), history_(history), mask_(mask) {}
    // Verify that a gesture writes to its intended raster owner.
    [[nodiscard]] bool targets(const TiledImage& image) const noexcept {return &image_==&image;}
    // Set one pixel, blending its alpha unless erase is requested.
    void dot(int x, int y, Pixel color, bool erase = false);
    // Interpolate toward a replacement pixel, optionally retaining destination alpha.
    void replace(int x, int y, Pixel color, unsigned strength, bool preserve_alpha = false);
    // Paint a filled circular brush stamp with a bounded radius.
    void brush(int x, int y, int diameter, Pixel color, bool erase = false);
    // Connect two points using a continuous brush stroke.
    void line(Point a, Point b, int diameter, Pixel color, bool erase = false);
    // Paint a rectangle, optionally filled.
    void rectangle(Rect rect, int diameter, Pixel color, bool filled = false);
    // Paint an ellipse, optionally filled.
    void ellipse(Rect rect, int diameter, Pixel color, bool filled = false);

private:
    TiledImage& image_;
    EditHistory& history_;
    const PixelSelection* mask_;
};

// Return the clipped intersection with the image coordinate system.
[[nodiscard]] Rect clip_rect(Rect rectangle, int width, int height) noexcept;
// Copy a rectangle into an independent tiled document.
[[nodiscard]] TiledImage crop_raster(TiledImage& source, Rect rectangle,
                                      std::stop_token stop = {});
// Stable UI indices; all filters support enlargement and reduction.
enum class ResizeMethod { Bilinear, Bicubic, Lanczos3, Nearest, Area, Hamming };
inline constexpr int resize_method_count=6;

// The legacy bounded detail enhancement applies only to cubic/Lanczos enlargement.
[[nodiscard]] constexpr bool resize_detail_supported(ResizeMethod method,int sw,int sh,int dw,int dh) noexcept {
    return (method==ResizeMethod::Bicubic || method==ResizeMethod::Lanczos3) && dw>=sw && dh>=sh;
}

// Describe bounded sharpening and worker settings for the standalone resize operation.
struct ResizeSettings {
    ResizeMethod method = ResizeMethod::Bilinear;
    double detail = 0;  // 0..100; cubic/Lanczos enlargement only; bounded local extrema.
    unsigned workers = 0; // 0 = auto (up to 8); 1..16 = explicit upper bound.
};

// Resize with an optional high-quality separable filter and bounded tile parallelism.
[[nodiscard]] TiledImage resize_quality(TiledImage& source, int new_width, int new_height,
                                       ResizeSettings settings = {}, std::stop_token stop = {},
                                       const std::function<void(unsigned)>& progress = {});

// Resize with bilinear filtering of premultiplied channels to avoid alpha halos.
[[nodiscard]] TiledImage resize_bilinear(TiledImage& source, int new_width, int new_height,
                                          std::stop_token stop = {},
                                          const std::function<void(unsigned)>& progress = {});
// Mirror an image along its horizontal or vertical axis.
[[nodiscard]] TiledImage mirror(TiledImage& source, bool horizontal,
                                 std::stop_token stop = {});
// Select an exact sample permutation without interpolation.
enum class QuarterTurn { Clockwise, Counterclockwise, HalfTurn };
// Rotate stored samples by an orthogonal angle, including RGB under zero alpha.
[[nodiscard]] TiledImage rotate_orthogonal(TiledImage& source,QuarterTurn turn,std::stop_token stop={});
// Rotate by a positive 90-degree clockwise turn.
[[nodiscard]] TiledImage rotate_clockwise(TiledImage& source,
                                           std::stop_token stop = {});

} // namespace cs
