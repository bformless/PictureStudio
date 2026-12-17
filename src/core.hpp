#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <span>
#include <stop_token>
#include <unordered_map>
#include <vector>

namespace bps {

// Represent one straight-alpha, 16-bit-per-channel RGBA sample (64 bpp).
struct Pixel {
    std::uint16_t r{}, g{}, b{}, a{};
    [[nodiscard]] bool operator==(const Pixel&) const noexcept = default;
};
static_assert(sizeof(Pixel) == 8);
constexpr int tile_size = 256;
constexpr std::size_t tile_count = static_cast<std::size_t>(tile_size) * tile_size;
constexpr int max_dimension = 100'000;
// Bound logical area independently of the decoded-tile cache.
constexpr std::uint64_t max_pixels = static_cast<std::uint64_t>(max_dimension) * max_dimension;
using Tile = std::vector<Pixel>;

struct Rect { int x{}, y{}, w{}, h{}; };
struct Preview { int width{}, height{}; std::vector<std::uint32_t> bgra; };

// Expand an eight-bit channel to a sixteen-bit channel without rounding bias.
[[nodiscard]] constexpr std::uint16_t expand8(std::uint8_t value) noexcept {
    return static_cast<std::uint16_t>(static_cast<unsigned>(value) * 257U);
}
// Return a fully initialized RGBA color from eight-bit channels.
[[nodiscard]] constexpr Pixel rgba8(std::uint8_t r, std::uint8_t g, std::uint8_t b,
                                    std::uint8_t a = 255) noexcept {
    return {expand8(r), expand8(g), expand8(b), expand8(a)};
}
// Convert a 16-bit component to an eight-bit component with nearest rounding.
[[nodiscard]] constexpr std::uint8_t reduce8(std::uint16_t value) noexcept {
    return static_cast<std::uint8_t>((static_cast<unsigned>(value) + 128U) / 257U);
}
// Alpha-composite a sample over a solid opaque background for an eight-bit preview.
[[nodiscard]] std::uint32_t display_bgra(Pixel sample, Pixel matte) noexcept;
// Clip a potentially overflowing rectangle into the image bounds.
[[nodiscard]] Rect intersect(Rect rectangle, int width, int height) noexcept;

// Store a sparse tiled raster with bounded RAM residency and disk-backed eviction.
class Image {
public:
    explicit Image(int width, int height, std::size_t cache_mib = 128);
    ~Image();
    Image(const Image&) = delete;
    Image& operator=(const Image&) = delete;
    [[nodiscard]] int width() const noexcept { return width_; }
    [[nodiscard]] int height() const noexcept { return height_; }
    [[nodiscard]] int columns() const noexcept { return (width_ + tile_size - 1) / tile_size; }
    [[nodiscard]] int rows() const noexcept { return (height_ + tile_size - 1) / tile_size; }
    [[nodiscard]] std::size_t cache_limit_bytes() const noexcept { return capacity_ * tile_count * sizeof(Pixel); }
    [[nodiscard]] std::size_t resident_tiles() const;
    void set_cache_mib(std::size_t value);
    // Snapshot sorted logical identifiers for stored tiles; caller quiesces writers during export.
    [[nodiscard]] std::vector<std::uint64_t> stored_tiles() const;
    // Copy a whole tile; absent tiles are transparent black.
    void read_tile(int tx, int ty, Tile& destination) const;
    // Commit a tile with strong exception safety for the caller-provided buffer.
    void write_tile(int tx, int ty, const Tile& source);
    // Copy one in-bounds row segment without per-pixel cache locking.
    void read_row(int y, int x, std::span<Pixel> destination) const;
    // Copy a boundary-clamped row for finite-kernel image processing.
    void read_clamped(int y, int x, std::span<Pixel> destination) const;
    // Access a single pixel, primarily for tests and interactive sampling.
    [[nodiscard]] Pixel at(int x, int y) const;
    void set(int x, int y, Pixel pixel);

private:
    struct Entry {
        std::unique_ptr<Tile> pixels;
        bool dirty = false;
        std::list<std::uint64_t>::iterator recent;
    };
    [[nodiscard]] std::uint64_t key(int tx, int ty) const;
    [[nodiscard]] Entry& obtain(std::uint64_t id) const;
    void evict() const;
    void initialize_disk() const;
    void read_disk(std::uint64_t position, Tile& destination) const;
    void write_disk(std::uint64_t position, const Tile& source) const;

    int width_{};
    int height_{};
    std::size_t capacity_{};
    mutable std::mutex mutex_;
    mutable std::unordered_map<std::uint64_t, Entry> resident_;
    mutable std::list<std::uint64_t> lru_;
    mutable std::unordered_map<std::uint64_t, std::uint64_t> positions_;
    mutable std::uint64_t next_position_{};
    mutable std::filesystem::path temp_path_;
    mutable std::fstream disk_;
};

enum class Effect {
    Darken, Lighten, Grayscale, Sepia, Saturate, Desaturate, Contrast,
    Brightness, Soften, StrongSoften, GaussianBlur, Sharpen, StrongSharpen
};
struct Parameter { int minimum{}, maximum{}, initial{}; };
[[nodiscard]] Parameter parameter(Effect effect) noexcept;
[[nodiscard]] const char* effect_name(Effect effect) noexcept;

// Process a quiescent source image without modifying it, restricting changes to a selection.
// Progress callbacks are serialized, increasing, and finish at 100 on success.
[[nodiscard]] std::unique_ptr<Image> adjust(const Image& source, Effect effect, int amount,
                                            Rect selection = {}, unsigned workers = 0,
                                            std::stop_token stop = {},
                                            const std::function<void(unsigned)>& progress = {});
// Replace matching RGB samples in a quiescent source, including virtual zero when it matches.
[[nodiscard]] std::unique_ptr<Image> change_background(const Image& source, Pixel sample,
                                                       Pixel replacement, int tolerance,
                                                       Rect selection = {}, std::stop_token stop = {});
// Resample a quiescent source using premultiplied-alpha bilinear interpolation.
// Progress callbacks are serialized, increasing, and finish at 100 on success.
[[nodiscard]] std::unique_ptr<Image> resize(const Image& source, int width, int height,
                                           std::stop_token stop = {},
                                           const std::function<void(unsigned)>& progress = {});
enum class Transform { FlipHorizontal, FlipVertical, RotateLeft, RotateRight };
// Mirror or rotate exact RGBA16 codes; caller quiesces source writers.
[[nodiscard]] std::unique_ptr<Image> transform(const Image& source, Transform operation,
                                              std::stop_token stop = {});
// Extract the requested intersection exactly; caller quiesces source writers.
[[nodiscard]] std::unique_ptr<Image> crop(const Image& source, Rect area, std::stop_token stop = {});

// Build an RGBA8 viewport preview with a fixed maximum side length, without full-frame RAM.
[[nodiscard]] Preview make_preview(const Image& image, int max_side = 1536, std::stop_token stop = {});

// Choose a compatible dense stream, sparse tile records, or the smaller guaranteed layout.
enum class NativeLayout { LegacyDense, Sparse, Automatic };
// Write a lossless RGBA16 raster with bounded staging; requires an unmodified source during export.
void write_native(const Image& image, const std::filesystem::path& filename, std::stop_token stop = {},
                  NativeLayout layout = NativeLayout::Automatic);
// Write a length-prefixed sparse V2 plane to a sequential container.
void write_native_sparse_record(const Image& image,std::ostream& out,std::stop_token stop={});
// Read a bounded sparse record and decrement the enclosing byte budget on success.
[[nodiscard]] std::unique_ptr<Image> read_native_sparse_record(std::istream& in,std::uint64_t& remaining,
    std::stop_token stop={},std::size_t cache_mib=128);
// Read exactly the native RGBA16 file format; reject corrupt and truncated inputs.
[[nodiscard]] std::unique_ptr<Image> read_native(const std::filesystem::path& filename,
                                                 std::stop_token stop = {}, std::size_t cache_mib = 128);
} // namespace bps
