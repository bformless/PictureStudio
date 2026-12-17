#include "raster.hpp"
#include "selection_mask.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <thread>
#include <exception>
#include <random>
#include <span>
#include <vector>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

namespace cs {
namespace {

// Extract one straight-alpha component without assuming machine byte order.
[[nodiscard]] constexpr unsigned component(Pixel p, unsigned shift) noexcept {
    return (p >> shift) & 255U;
}

// Clamp a floating-point channel to the representable byte interval.
[[nodiscard]] unsigned byte_round(double value) noexcept {
    return static_cast<unsigned>(std::clamp(std::lround(value), 0L, 255L));
}

// Atomically reserve a hard-to-guess scratch directory without trusting preexisting paths.
[[nodiscard]] std::filesystem::path scratch_directory() {
    static std::atomic<std::uint64_t> counter{0};
    const auto root = std::filesystem::temp_directory_path();
    std::random_device random;
    for (int attempt = 0; attempt < 32; ++attempt) {
        const std::uint64_t first = (static_cast<std::uint64_t>(random()) << 32U) | random();
        const std::uint64_t second = (static_cast<std::uint64_t>(random()) << 32U) | random();
        const std::uint64_t serial = counter.fetch_add(1, std::memory_order_relaxed);
        const auto directory = root / ("bpstudio_" + std::to_string(first) + "_" +
                                       std::to_string(second) + "_" + std::to_string(serial));
        std::error_code status;
        if (std::filesystem::create_directory(directory, status)) {
            std::error_code permissions_error;
            std::filesystem::permissions(directory, std::filesystem::perms::owner_all,
                                         std::filesystem::perm_options::replace, permissions_error);
            return directory;
        }
        if (status && status != std::errc::file_exists)
            throw std::filesystem::filesystem_error("Cannot create scratch directory", directory, status);
    }
    throw std::runtime_error("Cannot reserve temporary image storage");
}

// Reject unbounded outline walks and coordinates outside the signed point domain.
void validate_outline(Rect rect) {
    const std::int64_t far_x = static_cast<std::int64_t>(rect.x) + rect.w - 1;
    const std::int64_t far_y = static_cast<std::int64_t>(rect.y) + rect.h - 1;
    if (rect.w > 2 * max_dimension || rect.h > 2 * max_dimension ||
        far_x > std::numeric_limits<int>::max() || far_y > std::numeric_limits<int>::max())
        throw std::length_error("Raster outline exceeds supported coordinate range");
}

// Copy a source scanline in tile-sized runs instead of repeated map lookups per pixel.
void read_row_segment(TiledImage& source, int x, int y, std::span<Pixel> output) {
    if (x < 0 || x > source.width() || y < 0 || y >= source.height() ||
        output.size() > static_cast<std::size_t>(source.width() - x)) {
        throw std::out_of_range("Source scanline outside image");
    }
    std::size_t done = 0;
    const int tile_y = y / tile_side;
    const auto row = static_cast<std::size_t>(y % tile_side) * tile_side;
    while (done < output.size()) {
        const int source_x = x + static_cast<int>(done);
        const int column = source_x / tile_side;
        const auto local_x = static_cast<std::size_t>(source_x % tile_side);
        const auto count = std::min(output.size() - done, static_cast<std::size_t>(tile_side) - local_x);
        if (!source.has_written_tile(column, tile_y)) {
            std::fill_n(output.data() + done, count, Pixel{});
        } else {
            const Tile& tile = source.tile(column, tile_y);
            std::copy_n(tile.data() + row + local_x, count, output.data() + done);
        }
        done += count;
    }
}

// Bilinearly interpolate straight-alpha pixels through premultiplied channels.
[[nodiscard]] Pixel interpolate(Pixel p00, Pixel p10, Pixel p01, Pixel p11, double fx, double fy) noexcept {
    const double w[4] = {(1.0 - fx) * (1.0 - fy), fx * (1.0 - fy), (1.0 - fx) * fy, fx * fy};
    const Pixel p[4] = {p00, p10, p01, p11};
    double alpha = 0.0, red = 0.0, green = 0.0, blue = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double a = component(p[i], 24) * w[i];
        alpha += a;
        red += component(p[i], 16) * a;
        green += component(p[i], 8) * a;
        blue += component(p[i], 0) * a;
    }
    if (fx == 0.0 && fy == 0.0) return p00;
    if (alpha <= 0.0) return 0;
    return rgba(byte_round(red / alpha), byte_round(green / alpha), byte_round(blue / alpha), byte_round(alpha));
}

} // namespace

// Blend unassociated source and destination colors using integer source-over arithmetic.
Pixel source_over(Pixel source, Pixel destination) noexcept {
    const unsigned sa = component(source, 24), da = component(destination, 24);
    if (sa == 255U) return source;
    if (sa == 0U) return destination;
    // A transparent destination contributes no color or opacity to the result.
    if (da == 0U) return source;
    const unsigned retained = (da * (255U - sa) + 127U) / 255U;
    // Source alpha is nonzero, so the compositing denominator cannot vanish.
    const unsigned out_a = sa + retained;
    const auto channel = [&](unsigned shift) -> unsigned {
        const unsigned numerator = component(source, shift) * sa + component(destination, shift) * retained;
        return (numerator + out_a / 2U) / out_a;
    };
    return rgba(channel(16), channel(8), channel(0), out_a);
}

// Own the scratch storage and remove it on all normal lifetime exits.
struct TiledImage::DiskStore {
    std::filesystem::path directory;
    std::filesystem::path path;
    std::fstream file;

    // Reserve a private backing location and open a writable binary stream.
    DiskStore() : directory(scratch_directory()), path(directory / "tiles.bin") {
        file.open(path, std::ios::in | std::ios::out | std::ios::binary | std::ios::trunc);
        if (!file) {
            std::error_code ignored;
            std::filesystem::remove_all(directory, ignored);
            throw std::runtime_error("Cannot open temporary tile backing file");
        }
    }
    // Close the scratch file and best-effort remove its containing directory.
    ~DiskStore() {
        file.close();
        std::error_code ignored;
        std::filesystem::remove_all(directory, ignored);
    }
};

// Validate logical dimensions before allocating any image data.
TiledImage::TiledImage(int width, int height, std::size_t cache_tiles)
    : width_(width), height_(height), tile_columns_(0), capacity_(0) {
    if (!valid_image_dimensions(width, height) || cache_tiles == 0U)
        throw std::invalid_argument("Image dimensions or cache size are not supported");
    tile_columns_ = (width + tile_side - 1) / tile_side;
    const auto total = static_cast<std::size_t>(tile_columns_) *
                       static_cast<std::size_t>(tile_rows());
    // Avoid an overflowing byte allowance even for a hostile SIZE_MAX tile request.
    constexpr std::size_t byte_safe_tiles = std::numeric_limits<std::size_t>::max() / sizeof(Tile);
    if (byte_safe_tiles == 0U) throw std::invalid_argument("Tile size exceeds address space");
    capacity_ = std::min({cache_tiles, total, byte_safe_tiles});
}

TiledImage::~TiledImage() = default;
TiledImage::TiledImage(TiledImage&&) noexcept = default;
TiledImage& TiledImage::operator=(TiledImage&&) noexcept = default;

// Preserve a source raster's resident-tile allowance in an independent blank image.
TiledImage empty_raster_like(const TiledImage& source) {
    return TiledImage(source.width(), source.height(),
        std::max<std::size_t>(1U, source.resident_byte_limit() / sizeof(Tile)));
}

// Resolve fixed or half-available budgets without querying platform state.
std::size_t resolve_tile_budget_bytes(CacheBudgetPolicy policy, std::uint64_t available_physical_bytes) {
    if (policy.mode == CacheBudgetMode::Fixed) {
        if (policy.fixed_mib < 16U || policy.fixed_mib > max_fixed_cache_mib)
            throw std::invalid_argument("Fixed cache budget must be between 16 and 2048 MiB");
        return policy.fixed_mib * bytes_per_mib;
    }
    if (policy.mode != CacheBudgetMode::HalfAvailable &&
        policy.mode != CacheBudgetMode::HalfAvailableReserved)
        throw std::invalid_argument("Unsupported memory budget policy");
    constexpr std::uint64_t reserve = 1024ULL * bytes_per_mib;
    const auto half = available_physical_bytes / 2U;
    // Preserve at least one GiB of currently available physical memory when requested.
    const auto reserved = policy.mode == CacheBudgetMode::HalfAvailableReserved ?
        (available_physical_bytes > reserve ? available_physical_bytes - reserve : 0U) : half;
    const auto allowance = (std::min)(half, reserved);
    if (allowance < sizeof(Tile))
        throw std::invalid_argument("Insufficient available RAM to retain a 1 GiB reserve");
    constexpr std::uint64_t maximum = static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max());
    const auto bounded = (std::min)(allowance, maximum);
    return static_cast<std::size_t>(bounded) / sizeof(Tile) * sizeof(Tile);
}

// Shrink or grow the LRU allowance without eagerly allocating any pixel memory.
void TiledImage::set_cache_byte_limit(std::size_t bytes) {
    if (bytes < sizeof(Tile)) throw std::invalid_argument("Tile cache requires at least one tile");
    const auto total_tiles = static_cast<std::size_t>(tile_columns_) * static_cast<std::size_t>(tile_rows());
    const auto new_capacity = (std::min)(bytes / sizeof(Tile), total_tiles);
    while (cache_.size() > new_capacity) evict_one();
    capacity_ = new_capacity;
}

// Reduce resident history preparation to one tile while retaining the configured allowance.
void TiledImage::prepare_history_storage(std::stop_token stop) {
    if (stop.stop_requested()) throw std::runtime_error("History preparation cancelled");
    while (cache_.size()>1U) {
        if (stop.stop_requested()) throw std::runtime_error("History preparation cancelled");
        evict_one();
    }
}

// Keep legacy MiB controls checked while allowing a 2048 MiB fixed budget.
void TiledImage::set_cache_megabytes(std::size_t megabytes) {
    set_cache_byte_limit(resolve_tile_budget_bytes({CacheBudgetMode::Fixed, megabytes}));
}

// Test a signed coordinate before using it as an array offset.
bool TiledImage::contains(int x, int y) const noexcept {
    return x >= 0 && y >= 0 && x < width_ && y < height_;
}

// Address a valid tile or raise a checked exception for invalid indices.
std::size_t TiledImage::key(int tile_x, int tile_y) const {
    if (tile_x < 0 || tile_x >= tile_columns_ || tile_y < 0 || tile_y >= tile_rows()) {
        throw std::out_of_range("Tile coordinates outside image");
    }
    return static_cast<std::size_t>(tile_y) * static_cast<std::size_t>(tile_columns_) + static_cast<std::size_t>(tile_x);
}

// Write an evicted tile to its fixed backing record.
void TiledImage::evict_one() {
    const std::size_t id = usage_.back();
    auto found = cache_.find(id);
    if (found == cache_.end()) throw std::logic_error("Invalid tile-cache index");
    if (found->second.dirty) {
        if (!store_) store_ = std::make_unique<DiskStore>();
        const auto existing = slots_.find(id);
        const bool new_slot = existing == slots_.end();
        const bool reuse_slot = new_slot && !free_slots_.empty();
        const std::uint64_t slot = new_slot ? (reuse_slot ? free_slots_.back() : next_slot_) : existing->second;
        constexpr std::uint64_t length = sizeof(Tile);
        if (slot > static_cast<std::uint64_t>(std::numeric_limits<std::streamoff>::max()) / length)
            throw std::overflow_error("Scratch-file offset overflow");
        store_->file.clear();
        store_->file.seekp(static_cast<std::streamoff>(slot * length), std::ios::beg);
        store_->file.write(reinterpret_cast<const char*>(found->second.pixels.data()), sizeof(Tile));
        if (!store_->file) throw std::runtime_error("Cannot write temporary tile data (disk full?)");
        // Publish a previously absent slot only after a successful backing write.
        // If allocation fails the dirty resident remains present for a later retry.
        if (new_slot) {
            slots_.try_emplace(id, slot);
            // Consume a vacancy only after its replacement record was committed.
            if (reuse_slot) free_slots_.pop_back();
            else ++next_slot_;
        }
    }
    usage_.pop_back();
    cache_.erase(found);
}

// Fetch a tile from bounded RAM or reconstruct it from its backing record.
TiledImage::Resident& TiledImage::access(std::size_t tile_id, bool full_overwrite) {
    auto found = cache_.find(tile_id);
    if (found != cache_.end()) {
        usage_.splice(usage_.begin(), usage_, found->second.recent);
        return found->second;
    }
    if (cache_.size() >= capacity_) evict_one();
    usage_.push_front(tile_id);
    bool resident_inserted = false;
    try {
        auto [created, inserted] = cache_.try_emplace(tile_id);
        if (!inserted) throw std::logic_error("Duplicate cache tile");
        resident_inserted = true;
        created->second.recent = usage_.begin();
        if (const auto slot = slots_.find(tile_id); !full_overwrite && slot != slots_.end()) {
            if (!store_) throw std::logic_error("Missing tile backing file");
            store_->file.clear();
            store_->file.seekg(static_cast<std::streamoff>(slot->second * sizeof(Tile)), std::ios::beg);
            store_->file.read(reinterpret_cast<char*>(created->second.pixels.data()), sizeof(Tile));
            if (!store_->file) throw std::runtime_error("Cannot read temporary tile data");
        }
        return created->second;
    } catch (...) {
        // Roll back BOTH indexes even if the backing read or a future initialization step fails.
        // Otherwise the cache can retain a resident with a dangling LRU-list iterator.
        if (resident_inserted) cache_.erase(tile_id);
        usage_.pop_front();
        throw;
    }
}

// Read a transparent pixel for locations outside the logical image.
Pixel TiledImage::pixel(int x, int y) {
    if (!contains(x, y)) return 0;
    const std::size_t id = key(x / tile_side, y / tile_side);
    // Transparent unallocated regions remain sparse even after billions of reads.
    if (!cache_.contains(id) && !slots_.contains(id)) return 0;
    const auto& entry = access(id);
    return entry.pixels[static_cast<std::size_t>(y % tile_side) * tile_side + static_cast<std::size_t>(x % tile_side)];
}

// Overwrite a checked image pixel, marking only its tile dirty.
void TiledImage::set_pixel(int x, int y, Pixel value) {
    if (!contains(x, y)) return;
    const std::size_t id = key(x / tile_side, y / tile_side);
    if (value == 0U && !cache_.contains(id) && !slots_.contains(id)) return;
    auto& entry = access(id);
    const auto index = static_cast<std::size_t>(y % tile_side) * tile_side + static_cast<std::size_t>(x % tile_side);
    if (entry.pixels[index] != value) {
        entry.pixels[index] = value;
        entry.dirty = true;
    }
}

// Overwrite one horizontal run without per-pixel hash lookups or temporary buffers.
void TiledImage::fill_row(int y, int first_x, int end_x, Pixel value) {
    if (y < 0 || y >= height_ || first_x < 0 || end_x > width_ || first_x >= end_x)
        throw std::out_of_range("Invalid raster fill row");
    const int ty = y / tile_side;
    const std::size_t row = static_cast<std::size_t>(y % tile_side) * tile_side;
    for (int x = first_x; x < end_x;) {
        const int local_x = x % tile_side;
        const int span = std::min(tile_side - local_x, end_x - x);
        const auto id = key(x / tile_side, ty);
        if (value != 0U || cache_.contains(id) || slots_.contains(id)) {
            auto& resident = access(id);
            std::fill_n(resident.pixels.data() + row + static_cast<std::size_t>(local_x),
                        static_cast<std::size_t>(span), value);
            resident.dirty = true;
        }
        x += span;
    }
}

// Expose read-only tile storage until a later mutating cache access.
const Tile& TiledImage::tile(int tile_x, int tile_y) {
    const std::size_t id = key(tile_x, tile_y);
    if (!cache_.contains(id) && !slots_.contains(id)) {
        static const Tile blank{};
        return blank;
    }
    return access(id).pixels;
}

// Check sparse residency without touching the mutable LRU or disk backing.
bool TiledImage::has_written_tile(int tile_x, int tile_y) const noexcept {
    if (tile_x < 0 || tile_x >= tile_columns_ || tile_y < 0 || tile_y >= tile_rows()) return false;
    const std::size_t id = static_cast<std::size_t>(tile_y) * static_cast<std::size_t>(tile_columns_) +
                           static_cast<std::size_t>(tile_x);
    if (slots_.contains(id)) return true;
    const auto found = cache_.find(id);
    return found != cache_.end() && found->second.dirty;
}

// Replace a complete padded tile, including transparent edge padding.
void TiledImage::write_tile(int tile_x, int tile_y, const Tile& pixels) {
    const std::size_t id = key(tile_x, tile_y);
    std::unique_ptr<Tile> stable_source;
    // A borrowed tile may be the LRU victim of the destination allocation.
    if (cache_.size() >= capacity_ && !cache_.contains(id)) {
        const auto victim = cache_.find(usage_.back());
        if (victim == cache_.end()) throw std::logic_error("Invalid tile-cache index");
        if (std::addressof(victim->second.pixels) == std::addressof(pixels))
            stable_source = std::make_unique<Tile>(pixels);
    }
    auto& entry = access(id, true);
    entry.pixels = stable_source ? *stable_source : pixels;
    entry.dirty = true;
}

// Forget a tile without materializing its pixels; obsolete scratch-file slots remain reusable only by a new image.
void TiledImage::discard_tile(int tile_x, int tile_y) {
    const std::size_t id = key(tile_x, tile_y);
    const auto slot = slots_.find(id);
    if (slot != slots_.end()) {
        // Retain the complete tile on allocation failure, including dirty pixels.
        free_slots_.push_back(slot->second);
    }
    const auto resident = cache_.find(id);
    if (resident != cache_.end()) {
        usage_.erase(resident->second.recent);
        cache_.erase(resident);
    }
    if (slot != slots_.end()) slots_.erase(slot);
}

// Return tiles modified in memory or persisted to disk, without scanning empty image space.
std::vector<Point> TiledImage::written_tiles() const {
    std::vector<std::size_t> identifiers;
    identifiers.reserve(slots_.size() + cache_.size());
    for (const auto& [id, slot] : slots_) { (void)slot; identifiers.push_back(id); }
    for (const auto& [id, resident] : cache_) {
        if (resident.dirty && !slots_.contains(id)) identifiers.push_back(id);
    }
    // Each logical tile now has exactly one ID, including dirty disk-backed residents.
    std::sort(identifiers.begin(), identifiers.end());
    std::vector<Point> result;
    result.reserve(identifiers.size());
    for (const auto id : identifiers) {
        result.push_back({static_cast<int>(id % static_cast<std::size_t>(tile_columns_)),
                          static_cast<int>(id / static_cast<std::size_t>(tile_columns_))});
    }
    return result;
}

// Set an undo budget while keeping empty history inexpensive.
EditHistory::EditHistory(std::size_t byte_limit) : byte_limit_(byte_limit) {}

// Start a transaction after validating no nested raster transaction exists.
void EditHistory::begin() {
    if (editing_) throw std::logic_error("Nested paint edit");
    pending_.clear();
    touched_.clear();
    truncated_ = false;
    last_commit_changed_ = false;
    last_commit_evicted_ = false;
    editing_ = true;
}

// Remember a tile's unchanged before-state once within the per-edit budget.
void EditHistory::touch(TiledImage& image, int x, int y) {
    if (!editing_ || !image.contains(x, y) || truncated_) return;
    const int tx = x / tile_side, ty = y / tile_side;
    const auto id = static_cast<std::size_t>(ty) * static_cast<std::size_t>(image.tile_columns()) + static_cast<std::size_t>(tx);
    if (touched_.contains(id)) return;
    if ((pending_.size() + 1ULL) > byte_limit_ / sizeof(TileDelta)) {
        pending_.clear();
        touched_.clear();
        truncated_ = true;
        return;
    }
    pending_.emplace_back();
    auto& delta = pending_.back();
    delta.tile_x = tx;
    delta.tile_y = ty;
    delta.before = image.tile(tx, ty);
    touched_.emplace(id, pending_.size() - 1);
}

// Limit combined undo history and release stale redo versions after edits.
bool EditHistory::trim() {
    bool evicted = false;
    std::size_t count = 0;
    for (const auto& edit : undos_) count += edit.size();
    for (const auto& edit : redos_) count += edit.size();
    const std::size_t max_deltas = byte_limit_ / sizeof(TileDelta);
    while (count > max_deltas && !undos_.empty()) {
        count -= undos_.front().size();
        undos_.erase(undos_.begin());
        evicted = true;
    }
    while (count > max_deltas && !redos_.empty()) {
        count -= redos_.front().size();
        redos_.erase(redos_.begin());
        evicted = true;
    }
    return evicted;
}

// Finalize a raster edit only after every after-image can be read successfully.
bool EditHistory::commit(TiledImage& image) {
    if (!editing_) throw std::logic_error("EditHistory::commit without begin");
    if (truncated_) {
        editing_ = false;
        undos_.clear();
        redos_.clear();
        pending_.clear();
        touched_.clear();
        return false;
    }
    for (auto& delta : pending_) delta.after = image.tile(delta.tile_x, delta.tile_y);
    std::erase_if(pending_, [](const TileDelta& delta) { return delta.before == delta.after; });
    last_commit_changed_ = !pending_.empty();
    if (last_commit_changed_) {
        undos_.push_back(std::move(pending_));
        // A real edit invalidates redo; do not trim history against discarded deltas.
        redos_.clear();
        last_commit_evicted_ = trim();
    }
    // An unchanged edit must retain the redo branch intact.
    pending_.clear();
    touched_.clear();
    editing_ = false;
    return true;
}

// Forget a partially tracked transaction but retain the current raster state.
void EditHistory::abandon() noexcept {
    editing_ = false;
    pending_.clear();
    touched_.clear();
    truncated_ = false;
    clear();
}

// Forget an unapplied edit but preserve all previously committed transactions.
void EditHistory::cancel_unapplied() noexcept {
    editing_ = false;
    pending_.clear();
    touched_.clear();
    truncated_ = false;
    last_commit_changed_ = false;
    last_commit_evicted_ = false;
}

// Undo a raster transaction while retaining the log if a tile write fails.
bool EditHistory::undo(TiledImage& image) {
    if (editing_ || undos_.empty()) return false;
    redos_.emplace_back();
    const Edit& edit = undos_.back();
    std::size_t applied = 0;
    try {
        for (const auto& delta : edit) {
            image.write_tile(delta.tile_x, delta.tile_y, delta.before);
            ++applied;
        }
    } catch (...) {
        bool restored = true;
        for (std::size_t i = applied; i > 0U; --i) {
            try { image.write_tile(edit[i - 1U].tile_x, edit[i - 1U].tile_y, edit[i - 1U].after); }
            catch (...) { restored = false; }
        }
        redos_.pop_back();
        if (!restored) {
            clear();
            throw std::runtime_error("Raster undo failed and rollback was incomplete");
        }
        throw;
    }
    redos_.back() = std::move(undos_.back());
    undos_.pop_back();
    return true;
}

// Redo a raster transaction with the same bounded rollback protection.
bool EditHistory::redo(TiledImage& image) {
    if (editing_ || redos_.empty()) return false;
    undos_.emplace_back();
    const Edit& edit = redos_.back();
    std::size_t applied = 0;
    try {
        for (const auto& delta : edit) {
            image.write_tile(delta.tile_x, delta.tile_y, delta.after);
            ++applied;
        }
    } catch (...) {
        bool restored = true;
        for (std::size_t i = applied; i > 0U; --i) {
            try { image.write_tile(edit[i - 1U].tile_x, edit[i - 1U].tile_y, edit[i - 1U].before); }
            catch (...) { restored = false; }
        }
        undos_.pop_back();
        if (!restored) {
            clear();
            throw std::runtime_error("Raster redo failed and rollback was incomplete");
        }
        throw;
    }
    undos_.back() = std::move(redos_.back());
    redos_.pop_back();
    return true;
}

// Clear all saved history and release its held storage.
void EditHistory::clear() noexcept {
    undos_.clear();
    redos_.clear();
    pending_.clear();
    touched_.clear();
    editing_ = false;
    truncated_ = false;
    last_commit_changed_ = false;
    last_commit_evicted_ = false;
}

// Composite a colored pixel or erase it, recording only changed tiles.
void Painter::dot(int x, int y, Pixel color, bool erase) {
    if (!image_.contains(x, y)) return;
    const unsigned coverage=mask_?mask_->at(x,y):255U;
    if (!coverage) return;
    const Pixel old = image_.pixel(x, y);
    const Pixel updated = masked_mix(old,erase ? 0 : source_over(color,old),coverage);
    if (old == updated) return;
    history_.touch(image_, x, y);
    image_.set_pixel(x, y, updated);
}

// Replace rather than composite; respect fractional selections and preserve hidden-pixel policy.
void Painter::replace(int x, int y, Pixel color, unsigned strength, bool preserve_alpha) {
    if (!strength || !image_.contains(x,y)) return;
    const unsigned coverage=(std::min(strength,255U)*(mask_?mask_->at(x,y):255U)+127U)/255U;
    if (!coverage) return;
    const Pixel old=image_.pixel(x,y);
    if (preserve_alpha) {
        if (!(old>>24U)) return;
        color=(old&0xff000000U)|(color&0x00ffffffU);
    }
    const Pixel updated=masked_mix(old,color,coverage);
    if (old==updated) return;
    history_.touch(image_,x,y);
    image_.set_pixel(x,y,updated);
}

// Stamp a circular pixel brush, safely clipped to the image bounds.
void Painter::brush(int x, int y, int diameter, Pixel color, bool erase) {
    diameter = std::clamp(diameter, 1, 256);
    const int lower = (diameter - 1) / 2, upper = diameter / 2;
    const double radius_sq = 0.25 * diameter * diameter;
    // Widen before signed arithmetic so extreme input coordinates cannot overflow.
    const std::int64_t last_y = static_cast<std::int64_t>(image_.height()) - 1;
    const std::int64_t last_x = static_cast<std::int64_t>(image_.width()) - 1;
    const int y0 = static_cast<int>((std::max)(std::int64_t{0}, static_cast<std::int64_t>(y) - lower));
    const int y1 = static_cast<int>((std::min)(last_y, static_cast<std::int64_t>(y) + upper));
    const int x0 = static_cast<int>((std::max)(std::int64_t{0}, static_cast<std::int64_t>(x) - lower));
    const int x1 = static_cast<int>((std::min)(last_x, static_cast<std::int64_t>(x) + upper));
    for (int py = y0; py <= y1; ++py) {
        for (int px = x0; px <= x1; ++px) {
            const double dx = static_cast<double>(px) - static_cast<double>(x) - (upper - lower) * 0.5;
            const double dy = static_cast<double>(py) - static_cast<double>(y) - (upper - lower) * 0.5;
            if (dx * dx + dy * dy <= std::max(0.25, radius_sq)) dot(px, py, color, erase);
        }
    }
}

// Rasterize a line through both endpoints using a bounded Bresenham walk.
void Painter::line(Point a, Point b, int diameter, Pixel color, bool erase) {
    const std::int64_t dx = std::abs(static_cast<std::int64_t>(b.x) - a.x);
    const std::int64_t dy = std::abs(static_cast<std::int64_t>(b.y) - a.y);
    // Reject maliciously huge line walks without narrowing either endpoint.
    if (dx > 2LL * max_dimension || dy > 2LL * max_dimension)
        throw std::length_error("Raster line exceeds supported coordinate range");
    const int sx = (a.x < b.x) ? 1 : -1, sy = (a.y < b.y) ? 1 : -1;
    std::int64_t error = dx - dy;
    while (true) {
        brush(a.x, a.y, diameter, color, erase);
        if (a.x == b.x && a.y == b.y) break;
        const std::int64_t twice = error * 2;
        if (twice > -dy) { error -= dy; a.x += sx; }
        if (twice < dx) { error += dx; a.y += sy; }
    }
}

// Intersect potentially out-of-bounds rectangles using wide intermediates.
Rect clip_rect(Rect rectangle, int width, int height) noexcept {
    const auto x0 = std::clamp<std::int64_t>(rectangle.x, 0, width);
    const auto y0 = std::clamp<std::int64_t>(rectangle.y, 0, height);
    const auto x1 = std::clamp<std::int64_t>(static_cast<std::int64_t>(rectangle.x) + rectangle.w, 0, width);
    const auto y1 = std::clamp<std::int64_t>(static_cast<std::int64_t>(rectangle.y) + rectangle.h, 0, height);
    return {static_cast<int>(x0), static_cast<int>(y0), static_cast<int>(std::max<std::int64_t>(0, x1 - x0)),
            static_cast<int>(std::max<std::int64_t>(0, y1 - y0))};
}

// Paint a clipped filled rectangle or outline with the selected brush width.
void Painter::rectangle(Rect rect, int diameter, Pixel color, bool filled) {
    if (rect.w <= 0 || rect.h <= 0) return;
    const auto x1 = static_cast<std::int64_t>(rect.x) + rect.w - 1;
    const auto y1 = static_cast<std::int64_t>(rect.y) + rect.h - 1;
    if (filled) {
        auto clipped = clip_rect(rect, image_.width(), image_.height());
        if (mask_) clipped=intersect_mask_rect(clipped,mask_->bounds());
        if (clipped.w == 0 || clipped.h == 0 || (color >> 24U) == 0U) return;
        // Preserve inexpensive per-pixel edits for small stamps and short strips.
        if (clipped.w < 48 || clipped.h < 48 ||
            static_cast<std::uint64_t>(clipped.w) * static_cast<std::uint64_t>(clipped.h) < tile_pixels / 2U) {
            for (int y = clipped.y; y < clipped.y + clipped.h; ++y)
                for (int x = clipped.x; x < clipped.x + clipped.w; ++x) dot(x, y, color);
            return;
        }
        // Process each tile once; an unchanged region must not consume undo history.
        auto scratch = std::make_unique<Tile>();
        const int final_x = clipped.x + clipped.w;
        const int final_y = clipped.y + clipped.h;
        for (int ty = clipped.y / tile_side; ty <= (final_y - 1) / tile_side; ++ty) {
            const int first_y = std::max(clipped.y, ty * tile_side);
            const int last_y = std::min(final_y, (ty + 1) * tile_side);
            for (int tx = clipped.x / tile_side; tx <= (final_x - 1) / tile_side; ++tx) {
                const auto* coverage=mask_ && !mask_->rectangular()?mask_->coverage_tile(tx,ty):nullptr;
                if (mask_ && !mask_->rectangular() && !coverage) continue;
                const int first_x = std::max(clipped.x, tx * tile_side);
                const int last_x = std::min(final_x, (tx + 1) * tile_side);
                if (image_.has_written_tile(tx, ty)) *scratch = image_.tile(tx, ty);
                else scratch->fill(0U);
                bool changed = false;
                for (int py = first_y; py < last_y; ++py) {
                    Pixel* const row = scratch->data() +
                        static_cast<std::size_t>(py % tile_side) * tile_side +
                        static_cast<std::size_t>(first_x % tile_side);
                    const auto length = static_cast<std::size_t>(last_x - first_x);
                    if (coverage) {
                        const auto offset=static_cast<std::size_t>(py%tile_side)*tile_side+static_cast<std::size_t>(first_x%tile_side);
                        for (std::size_t px=0;px<length;++px) {
                            const Pixel value=masked_mix(row[px],source_over(color,row[px]),(*coverage)[offset+px]);
                            changed|=value!=row[px];row[px]=value;
                        }
                    } else if ((color >> 24U) == 255U) {
                        // Detect unchanged rows without recording undo snapshots.
                        changed |= std::any_of(row, row + length,
                            [color](Pixel pixel) { return pixel != color; });
                        std::fill_n(row, length, color);
                    } else {
                        for (std::size_t px = 0; px < length; ++px) {
                            const Pixel value = source_over(color, row[px]);
                            changed |= value != row[px];
                            row[px] = value;
                        }
                    }
                }
                if (changed) {
                    // Snapshot the original tile before a cache write can evict it.
                    history_.touch(image_, first_x, first_y);
                    image_.write_tile(tx, ty, *scratch);
                }
            }
        }
    } else {
        validate_outline(rect);
        const Point tl{rect.x, rect.y}, tr{static_cast<int>(x1), rect.y};
        const Point bl{rect.x, static_cast<int>(y1)}, br{static_cast<int>(x1), static_cast<int>(y1)};
        line(tl, tr, diameter, color);
        line(tr, br, diameter, color);
        line(br, bl, diameter, color);
        line(bl, tl, diameter, color);
    }
}

// Rasterize filled ellipses by tile while preserving the original pixel-center predicate.
void Painter::ellipse(Rect rect, int diameter, Pixel color, bool filled) {
    if (rect.w <= 0 || rect.h <= 0) return;
    if (!filled) validate_outline(rect);
    const double cx = rect.x + (rect.w - 1) * 0.5;
    const double cy = rect.y + (rect.h - 1) * 0.5;
    const double rx = std::max(0.5, (rect.w - 1) * 0.5);
    const double ry = std::max(0.5, (rect.h - 1) * 0.5);
    if (filled) {
        // A zero-alpha source never changes a raster pixel or its undo history.
        if ((color >> 24U) == 0U) return;
        Rect clipped = clip_rect(rect, image_.width(), image_.height());
        if (mask_) clipped=intersect_mask_rect(clipped,mask_->bounds());
        if (clipped.w == 0 || clipped.h == 0) return;
        // Tiny shapes remain cheaper with the existing per-pixel paint path.
        if (clipped.w < 48 || clipped.h < 48 ||
            static_cast<std::uint64_t>(clipped.w) * static_cast<std::uint64_t>(clipped.h) < tile_pixels / 2U) {
            for (int y = clipped.y; y < clipped.y + clipped.h; ++y) {
                const double yn = (y - cy) / ry;
                for (int x = clipped.x; x < clipped.x + clipped.w; ++x) {
                    const double xn = (x - cx) / rx;
                    if (xn * xn + yn * yn <= 1.0) dot(x, y, color);
                }
            }
            return;
        }
        // One reusable tile avoids per-pixel LRU lookups and bounds checks.
        auto scratch = std::make_unique<Tile>();
        const int final_x = clipped.x + clipped.w;
        const int final_y = clipped.y + clipped.h;
        const bool opaque = (color >> 24U) == 255U;
        for (int ty = clipped.y / tile_side; ty <= (final_y - 1) / tile_side; ++ty) {
            const int first_y = std::max(clipped.y, ty * tile_side);
            const int last_y = std::min(final_y, (ty + 1) * tile_side);
            for (int tx = clipped.x / tile_side; tx <= (final_x - 1) / tile_side; ++tx) {
                const auto* coverage=mask_ && !mask_->rectangular()?mask_->coverage_tile(tx,ty):nullptr;
                if (mask_ && !mask_->rectangular() && !coverage) continue;
                const int first_x = std::max(clipped.x, tx * tile_side);
                const int last_x = std::min(final_x, (tx + 1) * tile_side);
                if (image_.has_written_tile(tx, ty)) *scratch = image_.tile(tx, ty);
                else scratch->fill(0U);
                bool changed = false;
                for (int y = first_y; y < last_y; ++y) {
                    const double yn = (y - cy) / ry;
                    if (yn * yn > 1.0) continue;
                    const std::size_t row = static_cast<std::size_t>(y % tile_side) * tile_side;
                    for (int x = first_x; x < last_x; ++x) {
                        const double xn = (x - cx) / rx;
                        if (xn * xn + yn * yn > 1.0) continue;
                        Pixel& destination = (*scratch)[row + static_cast<std::size_t>(x % tile_side)];
                        const Pixel candidate = opaque ? color : source_over(color,destination);
                        const Pixel result=coverage?masked_mix(destination,candidate,(*coverage)[row+static_cast<std::size_t>(x%tile_side)]):candidate;
                        changed |= result != destination;
                        destination = result;
                    }
                }
                if (changed) {
                    // The history snapshot precedes any destination cache eviction.
                    history_.touch(image_, first_x, first_y);
                    image_.write_tile(tx, ty, *scratch);
                }
            }
        }
    } else {
        constexpr double pi = 3.14159265358979323846;
        const auto steps = static_cast<int>(std::clamp(std::ceil(2.0 * pi * std::max(rx, ry) * 2.0), 24.0, 1'000'000.0));
        Point last{static_cast<int>(std::lround(cx + rx)), static_cast<int>(std::lround(cy))};
        for (int s = 1; s <= steps; ++s) {
            const double a = (2.0 * pi * s) / steps;
            const Point next{static_cast<int>(std::lround(cx + rx * std::cos(a))),
                             static_cast<int>(std::lround(cy + ry * std::sin(a)))};
            line(last, next, diameter, color);
            last = next;
        }
    }
}

// Copy a bounded source rectangle without retaining the source document.
TiledImage crop_raster(TiledImage& source, Rect rectangle, std::stop_token stop) {
    if (stop.stop_requested()) throw std::runtime_error("Crop cancelled");
    const auto rect = clip_rect(rectangle, source.width(), source.height());
    if (rect.w <= 0 || rect.h <= 0) throw std::invalid_argument("Crop selection is empty");
    TiledImage result(rect.w, rect.h);
    result.set_cache_byte_limit(source.resident_byte_limit());
    const bool tile_aligned = rect.x % tile_side == 0 && rect.y % tile_side == 0;
    // Each occupied source tile contributes to at most four destination tiles.
    std::vector<std::size_t> ids;
    const auto written=source.written_tiles();
    ids.reserve(written.size()*4U);
    const auto columns=static_cast<std::size_t>(result.tile_columns());
    for (const Point t:written) {
        if (stop.stop_requested()) throw std::runtime_error("Crop cancelled");
        const int ox=t.x*tile_side,oy=t.y*tile_side;
        const int l=std::max(ox,rect.x),r=std::min({ox+tile_side,rect.x+rect.w,source.width()});
        const int top=std::max(oy,rect.y),bottom=std::min({oy+tile_side,rect.y+rect.h,source.height()});
        if (l>=r || top>=bottom) continue;
        for (int ty=(top-rect.y)/tile_side;ty<=(bottom-1-rect.y)/tile_side;++ty)
            for (int tx=(l-rect.x)/tile_side;tx<=(r-1-rect.x)/tile_side;++tx)
                ids.push_back(static_cast<std::size_t>(ty)*columns+static_cast<std::size_t>(tx));
    }
    std::sort(ids.begin(),ids.end());
    ids.erase(std::unique(ids.begin(),ids.end()),ids.end());
    // Borrow one source tile at a time, copying complete row spans before the next fault.
    std::unique_ptr<Tile> scratch;
    for (const auto id:ids) {
        if (stop.stop_requested()) throw std::runtime_error("Crop cancelled");
        const int tx=static_cast<int>(id%columns),ty=static_cast<int>(id/columns);
        const int x=rect.x+tx*tile_side,y=rect.y+ty*tile_side;
        const int right=std::min(x+tile_side,rect.x+rect.w),bottom=std::min(y+tile_side,rect.y+rect.h);
        if (tile_aligned && right-x==tile_side && bottom-y==tile_side) {
            result.write_tile(tx,ty,source.tile(x/tile_side,y/tile_side));
            continue;
        }
        if (!scratch) scratch=std::make_unique<Tile>();
        scratch->fill(0);
        for (int sy=y/tile_side;sy<=(bottom-1)/tile_side;++sy)
            for (int sx=x/tile_side;sx<=(right-1)/tile_side;++sx) {
                if (!source.has_written_tile(sx,sy)) continue;
                const int ox=sx*tile_side,oy=sy*tile_side;
                const int l=std::max(x,ox),r=std::min(right,ox+tile_side);
                const auto& input=source.tile(sx,sy);
                for (int row=std::max(y,oy);row<std::min(bottom,oy+tile_side);++row)
                    std::copy_n(input.data()+static_cast<std::size_t>(row-oy)*tile_side+static_cast<std::size_t>(l-ox),r-l,
                        scratch->data()+static_cast<std::size_t>(row-y)*tile_side+static_cast<std::size_t>(l-x));
            }
        result.write_tile(tx,ty,*scratch);
    }
    return result;
}

// Collect unique, sorted destination tiles touched by mapped source rectangles.
template <class MapBounds>
[[nodiscard]] std::vector<Point> occupied_destination_tiles(TiledImage& source,
                                                            int destination_columns,
                                                            MapBounds map_bounds) {
    std::vector<std::size_t> ids;
    const auto written = source.written_tiles();
    ids.reserve(written.size() * 4U);
    for (const Point tile : written) {
        const int sx = tile.x * tile_side;
        const int sy = tile.y * tile_side;
        const int ex = std::min(sx + tile_side, source.width()) - 1;
        const int ey = std::min(sy + tile_side, source.height()) - 1;
        const auto [left, top, right, bottom] = map_bounds(sx, sy, ex, ey);
        for (int ty = top / tile_side; ty <= bottom / tile_side; ++ty)
            for (int tx = left / tile_side; tx <= right / tile_side; ++tx)
                ids.push_back(static_cast<std::size_t>(ty) * static_cast<std::size_t>(destination_columns) +
                              static_cast<std::size_t>(tx));
    }
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    std::vector<Point> tiles;
    tiles.reserve(ids.size());
    for (const auto id : ids)
        tiles.push_back({static_cast<int>(id % static_cast<std::size_t>(destination_columns)),
                         static_cast<int>(id / static_cast<std::size_t>(destination_columns))});
    return tiles;
}

// Resample pixel centers with edge clamping and alpha-correct bilinear weights.
TiledImage resize_bilinear(TiledImage& source, int new_width, int new_height,
                           std::stop_token stop, const std::function<void(unsigned)>& progress) {
    TiledImage result(new_width, new_height);
    result.set_cache_byte_limit(source.resident_byte_limit());
    const double scale_x = static_cast<double>(source.width()) / new_width;
    const double scale_y = static_cast<double>(source.height()) / new_height;
    // Only destination tiles whose bilinear footprints intersect written source tiles can change.
    const auto tiles = occupied_destination_tiles(source, result.tile_columns(),
        [&](int x0, int y0, int x1, int y1) {
            const auto bound = [](double value, int upper) -> int {
                return static_cast<int>(std::clamp(value, 0.0, static_cast<double>(upper - 1)));
            };
            const int left = bound(std::floor((static_cast<double>(x0) - 2.0) / scale_x) - 2.0, new_width);
            const int top = bound(std::floor((static_cast<double>(y0) - 2.0) / scale_y) - 2.0, new_height);
            const int right = bound(std::ceil((static_cast<double>(x1) + 2.0) / scale_x) + 2.0, new_width);
            const int bottom = bound(std::ceil((static_cast<double>(y1) + 2.0) / scale_y) + 2.0, new_height);
            return std::array<int, 4>{left, top, right, bottom};
        });
    auto scratch = std::make_unique<Tile>();
    struct HorizontalSample { int x0{}; double fx{}; };
    std::array<HorizontalSample, tile_side> horizontal{};
    std::array<Pixel, tile_side + 1> upper_row{};
    std::array<Pixel, tile_side + 1> lower_row{};
    const bool contiguous_source = scale_x <= 1.0;
    for (std::size_t i = 0; i < tiles.size(); ++i) {
        if (stop.stop_requested()) throw std::runtime_error("Image resize cancelled");
        const int tx = tiles[i].x, ty = tiles[i].y;
        scratch->fill(0);
        bool occupied = false;
        const int valid_h = std::min(tile_side, new_height - ty * tile_side);
        const int valid_w = std::min(tile_side, new_width - tx * tile_side);
        // Source x coordinates are identical for all destination rows of this tile.
        for (int lx = 0; lx < valid_w; ++lx) {
            const int x = tx * tile_side + lx;
            const double sx = std::clamp((x + 0.5) * scale_x - 0.5, 0.0,
                                         static_cast<double>(source.width() - 1));
            horizontal[static_cast<std::size_t>(lx)] = {static_cast<int>(sx), sx - static_cast<int>(sx)};
        }
        const int first_x = horizontal.front().x0;
        const int last_x = std::min(horizontal[static_cast<std::size_t>(valid_w - 1)].x0 + 1,
                                    source.width() - 1);
        const std::size_t row_length = static_cast<std::size_t>(last_x - first_x + 1);
        for (int ly = 0; ly < valid_h; ++ly) {
            const int y = ty * tile_side + ly;
            const double sy = std::clamp((y + 0.5) * scale_y - 0.5, 0.0,
                                         static_cast<double>(source.height() - 1));
            const int y0 = static_cast<int>(sy), y1 = std::min(y0 + 1, source.height() - 1);
            const double fy = sy - y0;
            if (contiguous_source) {
                // Only adjacent source samples are needed for upscaling: <= 257 pixels per row.
                read_row_segment(source, first_x, y0, std::span<Pixel>(upper_row.data(), row_length));
                if (y1 == y0) std::copy_n(upper_row.data(), row_length, lower_row.data());
                else read_row_segment(source, first_x, y1, std::span<Pixel>(lower_row.data(), row_length));
            }
            for (int lx = 0; lx < valid_w; ++lx) {
                const HorizontalSample& sample = horizontal[static_cast<std::size_t>(lx)];
                const int x1 = std::min(sample.x0 + 1, source.width() - 1);
                Pixel p = 0;
                if (contiguous_source) {
                    const auto left = static_cast<std::size_t>(sample.x0 - first_x);
                    const auto right = static_cast<std::size_t>(x1 - first_x);
                    p = interpolate(upper_row[left], upper_row[right], lower_row[left], lower_row[right],
                                    sample.fx, fy);
                } else {
                    // Large downscale strides are sparse: do not allocate a wide intermediate row.
                    p = interpolate(source.pixel(sample.x0, y0), source.pixel(x1, y0),
                                    source.pixel(sample.x0, y1), source.pixel(x1, y1), sample.fx, fy);
                }
                (*scratch)[static_cast<std::size_t>(ly) * tile_side + static_cast<std::size_t>(lx)] = p;
                occupied |= p != 0U;
            }
        }
        if (occupied) result.write_tile(tx, ty, *scratch);
        if (progress && (i % 16U == 0U || i + 1U == tiles.size()))
            progress(static_cast<unsigned>(static_cast<std::uint64_t>(i + 1U) * 100U / tiles.size()));
    }
    if (progress && tiles.empty()) progress(100U);
    return result;
}


// Use fixed-support kernels for upscaling; coordinates are image pixel centers.
namespace {

// Keep sampling plans bounded to six source samples on either axis.
struct AxisTaps {
    std::array<int, 6> indices{};
    std::array<double, 6> weights{};
    unsigned count = 0;
};

// Store intermediate premultiplied colors for a separable convolution.
struct Premultiplied {
    double a = 0.0;
    double r = 0.0;
    double g = 0.0;
    double b = 0.0;
};

// Evaluate a Catmull-Rom or Lanczos-3 reconstruction weight.
[[nodiscard]] double resize_kernel(double x, ResizeMethod method) noexcept {
    const double a = std::abs(x);
    if (method == ResizeMethod::Bicubic) {
        if (a < 1.0) return (1.5 * a - 2.5) * a * a + 1.0;
        if (a < 2.0) return ((-0.5 * a + 2.5) * a - 4.0) * a + 2.0;
        return 0.0;
    }
    if (a >= 3.0) return 0.0;
    if (a < 1.0e-12) return 1.0;
    const double pi_x = std::numbers::pi_v<double> * a;
    return (std::sin(pi_x) / pi_x) * (std::sin(pi_x / 3.0) / (pi_x / 3.0));
}

// Calculate clamped source taps, normalizing all edge-duplicated weights.
[[nodiscard]] AxisTaps resize_axis_taps(int destination, int source_length,
                                        int destination_length, ResizeMethod method) noexcept {
    const double scale = static_cast<double>(source_length) / static_cast<double>(destination_length);
    const double position = std::clamp((static_cast<double>(destination) + 0.5) * scale - 0.5,
                                        0.0, static_cast<double>(source_length - 1));
    const int center = static_cast<int>(std::floor(position));
    const int radius = method == ResizeMethod::Bicubic ? 2 : 3;
    AxisTaps taps;
    taps.count = static_cast<unsigned>(2 * radius);
    double total = 0.0;
    for (int k = 0; k < 2 * radius; ++k) {
        const int original = center - radius + 1 + k;
        const double weight = resize_kernel(position - static_cast<double>(original), method);
        taps.indices[static_cast<std::size_t>(k)] = std::clamp(original, 0, source_length - 1);
        taps.weights[static_cast<std::size_t>(k)] = weight;
        total += weight;
    }
    if (std::abs(total) > 1.0e-12) {
        for (unsigned k = 0; k < taps.count; ++k) taps.weights[k] /= total;
    }
    return taps;
}

// Convert a source ARGB pixel into premultiplied channels for signed filter weights.
[[nodiscard]] Premultiplied premultiply_resize(Pixel pixel) noexcept {
    const double alpha = static_cast<double>((pixel >> 24U) & 255U) / 255.0;
    return {alpha, static_cast<double>((pixel >> 16U) & 255U) * alpha,
            static_cast<double>((pixel >> 8U) & 255U) * alpha,
            static_cast<double>(pixel & 255U) * alpha};
}

// Apply the signed separable weights without converting to straight alpha prematurely.
void add_weighted(Premultiplied& total, const Premultiplied& value, double weight) noexcept {
    total.a += value.a * weight;
    total.r += value.r * weight;
    total.g += value.g * weight;
    total.b += value.b * weight;
}

// Keep all large staging areas on the heap and reuse them across output tiles.
struct ResizeScratch {
    std::vector<Pixel> source_patch;
    std::vector<Premultiplied> horizontal;
    std::vector<AxisTaps> x_taps;
    std::vector<AxisTaps> y_taps;
    std::unique_ptr<Tile> output = std::make_unique<Tile>();
    int patch_x = 0;
    int patch_y = 0;
    std::size_t patch_width = 0;
    int output_w = 0;
    int output_h = 0;
};

// Compute all fixed-support source coordinates before locking the tile cache.
void prepare_resize_plan(ResizeScratch& scratch, int tx, int ty,
                         int src_w, int src_h, int dst_w, int dst_h,
                         ResizeMethod method) {
    const int ox = tx * tile_side;
    const int oy = ty * tile_side;
    scratch.output_w = std::min(tile_side, dst_w - ox);
    scratch.output_h = std::min(tile_side, dst_h - oy);
    scratch.x_taps.resize(static_cast<std::size_t>(scratch.output_w));
    scratch.y_taps.resize(static_cast<std::size_t>(scratch.output_h));
    int left = src_w - 1, top = src_h - 1, right = 0, bottom = 0;
    for (int x = 0; x < scratch.output_w; ++x) {
        auto& taps = scratch.x_taps[static_cast<std::size_t>(x)];
        taps = resize_axis_taps(ox + x, src_w, dst_w, method);
        for (unsigned i = 0; i < taps.count; ++i) {
            left = std::min(left, taps.indices[i]);
            right = std::max(right, taps.indices[i]);
        }
    }
    for (int y = 0; y < scratch.output_h; ++y) {
        auto& taps = scratch.y_taps[static_cast<std::size_t>(y)];
        taps = resize_axis_taps(oy + y, src_h, dst_h, method);
        for (unsigned i = 0; i < taps.count; ++i) {
            top = std::min(top, taps.indices[i]);
            bottom = std::max(bottom, taps.indices[i]);
        }
    }
    scratch.patch_x = left;
    scratch.patch_y = top;
    scratch.patch_width = static_cast<std::size_t>(right - left + 1);
    const std::size_t patch_height = static_cast<std::size_t>(bottom - top + 1);
    scratch.source_patch.resize(scratch.patch_width * patch_height);
    scratch.horizontal.resize(static_cast<std::size_t>(scratch.output_w) * patch_height);
    scratch.output->fill(Pixel{0});
}

// Stage only the needed source rectangle while the mutable LRU is exclusively owned.
void stage_resize_source(TiledImage& source, ResizeScratch& scratch) {
    const std::size_t count = scratch.source_patch.size();
    const std::size_t rows = count / scratch.patch_width;
    for (std::size_t y = 0; y < rows; ++y) {
        const int source_y = scratch.patch_y + static_cast<int>(y);
        int source_x = scratch.patch_x;
        const int last = scratch.patch_x + static_cast<int>(scratch.patch_width);
        Pixel* row = scratch.source_patch.data() + y * scratch.patch_width;
        while (source_x < last) {
            const int column = source_x / tile_side;
            const int width = std::min(last - source_x, tile_side - source_x % tile_side);
            const Tile& tile = source.tile(column, source_y / tile_side);
            const Pixel* first = tile.data() +
                static_cast<std::size_t>(source_y % tile_side) * tile_side +
                static_cast<std::size_t>(source_x % tile_side);
            std::copy_n(first, static_cast<std::size_t>(width),
                        row + static_cast<std::size_t>(source_x - scratch.patch_x));
            source_x += width;
        }
    }
}

// Read a staged source pixel at an image-space coordinate.
[[nodiscard]] Pixel staged_pixel(const ResizeScratch& scratch, int x, int y) noexcept {
    return scratch.source_patch[static_cast<std::size_t>(y - scratch.patch_y) * scratch.patch_width +
                                static_cast<std::size_t>(x - scratch.patch_x)];
}

// Blend extra high-frequency contrast with a bilinear reference and clamp local extrema.
[[nodiscard]] Pixel finalize_quality_pixel(const ResizeScratch& scratch, Premultiplied total,
                                            int dx, int dy, int src_w, int src_h,
                                            int dst_w, int dst_h, double detail) noexcept {
    const double alpha = std::clamp(total.a, 0.0, 1.0);
    const unsigned opaque = byte_round(alpha * 255.0);
    if (opaque == 0U || !(total.a > 0.0)) return 0U;
    double red = total.r / total.a;
    double green = total.g / total.a;
    double blue = total.b / total.a;
    const double sx = std::clamp((static_cast<double>(dx) + 0.5) * src_w / dst_w - 0.5,
                                 0.0, static_cast<double>(src_w - 1));
    const double sy = std::clamp((static_cast<double>(dy) + 0.5) * src_h / dst_h - 0.5,
                                 0.0, static_cast<double>(src_h - 1));
    const int x0 = static_cast<int>(sx), y0 = static_cast<int>(sy);
    const int x1 = std::min(x0 + 1, src_w - 1), y1 = std::min(y0 + 1, src_h - 1);
    const std::array<Pixel, 4> nearest{staged_pixel(scratch, x0, y0),
                                        staged_pixel(scratch, x1, y0),
                                        staged_pixel(scratch, x0, y1),
                                        staged_pixel(scratch, x1, y1)};
    if (detail != 0U) {
        const Pixel reference = interpolate(nearest[0], nearest[1], nearest[2], nearest[3],
                                             sx - x0, sy - y0);
        const double gain = static_cast<double>(detail) / 100.0;
        red += (red - static_cast<double>((reference >> 16U) & 255U)) * gain;
        green += (green - static_cast<double>((reference >> 8U) & 255U)) * gain;
        blue += (blue - static_cast<double>(reference & 255U)) * gain;
    }
    // Limit negative-lobe ringing to actual nearby visible source-channel extrema.
    std::array<unsigned, 3> low{255U, 255U, 255U};
    std::array<unsigned, 3> high{};
    for (Pixel pixel : nearest) {
        if (((pixel >> 24U) & 255U) == 0U) continue;
        const std::array<unsigned, 3> rgb{(pixel >> 16U) & 255U, (pixel >> 8U) & 255U, pixel & 255U};
        for (std::size_t i = 0; i < 3U; ++i) {
            low[i] = std::min(low[i], rgb[i]);
            high[i] = std::max(high[i], rgb[i]);
        }
    }
    if (low[0] == 255U && high[0] == 0U && low[1] == 255U && high[1] == 0U &&
        low[2] == 255U && high[2] == 0U) return 0U;
    // A small bounded allowance avoids flattening legitimate interpolated curve maxima.
    for (std::size_t i = 0; i < 3U; ++i) {
        if (low[i] != high[i]) {
            low[i] = low[i] > 8U ? low[i] - 8U : 0U;
            high[i] = std::min(255U, high[i] + 8U);
        }
    }
    return rgba(byte_round(std::clamp(red, static_cast<double>(low[0]), static_cast<double>(high[0]))),
                byte_round(std::clamp(green, static_cast<double>(low[1]), static_cast<double>(high[1]))),
                byte_round(std::clamp(blue, static_cast<double>(low[2]), static_cast<double>(high[2]))), opaque);
}

// Filter one staged tile using horizontal reuse followed by vertical reconstruction.
[[nodiscard]] bool render_quality_tile(ResizeScratch& scratch, int tx, int ty,
                                       int src_w, int src_h, int dst_w, int dst_h,
                                       double detail, std::stop_token stop) {
    const std::size_t w = static_cast<std::size_t>(scratch.output_w);
    const std::size_t rows = scratch.source_patch.size() / scratch.patch_width;
    for (std::size_t y = 0; y < rows; ++y) {
        if (stop.stop_requested()) throw std::runtime_error("Image resize cancelled");
        const Pixel* pixels = scratch.source_patch.data() + y * scratch.patch_width;
        Premultiplied* horizontal = scratch.horizontal.data() + y * w;
        for (std::size_t x = 0; x < w; ++x) {
            Premultiplied accumulated{};
            const auto& taps = scratch.x_taps[x];
            for (unsigned k = 0; k < taps.count; ++k) {
                const Pixel pixel = pixels[static_cast<std::size_t>(taps.indices[k] - scratch.patch_x)];
                add_weighted(accumulated, premultiply_resize(pixel), taps.weights[k]);
            }
            horizontal[x] = accumulated;
        }
    }
    bool occupied = false;
    for (int y = 0; y < scratch.output_h; ++y) {
        if (stop.stop_requested()) throw std::runtime_error("Image resize cancelled");
        const auto& taps = scratch.y_taps[static_cast<std::size_t>(y)];
        for (int x = 0; x < scratch.output_w; ++x) {
            Premultiplied accumulated{};
            for (unsigned k = 0; k < taps.count; ++k) {
                const std::size_t offset = static_cast<std::size_t>(taps.indices[k] - scratch.patch_y) * w +
                                           static_cast<std::size_t>(x);
                add_weighted(accumulated, scratch.horizontal[offset], taps.weights[k]);
            }
            const Pixel output = finalize_quality_pixel(scratch, accumulated,
                tx * tile_side + x, ty * tile_side + y, src_w, src_h, dst_w, dst_h, detail);
            (*scratch.output)[static_cast<std::size_t>(y) * tile_side + static_cast<std::size_t>(x)] = output;
            occupied |= output != 0U;
        }
    }
    return occupied;
}

// Contiguous normalized source weights for one output coordinate.
struct StreamingTaps {
    int first=0;
    std::vector<double> weights;
    // Return the half-open end of the source interval.
    [[nodiscard]] int end() const noexcept { return first+static_cast<int>(weights.size()); }
};

// Evaluate the normalized triangular, Hamming-windowed sinc or existing cubic/sinc kernel.
[[nodiscard]] double streaming_kernel(double distance,ResizeMethod method) noexcept {
    const double a=std::abs(distance);
    if (method==ResizeMethod::Bilinear) return std::max(0.0,1.0-a);
    if (method==ResizeMethod::Hamming) {
        if (a>=1.0) return 0.0;
        if (a<1e-12) return 1.0;
        const double t=std::numbers::pi_v<double>*a;
        return std::sin(t)/t*(0.54+0.46*std::cos(t));
    }
    return resize_kernel(distance,method);
}

// Return the filter radius in source-sample units before antialias dilation.
[[nodiscard]] double streaming_radius(ResizeMethod method) noexcept {
    if (method==ResizeMethod::Lanczos3) return 3.0;
    if (method==ResizeMethod::Bicubic) return 2.0;
    return 1.0;
}

// Build exact area overlaps or a scale-adaptive kernel, truncated and normalized at image edges.
[[nodiscard]] StreamingTaps streaming_taps(int destination,int source_length,int destination_length,ResizeMethod method) {
    StreamingTaps taps;
    if (source_length==destination_length) {
        taps.first=destination; taps.weights.push_back(1.0); return taps;
    }
    if (method==ResizeMethod::Area) {
        const auto start=static_cast<std::int64_t>(destination)*source_length;
        const auto end=start+source_length;
        taps.first=static_cast<int>(start/destination_length);
        const int last=static_cast<int>((end-1)/destination_length);
        taps.weights.reserve(static_cast<std::size_t>(last-taps.first+1));
        for (int i=taps.first;i<=last;++i) {
            const auto left=static_cast<std::int64_t>(i)*destination_length;
            const auto overlap=std::min(end,left+destination_length)-std::max(start,left);
            taps.weights.push_back(static_cast<double>(overlap)/source_length);
        }
        return taps;
    }
    const double ratio=static_cast<double>(source_length)/destination_length;
    const double center=(destination+0.5)*ratio-0.5;
    const double dilation=std::max(1.0,ratio);
    const double support=streaming_radius(method)*dilation;
    taps.first=std::max(0,static_cast<int>(std::ceil(center-support)));
    const int last=std::min(source_length-1,static_cast<int>(std::floor(center+support)));
    taps.weights.reserve(static_cast<std::size_t>(last-taps.first+1));
    double sum=0.0;
    for (int i=taps.first;i<=last;++i) {
        const double weight=streaming_kernel((center-i)/dilation,method);
        taps.weights.push_back(weight); sum+=weight;
    }
    if (!(sum>1e-12)) throw std::runtime_error("Invalid normalized resize footprint");
    for (auto& weight:taps.weights) weight/=sum;
    return taps;
}

// Map a destination pixel center to the nearest source sample using integer arithmetic.
[[nodiscard]] int nearest_coordinate(int index,int source_length,int destination_length) noexcept {
    return static_cast<int>(((2*static_cast<std::int64_t>(index)+1)*source_length)/(2*static_cast<std::int64_t>(destination_length)));
}

// Quantize once after both filtering axes; suppress RGB where quantized coverage is zero.
[[nodiscard]] Pixel streaming_pixel(const Premultiplied& value) noexcept {
    const unsigned alpha=byte_round(std::clamp(value.a,0.0,1.0)*255.0);
    if (alpha==0U || !(value.a>0.0)) return 0;
    return rgba(byte_round(std::clamp(value.r/value.a,0.0,255.0)),
                byte_round(std::clamp(value.g/value.a,0.0,255.0)),
                byte_round(std::clamp(value.b/value.a,0.0,255.0)),alpha);
}

// Stream only intersecting source rows; bound working storage by one output tile and axis taps.
[[nodiscard]] TiledImage resize_streaming(TiledImage& source,int width,int height,ResizeMethod method,
    std::stop_token stop,const std::function<void(unsigned)>& progress) {
    TiledImage result(width,height); result.set_cache_byte_limit(source.resident_byte_limit());
    const double rx=static_cast<double>(source.width())/width,ry=static_cast<double>(source.height())/height;
    // Conservatively cover all destination centers whose dilated footprint reaches a written tile.
    const auto tiles=occupied_destination_tiles(source,result.tile_columns(),[&](int x0,int y0,int x1,int y1) {
        const double radius=streaming_radius(method);
        const double mx=radius*std::max(1.0,rx)+1.0,my=radius*std::max(1.0,ry)+1.0;
        // Clamp before integer conversion to preserve the destination coordinate domain.
        const auto bound=[](double x,int extent) { return static_cast<int>(std::clamp(x,0.0,static_cast<double>(extent-1))); };
        return std::array<int,4>{bound(std::floor((x0-mx)/rx-0.5),width),bound(std::floor((y0-my)/ry-0.5),height),
            bound(std::ceil((x1+mx)/rx-0.5),width),bound(std::ceil((y1+my)/ry-0.5),height)};
    });
    auto output=std::make_unique<Tile>();
    std::vector<StreamingTaps> xt,yt;
    std::vector<Pixel> row;
    std::vector<Premultiplied> horizontal,accumulated;
    for (std::size_t index=0;index<tiles.size();++index) {
        if (stop.stop_requested()) throw std::runtime_error("Image resize cancelled");
        const auto tile=tiles[index]; const int ox=tile.x*tile_side,oy=tile.y*tile_side;
        const int w=std::min(tile_side,width-ox),h=std::min(tile_side,height-oy);
        const auto stride=static_cast<std::size_t>(w);
        output->fill(0); bool occupied=false;
        if (method==ResizeMethod::Nearest) {
            std::vector<int> xs; xs.reserve(stride);
            for (int x=0;x<w;++x) xs.push_back(nearest_coordinate(ox+x,source.width(),width));
            for (int y=0;y<h;++y) {
                if (stop.stop_requested()) throw std::runtime_error("Image resize cancelled");
                const int sy=nearest_coordinate(oy+y,source.height(),height);
                for (int x=0;x<w;++x) {
                    const Pixel p=source.pixel(xs[static_cast<std::size_t>(x)],sy);
                    (*output)[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)]=p; occupied|=p!=0;
                }
            }
        } else {
            xt.clear();yt.clear();xt.reserve(stride);yt.reserve(static_cast<std::size_t>(h));
            for (int x=0;x<w;++x) xt.push_back(streaming_taps(ox+x,source.width(),width,method));
            for (int y=0;y<h;++y) yt.push_back(streaming_taps(oy+y,source.height(),height,method));
            const int left=xt.front().first,right=xt.back().end();
            row.resize(static_cast<std::size_t>(right-left));horizontal.resize(stride);
            accumulated.assign(stride*static_cast<std::size_t>(h),Premultiplied{});
            std::size_t first=0,last=0;
            for (int sy=yt.front().first;sy<yt.back().end();++sy) {
                if (stop.stop_requested()) throw std::runtime_error("Image resize cancelled");
                while (first<yt.size() && yt[first].end()<=sy) ++first;
                while (last<yt.size() && yt[last].first<=sy) ++last;
                if (first>=last) continue;
                // Skip a complete empty tile band before copying any source rows.
                bool written=false;
                for (int tx=left/tile_side;tx<=(right-1)/tile_side;++tx)
                    if (source.has_written_tile(tx,sy/tile_side)) { written=true; break; }
                if (!written) {
                    sy=std::min(yt.back().end(),(sy/tile_side+1)*tile_side)-1;
                    continue;
                }
                read_row_segment(source,left,sy,row);
                // An unwritten/transparent row contributes zero, even to signed kernels.
                if (std::none_of(row.begin(),row.end(),[](Pixel p) { return (p>>24U)!=0; })) continue;
                for (std::size_t x=0;x<stride;++x) {
                    Premultiplied total{};const auto& t=xt[x];
                    const auto offset=static_cast<std::size_t>(t.first-left);
                    for (std::size_t k=0;k<t.weights.size();++k) add_weighted(total,premultiply_resize(row[offset+k]),t.weights[k]);
                    horizontal[x]=total;
                }
                for (std::size_t y=first;y<last;++y) {
                    const auto& t=yt[y]; const double weight=t.weights[static_cast<std::size_t>(sy-t.first)];
                    for (std::size_t x=0;x<stride;++x) add_weighted(accumulated[y*stride+x],horizontal[x],weight);
                }
            }
            for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
                const Pixel p=streaming_pixel(accumulated[static_cast<std::size_t>(y)*stride+static_cast<std::size_t>(x)]);
                (*output)[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)]=p;occupied|=p!=0;
            }
        }
        if (occupied) result.write_tile(tile.x,tile.y,*output);
        if (progress && (index%16U==0U || index+1U==tiles.size()))
            progress(static_cast<unsigned>(static_cast<std::uint64_t>(index+1U)*100U/tiles.size()));
    }
    if (stop.stop_requested()) throw std::runtime_error("Image resize cancelled");
    if (progress && tiles.empty()) progress(100U);
    return result;
}

} // namespace

// Dispatch independent destination tiles to bounded workers without racing the source LRU.
TiledImage resize_quality(TiledImage& source, int new_width, int new_height,
                          ResizeSettings settings, std::stop_token stop,
                          const std::function<void(unsigned)>& progress) {
    if (!valid_image_dimensions(new_width, new_height))
        throw std::invalid_argument("Invalid requested resize dimensions");
    if (!valid_half_percent(settings.detail) || settings.workers > 16U ||
        (static_cast<int>(settings.method)<0 || static_cast<int>(settings.method)>=resize_method_count))
        throw std::invalid_argument("Invalid interpolation, detail or worker setting");
    if (stop.stop_requested()) throw std::runtime_error("Image resize cancelled");
    // An identity resize preserves all original bytes, including hidden RGB.
    if (source.width() == new_width && source.height() == new_height) {
        TiledImage result(new_width, new_height);
        result.set_cache_byte_limit(source.resident_byte_limit());
        const auto written = source.written_tiles();
        for (const auto tile : written) {
            if (stop.stop_requested()) throw std::runtime_error("Image resize cancelled");
            result.write_tile(tile.x, tile.y, source.tile(tile.x, tile.y));
        }
        if (progress) progress(100U);
        return result;
    }
    // Minification widens the chosen kernel; never silently substitute bilinear.
    if (new_width<source.width() || new_height<source.height() || settings.method==ResizeMethod::Nearest ||
        settings.method==ResizeMethod::Area || settings.method==ResizeMethod::Hamming)
        return resize_streaming(source,new_width,new_height,settings.method,stop,progress);
    if (settings.method==ResizeMethod::Bilinear) return resize_bilinear(source,new_width,new_height,stop,progress);
    TiledImage result(new_width,new_height);
    result.set_cache_byte_limit(source.resident_byte_limit());
    const double scale_x = static_cast<double>(source.width()) / new_width;
    const double scale_y = static_cast<double>(source.height()) / new_height;
    const int support = settings.method == ResizeMethod::Bicubic ? 2 : 3;
    const auto tiles = occupied_destination_tiles(source, result.tile_columns(),
        [&](int x0, int y0, int x1, int y1) {
            const auto bound = [](double value, int limit) -> int {
                return static_cast<int>(std::clamp(value, 0.0, static_cast<double>(limit - 1)));
            };
            const double margin = static_cast<double>(support + 1);
            return std::array<int, 4>{
                bound(std::floor((static_cast<double>(x0) - margin) / scale_x) - margin, new_width),
                bound(std::floor((static_cast<double>(y0) - margin) / scale_y) - margin, new_height),
                bound(std::ceil((static_cast<double>(x1) + margin) / scale_x) + margin, new_width),
                bound(std::ceil((static_cast<double>(y1) + margin) / scale_y) + margin, new_height)};
        });
    if (tiles.empty()) {
        if (progress) progress(100U);
        return result;
    }
    const unsigned concurrency = settings.workers == 0U ?
        std::min(8U, std::max(1U, std::thread::hardware_concurrency())) : settings.workers;
    const unsigned count = tiles.size() < 8U ? 1U :
        static_cast<unsigned>(std::min<std::size_t>(concurrency, tiles.size()));
    const std::size_t background_workers = count > 1U ?
        static_cast<std::size_t>(count - 1U) : 0U;
    std::atomic<std::size_t> index{0U};
    // Only the sink mutex guards completion and progress publication.
    std::size_t completed = 0U;
    unsigned last_progress = 0U;
    std::atomic<bool> failed{false};
    std::mutex source_mutex;
    std::mutex result_mutex;
    std::mutex error_mutex;
    std::exception_ptr failure;
    // Keep each worker's allocations private and publish complete tiles under the sink lock.
    auto worker = [&](std::stop_token) {
        try {
            ResizeScratch scratch;
            while (!failed.load(std::memory_order_relaxed) && !stop.stop_requested()) {
                const std::size_t tile_index = index.fetch_add(1U, std::memory_order_relaxed);
                if (tile_index >= tiles.size()) break;
                const Point tile = tiles[tile_index];
                prepare_resize_plan(scratch, tile.x, tile.y, source.width(), source.height(),
                                    new_width, new_height, settings.method);
                {
                    std::lock_guard guard(source_mutex);
                    stage_resize_source(source, scratch);
                }
                const bool occupied = render_quality_tile(scratch, tile.x, tile.y,
                    source.width(), source.height(), new_width, new_height, settings.detail, stop);
                {
                    std::lock_guard guard(result_mutex);
                    if (occupied) result.write_tile(tile.x, tile.y, *scratch.output);
                    ++completed;
                    if (progress) {
                        const unsigned percent = static_cast<unsigned>(
                            static_cast<std::uint64_t>(completed) * 100U / tiles.size());
                        // Keep percentages ordered and avoid redundant UI notifications.
                        if (percent > last_progress) {
                            last_progress = percent;
                            progress(percent);
                        }
                    }
                }
            }
        } catch (...) {
            std::lock_guard guard(error_mutex);
            if (!failure) failure = std::current_exception();
            failed.store(true, std::memory_order_relaxed);
        }
    };
    {
        std::vector<std::jthread> threads;
        threads.reserve(background_workers);
        for (unsigned i = 1; i < count; ++i) threads.emplace_back(worker);
        worker({});
    }
    if (failure) std::rethrow_exception(failure);
    if (stop.stop_requested()) throw std::runtime_error("Image resize cancelled");
    return result;
}

// Reflect only destination tiles reached by modified source pixels.
TiledImage mirror(TiledImage& source, bool horizontal, std::stop_token stop) {
    TiledImage result(source.width(), source.height());
    result.set_cache_byte_limit(source.resident_byte_limit());
    const auto tiles = occupied_destination_tiles(source, result.tile_columns(),
        [&](int x0, int y0, int x1, int y1) {
            return horizontal ?
                std::array<int, 4>{source.width() - 1 - x1, y0, source.width() - 1 - x0, y1} :
                std::array<int, 4>{x0, source.height() - 1 - y1, x1, source.height() - 1 - y0};
        });
    auto scratch = std::make_unique<Tile>();
    for (const Point tile : tiles) {
        if (stop.stop_requested()) throw std::runtime_error("Image mirror cancelled");
        scratch->fill(0);
        bool occupied = false;
        const int h = std::min(tile_side, result.height() - tile.y * tile_side);
        const int w = std::min(tile_side, result.width() - tile.x * tile_side);
        for (int ly = 0; ly < h; ++ly) {
            const int y = tile.y * tile_side + ly;
            for (int lx = 0; lx < w; ++lx) {
                const int x = tile.x * tile_side + lx;
                const Pixel value = source.pixel(horizontal ? source.width() - 1 - x : x,
                                                 horizontal ? y : source.height() - 1 - y);
                (*scratch)[static_cast<std::size_t>(ly) * tile_side + static_cast<std::size_t>(lx)] = value;
                occupied |= value != 0U;
            }
        }
        if (occupied) result.write_tile(tile.x, tile.y, *scratch);
    }
    return result;
}

// Rotate only destination tiles reached by modified source pixels.
TiledImage rotate_orthogonal(TiledImage& source,QuarterTurn turn,std::stop_token stop) {
    if (turn!=QuarterTurn::Clockwise && turn!=QuarterTurn::Counterclockwise && turn!=QuarterTurn::HalfTurn)
        throw std::invalid_argument("Invalid rotation");
    if (stop.stop_requested()) throw std::runtime_error("Image rotation cancelled");
    const int sw=source.width(),sh=source.height();
    const bool half=turn==QuarterTurn::HalfTurn;
    TiledImage result(half?sw:sh,half?sh:sw);
    result.set_cache_byte_limit(source.resident_byte_limit());
    // Map inclusive source tile corners to the exact destination bounding rectangle.
    const auto tiles = occupied_destination_tiles(source, result.tile_columns(),
        [=](int x0, int y0, int x1, int y1) {
            if (half) return std::array<int,4>{sw-1-x1,sh-1-y1,sw-1-x0,sh-1-y0};
            if (turn==QuarterTurn::Counterclockwise) return std::array<int,4>{y0,sw-1-x1,y1,sw-1-x0};
            return std::array<int,4>{sh-1-y1,x0,sh-1-y0,x1};
        });
    auto scratch = std::make_unique<Tile>();
    for (const Point tile : tiles) {
        if (stop.stop_requested()) throw std::runtime_error("Image rotation cancelled");
        scratch->fill(0);
        bool occupied = false;
        const int h = std::min(tile_side, result.height() - tile.y * tile_side);
        const int w = std::min(tile_side, result.width() - tile.x * tile_side);
        for (int ly = 0; ly < h; ++ly) {
            const int y = tile.y * tile_side + ly;
            for (int lx = 0; lx < w; ++lx) {
                const int x = tile.x * tile_side + lx;
                const Pixel value = half?source.pixel(sw-1-x,sh-1-y):
                    turn==QuarterTurn::Counterclockwise?source.pixel(sw-1-y,x):source.pixel(y,sh-1-x);
                (*scratch)[static_cast<std::size_t>(ly) * tile_side + static_cast<std::size_t>(lx)] = value;
                occupied |= value != 0U;
            }
        }
        if (occupied) result.write_tile(tile.x, tile.y, *scratch);
    }
    return result;
}

// Keep the existing clockwise entry point source-compatible.
TiledImage rotate_clockwise(TiledImage& source,std::stop_token stop) {
    return rotate_orthogonal(source,QuarterTurn::Clockwise,stop);
}

} // namespace cs
