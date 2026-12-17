#include "indexed_codec.hpp"

#include "pixel_io.hpp"
#include "color_mixer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <span>
#include <unordered_map>
#include <vector>

namespace cs {
namespace {

// Write unsigned little-endian values without depending on native byte order.
void write_u16(std::ostream& out, unsigned value) {
    out.put(static_cast<char>(value & 255U));
    out.put(static_cast<char>((value >> 8U) & 255U));
}

// Write four portable bytes as a 32-bit unsigned field.
void write_u32(std::ostream& out, std::uint32_t value) {
    for (unsigned shift = 0; shift < 32U; shift += 8U)
        out.put(static_cast<char>((value >> shift) & 255U));
}

// Return the closest fixed-grid color level with symmetric integer rounding.
[[nodiscard]] unsigned quantize(unsigned byte, unsigned levels) noexcept {
    return (byte * (levels - 1U) + 127U) / 255U;
}

// Expand one palette grid index into an 8-bit channel.
[[nodiscard]] unsigned expand(unsigned level, unsigned levels) noexcept {
    return levels <= 1U ? 0U : (level * 255U + (levels - 1U) / 2U) / (levels - 1U);
}

// Write GIF subblocks with bounded temporary buffering.
class GifBits {
public:
    explicit GifBits(std::ostream& out) : out_(out) {}

    // Pack LZW codes least-significant bit first as mandated by GIF89a.
    void code(unsigned value, unsigned width) {
        bits_ |= static_cast<std::uint32_t>(value) << bit_count_;
        bit_count_ += width;
        while (bit_count_ >= 8U) {
            append(static_cast<std::uint8_t>(bits_ & 255U));
            bits_ >>= 8U;
            bit_count_ -= 8U;
        }
    }

    // Terminate a compressed image with a zero-length GIF data subblock.
    void finish() {
        if (bit_count_ != 0U) append(static_cast<std::uint8_t>(bits_ & 255U));
        flush();
        out_.put('\0');
    }

private:
    std::ostream& out_;
    std::array<std::uint8_t, 255> data_{};
    unsigned occupied_ = 0;
    std::uint32_t bits_ = 0;
    unsigned bit_count_ = 0;

    // Buffer one encoded byte, flushing complete 255-byte data subblocks.
    void append(std::uint8_t byte) {
        data_[occupied_++] = byte;
        if (occupied_ == data_.size()) flush();
    }

    // Write one byte-count-prefixed GIF image data block.
    void flush() {
        if (occupied_ == 0U) return;
        out_.put(static_cast<char>(occupied_));
        out_.write(reinterpret_cast<const char*>(data_.data()),
                   static_cast<std::streamsize>(occupied_));
        occupied_ = 0;
    }
};

// Accumulate index bytes into a 12-bit-capped LZW dictionary.
class GifLzw {
public:
    GifLzw(std::ostream& out, unsigned palette_bits)
        : writer_(out), clear_(1U << palette_bits), end_(clear_ + 1U),
          code_size_(palette_bits + 1U), base_size_(palette_bits + 1U), next_(end_ + 1U) {
        dictionary_.reserve(4096);
        writer_.code(clear_, code_size_);
    }

    // Accept one palette index in scanline order.
    void push(std::uint8_t pixel) {
        if (!started_) {
            prefix_ = pixel;
            started_ = true;
            return;
        }
        const std::uint32_t pair = (prefix_ << 8U) | pixel;
        const auto found = dictionary_.find(pair);
        if (found != dictionary_.end()) {
            prefix_ = found->second;
            return;
        }
        writer_.code(prefix_, code_size_);
        if (next_ < 4096U) {
            dictionary_.emplace(pair, next_++);
            if (next_ > (1U << code_size_) && code_size_ < 12U) ++code_size_;
        } else {
            writer_.code(clear_, code_size_);
            dictionary_.clear();
            code_size_ = base_size_;
            next_ = end_ + 1U;
        }
        prefix_ = pixel;
    }

    // Emit the final phrase and end-of-information code.
    void finish() {
        if (started_) writer_.code(prefix_, code_size_);
        writer_.code(end_, code_size_);
        writer_.finish();
    }

private:
    GifBits writer_;
    unsigned clear_{};
    unsigned end_{};
    unsigned code_size_{};
    unsigned base_size_{};
    unsigned next_{};
    unsigned prefix_{};
    bool started_ = false;
    std::unordered_map<std::uint32_t, unsigned> dictionary_;
};

// Fill a bounded band in pixel order while invoking each tile supplier once per band.
void indexed_band(std::vector<std::uint8_t>& band, int width, int y0, int rows, int step,
    const TileSupplier& supply, const IndexedPalette& palette) {
    auto scratch = std::make_unique<Tile>();
    const int ty0 = y0 / tile_side;
    const int last_y=y0+(rows-1)*step;
    const int ty1 = last_y / tile_side;
    for (int ty = ty0; ty <= ty1; ++ty) {
        const int first_y=y0+std::max(0,(ty*tile_side-y0+step-1)/step)*step;
        if (first_y>last_y || first_y>=(ty+1)*tile_side) continue;
        for (int tx = 0; tx < (width + tile_side - 1) / tile_side; ++tx) {
            const Tile& tile = supply(tx, ty, *scratch);
            const int first_x = tx * tile_side;
            const int last_x = std::min(width, first_x + tile_side);
            for (int y = first_y; y <= last_y && y < (ty+1)*tile_side; y+=step) {
                const Pixel* row = tile.data() + static_cast<std::size_t>(y % tile_side) * tile_side;
                std::uint8_t* destination = band.data() + static_cast<std::size_t>((y - y0)/step) * static_cast<std::size_t>(width);
                for (int x = first_x; x < last_x; ++x)
                    destination[x] = palette.index(row[x - first_x],x,y);
            }
        }
    }
}

} // namespace

// Map selected palette colors to the single reserved transparent index.
std::uint8_t IndexedPalette::index(Pixel pixel,int x,int y) const noexcept {
    const auto i=unkeyed_index(pixel,x,y);return transparent_indices[i]?0U:i;
}

// Quantize a straight-alpha pixel to a deterministic, alpha-aware RGB grid.
std::uint8_t IndexedPalette::unkeyed_index(Pixel pixel,int x,int y) const noexcept {
    const unsigned alpha = (pixel >> 24U) & 255U;
    if (transparency && alpha <= alpha_threshold) return 0;
    std::uint8_t bgr[3];to_bgr_bytes(bgr,pixel,false,matte);
    unsigned r=bgr[2],g=bgr[1],b=bgr[0];
    if (ordered_dither) {
        constexpr std::array<int,16> bayer{0,8,2,10,12,4,14,6,3,11,1,9,15,7,13,5};
        const int offset=(2*bayer[(static_cast<unsigned>(y)&3U)*4U+(static_cast<unsigned>(x)&3U)]-15)*static_cast<int>(ordered_dither)/50;
        // Perturb encoded RGB equally, with an explicit saturated range.
        const auto adjust=[offset](unsigned value) noexcept {return static_cast<unsigned>(std::clamp(static_cast<int>(value)+offset,0,255));};
        r=adjust(r);g=adjust(g);b=adjust(b);
    }
    if (custom) {
        // Exact nearest encoded-RGB color, with the first entry winning ties.
        unsigned best=static_cast<unsigned>(transparency),distance=195076U;
        for (unsigned i=best;i<color_count;++i) {
            const auto p=colors[i];
            const int dr=static_cast<int>(r)-static_cast<int>((p>>16U)&255U);
            const int dg=static_cast<int>(g)-static_cast<int>((p>>8U)&255U);
            const int db=static_cast<int>(b)-static_cast<int>(p&255U);
            const auto d=static_cast<unsigned>(dr*dr+dg*dg+db*db);
            if (d<distance) {best=i;distance=d;if (!d) break;}
        }
        return static_cast<std::uint8_t>(best);
    }
    const unsigned red = quantize(r, red_levels);
    const unsigned green = quantize(g, green_levels);
    const unsigned blue = quantize(b, blue_levels);
    const unsigned value = (red * green_levels + green) * blue_levels + blue;
    return static_cast<std::uint8_t>(value + static_cast<unsigned>(transparency));
}

// Validate opacity, uniqueness and the reserved transparency slot before encoding.
static void validate_indexed_colors(std::span<const Pixel> colors,unsigned limit) {
    if (colors.empty() || colors.size()>limit || limit>256U) throw std::invalid_argument("Invalid custom palette size");
    for (std::size_t i=0;i<colors.size();++i) {
        if ((colors[i]>>24U)!=255U || std::find(colors.begin(),colors.begin()+static_cast<std::ptrdiff_t>(i),colors[i])!=colors.begin()+static_cast<std::ptrdiff_t>(i))
            throw std::invalid_argument("Palette entries must be opaque and distinct");
    }
}
// Parse complete hexadecimal entries without silently dropping invalid colors.
std::vector<Pixel> parse_indexed_colors(std::string_view text,unsigned limit) {
    if (text.size()>4096U || limit<1U || limit>256U) throw std::invalid_argument("Invalid custom palette input limit");
    constexpr std::string_view whitespace=" \t\r\n";
    std::vector<Pixel> colors;colors.reserve(limit);
    while (true) {
        const auto start=text.find_first_not_of(whitespace);
        if (start==std::string_view::npos) break;
        if (colors.size()==limit) throw std::invalid_argument("Too many custom palette colors");
        text.remove_prefix(start);const auto end=text.find_first_of(whitespace);
        colors.push_back(parse_mixer_hex(text.substr(0,end)));
        text.remove_prefix(end==std::string_view::npos?text.size():end);
    }
    validate_indexed_colors(colors,limit);return colors;
}
// Choose a color grid by weighted color error subject to the caller's color cap.
// Validate and mark only real palette entries; GIF can reference just one transparent index.
static void mark_transparent_indices(IndexedPalette& palette,const IndexedOptions& options) {
    if (options.transparent_colors.size()>256U || (!palette.transparency && !options.transparent_colors.empty()))
        throw std::invalid_argument("Palette color keys require indexed transparency");
    for (const auto key:options.transparent_colors) {
        bool found=false;
        for (unsigned i=1;i<palette.color_count;++i) if ((palette.colors[i]&0xffffffU)==(key&0xffffffU)) {
            palette.transparent_indices[i]=true;found=true;
        }
        if (!found) throw std::invalid_argument("Transparent color is not in the current palette");
    }
}

IndexedPalette make_indexed_palette(IndexedOptions options) {
    if (options.maximum_colors < 2U || options.maximum_colors > 256U ||
        options.alpha_threshold > 255U || options.ordered_dither>100U)
        throw std::invalid_argument("Indexed output requires 2..256 colors and an alpha threshold of 0..255");
    const unsigned limit = options.maximum_colors - static_cast<unsigned>(options.transparency);
    if (!options.custom_colors.empty()) {
        validate_indexed_colors(options.custom_colors,limit);
        IndexedPalette palette;palette.matte=options.matte;palette.ordered_dither=options.ordered_dither;palette.custom=true;palette.transparency=options.transparency;palette.alpha_threshold=options.alpha_threshold;
        const auto offset=static_cast<unsigned>(options.transparency);
        palette.color_count=static_cast<unsigned>(options.custom_colors.size())+offset;
        palette.table_size=2U;while (palette.table_size<palette.color_count) palette.table_size*=2U;
        std::copy(options.custom_colors.begin(),options.custom_colors.end(),palette.colors.begin()+offset);
        mark_transparent_indices(palette,options);
        return palette;
    }
    double best_error = std::numeric_limits<double>::infinity();
    unsigned rbest = 1, gbest = 1, bbest = 1;
    unsigned largest = 0;
    for (unsigned r = 1; r <= 16U; ++r) for (unsigned g = 1; g <= 16U; ++g) {
        for (unsigned b = 1; b <= 16U; ++b) {
            const unsigned count = r * g * b;
            if (count > limit) continue;
            const auto distortion = [](unsigned levels) noexcept {
                return levels == 1U ? 1.0 : 1.0 / static_cast<double>((levels - 1U) * (levels - 1U));
            };
            const double error = 0.30 * distortion(r) + 0.59 * distortion(g) + 0.11 * distortion(b);
            if (error < best_error - 1e-12 ||
                (std::abs(error - best_error) <= 1e-12 && count > largest)) {
                best_error = error;
                rbest = r; gbest = g; bbest = b; largest = count;
            }
        }
    }
    IndexedPalette palette;
    palette.matte=options.matte;palette.ordered_dither=options.ordered_dither;
    palette.red_levels = rbest;
    palette.green_levels = gbest;
    palette.blue_levels = bbest;
    palette.transparency = options.transparency;
    palette.alpha_threshold = options.alpha_threshold;
    palette.color_count = largest + static_cast<unsigned>(options.transparency);
    palette.table_size = 2U;
    while (palette.table_size < palette.color_count) palette.table_size *= 2U;
    const unsigned offset = static_cast<unsigned>(options.transparency);
    if (options.transparency) palette.colors[0] = 0;
    for (unsigned r = 0; r < rbest; ++r) for (unsigned g = 0; g < gbest; ++g) {
        for (unsigned b = 0; b < bbest; ++b) {
            const unsigned idx = offset + (r * gbest + g) * bbest + b;
            palette.colors[idx] = rgba(expand(r, rbest), expand(g, gbest), expand(b, bbest));
        }
    }
    mark_transparent_indices(palette,options);
    return palette;
}

// Write a single-frame indexed GIF without full-resolution intermediate buffers.
void write_gif(std::ostream& output, int width, int height, const TileSupplier& supply,
               IndexedOptions options, std::stop_token stop, const std::function<void(unsigned)>& progress) {
    if (width < 1 || height < 1 || width > 65535 || height > 65535 ||
        static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(height) > max_pixels)
        throw std::invalid_argument("GIF supports 1..65535 pixels per side within the canvas limit");
    if (!supply) throw std::invalid_argument("GIF export requires a tile source");
    if (stop.stop_requested()) throw std::runtime_error("GIF export cancelled");
    const IndexedPalette palette = make_indexed_palette(options);
    const auto comment=options.metadata.ascii_comment();
    unsigned bits = 1;
    while ((1U << bits) < palette.table_size) ++bits;
    output.write("GIF89a", 6);
    write_u16(output, static_cast<unsigned>(width));
    write_u16(output, static_cast<unsigned>(height));
    output.put(static_cast<char>(0x80U | (7U << 4U) | (bits - 1U)));
    output.put('\0');
    output.put('\0');
    for (unsigned i = 0; i < palette.table_size; ++i) {
        const unsigned color = palette.colors[i];
        output.put(static_cast<char>((color >> 16U) & 255U));
        output.put(static_cast<char>((color >> 8U) & 255U));
        output.put(static_cast<char>(color & 255U));
    }
    if (!comment.empty()) {
        output.put('\x21');output.put('\xfe');
        for (std::size_t i=0;i<comment.size();) {
            const auto count=std::min<std::size_t>(255U,comment.size()-i);
            output.put(static_cast<char>(count));output.write(comment.data()+i,static_cast<std::streamsize>(count));i+=count;
        }
        output.put('\0');
    }
    output.put('\x21'); output.put('\xF9'); output.put('\x04');
    output.put(static_cast<char>(options.transparency ? 0x01 : 0x00));
    write_u16(output, 0);
    output.put('\0'); output.put('\0');
    output.put('\x2C');
    write_u16(output, 0); write_u16(output, 0);
    write_u16(output, static_cast<unsigned>(width));
    write_u16(output, static_cast<unsigned>(height));
    output.put(static_cast<char>(options.interlaced?0x40U:0U));
    const unsigned min_bits = std::max(2U, bits);
    output.put(static_cast<char>(min_bits));
    GifLzw compressor(output, min_bits);
    constexpr std::size_t band_bytes = 4U * 1024U * 1024U;
    const int band_rows = std::max(1, static_cast<int>(band_bytes / static_cast<std::size_t>(width)));
    std::vector<std::uint8_t> data(static_cast<std::size_t>(std::min(band_rows, height)) * static_cast<std::size_t>(width));
    const std::array<int,4> starts{0,4,2,1},steps{8,8,4,2};
    unsigned completed=0;
    for (unsigned pass=0;pass<(options.interlaced?4U:1U);++pass) {
        const int step=options.interlaced?steps[pass]:1;
        for (int first_y=options.interlaced?starts[pass]:0;first_y<height;) {
            if (stop.stop_requested()) throw std::runtime_error("GIF export cancelled");
            const int rows=std::min(band_rows,1+(height-1-first_y)/step);
            indexed_band(data,width,first_y,rows,step,supply,palette);
            const auto count=static_cast<std::size_t>(rows)*static_cast<std::size_t>(width);
            for (std::size_t i=0;i<count;++i) compressor.push(data[i]);
            first_y+=rows*step;completed+=static_cast<unsigned>(rows);
            if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(completed)*100U/static_cast<unsigned>(height)));
        }
    }
    compressor.finish();
    output.put('\x3B');
    if (!output) throw std::runtime_error("GIF output write failed");
}

// Write a one-image, 32-bit Windows icon with a standards-aligned AND mask.
void write_ico(std::ostream& output, int width, int height, const TileSupplier& supply,
               std::stop_token stop, const std::function<void(unsigned)>& progress) {
    if (width < 1 || height < 1 || width > 256 || height > 256)
        throw std::invalid_argument("ICO dimensions must be between 1 and 256 pixels");
    const unsigned mask_stride = (static_cast<unsigned>(width) + 31U) / 32U * 4U;
    const unsigned pixel_bytes = static_cast<unsigned>(width) * static_cast<unsigned>(height) * 4U;
    const unsigned total_bytes = 40U + pixel_bytes + mask_stride * static_cast<unsigned>(height);
    output.put('\0'); output.put('\0');
    write_u16(output, 1);
    write_u16(output, 1);
    output.put(static_cast<char>(width == 256 ? 0 : width));
    output.put(static_cast<char>(height == 256 ? 0 : height));
    output.put('\0'); output.put('\0');
    write_u16(output, 1);
    write_u16(output, 32);
    write_u32(output, total_bytes);
    write_u32(output, 22);
    write_u32(output, 40);
    write_u32(output, static_cast<std::uint32_t>(width));
    write_u32(output, static_cast<std::uint32_t>(height * 2));
    write_u16(output, 1);
    write_u16(output, 32);
    write_u32(output, 0);
    write_u32(output, pixel_bytes);
    write_u32(output, 0); write_u32(output, 0); write_u32(output, 0); write_u32(output, 0);
    auto scratch = std::make_unique<Tile>();
    const Tile& tile = supply(0, 0, *scratch);
    std::array<std::uint8_t, 4> pixel{};
    for (int y = height - 1; y >= 0; --y) {
        if (stop.stop_requested()) throw std::runtime_error("ICO export cancelled");
        const Pixel* row = tile.data() + static_cast<std::size_t>(y) * tile_side;
        for (int x = 0; x < width; ++x) {
            to_bgr_bytes(pixel.data(), row[x], true);
            output.write(reinterpret_cast<const char*>(pixel.data()), 4);
        }
        if (progress) progress(static_cast<unsigned>((height - y) * 80 / height));
    }
    std::vector<std::uint8_t> mask(mask_stride, 0);
    for (int y = height - 1; y >= 0; --y) {
        std::fill(mask.begin(), mask.end(), std::uint8_t{0});
        const Pixel* row = tile.data() + static_cast<std::size_t>(y) * tile_side;
        for (int x = 0; x < width; ++x) {
            if (((row[x] >> 24U) & 255U) < 128U)
                mask[static_cast<std::size_t>(x) / 8U] |= static_cast<std::uint8_t>(0x80U >> (x % 8));
        }
        output.write(reinterpret_cast<const char*>(mask.data()), static_cast<std::streamsize>(mask.size()));
    }
    if (!output) throw std::runtime_error("ICO output write failed");
    if (progress) progress(100U);
}

} // namespace cs
