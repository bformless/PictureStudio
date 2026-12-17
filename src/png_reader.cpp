#include "png_reader.hpp"
#include "native_png.hpp"
#include "deflate20.hpp"
#include "export_metadata.hpp"
#include "viewport_zoom.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <istream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace cs {
namespace {
using Byte = std::uint8_t;

// Read a fixed-size binary field or report a truncated PNG stream.
void exact(std::istream& input, Byte* dest, std::size_t count) {
    if (count != 0U && !input.read(reinterpret_cast<char*>(dest), static_cast<std::streamsize>(count)))
        throw std::invalid_argument("Truncated PNG stream");
}

// Decode one network-byte-order 32-bit field without signed conversions.
[[nodiscard]] std::uint32_t word(const Byte* p) noexcept {
    return (static_cast<std::uint32_t>(p[0]) << 24U) |
           (static_cast<std::uint32_t>(p[1]) << 16U) |
           (static_cast<std::uint32_t>(p[2]) << 8U) | p[3];
}

// Validate, stream, and CRC-check one PNG chunk at a time.
class Chunks {
public:
    explicit Chunks(std::istream& input) : input_(input) {}

    // Open the next chunk; never interpret the 32-bit length as a signed offset.
    void next() {
        if (active_) throw std::logic_error("PNG chunk was not completed");
        if (++count_ > 16'000'000U) throw std::invalid_argument("Too many PNG chunks");
        std::array<Byte, 8> head{};
        exact(input_, head.data(), head.size());
        remaining_ = word(head.data());
        if (remaining_ > 0x7fffffffU) throw std::invalid_argument("Invalid PNG chunk length");
        for (std::size_t i = 0; i < 4U; ++i) {
            const Byte c = head[i + 4U];
            if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z')))
                throw std::invalid_argument("Invalid PNG chunk name");
            type_[i] = static_cast<char>(c);
        }
        if (type_[2] < 'A' || type_[2] > 'Z')
            throw std::invalid_argument("Invalid PNG reserved chunk name");
        crc_ = detail::crc32_update(0xffffffffU, head.data() + 4U, 4U);
        active_ = true;
    }

    [[nodiscard]] bool is(std::string_view name) const noexcept {
        return active_ && std::string_view(type_.data(), type_.size()) == name;
    }
    [[nodiscard]] bool critical() const noexcept { return active_ && type_[0] >= 'A' && type_[0] <= 'Z'; }
    [[nodiscard]] std::uint32_t remaining() const noexcept { return remaining_; }

    // Read a bounded payload portion and update its CRC-32 incrementally.
    void data(Byte* dest, std::size_t count) {
        if (!active_ || count > remaining_) throw std::invalid_argument("Invalid PNG chunk read");
        exact(input_, dest, count);
        crc_ = detail::crc32_update(crc_, dest, count);
        remaining_ -= static_cast<std::uint32_t>(count);
    }

    // Skip an ancillary chunk without seeking or allocating its full length.
    void skip() {
        if (scratch_.empty()) scratch_.resize(32U * 1024U);
        while (remaining_ != 0U) {
            const std::size_t n = std::min<std::size_t>(remaining_, scratch_.size());
            data(scratch_.data(), n);
        }
    }

    // Finish a chunk after validating its transmitted CRC.
    void finish() {
        if (!active_ || remaining_ != 0U) throw std::invalid_argument("Incomplete PNG chunk");
        std::array<Byte, 4> crc_bytes{};
        exact(input_, crc_bytes.data(), crc_bytes.size());
        if (word(crc_bytes.data()) != ~crc_) throw std::invalid_argument("Invalid PNG chunk CRC");
        active_ = false;
    }

    // Reject extra trailing bytes after IEND.
    void end_of_file() {
        if (input_.peek() != std::char_traits<char>::eof())
            throw std::invalid_argument("Trailing data after PNG IEND");
        if (input_.bad()) throw std::invalid_argument("PNG input I/O failure");
    }

private:
    std::istream& input_;
    std::vector<Byte> scratch_;
    std::array<char, 4> type_{};
    std::uint32_t remaining_ = 0;
    std::uint32_t crc_ = 0;
    std::uint64_t count_ = 0;
    bool active_ = false;
};

// Bridge consecutive IDAT chunks into a single bounded byte stream for RFC 1950.
class IdatBytes {
public:
    explicit IdatBytes(Chunks& chunks) : chunks_(chunks), staging_(64U * 1024U) {
        if (!chunks_.is("IDAT")) throw std::invalid_argument("PNG IDAT expected");
    }

    // Yield the next compressed byte; stop at the first non-IDAT chunk.
    [[nodiscard]] bool get(Byte& byte) {
        if (next_ == used_) refill();
        if (next_ == used_) return false;
        byte = staging_[next_++];
        return true;
    }

    // Consume optional unused IDAT padding while still verifying every chunk CRC.
    void complete() {
        Byte unused{};
        while (get(unused)) { /* PNG permits padding after the compressed stream. */ }
    }

private:
    Chunks& chunks_;
    std::vector<Byte> staging_;
    std::size_t next_ = 0;
    std::size_t used_ = 0;
    bool finished_ = false;

    // Read a contiguous compressed block and validate crossed IDAT boundaries.
    void refill() {
        next_ = 0;
        used_ = 0;
        if (finished_) return;
        while (chunks_.remaining() == 0U) {
            chunks_.finish();
            chunks_.next();
            if (!chunks_.is("IDAT")) { finished_ = true; return; }
        }
        used_ = std::min<std::size_t>(chunks_.remaining(), staging_.size());
        chunks_.data(staging_.data(), used_);
    }
};

// Read an ancillary zlib payload without borrowing beyond its own chunk.
class MemoryBytes {
public:
    // Bind one bounded compressed payload.
    explicit MemoryBytes(std::string_view input):input_(input) {}
    // Return the next compressed byte or its exact end.
    [[nodiscard]] bool get(Byte& value) noexcept {
        if (next_==input_.size()) return false;
        value=static_cast<Byte>(input_[next_++]);return true;
    }
    // Unlike IDAT padding, ancillary text must contain exactly one zlib stream.
    void complete() const {
        if (next_!=input_.size()) throw std::invalid_argument("Trailing compressed stream bytes");
    }
private:
    std::string_view input_;
    std::size_t next_=0;
};

// Read RFC 1951 bits with a 64-bit accumulator from a statically selected byte source.
template<class Source>
class Bits {
public:
    explicit Bits(Source& input) : input_(input) {}

    [[nodiscard]] unsigned read(unsigned count) {
        if (count > 16U) throw std::invalid_argument("Invalid DEFLATE bit width");
        while (available_ < count) {
            Byte next{};
            if (!input_.get(next)) throw std::invalid_argument("Truncated DEFLATE payload");
            buffer_ |= static_cast<std::uint64_t>(next) << available_;
            available_ += 8U;
        }
        const unsigned value = static_cast<unsigned>(buffer_ & ((1ULL << count) - 1ULL));
        buffer_ >>= count;
        available_ -= count;
        return value;
    }
    void align() { (void)read(available_ % 8U); }
private:
    Source& input_;
    std::uint64_t buffer_ = 0;
    unsigned available_ = 0;
};

// Decode canonical DEFLATE Huffman symbols using a bounded binary prefix tree.
class Huffman {
public:
    explicit Huffman(const std::vector<unsigned>& lengths) {
        nodes_.reserve(lengths.size() * 2U + 1U);
        nodes_.push_back({});
        std::array<unsigned, 16> counts{};
        for (unsigned n : lengths) {
            if (n > 15U) throw std::invalid_argument("Invalid Huffman code width");
            if (n != 0U) ++counts[n];
        }
        std::uint64_t code = 0U;
        std::array<unsigned, 16> next{};
        for (unsigned n = 1; n <= 15U; ++n) {
            // Accumulate before narrowing; a valid 15-bit tree cannot exceed 2^15 leaves.
            code = (code + static_cast<std::uint64_t>(counts[n - 1U])) << 1U;
            if (code + static_cast<std::uint64_t>(counts[n]) > (1ULL << n))
                throw std::invalid_argument("Oversubscribed Huffman tree");
            next[n] = static_cast<unsigned>(code);
        }
        for (std::size_t symbol = 0; symbol < lengths.size(); ++symbol) {
            const unsigned width = lengths[symbol];
            if (width == 0U) continue;
            const unsigned prefix = next[width]++;
            int index = 0;
            for (unsigned i = width; i > 0U; --i) {
                const unsigned bit = (prefix >> (i - 1U)) & 1U;
                int child = bit == 0U ? nodes_[static_cast<std::size_t>(index)].zero :
                                        nodes_[static_cast<std::size_t>(index)].one;
                if (child < 0) {
                    child = static_cast<int>(nodes_.size());
                    if (bit == 0U) nodes_[static_cast<std::size_t>(index)].zero = child;
                    else nodes_[static_cast<std::size_t>(index)].one = child;
                    nodes_.push_back({});
                }
                index = child;
            }
            if (nodes_[static_cast<std::size_t>(index)].symbol >= 0)
                throw std::invalid_argument("Duplicate Huffman symbol");
            nodes_[static_cast<std::size_t>(index)].symbol = static_cast<int>(symbol);
        }
    }

    // Consume one codeword or reject an invalid prefix within 15 bits.
    template<class Source>
    [[nodiscard]] unsigned symbol(Bits<Source>& bits) const {
        int index = 0;
        for (unsigned len = 0; len < 15U; ++len) {
            index = bits.read(1U) == 0U ? nodes_[static_cast<std::size_t>(index)].zero :
                                           nodes_[static_cast<std::size_t>(index)].one;
            if (index < 0) throw std::invalid_argument("Invalid Huffman prefix");
            const int sym = nodes_[static_cast<std::size_t>(index)].symbol;
            if (sym >= 0) return static_cast<unsigned>(sym);
        }
        throw std::invalid_argument("Invalid Huffman symbol length");
    }
private:
    struct Node { int zero = -1, one = -1, symbol = -1; };
    std::vector<Node> nodes_;
};


// Decode RFC 1950/zlib + RFC 1951/DEFLATE one output byte at a time.
template<class Source>
class Inflate {
public:
    // Validate the zlib wrapper before decoding any output.
    explicit Inflate(Source& bytes,bool raw=false) : bytes_(bytes), bits_(bytes), window_(32768U), raw_(raw) {
        if(raw_)return;
        const unsigned cmf = bits_.read(8U), flg = bits_.read(8U);
        if ((cmf & 15U) != 8U || (cmf >> 4U) > 7U || ((cmf * 256U + flg) % 31U) != 0U ||
            (flg & 32U) != 0U) throw std::invalid_argument("Invalid PNG zlib header");
    }

    // Return an optional byte to a bounded ancillary consumer.
    [[nodiscard]] std::optional<Byte> next_optional() {return produce();}

    // Return a byte or fail when a PNG scanline requests more data than DEFLATE contains.
    [[nodiscard]] Byte next() {
        const auto result = produce();
        if (!result) throw std::invalid_argument("Truncated PNG scanline data");
        return *result;
    }

private:
    // Produce an optional byte, including legal zero-length trailing DEFLATE blocks.
    [[nodiscard]] std::optional<Byte> produce() {
        for (;;) {
            if (match_left_ != 0U) {
                --match_left_;
                return emit(window_[(position_ - distance_) & 32767U]);
            }
            if (stored_left_ != 0U) {
                --stored_left_;
                return emit(static_cast<Byte>(bits_.read(8U)));
            }
            if (!active_) {
                if (last_) return std::nullopt;
                last_ = bits_.read(1U) != 0U;
                const unsigned block_type = bits_.read(2U);
                if (block_type == 0U) {
                    bits_.align();
                    stored_left_ = bits_.read(16U);
                    if ((stored_left_ ^ bits_.read(16U)) != 65535U)
                        throw std::invalid_argument("Invalid uncompressed DEFLATE block");
                    if (stored_left_ == 0U) { active_ = false; continue; }
                    active_ = false;
                    continue;
                }
                if (block_type == 3U) throw std::invalid_argument("Reserved DEFLATE block type");
                std::vector<unsigned> literal_lengths(288U), distance_lengths(32U);
                if (block_type == 1U) {
                    for (unsigned i = 0; i < 288U; ++i)
                        literal_lengths[i] = i <= 143U ? 8U : i <= 255U ? 9U : i <= 279U ? 7U : 8U;
                    std::fill(distance_lengths.begin(), distance_lengths.end(), 5U);
                } else {
                    const unsigned literal_count = bits_.read(5U) + 257U;
                    const unsigned distance_count = bits_.read(5U) + 1U;
                    const unsigned code_count = bits_.read(4U) + 4U;
                    if (literal_count > 286U || distance_count > 32U)
                        throw std::invalid_argument("Invalid dynamic DEFLATE alphabet");
                    std::vector<unsigned> code_lengths(19U);
                    for (unsigned i = 0; i < code_count; ++i)
                        code_lengths[detail::code_length_order[i]] = bits_.read(3U);
                    const Huffman table(code_lengths);
                    // The combined code-count domain is size_t throughout indexing and bounds checks.
                    const std::size_t total_codes = static_cast<std::size_t>(literal_count) +
                                                    static_cast<std::size_t>(distance_count);
                    std::vector<unsigned> lengths;
                    lengths.reserve(total_codes);
                    while (lengths.size() < total_codes) {
                        const unsigned symbol = table.symbol(bits_);
                        if (symbol <= 15U) lengths.push_back(symbol);
                        else {
                            unsigned count = 0, value = 0;
                            if (symbol == 16U) {
                                if (lengths.empty()) throw std::invalid_argument("Invalid repeated code length");
                                value = lengths.back();
                                count = 3U + bits_.read(2U);
                            } else if (symbol == 17U) count = 3U + bits_.read(3U);
                            else if (symbol == 18U) count = 11U + bits_.read(7U);
                            else throw std::invalid_argument("Invalid code length symbol");
                            if (static_cast<std::size_t>(count) > total_codes - lengths.size())
                                throw std::invalid_argument("Code-length repeat overflows header");
                            lengths.insert(lengths.end(), count, value);
                        }
                    }
                    for (std::size_t i = 0; i < literal_count; ++i) literal_lengths[i] = lengths[i];
                    for (std::size_t i = 0; i < distance_count; ++i)
                        distance_lengths[i] = lengths[static_cast<std::size_t>(literal_count) + i];
                }
                if (literal_lengths[256U] == 0U)
                    throw std::invalid_argument("DEFLATE block has no end-of-block code");
                literals_ = std::make_unique<Huffman>(literal_lengths);
                distances_ = std::make_unique<Huffman>(distance_lengths);
                active_ = true;
            }
            const unsigned symbol = literals_->symbol(bits_);
            if (symbol < 256U) return emit(static_cast<Byte>(symbol));
            if (symbol == 256U) { active_ = false; continue; }
            if (symbol > 285U) throw std::invalid_argument("Reserved DEFLATE length code");
            const unsigned length_symbol = symbol - 257U;
            match_left_ = detail::length_base[length_symbol] + bits_.read(detail::length_extra[length_symbol]);
            const unsigned distance_symbol = distances_->symbol(bits_);
            if (distance_symbol >= 30U) throw std::invalid_argument("Reserved DEFLATE distance code");
            distance_ = detail::distance_base[distance_symbol] + bits_.read(detail::distance_extra[distance_symbol]);
            if (distance_ > position_ || distance_ > 32768U)
                throw std::invalid_argument("DEFLATE distance exceeds output history");
        }
    }

public:
    // Validate exact decoded image length, zlib checksum and all PNG IDAT CRCs.
    void finish() {
        if (produce()) throw std::invalid_argument("PNG inflated data exceed image dimensions");
        bits_.align();
        if(!raw_) {
            std::uint32_t checksum = 0U;
            for (int i = 0; i < 4; ++i) checksum = (checksum << 8U) | bits_.read(8U);
            if (checksum != (adler_b_ << 16U | adler_a_))
                throw std::invalid_argument("Invalid zlib Adler-32 checksum");
        }
        bytes_.complete();
    }

private:
    Source& bytes_;
    Bits<Source> bits_;
    std::vector<Byte> window_;
    std::unique_ptr<Huffman> literals_, distances_;
    std::uint64_t position_ = 0;
    unsigned distance_ = 0, match_left_ = 0, stored_left_ = 0;
    std::uint32_t adler_a_ = 1U, adler_b_ = 0U;
    bool last_ = false, active_ = false, raw_ = false;

    // Commit a byte to the 32-KiB ring and the RFC 1950 checksum.
    [[nodiscard]] Byte emit(Byte value) noexcept {
        window_[position_ & 32767U] = value;
        ++position_;
        adler_a_ += value;
        if (adler_a_ >= 65521U) adler_a_ -= 65521U;
        adler_b_ += adler_a_;
        if (adler_b_ >= 65521U) adler_b_ -= 65521U;
        return value;
    }
};

struct Header {
    int width = 0, height = 0;
    unsigned bit_depth = 0, color = 0, channels = 0, interlace = 0;
    std::array<Pixel, 256> palette{};
    unsigned palette_size = 0;
    std::vector<Byte> transparency;
};

// Check IHDR color/bit-depth compatibility before allocating image storage.
[[nodiscard]] Header parse_header(const std::array<Byte, 13>& bytes) {
    const std::uint32_t w = word(bytes.data()), h = word(bytes.data() + 4U);
    if (w > static_cast<std::uint32_t>(max_dimension) ||
        h > static_cast<std::uint32_t>(max_dimension) ||
        !valid_image_dimensions(static_cast<int>(w), static_cast<int>(h)))
        throw std::invalid_argument("PNG image dimensions exceed the supported canvas");
    Header result;
    result.width = static_cast<int>(w);
    result.height = static_cast<int>(h);
    result.bit_depth = bytes[8];
    result.color = bytes[9];
    result.interlace = bytes[12];
    if (bytes[10] != 0U || bytes[11] != 0U || result.interlace > 1U)
        throw std::invalid_argument("Unsupported PNG compression, filter, or interlace method");
    switch (result.color) {
    case 0U: result.channels = 1U; break;
    case 2U: result.channels = 3U; break;
    case 3U: result.channels = 1U; break;
    case 4U: result.channels = 2U; break;
    case 6U: result.channels = 4U; break;
    default: throw std::invalid_argument("Invalid PNG color type");
    }
    const bool low_bits = result.bit_depth == 1U || result.bit_depth == 2U || result.bit_depth == 4U;
    if (!(result.bit_depth == 8U || (result.bit_depth == 16U && result.color != 3U) ||
          (low_bits && (result.color == 0U || result.color == 3U))))
        throw std::invalid_argument("Invalid PNG bit depth for color type");
    return result;
}

// Reverse PNG None/Sub/Up/Average/Paeth filtering with byte-exact arithmetic.
void unfilter(std::vector<Byte>& current, const std::vector<Byte>& previous, unsigned bpp, Byte kind) {
    if (kind > 4U) throw std::invalid_argument("Invalid PNG scanline filter");
    for (std::size_t i = 0; i < current.size(); ++i) {
        const unsigned left = i >= bpp ? current[i - bpp] : 0U;
        const unsigned up = previous[i];
        const unsigned corner = i >= bpp ? previous[i - bpp] : 0U;
        unsigned predictor = 0U;
        switch (kind) {
        case 1U: predictor = left; break;
        case 2U: predictor = up; break;
        case 3U: predictor = (left + up) / 2U; break;
        case 4U: {
            const int estimate = static_cast<int>(left) + static_cast<int>(up) - static_cast<int>(corner);
            const unsigned dl = static_cast<unsigned>(std::abs(estimate - static_cast<int>(left)));
            const unsigned du = static_cast<unsigned>(std::abs(estimate - static_cast<int>(up)));
            const unsigned dc = static_cast<unsigned>(std::abs(estimate - static_cast<int>(corner)));
            predictor = dl <= du && dl <= dc ? left : (du <= dc ? up : corner);
            break;
        }
        default: break;
        }
        current[i] = static_cast<Byte>((static_cast<unsigned>(current[i]) + predictor) & 255U);
    }
}

// Decode one PNG sample from a bit-packed or byte-aligned scanline.
[[nodiscard]] unsigned sample(const Header& header, const std::vector<Byte>& row,
                              std::size_t pixel, unsigned channel) noexcept {
    const unsigned depth = header.bit_depth;
    if (depth < 8U) {
        const std::size_t offset = pixel * depth;
        const unsigned shift = 8U - depth - static_cast<unsigned>(offset % 8U);
        return (row[offset / 8U] >> shift) & ((1U << depth) - 1U);
    }
    const std::size_t offset = (pixel * header.channels + channel) * (depth / 8U);
    return row[offset];
}

// Produce a straight-alpha ARGB pixel, honoring palette and transparency keys.
[[nodiscard]] Pixel pixel_of(const Header& h, const std::vector<Byte>& row, std::size_t x) {
    const unsigned value = sample(h, row, x, 0U);
    if (h.color == 3U) {
        if (value >= h.palette_size) throw std::invalid_argument("Invalid PNG palette index");
        const Pixel color = h.palette[value];
        const unsigned alpha = value < h.transparency.size() ? h.transparency[value] : 255U;
        return (color & 0x00ffffffU) | (alpha << 24U);
    }
    if (h.color == 0U || h.color == 4U) {
        const unsigned gray = h.bit_depth < 8U ? value * 255U / ((1U << h.bit_depth) - 1U) : value;
        unsigned alpha = h.color == 4U ? sample(h, row, x, 1U) : 255U;
        if (h.color == 0U && h.transparency.size() == 2U) {
            const unsigned key = (static_cast<unsigned>(h.transparency[0]) << 8U) | h.transparency[1];
            const unsigned unscaled = h.bit_depth == 16U ?
                (static_cast<unsigned>(row[x * 2U]) << 8U) | row[x * 2U + 1U] : value;
            if (key == unscaled) alpha = 0U;
        }
        return rgba(gray, gray, gray, alpha);
    }
    const unsigned r = value;
    const unsigned g = sample(h, row, x, 1U);
    const unsigned b = sample(h, row, x, 2U);
    unsigned a = h.color == 6U ? sample(h, row, x, 3U) : 255U;
    if (h.color == 2U && h.transparency.size() == 6U) {
        bool equal = true;
        for (std::size_t c = 0U; c < 3U; ++c) {
            const std::size_t offset = (x * 3U + c) * (h.bit_depth / 8U);
            const unsigned original = h.bit_depth == 16U ?
                (static_cast<unsigned>(row[offset]) << 8U) | row[offset + 1U] : row[offset];
            const std::size_t key_offset = c * 2U;
            const unsigned key = (static_cast<unsigned>(h.transparency[key_offset]) << 8U) |
                                 h.transparency[key_offset + 1U];
            equal = equal && original == key;
        }
        if (equal) a = 0U;
    }
    return rgba(r, g, b, a);
}

struct Pass { int x = 0, y = 0, dx = 1, dy = 1; };
constexpr std::array<Pass, 7> adam7{{{0,0,8,8},{4,0,8,8},{0,4,4,8},
                                    {2,0,4,4},{0,2,2,4},{1,0,2,2},{0,1,1,2}}};

// Return an Adam7 sample count without negative widths or multiplication overflow.
[[nodiscard]] int pass_count(int extent, int start, int stride) noexcept {
    return extent <= start ? 0 : 1 + (extent - start - 1) / stride;
}

// Decode the remaining image scanlines directly to spillable raster tiles.
LoadedImage decode_rows(Chunks& chunks, Header& h, std::size_t cache_bytes,
                        std::stop_token stop, const std::function<void(unsigned)>& progress) {
    auto image = std::make_unique<TiledImage>(h.width, h.height);
    image->set_cache_byte_limit(cache_bytes);
    ImagePreview preview;
    const double scale = std::min(1.0, 2048.0 / static_cast<double>(std::max(h.width, h.height)));
    preview.width = std::max(1, static_cast<int>(static_cast<double>(h.width) * scale + 0.5));
    preview.height = std::max(1, static_cast<int>(static_cast<double>(h.height) * scale + 0.5));
    preview.pixels.resize(static_cast<std::size_t>(preview.width) * static_cast<std::size_t>(preview.height));
    IdatBytes data(chunks);
    Inflate stream(data);
    const int passes = h.interlace != 0U ? 7 : 1;
    const int tile_cols = image->tile_columns();
    std::vector<Tile> strip(static_cast<std::size_t>(tile_cols));
    std::vector<Byte> occupied(static_cast<std::size_t>(tile_cols));
    std::uint64_t total_rows = 0U;
    for (int p = 0; p < passes; ++p) {
        const Pass pass = h.interlace != 0U ? adam7[static_cast<std::size_t>(p)] : Pass{};
        if (pass_count(h.width, pass.x, pass.dx) > 0)
            total_rows += static_cast<std::uint64_t>(pass_count(h.height, pass.y, pass.dy));
    }
    std::uint64_t seen_rows = 0U;
    AreaOverview overview(h.width,h.height,preview.width,preview.height,preview.pixels);
    for (int p = 0; p < passes; ++p) {
        const Pass pass = h.interlace != 0U ? adam7[static_cast<std::size_t>(p)] : Pass{};
        const int columns = pass_count(h.width, pass.x, pass.dx);
        if (columns == 0) continue;
        const std::size_t pitch = (static_cast<std::size_t>(columns) * h.channels * h.bit_depth + 7U) / 8U;
        const unsigned bpp = std::max(1U, h.channels * h.bit_depth / 8U);
        std::vector<Byte> previous(pitch), row(pitch);
        int loaded_tile_y = -1;
        const auto flush = [&]() {
            if (loaded_tile_y < 0) return;
            for (int tx = 0; tx < tile_cols; ++tx)
                if (occupied[static_cast<std::size_t>(tx)] != 0U)
                    image->write_tile(tx, loaded_tile_y, strip[static_cast<std::size_t>(tx)]);
        };
        for (int y = pass.y; y < h.height; y += pass.dy) {
            if (stop.stop_requested()) throw std::runtime_error("PNG import cancelled");
            const int current_tile_y = y / tile_side;
            if (current_tile_y != loaded_tile_y) {
                flush();
                loaded_tile_y = current_tile_y;
                std::fill(occupied.begin(), occupied.end(), 0U);
                // A later Adam7 pass must retain pixels produced by earlier passes.
                for (int tx = 0; tx < tile_cols; ++tx) {
                    Tile& target = strip[static_cast<std::size_t>(tx)];
                    if (h.interlace != 0U && image->has_written_tile(tx, current_tile_y)) {
                        target = image->tile(tx, current_tile_y);
                        occupied[static_cast<std::size_t>(tx)] = 1U;
                    } else target.fill(0U);
                }
            }
            const Byte filter = stream.next();
            for (Byte& byte : row) byte = stream.next();
            unfilter(row, previous, bpp, filter);
            for (int x = 0; x < columns; ++x) {
                const int px = pass.x + x * pass.dx;
                const Pixel value = pixel_of(h, row, static_cast<std::size_t>(x));
                strip[static_cast<std::size_t>(px / tile_side)]
                     [static_cast<std::size_t>(y % tile_side) * tile_side +
                      static_cast<std::size_t>(px % tile_side)] = value;
                if (value != 0U) occupied[static_cast<std::size_t>(px / tile_side)] = 1U;
            }
            if (h.interlace == 0U) {
                // Reuse already decoded samples, including every source column and row.
                overview.push_row(y,[&strip,y](int x) noexcept {
                    return strip[static_cast<std::size_t>(x/tile_side)][
                        static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)];
                });
            }
            previous.swap(row);
            ++seen_rows;
            if (progress && (seen_rows % 128U == 0U || seen_rows == total_rows))
                progress(static_cast<unsigned>(seen_rows * 100U / total_rows));
        }
        flush();
    }
    stream.finish();
    if (h.interlace != 0U) {
        // Reconstruct sequential source rows only after all seven Adam7 passes.
        for (int ty=0;ty<image->tile_rows();++ty) {
            if (stop.stop_requested()) throw std::runtime_error("PNG preview cancelled");
            for (int tx=0;tx<tile_cols;++tx) {
                auto& tile=strip[static_cast<std::size_t>(tx)];
                if (image->has_written_tile(tx,ty)) tile=image->tile(tx,ty);
                else tile.fill(0);
            }
            const int end=std::min(h.height,(ty+1)*tile_side);
            for (int y=ty*tile_side;y<end;++y) {
                if (stop.stop_requested()) throw std::runtime_error("PNG preview cancelled");
                // Integrate a complete reconstructed source row from the retained tile strip.
                overview.push_row(y,[&strip,y](int x) noexcept {
                    return strip[static_cast<std::size_t>(x/tile_side)][
                        static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)];
                });
            }
        }
    }
    overview.finish();
    return {std::move(image), std::move(preview), h.bit_depth == 16U};
}

// Read one unscaled PNG code, retaining both bytes of 16-bit samples.
[[nodiscard]] unsigned native_code(const Header& h,const std::vector<Byte>& row,std::size_t x,unsigned c) noexcept {
    if (h.bit_depth!=16U) return sample(h,row,x,c);
    const auto offset=(x*h.channels+c)*2U;
    return (static_cast<unsigned>(row[offset])<<8U)|row[offset+1U];
}
// Expand exact sample codes to straight RGBA16; transparency keys use unscaled codes.
[[nodiscard]] bps::Pixel native_pixel(const Header& h,const std::vector<Byte>& row,std::size_t x) {
    const auto first=native_code(h,row,x,0);
    if (h.color==3U) {
        if (first>=h.palette_size) throw std::invalid_argument("Invalid PNG palette index");
        const auto color=h.palette[first];
        return bps::rgba8(static_cast<Byte>(color>>16U),static_cast<Byte>(color>>8U),static_cast<Byte>(color),
            first<h.transparency.size()?h.transparency[first]:Byte{255});
    }
    const unsigned maximum=(1U<<h.bit_depth)-1U;
    // All supported PNG sample ranges divide 65535 exactly.
    const auto expand=[maximum](unsigned code) noexcept {return static_cast<std::uint16_t>(code*(65535U/maximum));};
    // Read a validated two-byte transparency key without narrowing the sample.
    const auto key=[&h](unsigned channel) noexcept {
        return (static_cast<unsigned>(h.transparency[channel*2U])<<8U)|h.transparency[channel*2U+1U];
    };
    if (h.color==0U||h.color==4U) {
        const auto gray=expand(first);
        const auto alpha=h.color==4U?expand(native_code(h,row,x,1)):static_cast<std::uint16_t>(
            h.transparency.size()==2U&&key(0)==first?0U:65535U);
        return {gray,gray,gray,alpha};
    }
    const auto green=native_code(h,row,x,1),blue=native_code(h,row,x,2);
    const auto alpha=h.color==6U?expand(native_code(h,row,x,3)):static_cast<std::uint16_t>(
        h.transparency.size()==6U&&key(0)==first&&key(1)==green&&key(2)==blue?0U:65535U);
    return {expand(first),expand(green),expand(blue),alpha};
}
// Decode one PNG into disk-backed RGBA16 without the editor's eight-bit preview conversion.
[[nodiscard]] std::unique_ptr<bps::Image> decode_native_rows(Chunks& chunks,const Header& h,std::size_t cache_mib,std::stop_token stop) {
    auto image=std::make_unique<bps::Image>(h.width,h.height,cache_mib);
    const int cols=image->columns();
    // One tile-row strip bounds staging independently of image height.
    std::vector<bps::Tile> strip(static_cast<std::size_t>(cols),bps::Tile(bps::tile_count));
    std::vector<Byte> touched(static_cast<std::size_t>(cols));
    IdatBytes data(chunks);Inflate stream(data);
    const int passes=h.interlace?7:1;
    for (int p=0;p<passes;++p) {
        const Pass pass=h.interlace?adam7[static_cast<std::size_t>(p)]:Pass{};
        const int columns=pass_count(h.width,pass.x,pass.dx);
        if (!columns||pass.y>=h.height) continue;
        const auto pitch=(static_cast<std::size_t>(columns)*h.channels*h.bit_depth+7U)/8U;
        const unsigned bpp=std::max(1U,h.channels*h.bit_depth/8U);
        std::vector<Byte> previous(pitch),row(pitch);
        int strip_y=-1;
        // Flush only tiles with newly decoded nonzero samples; other passes remain intact.
        const auto flush=[&]() {
            if (strip_y<0) return;
            for (int tx=0;tx<cols;++tx) if (touched[static_cast<std::size_t>(tx)]) {
                bps::bigtiff::detail::cancel(stop);image->write_tile(tx,strip_y,strip[static_cast<std::size_t>(tx)]);
            }
        };
        for (int y=pass.y;y<h.height;y+=pass.dy) {
            bps::bigtiff::detail::cancel(stop);
            const int ty=y/bps::tile_size;
            if (ty!=strip_y) {
                flush();strip_y=ty;std::fill(touched.begin(),touched.end(),Byte{0});
                for (int tx=0;tx<cols;++tx) {
                    auto& tile=strip[static_cast<std::size_t>(tx)];
                    if (h.interlace&&p>0) image->read_tile(tx,ty,tile);
                    else std::fill(tile.begin(),tile.end(),bps::Pixel{});
                }
            }
            const auto filter=stream.next();for (auto& b:row) b=stream.next();
            unfilter(row,previous,bpp,filter);
            for (int x=0;x<columns;++x) {
                const int px=pass.x+x*pass.dx;
                const auto value=native_pixel(h,row,static_cast<std::size_t>(x));
                const auto tx=static_cast<std::size_t>(px/bps::tile_size);
                strip[tx][static_cast<std::size_t>(y%bps::tile_size)*bps::tile_size+static_cast<unsigned>(px%bps::tile_size)]=value;
                touched[tx]|=value!=bps::Pixel{};
            }
            previous.swap(row);
        }
        flush();
    }
    stream.finish();bps::bigtiff::detail::cancel(stop);return image;
}
// Read a bounded iCCP chunk and validate its exact decompressed RGB ICC header.
[[nodiscard]] std::vector<Byte> native_icc(Chunks& chunks,const Header& h,std::stop_token stop) {
    if (h.color==0U||h.color==4U) throw std::invalid_argument("Gray ICC cannot be attached unchanged to RGBA16");
    constexpr std::size_t compressed_limit=bps::bigtiff::profile_limit+262144U;
    const auto n=chunks.remaining();
    if (n<4U||n>compressed_limit) throw std::length_error("PNG ICC compressed extent exceeds budget");
    std::string payload(n,'\0');chunks.data(reinterpret_cast<Byte*>(payload.data()),n);
    const auto zero=payload.find('\0');
    if (zero==std::string::npos||zero<1U||zero>79U||zero+2U>=payload.size()||payload[zero+1U]!=0)
        throw std::invalid_argument("Invalid PNG ICC name or compression method");
    bool space=true;
    for (std::size_t i=0;i<zero;++i) {
        const auto c=static_cast<Byte>(payload[i]);
        if (c<32U||(c>126U&&c<161U)||(c==32U&&space)) throw std::invalid_argument("Invalid PNG ICC name");
        space=c==32U;
    }
    if (space) throw std::invalid_argument("Invalid PNG ICC name");
    MemoryBytes bytes(std::string_view(payload).substr(zero+2U));Inflate stream(bytes);std::vector<Byte> profile;
    while (const auto value=stream.next_optional()) {
        if (profile.size()>=bps::bigtiff::profile_limit) throw std::length_error("Inflated PNG ICC exceeds profile budget");
        if ((profile.size()&65535U)==0U) bps::bigtiff::detail::cancel(stop);
        profile.push_back(*value);
    }
    stream.finish();if (profile.empty()) throw std::invalid_argument("Empty PNG ICC profile");
    bps::bigtiff::detail::validate_profile(profile);return profile;
}

} // namespace

// Decode exactly the caller-declared extent; reject extra bytes and truncated data.
void inflate_exact(std::span<const unsigned char> compressed,std::span<unsigned char> decoded,
                   bool raw,std::stop_token stop) {
    bps::bigtiff::detail::cancel(stop);
    if(compressed.empty())throw std::invalid_argument("Empty compressed stream");
    MemoryBytes bytes(std::string_view(reinterpret_cast<const char*>(compressed.data()),compressed.size()));
    Inflate stream(bytes,raw);
    for(std::size_t i=0;i<decoded.size();++i){
        if((i&65535U)==0U)bps::bigtiff::detail::cancel(stop);
        decoded[i]=stream.next();
    }
    stream.finish();bps::bigtiff::detail::cancel(stop);
}

// Decode a bounded ancillary zlib payload, including wrapper checksum and exact stream length.
std::string inflate_png_text(std::string_view compressed) {
    if (compressed.size()>65536U) throw std::invalid_argument("Compressed PNG text exceeds input budget");
    MemoryBytes bytes(compressed);Inflate stream(bytes);std::string result;
    while (const auto value=stream.next_optional()) {
        if (result.size()>=ExportMetadata::field_limit) throw std::invalid_argument("Inflated PNG text exceeds field budget");
        result.push_back(static_cast<char>(*value));
    }
    stream.finish();return result;
}

// Validate the common PNG container and delegate decoded sample representation and ancillary policy.
template<class Decode,class Ancillary>
[[nodiscard]] auto read_png_container(std::istream& input,std::stop_token stop,int max_side,Decode decode,Ancillary ancillary) {
    constexpr std::array<Byte, 8> signature{137,80,78,71,13,10,26,10};
    std::array<Byte, 8> found{};
    exact(input, found.data(), found.size());
    if (found != signature) throw std::invalid_argument("Invalid PNG signature");
    Chunks chunks(input);
    chunks.next();
    if (!chunks.is("IHDR") || chunks.remaining() != 13U)
        throw std::invalid_argument("PNG must start with a 13-byte IHDR");
    std::array<Byte, 13> header_bytes{};
    chunks.data(header_bytes.data(), header_bytes.size());
    chunks.finish();
    Header header = parse_header(header_bytes);
    if (max_side<1 || header.width>max_side || header.height>max_side)
        throw std::invalid_argument("PNG dimensions exceed import limit");
    bool have_palette = false, have_transparency = false, found_data = false;
    for (;;) {
        if (stop.stop_requested()) throw std::runtime_error("PNG import cancelled");
        chunks.next();
        if (chunks.is("IDAT")) { found_data = true; break; }
        if (chunks.is("PLTE")) {
            const std::uint32_t length = chunks.remaining();
            if (have_palette || length == 0U || length > 768U || length % 3U != 0U ||
                header.color == 0U || header.color == 4U)
                throw std::invalid_argument("Invalid PNG palette chunk");
            std::array<Byte, 768> bytes{};
            chunks.data(bytes.data(), length);
            header.palette_size = length / 3U;
            for (std::size_t i = 0; i < header.palette_size; ++i) {
                const std::size_t offset = i * 3U;
                header.palette[i] = rgba(bytes[offset], bytes[offset + 1U], bytes[offset + 2U]);
            }
            have_palette = true;
        } else if (chunks.is("tRNS")) {
            const unsigned size = header.color == 3U ? header.palette_size :
                                  header.color == 0U ? 2U : header.color == 2U ? 6U : 0U;
            const auto count = chunks.remaining();
            if (have_transparency || size == 0U || count > size ||
                (header.color != 3U && count != size) ||
                (header.color == 3U && !have_palette))
                throw std::invalid_argument("Invalid PNG transparency chunk");
            header.transparency.resize(count);
            chunks.data(header.transparency.data(), count);
            have_transparency = true;
        } else {
            if (chunks.critical()) throw std::invalid_argument("Unknown critical PNG chunk");
            ancillary(chunks,header,false);
        }
        chunks.finish();
    }
    if (!found_data || (header.color == 3U && (!have_palette ||
        header.palette_size > (1U << header.bit_depth))))
        throw std::invalid_argument("PNG indexed color requires a valid palette");
    auto decoded=decode(chunks,header);
    bool ended = false;
    for (;;) {
        if (chunks.is("IEND")) {
            if (chunks.remaining() != 0U) throw std::invalid_argument("Invalid PNG end chunk");
            chunks.finish();
            chunks.end_of_file();
            ended = true;
            break;
        }
        if (chunks.critical()) throw std::invalid_argument("Unknown critical PNG chunk after IDAT");
        if (stop.stop_requested()) throw std::runtime_error("PNG import cancelled");
        ancillary(chunks,header,true);
        chunks.finish();
        chunks.next();
    }
    if (!ended) throw std::invalid_argument("PNG lacks an end chunk");
    return decoded;
}

// Import valid PNG images using the established eight-bit editor pipeline.
LoadedImage read_png_stream(std::istream& input,std::size_t cache_bytes,std::stop_token stop,
                            const std::function<void(unsigned)>& progress,int max_side) {
    if (cache_bytes<sizeof(Tile)) throw std::invalid_argument("PNG cache budget is below one tile");
    // Retain the established editor representation and preview.
    auto decoded=read_png_container(input,stop,max_side,[&](Chunks& chunks,Header& h) {
        return decode_rows(chunks,h,cache_bytes,stop,progress);
    },[](Chunks& chunks,const Header&,bool) {chunks.skip();}); // Ordinary editor ignores unmanaged ancillary chunks.
    if (progress) progress(100U);
    return decoded;
}

// Import native samples and supported opaque RGB ICC data; reject unsupported animation/HDR signaling.
bps::bigtiff::Raster read_native_png_stream(std::istream& input,std::stop_token stop,std::size_t cache_mib) {
    std::vector<Byte> profile;
    // Decode the sample plane only after all pre-IDAT metadata have been checked.
    auto image=read_png_container(input,stop,max_dimension,[&](Chunks& chunks,const Header& h) {
        return decode_native_rows(chunks,h,cache_mib,stop);
    },[&](Chunks& chunks,const Header& h,bool after_data) {
        // Do not silently flatten animations or disregard HDR color signaling in native conversions.
        if (chunks.is("acTL")||chunks.is("fcTL")||chunks.is("fdAT")) throw std::invalid_argument("Native PNG conversion does not flatten APNG");
        if (chunks.is("cICP")||chunks.is("mDCV")||chunks.is("cLLI")) throw std::invalid_argument("Native PNG conversion does not preserve HDR signaling");
        if (chunks.is("iCCP")) {
            if (after_data||!profile.empty()) throw std::invalid_argument("Invalid PNG ICC chunk placement");
            profile=native_icc(chunks,h,stop);
        } else chunks.skip();
    });
    bps::bigtiff::detail::cancel(stop);return {std::move(image),std::move(profile)};
}

} // namespace cs
