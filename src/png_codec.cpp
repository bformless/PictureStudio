#include "png_codec.hpp"
#include "png_reader.hpp"
#include "native_png.hpp"
#include "deflate20.hpp"

#include "raster.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <ios>
#include <limits>
#include <memory>
#include <ostream>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>
#include <unordered_map>
#include <vector>


// Keep PNG compression definitions in this translation unit for legacy MSVC projects.
namespace cs::detail {
namespace {

// Generate the CRC-32 lookup table from the standardized reversed polynomial.
[[nodiscard]] constexpr std::array<std::uint32_t, 256> make_crc_table() noexcept {
    std::array<std::uint32_t, 256> result{};
    for (std::size_t i = 0; i < result.size(); ++i) {
        std::uint32_t crc = static_cast<std::uint32_t>(i);
        for (unsigned bit = 0; bit < 8U; ++bit)
            crc = (crc >> 1U) ^ ((crc & 1U) != 0U ? 0xedb88320U : 0U);
        result.at(i) = crc;
    }
    return result;
}

// Precompute eight slicing tables for portable, endian-independent CRC-32 batches.
[[nodiscard]] constexpr std::array<std::array<std::uint32_t, 256>, 8> make_crc_slices() noexcept {
    std::array<std::array<std::uint32_t, 256>, 8> result{};
    result[0] = make_crc_table();
    for (std::size_t slice = 1; slice < result.size(); ++slice)
        for (std::size_t i = 0; i < result[slice].size(); ++i) {
            const auto c = result[slice - 1U][i];
            result[slice][i] = result[0][c & 255U] ^ (c >> 8U);
        }
    return result;
}

constexpr auto crc_slices = make_crc_slices();


struct EncodedNumber {
    unsigned symbol = 0;
    unsigned extra = 0;
    unsigned bits = 0;
};

// Map one 3..258 byte match to the DEFLATE length alphabet.
[[nodiscard]] EncodedNumber length_code(unsigned value) noexcept {
    for (std::size_t i = length_base.size(); i-- > 0U;) {
        if (value >= length_base[i])
            return {257U + static_cast<unsigned>(i), value - length_base[i], length_extra[i]};
    }
    return {};
}

// Map one 1..32768 byte backward distance to the DEFLATE distance alphabet.
[[nodiscard]] EncodedNumber distance_code(unsigned value) noexcept {
    for (std::size_t i = distance_base.size(); i-- > 0U;) {
        if (value >= distance_base[i])
            return {static_cast<unsigned>(i), value - distance_base[i], distance_extra[i]};
    }
    return {};
}

// Reverse the prefix bits used for canonical Huffman codes in a DEFLATE stream.
[[nodiscard]] unsigned reverse_bits(unsigned value, unsigned count) noexcept {
    unsigned reversed = 0;
    for (unsigned i = 0; i < count; ++i) {
        reversed = (reversed << 1U) | (value & 1U);
        value >>= 1U;
    }
    return reversed;
}

template<std::size_t N>
struct Huffman {
    std::array<Byte, N> lengths{};
    std::array<std::uint16_t, N> codes{};

    // Populate canonical, bit-reversed codes from valid bounded code lengths.
    void canonical() noexcept {
        std::array<unsigned, 16> counts{};
        for (Byte n : lengths) if (n != 0U) ++counts[n];
        std::array<unsigned, 16> next{};
        std::uint64_t code = 0U;
        for (unsigned bits = 1; bits <= 15U; ++bits) {
            code = (code + counts[bits - 1U]) << 1U;
            next[bits] = static_cast<unsigned>(code);
        }
        for (std::size_t i = 0; i < N; ++i) {
            const unsigned width = lengths[i];
            if (width != 0U)
                codes[i] = static_cast<std::uint16_t>(reverse_bits(next[width]++, width));
        }
    }
};

template<std::size_t N>
// Construct a Huffman code; reject distributions that exceed the DEFLATE bit limit.
[[nodiscard]] bool build_huffman(const std::array<std::uint32_t, N>& frequencies,
                                 unsigned max_bits, Huffman<N>& result) {
    struct Node {
        std::uint64_t frequency = 0;
        int left = -1;
        int right = -1;
        int symbol = -1;
    };
    std::vector<Node> nodes;
    nodes.reserve(N * 2U);
    using QueueEntry = std::pair<std::uint64_t, int>;
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<>> queue;
    for (std::size_t i = 0; i < N; ++i) {
        if (frequencies[i] == 0U) continue;
        const int index = static_cast<int>(nodes.size());
        nodes.push_back({frequencies[i], -1, -1, static_cast<int>(i)});
        queue.emplace(nodes.back().frequency, index);
    }
    if (queue.size() < 2U) return false;
    while (queue.size() > 1U) {
        const auto first = queue.top(); queue.pop();
        const auto second = queue.top(); queue.pop();
        const int index = static_cast<int>(nodes.size());
        nodes.push_back({first.first + second.first, first.second, second.second, -1});
        queue.emplace(nodes.back().frequency, index);
    }
    std::vector<std::pair<int, unsigned>> stack;
    stack.reserve(nodes.size());
    stack.emplace_back(queue.top().second, 0U);
    while (!stack.empty()) {
        const auto [index, depth] = stack.back();
        stack.pop_back();
        const Node& node = nodes[static_cast<std::size_t>(index)];
        if (node.symbol >= 0) {
            if (depth > max_bits) return false;
            result.lengths[static_cast<std::size_t>(node.symbol)] = static_cast<Byte>(depth);
        } else {
            stack.emplace_back(node.left, depth + 1U);
            stack.emplace_back(node.right, depth + 1U);
        }
    }
    result.canonical();
    return true;
}

// Initialize the fixed Huffman alphabets defined by RFC 1951 section 3.2.6.
[[nodiscard]] const std::pair<Huffman<288>, Huffman<32>>& fixed_tables() {
    static const auto tables = [] {
        std::pair<Huffman<288>, Huffman<32>> pair;
        for (unsigned i = 0; i < 288U; ++i)
            pair.first.lengths[i] = static_cast<Byte>(i <= 143U ? 8U : i <= 255U ? 9U : i <= 279U ? 7U : 8U);
        pair.second.lengths.fill(5U);
        pair.first.canonical();
        pair.second.canonical();
        return pair;
    }();
    return tables;
}

struct Run {
    unsigned symbol = 0;
    unsigned extra = 0;
    unsigned bits = 0;
};

// Run-length encode the dynamic Huffman code-length alphabet.
[[nodiscard]] std::vector<Run> length_runs(const std::vector<Byte>& input) {
    std::vector<Run> result;
    result.reserve(input.size());
    for (std::size_t i = 0; i < input.size();) {
        const Byte value = input[i];
        std::size_t end = i + 1U;
        while (end < input.size() && input[end] == value) ++end;
        std::size_t run = end - i;
        if (value == 0U) {
            while (run >= 11U) {
                const auto count = std::min<std::size_t>(run, 138U);
                result.push_back({18U, static_cast<unsigned>(count - 11U), 7U});
                run -= count;
            }
            if (run >= 3U) {
                const auto count = std::min<std::size_t>(run, 10U);
                result.push_back({17U, static_cast<unsigned>(count - 3U), 3U});
                run -= count;
            }
            while (run != 0U) { result.push_back({0U, 0U, 0U}); --run; }
        } else {
            result.push_back({value, 0U, 0U});
            --run;
            while (run >= 3U) {
                const auto count = std::min<std::size_t>(run, 6U);
                result.push_back({16U, static_cast<unsigned>(count - 3U), 2U});
                run -= count;
            }
            while (run != 0U) { result.push_back({value, 0U, 0U}); --run; }
        }
        i = end;
    }
    return result;
}

struct DynamicTables {
    Huffman<286> lit;
    Huffman<30> dist;
    Huffman<19> code_length;
    std::vector<Run> runs;
    unsigned hlit = 257;
    unsigned hdist = 1;
    unsigned hclen = 4;
    std::uint64_t overhead = 0;
};

// Build bounded dynamic alphabets and their serialized description.
[[nodiscard]] bool dynamic_tables(const std::array<std::uint32_t, 286>& literals,
                                   const std::array<std::uint32_t, 30>& distances,
                                   DynamicTables& table) {
    // These local frequency copies are intentionally modified without altering the input histograms.
    std::array<std::uint32_t, 286> lit_freq = literals;
    std::array<std::uint32_t, 30> dist_freq = distances;
    lit_freq[256U] = std::max(1U, lit_freq[256U]);
    if (std::count_if(lit_freq.begin(), lit_freq.end(), [](auto value) { return value != 0U; }) < 2)
        ++lit_freq[0U];
    if (std::count_if(dist_freq.begin(), dist_freq.end(), [](auto value) { return value != 0U; }) < 2) {
        ++dist_freq[dist_freq[0U] == 0U ? 0U : 1U];
        if (dist_freq[0U] == 0U || dist_freq[1U] == 0U)
            ++dist_freq[dist_freq[0U] == 0U ? 0U : 1U];
    }
    if (!build_huffman(lit_freq, 15U, table.lit) || !build_huffman(dist_freq, 15U, table.dist))
        return false;
    for (unsigned i = 286U; i-- > 257U;) {
        if (table.lit.lengths[i] != 0U) { table.hlit = i + 1U; break; }
    }
    for (unsigned i = 30U; i-- > 1U;) {
        if (table.dist.lengths[i] != 0U) { table.hdist = i + 1U; break; }
    }
    std::vector<Byte> concat;
    concat.reserve(static_cast<std::size_t>(table.hlit) + table.hdist);
    concat.insert(concat.end(), table.lit.lengths.begin(), table.lit.lengths.begin() + table.hlit);
    concat.insert(concat.end(), table.dist.lengths.begin(), table.dist.lengths.begin() + table.hdist);
    table.runs = length_runs(concat);
    std::array<std::uint32_t, 19> freq{};
    for (const auto& run : table.runs) ++freq[run.symbol];
    if (std::count_if(freq.begin(), freq.end(), [](auto value) { return value != 0U; }) < 2)
        ++freq[freq[0U] == 0U ? 0U : 1U];
    if (!build_huffman(freq, 7U, table.code_length)) return false;
    table.hclen = 19U;
    while (table.hclen > 4U && table.code_length.lengths[code_length_order[table.hclen - 1U]] == 0U)
        --table.hclen;
    table.overhead = 3U + 5U + 5U + 4U + static_cast<std::uint64_t>(table.hclen) * 3U;
    for (const auto& run : table.runs)
        table.overhead += static_cast<std::uint64_t>(table.code_length.lengths[run.symbol]) + run.bits;
    return true;
}

// Hash three input bytes to index a bounded LZ77 dictionary chain.
[[nodiscard]] std::size_t hash3(const std::vector<Byte>& bytes, std::size_t i) noexcept {
    const std::size_t a = bytes[i];
    const std::size_t b = bytes[i + 1U];
    const std::size_t c = bytes[i + 2U];
    return ((a * 251U) ^ (b * 769U) ^ (c * 1619U)) & 32767U;
}

} // namespace

// Continue the PNG CRC-32 calculation, with an initial accumulator of 0xffffffff.
std::uint32_t crc32_update(std::uint32_t crc, const Byte* data, std::size_t size) noexcept {
    // Eight independent table slices reduce the per-byte dependency chain.
    // Assemble words explicitly to preserve identical behavior on big-endian hosts.
    while (size >= 8U) {
        const std::uint32_t lo = crc ^ static_cast<std::uint32_t>(data[0]) ^
                                 (static_cast<std::uint32_t>(data[1]) << 8U) ^
                                 (static_cast<std::uint32_t>(data[2]) << 16U) ^
                                 (static_cast<std::uint32_t>(data[3]) << 24U);
        crc = crc_slices[7][lo & 255U] ^ crc_slices[6][(lo >> 8U) & 255U] ^
              crc_slices[5][(lo >> 16U) & 255U] ^ crc_slices[4][lo >> 24U] ^
              crc_slices[3][data[4]] ^ crc_slices[2][data[5]] ^
              crc_slices[1][data[6]] ^ crc_slices[0][data[7]];
        data += 8U;
        size -= 8U;
    }
    for (std::size_t i = 0; i < size; ++i)
        crc = crc_slices[0][(crc ^ data[i]) & 255U] ^ (crc >> 8U);
    return crc;
}

// Write a standards-conforming RFC 1950 header without linking to zlib.
PngDeflateEncoder::PngDeflateEncoder(unsigned level, std::function<void(const Byte*, std::size_t)> emit)
    : level_(level), emit_(std::move(emit)) {
    if (level > 9U || !emit_) throw std::invalid_argument("Invalid portable compression settings");
    pending_.reserve(block_size_);
    history_.reserve(block_size_);
    constexpr unsigned cmf = 0x78U;
    const unsigned priority = level == 0U ? 0U : level < 4U ? 1U : level < 7U ? 2U : 3U;
    const unsigned flg = (priority << 6U) + (31U - ((cmf << 8U) + (priority << 6U)) % 31U) % 31U;
    output_byte(static_cast<Byte>(cmf));
    output_byte(static_cast<Byte>(flg));
}

// Add one output byte to the 32 KiB IDAT staging buffer.
void PngDeflateEncoder::output_byte(Byte value) {
    output_[output_used_++] = value;
    if (output_used_ == output_.size()) flush_bytes();
}

// Forward fully produced compressed bytes to the PNG chunk writer.
void PngDeflateEncoder::flush_bytes() {
    if (output_used_ != 0U) emit_(output_.data(), output_used_);
    output_used_ = 0U;
}

// Write up to 16 least-significant bits without host-endian assumptions.
void PngDeflateEncoder::bits(unsigned value, unsigned count) {
    if (count > 16U) throw std::logic_error("Invalid DEFLATE bit width");
    bit_buffer_ |= static_cast<std::uint64_t>(value & ((1U << count) - 1U)) << bit_count_;
    bit_count_ += count;
    while (bit_count_ >= 8U) {
        output_byte(static_cast<Byte>(bit_buffer_ & 255U));
        bit_buffer_ >>= 8U;
        bit_count_ -= 8U;
    }
}

// Align stored-block boundaries and the final Adler-32 trailer to whole bytes.
void PngDeflateEncoder::align_byte() {
    if (bit_count_ != 0U) bits(0U, 8U - bit_count_);
}

// Stream Adler-32 and bound pending memory to a single DEFLATE block.
void PngDeflateEncoder::push(const Byte* data, std::size_t size) {
    if (finished_) throw std::logic_error("The PNG compressor has already finished");
    if (size != 0U && data == nullptr) throw std::invalid_argument("Null PNG compression input");
    for (std::size_t offset = 0; offset < size;) {
        const std::size_t count = std::min<std::size_t>(size - offset, block_size_ - pending_.size());
        pending_.insert(pending_.end(), data + offset, data + offset + count);
        std::size_t at = 0U;
        while (at < count) {
            const std::size_t batch = std::min<std::size_t>(5552U, count - at);
            for (std::size_t i = 0; i < batch; ++i) {
                adler_a_ += data[offset + at + i];
                adler_b_ += adler_a_;
            }
            adler_a_ %= 65521U;
            adler_b_ %= 65521U;
            at += batch;
        }
        offset += count;
        if (pending_.size() == block_size_) {
            block(pending_.data(), pending_.size(), false);
            pending_.clear();
        }
    }
}

// Complete a final DEFLATE block and append the standard Adler-32 checksum.
void PngDeflateEncoder::finish() {
    if (finished_) throw std::logic_error("PNG compressor finalized twice");
    block(pending_.data(), pending_.size(), true);
    align_byte();
    const std::uint32_t adler = (adler_b_ << 16U) | adler_a_;
    for (int shift = 24; shift >= 0; shift -= 8)
        output_byte(static_cast<Byte>((adler >> static_cast<unsigned>(shift)) & 255U));
    flush_bytes();
    finished_ = true;
}

// Form greedy LZ77 matches, examining no more candidates than the chosen effort budget.
std::vector<PngDeflateEncoder::Token> PngDeflateEncoder::tokenize(const Byte* data, std::size_t size) {
    std::vector<Byte> bytes;
    bytes.reserve(history_.size() + size);
    bytes.insert(bytes.end(), history_.begin(), history_.end());
    bytes.insert(bytes.end(), data, data + size);
    const std::size_t start = history_.size();
    const std::size_t end = bytes.size();
    std::vector<Token> tokens;
    tokens.reserve(size);
    // Reuse a heap-backed dictionary across blocks to avoid a 128 KiB stack frame.
    hash_heads_.assign(32768U, -1);
    auto& head = hash_heads_;
    std::vector<int> predecessor(end, -1);
    const auto insert = [&](std::size_t i) {
        if (i + 2U >= end) return;
        const std::size_t hash = hash3(bytes, i);
        predecessor[i] = head[hash];
        head[hash] = static_cast<int>(i);
    };
    for (std::size_t i = 0; i < start; ++i) insert(i);
    const unsigned probe_limit = level_ < 3U ? 6U : level_ < 5U ? 16U :
                                 level_ < 7U ? 40U : level_ < 9U ? 80U : 128U;
    std::size_t pos = start;
    while (pos < end) {
        unsigned best_length = 0U;
        unsigned best_distance = 0U;
        const std::size_t available = std::min<std::size_t>(258U, end - pos);
        if (available >= 3U) {
            int match = head[hash3(bytes, pos)];
            unsigned probes = 0U;
            while (match >= 0 && probes++ < probe_limit) {
                const auto candidate = static_cast<std::size_t>(match);
                const std::size_t distance = pos - candidate;
                if (distance > 32768U || best_length == available) break;
                if (bytes[candidate] == bytes[pos] &&
                    bytes[candidate + best_length] == bytes[pos + best_length]) {
                    std::size_t len = 1U;
                    while (len < available && bytes[candidate + len] == bytes[pos + len]) ++len;
                    if (len >= 3U && len > best_length) {
                        best_length = static_cast<unsigned>(len);
                        best_distance = static_cast<unsigned>(distance);
                        if (len == available) break;
                    }
                }
                match = predecessor[candidate];
            }
        }
        if (best_length >= 3U) {
            tokens.push_back({static_cast<std::uint16_t>(best_length), static_cast<std::uint16_t>(best_distance)});
            for (unsigned step = 0U; step < best_length; ++step) insert(pos + step);
            pos += best_length;
        } else {
            tokens.push_back({bytes[pos], 0U});
            insert(pos++);
        }
    }
    if (bytes.size() > block_size_)
        history_.assign(bytes.end() - static_cast<std::ptrdiff_t>(block_size_), bytes.end());
    else history_ = std::move(bytes);
    return tokens;
}

// Emit a byte-aligned RFC 1951 stored block and its one's-complement length.
void PngDeflateEncoder::stored(const Byte* data, std::size_t size, bool last) {
    if (size > 65535U) throw std::length_error("DEFLATE stored block is too long");
    bits(last ? 1U : 0U, 1U);
    bits(0U, 2U);
    align_byte();
    const auto len = static_cast<unsigned>(size);
    const unsigned neg = len ^ 65535U;
    output_byte(static_cast<Byte>(len & 255U));
    output_byte(static_cast<Byte>((len >> 8U) & 255U));
    output_byte(static_cast<Byte>(neg & 255U));
    output_byte(static_cast<Byte>((neg >> 8U) & 255U));
    for (std::size_t i = 0; i < size; ++i) output_byte(data[i]);
}

// Compare stored, fixed Huffman and dynamic Huffman costs for one input block.
void PngDeflateEncoder::block(const Byte* data, std::size_t size, bool last) {
    if (level_ == 0U || size == 0U) {
        stored(data, size, last);
        return;
    }
    const auto tokens = tokenize(data, size);
    std::array<std::uint32_t, 286> lit_freq{};
    std::array<std::uint32_t, 30> dist_freq{};
    std::uint64_t extra_bits = 0U;
    for (const auto& token : tokens) {
        if (token.distance == 0U) ++lit_freq[token.value];
        else {
            const auto len = length_code(token.value);
            const auto dist = distance_code(token.distance);
            ++lit_freq[len.symbol];
            ++dist_freq[dist.symbol];
            extra_bits += static_cast<std::uint64_t>(len.bits) + dist.bits;
        }
    }
    ++lit_freq[256U];
    const auto& fixed = fixed_tables();
    const auto huffman_cost = [&](const auto& lit, const auto& dist) {
        std::uint64_t total = 3U + extra_bits;
        for (std::size_t i = 0; i < lit_freq.size(); ++i)
            total += static_cast<std::uint64_t>(lit_freq[i]) * lit.lengths[i];
        for (std::size_t i = 0; i < dist_freq.size(); ++i)
            total += static_cast<std::uint64_t>(dist_freq[i]) * dist.lengths[i];
        return total;
    };
    const std::uint64_t fixed_cost = huffman_cost(fixed.first, fixed.second);
    DynamicTables dynamic;
    const bool dynamic_ok = dynamic_tables(lit_freq, dist_freq, dynamic);
    const std::uint64_t dynamic_cost = dynamic_ok ? huffman_cost(dynamic.lit, dynamic.dist) +
                                       dynamic.overhead - 3U : std::numeric_limits<std::uint64_t>::max();
    const auto pad = (8U - ((bit_count_ + 3U) & 7U)) & 7U;
    const std::uint64_t stored_cost = 3ULL + pad + 32U + static_cast<std::uint64_t>(size) * 8U;
    if (stored_cost <= std::min(fixed_cost, dynamic_cost)) {
        stored(data, size, last);
        return;
    }
    const bool use_dynamic = dynamic_cost < fixed_cost;
    bits(last ? 1U : 0U, 1U);
    bits(use_dynamic ? 2U : 1U, 2U);
    if (use_dynamic) {
        bits(dynamic.hlit - 257U, 5U);
        bits(dynamic.hdist - 1U, 5U);
        bits(dynamic.hclen - 4U, 4U);
        for (unsigned i = 0; i < dynamic.hclen; ++i)
            bits(dynamic.code_length.lengths[code_length_order[i]], 3U);
        for (const auto& run : dynamic.runs) {
            bits(dynamic.code_length.codes[run.symbol], dynamic.code_length.lengths[run.symbol]);
            bits(run.extra, run.bits);
        }
    }
    const auto emit_tokens = [&](const auto& lit, const auto& dist) {
        for (const auto& token : tokens) {
            if (token.distance == 0U) bits(lit.codes[token.value], lit.lengths[token.value]);
            else {
                const auto len = length_code(token.value);
                const auto dis = distance_code(token.distance);
                bits(lit.codes[len.symbol], lit.lengths[len.symbol]);
                bits(len.extra, len.bits);
                bits(dist.codes[dis.symbol], dist.lengths[dis.symbol]);
                bits(dis.extra, dis.bits);
            }
        }
        bits(lit.codes[256U], lit.lengths[256U]);
    };
    if (use_dynamic) emit_tokens(dynamic.lit, dynamic.dist);
    else emit_tokens(fixed.first, fixed.second);
}

} // namespace cs::detail

namespace cs {
namespace {

using Byte = std::uint8_t;

// Store unsigned PNG integers in the mandated network byte order.
void write_u32(std::ostream& out, std::uint32_t number) {
    for (int offset = 24; offset >= 0; offset -= 8)
        out.put(static_cast<char>((number >> static_cast<unsigned>(offset)) & 255U));
}

// Construct a checked PNG chunk; no field is written in host byte order.
void chunk(std::ostream& out, const char* kind, const Byte* data, std::size_t size) {
    if (size > 0x7fffffffU) throw std::length_error("PNG chunk exceeds the specification limit");
    write_u32(out, static_cast<std::uint32_t>(size));
    out.write(kind, 4);
    if (size != 0U) out.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(size));
    std::uint32_t checksum = detail::crc32_update(0xffffffffU, reinterpret_cast<const Byte*>(kind), 4U);
    if (size != 0U) checksum = detail::crc32_update(checksum, data, size);
    write_u32(out, ~checksum);
    if (!out) throw std::runtime_error("PNG output stream write failed");
}

// Validate a short PNG metadata chunk and preserve only explicitly allowed types.
std::vector<std::pair<std::array<char, 5>, std::vector<Byte>>>
read_safe_metadata(const std::wstring& path,bool inspect=false) {
    if (path.empty()) throw std::invalid_argument("PNG metadata preservation requires an original PNG source");
    std::ifstream in(std::filesystem::path(path), std::ios::binary);
    if (!in) throw std::runtime_error("Cannot open original PNG for metadata preservation");
    const std::array<Byte, 8> signature{137, 80, 78, 71, 13, 10, 26, 10};
    for (Byte value : signature) {
        const int ch = in.get();
        if (ch < 0 || static_cast<Byte>(ch) != value)
            throw std::invalid_argument("Metadata source is not a PNG file");
    }
    const auto read_word = [&]() -> std::uint32_t {
        std::uint32_t result = 0;
        for (int j = 0; j < 4; ++j) {
            const int ch = in.get();
            if (ch < 0) throw std::invalid_argument("Truncated PNG metadata source");
            result = (result << 8U) | static_cast<unsigned>(ch);
        }
        return result;
    };
    std::vector<std::pair<std::array<char, 5>, std::vector<Byte>>> chunks;
    std::size_t total_bytes = 0;
    bool header = false, end = false, image_data = false;
    bool physical_resolution_seen = false;
    for (unsigned count = 0; count < 1'000'000U; ++count) {
        const std::uint32_t length = read_word();
        std::array<char, 5> kind{};
        in.read(kind.data(), 4);
        if (!in || length > 0x7fffffffU) throw std::invalid_argument("Invalid PNG metadata chunk header");
        const std::string type(kind.data(), 4);
        if (!header) {
            if (type != "IHDR" || length != 13U)
                throw std::invalid_argument("PNG metadata source is missing its image header");
            header = true;
        }
        const bool allowed = type == "pHYs" || type == "tEXt" ||
                             type == "zTXt" || type == "iTXt" ||
                             (inspect && (type=="IHDR" || type=="gAMA" || type=="sRGB" ||
                              type=="cHRM" || type=="tIME" || type=="acTL" || type=="iCCP" || type=="eXIf"));
        if (allowed && type == "pHYs" && length != 9U)
            throw std::invalid_argument("Invalid PNG pHYs metadata length");
        if (allowed) {
            if (chunks.size() >= 128U)
                throw std::invalid_argument("Too many PNG metadata chunks to preserve");
            if (type == "pHYs") {
                if (physical_resolution_seen)
                    throw std::invalid_argument("Duplicated PNG physical-resolution metadata");
                physical_resolution_seen = true;
            }
            constexpr std::size_t max_chunk = 65536U;
            constexpr std::size_t max_total = 1048576U;
            if (length > max_chunk || total_bytes + length > max_total)
                throw std::invalid_argument("PNG metadata exceeds the safe preservation budget");
            std::vector<Byte> bytes(length);
            if (length != 0U) in.read(reinterpret_cast<char*>(bytes.data()), length);
            if (!in) throw std::invalid_argument("Truncated PNG metadata");
            std::uint32_t crc = detail::crc32_update(0xffffffffU, reinterpret_cast<const Byte*>(kind.data()), 4U);
            if (length != 0U) crc = detail::crc32_update(crc, bytes.data(), bytes.size());
            if (read_word() != ~crc)
                throw std::invalid_argument("Invalid PNG metadata CRC");
            chunks.emplace_back(kind, std::move(bytes));
            total_bytes += length;
        } else {
            // Skip compressed image data and unsupported ancillary chunks without loading them.
            in.seekg(static_cast<std::streamoff>(length) + 4, std::ios::cur);
            if (!in) throw std::invalid_argument("Truncated PNG metadata source");
        }
        if (type == "IDAT") image_data = true;
        if (type == "IEND") { end = true; break; }
    }
    if (!header || !image_data || !end) throw std::invalid_argument("Incomplete PNG metadata source");
    return chunks;
}

// Keep a fixed memory budget while serving sequential image rows, including Adam7 passes.
class TileRows {
public:
    TileRows(int width, int height, const TileSupplier& supply)
        : width_(width), height_(height), supply_(supply) {
        constexpr std::size_t limit = 8U * 1024U * 1024U;
        if (width_ <= 0 || height_ <= 0) throw std::invalid_argument("Invalid PNG tile dimensions");
        const std::size_t row_bytes = static_cast<std::size_t>(width_) * sizeof(Pixel);
        const std::size_t wanted = std::max<std::size_t>(1U, limit / row_bytes);
        const std::size_t bounded = std::min(wanted, static_cast<std::size_t>(tile_side));
        rows_per_band_ = static_cast<unsigned>(std::bit_floor(bounded));
        pixels_.resize(static_cast<std::size_t>(rows_per_band_) * static_cast<std::size_t>(width_));
    }

    // Return one row valid until the next band reload.
    [[nodiscard]] const Pixel* row(int y) {
        if (y < 0 || y >= height_) throw std::out_of_range("Invalid PNG source row");
        const int origin = (y / static_cast<int>(rows_per_band_)) * static_cast<int>(rows_per_band_);
        if (origin != loaded_origin_) load(origin);
        return pixels_.data() + static_cast<std::size_t>(y - origin) * static_cast<std::size_t>(width_);
    }

private:
    int width_;
    int height_;
    const TileSupplier& supply_;
    unsigned rows_per_band_ = 1;
    int loaded_origin_ = -1;
    std::vector<Pixel> pixels_;
    Tile scratch_{};

    // Assemble a bounded raster strip in contiguous row-major order.
    void load(int first) {
        const int final_y = std::min(height_, first + static_cast<int>(rows_per_band_));
        for (int ty = first / tile_side; ty <= (final_y - 1) / tile_side; ++ty) {
            const int top = std::max(first, ty * tile_side);
            const int bottom = std::min(final_y, (ty + 1) * tile_side);
            for (int tx = 0; tx < (width_ + tile_side - 1) / tile_side; ++tx) {
                const Tile& tile = supply_(tx, ty, scratch_);
                const int first_x = tx * tile_side;
                const int n = std::min(tile_side, width_ - first_x);
                for (int y = top; y < bottom; ++y) {
                    const Pixel* source = tile.data() + static_cast<std::size_t>(y % tile_side) * tile_side;
                    Pixel* dest = pixels_.data() + static_cast<std::size_t>(y - first) * static_cast<std::size_t>(width_) +
                                  static_cast<std::size_t>(first_x);
                    std::copy_n(source, n, dest);
                }
            }
        }
        loaded_origin_ = first;
    }
};

// Check the alpha channel independently of export color selection and without losing pixels.
[[nodiscard]] bool completely_opaque(int width, int height, const TileSupplier& supply,
                                    std::stop_token stop) {
    // Keep the 256-KiB supplier tile outside the small PNG export stack frame.
    auto scratch = std::make_unique<Tile>();
    for (int ty = 0; ty < (height + tile_side - 1) / tile_side; ++ty) {
        for (int tx = 0; tx < (width + tile_side - 1) / tile_side; ++tx) {
            if (stop.stop_requested()) throw std::runtime_error("PNG export cancelled");
            const Tile& source = supply(tx, ty, *scratch);
            const int rows = std::min(tile_side, height - ty * tile_side);
            const int columns = std::min(tile_side, width - tx * tile_side);
            for (int y = 0; y < rows; ++y) {
                const Pixel* row = source.data() + static_cast<std::size_t>(y) * tile_side;
                for (int x = 0; x < columns; ++x)
                    if ((row[x] >> 24U) != 255U) return false;
            }
        }
    }
    return true;
}

// Return a rounded Paeth prediction of three neighboring reconstructed bytes.
[[nodiscard]] unsigned paeth(unsigned left, unsigned up, unsigned upper_left) noexcept {
    const int p = static_cast<int>(left) + static_cast<int>(up) - static_cast<int>(upper_left);
    const int da = std::abs(p - static_cast<int>(left));
    const int db = std::abs(p - static_cast<int>(up));
    const int dc = std::abs(p - static_cast<int>(upper_left));
    return da <= db && da <= dc ? left : (db <= dc ? up : upper_left);
}

// Apply one PNG filter and optionally measure signed residual magnitude.
[[nodiscard]] std::uint64_t filter_row(std::vector<Byte>& dest, const std::vector<Byte>& current,
                                       const std::vector<Byte>& previous, unsigned channels,
                                       unsigned type) {
    std::uint64_t cost = 0;
    for (std::size_t j = 0; j < current.size(); ++j) {
        const unsigned a = j < channels ? 0U : current[j - channels];
        const unsigned b = previous[j];
        const unsigned c = j < channels ? 0U : previous[j - channels];
        const unsigned predictor = type == 0U ? 0U : type == 1U ? a : type == 2U ? b :
                                   type == 3U ? (a + b) / 2U : paeth(a, b, c);
        const unsigned delta = (static_cast<unsigned>(current[j]) - predictor) & 255U;
        dest[j] = static_cast<Byte>(delta);
        cost += std::min(delta, 256U - delta);
    }
    return cost;
}

// Count Adam7 image samples without signed overflow or oversized allocation.
[[nodiscard]] int sample_count(int extent, int first, int step) noexcept {
    return extent <= first ? 0 : 1 + (extent - first - 1) / step;
}

} // namespace

// Replace managed text in a new file without decoding IDAT or animation frames.
void copy_png_metadata(const std::filesystem::path& source,const std::filesystem::path& target,
                       const ExportMetadata& fields,std::stop_token stop) {
    using bps::bigtiff::detail::cancel;
    cancel(stop);
    fields.validate();
    if (!fields.edit || std::filesystem::exists(target))
        throw std::invalid_argument("Enable embedding and select a new PNG filename");
    std::ifstream in(source,std::ios::binary);
    constexpr std::array<Byte,8> signature{137,80,78,71,13,10,26,10};
    for (auto v:signature) if (in.get()!=v) throw std::invalid_argument("Select a PNG source");
    bps::bigtiff::detail::Staging stage(target);
    std::ofstream out(stage.path(),std::ios::binary);
    out.write(reinterpret_cast<const char*>(signature.data()),8);
    // Decode lengths and checksums without depending on host endianness.
    const auto word=[&in] {
        std::uint32_t v=0;
        for (int i=0;i<4;++i) {
            const int c=in.get();
            if (c<0) throw std::runtime_error("Truncated PNG chunk");
            v=(v<<8U)|unsigned(c);
        }
        return v;
    };
    bool pixels=false,ended=false;
    std::vector<Byte> block(65536);
    for (unsigned index=0;index<1000000U;++index) {
        cancel(stop);
        const auto size=word();
        std::array<char,4> tag{};
        if (!in.read(tag.data(),4) || size>0x7fffffffU) throw std::runtime_error("Invalid PNG chunk");
        const std::string_view type(tag.data(),4);
        if ((type=="IHDR")!=(index==0) || (!index && size!=13) ||
            (type=="IEND" && (size!=0 || !pixels))) throw std::invalid_argument("Invalid PNG chunk order");
        if (type=="IDAT" && !pixels) {
            pixels=true;
            for (std::size_t i=0;i<fields.Count;++i) if (!fields.text[i].empty()) {
                const auto bytes=png_itxt(fields.names[i],fields.text[i]);
                chunk(out,"iTXt",bytes.data(),bytes.size());
            }
        }
        auto crc=detail::crc32_update(0xffffffffU,reinterpret_cast<const Byte*>(tag.data()),4);
        bool replace=false;
        std::uint32_t remaining=size;
        do {
            cancel(stop);
            const auto n=std::min<std::uint32_t>(remaining,65536U);
            if (!in.read(reinterpret_cast<char*>(block.data()),n)) throw std::runtime_error("Truncated PNG data");
            if (remaining==size) {
                if (type=="tEXt" || type=="zTXt" || type=="iTXt") {
                    const std::string_view prefix(reinterpret_cast<const char*>(block.data()),n);
                    const auto end=prefix.find('\0');
                    if (!end || end>79U) throw std::invalid_argument("Invalid PNG keyword");
                    replace=std::find(fields.names.begin(),fields.names.end(),prefix.substr(0,end))!=fields.names.end();
                }
                if (!replace) {write_u32(out,size);out.write(tag.data(),4);}
            }
            crc=detail::crc32_update(crc,block.data(),n);
            if (!replace && !out.write(reinterpret_cast<const char*>(block.data()),n))
                throw std::runtime_error("Cannot write PNG copy");
            remaining-=n;
        } while (remaining);
        if (word()!=~crc) throw std::invalid_argument("PNG checksum mismatch");
        if (!replace) write_u32(out,~crc);
        if (type=="IEND") {ended=true;break;}
    }
    if (!ended || in.peek()!=std::char_traits<char>::eof() || in.bad())
        throw std::invalid_argument("Missing PNG end or trailing data");
    out.close();
    if (!out) throw std::runtime_error("Cannot flush PNG copy");
    cancel(stop);
    std::filesystem::create_hard_link(stage.path(),target);
}

// Read managed fields from valid tEXt, zTXt and iTXt chunks, last occurrence wins.
ExportMetadata read_png_export_metadata(const std::wstring& path) {
    ExportMetadata result;result.edit=true;
    for (const auto& [kind,bytes]:read_safe_metadata(path)) {
        const std::string_view type(kind.data());
        if (bytes.empty() || (type!="tEXt" && type!="zTXt" && type!="iTXt")) continue;
        const std::string_view raw(reinterpret_cast<const char*>(bytes.data()),bytes.size());
        const auto zero=raw.find('\0');if (zero==std::string_view::npos) continue;
        const auto it=std::find(ExportMetadata::names.begin(),ExportMetadata::names.end(),raw.substr(0,zero));
        if (it==ExportMetadata::names.end()) continue;
        std::string value;
        if (type=="tEXt") value=latin1_utf8(raw.substr(zero+1U));
        else if (type=="zTXt") {
            if (raw.size()-zero<3U || raw[zero+1U]!=0) throw std::invalid_argument("Invalid managed PNG zTXt header");
            value=latin1_utf8(inflate_png_text(raw.substr(zero+2U)));
        } else {
            if (raw.size()-zero<5U || (raw[zero+1U]!=0 && raw[zero+1U]!=1) || (raw[zero+1U]==1 && raw[zero+2U]!=0))
                throw std::invalid_argument("Invalid managed PNG iTXt header");
            const auto language=raw.find('\0',zero+3U);
            if (language==std::string_view::npos) throw std::invalid_argument("Missing PNG iTXt language terminator");
            const auto translated=raw.find('\0',language+1U);
            if (translated==std::string_view::npos) throw std::invalid_argument("Missing PNG iTXt translated keyword terminator");
            const auto payload=raw.substr(translated+1U);
            value=raw[zero+1U]==1?inflate_png_text(payload):std::string(payload);
        }
        // Validate even overwritten fields before accepting their replacement.
        ExportMetadata one;one.edit=true;one.text[0]=std::move(value);one.validate();
        result.text[static_cast<std::size_t>(it-ExportMetadata::names.begin())]=std::move(one.text[0]);
    }
    return result;
}

// Inspect validated metadata chunks without retaining IDAT or changing the export policy.
std::string read_png_metadata_report(const std::wstring& path) {
    std::string report="PNG metadata (selected validated chunks; image payload and other chunks not validated here).\n";
    // Decode one network-order field from a previously checked chunk length.
    const auto number=[](std::span<const Byte> b){
        std::uint32_t n=0;for(Byte v:b)n=(n<<8U)|v;return n;
    };
    // Bound the text report independently of compressed and encoded metadata budgets.
    const auto append=[&report](std::string_view text){
        if(text.size()>4U*1024U*1024U-report.size())throw std::length_error("PNG metadata report exceeds budget");
        report.append(text);
    };
    for(const auto& [kind,bytes]:read_safe_metadata(path,true)){
        const std::string_view type(kind.data());
        const std::span<const Byte> b(bytes);
        if(type=="IHDR"){
            if(b.size()!=13U)throw std::invalid_argument("Invalid PNG IHDR metadata");
            append("Width: "+std::to_string(number(b.first(4)))+"; height: "+std::to_string(number(b.subspan(4,4)))+
                "; bit depth: "+std::to_string(b[8])+"; color type: "+std::to_string(b[9])+"; interlace: "+std::to_string(b[12])+"\n");
        }else if(type=="pHYs"){
            append("pHYs: "+std::to_string(number(b.first(4)))+" x "+std::to_string(number(b.subspan(4,4)))+
                (b[8]==1U?" pixels/metre\n":" (unit unspecified)\n"));
        }else if(type=="gAMA"&&b.size()==4U){append("gAMA (gamma x 100000): "+std::to_string(number(b))+"\n");}
        else if(type=="sRGB"&&b.size()==1U){append("sRGB rendering intent: "+std::to_string(b[0])+"\n");}
        else if(type=="acTL"&&b.size()==8U){append("APNG frames: "+std::to_string(number(b.first(4)))+"; plays: "+std::to_string(number(b.subspan(4,4)))+"\n");}
        else if(type=="tIME"&&b.size()==7U){append("tIME (UTC): "+std::to_string(number(b.first(2)))+"-"+std::to_string(b[2])+"-"+std::to_string(b[3])+" "+std::to_string(b[4])+":"+std::to_string(b[5])+":"+std::to_string(b[6])+"\n");}
        else if(type=="cHRM"&&b.size()==32U){
            append("cHRM (white, red, green, blue x/y times 100000):");
            for(std::size_t i=0;i<32U;i+=4U)append(" "+std::to_string(number(b.subspan(i,4))));
            append("\n");
        }else if(type=="tEXt"||type=="zTXt"||type=="iTXt"){
            if(bytes.empty())throw std::invalid_argument("Empty PNG text chunk");
            const std::string_view raw(reinterpret_cast<const char*>(bytes.data()),bytes.size());
            const auto zero=raw.find('\0');if(zero==std::string_view::npos||!zero||zero>79U)throw std::invalid_argument("Invalid PNG text keyword");
            std::string value;
            if(type=="tEXt")value=latin1_utf8(raw.substr(zero+1U));
            else if(type=="zTXt"){
                if(raw.size()-zero<3U||raw[zero+1U]!=0)throw std::invalid_argument("Invalid PNG zTXt header");
                value=latin1_utf8(inflate_png_text(raw.substr(zero+2U)));
            }else{
                if(raw.size()-zero<5U||(raw[zero+1U]!=0&&raw[zero+1U]!=1)||raw[zero+2U]!=0)throw std::invalid_argument("Invalid PNG iTXt header");
                const auto lang=raw.find('\0',zero+3U);if(lang==std::string_view::npos)throw std::invalid_argument("Missing PNG iTXt language terminator");
                const auto translated=raw.find('\0',lang+1U);if(translated==std::string_view::npos)throw std::invalid_argument("Missing PNG iTXt translated keyword terminator");
                const auto payload=raw.substr(translated+1U);value=raw[zero+1U]?inflate_png_text(payload):std::string(payload);
            }
            // Escape controls that cannot safely be rendered in a native text box.
            if(!valid_utf8(value))throw std::invalid_argument("Invalid UTF-8 PNG text");
            for(char& c:value)if(static_cast<unsigned char>(c)<32U&&c!='\t'&&c!='\n'&&c!='\r')c='?';
            auto key=latin1_utf8(raw.substr(0,zero));
            for(char& c:key)if(static_cast<unsigned char>(c)<32U)c='?';
            append(std::string(type)+" "+key+": "+value+"\n");
        }else append(std::string(type)+": "+std::to_string(bytes.size())+" bytes (payload not expanded)\n");
    }
    return report;
}

// Determine whether RGB is sufficient without materializing a flattened image.
PngOptions::Color resolve_png_automatic_color(int width, int height,
                                              const TileSupplier& supply,
                                              std::stop_token stop) {
    if (!valid_image_dimensions(width, height) || !supply)
        throw std::invalid_argument("Invalid PNG source dimensions or tile supplier");
    return completely_opaque(width, height, supply, stop) ?
           PngOptions::Color::Rgb24 : PngOptions::Color::Rgba32;
}

// Export 8-bit PNG rows with selectable filtering, DEFLATE and bounded metadata policy.
void write_png(std::ostream& output, int width, int height, const TileSupplier& supply,
               const PngOptions& options, std::stop_token stop,
               const std::function<void(unsigned)>& progress) {
    if (!valid_image_dimensions(width, height) ||
        options.compression_level > 9U || options.alpha_threshold > 255U || options.ordered_dither>100U ||
        static_cast<unsigned>(options.color) > static_cast<unsigned>(PngOptions::Color::Indexed8) ||
        static_cast<unsigned>(options.filter) > static_cast<unsigned>(PngOptions::Filter::Paeth) ||
        static_cast<unsigned>(options.metadata) > static_cast<unsigned>(PngOptions::Metadata::PreserveSafe) ||
        (options.color == PngOptions::Color::Indexed8 &&
         (options.palette_colors < 2U || options.palette_colors > 256U)) ||
        ((!options.custom_palette.empty() || !options.transparent_palette_colors.empty()) && options.color!=PngOptions::Color::Indexed8))
        throw std::invalid_argument("Invalid PNG dimensions or compression/color settings");
    if (!supply) throw std::invalid_argument("PNG export requires a tile source");
    if (stop.stop_requested()) throw std::runtime_error("PNG export cancelled");
    options.text_metadata.validate();
    const auto color = options.color == PngOptions::Color::Automatic ?
                       resolve_png_automatic_color(width, height, supply, stop) : options.color;
    const unsigned channels = color == PngOptions::Color::Rgba32 ? 4U :
                              color == PngOptions::Color::Rgb24 ? 3U : 1U;
    const auto metadata = options.metadata == PngOptions::Metadata::PreserveSafe ?
                          read_safe_metadata(options.metadata_source) :
                          decltype(read_safe_metadata(options.metadata_source)){};
    IndexedPalette palette;
    if (color == PngOptions::Color::Indexed8) {
        IndexedOptions indexed{options.palette_colors, options.palette_transparency, options.alpha_threshold, options.custom_palette,options.transparent_palette_colors};
        indexed.matte=options.palette_matte;indexed.ordered_dither=options.ordered_dither;palette=make_indexed_palette(std::move(indexed));
    }

    constexpr std::array<Byte, 8> signature{137, 80, 78, 71, 13, 10, 26, 10};
    output.write(reinterpret_cast<const char*>(signature.data()),
                 static_cast<std::streamsize>(signature.size()));
    std::array<Byte, 13> header{};
    const auto put_u32 = [](Byte* dest, std::uint32_t n) noexcept {
        for (unsigned i = 0; i < 4U; ++i)
            dest[i] = static_cast<Byte>((n >> (24U - 8U * i)) & 255U);
    };
    put_u32(header.data(), static_cast<std::uint32_t>(width));
    put_u32(header.data() + 4, static_cast<std::uint32_t>(height));
    header[8] = 8U;
    header[9] = color == PngOptions::Color::Rgba32 ? 6U :
                color == PngOptions::Color::Rgb24 ? 2U : 3U;
    header[12] = static_cast<Byte>(options.interlaced ? 1U : 0U);
    chunk(output, "IHDR", header.data(), header.size());
    if (color == PngOptions::Color::Indexed8) {
        const unsigned entries=palette.custom?palette.color_count:palette.table_size;
        std::vector<Byte> rgb(static_cast<std::size_t>(entries) * 3U);
        for (unsigned i = 0; i < entries; ++i) {
            const Pixel p = palette.colors[i];
            const std::size_t offset = static_cast<std::size_t>(i) * 3U;
            rgb[offset] = static_cast<Byte>((p >> 16U) & 255U);
            rgb[offset + 1U] = static_cast<Byte>((p >> 8U) & 255U);
            rgb[offset + 2U] = static_cast<Byte>(p & 255U);
        }
        chunk(output, "PLTE", rgb.data(), rgb.size());
        if (palette.transparency) {
            const Byte transparent = 0U;
            chunk(output, "tRNS", &transparent, 1U);
        }
    }
    for (const auto& [type, bytes] : metadata) {
        // Drop overridden keywords and XMP (which may repeat edited rights fields).
        if (options.text_metadata.edit && std::string_view(type.data())!="pHYs") {
            const auto end=std::find(bytes.begin(),bytes.end(),0U);
            if (end!=bytes.end()) {
                const std::string key(bytes.begin(),end);
                if (key=="XML:com.adobe.xmp" || std::find(ExportMetadata::names.begin(),ExportMetadata::names.end(),key)!=ExportMetadata::names.end()) continue;
            }
        }
        chunk(output, type.data(), bytes.data(), bytes.size());
    }
    if (options.text_metadata.edit) for (std::size_t i=0;i<ExportMetadata::Count;++i) if (!options.text_metadata.text[i].empty()) {
        const auto bytes=png_itxt(ExportMetadata::names[i],options.text_metadata.text[i]);
        chunk(output,"iTXt",bytes.data(),bytes.size());
    }

    const std::array<int, 7> x_start{0, 4, 0, 2, 0, 1, 0};
    const std::array<int, 7> y_start{0, 0, 4, 0, 2, 0, 1};
    const std::array<int, 7> x_step{8, 8, 4, 4, 2, 2, 1};
    const std::array<int, 7> y_step{8, 8, 8, 4, 4, 2, 2};
    const int passes = options.interlaced ? 7 : 1;
    std::uint64_t total_rows = options.interlaced ? 0U : static_cast<std::uint64_t>(height);
    if (options.interlaced) {
        for (int i = 0; i < 7; ++i)
            if (sample_count(width, x_start[static_cast<std::size_t>(i)], x_step[static_cast<std::size_t>(i)]) != 0)
                total_rows += static_cast<unsigned>(sample_count(height, y_start[static_cast<std::size_t>(i)], y_step[static_cast<std::size_t>(i)]));
    }
    std::uint64_t completed = 0;
    // Both row staging and the DEFLATE output window own large buffers on the heap.
    auto rows = std::make_unique<TileRows>(width, height, supply);
    auto compressor = std::make_unique<detail::PngDeflateEncoder>(
        options.compression_level, [&output](const Byte* data, std::size_t count) {
        chunk(output, "IDAT", data, count);
    });
    for (int pass = 0; pass < passes; ++pass) {
        const int xs = options.interlaced ? x_start[static_cast<std::size_t>(pass)] : 0;
        const int ys = options.interlaced ? y_start[static_cast<std::size_t>(pass)] : 0;
        const int dx = options.interlaced ? x_step[static_cast<std::size_t>(pass)] : 1;
        const int dy = options.interlaced ? y_step[static_cast<std::size_t>(pass)] : 1;
        const int width_pass = sample_count(width, xs, dx);
        const int height_pass = sample_count(height, ys, dy);
        if (width_pass == 0 || height_pass == 0) continue;
        const std::size_t stride = static_cast<std::size_t>(width_pass) * channels;
        std::vector<Byte> raw(stride), previous(stride, 0U), filtered(stride), trial(stride);
        for (int y = ys; y < height; y += dy) {
            if (stop.stop_requested()) throw std::runtime_error("PNG export cancelled");
            const Pixel* source = rows->row(y);
            std::size_t position = 0;
            for (int x = xs; x < width; x += dx) {
                const Pixel p = source[x];
                if (color == PngOptions::Color::Indexed8) raw[position++] = palette.index(p,x,y);
                else {
                    if (color == PngOptions::Color::Rgb24 && (p >> 24U) != 255U)
                        throw std::invalid_argument("RGB24 PNG requires every source pixel to be fully opaque");
                    raw[position++] = static_cast<Byte>((p >> 16U) & 255U);
                    raw[position++] = static_cast<Byte>((p >> 8U) & 255U);
                    raw[position++] = static_cast<Byte>(p & 255U);
                    if (color == PngOptions::Color::Rgba32)
                        raw[position++] = static_cast<Byte>((p >> 24U) & 255U);
                }
            }
            unsigned best_type = static_cast<unsigned>(options.filter);
            if (options.filter == PngOptions::Filter::Adaptive) {
                std::uint64_t best_cost = std::numeric_limits<std::uint64_t>::max();
                for (unsigned type = 0; type < 5U; ++type) {
                    const auto cost = filter_row(trial, raw, previous, channels, type);
                    if (cost < best_cost) {
                        best_cost = cost;
                        best_type = type;
                        filtered.swap(trial);
                    }
                }
            } else {
                // Explicit filter enum values are mapped to PNG method identifiers below.
                constexpr std::array<unsigned, 6> map{0U, 0U, 1U, 2U, 3U, 4U};
                best_type = map.at(best_type);
                static_cast<void>(filter_row(filtered, raw, previous, channels, best_type));
            }
            const Byte filter_byte = static_cast<Byte>(best_type);
            compressor->push(&filter_byte, 1U);
            compressor->push(filtered.data(), filtered.size());
            raw.swap(previous);
            ++completed;
            if (progress && (completed % 16U == 0U || completed == total_rows))
                progress(static_cast<unsigned>(completed * 100U / total_rows));
        }
    }
    compressor->finish();
    chunk(output, "IEND", nullptr, 0U);
    if (progress) progress(100U);
}

// Encode exact standard PNG layouts; reject any unrepresentable sample or profile.
void write_native_png_stream(const bps::Image& image,std::ostream& output,std::span<const unsigned char> icc,
                             std::stop_token stop,bool interlaced,unsigned level,bps::native_png::Layout layout) {
    using L=bps::native_png::Layout;
    bps::bigtiff::detail::cancel(stop);bps::bigtiff::detail::validate_profile(icc);
    if (level>9U || layout>L::Mono1) throw std::invalid_argument("Invalid native PNG layout or compression level");
    const bool gray=layout==L::Gray8||layout==L::Gray16||layout==L::GrayAlpha8||layout==L::GrayAlpha16||layout==L::Mono1;
    const bool alpha=layout==L::Rgba8||layout==L::Rgba16||layout==L::GrayAlpha8||layout==L::GrayAlpha16;
    const bool indexed=layout==L::Indexed8;
    const bool mono=layout==L::Mono1;
    const unsigned depth=mono?1U:(layout==L::Rgba16||layout==L::Rgb16||layout==L::Gray16||layout==L::GrayAlpha16)?16U:8U;
    const unsigned channels=indexed?1U:(gray?1U:3U)+(alpha?1U:0U);
    const unsigned filter_bytes=std::max(1U,(channels*depth+7U)/8U);
    if (gray&&!icc.empty()) throw std::invalid_argument("RGB ICC cannot be attached to a grayscale PNG without color conversion");
    // Map exact eight-bit RGBA codes to a deterministic palette, including hidden RGB and alpha.
    std::unordered_map<std::uint32_t,Byte> palette;
    std::vector<Byte> palette_rgb,palette_alpha;
    // Validate representability before emitting any selected sample.
    const auto validate=[&](bps::Pixel p) {
        if (gray&&(p.r!=p.g||p.r!=p.b)) throw std::invalid_argument("Native grayscale PNG requires equal RGB components");
        if (!alpha&&!indexed&&p.a!=65535U) throw std::invalid_argument("Native PNG layout cannot preserve alpha");
        if (mono) {if (p.r!=0U&&p.r!=65535U) throw std::invalid_argument("Monochrome PNG requires black or white samples");}
        else if (depth==8U&&(p.r%257U||p.g%257U||p.b%257U||p.a%257U))
            throw std::invalid_argument("Native PNG 8-bit layout would quantize samples");
    };
    // Pack validated RGBA8 components into a palette key.
    const auto key=[](bps::Pixel p) noexcept {
        return (static_cast<std::uint32_t>(p.r/257U)<<24U)|(static_cast<std::uint32_t>(p.g/257U)<<16U)|
            (static_cast<std::uint32_t>(p.b/257U)<<8U)|static_cast<std::uint32_t>(p.a/257U);
    };
    if (indexed) {
        palette.reserve(256U);bps::Tile tile(bps::tile_count);
        for (int ty=0;ty<image.rows();++ty) for (int tx=0;tx<image.columns();++tx) {
            bps::bigtiff::detail::cancel(stop);image.read_tile(tx,ty,tile);
            const int w=std::min(bps::tile_size,image.width()-tx*bps::tile_size),h=std::min(bps::tile_size,image.height()-ty*bps::tile_size);
            for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
                const auto p=tile[static_cast<std::size_t>(y)*bps::tile_size+x];validate(p);const auto code=key(p);
                if (palette.contains(code)) continue;
                if (palette.size()==256U) throw std::invalid_argument("Exact indexed PNG requires at most 256 distinct RGBA colors");
                palette.emplace(code,static_cast<Byte>(palette.size()));
                palette_rgb.insert(palette_rgb.end(),{static_cast<Byte>(p.r/257U),static_cast<Byte>(p.g/257U),static_cast<Byte>(p.b/257U)});
                palette_alpha.push_back(static_cast<Byte>(p.a/257U));
            }
        }
    }
    constexpr std::array<Byte,8> signature{137,80,78,71,13,10,26,10};
    output.write(reinterpret_cast<const char*>(signature.data()),static_cast<std::streamsize>(signature.size()));
    std::array<Byte,13> header{};
    // Encode the IHDR dimensions in network byte order.
    const auto dimension=[&header](std::size_t at,unsigned value) {
        for (unsigned i=0;i<4U;++i) header[at+i]=static_cast<Byte>(value>>(24U-i*8U));
    };
    dimension(0,static_cast<unsigned>(image.width()));dimension(4,static_cast<unsigned>(image.height()));
    header[8]=static_cast<Byte>(depth);header[9]=indexed?3U:gray?(alpha?4U:0U):(alpha?6U:2U);header[12]=interlaced?1U:0U;
    chunk(output,"IHDR",header.data(),header.size());
    if (!icc.empty()) {
        std::vector<Byte> payload{'I','C','C',0,0};
        // Keep the bounded ICC compression payload separate from the image zlib stream.
        detail::PngDeflateEncoder profile(level,[&](const Byte* data,std::size_t size) {
            if (size>bps::bigtiff::profile_limit+262144U-payload.size()) throw std::length_error("Native PNG ICC compressed extent exceeds budget");
            payload.insert(payload.end(),data,data+size);
        });
        for (std::size_t i=0;i<icc.size();) {
            bps::bigtiff::detail::cancel(stop);const auto n=std::min<std::size_t>(65536U,icc.size()-i);
            profile.push(icc.data()+i,n);i+=n;
        }
        profile.finish();chunk(output,"iCCP",payload.data(),payload.size());
    }
    if (indexed) {
        chunk(output,"PLTE",palette_rgb.data(),palette_rgb.size());
        while (!palette_alpha.empty()&&palette_alpha.back()==255U) palette_alpha.pop_back();
        if (!palette_alpha.empty()) chunk(output,"tRNS",palette_alpha.data(),palette_alpha.size());
    }
    // Each encoded DEFLATE output block becomes a consecutive CRC-checked IDAT chunk.
    detail::PngDeflateEncoder compressor(level,[&output](const Byte* data,std::size_t size) {chunk(output,"IDAT",data,size);});
    constexpr std::array<int,7> xs{0,4,0,2,0,1,0},ys{0,0,4,0,2,0,1},dxs{8,8,4,4,2,2,1},dys{8,8,8,4,4,2,2};
    const int cols=image.columns();
    std::vector<bps::Tile> strip(static_cast<std::size_t>(cols),bps::Tile(bps::tile_count));
    for (int pass=0;pass<(interlaced?7:1);++pass) {
        const auto index=static_cast<std::size_t>(pass);
        const int x0=interlaced?xs[index]:0,y0=interlaced?ys[index]:0,dx=interlaced?dxs[index]:1,dy=interlaced?dys[index]:1;
        const int w=sample_count(image.width(),x0,dx);if (!w||y0>=image.height()) continue;
        const auto pitch=(static_cast<std::size_t>(w)*channels*depth+7U)/8U;
        std::vector<Byte> raw(pitch),previous(pitch),filtered(pitch),trial(pitch);
        int loaded_y=-1;
        for (int y=y0;y<image.height();y+=dy) {
            bps::bigtiff::detail::cancel(stop);
            const int ty=y/bps::tile_size;
            if (ty!=loaded_y) {
                for (int tx=0;tx<cols;++tx) {bps::bigtiff::detail::cancel(stop);image.read_tile(tx,ty,strip[static_cast<std::size_t>(tx)]);}
                loaded_y=ty;
            }
            std::size_t k=0;
            if (mono) std::fill(raw.begin(),raw.end(),0U);
            // Store one validated channel in network order without a rounding conversion.
            const auto emit=[&](std::uint16_t c) {
                if (depth==16U) {raw[k++]=static_cast<Byte>(c>>8U);raw[k++]=static_cast<Byte>(c);}
                else raw[k++]=static_cast<Byte>(c/257U);
            };
            for (int x=x0;x<image.width();x+=dx) {
                const auto value=strip[static_cast<std::size_t>(x/bps::tile_size)][static_cast<std::size_t>(y%bps::tile_size)*bps::tile_size+static_cast<unsigned>(x%bps::tile_size)];
                validate(value);
                if (indexed) raw[k++]=palette.at(key(value));
                else if (mono) {if (value.r) raw[k/8U]|=static_cast<Byte>(0x80U>>(k%8U));++k;}
                else {emit(value.r);if (!gray) {emit(value.g);emit(value.b);}if (alpha) emit(value.a);}
            }
            unsigned best=0;std::uint64_t cost=std::numeric_limits<std::uint64_t>::max();
            for (unsigned kind=0;kind<5U;++kind) {
                const auto candidate=filter_row(trial,raw,previous,filter_bytes,kind);
                if (candidate<cost) {cost=candidate;best=kind;filtered.swap(trial);}
            }
            const auto type=static_cast<Byte>(best);compressor.push(&type,1U);compressor.push(filtered.data(),filtered.size());raw.swap(previous);
        }
    }
    bps::bigtiff::detail::cancel(stop);compressor.finish();chunk(output,"IEND",nullptr,0U);
}

} // namespace cs
