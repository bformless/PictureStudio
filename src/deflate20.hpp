#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace cs::detail {

using Byte = std::uint8_t;

// RFC 1951's canonical length, distance and code-length alphabets are shared
// by the PNG encoder and streaming decoder, avoiding divergent tables.
inline constexpr std::array<unsigned, 29> length_base{
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27,
    31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
};
inline constexpr std::array<unsigned, 29> length_extra{
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
    2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
};
inline constexpr std::array<unsigned, 30> distance_base{
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129,
    193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097,
    6145, 8193, 12289, 16385, 24577
};
inline constexpr std::array<unsigned, 30> distance_extra{
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5,
    5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13
};
inline constexpr std::array<unsigned, 19> code_length_order{
    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
};

// Compute the PNG/IEEE CRC-32 of a byte range without external dependencies.
[[nodiscard]] std::uint32_t crc32_update(std::uint32_t crc, const Byte* data, std::size_t size) noexcept;

// Encode an RFC 1950 stream containing RFC 1951 DEFLATE blocks.
// The callback consumes output synchronously and must not retain its input pointer.
class PngDeflateEncoder {
public:
    explicit PngDeflateEncoder(unsigned level, std::function<void(const Byte*, std::size_t)> emit);
    PngDeflateEncoder(const PngDeflateEncoder&) = delete;
    PngDeflateEncoder& operator=(const PngDeflateEncoder&) = delete;

    // Append input bytes to the bounded compressor window.
    void push(const Byte* data, std::size_t size);

    // Finalize the bitstream and its Adler-32 trailer exactly once.
    void finish();

private:
    struct Token {
        std::uint16_t value = 0;
        std::uint16_t distance = 0;
    };

    static constexpr std::size_t block_size_ = 32768U;
    unsigned level_;
    std::function<void(const Byte*, std::size_t)> emit_;
    std::vector<Byte> pending_;
    std::vector<Byte> history_;
    std::vector<int> hash_heads_; // Reused heap dictionary: one entry per LZ77 hash bucket.
    std::array<Byte, 32768> output_{};
    std::size_t output_used_ = 0;
    std::uint64_t bit_buffer_ = 0;
    unsigned bit_count_ = 0;
    std::uint32_t adler_a_ = 1U;
    std::uint32_t adler_b_ = 0U;
    bool finished_ = false;

    // Transfer buffered compressed bytes while keeping memory usage bounded.
    void output_byte(Byte value);
    void flush_bytes();

    // Emit low-order bits in the RFC 1951 bit order.
    void bits(unsigned value, unsigned count);
    void align_byte();

    // Compress one block, automatically selecting a legal DEFLATE representation.
    void block(const Byte* data, std::size_t size, bool last);

    // Build LZ77 tokens from a 32 KiB block and the preceding dictionary.
    [[nodiscard]] std::vector<Token> tokenize(const Byte* data, std::size_t size);

    // Emit a DEFLATE stored block with no Huffman coding.
    void stored(const Byte* data, std::size_t size, bool last);
};

} // namespace cs::detail
