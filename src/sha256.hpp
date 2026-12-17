#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>

namespace cs {
static_assert(CHAR_BIT==8 && std::numeric_limits<std::uint32_t>::digits==32);

// Incremental byte-oriented SHA-256 per FIPS 180-4, for evidence identifiers.
// This implementation is not a validated cryptographic module or a signature.
class Sha256 {
    std::array<std::uint32_t,8> state_{0x6a09e667U,0xbb67ae85U,0x3c6ef372U,0xa54ff53aU,
        0x510e527fU,0x9b05688cU,0x1f83d9abU,0x5be0cd19U};
    std::array<unsigned char,64> pending_{};
    std::uint64_t bytes_{};
    std::size_t used_{};
    static constexpr std::array<std::uint32_t,64> constants_{
        0x428a2f98U,0x71374491U,0xb5c0fbcfU,0xe9b5dba5U,0x3956c25bU,0x59f111f1U,0x923f82a4U,0xab1c5ed5U,
        0xd807aa98U,0x12835b01U,0x243185beU,0x550c7dc3U,0x72be5d74U,0x80deb1feU,0x9bdc06a7U,0xc19bf174U,
        0xe49b69c1U,0xefbe4786U,0x0fc19dc6U,0x240ca1ccU,0x2de92c6fU,0x4a7484aaU,0x5cb0a9dcU,0x76f988daU,
        0x983e5152U,0xa831c66dU,0xb00327c8U,0xbf597fc7U,0xc6e00bf3U,0xd5a79147U,0x06ca6351U,0x14292967U,
        0x27b70a85U,0x2e1b2138U,0x4d2c6dfcU,0x53380d13U,0x650a7354U,0x766a0abbU,0x81c2c92eU,0x92722c85U,
        0xa2bfe8a1U,0xa81a664bU,0xc24b8b70U,0xc76c51a3U,0xd192e819U,0xd6990624U,0xf40e3585U,0x106aa070U,
        0x19a4c116U,0x1e376c08U,0x2748774cU,0x34b0bcb5U,0x391c0cb3U,0x4ed8aa4aU,0x5b9cca4fU,0x682e6ff3U,
        0x748f82eeU,0x78a5636fU,0x84c87814U,0x8cc70208U,0x90befffaU,0xa4506cebU,0xbef9a3f7U,0xc67178f2U};

    // Compress exactly 64 readable octets using unsigned modulo-2^32 arithmetic.
    void compress(const unsigned char* block) noexcept {
        std::array<std::uint32_t,64> w{};
        for (std::size_t i=0;i<16;++i) {
            w[i]=static_cast<std::uint32_t>(block[4*i])<<24U |
                 static_cast<std::uint32_t>(block[4*i+1])<<16U |
                 static_cast<std::uint32_t>(block[4*i+2])<<8U |
                 static_cast<std::uint32_t>(block[4*i+3]);
        }
        for (std::size_t i=16;i<64;++i) {
            const auto x=w[i-15],y=w[i-2];
            w[i]=w[i-16]+(std::rotr(x,7)^std::rotr(x,18)^(x>>3U))+w[i-7]+(std::rotr(y,17)^std::rotr(y,19)^(y>>10U));
        }
        auto [a,b,c,d,e,f,g,h]=state_;
        for (std::size_t i=0;i<64;++i) {
            const std::uint32_t t1=h+(std::rotr(e,6)^std::rotr(e,11)^std::rotr(e,25))+((e&f)^(~e&g))+constants_[i]+w[i];
            const std::uint32_t t2=(std::rotr(a,2)^std::rotr(a,13)^std::rotr(a,22))+((a&b)^(a&c)^(b&c));
            h=g;g=f;f=e;e=d+t1;d=c;c=b;b=a;a=t1+t2;
        }
        const std::array<std::uint32_t,8> next{a,b,c,d,e,f,g,h};
        for (std::size_t i=0;i<state_.size();++i) state_[i]+=next[i];
    }
public:
    // Absorb a contiguous byte range; reject bit-length overflow before mutation.
    void update(std::span<const unsigned char> input) {
        constexpr auto max_bytes=std::numeric_limits<std::uint64_t>::max()/8U;
        if (input.size()>max_bytes-bytes_) throw std::length_error("SHA-256 message exceeds bit-length limit");
        bytes_+=input.size();
        if (input.empty()) return;
        if (used_) {
            const auto count=std::min(input.size(),pending_.size()-used_);
            std::copy_n(input.data(),count,pending_.data()+used_);used_+=count;input=input.subspan(count);
            if (used_==pending_.size()) {compress(pending_.data());used_=0;}
        }
        while (input.size()>=pending_.size()) {compress(input.data());input=input.subspan(pending_.size());}
        if (!input.empty()) {std::copy(input.begin(),input.end(),pending_.begin());used_=input.size();}
    }
    // Finalize a copy, leaving the incremental state available for further input.
    [[nodiscard]] std::string hex_digest() const {
        auto final=*this;const auto bits=bytes_*8U;
        final.pending_[final.used_++]=0x80U;
        if (final.used_>56U) {
            std::fill(final.pending_.begin()+static_cast<std::ptrdiff_t>(final.used_),final.pending_.end(),0U);
            final.compress(final.pending_.data());final.used_=0;
        }
        std::fill(final.pending_.begin()+static_cast<std::ptrdiff_t>(final.used_),final.pending_.begin()+56,0U);
        for (unsigned i=0;i<8;++i) final.pending_[56U+i]=static_cast<unsigned char>(bits>>(56U-8U*i));
        final.compress(final.pending_.data());
        constexpr char hex[]="0123456789abcdef";std::string result;result.reserve(64);
        for (const auto word:final.state_) for (unsigned i=0;i<8;++i) result.push_back(hex[(word>>(28U-4U*i))&15U]);
        return result;
    }
};
} // namespace cs
