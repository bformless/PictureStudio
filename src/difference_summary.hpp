#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <ostream>

namespace cs {
// Keep exact integer numerators so readers can derive mean errors without rounding.
struct DifferenceSummary {
    std::array<std::uint64_t,5> sums{};
    std::array<unsigned,5> peaks{};
    unsigned left=100000U,top=100000U,right=0,bottom=0;
    // Track half-open bounds in source coordinates, independent of tile order.
    void include(unsigned x,unsigned y) noexcept {
        left=std::min(left,x);top=std::min(top,y);
        right=std::max(right,x+1U);bottom=std::max(bottom,y+1U);
    }
    // A channel sum fits in 64 bits for 10^10 samples of at most 65535.
    void add(unsigned channel,unsigned delta) noexcept {
        sums[channel]+=delta;peaks[channel]=std::max(peaks[channel],delta);
    }
    // Empty comparisons have no spatial extent.
    void write(std::ostream& out,unsigned channels) const {
        out<<",\"changed_xywh\":";
        if (!right) out<<"null";
        else out<<'['<<left<<','<<top<<','<<right-left<<','<<bottom-top<<']';
        out<<",\"absolute_sum\":[";
        for (unsigned i=0;i<channels;++i) out<<(i?",":"")<<sums[i];
        out<<"],\"absolute_max\":[";
        for (unsigned i=0;i<channels;++i) out<<(i?",":"")<<peaks[i];
        out<<']';
    }
};
} // namespace cs
