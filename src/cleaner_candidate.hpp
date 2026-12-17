#pragma once

#include "forensic.hpp"

namespace cs::cleaner {
// Exact change counts for the final masked candidate, not an estimate of defect prevalence.
struct CandidateChanges {
    std::uint64_t total=0,changed=0;
    std::array<std::uint64_t,4> channels{};
    std::array<unsigned,4> maximum{};
};
// Compare sparse logical tiles without allocating a dense mask or diagnostic image.
[[nodiscard]] inline CandidateChanges candidate_changes(TiledImage& original,TiledImage& candidate,std::stop_token stop={}) {
    forensic::same_shape(original,candidate);forensic::checkpoint(stop);
    CandidateChanges result;result.total=static_cast<std::uint64_t>(original.width())*static_cast<unsigned>(original.height());
    if (&original==&candidate) return result;
    for (const auto t:forensic::tile_union(original,candidate)) {
        forensic::checkpoint(stop);
        const auto& a=original.tile(t.x,t.y);const auto& b=candidate.tile(t.x,t.y);
        const int w=std::min(tile_side,original.width()-t.x*tile_side),h=std::min(tile_side,original.height()-t.y*tile_side);
        for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
            const auto i=static_cast<std::size_t>(y)*tile_side+static_cast<unsigned>(x);
            if (a[i]==b[i]) continue;
            ++result.changed;
            for (unsigned c=0;c<4U;++c) {
                const unsigned d=forensic::delta(forensic::sample(a[i],c),forensic::sample(b[i],c));
                result.channels[c]+=d!=0U;result.maximum[c]=std::max(result.maximum[c],d);
            }
        }
    }
    forensic::checkpoint(stop);return result;
}
// A completed analysis cannot create an undo step unless changes exist and Apply was accepted.
[[nodiscard]] constexpr bool accept_candidate(const CandidateChanges& result,bool approved) noexcept {
    return approved&&result.changed!=0U;
}
} // namespace cs::cleaner
