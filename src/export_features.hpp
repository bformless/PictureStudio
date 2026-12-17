#pragma once

#include "indexed_codec.hpp"
#include "pixel_io.hpp"
#include <algorithm>
#include <array>
#include <memory>
#include <optional>
#include <span>
#include <set>
#include <stdexcept>
#include <vector>

namespace cs {
// Match exact 24-bit source RGB values, independent of the original alpha channel.
class ExportColorKeys {
public:
    static constexpr std::size_t limit=256U;
    // Normalize and deduplicate only the RGB components; never mutate source pixels.
    explicit ExportColorKeys(std::span<const Pixel> keys) {
        if (keys.size()>limit) throw std::invalid_argument("Too many transparent source colors");
        colors_.reserve(keys.size());
        for (const auto p:keys) colors_.push_back(p&0xffffffU);
        std::sort(colors_.begin(),colors_.end());colors_.erase(std::unique(colors_.begin(),colors_.end()),colors_.end());
    }
    // Preserve all unselected ARGB values, including their original alpha.
    [[nodiscard]] Pixel apply(Pixel pixel) const noexcept {
        const auto rgb=pixel&0xffffffU;
        return std::binary_search(colors_.begin(),colors_.end(),rgb)?rgb:pixel;
    }
    // Keep an unmodified fast path for exports without source keys.
    [[nodiscard]] bool empty() const noexcept {return colors_.empty();}
    // Copy and key a tile even when the borrowed source aliases the caller's scratch.
    void apply_tile(const Tile& source,Tile& destination) const noexcept {
        for (std::size_t i=0;i<source.size();++i) destination[i]=apply(source[i]);
    }
private:
    std::vector<Pixel> colors_;
};

// Map a displayed nearest-neighbor pixel to its exact source coordinate.
[[nodiscard]] inline std::optional<Point> export_pick(Rect image,Point cursor,int width,int height) noexcept {
    const auto x=static_cast<std::int64_t>(cursor.x)-image.x,y=static_cast<std::int64_t>(cursor.y)-image.y;
    if (!valid_image_dimensions(width,height) || image.w<=0 || image.h<=0 || x<0 || y<0 || x>=image.w || y>=image.h) return std::nullopt;
    return Point{static_cast<int>(x*width/image.w),static_cast<int>(y*height/image.h)};
}

// Copy a checked dense snapshot tile into caller-owned scratch; pad the right/bottom edge with zero.
inline void export_snapshot_tile(std::span<const Pixel> pixels,int width,int height,int tx,int ty,Tile& scratch) {
    if (!valid_image_dimensions(width,height) || pixels.size()!=static_cast<std::uint64_t>(width)*static_cast<unsigned>(height) ||
        tx<0 || ty<0 || tx>=(width+tile_side-1)/tile_side || ty>=(height+tile_side-1)/tile_side)
        throw std::invalid_argument("Invalid export snapshot tile");
    const int left=tx*tile_side,top=ty*tile_side;
    const int rows=std::min(tile_side,height-top),columns=std::min(tile_side,width-left);
    if (rows!=tile_side || columns!=tile_side) scratch.fill(0U);
    for (int y=0;y<rows;++y) std::copy_n(pixels.data()+static_cast<std::size_t>(top+y)*static_cast<std::size_t>(width)+static_cast<std::size_t>(left),columns,scratch.data()+static_cast<std::size_t>(y)*tile_side);
}

// Derive a deterministic image-based palette with a bounded 5-bit RGB histogram.
// This is an encoded-RGB approximation, not a perceptual or ICC quantizer.
[[nodiscard]] inline std::vector<Pixel> adaptive_export_palette(int width,int height,const TileSupplier& supply,
    IndexedOptions options,std::stop_token stop={}) {
    if (!valid_image_dimensions(width,height) || !supply || options.maximum_colors<2U || options.maximum_colors>256U || options.alpha_threshold>255U)
        throw std::invalid_argument("Invalid adaptive palette source or settings");
    // Accumulate exact component sums for each quantization bin.
    struct Bin {std::uint64_t count{},r{},g{},b{};};
    std::vector<Bin> histogram(32768U);auto scratch=std::make_unique<Tile>();
    const auto limit=options.maximum_colors-static_cast<unsigned>(options.transparency);
    std::set<Pixel> exact;bool exact_possible=true;
    for (int ty=0;ty<(height+tile_side-1)/tile_side;++ty) for (int tx=0;tx<(width+tile_side-1)/tile_side;++tx) {
        if (stop.stop_requested()) throw std::runtime_error("Adaptive palette cancelled");
        const auto& tile=supply(tx,ty,*scratch);
        const int rows=std::min(tile_side,height-ty*tile_side),cols=std::min(tile_side,width-tx*tile_side);
        for (int y=0;y<rows;++y) for (int x=0;x<cols;++x) {
            const Pixel p=tile[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)];
            if (options.transparency && (p>>24U)<=options.alpha_threshold) continue;
            std::uint8_t bgr[3];to_bgr_bytes(bgr,p,false,options.matte);
            if (exact_possible) {
                exact.insert(rgba(bgr[2],bgr[1],bgr[0]));
                if (exact.size()>limit) {exact_possible=false;exact.clear();}
            }
            auto& bin=histogram[(static_cast<unsigned>(bgr[2]>>3U)<<10U)|(static_cast<unsigned>(bgr[1]>>3U)<<5U)|(bgr[0]>>3U)];
            ++bin.count;bin.r+=bgr[2];bin.g+=bgr[1];bin.b+=bgr[0];
        }
    }
    if (exact_possible) return exact.empty()?std::vector<Pixel>{0xff000000U}:std::vector<Pixel>(exact.begin(),exact.end());
    std::vector<unsigned> occupied;occupied.reserve(histogram.size());
    for (unsigned i=0;i<histogram.size();++i) if (histogram[i].count) occupied.push_back(i);
    if (occupied.empty()) return {0xff000000U};
    // A box is a disjoint half-open interval of occupied bins, with measured population and spread.
    struct Box {std::size_t first{},last{};std::uint64_t count{};unsigned shift{},range{};};
    // Compute the split axis and population with deterministic RGB tie-breaking.
    const auto measure=[&](std::size_t first,std::size_t last) {
        Box box{first,last};
        for (unsigned shift:{10U,5U,0U}) {
            unsigned lo=31U,hi=0U;
            for (std::size_t i=first;i<last;++i) {
                const unsigned n=(occupied[i]>>shift)&31U;lo=std::min(lo,n);hi=std::max(hi,n);
                if (shift==10U) box.count+=histogram[occupied[i]].count;
            }
            if (hi-lo>box.range) {box.range=hi-lo;box.shift=shift;}
        }
        return box;
    };
    std::vector<Box> boxes{measure(0U,occupied.size())};
    while (boxes.size()<limit) {
        if (stop.stop_requested()) throw std::runtime_error("Adaptive palette cancelled");
        std::size_t best=boxes.size();std::uint64_t score=0;
        for (std::size_t i=0;i<boxes.size();++i) if (boxes[i].last-boxes[i].first>1U && boxes[i].count*boxes[i].range>score) {
            best=i;score=boxes[i].count*boxes[i].range;
        }
        if (best==boxes.size()) break;
        const auto box=boxes[best];
        // Sort by split-axis component then bin ID, making equal cases reproducible.
        std::sort(occupied.begin()+static_cast<std::ptrdiff_t>(box.first),occupied.begin()+static_cast<std::ptrdiff_t>(box.last),
            // Compare by split axis, then by bin index.
            [shift=box.shift](unsigned a,unsigned b){const unsigned x=(a>>shift)&31U,y=(b>>shift)&31U;return x==y?a<b:x<y;});
        std::size_t mid=box.first;std::uint64_t cumulative=0;
        do {cumulative+=histogram[occupied[mid++]].count;} while (mid<box.last-1U && cumulative<box.count/2U);
        boxes[best]=measure(box.first,mid);boxes.push_back(measure(mid,box.last));
    }
    std::vector<Pixel> palette;palette.reserve(boxes.size());
    for (const auto box:boxes) {
        std::uint64_t r=0,g=0,b=0;
        for (std::size_t i=box.first;i<box.last;++i) {const auto& bin=histogram[occupied[i]];r+=bin.r;g+=bin.g;b+=bin.b;}
        const auto p=rgba(static_cast<unsigned>((r+box.count/2U)/box.count),static_cast<unsigned>((g+box.count/2U)/box.count),static_cast<unsigned>((b+box.count/2U)/box.count));
        if (std::find(palette.begin(),palette.end(),p)==palette.end()) palette.push_back(p);
    }
    return palette;
}
} // namespace cs
