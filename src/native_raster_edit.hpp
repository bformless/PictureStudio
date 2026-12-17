#pragma once

#include "core.hpp"
#include <algorithm>
#include <limits>
#include <stdexcept>

namespace bps::native_edit {
// Single explicit derivative operation; parameters use native 16-bit code units.
enum class Operation : unsigned { None, FlipHorizontal, FlipVertical, RotateLeft, RotateRight, Crop, Resize, Levels };
// Parameters for one operation; unused fields retain their defaults.
struct Settings {
    Operation operation=Operation::None;
    Rect area{};
    unsigned low=0,high=65535;
};
// Validate the operation independently of the input image or output encoder.
inline void validate(const Settings& s) {
    if (static_cast<unsigned>(s.operation)>static_cast<unsigned>(Operation::Levels)) throw std::invalid_argument("Invalid native edit operation");
    if (s.operation==Operation::Crop || s.operation==Operation::Resize) {
        const auto r=s.area;
        if (r.x<0||r.y<0||r.w<1||r.h<1||r.x>=max_dimension||r.y>=max_dimension||
            r.w>max_dimension-r.x||r.h>max_dimension-r.y||
            (s.operation==Operation::Resize&&(r.x||r.y))) throw std::invalid_argument("Invalid native edit rectangle or dimensions");
    }
    if (s.operation==Operation::Levels&&(s.low>=s.high||s.high>65535U)) throw std::invalid_argument("Native levels require 0 <= low < high <= 65535");
}
// Map valid encoded sample codes with clipped integer nearest rounding, ties upward.
[[nodiscard]] inline std::uint16_t level(std::uint16_t code,unsigned low,unsigned high) {
    if (low>=high||high>65535U) throw std::invalid_argument("Invalid native levels");
    if (code<=low) return 0;
    if (code>=high) return 65535;
    const auto range=high-low;
    return static_cast<std::uint16_t>(((static_cast<std::uint64_t>(code)-low)*65535U+range/2U)/range);
}
// Produce a distinct sparse derivative, preserving alpha and even hidden RGB samples.
[[nodiscard]] inline std::unique_ptr<Image> levels(const Image& source,unsigned low,unsigned high,std::stop_token stop={}) {
    validate({Operation::Levels,{},low,high});
    if (stop.stop_requested()) throw std::runtime_error("Native edit cancelled");
    auto out=std::make_unique<Image>(source.width(),source.height(),std::max<std::size_t>(1,source.cache_limit_bytes()/(1024U*1024U)));
    Tile tile(tile_count);
    // Virtual zero stays zero for every valid levels range, so no dense scan is required.
    for (const auto id:source.stored_tiles()) {
        if (stop.stop_requested()) throw std::runtime_error("Native edit cancelled");
        const int tx=static_cast<int>(id%static_cast<unsigned>(source.columns())),ty=static_cast<int>(id/static_cast<unsigned>(source.columns()));
        source.read_tile(tx,ty,tile);
        const int w=std::min(tile_size,source.width()-tx*tile_size),h=std::min(tile_size,source.height()-ty*tile_size);
        bool occupied=false;
        for (int y=0;y<tile_size;++y) for (int x=0;x<tile_size;++x) {
            auto& p=tile[static_cast<std::size_t>(y)*tile_size+static_cast<unsigned>(x)];
            if (x>=w||y>=h) p={};
            else {p.r=level(p.r,low,high);p.g=level(p.g,low,high);p.b=level(p.b,low,high);occupied|=p!=Pixel{};}
        }
        if (occupied) out->write_tile(tx,ty,tile);
    }
    if (stop.stop_requested()) throw std::runtime_error("Native edit cancelled");
    return out;
}
// Apply one explicit operation before export; exact geometry rejects an out-of-bounds crop.
[[nodiscard]] inline std::unique_ptr<Image> apply(const Image& source,const Settings& s,std::stop_token stop={}) {
    validate(s);
    if (stop.stop_requested()) throw std::runtime_error("Native edit cancelled");
    switch (s.operation) {
        case Operation::None:return {};
        case Operation::FlipHorizontal:return transform(source,Transform::FlipHorizontal,stop);
        case Operation::FlipVertical:return transform(source,Transform::FlipVertical,stop);
        case Operation::RotateLeft:return transform(source,Transform::RotateLeft,stop);
        case Operation::RotateRight:return transform(source,Transform::RotateRight,stop);
        case Operation::Crop:
            if (s.area.x>=source.width()||s.area.y>=source.height()||s.area.w>source.width()-s.area.x||s.area.h>source.height()-s.area.y)
                throw std::invalid_argument("Native crop must be wholly inside source dimensions");
            return crop(source,s.area,stop);
        case Operation::Resize:
            // An identity resize must retain even fully transparent hidden color codes.
            if (s.area.w==source.width()&&s.area.h==source.height()) return {};
            return resize(source,s.area.w,s.area.h,stop);
        case Operation::Levels:return levels(source,s.low,s.high,stop);
    }
    throw std::logic_error("Invalid native edit dispatch");
}
} // namespace bps::native_edit
