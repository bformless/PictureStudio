#include "region_transform.hpp"
#include "selection_mask.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>

namespace cs {
namespace {

// Use wide intermediates for potentially off-canvas selection boundaries.
[[nodiscard]] std::int64_t far_edge(int origin, int extent) noexcept {
    return static_cast<std::int64_t>(origin) + extent;
}

// Clamp and round premultiplied interpolation to straight-alpha ARGB.
[[nodiscard]] Pixel interpolate(TiledImage& source, Rect rectangle, double x, double y) {
    const int left = std::clamp(static_cast<int>(std::floor(x)), rectangle.x,
                                static_cast<int>(far_edge(rectangle.x, rectangle.w) - 1));
    const int top = std::clamp(static_cast<int>(std::floor(y)), rectangle.y,
                               static_cast<int>(far_edge(rectangle.y, rectangle.h) - 1));
    const int right = std::min(left + 1, static_cast<int>(far_edge(rectangle.x, rectangle.w) - 1));
    const int bottom = std::min(top + 1, static_cast<int>(far_edge(rectangle.y, rectangle.h) - 1));
    const double fx = std::clamp(x - left, 0.0, 1.0);
    const double fy = std::clamp(y - top, 0.0, 1.0);
    const Pixel values[4] = {source.pixel(left, top), source.pixel(right, top),
                             source.pixel(left, bottom), source.pixel(right, bottom)};
    const double weights[4] = {(1.0 - fx) * (1.0 - fy), fx * (1.0 - fy),
                               (1.0 - fx) * fy, fx * fy};
    double alpha = 0.0, red = 0.0, green = 0.0, blue = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double a = static_cast<double>((values[i] >> 24U) & 255U);
        alpha += weights[i] * a;
        red += weights[i] * a * static_cast<double>((values[i] >> 16U) & 255U);
        green += weights[i] * a * static_cast<double>((values[i] >> 8U) & 255U);
        blue += weights[i] * a * static_cast<double>(values[i] & 255U);
    }
    if (!(alpha > 0.0)) return 0;
    const auto byte = [](double value) -> unsigned {
        return static_cast<unsigned>(std::clamp(std::lround(value), 0L, 255L));
    };
    return rgba(byte(red / alpha), byte(green / alpha), byte(blue / alpha), byte(alpha));
}

} // namespace

// Bound either nonzero alpha or nonzero complete sample words in sparse tiles.
static Rect raster_support(TiledImage& image, bool include_hidden, Rect region, std::stop_token stop, const PixelSelection* mask=nullptr) {
    if (stop.stop_requested()) throw std::runtime_error("Raster bounds scan cancelled");
    region=clip_rect(region,image.width(),image.height());
    if (mask) {
        if (mask->width()!=image.width() || mask->height()!=image.height()) throw std::invalid_argument("Raster bounds mask extent mismatch");
        region=intersect_mask_rect(region,mask->bounds());
    }
    if (!region.w || !region.h) return {};
    const int end_x=region.x+region.w,end_y=region.y+region.h;
    int left = end_x, top = end_y, right = 0, bottom = 0;
    for (const Point coord : image.written_tiles()) {
        if (stop.stop_requested()) throw std::runtime_error("Raster bounds scan cancelled");
        const int ox = coord.x * tile_side, oy = coord.y * tile_side;
        const int x0=std::max(0,region.x-ox),y0=std::max(0,region.y-oy);
        const int w=std::min(tile_side,end_x-ox),h=std::min(tile_side,end_y-oy);
        if (x0>=w || y0>=h) continue;
        const auto* coverage=mask&&!mask->rectangular()?mask->coverage_tile(coord.x,coord.y):nullptr;
        if (mask&&!mask->rectangular()&&!coverage) continue;
        const Tile& tile = image.tile(coord.x, coord.y);
        for (int y = y0; y < h; ++y) {
            const auto row = static_cast<std::size_t>(y) * tile_side;
            for (int x = x0; x < w; ++x) {
                const Pixel sample=tile[row + static_cast<std::size_t>(x)];
                if (include_hidden ? sample==0U : (sample>>24U)==0U) continue;
                if (coverage&&!(*coverage)[row+static_cast<std::size_t>(x)]) continue;
                left = std::min(left, ox + x);
                right = std::max(right, ox + x + 1);
                top = std::min(top, oy + y);
                bottom = std::max(bottom, oy + y + 1);
            }
        }
    }
    return right > left && bottom > top ? Rect{left, top, right - left, bottom - top} : Rect{};
}

// Return a tight visible-pixel rectangle without visiting virtual empty tiles.
Rect raster_alpha_bounds(TiledImage& image, std::stop_token stop) {
    return raster_support(image,false,{0,0,image.width(),image.height()},stop);
}

// Preserve transparent nonzero RGB samples when determining move support.
Rect raster_sample_bounds(TiledImage& image, std::stop_token stop) {
    return raster_support(image,true,{0,0,image.width(),image.height()},stop);
}

// Inspect only stored source tiles intersecting the requested region.
Rect raster_sample_bounds_in(TiledImage& image, Rect region, std::stop_token stop) {
    return raster_support(image,true,region,stop);
}

// Inspect nonzero alpha only; hidden color is retained but does not expand the visible frame.
Rect raster_alpha_bounds_in(TiledImage& image, Rect region, std::stop_token stop,const PixelSelection* mask) {
    return raster_support(image,false,region,stop,mask);
}

// Assemble one sparse destination tile by copying contiguous runs from source tiles.
TiledImage place_raster_region(TiledImage& source, Rect selection, int width, int height,
                               Point destination, std::stop_token stop) {
    if (!valid_image_dimensions(width, height) || selection.w <= 0 || selection.h <= 0 ||
        destination.x < -max_dimension || destination.x > max_dimension ||
        destination.y < -max_dimension || destination.y > max_dimension)
        throw std::invalid_argument("Invalid raster placement");
    const Rect clipped = clip_rect(selection, source.width(), source.height());
    if (clipped.w != selection.w || clipped.h != selection.h ||
        clipped.x != selection.x || clipped.y != selection.y)
        throw std::invalid_argument("Raster source region is outside image bounds");
    TiledImage result(width, height);
    result.set_cache_byte_limit(std::min(result.resident_byte_limit(), source.resident_byte_limit()));
    const std::int64_t x0 = std::max<std::int64_t>(0, destination.x);
    const std::int64_t y0 = std::max<std::int64_t>(0, destination.y);
    const std::int64_t x1 = std::min<std::int64_t>(width, far_edge(destination.x, selection.w));
    const std::int64_t y1 = std::min<std::int64_t>(height, far_edge(destination.y, selection.h));
    if (x0 >= x1 || y0 >= y1) return result;
    auto output = std::make_unique<Tile>();
    for (int ty = static_cast<int>(y0) / tile_side; ty <= (static_cast<int>(y1) - 1) / tile_side; ++ty) {
        for (int tx = static_cast<int>(x0) / tile_side; tx <= (static_cast<int>(x1) - 1) / tile_side; ++tx) {
            if (stop.stop_requested()) throw std::runtime_error("Raster placement cancelled");
            output->fill(0);
            bool populated = false;
            const int left = std::max(static_cast<int>(x0), tx * tile_side);
            const int right = std::min(static_cast<int>(x1), (tx + 1) * tile_side);
            const int top = std::max(static_cast<int>(y0), ty * tile_side);
            const int bottom = std::min(static_cast<int>(y1), (ty + 1) * tile_side);
            for (int y = top; y < bottom; ++y) {
                const int sy = selection.y + y - destination.y;
                const int source_ty = sy / tile_side;
                const auto source_row = static_cast<std::size_t>(sy % tile_side) * tile_side;
                const auto target_row = static_cast<std::size_t>(y % tile_side) * tile_side;
                for (int x = left; x < right;) {
                    const int sx = selection.x + x - destination.x;
                    const int run = std::min(right - x, tile_side - sx % tile_side);
                    if (source.has_written_tile(sx / tile_side, source_ty)) {
                        const Tile& tile = source.tile(sx / tile_side, source_ty);
                        const auto begin = tile.begin() + static_cast<std::ptrdiff_t>(source_row +
                            static_cast<std::size_t>(sx % tile_side));
                        const auto end = begin + run;
                        std::copy(begin, end, output->begin() + static_cast<std::ptrdiff_t>(target_row +
                            static_cast<std::size_t>(x % tile_side)));
                        populated = populated || std::any_of(begin, end, [](Pixel pixel) { return pixel != 0U; });
                    }
                    x += run;
                }
            }
            if (populated) result.write_tile(tx, ty, *output);
        }
    }
    return result;
}

// Copy disjoint translated source rectangles; never scan virtual empty canvas tiles.
TiledImage translate_raster(TiledImage& source, int width, int height, Point delta, std::stop_token stop) {
    if (!valid_image_dimensions(width,height) || delta.x < -max_dimension || delta.x > max_dimension ||
        delta.y < -max_dimension || delta.y > max_dimension)
        throw std::invalid_argument("Raster displacement outside supported range");
    if (stop.stop_requested()) throw std::runtime_error("Raster move cancelled");
    TiledImage result(width,height);
    result.set_cache_byte_limit(std::min(result.resident_byte_limit(),source.resident_byte_limit()));
    auto scratch=std::make_unique<Tile>();
    for (const Point tile:source.written_tiles()) {
        if (stop.stop_requested()) throw std::runtime_error("Raster move cancelled");
        const int ox=tile.x*tile_side,oy=tile.y*tile_side;
        const int mx=ox+delta.x,my=oy+delta.y;
        const int sw=std::min(tile_side,source.width()-ox),sh=std::min(tile_side,source.height()-oy);
        const Rect region=clip_rect({mx,my,sw,sh},width,height);
        const auto& input=source.tile(tile.x,tile.y);
        // Verify every excluded sample, but only on source tiles crossing an output edge.
        if (region.w!=sw || region.h!=sh) {
            for (int y=0;y<sh;++y) for (int x=0;x<sw;++x) {
                if ((mx+x<0 || my+y<0 || mx+x>=width || my+y>=height) &&
                    input[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)]!=0U)
                    throw std::invalid_argument("Raster move would discard sample data");
            }
        }
        if (!region.w || !region.h) continue;
        for (int ty=region.y/tile_side;ty<=(region.y+region.h-1)/tile_side;++ty)
            for (int tx=region.x/tile_side;tx<=(region.x+region.w-1)/tile_side;++tx) {
                const int dx=tx*tile_side,dy=ty*tile_side;
                const int left=std::max(dx,region.x),right=std::min(dx+tile_side,region.x+region.w);
                const int top=std::max(dy,region.y),bottom=std::min(dy+tile_side,region.y+region.h);
                const bool present=result.has_written_tile(tx,ty);
                if (present) *scratch=result.tile(tx,ty);else scratch->fill(0);
                bool populated=present;
                for (int y=top;y<bottom;++y) {
                    const auto first=input.begin()+static_cast<std::ptrdiff_t>(
                        static_cast<std::size_t>(y-my)*tile_side+static_cast<std::size_t>(left-mx));
                    const auto out=scratch->begin()+static_cast<std::ptrdiff_t>(
                        static_cast<std::size_t>(y-dy)*tile_side+static_cast<std::size_t>(left-dx));
                    std::copy_n(first,right-left,out);
                    // Preserve even nonzero RGB samples with zero alpha.
                    populated=populated || std::any_of(first,first+(right-left),[](Pixel p) noexcept { // Keep hidden color.
                        return p!=0;
                    });
                }
                if (populated) result.write_tile(tx,ty,*scratch);
            }
    }
    return result;
}

// Produce a compact clipboard image in local selection coordinates.
TiledImage extract_raster_region(TiledImage& source, Rect selection, std::stop_token stop) {
    selection = clip_rect(selection, source.width(), source.height());
    if (selection.w < 1 || selection.h < 1) throw std::invalid_argument("Empty raster extraction");
    return place_raster_region(source, selection, selection.w, selection.h, {0, 0}, stop);
}

// Copy only written tiles and clear the intersecting selection with full-tile fast paths.
TiledImage clear_raster_region(TiledImage& source, Rect selection, std::stop_token stop) {
    selection = clip_rect(selection, source.width(), source.height());
    if (selection.w < 1 || selection.h < 1) throw std::invalid_argument("Empty raster erasure");
    TiledImage result(source.width(), source.height());
    result.set_cache_byte_limit(std::min(result.resident_byte_limit(), source.resident_byte_limit()));
    auto scratch = std::make_unique<Tile>();
    for (const Point tile : source.written_tiles()) {
        if (stop.stop_requested()) throw std::runtime_error("Raster erasure cancelled");
        const int ox = tile.x * tile_side, oy = tile.y * tile_side;
        const int x0 = std::max(ox, selection.x), y0 = std::max(oy, selection.y);
        const int x1 = std::min(ox + tile_side, selection.x + selection.w);
        const int y1 = std::min(oy + tile_side, selection.y + selection.h);
        if (x0 == ox && y0 == oy && x1 == ox + tile_side && y1 == oy + tile_side) continue;
        *scratch = source.tile(tile.x, tile.y);
        if (x0 < x1 && y0 < y1) {
            for (int y = y0; y < y1; ++y) {
                const std::size_t row = static_cast<std::size_t>(y - oy) * tile_side;
                std::fill_n(scratch->begin() + static_cast<std::ptrdiff_t>(row +
                    static_cast<std::size_t>(x0 - ox)), static_cast<std::size_t>(x1 - x0), Pixel{0});
            }
        }
        if (std::any_of(scratch->begin(), scratch->end(), [](Pixel pixel) { return pixel != 0U; }))
            result.write_tile(tile.x, tile.y, *scratch);
    }
    return result;
}

// Perform the erase-and-recompose transaction on an independent, disk-spillable raster.
TiledImage transform_raster_region(TiledImage& source, Rect selection, Rect target,
                                    std::stop_token stop, const std::function<void(unsigned)>& progress,
                                    RegionOrientation orientation) {
    if (selection.w < 1 || selection.h < 1 || target.w < 1 || target.h < 1 ||
        target.w > max_dimension || target.h > max_dimension ||
        target.x < -max_dimension || target.y < -max_dimension ||
        target.x > max_dimension || target.y > max_dimension)
        throw std::invalid_argument("Invalid selection transformation");
    selection = clip_rect(selection, source.width(), source.height());
    if (selection.w < 1 || selection.h < 1)
        throw std::invalid_argument("The selection lies outside the raster");
    TiledImage result(source.width(), source.height());
    result.set_cache_byte_limit(std::min(result.resident_byte_limit(), source.resident_byte_limit()));
    const int sx0 = selection.x, sy0 = selection.y;
    const int sx1 = selection.x + selection.w, sy1 = selection.y + selection.h;
    const auto written = source.written_tiles();
    auto scratch = std::make_unique<Tile>();
    // Copy unaffected tiles once and omit fully erased or zero-only tiles.
    for (std::size_t i = 0; i < written.size(); ++i) {
        if (stop.stop_requested()) throw std::runtime_error("Selection transformation cancelled");
        const Point tile = written[i];
        const int ox = tile.x * tile_side, oy = tile.y * tile_side;
        const int right = std::min(ox + tile_side, source.width());
        const int bottom = std::min(oy + tile_side, source.height());
        const int x0 = std::max(ox, sx0), y0 = std::max(oy, sy0);
        const int x1 = std::min(right, sx1), y1 = std::min(bottom, sy1);
        if (x0 >= x1 || y0 >= y1) {
            result.write_tile(tile.x, tile.y, source.tile(tile.x, tile.y));
        } else if (x0 != ox || y0 != oy || x1 != right || y1 != bottom) {
            *scratch = source.tile(tile.x, tile.y);
            for (int y = y0; y < y1; ++y) {
                const std::size_t first = static_cast<std::size_t>(y - oy) * tile_side +
                                          static_cast<std::size_t>(x0 - ox);
                std::fill_n(scratch->begin() + static_cast<std::ptrdiff_t>(first),
                            static_cast<std::size_t>(x1 - x0), Pixel{0});
            }
            if (std::any_of(scratch->begin(), scratch->end(), [](Pixel pixel) { return pixel != 0U; }))
                result.write_tile(tile.x, tile.y, *scratch);
        }
        if (progress && (i % 32U == 0U || i + 1U == written.size()))
            progress(static_cast<unsigned>((i + 1U) * 50U / written.size()));
    }
    const auto x0 = std::max<std::int64_t>(0, target.x);
    const auto y0 = std::max<std::int64_t>(0, target.y);
    const auto x1 = std::min<std::int64_t>(source.width(), far_edge(target.x, target.w));
    const auto y1 = std::min<std::int64_t>(source.height(), far_edge(target.y, target.h));
    if (x0 < x1 && y0 < y1) {
        const bool swapped = orientation == RegionOrientation::RotateClockwise ||
                             orientation == RegionOrientation::RotateCounterclockwise;
        const bool exact = target.w == (swapped ? selection.h : selection.w) &&
                           target.h == (swapped ? selection.w : selection.h);
        const int tx0 = static_cast<int>(x0) / tile_side;
        const int tx1 = (static_cast<int>(x1) - 1) / tile_side;
        const int ty0 = static_cast<int>(y0) / tile_side;
        const int ty1 = (static_cast<int>(y1) - 1) / tile_side;
        for (int ty = ty0; ty <= ty1; ++ty) {
            for (int tx = tx0; tx <= tx1; ++tx) {
                if (stop.stop_requested()) throw std::runtime_error("Selection transformation cancelled");
                if (result.has_written_tile(tx, ty)) *scratch = result.tile(tx, ty);
                else scratch->fill(0);
                bool updated = false;
                for (int y = std::max(static_cast<int>(y0), ty * tile_side);
                     y < std::min(static_cast<int>(y1), (ty + 1) * tile_side); ++y) {
                    const double v = (static_cast<double>(y - target.y) + 0.5) / target.h;
                    for (int x = std::max(static_cast<int>(x0), tx * tile_side);
                         x < std::min(static_cast<int>(x1), (tx + 1) * tile_side); ++x) {
                        Pixel sample = 0;
                        if (exact) {
                            const int dx = x - target.x, dy = y - target.y;
                            int sx = dx, sy = dy;
                            switch (orientation) {
                                case RegionOrientation::Normal: break;
                                case RegionOrientation::FlipHorizontal: sx = selection.w - 1 - dx; break;
                                case RegionOrientation::FlipVertical: sy = selection.h - 1 - dy; break;
                                case RegionOrientation::RotateClockwise:
                                    sx = dy; sy = selection.h - 1 - dx; break;
                                case RegionOrientation::RotateCounterclockwise:
                                    sx = selection.w - 1 - dy; sy = dx; break;
                                case RegionOrientation::RotateHalfTurn:
                                    sx = selection.w - 1 - dx; sy = selection.h - 1 - dy; break;
                            }
                            sample = source.pixel(selection.x + sx, selection.y + sy);
                        } else {
                            const double u = (static_cast<double>(x - target.x) + 0.5) / target.w;
                            double su = u, sv = v;
                            switch (orientation) {
                                case RegionOrientation::Normal: break;
                                case RegionOrientation::FlipHorizontal: su = 1.0 - u; break;
                                case RegionOrientation::FlipVertical: sv = 1.0 - v; break;
                                case RegionOrientation::RotateClockwise: su = v; sv = 1.0 - u; break;
                                case RegionOrientation::RotateCounterclockwise: su = 1.0 - v; sv = u; break;
                                case RegionOrientation::RotateHalfTurn: su = 1.0 - u; sv = 1.0 - v; break;
                            }
                            const double ix = static_cast<double>(selection.x) + su * selection.w - 0.5;
                            const double iy = static_cast<double>(selection.y) + sv * selection.h - 0.5;
                            sample = interpolate(source, selection, ix, iy);
                        }
                        if (sample != 0U) {
                            Pixel& destination = (*scratch)[static_cast<std::size_t>(y % tile_side) * tile_side +
                                                             static_cast<std::size_t>(x % tile_side)];
                            const Pixel composed=destination?source_over(sample,destination):sample;
                            updated|=composed!=destination;destination=composed;
                        }
                    }
                }
                if (updated) result.write_tile(tx, ty, *scratch);
            }
            if (progress) progress(static_cast<unsigned>(50U +
                (static_cast<std::uint64_t>(ty) - static_cast<std::uint64_t>(ty0) + 1U) * 50U /
                    (static_cast<std::uint64_t>(ty1) - static_cast<std::uint64_t>(ty0) + 1U)));
        }
    }
    if (progress) progress(100U);
    return result;
}

} // namespace cs
