#pragma once

#include "document.hpp"
#include "png_codec.hpp"
#include "png_reader.hpp"
#include "studio_workspace.hpp"
#include "viewport_tiles.hpp"
#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>
#include <algorithm>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace cs {

// Retain three decoded variants within the existing 8 MiPixel comparison budget.
inline constexpr std::size_t png_trial_pixel_limit=(8U*1024U*1024U)/3U;
inline constexpr int png_trial_dimension_limit=8192;
// Oversized regions use a smaller, explicitly identified whole-region sample.
inline constexpr std::size_t png_overview_pixel_limit=262144U;
inline constexpr int png_overview_dimension_limit=2048;

// Validate dense trial geometry independently of the logical document size.
[[nodiscard]] constexpr bool valid_png_trial_extent(int width,int height) noexcept {
    return width>0 && height>0 && width<=png_trial_dimension_limit && height<=png_trial_dimension_limit &&
        static_cast<std::uint64_t>(width)*static_cast<unsigned>(height)<=png_trial_pixel_limit;
}

// Preserve the requested source region separately from the actual encoded raster.
struct PngTrialPlan {
    Rect region{};
    int width=0,height=0;
    // Distinguish exact pixel trials from reduced, nonrepresentative size trials.
    [[nodiscard]] constexpr bool reduced() const noexcept {return width!=region.w || height!=region.h;}
};

// Round the minor axis to the nearest pixel without overflowing the product.
[[nodiscard]] constexpr int png_overview_minor(int minor,int major,int output_major) noexcept {
    return std::max(1,static_cast<int>((static_cast<std::uint64_t>(minor)*static_cast<unsigned>(output_major)+
        static_cast<unsigned>(major)/2U)/static_cast<unsigned>(major)));
}

// Keep exact dimensions when possible; otherwise find the largest bounded overview.
[[nodiscard]] inline PngTrialPlan plan_png_trial(Rect region,int canvas_width,int canvas_height) {
    if (!valid_image_dimensions(canvas_width,canvas_height) || !studio_region(region,canvas_width,canvas_height))
        throw std::invalid_argument("Invalid PNG preview region");
    if (valid_png_trial_extent(region.w,region.h)) return {region,region.w,region.h};
    const bool landscape=region.w>=region.h;
    const int major=std::max(region.w,region.h),minor=std::min(region.w,region.h);
    int lo=1,hi=std::min(major,png_overview_dimension_limit);
    while (lo<hi) {
        const int mid=lo+(hi-lo+1)/2;
        if (static_cast<std::uint64_t>(mid)*static_cast<unsigned>(png_overview_minor(minor,major,mid))<=png_overview_pixel_limit) lo=mid;
        else hi=mid-1;
    }
    const int reduced_minor=png_overview_minor(minor,major,lo);
    return {region,landscape?lo:reduced_minor,landscape?reduced_minor:lo};
}

// Project pixel centers to monotone source coordinates; no filter or alpha conversion.
[[nodiscard]] inline std::vector<int> png_trial_axis(int origin,int extent,int count) {
    if (origin<0 || extent<1 || origin>max_dimension || extent>max_dimension-origin || count<1 || count>extent)
        throw std::invalid_argument("Invalid PNG preview sample axis");
    std::vector<int> coordinates(static_cast<std::size_t>(count));
    for (int i=0;i<count;++i)
        coordinates[static_cast<std::size_t>(i)]=origin+static_cast<int>((static_cast<std::uint64_t>(2*i+1)*static_cast<unsigned>(extent))/(2U*static_cast<unsigned>(count)));
    return coordinates;
}

// Label the actual measurement domain; reduced trials are never full-image estimates.
[[nodiscard]] inline std::wstring png_trial_scope(const PngTrialPlan& plan) {
    const auto dims=std::to_wstring(plan.width)+L" x "+std::to_wstring(plan.height)+L" px";
    if (!plan.reduced()) return L"Exact region "+dims;
    return L"Sampled overview "+dims+L" of "+std::to_wstring(plan.region.w)+L" x "+std::to_wstring(plan.region.h)+L" px";
}

// Record actual encoded size and straight-ARGB roundtrip differences for one candidate.
struct PngTrialMetrics {
    std::size_t bytes=0;
    std::size_t changed_pixels=0;
    unsigned max_channel_error=0;
    std::uint64_t squared_error=0;
};

// Capture an immutable composite raster and its precise measurement domain.
struct PngTrialSource {
    PngTrialPlan plan;
    std::vector<Pixel> pixels;
};

// Capture an exact region or a bounded nearest-neighbor whole-region overview.
[[nodiscard]] inline PngTrialSource capture_png_trial(Document& document,Rect region,const PixelSelection* coverage=nullptr) {
    const auto plan=plan_png_trial(region,document.width(),document.height());
    if (coverage && (coverage->width()!=document.width() || coverage->height()!=document.height()))
        throw std::invalid_argument("PNG trial coverage canvas mismatch");
    PngTrialSource source{plan,std::vector<Pixel>(static_cast<std::size_t>(plan.width)*static_cast<std::size_t>(plan.height))};
    auto tile=std::make_unique<Tile>();
    if (!plan.reduced()) {
        for (int ty=region.y/tile_side;ty<=(region.y+region.h-1)/tile_side;++ty)
            for (int tx=region.x/tile_side;tx<=(region.x+region.w-1)/tile_side;++tx) {
                document.render_tile(tx,ty,*tile);
                const int ox=tx*tile_side,oy=ty*tile_side;
                const auto part=intersect_mask_rect(region,{ox,oy,tile_side,tile_side});
                for (int y=part.y;y<part.y+part.h;++y) for (int x=part.x;x<part.x+part.w;++x) {
                    const auto p=(*tile)[static_cast<std::size_t>(y-oy)*tile_side+static_cast<std::size_t>(x-ox)];
                    source.pixels[static_cast<std::size_t>(y-region.y)*static_cast<std::size_t>(region.w)+static_cast<std::size_t>(x-region.x)]=coverage?covered_pixel(p,coverage->at(x,y)):p;
                }
            }
        return source;
    }
    const auto xs=png_trial_axis(region.x,region.w,plan.width),ys=png_trial_axis(region.y,region.h,plan.height);
    const auto columns=viewport_tile_runs(xs,document.width()),rows=viewport_tile_runs(ys,document.height());
    // Match the existing canvas sampler: dense groups render a tile, sparse groups use scalar pixels.
    for (const auto& yr:rows) for (const auto& xr:columns) {
        const int tx=xs[static_cast<std::size_t>(xr.first)]/tile_side,ty=ys[static_cast<std::size_t>(yr.first)]/tile_side;
        const bool tiled=static_cast<std::uint64_t>(yr.last-yr.first)*static_cast<unsigned>(xr.last-xr.first)>=64U;
        if (tiled) document.render_tile(tx,ty,*tile);
        for (int py=yr.first;py<yr.last;++py) for (int px=xr.first;px<xr.last;++px) {
            const int x=xs[static_cast<std::size_t>(px)],y=ys[static_cast<std::size_t>(py)];
            const Pixel p=tiled?(*tile)[static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)]:document.pixel(x,y);
            source.pixels[static_cast<std::size_t>(py)*static_cast<std::size_t>(plan.width)+static_cast<std::size_t>(px)]=coverage?covered_pixel(p,coverage->at(x,y)):p;
        }
    }
    return source;
}

// Encode and decode a real PNG entirely in memory; never write or replace user files.
[[nodiscard]] inline PngTrialMetrics png_trial(const PngTrialSource& source,PngOptions options,std::vector<Pixel>* decoded_pixels=nullptr) {
    const int width=source.plan.width,height=source.plan.height;
    if (!valid_png_trial_extent(width,height) ||
        source.pixels.size()!=static_cast<std::size_t>(width)*static_cast<std::size_t>(height))
        throw std::invalid_argument("Invalid PNG trial source");
    // Trials intentionally exclude external metadata and unrequested file access.
    options.metadata=PngOptions::Metadata::Strip;options.metadata_source.clear();options.text_metadata={};
    // Supply the same immutable sample, padding the unused part of every edge tile with zero.
    const TileSupplier supply=[&](int tx,int ty,Tile& tile)->const Tile& {
        if (tx<0 || ty<0 || tx>=(width+tile_side-1)/tile_side || ty>=(height+tile_side-1)/tile_side)
            throw std::out_of_range("PNG trial tile outside sample");
        const int ox=tx*tile_side,oy=ty*tile_side;
        tile.fill(0);
        const int columns=std::min(tile_side,width-ox),rows=std::min(tile_side,height-oy);
        for (int y=0;y<rows;++y) {
            const auto offset=static_cast<std::size_t>(oy+y)*static_cast<std::size_t>(width)+static_cast<std::size_t>(ox);
            std::copy_n(source.pixels.data()+offset,columns,tile.data()+static_cast<std::size_t>(y)*tile_side);
        }
        return tile;
    };
    std::ostringstream output(std::ios::out|std::ios::binary);
    write_png(output,width,height,supply,options);
    auto encoded=std::move(output).str();PngTrialMetrics result;result.bytes=encoded.size();
    std::istringstream input(std::move(encoded),std::ios::in|std::ios::binary);
    auto decoded=read_png_stream(input,16U*bytes_per_mib);
    if (!decoded.image || decoded.image->width()!=width || decoded.image->height()!=height || decoded.precision_reduced)
        throw std::runtime_error("PNG trial roundtrip geometry or precision mismatch");
    std::vector<Pixel> preview;
    if (decoded_pixels) preview.resize(source.pixels.size());
    for (int ty=0;ty<decoded.image->tile_rows();++ty) for (int tx=0;tx<decoded.image->tile_columns();++tx) {
        const auto& tile=decoded.image->tile(tx,ty);
        const int ox=tx*tile_side,oy=ty*tile_side;
        const int columns=std::min(tile_side,width-ox),rows=std::min(tile_side,height-oy);
        for (int y=0;y<rows;++y) for (int x=0;x<columns;++x) {
            const auto before=source.pixels[static_cast<std::size_t>(oy+y)*static_cast<std::size_t>(width)+static_cast<std::size_t>(ox+x)];
            const auto after=tile[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)];
            if (decoded_pixels) preview[static_cast<std::size_t>(oy+y)*static_cast<std::size_t>(width)+static_cast<std::size_t>(ox+x)]=after;
            if (before!=after) ++result.changed_pixels;
            for (unsigned shift=0;shift<32U;shift+=8U) {
                const unsigned a=(before>>shift)&255U,b=(after>>shift)&255U,error=std::max(a,b)-std::min(a,b);
                result.max_channel_error=std::max(result.max_channel_error,error);result.squared_error+=error*error;
            }
        }
    }
    if (decoded_pixels) decoded_pixels->swap(preview);
    return result;
}

// Own four bounded comparable image buffers; each encoded pane is a real PNG decode.
struct PngComparison {
    PngTrialPlan plan;
    std::array<std::vector<Pixel>,4> pixels;
    std::array<PngTrialMetrics,3> metrics;
    unsigned palette_colors=0,alternate_colors=0;
    bool custom_alternate=false;
};

// Compare one exact source, RGBA32 and two independently encoded indexed palettes.
[[nodiscard]] inline PngComparison compare_png(PngTrialSource source,PngOptions options,unsigned alternate_colors) {
    if (options.palette_colors<2U || options.palette_colors>256U || alternate_colors<2U || alternate_colors>256U)
        throw std::invalid_argument("PNG comparison palette must contain 2..256 colors");
    PngComparison result;result.plan=source.plan;
    result.palette_colors=options.palette_colors;result.alternate_colors=alternate_colors;
    auto custom=std::exchange(options.custom_palette,{});
    result.custom_alternate=!custom.empty();
    if (result.custom_alternate) {
        const auto palette=make_indexed_palette({alternate_colors,options.palette_transparency,options.alpha_threshold,custom});
        result.alternate_colors=palette.color_count;
    }
    options.color=PngOptions::Color::Rgba32;result.metrics[0]=png_trial(source,options,&result.pixels[1]);
    options.color=PngOptions::Color::Indexed8;result.metrics[1]=png_trial(source,options,&result.pixels[2]);
    options.palette_colors=alternate_colors;options.custom_palette=std::move(custom);result.metrics[2]=png_trial(source,options,&result.pixels[3]);
    result.pixels[0]=std::move(source.pixels);
    return result;
}

// Transform an owned preview buffer into an opaque checkerboard display, in place.
inline void png_preview_checker(std::span<Pixel> pixels,int width,int height) {
    if (!valid_png_trial_extent(width,height) ||
        pixels.size()!=static_cast<std::size_t>(width)*static_cast<std::size_t>(height))
        throw std::invalid_argument("Invalid PNG preview geometry");
    for (int y=0;y<height;++y) for (int x=0;x<width;++x) {
        const auto i=static_cast<std::size_t>(y)*static_cast<std::size_t>(width)+static_cast<std::size_t>(x);
        pixels[i]=source_over(pixels[i],((x/8+y/8)%2)?0xffc0c0c0U:0xfff0f0f0U);
    }
}

} // namespace cs
