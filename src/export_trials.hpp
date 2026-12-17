#pragma once

#include "wic_codec.hpp"
#include "optimization_trial.hpp"
#include "pat_header.hpp"
#include <algorithm>
#include <array>
#include <optional>
#include <stdexcept>
#include <utility>

namespace cs {

// Freeze an encoder choice and all settings independently of the active controls.
struct ExportTrialRequest {
    std::wstring extension;
    ImageExportOptions options;
};

// Own one actual encoded trial and its checkerboard-only display buffer.
struct ExportTrial {
    ExportTrialRequest request;
    EncodedExportPreview encoded;
    std::vector<Pixel> display_pixels;
    std::uint64_t revision{};
};

// Calculate the number of retained variants from one shared decoded-pixel budget.
[[nodiscard]] constexpr unsigned export_trial_capacity(int width,int height) noexcept {
    if (!valid_image_dimensions(width,height)||width>export_preview_side_limit||height>export_preview_side_limit) return 0;
    const auto pixels=static_cast<std::uint64_t>(width)*static_cast<unsigned>(height);
    return static_cast<unsigned>(std::min<std::uint64_t>(3U,export_preview_pixel_limit/pixels));
}

// Preserve exact previews whenever the existing shared budget permits them.
[[nodiscard]] inline PngTrialPlan plan_export_preview(Rect region,int canvas_width,int canvas_height) {
    if (!valid_image_dimensions(canvas_width,canvas_height)||!studio_region(region,canvas_width,canvas_height))
        throw std::invalid_argument("Invalid export preview region");
    if (export_trial_capacity(region.w,region.h)) return {region,region.w,region.h};
    return plan_png_trial(region,canvas_width,canvas_height);
}

// Map an inspected sample pixel to its actual source coordinate.
[[nodiscard]] inline Point export_preview_source_point(const PngTrialPlan& plan,Point p) {
    if (!studio_region(plan.region,max_dimension,max_dimension)||plan.width<1||plan.height<1||
        plan.width>plan.region.w||plan.height>plan.region.h||p.x<0||p.y<0||p.x>=plan.width||p.y>=plan.height)
        throw std::invalid_argument("Invalid preview sample coordinate");
    // Use the same center-of-cell convention as capture_png_trial.
    const auto axis=[](int origin,int extent,int count,int index) noexcept {
        return origin+static_cast<int>(((2ULL*static_cast<unsigned>(index)+1U)*static_cast<unsigned>(extent))/(2ULL*static_cast<unsigned>(count)));
    };
    return {axis(plan.region.x,plan.region.w,plan.width,p.x),axis(plan.region.y,plan.region.h,plan.height,p.y)};
}

// Validate known native format dimensions against the full region, not the sample.
inline void validate_export_trial_format(std::wstring_view extension,const PngTrialPlan& plan) {
    if (!valid_image_dimensions(plan.region.w,plan.region.h)) throw std::invalid_argument("Invalid export dimensions");
    const int limit=extension==L".ico"?256:(extension==L".gif"||extension==L".tga")?65535:
        extension==L".pat"?pat::dimension_limit:max_dimension;
    if (plan.region.w>limit||plan.region.h>limit) throw std::invalid_argument("Full export region exceeds the selected format's dimensions");
}

// Hold up to three independent actual encoder trials, with no silent eviction.
class ExportTrials {
public:
    // Fix geometry and memory allowance for the lifetime of the modal preview.
    ExportTrials(int width,int height):capacity_(export_trial_capacity(width,height)),
        pixels_(capacity_?static_cast<std::size_t>(width)*static_cast<std::size_t>(height):0U) {}

    // Return the number of trial slots that fit the shared memory allowance.
    [[nodiscard]] unsigned capacity() const noexcept {return capacity_;}

    // Return an immutable historical variant; absent or unavailable slots are empty.
    [[nodiscard]] const ExportTrial* get(unsigned slot) const noexcept {
        return slot<slots_.size()&&slot<capacity_&&slots_[slot]?&*slots_[slot]:nullptr;
    }

    // Commit a completed variant only after validating its geometry and result state.
    void replace(unsigned slot,ExportTrial trial) {
        if (slot>=slots_.size()||slot>=capacity_||trial.request.extension.empty()||!trial.encoded.bytes||
            (trial.encoded.pixels.empty()?(!trial.display_pixels.empty()||trial.encoded.decode_warning.empty()):
             (trial.encoded.pixels.size()!=pixels_||trial.display_pixels.size()!=pixels_||!trial.encoded.decode_warning.empty())))
            throw std::invalid_argument("Invalid export comparison trial");
        slots_[slot]=std::move(trial);
    }

    // Release retained trials when the source or generation domain is invalidated.
    void clear() noexcept {for (auto& trial:slots_) trial.reset();}
private:
    unsigned capacity_;
    std::size_t pixels_;
    std::array<std::optional<ExportTrial>,3> slots_{};
};

// Partition a bounded screen area into one, two or four nonoverlapping panes.
// Mode 0/1: original/encoded, 2: side-by-side, 3: 2x2 comparison.
[[nodiscard]] constexpr std::array<Rect,4> export_preview_panes(Rect area,unsigned mode) noexcept {
    std::array<Rect,4> result{};
    if (mode>3U||area.w<1||area.h<1||area.w>100000||area.h>100000||
        area.x<-100000||area.x>100000||area.y<-100000||area.y>100000) return result;
    if (mode<2U) {result[0]=area;return result;}
    constexpr int gap=5;
    if (area.w<gap+2||(mode==3U&&area.h<gap+2)) return result;
    const int left=(area.w-gap)/2,right=area.w-gap-left;
    const int top=mode==3U?(area.h-gap)/2:area.h;
    result[0]={area.x,area.y,left,top};result[1]={area.x+left+gap,area.y,right,top};
    if (mode==3U) {
        const int bottom=area.h-gap-top;
        result[2]={area.x,area.y+top+gap,left,bottom};result[3]={area.x+left+gap,area.y+top+gap,right,bottom};
    }
    return result;
}

} // namespace cs
