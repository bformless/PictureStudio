#pragma once
#include "gih_dynamics.hpp"
#include <limits>

namespace cs {
// Immutable dynamic vector tip. Geometry supplies direction; a captured profile may supply device ranks.
// A fixed random sequence makes clipping, redraw and export order-independent.
class VectorPipe {
public:
    // Validate the bounded source and precompute only nondirectional rank components.
    explicit VectorPipe(std::shared_ptr<const RasterPipe> source,std::uint32_t seed,bool allow_device=false):source_(std::move(source)),seed_(seed) {
        if (!source_ || (!allow_device && !source_->dynamics.basic_device_supported())) throw std::invalid_argument("Vector pipe requires no live tilt or velocity signals");
        const auto& pipe=source_->pipe;
        validate_gih_field(pipe.name);validate_gih_field(pipe.parameters);
        if (pipe.parameters.size()+4U>gih_line_limit) throw std::invalid_argument("Vector pipe header exceeds limit");
        for (const auto& cell:pipe.cells) {
            gbr_detail::validate_name(cell.name);
            if (cell.source_version<1U || cell.source_version>3U) throw std::invalid_argument("Invalid vector pipe cell version");
            const auto n=cell.image->pixels().size();
            if (n>texture_layer_limit-samples_) throw std::length_error("Vector pipe texture budget exceeded");
            samples_+=n;
            const double w=cell.image->width(),h=cell.image->height(),norm=std::hypot(w,h);
            ratios_.push_back({w/norm,h/norm});
        }
        angular_=source_->dynamics.uses(PipeSelect::Angular);
        if (source_->dynamics.uses(PipeSelect::Random)) {
            base_.reserve(bitmap_stamp_limit);
            std::mt19937 random(seed_);
            for (std::size_t i=0;i<bitmap_stamp_limit;++i)
                base_.push_back(static_cast<std::uint8_t>(source_->dynamics.select(i,{0,0,0,-1,-1},random)));
        }
    }
    // Borrow the immutable original interchange payload.
    [[nodiscard]] const std::shared_ptr<const RasterPipe>& source() const noexcept {return source_;}
    // Return the fixed replay seed.
    [[nodiscard]] std::uint32_t seed() const noexcept {return seed_;}
    // Report the logical texture payload including every cell.
    [[nodiscard]] std::size_t samples() const noexcept {return samples_;}
    // Report whether path tangent calculation is necessary.
    [[nodiscard]] bool angular() const noexcept {return angular_;}
    // Return the normalized cell width.
    [[nodiscard]] double width_ratio(std::size_t cell) const noexcept {return ratios_[cell].first;}
    // Return the normalized cell height.
    [[nodiscard]] double height_ratio(std::size_t cell) const noexcept {return ratios_[cell].second;}
    // Select a cell for the bounded ordinal and validated normalized device inputs.
    [[nodiscard]] std::size_t select(std::size_t dab,PipeSample s) const noexcept {
        if (dab>=bitmap_stamp_limit || !valid_pipe_sample(s)) return 0;
        std::size_t index=0;
        for (const auto& a:source_->dynamics.axes()) {
            const auto rank=(a.mode==PipeSelect::Incremental && !base_.empty())?0U:pipe_axis_rank(a,dab,s);
            index=index*a.rank+rank;
        }
        return base_.empty()?index:index+base_[dab];
    }
    // Retain the legacy geometry/width-derived selector for old objects.
    [[nodiscard]] std::size_t select(std::size_t dab,double angle,double pressure) const noexcept {
        return select(dab,PipeSample{pressure,angle,0,0,0});
    }

private:
    std::shared_ptr<const RasterPipe> source_;
    std::uint32_t seed_;
    std::size_t samples_=0;
    bool angular_=false;
    std::vector<std::pair<double,double>> ratios_;
    std::vector<std::uint8_t> base_;
};
// Construct a vector tip without changing the original raster pipe or its samples.
[[nodiscard]] inline BitmapBrush bitmap_pipe_tip(std::shared_ptr<const RasterPipe> source,double spacing,std::uint32_t seed=0,bool allow_device=false) {
    if (!std::isfinite(spacing) || spacing<.1 || spacing>4.) throw std::invalid_argument("Invalid vector pipe spacing");
    auto plan=std::make_shared<const VectorPipe>(std::move(source),seed,allow_device);
    const auto& cell=plan->source()->pipe.cells.front();
    return {cell.image,spacing,cell.mask,std::move(plan)};
}
// Borrow the original ordered cells for loss-aware GIH interchange.
[[nodiscard]] inline std::shared_ptr<const RasterPipe> vector_gih_source(const BitmapBrush& tip) {
    if (!tip.pipe) throw std::invalid_argument("Select a dynamic vector brush");
    return tip.pipe->source();
}
// Count logical texture samples even when immutable payloads share ownership.
[[nodiscard]] inline std::size_t bitmap_payload_samples(const BitmapBrush& tip) noexcept {
    return tip.pipe?tip.pipe->samples():(tip.image?tip.image->pixels().size():0U);
}
} // namespace cs
