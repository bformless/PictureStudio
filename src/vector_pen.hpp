#pragma once

#include "document.hpp"
#include "curve_width.hpp"
#include "pressure_response.hpp"
#include "vector_appearance.hpp"
#include "studio_presets.hpp"
#include "vector_pipe.hpp"

namespace cs {
// Fixed centered stroke appearance selected before one pressure gesture.
struct VectorPenAppearance {
    StrokePattern pattern=StrokePattern::Solid;
    double aspect=1,angle=0;
    std::optional<BitmapBrush> bitmap;
};
// Convert a centered raster preset without inventing a dynamic input channel.
[[nodiscard]] inline VectorPenAppearance vector_pen_appearance(const BrushPreset& preset,bool allow_device=false) {
    validate_brush_preset(preset);
    if (preset.placement!=StrokePlacement::Center || !preset.profile.empty())
        throw std::invalid_argument("Vector pen requires a centered tip without a stored width profile");
    return {preset.pattern,preset.aspect,preset.angle,preset.pipe?
        std::optional<BitmapBrush>{bitmap_pipe_tip(preset.pipe,preset.pipe_spacing,preset.pipe_seed,allow_device)}:preset.bitmap};
}
// Capture a bounded open vector centerline with real pressure-derived widths.
// A stationary sample replaces the previous width at that spatial position.
class VectorPenDraft {
public:
    // Snapshot the response and nominal stroke appearance for one contact.
    VectorPenDraft(Point first,double pressure,PressureCurve response,Pixel ink,int width,VectorPenAppearance appearance={})
        :response_(response),ink_(ink),width_(width),appearance_(std::move(appearance)) {
        validate_appearance();
        if (appearance_.bitmap && appearance_.bitmap->pipe &&
            (appearance_.bitmap->pipe->source()->dynamics.uses(PipeSelect::Pressure) ||
             !appearance_.bitmap->pipe->source()->dynamics.basic_device_supported()))
            throw std::invalid_argument("Vector pen pipe requires captured raw device signals");
        static_cast<void>(append(first,pressure));
    }
    // Capture bitmap device inputs independently of the mapped diameter response.
    VectorPenDraft(Point first,const PipeInput& input,PressureResponse response,Pixel ink,int width,
        VectorPenAppearance appearance,bool rotation)
        :response_(response.diameter),ink_(ink),width_(width),appearance_(std::move(appearance)),device_(BitmapDeviceProfile{}) {
        validate_appearance();response.validate();
        if (!appearance_.bitmap) throw std::invalid_argument("Captured vector dynamics require a bitmap tip");
        device_->opacity=response.opacity;device_->rotation=rotation;
        if (appearance_.bitmap->pipe) {
            const auto& d=appearance_.bitmap->pipe->source()->dynamics;
            device_->tilt_x=d.uses(PipeSelect::TiltX);device_->tilt_y=d.uses(PipeSelect::TiltY);device_->velocity=d.uses(PipeSelect::Velocity);
            device_->incoming_angle=d.uses(PipeSelect::Angular);
        }
        static_cast<void>(append_device(first,input));
    }
    // Report whether this draft uses the captured bitmap device contract.
    [[nodiscard]] bool captures_device() const noexcept {return device_.has_value();}
    // Return true for a new spatial anchor, false for a stationary update.
    [[nodiscard]] bool append(Point point,double pressure) {
        if (device_) throw std::invalid_argument("Captured vector bitmap requires device input");
        return append_sample(point,pressure,{});
    }
    // Validate actual required signals and derive speed from document pixels and event time.
    [[nodiscard]] bool append_device(Point point,const PipeInput& input) {
        if (!device_) throw std::logic_error("Vector pen is not capturing device dynamics");
        validate_brush_pressure(input.pressure);
        if (!valid_pipe_input(input)) throw std::invalid_argument("Invalid vector bitmap device input");
        if (appearance_.bitmap->pipe && !appearance_.bitmap->pipe->source()->dynamics.accepts(input))
            throw std::invalid_argument("Missing or invalid GIH device input");
        if ((device_->tilt_x && !input.tilt_x) || (device_->tilt_y && !input.tilt_y) ||
            (device_->velocity && !input.milliseconds) || (device_->rotation && (!input.rotation || !valid_pen_rotation(*input.rotation))))
            throw std::invalid_argument("Missing or invalid vector bitmap device signal");
        BitmapDeviceKnot k;k.pressure=input.pressure;
        if (device_->tilt_x) k.tilt_x=input.tilt_x.value_or(0);
        if (device_->tilt_y) k.tilt_y=input.tilt_y.value_or(0);
        if (device_->rotation) k.rotation=input.rotation.value_or(0);
        if (device_->velocity && !samples_.empty()) {
            const double length=std::hypot(point.x+.5-samples_.back().point.x,point.y+.5-samples_.back().point.y);
            if (!milliseconds_) throw std::logic_error("Missing preceding timestamp");
            const auto speed=GihDynamics::speed(length,*milliseconds_,input.milliseconds.value_or(0));
            if (!speed) throw std::invalid_argument("Invalid vector bitmap device time interval");
            // Stationary updates change the anchor signals, not its preceding segment speed.
            k.velocity=length>0?*speed:samples_.back().device.velocity;
        }
        const auto moved=append_sample(point,input.pressure,k);
        milliseconds_=input.milliseconds;return moved;
    }
    // Build an editable path without publishing a partial or unrepresentable profile.
    [[nodiscard]] Graphic finish() const {
        VectorContour contour;contour.nodes.reserve(std::max<std::size_t>(samples_.size(),2U));
        for (const auto& s:samples_) contour.nodes.push_back(s.point);
        if (samples_.size()==1U) contour.nodes.push_back(contour.nodes.front());
        auto geometry=make_vector_geometry({std::move(contour)});
        const auto& arc=geometry->arc_lengths().front();
        auto result=path_graphic(geometry,ink_,0,width_,false);
        result.stroke_pattern=appearance_.pattern;result.nib_aspect=appearance_.aspect;result.nib_angle=appearance_.angle;
        result.bitmap_brush=appearance_.bitmap;
        if (samples_.size()==1U) {
            const auto width=samples_.front().factor;
            if (width!=1.0) result.width_profile={{0,width},{65535,width}};
        } else {
            std::vector<curve_width::Knot> desired;desired.reserve(samples_.size());
            bool uniform=true;
            for (std::size_t i=0;i<samples_.size();++i) {
                const double position=i+1U==samples_.size()?65535.0:arc[i]/arc.back()*65535.0;
                if (i && !(position>desired.back().x)) throw std::invalid_argument("Vector pen arc below profile resolution");
                desired.push_back({position,samples_[i].factor});uniform=uniform && samples_[i].factor==1.0;
            }
            // Preserve the established 1/4096 width-factor error contract.
            if (!uniform) result.width_profile=curve_width::fit(desired);
        }
        if (device_) {
            auto profile=*device_;profile.knots.reserve(std::max<std::size_t>(samples_.size(),2U));
            for (std::size_t i=0;i<samples_.size();++i) {
                auto k=samples_[i].device;
                k.position=samples_.size()==1U?0:i+1U==samples_.size()?1:arc[i]/arc.back();
                profile.knots.push_back(k);
            }
            if (samples_.size()==1U) {auto last=profile.knots.front();last.position=1;profile.knots.push_back(last);}
            profile.validate();result.bitmap_brush->device=std::make_shared<const BitmapDeviceProfile>(std::move(profile));
        }
        validate_graphic(result);return result;
    }
private:
    // One distinct spatial anchor with mapped size and captured device values.
    struct Sample {VectorPoint point;double factor;BitmapDeviceKnot device;};
    PressureCurve response_;
    Pixel ink_;
    int width_;
    VectorPenAppearance appearance_;
    std::optional<BitmapDeviceProfile> device_;
    std::optional<std::uint32_t> milliseconds_;
    std::vector<Sample> samples_;
    // Validate the fixed appearance before a draft can accept any spatial samples.
    void validate_appearance() const {
        response_.validate();
        if (width_<1 || width_>256 || appearance_.pattern>StrokePattern::Dot ||
            !(appearance_.aspect>=.1 && appearance_.aspect<=1) || !(std::abs(appearance_.angle)<=360))
            throw std::invalid_argument("Invalid vector pen appearance");
        if (appearance_.bitmap && (!appearance_.bitmap->image || appearance_.bitmap->device ||
            !(appearance_.bitmap->spacing>=.1 && appearance_.bitmap->spacing<=4)))
            throw std::invalid_argument("Invalid vector pen bitmap tip");
    }
    // Stage a spatial sample and retain the established stationary replacement policy.
    [[nodiscard]] bool append_sample(Point point,double pressure,BitmapDeviceKnot device) {
        const VectorPoint p{point.x+0.5,point.y+0.5};
        if (!(pressure>=0 && pressure<=1) || !valid_vector_point(p)) throw std::invalid_argument("Invalid vector pen sample");
        const double factor=response_.at(pressure);
        if (!samples_.empty() && samples_.back().point.x==p.x && samples_.back().point.y==p.y) {
            samples_.back()={p,factor,device};return false;
        }
        if (samples_.size()>=std::min(max_path_points,vector_node_limit)) throw std::length_error("Vector pen point budget exceeded");
        samples_.push_back({p,factor,device});return true;
    }
};
} // namespace cs
