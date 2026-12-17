#pragma once

#include "studio_presets.hpp"
#include "gih_dynamics.hpp"
#include <cmath>
#include <limits>
#include <optional>

namespace cs {

// Snapshot the supported brush attributes; vector-only features are explicitly rejected.
struct RasterBitmapSettings {
    BitmapBrush tip;
    int diameter=1;
    NibMap nib;
    Pixel color=0xff000000U;
    bool erase=false;
    bool analytic=false;
    StrokePattern pattern=StrokePattern::Solid;
    std::shared_ptr<const RasterPipe> pipe;
    std::uint32_t seed=0;
    PressureResponse response{};
    bool device_rotation=false; // Add real device twist to the preset angle.
};

// Validate a centered reusable bitmap or analytic nib before activating the raster brush.
[[nodiscard]] inline RasterBitmapSettings raster_bitmap_settings(const BrushPreset& preset,Pixel color) {
    validate_brush_preset(preset);
    if ((preset.bitmap && preset.pattern!=StrokePattern::Solid) || preset.placement!=StrokePlacement::Center || !preset.profile.empty())
        throw std::invalid_argument("Raster brush requires a centered tip without a vector width profile; bitmap tips require solid strokes");
    if (preset.pipe) {
        const auto& cell=preset.pipe->pipe.cells.front();
        return {{cell.image,preset.pipe_spacing,cell.mask},preset.width,NibMap::make(1,0),color,false,false,StrokePattern::Solid,preset.pipe,preset.pipe_seed};
    }
    return {preset.bitmap.value_or(BitmapBrush{}),preset.width,NibMap::make(preset.aspect,preset.angle),color,false,!preset.bitmap,preset.pattern,{},0};
}

// Keep the spacing phase across mouse events, without repeating shared endpoints.
// State owns immutable settings and borrows Painter only during each call.
class RasterBitmapStroke {
public:
    static constexpr std::size_t sample_budget=64U*1024U*1024U;
    // Validate before the first dab; callers own the enclosing edit history.
    RasterBitmapStroke(RasterBitmapSettings settings,Point start):settings_(std::move(settings)),last_(start) {
        validate_point(start);settings_.response.validate();
        if (settings_.tip.pipe || settings_.tip.device) throw std::invalid_argument("Captured vector tip requires explicit raster preset conversion");
        if (settings_.pipe && (settings_.analytic || settings_.pattern!=StrokePattern::Solid ||
            settings_.tip.image!=settings_.pipe->pipe.cells.front().image || settings_.tip.tint!=settings_.pipe->pipe.cells.front().mask))
            throw std::invalid_argument("Dynamic pipe requires a solid raster tip");
        if ((!settings_.analytic && (!settings_.tip.image || !std::isfinite(settings_.tip.spacing) || settings_.tip.spacing<.1 || settings_.tip.spacing>4 || settings_.pattern!=StrokePattern::Solid)) ||
            (settings_.analytic && (settings_.tip.image || settings_.pattern>StrokePattern::Dot)) ||
            settings_.diameter<1 || settings_.diameter>256 || !std::isfinite(settings_.nib.aspect) || settings_.nib.aspect<.1 || settings_.nib.aspect>1 ||
            !std::isfinite(settings_.nib.c) || !std::isfinite(settings_.nib.s) || std::abs(std::hypot(settings_.nib.c,settings_.nib.s)-1)>1e-12)
            throw std::invalid_argument("Invalid raster bitmap brush settings");
        if (settings_.pipe) {
            random_.emplace(settings_.seed);
            if (settings_.pipe->dynamics.random_placement()) placement_=settings_.seed;
        }
        const auto side=static_cast<std::size_t>(settings_.diameter)+2U;
        stamp_limit_=sample_budget/(side*side);
        step_=settings_.analytic?settings_.diameter*settings_.nib.aspect*0.25:settings_.diameter*settings_.tip.spacing;
    }
    // Paint the initial dab exactly once using the pressure-only compatibility interface.
    void begin(Painter& painter,double pressure=1.0) {begin_device(painter,PipeInput{pressure,{},{},{}});}
    // Capture valid initial signals before starting the stroke or changing the image.
    void begin_device(Painter& painter,const PipeInput& input) {
        if (started_) throw std::logic_error("Raster bitmap stroke already started");
        validate_brush_pressure(input.pressure);
        if (!valid_pipe_input(input) || !rotation_available(input)) throw std::invalid_argument("Missing or invalid pen input");
        if (settings_.pipe && !settings_.pipe->dynamics.accepts(input)) throw std::invalid_argument("Missing or invalid GIH device input");
        dab(painter,{last_.x+.5,last_.y+.5},{input.pressure,0,0,input.tilt_x.value_or(0),input.tilt_y.value_or(0)},0,input.rotation.value_or(0));
        last_input_=input;last_rotation_=settings_.device_rotation?input.rotation.value_or(0.0):0.0;
        started_=true;count_=1U;remaining_=step_;
    }
    // Preserve the established pressure-only interface for ordinary raster brushes.
    [[nodiscard]] bool advance(Painter& painter,Point next,double pressure=1.0) {
        return advance_impl(painter,next,PipeInput{pressure,{},{},{}},0.0,!settings_.device_rotation);
    }
    // Interpolate pressure and measured tilt at nominal-distance stamps; velocity is per segment.
    // False means missing device data or exhausted work budget rejected the entire segment.
    [[nodiscard]] bool advance_device(Painter& painter,Point next,const PipeInput& input) {
        return advance_impl(painter,next,input,settings_.device_rotation?input.rotation.value_or(0.0):0.0,rotation_available(input));
    }
private:
    // Share spacing and work validation while keeping the legacy path free of optional angle reads.
    [[nodiscard]] bool advance_impl(Painter& painter,Point next,const PipeInput& input,double rotation,bool rotation_valid) {
        if (!started_) throw std::logic_error("Raster bitmap stroke not started");
        validate_point(next);validate_brush_pressure(input.pressure);
        if (!rotation_valid || !valid_pipe_input(input)) return false;
        const double dx=static_cast<double>(next.x)-last_.x,dy=static_cast<double>(next.y)-last_.y,length=std::hypot(dx,dy);
        double velocity=0;
        if (settings_.pipe) {
            const auto& dynamics=settings_.pipe->dynamics;
            if (!dynamics.accepts(input)) return false;
            if (dynamics.uses(PipeSelect::Velocity)) {
                if (!last_input_.milliseconds || !input.milliseconds) return false;
                const auto measured=GihDynamics::speed(length,*last_input_.milliseconds,*input.milliseconds);
                if (!measured) return false;
                velocity=*measured;
            }
        }
        if (length==0) {last_input_=input;last_rotation_=rotation;return true;}
        const double tolerance=32*std::numeric_limits<double>::epsilon()*std::max({1.0,length,step_});
        const double available=length+tolerance-remaining_;
        std::size_t n=0;
        const double end=travelled_+length;
        if (placement_) {
            // Count all new stochastic stamps before any dab or RNG mutation.
            if (!std::isfinite(end) || !(end>travelled_)) return false;
            while (pipe_stamp_distance(count_+n,step_,placement_)<=end) {
                if (n==stamp_limit_-count_) return false;
                ++n;
            }
        } else {
            n=available<0?0U:static_cast<std::size_t>(std::floor(available/step_))+1U;
            if (n>stamp_limit_-count_) return false;
        }
        const auto angle=settings_.pipe?GihDynamics::direction(dx,dy):0.0;
        const auto dash=stroke_dash(settings_.pattern,settings_.diameter);
        for (std::size_t i=0;i<n;++i) {
            const double distance=placement_?pipe_stamp_distance(count_+i,step_,placement_)-travelled_:
                remaining_+static_cast<double>(i)*step_;
            const double t=std::clamp(distance/length,0.0,1.0);
            if (settings_.pattern==StrokePattern::Solid || std::fmod(static_cast<double>(count_+i)*step_,dash.on+dash.off)<dash.on) {
                const double pressure=std::lerp(last_input_.pressure,input.pressure,t);
                const PipeSample sample{pressure,angle,velocity,std::lerp(last_input_.tilt_x.value_or(0),input.tilt_x.value_or(0),t),
                    std::lerp(last_input_.tilt_y.value_or(0),input.tilt_y.value_or(0),t)};
                const double angle_at_dab=settings_.device_rotation?interpolate_pen_rotation(last_rotation_,rotation,t):0;
                dab(painter,{last_.x+.5+t*dx,last_.y+.5+t*dy},sample,count_+i,angle_at_dab);
            }
        }
        if (placement_) travelled_=end;
        else {
            remaining_+=static_cast<double>(n)*step_-length;
            // Bound accumulated endpoint rounding without introducing a second endpoint dab.
            remaining_=std::clamp(remaining_,std::nextafter(0.0,1.0),step_);
        }
        count_+=n;last_=next;last_input_=input;last_rotation_=rotation;return true;
    }
public:
    // Report the number of ordered stamps emitted by this gesture.
    [[nodiscard]] std::size_t count() const noexcept {return count_;}
    // Return the fixed stroke diameter for display invalidation.
    [[nodiscard]] int diameter() const noexcept {return settings_.diameter;}
private:
    // An enabled twist mode requires a real normalized angle at every accepted sample.
    [[nodiscard]] bool rotation_available(const PipeInput& input) const noexcept {
        return !settings_.device_rotation || (input.rotation && valid_pen_rotation(*input.rotation));
    }
    // Resolve the cell and measured tip angle at each nominal dab without changing rank selection.
    void dab(Painter& painter,VectorPoint center,const PipeSample& input,std::size_t index,double rotation) {
        const double diameter=settings_.response.diameter.at(input.pressure),opacity=settings_.response.opacity.at(input.pressure);
        auto nib=settings_.nib;
        if (settings_.device_rotation && rotation!=0) {
            const auto twist=NibMap::make(nib.aspect,rotation);
            nib.c=settings_.nib.c*twist.c-settings_.nib.s*twist.s;
            nib.s=settings_.nib.s*twist.c+settings_.nib.c*twist.s;
        }
        if (!settings_.pipe) {raster_bitmap_dab(painter,settings_,center,diameter,opacity,settings_.tip,nib);return;}
        const auto selected=settings_.pipe->dynamics.select(index,input,*random_);
        const auto& cell=settings_.pipe->pipe.cells[selected];
        const BitmapBrush tip{cell.image,settings_.tip.spacing,cell.mask};
        raster_bitmap_dab(painter,settings_,center,diameter,opacity,tip,nib);
    }
    // Sample an immutable oriented tip at pixel centers through the ordinary Painter.
    // A zero-alpha tip sample never touches a pixel or its undo tile.
    static void raster_bitmap_dab(Painter& painter,const RasterBitmapSettings& settings,VectorPoint center,double diameter_factor,double opacity,const BitmapBrush& tip,NibMap nib) {
        if (diameter_factor<=0 || opacity<0.5/255.0) return; // No coverage or even full alpha rounds to zero.
        const double diameter=static_cast<double>(settings.diameter)*diameter_factor;
        const double radius=diameter*.5;
        BitmapStamp stamp{};
        if (!settings.analytic) {
            const double iw=tip.image->width(),ih=tip.image->height();
            const double scale=diameter/std::hypot(iw,ih);
            stamp={center,iw*scale,ih*scale*nib.aspect,nib.c,nib.s};
        }
        const int left=static_cast<int>(std::floor(center.x-radius)),right=static_cast<int>(std::ceil(center.x+radius));
        const int top=static_cast<int>(std::floor(center.y-radius)),bottom=static_cast<int>(std::ceil(center.y+radius));
        for (int y=top;y<bottom;++y) for (int x=left;x<right;++x) {
            Pixel color=0;
            if (settings.analytic) {
                const auto p=nib.inverse({x+.5-center.x,y+.5-center.y});
                if (p.x*p.x+p.y*p.y<=radius*radius) color=settings.color;
            } else color=bitmap_stamp_pixel(tip,stamp,{x+.5,y+.5},settings.color);
            if (opacity!=1.0) color=(color&0x00ffffffU)|(static_cast<Pixel>(std::lround(static_cast<double>(color>>24U)*opacity))<<24U);
            if (color>>24U) {
                if (settings.erase) painter.replace(x,y,0U,color>>24U);
                else painter.dot(x,y,color);
            }
        }
    }

    RasterBitmapSettings settings_;
    Point last_;
    double step_=0,remaining_=0,travelled_=0;
    PipeInput last_input_;
    double last_rotation_=0;
    std::size_t count_=0,stamp_limit_=0;
    bool started_=false;
    std::optional<std::mt19937> random_;
    std::optional<std::uint32_t> placement_;
    // Restrict coordinates before converting the stamp bounding box to integers.
    static void validate_point(Point p) {
        if (p.x<-max_dimension || p.x>max_dimension || p.y<-max_dimension || p.y>max_dimension)
            throw std::invalid_argument("Raster bitmap stroke coordinate outside supported range");
    }
};

} // namespace cs
