#pragma once
#include "raster.hpp"
#include "pressure_response.hpp"
#include <algorithm>
#include <cmath>
#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace cs {
inline constexpr unsigned texture_side_limit=256;
inline constexpr std::size_t texture_layer_limit=4'194'304;
// Immutable, bounded straight-alpha RGBA texture shared by objects and history.
class VectorTexture {
public:
    // Validate shape and ownership before publishing a texture.
    VectorTexture(unsigned width,unsigned height,std::vector<Pixel> pixels):width_(width),height_(height),pixels_(std::move(pixels)) {
        if (!width_ || !height_ || width_>texture_side_limit || height_>texture_side_limit || pixels_.size()!=static_cast<std::size_t>(width_)*height_) throw std::invalid_argument("Texture must be 1..256 pixels in each dimension");
    }
    // Return the tile width.
    [[nodiscard]] unsigned width() const noexcept {return width_;}
    // Return the tile height.
    [[nodiscard]] unsigned height() const noexcept {return height_;}
    // Borrow row-major texture data.
    [[nodiscard]] std::span<const Pixel> pixels() const noexcept {return pixels_;}
    // Sample repeating nearest-neighbor cells in normalized coordinates.
    [[nodiscard]] Pixel sample(double u,double v) const noexcept {
        if (!std::isfinite(u) || !std::isfinite(v)) return 0;
        const auto x=std::min(width_-1U,static_cast<unsigned>((u-std::floor(u))*width_));
        const auto y=std::min(height_-1U,static_cast<unsigned>((v-std::floor(v))*height_));
        return pixels_[static_cast<std::size_t>(y)*width_+x];
    }
private:
    unsigned width_,height_;
    std::vector<Pixel> pixels_;
};
using VectorTexturePtr=std::shared_ptr<const VectorTexture>;
// A document-owned bitmap tip. Spacing is a multiple of the nominal stroke width.
class VectorPipe;
// One captured spatial anchor, normalized to the original sampled contour length.
// Velocity is the measured incoming segment speed; rotation is reported degrees.
struct BitmapDeviceKnot {double position=0,pressure=1,tilt_x=0,tilt_y=0,velocity=0,rotation=0;};
inline constexpr std::size_t bitmap_device_knot_limit=8192;
// Gesture-specific data, separate from the reusable tip and editable diameter profile.
struct BitmapDeviceProfile {
    PressureCurve opacity;
    bool tilt_x=false,tilt_y=false,velocity=false,rotation=false;
    bool incoming_angle=false; // Initial rank zero, incoming chord at an exact vertex.
    std::vector<BitmapDeviceKnot> knots;
    // Validate domains, channel presence and a strictly ordered normalized arc.
    void validate() const {
        opacity.validate();
        if (knots.size()<2U || knots.size()>bitmap_device_knot_limit || knots.front().position!=0 || knots.back().position!=1)
            throw std::invalid_argument("Invalid bitmap device profile extent");
        for (std::size_t i=0;i<knots.size();++i) {
            const auto& k=knots[i];
            if (!(k.position>=0 && k.position<=1 && k.pressure>=0 && k.pressure<=1 && k.tilt_x>=-1 && k.tilt_x<=1 &&
                k.tilt_y>=-1 && k.tilt_y<=1 && k.velocity>=0 && k.velocity<=1 && valid_pen_rotation(k.rotation)) ||
                (i && !(k.position>knots[i-1U].position)) || (!tilt_x && k.tilt_x!=0) || (!tilt_y && k.tilt_y!=0) ||
                (!velocity && k.velocity!=0) || (!rotation && k.rotation!=0))
                throw std::invalid_argument("Invalid bitmap device knot");
        }
    }
    // Interpolate spatial signals, use the incoming measured speed for each segment.
    [[nodiscard]] BitmapDeviceKnot at(double position) const noexcept {
        const auto it=std::lower_bound(knots.begin(),knots.end(),position,
            // Locate the ending anchor of the current original interval.
            [](const BitmapDeviceKnot& k,double x){return k.position<x;});
        if (it==knots.begin()) return knots.front();
        if (it==knots.end()) return knots.back();
        const auto& b=*it;const auto& a=*(it-1);
        const double t=(position-a.position)/(b.position-a.position);
        return {position,std::lerp(a.pressure,b.pressure,t),std::lerp(a.tilt_x,b.tilt_x,t),std::lerp(a.tilt_y,b.tilt_y,t),
            b.velocity,interpolate_pen_rotation(a.rotation,b.rotation,t)};
    }
};
// Restrict an immutable signal profile to a nonempty normalized arc interval.
[[nodiscard]] inline std::shared_ptr<const BitmapDeviceProfile> slice_bitmap_device(
        const std::shared_ptr<const BitmapDeviceProfile>& profile,double first,double last) {
    if (!profile || !(first>=0 && first<last && last<=1)) throw std::invalid_argument("Invalid bitmap device interval");
    if (first==0 && last==1) return profile;
    auto out=std::make_shared<BitmapDeviceProfile>();
    out->opacity=profile->opacity;out->tilt_x=profile->tilt_x;out->tilt_y=profile->tilt_y;
    out->velocity=profile->velocity;out->rotation=profile->rotation;out->incoming_angle=profile->incoming_angle;
    auto a=profile->at(first);a.position=0;out->knots.push_back(a);
    for (auto k:profile->knots) if (k.position>first && k.position<last) {
        k.position=(k.position-first)/(last-first);out->knots.push_back(k);
    }
    auto b=profile->at(last);b.position=1;out->knots.push_back(b);out->validate();return out;
}
// Document-owned bitmap tip and optional gesture-specific signal profile.
struct BitmapBrush {
    VectorTexturePtr image;double spacing=0.5;bool tint=true;std::shared_ptr<const VectorPipe> pipe={};
    std::shared_ptr<const BitmapDeviceProfile> device={};
};
inline constexpr std::size_t bitmap_stamp_limit=16384,bitmap_layer_stamp_limit=262144;
} // namespace cs
