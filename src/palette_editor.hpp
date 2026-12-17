#pragma once

#include "raster.hpp"
#include <algorithm>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace cs {

// Own a modal draft; invalid edits never alter the original palette.
class PaletteDraft {
public:
    PaletteDraft(std::span<const Pixel> initial,std::size_t minimum,std::size_t maximum,bool opaque,bool distinct)
        :colors_(initial.begin(),initial.end()),minimum_(minimum),maximum_(maximum),opaque_(opaque),distinct_(distinct) {
        if (!minimum_ || maximum_>256U || minimum_>maximum_ || colors_.size()<minimum_ || colors_.size()>maximum_)
            throw std::invalid_argument("Invalid palette size");
        for (std::size_t i=0;i<colors_.size();++i)
            if (!acceptable(colors_[i],i)) throw std::invalid_argument("Invalid initial palette color");
    }
    // Borrow the live modal draft without copying color values.
    [[nodiscard]] const std::vector<Pixel>& colors() const noexcept {return colors_;}
    // Decide whether one color is valid, excluding the entry being replaced.
    [[nodiscard]] bool acceptable(Pixel color,std::size_t except) const noexcept {
        if (opaque_ && (color>>24U)!=255U) return false;
        if (distinct_) for (std::size_t i=0;i<colors_.size();++i) if (i!=except && colors_[i]==color) return false;
        return true;
    }
    // Append an explicit color within the palette size and uniqueness constraints.
    bool append(Pixel color) {
        if (!can_append() || !acceptable(color,colors_.size())) return false;
        colors_.push_back(color);return true;
    }
    // Replace a color only after validating its alpha and uniqueness.
    bool replace(std::size_t index,Pixel color) {
        if (index>=colors_.size() || !acceptable(color,index)) return false;
        colors_[index]=color;return true;
    }
    // Remove an entry without violating the minimum palette length.
    bool erase(std::size_t index) {
        if (!can_erase() || index>=colors_.size()) return false;
        colors_.erase(colors_.begin()+static_cast<std::ptrdiff_t>(index));return true;
    }
    // Reorder one adjacent pair without changing the set of colors.
    bool move(std::size_t from,std::size_t to) noexcept {
        if (from>=colors_.size() || to>=colors_.size() || (from>to?from-to:to-from)!=1U) return false;
        std::swap(colors_[from],colors_[to]);return true;
    }
    // Report capacity to the native controls.
    [[nodiscard]] bool can_append() const noexcept {return colors_.size()<maximum_;}
    // Report whether removal can preserve the minimum.
    [[nodiscard]] bool can_erase() const noexcept {return colors_.size()>minimum_;}
    // Commit by value only after explicit modal acceptance.
    [[nodiscard]] std::vector<Pixel> take() && noexcept {return std::move(colors_);}
private:
    std::vector<Pixel> colors_;
    std::size_t minimum_,maximum_;
    bool opaque_,distinct_;
};

} // namespace cs
