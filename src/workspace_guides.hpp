#pragma once

#include "raster.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <cmath>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

namespace cs {

// Session-local guides live in document coordinates, not in the pixel content.
enum class GuideAxis { Vertical, Horizontal };

// Keep a bounded, sorted, unique list per axis to make snapping logarithmic.
class WorkspaceGuides {
public:
    static constexpr std::size_t max_per_axis=64U;
    // Borrow one sorted guide list for the display overlay.
    [[nodiscard]] std::span<const int> positions(GuideAxis axis) const noexcept {
        if (axis==GuideAxis::Vertical) return vertical_;
        if (axis==GuideAxis::Horizontal) return horizontal_;
        return {};
    }
    // Add a new guide at a valid canvas boundary; duplicates are no-ops.
    bool add(GuideAxis axis,int coordinate,int extent) {
        if ((axis!=GuideAxis::Vertical && axis!=GuideAxis::Horizontal) || extent<1 || extent>max_dimension || coordinate<0 || coordinate>extent)
            throw std::invalid_argument("Invalid guide coordinate");
        auto& list=axis==GuideAxis::Vertical?vertical_:horizontal_;
        const auto where=std::lower_bound(list.begin(),list.end(),coordinate);
        if (where!=list.end() && *where==coordinate) return false;
        if (list.size()>=max_per_axis) throw std::length_error("Guide limit exceeded");
        list.insert(where,coordinate);return true;
    }
    // Remove an exact guide coordinate without changing the others.
    bool remove(GuideAxis axis,int coordinate) noexcept {
        if (axis!=GuideAxis::Vertical && axis!=GuideAxis::Horizontal) return false;
        auto& list=axis==GuideAxis::Vertical?vertical_:horizontal_;
        const auto where=std::lower_bound(list.begin(),list.end(),coordinate);
        if (where==list.end() || *where!=coordinate) return false;
        list.erase(where);return true;
    }
    // Move one existing guide without allocating or merging a duplicate destination.
    // Out-of-canvas stale origins may be moved back into the current extent.
    bool move(GuideAxis axis,int original,int destination,int extent) {
        if ((axis!=GuideAxis::Vertical && axis!=GuideAxis::Horizontal) || extent<1 || extent>max_dimension ||
            destination<0 || destination>extent) throw std::invalid_argument("Invalid guide move");
        if (original==destination) return false;
        auto& list=axis==GuideAxis::Vertical?vertical_:horizontal_;
        const auto from=std::lower_bound(list.begin(),list.end(),original);
        if (from==list.end() || *from!=original) return false;
        const auto to=std::lower_bound(list.begin(),list.end(),destination);
        if (to!=list.end() && *to==destination) return false;
        // Both directions preserve sortedness and capacity using only integer moves.
        if (from<to) {std::move(from+1,to,from);*(to-1)=destination;}
        else {std::move_backward(to,from,from+1);*to=destination;}
        return true;
    }
    // Clear session guides when a new document is installed.
    void clear() noexcept {vertical_.clear();horizontal_.clear();}
    // Snap to the closest in-canvas guide within a physical-pixel tolerance.
    // If distances tie, choose the smaller coordinate deterministically.
    [[nodiscard]] std::optional<int> nearest(GuideAxis axis,int coordinate,int extent,double scale,double tolerance=6.0) const noexcept {
        if (extent<1 || extent>max_dimension || !std::isfinite(scale) || scale<=0.0 ||
            !std::isfinite(tolerance) || tolerance<0.0) return std::nullopt;
        const auto list=positions(axis);
        const auto end=std::upper_bound(list.begin(),list.end(),extent);
        const auto right=std::lower_bound(list.begin(),end,coordinate);
        std::optional<int> best;
        double distance=tolerance;
        // Evaluate each adjacent candidate, widening before subtracting signed coordinates.
        const auto consider=[&](int value) noexcept {
            const double d=std::abs(static_cast<double>(value)-static_cast<double>(coordinate))*scale;
            if (d<distance || (d==distance && (!best || value<*best))) {best=value;distance=d;}
        };
        if (right!=end) consider(*right);
        if (right!=list.begin()) consider(*(right-1));
        return best;
    }
    // Snap one translated object's leading edge, center or trailing edge to the nearest guide.
    // Leave a zero delta unchanged; choose the smallest absolute correction, then the lower guide.
    [[nodiscard]] int snap_translation(GuideAxis axis,int origin,int size,int delta,int extent,double scale,double tolerance=6.0) const noexcept {
        if (delta==0 || size<=0 || extent<1 || extent>max_dimension || !std::isfinite(scale) || scale<=0.0 ||
            !std::isfinite(tolerance) || tolerance<0.0) return delta;
        const auto leading=static_cast<std::int64_t>(origin)+delta;
        const std::array<std::int64_t,3> anchors{leading,leading+size/2,leading+size};
        std::optional<int> best;
        std::int64_t correction=0;
        double distance=tolerance;
        for (const auto anchor:anchors) {
            if (anchor<std::numeric_limits<int>::min() || anchor>std::numeric_limits<int>::max()) continue;
            const auto candidate=nearest(axis,static_cast<int>(anchor),extent,scale,tolerance);
            if (!candidate) continue;
            const auto change=static_cast<std::int64_t>(*candidate)-anchor;
            const double d=std::abs(static_cast<double>(change))*scale;
            if (!best || d<distance || (d==distance && *candidate<*best)) {
                best=candidate;correction=change;distance=d;
            }
        }
        const auto snapped=static_cast<std::int64_t>(delta)+correction;
        if (snapped<std::numeric_limits<int>::min() || snapped>std::numeric_limits<int>::max()) return delta;
        return static_cast<int>(snapped);
    }
private:
    std::vector<int> vertical_,horizontal_;
};

} // namespace cs
