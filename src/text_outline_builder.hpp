#pragma once

#include "vector_geometry.hpp"
#include <utility>

namespace cs {
// A failed native glyph capture may identify a UTF-16 interval in the source edit.
class TextOutlineError:public std::runtime_error {
public:
    // Retain a diagnostic and the half-open interval supplied by the layout engine.
    TextOutlineError(const std::string& message,unsigned first,unsigned last):std::runtime_error(message),first_(first),last_(last) {}
    // Return the first affected UTF-16 unit.
    [[nodiscard]] unsigned first() const noexcept {return first_;}
    // Return the exclusive end of the affected interval.
    [[nodiscard]] unsigned last() const noexcept {return last_;}
private:
    unsigned first_,last_;
};
// Convert one native closed outline packet to canonical cubic contours without sampling it.
class TextOutlineBuilder {
public:
    // Start one contour in already translated layout coordinates.
    void begin(VectorPoint p) {
        if (open_ || !valid_vector_point(p)) throw std::invalid_argument("Invalid outline figure start");
        if (nodes_>=vector_node_limit || contours_.size()>=vector_contour_limit) throw std::length_error("Text outline budget exceeded");
        current_={true,true,{p}};open_=true;++nodes_;
    }
    // Represent a straight segment exactly as a cubic with equally spaced controls.
    void line(VectorPoint end) {
        if (!open_ || !valid_vector_point(end)) throw std::invalid_argument("Invalid outline line");
        const auto start=current_.nodes.back();
        cubic({std::lerp(start.x,end.x,1.0/3.0),std::lerp(start.y,end.y,1.0/3.0)},
              {std::lerp(start.x,end.x,2.0/3.0),std::lerp(start.y,end.y,2.0/3.0)},end);
    }
    // Preserve native cubic controls, validating every coordinate before appending.
    void cubic(VectorPoint a,VectorPoint b,VectorPoint c) {
        if (!open_ || !valid_vector_point(a) || !valid_vector_point(b) || !valid_vector_point(c)) throw std::invalid_argument("Invalid outline cubic");
        if (nodes_>vector_node_limit-3U) throw std::length_error("Text outline node budget exceeded");
        current_.nodes.insert(current_.nodes.end(),{a,b,c});nodes_+=3U;
    }
    // Close the implicit final chord; an isolated move has no painted area.
    void end() {
        if (!open_) throw std::invalid_argument("No open outline figure");
        if (current_.nodes.size()>1U) contours_.push_back(std::move(current_));else --nodes_;
        current_={};open_=false;
    }
    // Expose an incomplete-figure check for COM callbacks that report errors separately.
    [[nodiscard]] bool complete() const noexcept {return !open_;}
    // Return the number of captured nonempty contours.
    [[nodiscard]] std::size_t count() const noexcept {return contours_.size();}
    // Consume a complete packet; whitespace may legitimately have no contours.
    [[nodiscard]] std::vector<VectorContour> take() {
        if (open_) throw std::invalid_argument("Incomplete text outline");
        nodes_=0;return std::exchange(contours_,{});
    }
private:
    std::vector<VectorContour> contours_;
    VectorContour current_;
    std::size_t nodes_=0;
    bool open_=false;
};
// Compute signed area using the integral of each cubic's polynomial cross product.
// Translate to the first point to reduce cancellation from large canvas origins.
[[nodiscard]] inline double outline_signed_area(const VectorContour& contour) noexcept {
    const auto origin=contour.nodes.front();double twice=0.0;
    for (std::size_t k=0;k+3U<contour.nodes.size();k+=3U) {
        const auto a=contour.nodes[k],b=contour.nodes[k+1U],c=contour.nodes[k+2U],d=contour.nodes[k+3U];
        const std::array<double,4> x{a.x-origin.x,3.0*(b.x-a.x),3.0*(a.x-2.0*b.x+c.x),d.x-a.x+3.0*(b.x-c.x)};
        const std::array<double,4> y{a.y-origin.y,3.0*(b.y-a.y),3.0*(a.y-2.0*b.y+c.y),d.y-a.y+3.0*(b.y-c.y)};
        for (std::size_t i=0;i<4U;++i) for (std::size_t j=1;j<4U;++j)
            twice+=(x[i]*y[j]-y[i]*x[j])*static_cast<double>(j)/static_cast<double>(i+j);
    }
    // The implicit closing chord to the translated origin contributes zero.
    return twice*0.5;
}
// Assemble native winding outlines and decorations with bounded amortized allocation.
class TextOutlineAccumulator {
public:
    // Normalize a run's overall winding sign so common opposite font conventions do not cancel.
    // The contour with largest absolute signed area determines the run's outer orientation.
    void append(std::vector<VectorContour> run) {
        std::size_t total=0;double outer=0;
        if (run.size()>vector_contour_limit-contours_.size()) throw std::length_error("Text contour budget exceeded");
        for (const auto& c:run) {
            if (!c.cubic || !c.closed || c.nodes.size()<4U || (c.nodes.size()-1U)%3U!=0U || c.nodes.size()>vector_node_limit-nodes_-total)
                throw std::invalid_argument("Invalid text run or outline budget");
            for (const auto p:c.nodes) if (!valid_vector_point(p)) throw std::invalid_argument("Invalid outline coordinate");
            total+=c.nodes.size();const double area=outline_signed_area(c);if (std::abs(area)>std::abs(outer)) outer=area;
        }
        if (outer<0.0) for (auto& c:run) std::reverse(c.nodes.begin(),c.nodes.end());
        const auto needed=contours_.size()+run.size();
        if (needed>contours_.capacity())
            contours_.reserve(std::max(needed,std::min(vector_contour_limit,2U*contours_.capacity())));
        for (auto& c:run) contours_.push_back(std::move(c));
        nodes_+=total;
    }
    // Store a decoration as a clockwise rectangle in layout coordinates.
    void rectangle(double x,double y,double width,double height) {
        if (!std::isfinite(width) || !std::isfinite(height) || width<0.0 || height<0.0) throw std::invalid_argument("Invalid text decoration");
        if (width==0.0 || height==0.0) return;
        TextOutlineBuilder builder;builder.begin({x,y});builder.line({x+width,y});builder.line({x+width,y+height});builder.line({x,y+height});builder.end();append(builder.take());
    }
    // Report whether native capture produced any drawable contours.
    [[nodiscard]] bool has_contours() const noexcept {return !contours_.empty();}
    // Produce the existing immutable geometry only once, after all native runs are captured.
    [[nodiscard]] VectorGeometryPtr finish() {
        if (contours_.empty()) throw std::invalid_argument("Text has no vector outline");
        auto result=make_vector_geometry(std::exchange(contours_,{}),true);nodes_=0;return result;
    }
private:
    std::vector<VectorContour> contours_;
    std::size_t nodes_=0;
};
} // namespace cs
