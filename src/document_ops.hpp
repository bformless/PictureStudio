#pragma once

#include "document.hpp"
#include "region_transform.hpp"

#include <functional>
#include <stop_token>

namespace cs {

// Resize and translate one editable vector primitive within validated image-space bounds.
// Text remains aspect-locked and uses the existing integer-size bitmap font.
[[nodiscard]] Graphic transform_graphic_bounds(Graphic graphic, Rect target);

// Crop every layer, retaining objects that remain partially outside the new canvas.
[[nodiscard]] Document crop_document(Document& document, Rect bounds,
                                     std::stop_token stop = {});
// Resize all raster planes with a chosen portable filter while retaining editable vectors.
[[nodiscard]] Document resize_document(Document& document, int width, int height,
                                       std::stop_token stop = {},
                                       const std::function<void(unsigned)>& progress = {},
                                       ResizeSettings settings = {});
// Mirror all layers, including editable text glyph orientation.
[[nodiscard]] Document mirror_document(Document& document, bool horizontal,
                                       std::stop_token stop = {});
// Rotate every layer clockwise with text orientation retained.
[[nodiscard]] Document rotate_document(Document& document,
                                       std::stop_token stop = {});

// Rotate the full retained workspace and its logical canvas in one transaction.
[[nodiscard]] Document rotate_document(Document& document,QuarterTurn turn,std::stop_token stop={});

// Stage a lossless raster move; only the internal workspace may grow.
struct RasterMoveCandidate {
    std::unique_ptr<Document> expanded;
    std::unique_ptr<TiledImage> image;
    SelectionPtr selection;
    std::optional<SelectionPtr> coverage;
    Point origin{}; // Translate unchanged canvas coordinates by this amount.
};

// Prepare, but do not publish, a move of the active raster or its current selection.
[[nodiscard]] RasterMoveCandidate prepare_raster_move(Document& document,Point delta,std::stop_token stop={});

// Stage a selected-pixel or complete-plane transform, extending only storage before sampling.
[[nodiscard]] RasterMoveCandidate prepare_raster_transform(Document& document,Rect target,
    RegionOrientation orientation=RegionOrientation::Normal,std::stop_token stop={},
    const std::function<void(unsigned)>& progress={});

// Stage an editable workspace extension without changing the logical canvas.
struct VectorCanvasCandidate { std::unique_ptr<Document> expanded;Point origin{}; };
// Return an empty candidate if no extension is necessary; all source content remains unchanged.
[[nodiscard]] VectorCanvasCandidate prepare_vector_canvas(Document& document,const std::vector<Graphic>& graphics,
    std::span<const std::size_t> roots,std::stop_token stop={});

// Calculate a nine-anchor canvas resize in workspace coordinates without resampling.
[[nodiscard]] Rect anchored_canvas(Rect old,int width,int height,unsigned anchor);
// Return a conservative content frame including stored transparent samples and object bounds.
[[nodiscard]] Rect fit_content_frame(Document& document,std::stop_token stop={});
// Shrink only to content intersecting the current frame; an empty result keeps the frame.
[[nodiscard]] Rect trim_content_frame(Document& document,std::stop_token stop={});
// Bound visible layer support, conservatively including effects but excluding hidden data and mask-only extents.
[[nodiscard]] Rect visible_content_frame(Document& document,bool trim,std::stop_token stop={});
// Intersect a requested canvas crop with the current frame; reject an empty crop.
[[nodiscard]] Rect crop_canvas_frame(Rect canvas,Rect requested);
// Stage an explicit canvas frame change; the caller sets it directly if no expansion is needed.
[[nodiscard]] VectorCanvasCandidate prepare_canvas_frame(Document& document,Rect frame,Pixel color,std::stop_token stop={});
// Return exact raster support including layer coverage, or the canvas for an empty plane.
[[nodiscard]] Rect raster_transform_bounds(Document& document,std::stop_token stop={});

// Identify a visible raster plane or root object at a workspace coordinate.
struct ContextTarget { std::size_t layer{};std::optional<std::size_t> graphic; };
// Resolve the frontmost painted target, honoring visibility, opacity and layer masks.
[[nodiscard]] std::optional<ContextTarget> context_target(Document& document,Point point);

// Render a selection-relative tile by composing only its intersecting source tiles.
// Output and scratch must be distinct. Pixels outside the selection are transparent.
void render_region_tile(Document& document, Rect region, int tx, int ty,
                        Tile& output, Tile& scratch, const PixelSelection* mask=nullptr);

} // namespace cs
