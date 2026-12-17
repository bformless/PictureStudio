#pragma once

#include "raster.hpp"
#include "utf8.hpp"
#include "selection_mask.hpp"
#include "export_metadata.hpp"
#include "layer_appearance.hpp"
#include "vector_appearance.hpp"

#include <array>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <iosfwd>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace cs {

inline constexpr std::size_t max_layers = 64;
inline constexpr std::size_t max_graphics_per_layer = 4096;
inline constexpr std::size_t max_text_bytes = 8192;
inline constexpr std::size_t max_path_points = 8192;

enum class LayerKind : std::uint8_t { Raster = 1, Vector = 2 };
enum class GraphicKind : std::uint8_t { Line = 1, Rectangle = 2, Ellipse = 3, Text = 4, Path = 5, Bezier = 6, VectorPath = 7, Group = 8, Boolean = 9 };
enum class FillMode : std::uint8_t { Solid = 0, Horizontal = 1, Vertical = 2, Radial = 3, Checker = 4, Stripes = 5 };
// Centered, inner, and outer contours share the same nominal stroke width.
enum class StrokePlacement : std::uint8_t { Center, Inside, Outside };
// Width-relative round-capped stroke presets.
enum class StrokePattern : std::uint8_t { Solid, Dash, Dot };
// Use one contour-local dash phase and nominal-width-relative periods for all renderers.
[[nodiscard]] inline StrokeDash stroke_dash(StrokePattern pattern,int width) noexcept {
    if (pattern==StrokePattern::Solid) return {};
    return {(pattern==StrokePattern::Dash?3.0:0.5)*width,2.0*width};
}

// Define the fill membership of a nondestructive binary compound object.
enum class PathBoolean : std::uint8_t { Union, Intersection, Difference, Xor };
// An intermediate gradient stop in normalized 16-bit position units.
struct GradientStop { std::uint16_t position=0; Pixel color=0;
    // Compare both the position and the native color code.
    bool operator==(const GradientStop&) const=default;
};

// A linked text group's shared baseline placement and alignment contract.
struct LiveTextLayout {VectorAffine placement;double offset=0,normal=0;unsigned alignment=0;};
// Character attributes for a grapheme-aligned rich text range.
struct TextCharacterStyle {
    std::string family="Arial";
    double height=24.0;
    unsigned weight=400;
    bool italic=false,underline=false,strikeout=false;
    std::optional<Pixel> color=std::nullopt; // Explicit range ink; gaps use the object fill.
    // Compare the entire style for canonical adjacent-range coalescing.
    bool operator==(const TextCharacterStyle&) const=default;
};
// A half-open extended-grapheme range; gaps use the paragraph defaults.
struct TextStyleSpan {
    unsigned first=0,last=0;TextCharacterStyle style;
    // Compare both range bounds and all effective character attributes.
    bool operator==(const TextStyleSpan&) const=default;
};
inline constexpr std::size_t rich_text_span_limit=64;
// Validate one character style independently from text and geometry.
void validate_text_character_style(const TextCharacterStyle& style);
// One independently painted, baseline-local outline in layout drawing order.
struct TextPaintLayer {
    VectorGeometryPtr outline;
    std::optional<Pixel> color=std::nullopt;
    bool intrinsic=false; // Font palette color, retained under a whole-object gradient.
};
using TextPaintLayers=std::shared_ptr<const std::vector<TextPaintLayer>>;
inline constexpr std::size_t text_paint_layer_limit=4096;
// One shaped packet: aggregate outline, advance, and optional ordered local ink layers.
struct BaselineGlyph {VectorGeometryPtr outline;double advance=0;TextPaintLayers paint_layers={};};
using BaselineGlyphs=std::shared_ptr<const std::vector<BaselineGlyph>>;
// Validate immutable cached outline packets and their exact ordered paint partition.
inline void validate_baseline_glyphs(std::span<const BaselineGlyph> glyphs) {
    if (glyphs.empty() || glyphs.size()>4096U) throw std::invalid_argument("Invalid cached glyph count");
    std::size_t nodes=0,samples=0,layers=0;bool painted=false;
    for (const auto& glyph:glyphs) {
        if (!std::isfinite(glyph.advance) || glyph.advance<0 || glyph.advance>10000.0) throw std::invalid_argument("Invalid cached glyph advance");
        if (glyph.outline) {
            if (glyph.outline->parametric_kind()!=ParametricKind::None || !glyph.outline->nonzero() || !glyph.outline->all_closed() || glyph.outline->node_count()>vector_node_limit-nodes || glyph.outline->sample_count()>vector_sample_limit-samples) throw std::invalid_argument("Invalid cached glyph outline budget");
            nodes+=glyph.outline->node_count();samples+=glyph.outline->sample_count();painted=true;
        }
        if (glyph.paint_layers) {
            if (!glyph.outline || glyph.paint_layers->empty() || glyph.paint_layers->size()>text_paint_layer_limit-layers)
                throw std::invalid_argument("Invalid cached glyph paint count");
            layers+=glyph.paint_layers->size();std::size_t ci=0;bool colored=false;
            for (const auto& layer:*glyph.paint_layers) {
                if (!layer.outline || layer.outline->parametric_kind()!=ParametricKind::None || !layer.outline->nonzero() || !layer.outline->all_closed() || (layer.intrinsic && !layer.color) ||
                    layer.outline->node_count()>vector_node_limit-nodes || layer.outline->sample_count()>vector_sample_limit-samples)
                    throw std::invalid_argument("Invalid cached glyph paint budget");
                nodes+=layer.outline->node_count();samples+=layer.outline->sample_count();colored=colored || layer.color.has_value();
                for (const auto& contour:layer.outline->contours()) {
                    if (ci>=glyph.outline->contours().size()) throw std::invalid_argument("Excess glyph paint contour");
                    const auto& base=glyph.outline->contours()[ci++];
                    if (base.cubic!=contour.cubic || base.nodes.size()!=contour.nodes.size()) throw std::invalid_argument("Glyph paint topology mismatch");
                    for (std::size_t n=0;n<base.nodes.size();++n)
                        if (base.nodes[n].x!=contour.nodes[n].x || base.nodes[n].y!=contour.nodes[n].y)
                            throw std::invalid_argument("Glyph paint geometry mismatch");
                }
            }
            if (!colored || ci!=glyph.outline->contours().size()) throw std::invalid_argument("Incomplete or redundant glyph paint partition");
        }
    }
    if (!painted) throw std::invalid_argument("Shaped run has no visible outlines");
}
// Retain the font request and layout transform beside portable cached glyph outlines.
struct VectorTypography {
    std::string family="Arial";
    double height=24.0;
    unsigned weight=400;
    bool italic=false,underline=false,strikeout=false;
    double tracking=0.0,line_spacing=1.0;
    unsigned alignment=0;
    VectorAffine placement;
    // Optional local-space baseline; placement maps the completed run to the canvas.
    VectorGeometryPtr guide;
    double guide_offset=0.0, baseline_offset=0.0;
    BaselineGlyphs shaped_glyphs;
    std::vector<TextStyleSpan> spans; // Explicit grapheme ranges, including path text.
    double wrap_width=0.0; // Zero preserves explicit line breaks; otherwise document-local pixels.
    bool antialias=false; // Legacy center sampling remains the default for old projects.
    TextPaintLayers paint_layers; // Derived immutable layout, independent of installed fonts.
    bool right_to_left=false; // Explicit paragraph base direction, not a reversal of source text.
};
// Validate the text-layout metadata before creating or persisting outlines.
void validate_typography(const VectorTypography& style);
// Verify the character attributes supported by the path renderer.
void validate_path_text_attributes(const VectorTypography& style);

// Immutable, independently editable presentation; mask coordinates are in canvas space.
struct ObjectAppearance {
    LayerStyle style;
    VectorGeometryPtr mask;
    bool linked=true;
    unsigned mask_feather=0; // Inward linear coverage ramp in canvas pixels.
};
// Describe one editable vector primitive in image-space pixel coordinates.
struct Graphic {
    GraphicKind kind = GraphicKind::Rectangle;
    Rect bounds{};
    Point start{};
    Point end{};
    Pixel stroke = rgba(0, 0, 0);
    Pixel fill = rgba(0, 0, 0, 0);
    Pixel fill_end = rgba(255, 255, 255, 255);
    FillMode fill_mode = FillMode::Solid;
    int stroke_width = 1;
    int font_pixels = 14;
    bool filled = false;
    std::array<std::int8_t, 4> orientation{1, 0, 0, 1};
    std::string text;
    std::vector<Point> path_nodes;
    VectorGeometryPtr geometry;
    std::shared_ptr<const std::vector<Graphic>> children;
    PathBoolean boolean_op=PathBoolean::Union;
    std::vector<GradientStop> gradient_stops;
    std::optional<std::array<VectorPoint,2>> gradient_axis;
    std::optional<VectorTypography> typography;
    // Object-level presentation and editor locking, independent of layer state.
    bool visible=true,locked=false;
    StrokePlacement stroke_placement=StrokePlacement::Center;
    StrokePattern stroke_pattern=StrokePattern::Solid;
    // Map normalized radial or repeating pattern coordinates into image space.
    std::optional<VectorAffine> fill_transform;
    // Optional normalized arc-length width profile, elliptical nib and embedded repeating textures.
    std::vector<WidthStop> width_profile;
    double nib_aspect=1.0,nib_angle=0.0,fill_feather=0.0;
    std::optional<TexturePattern> fill_texture,stroke_texture;
    std::optional<BitmapBrush> bitmap_brush;
    // Linked group: child 0 is the editable guide, remaining children are editable styled runs.
    std::optional<LiveTextLayout> live_text;
    std::shared_ptr<const ObjectAppearance> object_appearance;
};

// Distinguish legacy native primitives and explicitly identified generator paths.
[[nodiscard]] inline ParametricKind graphic_parametric_kind(const Graphic& g) noexcept {
    if (g.kind==GraphicKind::Rectangle) return ParametricKind::Rectangle;
    if (g.kind==GraphicKind::Ellipse) return ParametricKind::Ellipse;
    return g.geometry?g.geometry->parametric_kind():ParametricKind::None;
}

// Whole-object patterned fills override range ink, not intrinsic font palette colors.
[[nodiscard]] inline std::optional<Pixel> text_layer_ink(const Graphic& g,const TextPaintLayer& layer) noexcept {
    return layer.intrinsic || (g.fill_mode==FillMode::Solid && !g.fill_texture)?layer.color:std::nullopt;
}

// A pass-through layer folder path; equal prefixes form contiguous stack ranges.
using LayerFolderPath=std::vector<std::string>;
// Validate depth, names and the contiguity of every folder prefix.
void validate_layer_folders(std::span<const LayerFolderPath> paths);

// Own one independently visible raster or vector layer and its local edit history.
class Layer {
public:
    Layer(LayerKind kind, int width, int height, std::string name);
    Layer(const Layer&) = delete;
    Layer& operator=(const Layer&) = delete;
    Layer(Layer&&) noexcept = default;
    Layer& operator=(Layer&&) noexcept = default;

    [[nodiscard]] LayerKind kind() const noexcept { return kind_; }
    [[nodiscard]] const std::string& name() const noexcept { return name_; }
    void rename(std::string name);
    // Borrow folder membership for display, transformation and persistence.
    [[nodiscard]] const LayerFolderPath& folder_path() const noexcept {return folder_path_;}
    // Assign membership on a detached layer; Document validates the complete forest.
    void set_folder_path(LayerFolderPath path);
    [[nodiscard]] bool visible() const noexcept { return visible_; }
    void set_visible(bool visible) noexcept { visible_ = visible; }
    // Preserve the legacy 8-bit API while exposing exact layer opacity.
    [[nodiscard]] unsigned opacity() const noexcept { return (opacity_ + 100U) / 200U; }
    [[nodiscard]] unsigned opacity_units() const noexcept { return opacity_; }
    void set_opacity_units(unsigned units);
    void set_opacity(unsigned alpha);
    // Borrow the layer's compositing mode and immutable canvas-space coverage.
    [[nodiscard]] BlendMode blend_mode() const noexcept {return blend_mode_;}
    [[nodiscard]] const SelectionPtr& coverage_mask() const noexcept {return coverage_mask_;}
    // Set presentation on a detached layer; Document owns history and aggregate limits.
    void set_blend_mode(BlendMode mode);
    void set_coverage_mask(SelectionPtr mask);
    // Borrow the immutable ordered stages and capture an independent reusable style.
    [[nodiscard]] const LiveEffects& live_effects() const noexcept {return live_effects_;}
    [[nodiscard]] LayerStyle style() const {return {opacity_,blend_mode_,live_effects_};}
    // Publish a validated style on a detached layer.
    void set_style(LayerStyle style);
    [[nodiscard]] TiledImage& image();
    [[nodiscard]] const TiledImage& image() const;
    [[nodiscard]] const std::vector<Graphic>& graphics() const noexcept { return graphics_; }
    // Expose mutable undo state only through mutable layers.
    [[nodiscard]] EditHistory& history() noexcept { return history_; }
    [[nodiscard]] const EditHistory& history() const noexcept { return history_; }
    void insert_graphic(Graphic graphic);
    void change_graphic(std::size_t index, Graphic graphic);
    void remove_graphic(std::size_t index);
    void move_graphic(std::size_t index, bool toward_front);
    void replace_graphics(std::vector<Graphic> graphics);
    // Commit a validated multi-object transaction with one vector history entry.
    void edit_graphics(std::vector<Graphic> graphics);
    void replace_raster(std::unique_ptr<TiledImage> raster);
    [[nodiscard]] bool undo_vectors();
    [[nodiscard]] bool redo_vectors();
    void clear_undo() noexcept;
    // Discard only obsolete vector redo edits after a new document-history branch.
    void discard_redo() noexcept { vector_redos_.clear(); history_.discard_redo(); }

private:
    LayerKind kind_;
    std::string name_;
    LayerFolderPath folder_path_;
    bool visible_ = true;
    unsigned opacity_ = 51000;
    int canvas_width_,canvas_height_;
    BlendMode blend_mode_=BlendMode::Normal;
    SelectionPtr coverage_mask_;
    LiveEffects live_effects_;
    std::unique_ptr<TiledImage> image_;
    std::vector<Graphic> graphics_;
    struct VectorChange {
        enum class Action : std::uint8_t { Insert, Remove, Modify, Swap, Batch };
        Action action;
        std::size_t index;
        Graphic before;
        Graphic after;
        std::size_t other_index = 0;
        std::shared_ptr<const std::vector<Graphic>> before_all{}, after_all{};
    };
    std::vector<VectorChange> vector_undos_;
    std::vector<VectorChange> vector_redos_;
    EditHistory history_;

    // Retain one bounded object delta instead of copying an entire graphic layer.
    void remember_change(VectorChange change);
    // Apply one object delta in either history direction with checked ownership.
    void apply_change(const VectorChange& change, bool forward);
    friend class Document;
    friend void save_project(class Document&, std::ostream&);
    friend class Document load_project(std::istream&);
    friend class ProjectReader;
};

// Own a mixed raster/vector document with bottom-to-top layer ordering.
class Document {
public:
    explicit Document(int width, int height);
    Document(const Document&) = delete;
    Document& operator=(const Document&) = delete;
    Document(Document&&) noexcept = default;
    Document& operator=(Document&&) noexcept = default;

    [[nodiscard]] int width() const noexcept { return width_; }
    [[nodiscard]] int height() const noexcept { return height_; }
    // Export canvas is independent of the sparse editable workspace dimensions.
    [[nodiscard]] Rect canvas_bounds() const noexcept { return canvas_; }
    // Metadata belongs to this tab and survives geometry replacements.
    [[nodiscard]] const ExportMetadata& metadata() const noexcept {return metadata_;}
    // Record one reversible draft change after complete validation.
    bool set_metadata(ExportMetadata value);
    [[nodiscard]] Pixel canvas_color() const noexcept { return canvas_color_; }
    // Set a contained frame and backdrop without discarding any layer samples.
    void set_canvas(Rect frame,Pixel color,bool record=true);
    [[nodiscard]] std::size_t layer_count() const noexcept { return layers_.size(); }
    [[nodiscard]] std::size_t selected() const noexcept { return selected_; }
    [[nodiscard]] Layer& layer(std::size_t index);
    [[nodiscard]] const Layer& layer(std::size_t index) const;
    [[nodiscard]] Layer& active_layer() { return layer(selected_); }
    void select(std::size_t index);
    void add_layer(LayerKind kind, std::string name);
    void add_raster_image(std::unique_ptr<TiledImage> imported, std::string name,
                          std::optional<SelectionPtr> next_selection=std::nullopt);
    void copy_selection_to_layer(Rect selection);
    // Borrow the current canvas mask; null means unrestricted editing.
    [[nodiscard]] const SelectionPtr& pixel_selection() const noexcept { return pixel_selection_; }
    // Publish a validated selection as a chronological undoable action.
    void set_pixel_selection(SelectionPtr mask,bool record=true);
    void remove_active_layer();
    void move_active_layer(bool toward_front);
    void replace_active_raster(std::unique_ptr<TiledImage> image,
                               std::string label = "Raster replacement",
                               std::optional<SelectionPtr> next_selection=std::nullopt,
                               std::optional<SelectionPtr> next_coverage=std::nullopt);
    void replace_layers(std::vector<Layer> layers, std::size_t selected);
    // Replace all document content while retaining a bounded reversible checkpoint.
    void replace_content(Document transformed, std::string label = "Document transform");
    // Record finished raster or vector edits in one document-wide chronological history.
    [[nodiscard]] bool record_active_raster_edit(bool committed, std::string label = "Raster edit");
    void record_active_vector_edit(std::string label = "Vector edit");
    // Keep presentation edits reversible rather than directly mutating layer attributes.
    void set_active_visible(bool visible);
    void set_active_opacity(unsigned alpha);
    void set_active_opacity_units(unsigned units);
    // Change the selected layer's presentation in one chronological action.
    void set_active_blend_mode(BlendMode mode);
    void set_active_coverage_mask(SelectionPtr mask);
    // Publish opacity, blend and ordered effects as one reversible style edit.
    void set_active_style(LayerStyle style);
    // Edit only the current layer's effect list.
    void set_active_live_effects(LiveEffects effects);
    void rename_active_layer(std::string name);
    // Create a nested folder for a contiguous range of sibling layers.
    void group_layers(std::size_t first,std::size_t last,std::string name);
    // Remove the innermost active folder, retaining child folder membership.
    void ungroup_active_folder();
    // Set all descendant layer visibility values in one reversible action.
    void set_active_folder_visible(bool visible);
    // Traverse a coherent document-wide undo/redo timeline.
    [[nodiscard]] bool undo();
    [[nodiscard]] bool redo();
    [[nodiscard]] bool can_undo() const noexcept { return !undos_.empty(); }
    [[nodiscard]] bool can_redo() const noexcept { return !redos_.empty(); }
    [[nodiscard]] std::size_t undo_count() const noexcept { return undos_.size(); }
    [[nodiscard]] std::size_t redo_count() const noexcept { return redos_.size(); }
    [[nodiscard]] std::string history_summary() const;
    // Forget history after importing a different document or a nonreversible edit failure.
    void clear_history() noexcept;
    [[nodiscard]] Pixel pixel(int x, int y);
    void render_tile(int tile_x, int tile_y, Tile& output);
    [[nodiscard]] TiledImage flatten();
    // Divide a common decoded-tile budget among existing raster layers.
    void set_raster_cache_budget_bytes(std::size_t bytes);
    [[nodiscard]] std::size_t raster_cache_budget_bytes() const noexcept { return raster_cache_budget_bytes_; }
    [[nodiscard]] std::size_t raster_cache_allowance_bytes() const noexcept;
    [[nodiscard]] std::optional<std::size_t> hit_graphic(int x, int y);

private:
    int width_;
    int height_;
    Rect canvas_{};
    Pixel canvas_color_=0;
    ExportMetadata metadata_;
    std::size_t selected_ = 0;
    std::vector<Layer> layers_;
    SelectionPtr pixel_selection_;
    std::size_t raster_cache_budget_bytes_ = 256U * bytes_per_mib;
    // Archive complete dimensions and move-only layer contents for reversible transforms.
    struct DocumentState {
        int width = 0;
        int height = 0;
        Rect canvas{};
        Pixel canvas_color=0;
        std::size_t selected = 0;
        std::vector<Layer> layers;
        SelectionPtr selection;
    };
    // Own the minimal inverse data needed for one chronological edit.
    struct HistoryEntry {
        enum class Kind : std::uint8_t {
            RasterEdit, VectorEdit, RasterReplace, LayerAdded, LayerRemoved,
            LayerMoved, Visibility, Opacity, Rename, DocumentReplace, Selection, LayerFolders, FolderVisibility, Blend, CoverageMask, LayerStyle, Canvas, Metadata
        };
        Kind kind = Kind::RasterEdit;
        std::size_t index = 0;
        std::size_t other_index = 0;
        std::size_t selected_before = 0;
        std::size_t selected_after = 0;
        bool visibility = true;
        unsigned opacity = 51000;
        BlendMode blend_mode=BlendMode::Normal;
        SelectionPtr coverage_mask;
        bool raster_coverage_changed=false;
        cs::LayerStyle style;
        Rect canvas{};
        Pixel canvas_color=0;
        std::string name;
        std::string label;
        std::unique_ptr<TiledImage> raster;
        std::unique_ptr<Layer> layer;
        std::unique_ptr<DocumentState> state;
        std::unique_ptr<ExportMetadata> metadata;
        std::optional<SelectionPtr> selection;
        std::vector<LayerFolderPath> folders;
        std::vector<std::uint8_t> layer_visibility;
    };
    // Retain up to 32 edits of any kind within the separate resource budgets.
    static constexpr std::size_t maximum_history_entries = 32;
    static constexpr std::uint64_t maximum_history_raster_bytes = 16ULL * 1024U * bytes_per_mib;
    std::deque<HistoryEntry> undos_;
    std::deque<HistoryEntry> redos_;
    // Append a prepared edit before mutating the document; redo is invalidated on success.
    void remember(HistoryEntry entry);
    // Bound the retained coverage snapshots after storing moved layer contents.
    void trim_mask_history() noexcept;
    // Trim oldest archived raster states against a conservative storage estimate.
    void trim_raster_history() noexcept;
    // Commit validated membership metadata in one chronological edit.
    void edit_layer_folders(std::vector<LayerFolderPath> paths);
    // Execute one reversible action without allocating a whole-document bitmap.
    void apply_history(HistoryEntry& entry, bool undo);
    // Archive inactive tile caches with at most one resident tile per raster.
    static void park_layers(std::vector<Layer>& layers);
    // Reject layer-count increases that the configured tile budget cannot support.
    void validate_raster_count(std::size_t count) const;
    // Rebalance tile allowances after structural layer changes.
    void rebalance_raster_caches();
    friend void save_project(Document&, std::ostream&);
    friend Document load_project(std::istream&);
    friend class ProjectReader;
};

// Count displayed UTF-8 scalars without normalizing their text payload.
[[nodiscard]] std::size_t text_length(const std::string& text) noexcept;
// Validate a graphic's bounded storage and geometry without rendering it.
void validate_graphic(const Graphic& graphic);
// Validate the aggregate complexity of a layer, including nested objects.
void validate_graphics(std::span<const Graphic> graphics);
// True for new geometry, container, or gradient metadata requiring version 6.
[[nodiscard]] bool extended_graphic(const Graphic& graphic) noexcept;
// True for a version-7 appearance or text-baseline feature in this object tree.
[[nodiscard]] bool advanced_graphic(const Graphic& graphic) noexcept;
// Identify objects that need the conditional CERADOC8 appearance payload.
[[nodiscard]] bool detailed_appearance_graphic(const Graphic& graphic) noexcept;
// Identify a protected object or any protected descendant before an editor mutation.
[[nodiscard]] bool contains_locked_object(const Graphic& graphic) noexcept;
// Compose a shape or pass-through group in its original stacking order.
[[nodiscard]] Pixel composite_graphic(const Graphic& graphic,int x,int y,Pixel destination);
// Construct a path object with independent stroke and fill properties.
[[nodiscard]] Graphic path_graphic(VectorGeometryPtr geometry,Pixel stroke,Pixel fill,int width,bool filled);
// Create editable text from already captured glyph outlines; rendering needs no font installation.
[[nodiscard]] Graphic outlined_text(VectorGeometryPtr local,std::string text,VectorTypography style,Pixel color);
// Convert a legacy geometric shape to editable path geometry; reject text/containers.
[[nodiscard]] Graphic as_vector_path(Graphic graphic,bool retain_generator=false);
// Construct a bounded nested group without reordering its children.
[[nodiscard]] Graphic group_graphic(std::vector<Graphic> children);
// Construct a binary closed-shape Boolean expression with a common fill.
[[nodiscard]] Graphic boolean_graphic(Graphic first,Graphic second,PathBoolean op,Pixel fill);
// Apply an affine map to geometric paths and containers (not legacy text).
[[nodiscard]] Graphic affine_graphic(Graphic graphic,VectorAffine map,bool scale_stroke=true,bool transform_unlinked_mask=false);
// Publish a validated presentation snapshot, removing a completely default record.
[[nodiscard]] Graphic set_object_appearance(Graphic graphic,ObjectAppearance appearance);
// Transform the mask only when linked, unless the complete canvas is transformed.
void map_object_mask(Graphic& graphic,VectorAffine map,bool force=false);
// Translate all descendants; new placements can also relocate unlinked masks.
[[nodiscard]] Graphic translate_graphic(Graphic graphic,Point delta,bool transform_unlinked_mask=false);
// Return true for closed path, compound, or closed legacy shape.
[[nodiscard]] bool fillable_graphic(const Graphic& graphic) noexcept;
// Test a vector primitive against a pixel center, using straight-alpha colors.
[[nodiscard]] Pixel graphic_pixel(const Graphic& graphic, int x, int y);
// Validate well-formed UTF-8 before persisting text or layer names.

// Write a versioned, checksummed sparse project to a caller-owned byte stream.
void save_project(Document& document, std::ostream& stream);
// Read a complete checked project; failure never modifies the current document.
[[nodiscard]] Document load_project(std::istream& stream);

} // namespace cs
