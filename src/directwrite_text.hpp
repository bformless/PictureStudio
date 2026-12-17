#pragma once

#include <windows.h>
#include <d2d1.h>
#include <dwrite_2.h>
#include <algorithm>
#include <atomic>
#include <bit>
#include <memory>
#include <string_view>
#include "rich_text_spans.hpp"
#include "text_outline_builder.hpp"
#include "baseline_clusters.hpp"

namespace cs::native_text {
// Preserve native HRESULT failures as exceptions at the C++ application boundary.
inline void require(HRESULT hr,const char* operation) {
    if (FAILED(hr)) throw std::runtime_error(std::string(operation)+" (HRESULT "+std::to_string(static_cast<unsigned long>(hr))+")");
}
// Own a single COM interface reference.
struct ReleaseInterface {
    // Release exactly one acquired reference.
    template<class T> void operator()(T* value) const noexcept {if (value) value->Release();}
};
template<class T> using ComPtr=std::unique_ptr<T,ReleaseInterface>;
// Load the platform text engine exclusively from the Windows system directory.
class DirectWriteModule {
public:
    // Keep the module live for the complete lifetime of its COM interfaces.
    DirectWriteModule():module_(LoadLibraryExW(L"dwrite.dll",nullptr,LOAD_LIBRARY_SEARCH_SYSTEM32)) {
        if (!module_) throw std::runtime_error("Cannot load the system DirectWrite engine");
    }
    // Release the module after all local interface references have been destroyed.
    ~DirectWriteModule() {FreeLibrary(module_);}
    DirectWriteModule(const DirectWriteModule&)=delete;
    DirectWriteModule& operator=(const DirectWriteModule&)=delete;
    // Acquire the isolated factory needed for system fallback and character spacing.
    [[nodiscard]] ComPtr<IDWriteFactory2> factory() const {
        const auto address=GetProcAddress(module_,"DWriteCreateFactory");
        if (!address) throw std::runtime_error("DirectWrite factory export unavailable");
        using Create=HRESULT (WINAPI*)(DWRITE_FACTORY_TYPE,REFIID,IUnknown**);
        const auto create=std::bit_cast<Create>(address);IUnknown* raw=nullptr;
        require(create(DWRITE_FACTORY_TYPE_ISOLATED,__uuidof(IDWriteFactory2),&raw),"Create DirectWrite factory");
        ComPtr<IUnknown> unknown(raw);IDWriteFactory2* factory=nullptr;
        require(unknown->QueryInterface(__uuidof(IDWriteFactory2),reinterpret_cast<void**>(&factory)),"Query DirectWrite factory");
        return ComPtr<IDWriteFactory2>(factory);
    }
private:
    HMODULE module_;
};
// Capture the geometry callback stream for a single glyph run at its baseline origin.
class GlyphSink final:public IDWriteGeometrySink {
public:
    // Keep all outline points in document pixels rather than physical screen pixels.
    GlyphSink(double x,double y):x_(x),y_(y) {}
    // Expose only the implemented interfaces and retain the returned reference.
    HRESULT STDMETHODCALLTYPE QueryInterface(REFIID id,void** out) noexcept override {
        if (!out) return E_POINTER;
        *out=nullptr;
        if (id!=__uuidof(IUnknown) && id!=__uuidof(IDWriteGeometrySink)) return E_NOINTERFACE;
        *out=static_cast<IDWriteGeometrySink*>(this);AddRef();return S_OK;
    }
    // Retain a COM reference.
    ULONG STDMETHODCALLTYPE AddRef() noexcept override {return ++references_;}
    // Delete after the last COM reference.
    ULONG STDMETHODCALLTYPE Release() noexcept override {const auto count=--references_;if (!count) delete this;return count;}
    // Reject a fill rule that cannot be represented by the persisted winding outline.
    void STDMETHODCALLTYPE SetFillMode(D2D1_FILL_MODE mode) noexcept override {if (mode!=D2D1_FILL_MODE_WINDING) status_=E_NOTIMPL;}
    // Segment flags affect only strokes, which are not part of this filled outline.
    void STDMETHODCALLTYPE SetSegmentFlags(D2D1_PATH_SEGMENT) noexcept override {}
    // Begin one filled figure; never propagate C++ exceptions through COM.
    void STDMETHODCALLTYPE BeginFigure(D2D1_POINT_2F point,D2D1_FIGURE_BEGIN begin) noexcept override {
        if (FAILED(status_)) return;
        if (begin!=D2D1_FIGURE_BEGIN_FILLED) {status_=E_NOTIMPL;return;}
        try {builder_.begin(map(point));} catch (...) {status_=E_FAIL;}
    }
    // Keep straight segments exact and enforce the portable node budget.
    void STDMETHODCALLTYPE AddLines(const D2D1_POINT_2F* points,UINT32 count) noexcept override {
        if (FAILED(status_)) return;
        if (!points && count) {status_=E_POINTER;return;}
        try {for (UINT32 i=0;i<count;++i) builder_.line(map(points[i]));} catch (...) {status_=E_FAIL;}
    }
    // Keep cubic control points and endpoint order supplied by DirectWrite.
    void STDMETHODCALLTYPE AddBeziers(const D2D1_BEZIER_SEGMENT* curves,UINT32 count) noexcept override {
        if (FAILED(status_)) return;
        if (!curves && count) {status_=E_POINTER;return;}
        try {for (UINT32 i=0;i<count;++i) builder_.cubic(map(curves[i].point1),map(curves[i].point2),map(curves[i].point3));} catch (...) {status_=E_FAIL;}
    }
    // Only closed figures represent supported font outlines.
    void STDMETHODCALLTYPE EndFigure(D2D1_FIGURE_END end) noexcept override {
        if (FAILED(status_)) return;
        if (end!=D2D1_FIGURE_END_CLOSED) {status_=E_NOTIMPL;return;}
        try {builder_.end();} catch (...) {status_=E_FAIL;}
    }
    // Report the first capture failure, including an unterminated figure.
    HRESULT STDMETHODCALLTYPE Close() noexcept override {return builder_.complete()?status_:E_FAIL;}
    // Consume a successful outline; a run of spaces can be empty.
    [[nodiscard]] std::vector<VectorContour> take() {require(Close(),"Capture glyph outline");return builder_.take();}
private:
    std::atomic<ULONG> references_{1};
    double x_,y_;
    HRESULT status_=S_OK;
    TextOutlineBuilder builder_;
    // Translate the run's local coordinates by the baseline supplied by the layout.
    [[nodiscard]] VectorPoint map(D2D1_POINT_2F p) const noexcept {return {x_+p.x,y_+p.y};}
};
// A private COM drawing effect carries explicit character-range ink.
class InkEffect final:public IUnknown {
public:
    // Store one validated straight-alpha color.
    explicit InkEffect(Pixel value):value_(value) {}
    // DirectWrite needs only IUnknown ownership for this opaque application effect.
    HRESULT STDMETHODCALLTYPE QueryInterface(REFIID id,void** out) noexcept override {
        if (!out) return E_POINTER;
        *out=nullptr;
        if (id!=__uuidof(IUnknown)) return E_NOINTERFACE;
        *out=static_cast<IUnknown*>(this);AddRef();return S_OK;
    }
    // Retain a COM reference.
    ULONG STDMETHODCALLTYPE AddRef() noexcept override {return ++references_;}
    // Release on the last reference.
    ULONG STDMETHODCALLTYPE Release() noexcept override {const auto count=--references_;if (!count) delete this;return count;}
    // Borrow the immutable color from an effect installed only by this adapter.
    [[nodiscard]] Pixel value() const noexcept {return value_;}
private:
    std::atomic<ULONG> references_{1};Pixel value_;
};
// Unicode 17 White_Space and Default_Ignorable_Code_Point. An empty outline
// for these scalars is valid; visible outlines (e.g. a line-end soft hyphen) remain.
[[nodiscard]] constexpr bool outline_optional_scalar(std::uint32_t c) noexcept {
    return (c>=9U && c<=13U) || c==0x20U || c==0x85U || c==0xa0U || c==0xadU ||
        c==0x34fU || c==0x61cU || (c>=0x115fU && c<=0x1160U) || c==0x1680U ||
        (c>=0x17b4U && c<=0x17b5U) || (c>=0x180bU && c<=0x180fU) ||
        (c>=0x2000U && c<=0x200fU) || (c>=0x2028U && c<=0x202fU) ||
        c==0x205fU || (c>=0x2060U && c<=0x206fU) || c==0x3000U || c==0x3164U ||
        (c>=0xfe00U && c<=0xfe0fU) || c==0xfeffU || c==0xffa0U ||
        (c>=0xfff0U && c<=0xfff8U) || (c>=0x1bca0U && c<=0x1bca3U) ||
        (c>=0x1d173U && c<=0x1d17aU) || (c>=0xe0000U && c<=0xe0fffU);
}
// Decode one UTF-16 scalar, rejecting unpaired surrogates and non-UTF-16 units.
[[nodiscard]] inline std::optional<std::uint32_t> next_utf16(std::wstring_view text,std::size_t& i) noexcept {
    if (i>=text.size()) return std::nullopt;
    const auto a=static_cast<std::uint32_t>(text[i++]);
    if (a>=0xd800U && a<=0xdbffU) {
        if (i>=text.size()) return std::nullopt;
        const auto b=static_cast<std::uint32_t>(text[i++]);
        if (b<0xdc00U || b>0xdfffU) return std::nullopt;
        return 0x10000U+((a-0xd800U)<<10U)+(b-0xdc00U);
    }
    if (a>0xffffU || (a>=0xdc00U && a<=0xdfffU)) return std::nullopt;
    return a;
}
// Only a known nonempty sequence of optional-outline scalars may be invisible.
[[nodiscard]] inline bool nonprinting_text(std::wstring_view text) noexcept {
    if (text.empty() || text.size()>4096U) return false;
    for (std::size_t i=0;i<text.size();) {
        const auto cp=next_utf16(text,i);if (!cp || !outline_optional_scalar(*cp)) return false;
    }
    return true;
}
// Track the glyph intervals described by DirectWrite's first-glyph cluster map.
struct OutlineCluster {UINT32 first,last;bool visible;};
// Validate the native map; RTL clusters may occur in descending textual order.
[[nodiscard]] inline std::vector<OutlineCluster> outline_clusters(const DWRITE_GLYPH_RUN& run,const DWRITE_GLYPH_RUN_DESCRIPTION& desc) {
    if (!desc.string || !desc.clusterMap || !desc.stringLength || desc.stringLength>4096U ||
        !run.glyphCount || run.glyphCount>16384U) throw std::invalid_argument("Invalid glyph cluster map");
    const std::wstring_view text(desc.string,desc.stringLength);
    std::vector<std::uint8_t> flags(run.glyphCount);
    for (std::size_t i=0;i<text.size();) {
        const auto first=i;const auto cp=next_utf16(text,i);const auto at=desc.clusterMap[first];
        if (!cp || at>=run.glyphCount) throw std::invalid_argument("Invalid UTF-16 glyph cluster");
        for (auto k=first+1U;k<i;++k) if (desc.clusterMap[k]!=at) throw std::invalid_argument("Split surrogate cluster");
        flags[at]|=static_cast<std::uint8_t>(outline_optional_scalar(*cp)?1U:3U);
    }
    if (!flags.front()) throw std::invalid_argument("Missing first glyph cluster");
    std::vector<OutlineCluster> result;result.reserve(std::min<std::size_t>(run.glyphCount,desc.stringLength));
    for (UINT32 i=0;i<run.glyphCount;++i) if (flags[i]) {
        if (!result.empty()) result.back().last=i;
        result.push_back({i,run.glyphCount,(flags[i]&2U)!=0U});
    }
    return result;
}
// Collect all shaped and positioned glyph runs, preserving fallback face selection.
class LayoutRenderer final:public IDWriteTextRenderer {
public:
    // Start an empty capture with a private accumulator.
    explicit LayoutRenderer(IDWriteFactory2& factory,bool keep_layers,bool path_mode=false,double baseline=0):factory_(factory),keep_layers_(keep_layers),path_mode_(path_mode),path_baseline_(baseline) {}
    // Advertise the renderer and pixel-snapping interfaces.
    HRESULT STDMETHODCALLTYPE QueryInterface(REFIID id,void** out) noexcept override {
        if (!out) return E_POINTER;
        *out=nullptr;
        if (id!=__uuidof(IUnknown) && id!=__uuidof(IDWriteTextRenderer) && id!=__uuidof(IDWritePixelSnapping)) return E_NOINTERFACE;
        *out=static_cast<IDWriteTextRenderer*>(this);AddRef();return S_OK;
    }
    // Retain a COM reference.
    ULONG STDMETHODCALLTYPE AddRef() noexcept override {return ++references_;}
    // Release the renderer after the final reference.
    ULONG STDMETHODCALLTYPE Release() noexcept override {const auto count=--references_;if (!count) delete this;return count;}
    // Disable device-dependent pixel snapping for reusable vector geometry.
    HRESULT STDMETHODCALLTYPE IsPixelSnappingDisabled(void*,BOOL* value) noexcept override {if (!value) return E_POINTER;*value=TRUE;return S_OK;}
    // Use identity geometry coordinates, independent of the current UI DPI.
    HRESULT STDMETHODCALLTYPE GetCurrentTransform(void*,DWRITE_MATRIX* value) noexcept override {if (!value) return E_POINTER;*value={1,0,0,1,0,0};return S_OK;}
    // Define one document pixel per DirectWrite DIP.
    HRESULT STDMETHODCALLTYPE GetPixelsPerDip(void*,FLOAT* value) noexcept override {if (!value) return E_POINTER;*value=1.0F;return S_OK;}
    // Capture the real fallback face's positioned run, including bidi advances and mark offsets.
    HRESULT STDMETHODCALLTYPE DrawGlyphRun(void*,FLOAT x,FLOAT y,DWRITE_MEASURING_MODE measuring,const DWRITE_GLYPH_RUN* run,
        const DWRITE_GLYPH_RUN_DESCRIPTION* description,IUnknown* effect) noexcept override {
        if (!run || !run->fontFace || (run->glyphCount && !run->glyphIndices)) return E_INVALIDARG;
        if (!run->glyphCount) return S_OK;
        if (run->glyphCount>16384U || run->isSideways) return E_INVALIDARG;
        // Missing glyph IDs for invisible formatting characters are not missing artwork.
        for (UINT32 i=0;i<run->glyphCount;++i) if (!run->glyphIndices[i]) {
            if (nonprinting(description)) {if (!path_mode_) return S_OK;break;}
            return text_failure("Missing glyph in the installed fonts; select another font for this text range",description,E_FAIL);
        }
        IDWriteFontFace2* raw_face=nullptr;
        const auto face_result=run->fontFace->QueryInterface(__uuidof(IDWriteFontFace2),reinterpret_cast<void**>(&raw_face));
        if (FAILED(face_result)) return face_result;
        const ComPtr<IDWriteFontFace2> face(raw_face);
        try {
            const auto ink=effect_ink(effect);
            if (path_mode_) return capture_path_run(*run,x,y,description,ink,measuring,face->IsColorFont()!=FALSE);
            if (!face->IsColorFont()) return capture_run(*run,x,y,description,ink,false);
            // IsColorFont describes a face, not the current glyphs. Query the actual run.
            // Factory2 enumerates supported outline-based COLR layers back to front.
            IDWriteColorGlyphRunEnumerator* raw=nullptr;
            const auto result=factory_.TranslateColorGlyphRun(x,y,run,description,measuring,nullptr,0,&raw);
            const ComPtr<IDWriteColorGlyphRunEnumerator> layers(raw);
            if (result==DWRITE_E_NOCOLOR) {
                // The documented no-color outcome is a normal monochrome outline path.
                // Verify visible clusters in a mixed run before publishing any contours.
                if (run->glyphCount>1U && !nonprinting(description)) {
                    if (!description || !description->clusterMap) {
                        diagnostic_="Cannot verify outline coverage for this color-font run";return E_NOTIMPL;
                    }
                    const auto clusters=outline_clusters(*run,*description);
                    // A single cluster is verified by the full capture below.
                    if (clusters.size()>1U) for (const auto& cluster:clusters) if (cluster.visible) {
                        const ComPtr<GlyphSink> probe(new GlyphSink(0,0));
                        const auto hr=run->fontFace->GetGlyphRunOutline(run->fontEmSize,run->glyphIndices+cluster.first,
                            run->glyphAdvances?run->glyphAdvances+cluster.first:nullptr,
                            run->glyphOffsets?run->glyphOffsets+cluster.first:nullptr,cluster.last-cluster.first,
                            run->isSideways,(run->bidiLevel&1U)!=0U,probe.get());
                        if (FAILED(hr)) return hr;
                        if (probe->take().empty()) return missing_outline(description,cluster.first);
                    }
                }
                return capture_run(*run,x,y,description,ink,false);
            }
            if (FAILED(result)) return result;
            if (!layers) return E_FAIL;
            if (!keep_layers_) {diagnostic_="Color glyphs require the editable text paint destination";return E_NOTIMPL;}
            bool seen=false;unsigned count=0;
            for (;;) {
                BOOL more=FALSE;require(layers->MoveNext(&more),"Enumerate color glyph layers");
                if (!more) break;
                if (++count>text_paint_layer_limit) return E_FAIL;
                const DWRITE_COLOR_GLYPH_RUN* layer=nullptr;require(layers->GetCurrentRun(&layer),"Read color glyph layer");
                if (!layer) return E_POINTER;
                const bool intrinsic=layer->paletteIndex!=0xffffU;
                const auto color=intrinsic?std::optional<Pixel>(color_value(layer->runColor)):ink;
                const auto hr=capture_run(layer->glyphRun,layer->baselineOriginX,layer->baselineOriginY,layer->glyphRunDescription,color,intrinsic);
                if (FAILED(hr)) {if (!problem_) remember_range(description);return hr;}
                seen=true;
            }
            return seen?S_OK:E_NOTIMPL;
        } catch (...) {return E_FAIL;}
    }
    // Persist underline geometry with its native metrics.
    HRESULT STDMETHODCALLTYPE DrawUnderline(void*,FLOAT x,FLOAT y,const DWRITE_UNDERLINE* line,IUnknown* effect) noexcept override {
        if (!line) return E_POINTER;
        return decoration(x,y,line->width,line->offset,line->thickness,line->flowDirection,effect_ink(effect));
    }
    // Persist strikethrough geometry with its native metrics.
    HRESULT STDMETHODCALLTYPE DrawStrikethrough(void*,FLOAT x,FLOAT y,const DWRITE_STRIKETHROUGH* line,IUnknown* effect) noexcept override {
        if (!line) return E_POINTER;
        return decoration(x,y,line->width,line->offset,line->thickness,line->flowDirection,effect_ink(effect));
    }
    // Inline embedded objects are outside the vector-text contract.
    HRESULT STDMETHODCALLTYPE DrawInlineObject(void*,FLOAT,FLOAT,IDWriteInlineObject*,BOOL,BOOL,IUnknown*) noexcept override {return E_NOTIMPL;}
    // Report the most specific known failure without allocating in COM callbacks.
    [[nodiscard]] const char* diagnostic() const noexcept {return diagnostic_;}
    // Expose an affected source range only when the callback supplied one.
    [[nodiscard]] const std::optional<std::pair<unsigned,unsigned>>& problem() const noexcept {return problem_;}
    // Build the portable geometry once after layout and capture have succeeded.
    [[nodiscard]] VectorGeometryPtr finish(TextPaintLayers* out) {
        if (!accumulator_.has_contours()) throw std::invalid_argument("Text has no visible outline; add printable text or choose a font with drawable glyphs");
        auto geometry=accumulator_.finish();
        if (out) {
            TextPaintLayers result;
            if (colored_) {
                std::vector<TextPaintLayer> layers;layers.reserve(pending_.size());std::size_t samples=0;
                for (auto& pending:pending_) {
                    TextOutlineAccumulator packet;packet.append(std::exchange(pending.contours,{}));auto outline=packet.finish();
                    if (outline->sample_count()>vector_sample_limit-samples) throw std::length_error("Text paint sample budget exceeded");
                    samples+=outline->sample_count();layers.push_back({std::move(outline),pending.color,pending.intrinsic});
                }
                result=std::make_shared<const std::vector<TextPaintLayer>>(std::move(layers));
            }
            *out=std::move(result);
        } else if (colored_) throw std::invalid_argument("Text color layers need a paint destination");
        return geometry;
    }
    // Publish a bounded visual-order sequence only after all native runs succeed.
    [[nodiscard]] std::vector<BaselineGlyph> finish_path(double left,double width) {
        if (!path_mode_) throw std::logic_error("Not a path shaping capture");
        return pack_baseline_clusters(std::move(path_clusters_),left,width);
    }
private:
    // Defer per-run flattening until an actual colored packet requires it.
    struct PendingPaint {std::vector<VectorContour> contours;std::optional<Pixel> color;bool intrinsic;};
    std::atomic<ULONG> references_{1};
    TextOutlineAccumulator accumulator_;
    IDWriteFactory2& factory_;
    bool keep_layers_=false,colored_=false,path_mode_=false;
    std::vector<PositionedBaselineCluster> path_clusters_;
    double path_baseline_=0;
    std::size_t path_nodes_=0,path_samples_=0,path_layers_=0;
    const char* diagnostic_="Shape and capture text outlines (native API or geometry budget failure)";
    std::vector<PendingPaint> pending_;
    std::optional<std::pair<unsigned,unsigned>> problem_;
    // Record a bounded layout-source interval, narrowing it to a cluster if possible.
    void remember_range(const DWRITE_GLYPH_RUN_DESCRIPTION* description,std::optional<UINT32> cluster=std::nullopt) noexcept {
        if (!description || !description->string || !description->stringLength || description->textPosition>4096U ||
            description->stringLength>4096U-description->textPosition) return;
        unsigned first=0,last=description->stringLength;
        if (cluster && description->clusterMap) {
            unsigned lo=last,hi=0;
            for (UINT32 i=0;i<description->stringLength;++i) if (description->clusterMap[i]==*cluster) {lo=std::min(lo,i);hi=i+1U;}
            if (lo<hi) {first=lo;last=hi;}
        }
        problem_=std::pair{description->textPosition+first,description->textPosition+last};
    }
    // Return the native failure without allocating or throwing across COM.
    HRESULT text_failure(const char* message,const DWRITE_GLYPH_RUN_DESCRIPTION* description,HRESULT hr,
        std::optional<UINT32> cluster=std::nullopt) noexcept {
        diagnostic_=message;remember_range(description,cluster);return hr;
    }
    // A visible outline-free cluster cannot be represented by the vector text model.
    HRESULT missing_outline(const DWRITE_GLYPH_RUN_DESCRIPTION* description,std::optional<UINT32> cluster=std::nullopt) noexcept {
        return text_failure("Visible glyph has no supported vector outline; choose another font for this symbol (bitmap/SVG-only color glyphs are not supported)",description,E_NOTIMPL,cluster);
    }
    // Only effects created by this adapter are passed to its private layout.
    [[nodiscard]] static std::optional<Pixel> effect_ink(IUnknown* effect) noexcept {
        return effect?std::optional<Pixel>(static_cast<InkEffect*>(effect)->value()):std::nullopt;
    }
    // Convert a finite DirectWrite color to the stored straight-alpha 8-bit representation.
    [[nodiscard]] static Pixel color_value(const DWRITE_COLOR_F& c) {
        // Reject malformed native values before rounding.
        const auto byte=[](float v) {if (!std::isfinite(v) || v<0 || v>1) throw std::invalid_argument("Invalid font palette color");return static_cast<unsigned>(std::lround(static_cast<double>(v)*255.0));};
        return rgba(byte(c.r),byte(c.g),byte(c.b),byte(c.a));
    }
    // Collect one paint packet without publishing partially captured geometry.
    void append(std::vector<VectorContour> contours,std::optional<Pixel> color,bool intrinsic) {
        if (contours.empty()) return;
        if (!keep_layers_) {
            if (color) throw std::invalid_argument("Missing text paint destination");
            accumulator_.append(std::move(contours));return;
        }
        if (pending_.size()>=text_paint_layer_limit) throw std::length_error("Text paint layer count exceeded");
        // The aggregate accumulator bounds the sum of all retained contour nodes.
        accumulator_.append(contours);colored_=colored_ || color.has_value();
        pending_.push_back({std::move(contours),color,intrinsic});
    }
    // Capture one ordinary or COLR-layer run with its native offsets.
    HRESULT capture_run(const DWRITE_GLYPH_RUN& run,double x,double y,const DWRITE_GLYPH_RUN_DESCRIPTION* description,
        std::optional<Pixel> ink,bool intrinsic) {
        if (!run.fontFace || !run.glyphCount || run.glyphCount>16384U || !run.glyphIndices || run.isSideways) return E_INVALIDARG;
        for (UINT32 i=0;i<run.glyphCount;++i) if (!run.glyphIndices[i]) return E_FAIL;
        ComPtr<GlyphSink> sink(new GlyphSink(x,y));
        const auto hr=run.fontFace->GetGlyphRunOutline(run.fontEmSize,run.glyphIndices,run.glyphAdvances,
            run.glyphOffsets,run.glyphCount,run.isSideways,(run.bidiLevel&1U)!=0U,sink.get());
        if (FAILED(hr)) return hr;
        auto contours=sink->take();
        if (contours.empty() && !nonprinting(description)) return missing_outline(description);
        append(std::move(contours),ink,intrinsic);return S_OK;
    }
    // Capture full shaping clusters, not isolated glyph IDs; marks and ligatures
    // retain their actual fallback face, advances, direction and glyph offsets.
    HRESULT capture_path_run(const DWRITE_GLYPH_RUN& run,double x,double y,const DWRITE_GLYPH_RUN_DESCRIPTION* description,
        std::optional<Pixel> ink,DWRITE_MEASURING_MODE measuring,bool color_face) {
        if (!description || !run.glyphAdvances || !std::isfinite(x) || !std::isfinite(y) ||
            !std::isfinite(run.fontEmSize) || run.fontEmSize<=0) return E_INVALIDARG;
        // Preserve run offsets from the measured single-line baseline, including fallback runs.
        const double baseline_offset=y-path_baseline_;
        if (!std::isfinite(baseline_offset) || std::abs(baseline_offset)>200000.0) return E_INVALIDARG;
        const bool rtl=(run.bidiLevel&1U)!=0U;
        for (const auto& cluster:outline_clusters(run,*description)) {
            if (path_clusters_.size()>=4096U) return E_FAIL;
            double advance=0;bool missing=false;
            for (UINT32 i=cluster.first;i<cluster.last;++i) {
                const auto a=run.glyphAdvances[i];if (!std::isfinite(a) || a<0) return E_INVALIDARG;
                advance+=a;missing=missing || !run.glyphIndices[i];
            }
            if (advance>10000.0) return E_INVALIDARG;
            VectorGeometryPtr outline;TextPaintLayers paint;
            if (missing) {
                if (cluster.visible) return text_failure("Missing glyph in path text",description,E_FAIL,cluster.first);
            } else if (color_face && cluster.visible) {
                // A shaped cluster is atomic: retain its glyph offsets, advances,
                // bidi direction and contiguous logical source range when enumerating COLR.
                UINT32 first=description->stringLength,last=0;
                for (UINT32 i=0;i<description->stringLength;++i) if (description->clusterMap[i]==cluster.first) {
                    first=std::min(first,i);last=i+1U;
                }
                if (first>=last || description->textPosition>4096U-description->stringLength) return E_INVALIDARG;
                for (UINT32 i=first;i<last;++i) if (description->clusterMap[i]!=cluster.first) return E_INVALIDARG;
                std::vector<UINT16> cluster_map(last-first,0);
                auto native=*description;native.string+=first;native.stringLength=last-first;
                native.textPosition+=first;native.clusterMap=cluster_map.data();
                auto part=run;part.glyphIndices+=cluster.first;part.glyphAdvances+=cluster.first;
                if (part.glyphOffsets) part.glyphOffsets+=cluster.first;
                part.glyphCount=cluster.last-cluster.first;
                IDWriteColorGlyphRunEnumerator* raw=nullptr;
                const auto queried=factory_.TranslateColorGlyphRun(static_cast<FLOAT>(rtl?advance:0),0,&part,&native,measuring,nullptr,0,&raw);
                const ComPtr<IDWriteColorGlyphRunEnumerator> layers(raw);
                LayoutRenderer packet(factory_,true);
                if (queried==DWRITE_E_NOCOLOR) {
                    const auto hr=packet.capture_run(part,rtl?advance:0,0,&native,ink,false);
                    if (FAILED(hr)) return text_failure(packet.diagnostic(),description,hr,cluster.first);
                } else {
                    if (FAILED(queried)) return queried;
                    if (!layers) return E_FAIL;
                    unsigned count=0;
                    for (;;) {
                        BOOL more=FALSE;require(layers->MoveNext(&more),"Enumerate path color layers");
                        if (!more) break;
                        if (++count>text_paint_layer_limit) return E_FAIL;
                        const DWRITE_COLOR_GLYPH_RUN* layer=nullptr;require(layers->GetCurrentRun(&layer),"Read path color layer");
                        if (!layer) return E_POINTER;
                        const bool intrinsic=layer->paletteIndex!=0xffffU;
                        const auto color=intrinsic?std::optional<Pixel>(color_value(layer->runColor)):ink;
                        const auto hr=packet.capture_run(layer->glyphRun,layer->baselineOriginX,layer->baselineOriginY,layer->glyphRunDescription,color,intrinsic);
                        if (FAILED(hr)) return text_failure(packet.diagnostic(),description,hr,cluster.first);
                    }
                    if (!count) return E_NOTIMPL;
                }
                if (!packet.accumulator_.has_contours()) return missing_outline(description,cluster.first);
                outline=packet.finish(&paint);
            } else {
                const ComPtr<GlyphSink> sink(new GlyphSink(rtl?advance:0.0,0));
                const auto hr=run.fontFace->GetGlyphRunOutline(run.fontEmSize,run.glyphIndices+cluster.first,
                    run.glyphAdvances+cluster.first,run.glyphOffsets?run.glyphOffsets+cluster.first:nullptr,
                    cluster.last-cluster.first,run.isSideways,rtl,sink.get());
                if (FAILED(hr)) return hr;
                auto contours=sink->take();
                if (contours.empty()) {if (cluster.visible) return missing_outline(description,cluster.first);}
                else {
                    TextOutlineAccumulator packet;packet.append(std::move(contours));outline=packet.finish();
                }
            }
            if (outline) {
                if (outline->node_count()>vector_node_limit-path_nodes_ || outline->sample_count()>vector_sample_limit-path_samples_)
                    return E_FAIL;
                path_nodes_+=outline->node_count();path_samples_+=outline->sample_count();
                if (paint) {
                    if (paint->size()>text_paint_layer_limit-path_layers_) return E_FAIL;
                    path_layers_+=paint->size();
                    for (const auto& layer:*paint) {
                        if (layer.outline->node_count()>vector_node_limit-path_nodes_ || layer.outline->sample_count()>vector_sample_limit-path_samples_)
                            return E_FAIL;
                        path_nodes_+=layer.outline->node_count();path_samples_+=layer.outline->sample_count();
                    }
                }
            }
            const double left=rtl?x-advance:x;
            path_clusters_.push_back({std::move(outline),left,advance,baseline_offset,ink,std::move(paint)});x+=rtl?-advance:advance;
        }
        return S_OK;
    }
    // Accept an outline-free run only for Unicode whitespace/default-ignorables.
    [[nodiscard]] static bool nonprinting(const DWRITE_GLYPH_RUN_DESCRIPTION* description) noexcept {
        return description && description->string && description->stringLength<=4096U &&
            nonprinting_text({description->string,description->stringLength});
    }
    // Add a horizontal filled decoration; vertical writing is not exposed by this editor.
    HRESULT decoration(double x,double y,double width,double offset,double thickness,DWRITE_FLOW_DIRECTION flow,std::optional<Pixel> ink) noexcept {
        if (flow!=DWRITE_FLOW_DIRECTION_TOP_TO_BOTTOM) return E_NOTIMPL;
        try {
            if (!keep_layers_) {accumulator_.rectangle(x,y+offset,width,thickness);return S_OK;}
            if (!std::isfinite(width) || !std::isfinite(thickness) || width<0 || thickness<0) return E_INVALIDARG;
            if (!width || !thickness) return S_OK;
            TextOutlineBuilder builder;builder.begin({x,y+offset});builder.line({x+width,y+offset});builder.line({x+width,y+offset+thickness});builder.line({x,y+offset+thickness});builder.end();
            append(builder.take(),ink,false);return S_OK;
        } catch (...) {return E_FAIL;}
    }
};
// Convert validated bounded UTF-8 metadata to native UTF-16.
[[nodiscard]] inline std::wstring wide(const std::string& value) {
    const int size=MultiByteToWideChar(CP_UTF8,MB_ERR_INVALID_CHARS,value.data(),static_cast<int>(value.size()),nullptr,0);
    if (size<=0) throw std::invalid_argument("Invalid UTF-8 text metadata");
    std::wstring result(static_cast<std::size_t>(size),L'\0');
    if (MultiByteToWideChar(CP_UTF8,MB_ERR_INVALID_CHARS,value.data(),static_cast<int>(value.size()),result.data(),size)!=size)
        throw std::runtime_error("Cannot decode UTF-8 text metadata");
    return result;
}
// Use the exact collection and family lookup for both capture and the font picker.
[[nodiscard]] inline std::optional<UINT32> family_index(IDWriteFontCollection& collection,const std::wstring& family) {
    UINT32 index=0;BOOL found=FALSE;
    require(collection.FindFamilyName(family.c_str(),&index,&found),"Find font family");
    if (!found) return std::nullopt;
    return index;
}
// Keep the unavailable family name in the diagnostic; do not silently substitute it.
inline void check_family(IDWriteFontCollection& collection,const std::wstring& family,std::string_view requested) {
    if (!family_index(collection,family)) throw std::invalid_argument("Font family not available in DirectWrite: "+std::string(requested)+". Choose a family from the installed-font list.");
}
// Refresh the installed collection before choosing or laying out a font.
[[nodiscard]] inline ComPtr<IDWriteFontCollection> system_fonts(IDWriteFactory2& factory) {
    IDWriteFontCollection* raw=nullptr;require(factory.GetSystemFontCollection(&raw,TRUE),"Query installed DirectWrite fonts");
    if (!raw) throw std::runtime_error("DirectWrite returned no font collection");
    return ComPtr<IDWriteFontCollection>(raw);
}
// One verified, document-representable family and its current-selection indicator.
struct FontFamilyChoice {std::wstring name;bool current=false;};
// The document codec limits family names to 128 UTF-8 bytes, not LOGFONT's 31 units.
[[nodiscard]] inline bool family_name_fits(std::wstring_view name) noexcept {
    if (name.empty() || name.size()>128U || name.front()==L'@' || name.find(L'\0')!=std::wstring_view::npos) return false;
    const int bytes=WideCharToMultiByte(CP_UTF8,WC_ERR_INVALID_CHARS,name.data(),static_cast<int>(name.size()),nullptr,0,nullptr,nullptr);
    return bytes>0 && bytes<=128;
}
// Read a bounded localized family name and verify it resolves to its own family index.
[[nodiscard]] inline std::optional<std::wstring> usable_family_name(IDWriteFontCollection& collection,IDWriteLocalizedStrings& names,UINT32 family,UINT32 index) {
    UINT32 length=0;require(names.GetStringLength(index,&length),"Measure font family name");
    if (!length || length>128U) return std::nullopt;
    std::wstring name(static_cast<std::size_t>(length)+1U,L'\0');
    require(names.GetString(index,name.data(),length+1U),"Read font family name");name.resize(length);
    if (!family_name_fits(name) || family_index(collection,name)!=family) return std::nullopt;
    return name;
}
// Prefer a stable English family name, falling back to other valid localized names.
[[nodiscard]] inline std::vector<FontFamilyChoice> font_families(IDWriteFontCollection& collection,const std::wstring& current) {
    const UINT32 count=collection.GetFontFamilyCount();
    if (count>4096U) throw std::length_error("Installed font list exceeds 4096 families");
    const auto selected=family_index(collection,current);std::vector<FontFamilyChoice> result;result.reserve(count);
    for (UINT32 i=0;i<count;++i) {
        IDWriteFontFamily* raw_family=nullptr;require(collection.GetFontFamily(i,&raw_family),"Read installed font family");
        const ComPtr<IDWriteFontFamily> family(raw_family);if (!family) throw std::runtime_error("Missing font family interface");
        IDWriteLocalizedStrings* raw_names=nullptr;require(family->GetFamilyNames(&raw_names),"Read localized font names");
        const ComPtr<IDWriteLocalizedStrings> names(raw_names);if (!names) throw std::runtime_error("Missing font family names");
        const UINT32 n=names->GetCount();if (n>1024U) throw std::length_error("Font family name count exceeds budget");
        UINT32 preferred=0;BOOL found=FALSE;require(names->FindLocaleName(L"en-us",&preferred,&found),"Find English font name");
        if (found && preferred>=n) throw std::runtime_error("Invalid localized font name index");
        std::optional<std::wstring> name;
        if (found) name=usable_family_name(collection,*names,i,preferred);
        for (UINT32 j=0;!name && j<n;++j) if (!found || j!=preferred) name=usable_family_name(collection,*names,i,j);
        if (name) result.push_back({std::exchange(*name,{}),selected==i});
    }
    // Deterministic ordering; family-index verification prevents ambiguous duplicate aliases.
    std::sort(result.begin(),result.end(),[](const FontFamilyChoice& a,const FontFamilyChoice& b){return a.name<b.name;});
    return result;
}
// Expose only value-owned names; no COM object survives unloading DirectWrite.
[[nodiscard]] inline std::vector<FontFamilyChoice> installed_families(const std::wstring& current) {
    DirectWriteModule module;const auto factory=module.factory();const auto fonts=system_fonts(*factory);
    return font_families(*fonts,current);
}
// Preserve the legacy GDI weight endpoints in storage while mapping them to DirectWrite.
[[nodiscard]] inline DWRITE_FONT_WEIGHT native_weight(unsigned weight) noexcept {
    return static_cast<DWRITE_FONT_WEIGHT>(weight==0U?400U:std::min(weight,999U));
}
// Lay out the complete multiline paragraph once; the platform shapes across adjacent text.
// Preserve vector glyph outlines and supported COLR palette layers; bitmap/SVG glyphs are rejected.
[[nodiscard]] inline VectorGeometryPtr capture(const std::wstring& text,const std::string& utf8,const VectorTypography& style,TextPaintLayers* layers=nullptr,std::vector<BaselineGlyph>* path=nullptr) {
    validate_typography(style);
    if (path) {
        validate_path_text_attributes(style);
        if (layers || style.alignment!=0 || text.find_first_of(L"\r\n\t")!=std::wstring::npos)
            throw std::invalid_argument("Path shaping requires one undecorated line");
    }
    if (style.guide || text.empty() || text.size()>4096U || text.find(L'\0')!=std::wstring::npos) throw std::invalid_argument("Invalid paragraph text");
    const auto boundaries=text_cluster_boundaries(utf8);
    if (boundaries.utf16.back()!=text.size() || wide(utf8)!=text) throw std::invalid_argument("Inconsistent UTF-16 paragraph source");
    validate_text_spans(style.spans,boundaries.bytes.size()-1U);
    DirectWriteModule module;const auto factory=module.factory();
    const auto fonts=system_fonts(*factory);
    const auto family=wide(style.family);check_family(*fonts,family,style.family);
    IDWriteTextFormat* raw_format=nullptr;
    const auto font_style=style.italic?DWRITE_FONT_STYLE_ITALIC:DWRITE_FONT_STYLE_NORMAL;
    require(factory->CreateTextFormat(family.c_str(),fonts.get(),native_weight(style.weight),font_style,
        DWRITE_FONT_STRETCH_NORMAL,static_cast<FLOAT>(style.height),L"",&raw_format),"Create text format");
    const ComPtr<IDWriteTextFormat> format(raw_format);
    require(format->SetReadingDirection(style.right_to_left?DWRITE_READING_DIRECTION_RIGHT_TO_LEFT:DWRITE_READING_DIRECTION_LEFT_TO_RIGHT),"Configure paragraph direction");
    require(format->SetWordWrapping(style.wrap_width>0.0?DWRITE_WORD_WRAPPING_WRAP:DWRITE_WORD_WRAPPING_NO_WRAP),"Configure paragraph wrapping");
    constexpr FLOAT max_extent=200000.0F;
    IDWriteTextLayout* raw_layout=nullptr;
    require(factory->CreateTextLayout(text.data(),static_cast<UINT32>(text.size()),format.get(),style.wrap_width>0.0?static_cast<FLOAT>(style.wrap_width):max_extent,max_extent,&raw_layout),"Create text layout");
    const ComPtr<IDWriteTextLayout> layout(raw_layout);
    IDWriteTextLayout2* raw_layout2=nullptr;
    require(layout->QueryInterface(__uuidof(IDWriteTextLayout2),reinterpret_cast<void**>(&raw_layout2)),"Query enhanced text layout");
    const ComPtr<IDWriteTextLayout2> enhanced(raw_layout2);
    IDWriteFontFallback* raw_fallback=nullptr;require(factory->GetSystemFontFallback(&raw_fallback),"Query system font fallback");
    const ComPtr<IDWriteFontFallback> fallback(raw_fallback);
    require(enhanced->SetFontFallback(fallback.get()),"Configure system font fallback");
    const DWRITE_TEXT_RANGE all{0,static_cast<UINT32>(text.size())};
    require(enhanced->SetPairKerning(TRUE,all),"Enable pair kerning");
    if (style.tracking!=0.0) require(enhanced->SetCharacterSpacing(0,static_cast<FLOAT>(style.tracking),0,all),"Set character spacing");
    require(layout->SetUnderline(style.underline,all),"Set underline");
    require(layout->SetStrikethrough(style.strikeout,all),"Set strikethrough");
    // Only retain explicit paint packets if a range or actual color face needs them.
    std::vector<ComPtr<InkEffect>> effects;effects.reserve(style.spans.size());
    for (const auto& span:style.spans) {
        const auto& attrs=span.style;const auto face=wide(attrs.family);check_family(*fonts,face,attrs.family);
        const DWRITE_TEXT_RANGE range{boundaries.utf16[span.first],boundaries.utf16[span.last]-boundaries.utf16[span.first]};
        require(layout->SetFontFamilyName(face.c_str(),range),"Set range font");
        require(layout->SetFontSize(static_cast<FLOAT>(attrs.height),range),"Set range size");
        require(layout->SetFontWeight(native_weight(attrs.weight),range),"Set range weight");
        require(layout->SetFontStyle(attrs.italic?DWRITE_FONT_STYLE_ITALIC:DWRITE_FONT_STYLE_NORMAL,range),"Set range italic");
        require(layout->SetUnderline(attrs.underline,range),"Set range underline");
        require(layout->SetStrikethrough(attrs.strikeout,range),"Set range strikethrough");
        if (attrs.color) {
            if (!layers && !path) throw std::invalid_argument("Color range requires a text paint destination");
            effects.emplace_back(new InkEffect(*attrs.color));
            require(layout->SetDrawingEffect(effects.back().get(),range),"Set range color");
        }
    }
    DWRITE_TEXT_METRICS metrics{};require(layout->GetMetrics(&metrics),"Measure text layout");
    if (!(metrics.widthIncludingTrailingWhitespace>=0) || metrics.widthIncludingTrailingWhitespace>max_extent ||
        !(metrics.height>=0) || metrics.height>max_extent || !metrics.lineCount || metrics.lineCount>4097U)
        throw std::length_error("Text layout exceeds coordinate budget");
    if (style.line_spacing!=1.0) {
        std::vector<DWRITE_LINE_METRICS> lines(metrics.lineCount);UINT32 actual=0;
        require(layout->GetLineMetrics(lines.data(),static_cast<UINT32>(lines.size()),&actual),"Measure text line spacing");
        if (actual!=lines.size()) throw std::runtime_error("Inconsistent line count");
        FLOAT height=0,baseline=0;
        for (const auto& line:lines) {height=std::max(height,line.height);baseline=std::max(baseline,line.baseline);}
        const auto spacing=static_cast<FLOAT>(height*style.line_spacing);
        require(layout->SetLineSpacing(DWRITE_LINE_SPACING_METHOD_UNIFORM,spacing,std::min(baseline,spacing)),"Set line spacing");
    }
    require(layout->SetMaxWidth(style.wrap_width>0.0?static_cast<FLOAT>(style.wrap_width):std::max(1.0F,metrics.widthIncludingTrailingWhitespace)),"Set paragraph width");
    require(layout->SetTextAlignment(style.alignment==0?DWRITE_TEXT_ALIGNMENT_LEADING:style.alignment==1?DWRITE_TEXT_ALIGNMENT_CENTER:DWRITE_TEXT_ALIGNMENT_TRAILING),"Set paragraph alignment");
    double baseline=0;
    if (path) {
        require(layout->GetMetrics(&metrics),"Measure final path line count");
        if (metrics.lineCount!=1U) throw std::invalid_argument("Path shaping requires one line");
        DWRITE_LINE_METRICS line{};UINT32 actual=0;
        require(layout->GetLineMetrics(&line,1,&actual),"Measure final path baseline");
        if (actual!=1U || !(line.baseline>=0 && line.baseline<=max_extent)) throw std::invalid_argument("Invalid path baseline metrics");
        baseline=line.baseline;
    }
    ComPtr<LayoutRenderer> renderer(new LayoutRenderer(*factory,layers!=nullptr,path!=nullptr,baseline));
    const auto draw_result=layout->Draw(nullptr,renderer.get(),0,0);
    if (FAILED(draw_result)) {
        const auto& problem=renderer->problem();
        if (problem && problem->first<problem->second && problem->second<=text.size())
            throw TextOutlineError(std::string(renderer->diagnostic())+" (HRESULT "+std::to_string(static_cast<std::uint32_t>(draw_result))+")",problem->first,problem->second);
        require(draw_result,renderer->diagnostic());
    }
    if (path) {
        require(layout->GetMetrics(&metrics),"Measure positioned baseline");
        *path=renderer->finish_path(metrics.left,metrics.widthIncludingTrailingWhitespace);
        return {};
    }
    return renderer->finish(layers);
}
} // namespace cs::native_text
