#pragma once
#include "cmyk_document.hpp"
#include <limits>

namespace cs::ink {
inline constexpr std::size_t layer_limit=16;
inline constexpr std::size_t stack_byte_limit=96U*1024U*1024U;
inline constexpr std::size_t history_byte_limit=256U*1024U*1024U;
inline constexpr std::size_t history_limit=8;
// Bound aggregate dense sample and profile storage before any layer allocation.
[[nodiscard]] inline std::size_t stack_bytes(unsigned w,unsigned h,std::size_t count,std::size_t profile) {
    const auto n=area(w,h);
    if (!count || count>layer_limit || profile>profile_limit || n>pixel_limit/count ||
        n*sizeof(Sample)+profile>stack_byte_limit/count)
        throw std::length_error("Native ink layer storage budget exceeded");
    return (n*sizeof(Sample)+profile)*count;
}
// Own a shared immutable native plane with its independent layer properties.
struct InkLayer {
    std::shared_ptr<const State> raster;
    unsigned opacity=255;
    bool visible=true,locked=false;
};
// Composite device samples in one assigned ink space, not in colorimetric PCS.
// Straight-alpha source-over, round half up at each layer; no overprint simulation.
// Precondition: opacity <= 255 and both samples are valid for the chosen depth.
[[nodiscard]] constexpr Sample ink_over(Sample dst,Sample src,bool alpha,unsigned opacity) noexcept {
    const unsigned sa=((alpha?channel(src,4):255U)*opacity+127U)/255U;
    const unsigned da=alpha?channel(dst,4):255U;
    if (!sa) return dst;
    if (sa==255U) return (src&0xffffffffULL)|(alpha?(Sample{255}<<32U):0U);
    const unsigned sw=sa*255U,dw=da*(255U-sa),sum=sw+dw;
    Sample result=alpha?(Sample((sum+127U)/255U)<<32U):0U;
    for (unsigned c=0;c<4;++c)
        result|=Sample((channel(src,c)*sw+channel(dst,c)*dw+sum/2U)/sum)<<(8U*c);
    return result;
}
// Immutable validated layer stack; all layers share geometry, depth and ICC interpretation.
class LayerStack {
public:
    // Promote a legacy single-raster document without changing any samples.
    explicit LayerStack(State raster):LayerStack(std::vector<InkLayer>{{std::make_shared<const State>(std::move(raster))}},0) {}
    // Validate immutable planes and storage budget before accepting a stack.
    LayerStack(std::vector<InkLayer> layers,std::size_t active):layers_(std::move(layers)),active_(active) {
        if (layers_.empty() || active_>=layers_.size() || !layers_[0].raster) throw std::invalid_argument("Invalid ink layer stack");
        const auto& base=*layers_[0].raster;
        bytes_=stack_bytes(base.width(),base.height(),layers_.size(),base.profile().size());
        for (const auto& layer:layers_) {
            if (!layer.raster || layer.opacity>255U) throw std::invalid_argument("Invalid ink layer properties");
            const auto& s=*layer.raster;
            if (s.width()!=base.width() || s.height()!=base.height() || s.has_alpha()!=base.has_alpha() ||
                !std::equal(s.profile().begin(),s.profile().end(),base.profile().begin(),base.profile().end()))
                throw std::invalid_argument("Ink layer geometry/profile mismatch");
        }
    }
    // Borrow ordered bottom-to-top layers.
    [[nodiscard]] std::span<const InkLayer> layers() const noexcept {return layers_;}
    // Return the active layer index.
    [[nodiscard]] std::size_t active() const noexcept {return active_;}
    // Borrow the current editable native plane.
    [[nodiscard]] const State& state() const noexcept {return *layers_[active_].raster;}
    // Bound the conservative history accounting (shared data counted per snapshot).
    [[nodiscard]] std::size_t bytes() const noexcept {return bytes_;}
    // Composite one validated pixel; optional active proposal is never committed here.
    [[nodiscard]] Sample composite_at(std::size_t i,std::span<const Sample> proposal={}) const {
        if (i>=state().pixels().size() || (!proposal.empty() && proposal.size()!=state().pixels().size()))
            throw std::out_of_range("Invalid native composite sample");
        if (!proposal.empty() && proposal[i]>>(8U*state().channels())) throw std::invalid_argument("Invalid native proposal sample");
        Sample dst=0;
        // Preserve the single visible full-opacity plane exactly, including hidden inks.
        const InkLayer* single=nullptr;
        bool multiple=false;
        for (const auto& layer:layers_) if (layer.visible && layer.opacity) {
            if (single) {multiple=true;break;}single=&layer;
        }
        if (!multiple && single && single->opacity==255U)
            return single==&layers_[active_] && !proposal.empty()?proposal[i]:single->raster->pixels()[i];
        for (std::size_t j=0;j<layers_.size();++j) {
            const auto& layer=layers_[j];if (!layer.visible || !layer.opacity) continue;
            const Sample p=j==active_ && !proposal.empty()?proposal[i]:layer.raster->pixels()[i];
            dst=ink_over(dst,p,state().has_alpha(),layer.opacity);
        }
        return dst;
    }
    // Flatten only for explicit raster export; original layers stay intact.
    [[nodiscard]] State flatten() const {
        const auto& s=state();std::vector<Sample> pixels(s.pixels().size());
        for (std::size_t i=0;i<pixels.size();++i) pixels[i]=composite_at(i);
        return State(s.width(),s.height(),s.has_alpha(),std::move(pixels),{s.profile().begin(),s.profile().end()});
    }
private:
    std::vector<InkLayer> layers_;std::size_t active_,bytes_{};
};
// Bounded chronological history with shared immutable layer planes; commits are atomic.
class LayerDocument {
public:
    // Allocate history slots once; no allocation during undo or redo.
    explicit LayerDocument(LayerStack initial):current_(std::make_shared<const LayerStack>(std::move(initial))) {
        undo_.reserve(history_limit);redo_.reserve(history_limit);
    }
    // Promote legacy flat state to the layered model.
    explicit LayerDocument(State initial):LayerDocument(LayerStack(std::move(initial))) {}
    LayerDocument(const LayerDocument&)=delete;
    LayerDocument& operator=(const LayerDocument&)=delete;
    // Borrow the full document until the next successful edit.
    [[nodiscard]] const LayerStack& stack() const noexcept {return *current_;}
    // Borrow the active layer for existing native Cleaner and fill adapters.
    [[nodiscard]] const State& state() const noexcept {return stack().state();}
    // Report editability of the active layer.
    [[nodiscard]] bool editable() const noexcept {return !stack().layers()[stack().active()].locked;}
    // Report whether undo is available.
    [[nodiscard]] bool can_undo() const noexcept {return !undo_.empty();}
    // Report whether redo is available.
    [[nodiscard]] bool can_redo() const noexcept {return !redo_.empty();}
    // Select a layer without discarding history or altering samples.
    void select(std::size_t index) {
        if (index>=stack().layers().size()) throw std::out_of_range("Invalid ink layer");
        if (index!=stack().active()) current_=std::make_shared<const LayerStack>(copy_layers(),index);
    }
    // Add a transparent CMYKA layer or paper-color opaque CMYK layer.
    void add() {
        auto layers=copy_layers();const auto& s=state();
        static_cast<void>(stack_bytes(s.width(),s.height(),layers.size()+1U,s.profile().size()));
        auto next=std::make_shared<const State>(s.width(),s.height(),s.has_alpha(),std::vector<Sample>(s.pixels().size()),
            std::vector<unsigned char>(s.profile().begin(),s.profile().end()));
        const auto index=stack().active()+1U;
        layers.insert(layers.begin()+static_cast<std::ptrdiff_t>(index),InkLayer{std::move(next)});commit(std::move(layers),index);
    }
    // Remove an unlocked layer, never the last layer.
    void remove() {
        require_editable();auto layers=copy_layers();const auto i=stack().active();
        if (layers.size()==1U) throw std::invalid_argument("Cannot remove last ink layer");
        layers.erase(layers.begin()+static_cast<std::ptrdiff_t>(i));const auto next=std::min(i,layers.size()-1U);commit(std::move(layers),next);
    }
    // Move the active layer by one position, keeping ownership and properties.
    bool move(bool up) {
        const auto i=stack().active(),n=stack().layers().size();if (up?i+1U==n:i==0) return false;
        const auto j=up?i+1U:i-1U;auto layers=copy_layers();std::swap(layers[i],layers[j]);commit(std::move(layers),j);return true;
    }
    // Commit visibility, lock and opacity together as one history transaction.
    bool properties(bool visible,bool locked,unsigned opacity) {
        if (opacity>255U) throw std::invalid_argument("Invalid ink opacity");
        auto layers=copy_layers();auto& layer=layers[stack().active()];
        if (layer.visible==visible && layer.locked==locked && layer.opacity==opacity) return false;
        layer.visible=visible;layer.locked=locked;layer.opacity=opacity;commit(std::move(layers),stack().active());return true;
    }
    // Publish only the selected, unlocked plane with a validated native replacement.
    bool replace(std::vector<Sample> pixels) {
        require_editable();const auto& s=state();
        if (pixels.size()!=s.pixels().size()) throw std::invalid_argument("Ink replacement shape mismatch");
        if (std::equal(pixels.begin(),pixels.end(),s.pixels().begin())) return false;
        auto layers=copy_layers();layers[stack().active()].raster=std::make_shared<const State>(s.width(),s.height(),s.has_alpha(),std::move(pixels),
            std::vector<unsigned char>(s.profile().begin(),s.profile().end()));
        commit(std::move(layers),stack().active());return true;
    }
    // Fill selected channels only, without modifying other layers or channels.
    bool fill(Region r,Sample value,unsigned channel_mask) {
        require_editable();const auto& s=state();validate_region(s,r);
        if (value>>(8U*s.channels()) || !channel_mask || channel_mask>>s.channels()) throw std::invalid_argument("Invalid ink fill mask");
        Sample mask=0;for (unsigned c=0;c<s.channels();++c) if (channel_mask&(1U<<c)) mask|=Sample{255}<<(8U*c);
        std::vector<Sample> next(s.pixels().begin(),s.pixels().end());
        for (unsigned y=r.y;y<r.y+r.h;++y) for (unsigned x=r.x;x<r.x+r.w;++x) {
            auto& p=next[static_cast<std::size_t>(y)*s.width()+x];p=(p&~mask)|(value&mask);
        }
        return replace(std::move(next));
    }
    // Assign an ICC to every layer without changing any native sample.
    bool assign_profile(std::vector<unsigned char> profile) {
        // Copy the original samples only; the transaction validates all layers before publication.
        return profile_transaction(std::move(profile),false,[](const State& s,std::span<const unsigned char>){return std::vector<Sample>(s.pixels().begin(),s.pixels().end());});
    }
    // Convert all native layers through a non-reentrant injected profile transform, preserving alpha.
    template<class Convert> bool convert_profile(std::vector<unsigned char> profile,Convert convert) {
        return profile_transaction(std::move(profile),true,std::move(convert));
    }
    // Restore the preceding immutable snapshot without allocation.
    bool undo() noexcept {if (undo_.empty()) return false;redo_.push_back(std::move(current_));current_=std::move(undo_.back());undo_.pop_back();return true;}
    // Restore the undone snapshot without allocation.
    bool redo() noexcept {if (redo_.empty()) return false;undo_.push_back(std::move(current_));current_=std::move(redo_.back());redo_.pop_back();return true;}
private:
    // Reject destructive sample edits on locked layers.
    void require_editable() const {if (!editable()) throw std::invalid_argument("Active ink layer is locked");}
    // Copy only metadata and shared references to immutable layer planes.
    [[nodiscard]] std::vector<InkLayer> copy_layers() const {return {stack().layers().begin(),stack().layers().end()};}
    // Prepare all profile changes before replacing the document; callback failure is atomic.
    template<class Convert> bool profile_transaction(std::vector<unsigned char> profile,bool converting,Convert convert) {
        validate_profile(profile);const auto& s=state();
        if (converting && (profile.empty() || s.profile().empty())) throw std::invalid_argument("Profile conversion requires source and destination ICC");
        if (std::equal(profile.begin(),profile.end(),s.profile().begin(),s.profile().end())) return false;
        auto layers=copy_layers();static_cast<void>(stack_bytes(s.width(),s.height(),layers.size(),profile.size()));
        for (auto& layer:layers) {
            const auto& old=*layer.raster;auto next=convert(old,profile);
            if (next.size()!=old.pixels().size()) throw std::invalid_argument("ICC transform shape mismatch");
            for (std::size_t i=0;i<next.size();++i) if ((next[i]>>32U)!=(old.pixels()[i]>>32U)) throw std::invalid_argument("ICC transform changed alpha or reserved bits");
            layer.raster=std::make_shared<const State>(old.width(),old.height(),old.has_alpha(),std::move(next),profile);
        }
        commit(std::move(layers),stack().active());return true;
    }
    // Publish validated state; trim oldest history before exceeding fixed bounds.
    void commit(std::vector<InkLayer> layers,std::size_t active) {
        auto next=std::make_shared<const LayerStack>(std::move(layers),active);
        std::size_t bytes=current_->bytes()+next->bytes();for (const auto& snapshot:undo_) bytes+=snapshot->bytes();
        while (!undo_.empty() && (undo_.size()>=history_limit || bytes>history_byte_limit)) {
            bytes-=undo_.front()->bytes();undo_.erase(undo_.begin());
        }
        redo_.clear();undo_.push_back(std::move(current_));current_=std::move(next);
    }
    using Snapshot=std::shared_ptr<const LayerStack>;
    Snapshot current_;std::vector<Snapshot> undo_,redo_;
};
inline constexpr std::array<unsigned char,8> layer_signature{'C','E','R','A','I','N','K','2'};
// Persist stack order, active index, layer properties, exact samples and one common ICC.
inline void save_layers(const LayerStack& stack,std::ostream& out) {
    const auto& s=stack.state();Writer w(out);w.bytes(layer_signature);w.le(s.width(),4);w.le(s.height(),4);w.le(s.channels(),1);
    w.le(stack.layers().size(),1);w.le(stack.active(),1);w.le(s.profile().size(),4);w.bytes(s.profile());
    for (const auto& layer:stack.layers()) {w.le(layer.opacity,1);w.le((layer.visible?1U:0U)|(layer.locked?2U:0U),1);w.samples(*layer.raster);}
    w.finish_checksum();
}
// Restore layered projects from a seekable stream; legacy CERAINK1 remains readable.
[[nodiscard]] inline LayerStack load_layers(std::istream& in) {
    const auto start=in.tellg();if (start==std::istream::pos_type(-1)) throw std::runtime_error("Seekable ink input required");
    std::array<unsigned char,8> sig{};in.read(reinterpret_cast<char*>(sig.data()),8);
    if (!in) throw std::runtime_error("Truncated ink signature");
    in.seekg(start);if (!in) throw std::runtime_error("Cannot rewind ink input");
    if (sig==signature) return LayerStack(load_project(in));
    if (sig!=layer_signature) throw std::invalid_argument("Unsupported ink project version");
    Reader r(in);r.bytes(sig);const auto w=static_cast<unsigned>(r.le(4)),h=static_cast<unsigned>(r.le(4));
    const auto depth=static_cast<unsigned>(r.le(1)),count=static_cast<unsigned>(r.le(1)),active=static_cast<unsigned>(r.le(1));
    const auto profile_size=static_cast<std::size_t>(r.le(4));
    if ((depth!=4U && depth!=5U) || active>=count) throw std::invalid_argument("Invalid ink layer header");
    static_cast<void>(stack_bytes(w,h,count,profile_size));const auto n=area(w,h);
    std::vector<unsigned char> profile(profile_size);r.bytes(profile);validate_profile(profile);
    std::vector<InkLayer> layers;layers.reserve(count);
    // Reuse the same bounded heap buffer for all native planes.
    std::vector<unsigned char> buf(std::min<std::size_t>(4096U,n)*depth);
    for (unsigned k=0;k<count;++k) {
        const auto opacity=static_cast<unsigned>(r.le(1)),flags=static_cast<unsigned>(r.le(1));
        if (flags>3U) throw std::invalid_argument("Invalid ink layer flags");
        std::vector<Sample> samples(n);
        for (std::size_t i=0;i<n;) {
            const auto m=std::min<std::size_t>(4096U,n-i);r.bytes(std::span(buf).first(m*depth));
            for (std::size_t j=0;j<m;++j) for (unsigned c=0;c<depth;++c) samples[i+j]|=Sample(buf[j*depth+c])<<(8U*c);
            i+=m;
        }
        layers.push_back({std::make_shared<const State>(w,h,depth==5U,std::move(samples),profile),opacity,(flags&1U)!=0,(flags&2U)!=0});
    }
    r.finish();return LayerStack(std::move(layers),active);
}
// Compare persisted state semantically, including hidden samples and exact ICC bytes.
[[nodiscard]] inline bool equal_layers(const LayerStack& a,const LayerStack& b) noexcept {
    if (a.active()!=b.active() || a.layers().size()!=b.layers().size()) return false;
    for (std::size_t i=0;i<a.layers().size();++i) {
        const auto& x=a.layers()[i];const auto& y=b.layers()[i];const auto& p=*x.raster;const auto& q=*y.raster;
        if (x.opacity!=y.opacity || x.visible!=y.visible || x.locked!=y.locked || p.width()!=q.width() || p.height()!=q.height() || p.has_alpha()!=q.has_alpha() ||
            !std::equal(p.profile().begin(),p.profile().end(),q.profile().begin(),q.profile().end()) || !std::equal(p.pixels().begin(),p.pixels().end(),q.pixels().begin(),q.pixels().end())) return false;
    }
    return true;
}
} // namespace cs::ink
