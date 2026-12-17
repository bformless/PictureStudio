#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <span>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace cs::ink {
using Sample=std::uint64_t; // C,M,Y,K,A in low-to-high bytes; no native object serialization.
inline constexpr std::size_t pixel_limit=8'000'000;
inline constexpr std::size_t profile_limit=16U*1024U*1024U;
// Extract one checked native channel; callers use indices 0..4.
[[nodiscard]] constexpr unsigned channel(Sample p,unsigned c) noexcept {return c<5?static_cast<unsigned>((p>>(c*8U))&255U):0U;}
// Compose independent, straight-alpha 8-bit ink samples.
[[nodiscard]] constexpr Sample pack(unsigned c,unsigned m,unsigned y,unsigned k,unsigned a=0) noexcept {
    return (Sample(c)&255U)|((Sample(m)&255U)<<8U)|((Sample(y)&255U)<<16U)|((Sample(k)&255U)<<24U)|((Sample(a)&255U)<<32U);
}
// Bound dimensions and area before allocating dense native samples.
[[nodiscard]] inline std::size_t area(unsigned w,unsigned h) {
    if (!w || !h || w>100000 || h>100000 || std::uint64_t(w)*h>pixel_limit) throw std::invalid_argument("CMYK document exceeds 8M pixel limit");
    return static_cast<std::size_t>(w)*h;
}
// Read a big-endian ICC field from a validated header or tag table.
[[nodiscard]] inline std::uint32_t be32(std::span<const unsigned char> v,std::size_t i) noexcept {
    return (std::uint32_t(v[i])<<24U)|(std::uint32_t(v[i+1])<<16U)|(std::uint32_t(v[i+2])<<8U)|v[i+3];
}
// Check the bounded ICC container and required data signature, not colorimetric correctness.
inline void validate_icc_container(std::span<const unsigned char> p,std::uint32_t color_space) {
    if (p.empty()) return; // Explicitly unprofiled document.
    if (p.size()<132 || p.size()>profile_limit || be32(p,0)!=p.size() || be32(p,36)!=0x61637370U ||
        be32(p,16)!=color_space || (p[8]!=2 && p[8]!=4) ||
        (be32(p,20)!=0x58595a20U && be32(p,20)!=0x4c616220U)) throw std::invalid_argument("Invalid or unsupported ICC container");
    const auto count=be32(p,128);
    if (count>(p.size()-132U)/12U) throw std::invalid_argument("Truncated ICC tag table");
    const std::size_t table=132U+12U*count;
    for (std::size_t i=0;i<count;++i) {
        const auto offset=be32(p,136U+12U*i),size=be32(p,140U+12U*i);
        if (offset<table || offset%4U || offset>p.size() || size<8U || size>p.size()-offset)
            throw std::invalid_argument("Invalid ICC tag extent");
    }
}
// Validate the assigned CMYK source profile, allowing an unprofiled document.
inline void validate_profile(std::span<const unsigned char> p) {validate_icc_container(p,0x434d594bU);}
// Require an explicit RGB display-class ICC for managed monitor output.
inline void validate_monitor_profile(std::span<const unsigned char> p) {
    validate_icc_container(p,0x52474220U);
    if (p.empty() || be32(p,12)!=0x6d6e7472U) throw std::invalid_argument("Require an RGB display ICC profile");
}
// Require a CMYK output-class ICC for a print simulation.
inline void validate_proof_profile(std::span<const unsigned char> p) {
    validate_profile(p);
    if (p.empty() || be32(p,12)!=0x70727472U) throw std::invalid_argument("Require a CMYK output ICC profile");
}
// Own the immutable native raster plus its optional source ICC profile.
class State {
public:
    // Validate shape, packed sample domain and profile before publication.
    State(unsigned w,unsigned h,bool alpha,std::vector<Sample> samples,std::vector<unsigned char> profile={})
        :w_(w),h_(h),alpha_(alpha),samples_(std::move(samples)),profile_(std::move(profile)) {
        if (samples_.size()!=area(w,h)) throw std::invalid_argument("CMYK sample count mismatch");
        validate_profile(profile_);
        const unsigned bits=alpha?40U:32U;
        for (const auto p:samples_) if (p>>bits) throw std::invalid_argument("Invalid packed CMYK sample");
    }
    // Return the native width.
    [[nodiscard]] unsigned width() const noexcept {return w_;}
    // Return the native height.
    [[nodiscard]] unsigned height() const noexcept {return h_;}
    // Distinguish CMYK from independent CMYKA.
    [[nodiscard]] bool has_alpha() const noexcept {return alpha_;}
    // Return native sample stride on disk.
    [[nodiscard]] unsigned channels() const noexcept {return alpha_?5U:4U;}
    // Borrow original native samples, never a display conversion.
    [[nodiscard]] std::span<const Sample> pixels() const noexcept {return samples_;}
    // Borrow the exact assigned profile bytes.
    [[nodiscard]] std::span<const unsigned char> profile() const noexcept {return profile_;}
    // Return a checked sample at a document coordinate.
    [[nodiscard]] Sample at(unsigned x,unsigned y) const {
        if (x>=w_ || y>=h_) throw std::out_of_range("CMYK coordinate");
        return samples_[static_cast<std::size_t>(y)*w_+x];
    }
private:
    unsigned w_,h_; bool alpha_;
    std::vector<Sample> samples_; std::vector<unsigned char> profile_;
};
// Create a blank opaque paper-color raster or transparent CMYKA raster.
[[nodiscard]] inline State blank(unsigned w,unsigned h,bool alpha) {
    return State(w,h,alpha,std::vector<Sample>(area(w,h),0));
}
// Rectangular native write extent, half-open.
struct Region {unsigned x{},y{},w{},h{};};
// Validate the full rectangle before changing any sample.
inline void validate_region(const State& s,Region r) {
    if (!r.w || !r.h || r.x>=s.width() || r.y>=s.height() || r.w>s.width()-r.x || r.h>s.height()-r.y)
        throw std::invalid_argument("CMYK selection outside document");
}
// Own one native state and one bounded undo/redo transaction; profile assignment is undoable.
class Document {
public:
    // Take ownership of a validated document state.
    explicit Document(State s):current_(std::make_unique<State>(std::move(s))) {}
    // Borrow the current state until the next successful mutation.
    [[nodiscard]] const State& state() const noexcept {return *current_;}
    // Return whether one prior state can be restored.
    [[nodiscard]] bool can_undo() const noexcept {return bool(undo_);}
    // Return whether one undone state can be restored.
    [[nodiscard]] bool can_redo() const noexcept {return bool(redo_);}
    // Publish one complete native raster transaction after checking all samples.
    bool replace(std::vector<Sample> samples) {
        if (samples.size()!=current_->pixels().size()) throw std::invalid_argument("CMYK replacement shape mismatch");
        if (std::equal(samples.begin(),samples.end(),current_->pixels().begin())) return false;
        auto next=std::make_unique<State>(current_->width(),current_->height(),current_->has_alpha(),std::move(samples),
            std::vector<unsigned char>(current_->profile().begin(),current_->profile().end()));
        commit(std::move(next));return true;
    }
    // Assign, never convert, the ICC profile while retaining exact inks.
    bool assign_profile(std::vector<unsigned char> profile) {
        validate_profile(profile);
        if (std::equal(profile.begin(),profile.end(),current_->profile().begin(),current_->profile().end())) return false;
        auto next=std::make_unique<State>(current_->width(),current_->height(),current_->has_alpha(),
            std::vector<Sample>(current_->pixels().begin(),current_->pixels().end()),std::move(profile));
        commit(std::move(next));return true;
    }
    // Fill selected channels only; the other samples, including K/A, stay bit-exact.
    bool fill(Region r,Sample value,unsigned channel_mask) {
        const auto& s=*current_;validate_region(s,r);
        if (value>>(8U*s.channels()) || !channel_mask || (channel_mask>>s.channels())) throw std::invalid_argument("Invalid CMYK channel mask or value");
        Sample mask=0;for (unsigned c=0;c<s.channels();++c) if (channel_mask&(1U<<c)) mask|=Sample{255}<<(8U*c);
        std::vector<Sample> next(s.pixels().begin(),s.pixels().end());
        for (unsigned y=r.y;y<r.y+r.h;++y) for (unsigned x=r.x;x<r.x+r.w;++x) {
            auto& p=next[static_cast<std::size_t>(y)*s.width()+x];p=(p&~mask)|(value&mask);
        }
        return replace(std::move(next));
    }
    // Restore the preceding transaction in constant time.
    bool undo() noexcept {if (!undo_) return false;redo_=std::move(current_);current_=std::move(undo_);return true;}
    // Restore the undone transaction in constant time.
    bool redo() noexcept {if (!redo_) return false;undo_=std::move(current_);current_=std::move(redo_);return true;}
private:
    // Transfer ownership only after all fallible validation and allocation completed.
    void commit(std::unique_ptr<State> next) noexcept {undo_=std::move(current_);current_=std::move(next);redo_.reset();}
    std::unique_ptr<State> current_,undo_,redo_;
};
// Device-independent approximation only; no ICC conversion or print proof is implied.
[[nodiscard]] constexpr std::uint32_t approximate_rgb(Sample p,bool alpha) noexcept {
    const unsigned k=255U-channel(p,3),a=alpha?channel(p,4):255U;
    return (a<<24U)|(((255U-channel(p,0))*k+127U)/255U<<16U)|
        (((255U-channel(p,1))*k+127U)/255U<<8U)|((255U-channel(p,2))*k+127U)/255U;
}
// Explicit byte serialization with checked stream operations and optional FNV-1a checksum.
class Writer {
public:
    // Borrow a caller-owned output stream.
    explicit Writer(std::ostream& out):out_(out) {}
    // Write bytes and update the accidental-corruption checksum.
    void bytes(std::span<const unsigned char> v) {
        if (v.empty()) return;
        for (const auto b:v) hash_=(hash_^b)*1099511628211ULL;
        out_.write(reinterpret_cast<const char*>(v.data()),static_cast<std::streamsize>(v.size()));
        if (!out_) throw std::runtime_error("CMYK write failed");
    }
    // Write a little-endian integer with a declared byte count.
    void le(std::uint64_t n,unsigned count) {
        if (count>8) throw std::invalid_argument("Invalid integer width");
        std::array<unsigned char,8> v{};for (unsigned i=0;i<count;++i) v[i]=static_cast<unsigned char>(n>>(i*8U));bytes(std::span(v).first(count));
    }
    // Write exact interleaved samples in bounded chunks.
    void samples(const State& s) {
        const unsigned depth=s.channels();
        // Allocate one reusable bounded chunk, not a 20 KiB stack array.
        std::vector<unsigned char> v(std::min<std::size_t>(4096U,s.pixels().size())*depth);
        for (std::size_t i=0;i<s.pixels().size();) {
            const auto n=std::min<std::size_t>(4096U,s.pixels().size()-i);
            for (std::size_t j=0;j<n;++j) for (unsigned c=0;c<depth;++c) v[j*depth+c]=static_cast<unsigned char>(channel(s.pixels()[i+j],c));
            bytes(std::span(v).first(n*depth));i+=n;
        }
    }
    // Append the checksum of all preceding bytes and check output completion.
    void finish_checksum() {const auto saved=hash_;le(saved,8);finish();}
    // Flush and report stream errors.
    void finish() {out_.flush();if (!out_) throw std::runtime_error("CMYK flush failed");}
private:
    std::ostream& out_;std::uint64_t hash_=14695981039346656037ULL;
};
// Strict native project reader with bounded allocation and trailing-byte rejection.
class Reader {
public:
    // Borrow a caller-owned input stream.
    explicit Reader(std::istream& in):in_(in) {}
    // Read exactly the requested bytes.
    void bytes(std::span<unsigned char> v) {
        if (v.empty()) return;
        in_.read(reinterpret_cast<char*>(v.data()),static_cast<std::streamsize>(v.size()));if (!in_) throw std::runtime_error("Truncated CMYK project");
        for (const auto b:v) hash_=(hash_^b)*1099511628211ULL;
    }
    // Read one little-endian integer.
    [[nodiscard]] std::uint64_t le(unsigned count) {
        if (count>8) throw std::invalid_argument("Invalid integer width");
        std::array<unsigned char,8> v{};bytes(std::span(v).first(count));std::uint64_t n=0;for (unsigned i=0;i<count;++i)n|=std::uint64_t(v[i])<<(8U*i);return n;
    }
    // Verify checksum and exact end of input.
    void finish() {const auto expected=hash_;if (le(8)!=expected || in_.peek()!=std::char_traits<char>::eof() || in_.bad()) throw std::runtime_error("CMYK checksum/trailing data mismatch");}
private:
    std::istream& in_;std::uint64_t hash_=14695981039346656037ULL;
};
inline constexpr std::array<unsigned char,8> signature{'C','E','R','A','I','N','K','1'};
// Store a versioned CMYK/CMYKA raster project with profile and checksum.
inline void save_project(const State& s,std::ostream& out) {
    Writer w(out);w.bytes(signature);w.le(s.width(),4);w.le(s.height(),4);w.le(s.channels(),1);w.le(s.profile().size(),4);
    w.bytes(s.profile());w.samples(s);w.finish_checksum();
}
// Restore an exact raster and profile, rejecting malformed or unsupported projects.
[[nodiscard]] inline State load_project(std::istream& in) {
    Reader r(in);std::array<unsigned char,8> sig{};r.bytes(sig);if (sig!=signature) throw std::invalid_argument("Unknown CMYK project signature");
    const auto w=static_cast<unsigned>(r.le(4)),h=static_cast<unsigned>(r.le(4));const auto n=area(w,h);
    const auto depth=static_cast<unsigned>(r.le(1));const auto size=r.le(4);
    if ((depth!=4 && depth!=5) || size>profile_limit) throw std::invalid_argument("Invalid CMYK project layout");
    std::vector<unsigned char> profile(static_cast<std::size_t>(size));r.bytes(profile);validate_profile(profile);
    std::vector<Sample> samples(n);
    std::vector<unsigned char> buf(std::min<std::size_t>(4096U,n)*depth);
    for (std::size_t i=0;i<n;) {
        const auto count=std::min<std::size_t>(4096U,n-i);r.bytes(std::span(buf).first(count*depth));
        for (std::size_t j=0;j<count;++j) for (unsigned c=0;c<depth;++c) samples[i+j]|=Sample(buf[j*depth+c])<<(8U*c);
        i+=count;
    }
    r.finish();return State(w,h,depth==5,std::move(samples),std::move(profile));
}
// Export exact uncompressed chunky TIFF 6.0 with independent unassociated alpha and ICC tag.
inline void save_tiff(const State& s,std::ostream& out,std::string_view xmp={}) {
    if (!xmp.empty() && (xmp.size()<=4 || xmp.size()>512U*1024U)) throw std::invalid_argument("Invalid TIFF XMP packet length");
    const auto depth=s.channels();const bool icc=!s.profile().empty();
    const unsigned entries=16U+static_cast<unsigned>(s.has_alpha())+static_cast<unsigned>(icc)+static_cast<unsigned>(!xmp.empty());
    const unsigned bits=8U+2U+12U*entries+4U, xres=bits+2U*depth,yres=xres+8U,profile=yres+8U;
    const auto packet=profile+static_cast<unsigned>(s.profile().size())+static_cast<unsigned>(s.profile().size()%2U);
    const auto raster=packet+static_cast<unsigned>(xmp.size()+xmp.size()%2U);
    Writer w(out);w.le(0x4949U,2);w.le(42,2);w.le(8,4);w.le(entries,2);
    // Encode one sorted TIFF directory entry in little-endian layout.
    const auto tag=[&w](unsigned id,unsigned type,unsigned count,unsigned value){w.le(id,2);w.le(type,2);w.le(count,4);w.le(value,4);};
    tag(256,4,1,s.width());tag(257,4,1,s.height());tag(258,3,depth,bits);tag(259,3,1,1);
    tag(262,3,1,5);tag(273,4,1,raster);tag(274,3,1,1);tag(277,3,1,depth);
    tag(278,4,1,s.height());tag(279,4,1,static_cast<unsigned>(s.pixels().size()*depth));
    tag(282,5,1,xres);tag(283,5,1,yres);tag(284,3,1,1);tag(296,3,1,1); // No physical resolution claim.
    tag(332,3,1,1);tag(334,3,1,4);
    if (s.has_alpha()) tag(338,3,1,2);
    if (!xmp.empty()) tag(700,1,static_cast<unsigned>(xmp.size()),packet);
    if (icc) tag(34675,7,static_cast<unsigned>(s.profile().size()),profile);
    w.le(0,4);for (unsigned i=0;i<depth;++i)w.le(8,2);
    w.le(1,4);w.le(1,4);w.le(1,4);w.le(1,4);w.bytes(s.profile());if (s.profile().size()%2U)w.le(0,1);
    if (!xmp.empty()) {
        w.bytes({reinterpret_cast<const unsigned char*>(xmp.data()),xmp.size()});
        if (xmp.size()%2U) w.le(0,1);
    }
    w.samples(s);w.finish();
}
} // namespace cs::ink
