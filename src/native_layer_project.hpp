#pragma once

#include "native_netpbm.hpp"
#include <array>
#include <optional>

namespace bps::native_layer_project {
// A self-contained, little-endian native project, distinct from the ARGB8 editor format.
inline constexpr std::array<char,8> signature{'B','P','S','L','1','6','\r','\n'};
inline constexpr std::uint64_t file_limit=8ULL*(24ULL+max_pixels*8ULL+8ULL*static_cast<unsigned>((max_dimension+tile_size-1)/tile_size)*static_cast<unsigned>((max_dimension+tile_size-1)/tile_size)+8ULL)+bigtiff::profile_limit+256ULL;
using Blend=native_composite::Blend;
// One editable overlay placement; opacity zero retains the source plane but hides it.
struct Placement {
    int x=0,y=0;unsigned opacity=65535U;Blend blend=Blend::Normal;
    // Compare placement values exactly for roundtrip and stale-header checks.
    bool operator==(const Placement&) const=default;
};
// Header retains every overlay in bottom-to-top order and a common opaque ICC profile.
struct Header {
    std::vector<Placement> overlays;
    std::vector<unsigned char> icc;
    // Compare all descriptors and profile bytes before applying a captured edit.
    bool operator==(const Header&) const=default;
};
// Own independent native planes; planes[0] defines the current canvas.
struct Project {Header header;std::vector<std::unique_ptr<Image>> planes;};
// An edit refers to the original zero-based overlay order and optional plane operation.
struct Edit {
    Header original;
    std::vector<Placement> placements;
    std::vector<std::size_t> order;
    std::optional<std::size_t> plane;
    native_edit::Settings raster{};
};
// Validate the full logical header before allocating or rendering any raster.
inline void validate(const Header& h) {
    if (h.overlays.empty()||h.overlays.size()>native_composite::overlay_limit) throw std::invalid_argument("Invalid native project layer count");
    bigtiff::detail::validate_profile(h.icc);
    for (const auto& p:h.overlays) {native_composite::validate(p.x,p.y,p.opacity);native_composite::validate_blend(p.blend);}
}
// Validate total cache budget, dividing it among the source planes and one result.
[[nodiscard]] inline std::size_t cache_per_plane(std::size_t overlays,std::size_t cache_mib) {
    if (!overlays||overlays>native_composite::overlay_limit||cache_mib<overlays+2U||cache_mib>2048U)
        throw std::invalid_argument("Invalid native project cache budget");
    return cache_mib/(overlays+2U);
}
// Check the relationship between owned planes and their descriptors.
inline void validate(const Project& p) {
    validate(p.header);
    if (p.planes.size()!=p.header.overlays.size()+1U) throw std::invalid_argument("Native project plane count mismatch");
    for (const auto& plane:p.planes) if (!plane) throw std::invalid_argument("Missing native project plane");
}
// Store an unsigned scalar in the independent wire format.
inline void put(std::ostream& out,std::uint32_t value) {
    std::array<char,4> bytes{};for (unsigned i=0;i<4U;++i) bytes[i]=static_cast<char>(value>>(i*8U));
    if (!out.write(bytes.data(),4)) throw std::runtime_error("Native project write failed");
}
// Read a scalar without crossing the file extent.
[[nodiscard]] inline std::uint32_t get(std::istream& in,std::uint64_t& remaining) {
    std::array<unsigned char,4> bytes{};
    if (remaining<4U||!in.read(reinterpret_cast<char*>(bytes.data()),4)) throw std::runtime_error("Truncated native project header");
    remaining-=4U;return static_cast<std::uint32_t>(bigtiff::detail::number(bytes,true));
}
// Open a seekable input and record its actual byte extent.
[[nodiscard]] inline std::uint64_t extent(std::istream& in) {
    in.seekg(0,std::ios::end);const auto end=in.tellg();
    if (end<16||static_cast<std::uint64_t>(end)>file_limit) throw std::invalid_argument("Native project extent outside budget");
    in.seekg(0,std::ios::beg);if (!in) throw std::runtime_error("Cannot seek native project");return static_cast<std::uint64_t>(end);
}
// Decode only the bounded descriptors and ICC header; raster validation occurs on full open.
[[nodiscard]] inline Header read_header(std::istream& in,std::uint64_t& remaining) {
    std::array<char,8> magic{};
    if (remaining<16U||!in.read(magic.data(),8)||magic!=signature) throw std::invalid_argument("Invalid native layer project signature");
    remaining-=8U;const auto count=get(in,remaining),profile=get(in,remaining);
    if (!count||count>native_composite::overlay_limit||profile>bigtiff::profile_limit||remaining<static_cast<std::uint64_t>(count)*16U+profile+static_cast<std::uint64_t>(count+1U)*32U)
        throw std::invalid_argument("Invalid native project descriptor extent");
    Header h;h.overlays.reserve(count);
    for (unsigned i=0;i<count;++i) {
        const auto x=get(in,remaining),y=get(in,remaining),opacity=get(in,remaining),blend=get(in,remaining);
        if (x>2U*max_dimension||y>2U*max_dimension||opacity>65535U||blend>static_cast<unsigned>(Blend::Exclusion)) throw std::invalid_argument("Invalid native project placement");
        h.overlays.push_back({static_cast<int>(x)-max_dimension,static_cast<int>(y)-max_dimension,opacity,static_cast<Blend>(blend)});
    }
    h.icc.resize(profile);
    if (profile&&!in.read(reinterpret_cast<char*>(h.icc.data()),static_cast<std::streamsize>(profile))) throw std::runtime_error("Truncated native project ICC");
    remaining-=profile;validate(h);return h;
}
// Inspect descriptors for a modal editing form; do not claim that pixels were validated.
[[nodiscard]] inline Header inspect(const std::filesystem::path& path) {
    std::ifstream in(path,std::ios::binary);if (!in) throw std::runtime_error("Cannot open native project");
    auto remaining=extent(in);return read_header(in,remaining);
}
// Fully restore a bounded, self-contained project; reject extra bytes and malformed planes.
[[nodiscard]] inline Project read(const std::filesystem::path& path,std::stop_token stop={},std::size_t cache_mib=128) {
    bigtiff::detail::cancel(stop);std::ifstream in(path,std::ios::binary);if (!in) throw std::runtime_error("Cannot open native project");
    auto remaining=extent(in);Project p;p.header=read_header(in,remaining);
    const auto cache=cache_per_plane(p.header.overlays.size(),cache_mib);
    p.planes.reserve(p.header.overlays.size()+1U);
    for (std::size_t i=0;i<=p.header.overlays.size();++i) p.planes.push_back(read_native_sparse_record(in,remaining,stop,cache));
    if (remaining||in.peek()!=std::char_traits<char>::eof()||in.bad()) throw std::invalid_argument("Native project trailing bytes or read failure");
    validate(p);bigtiff::detail::cancel(stop);return p;
}
// Save all original sample planes and their independent placements, never replacing a file.
inline void write(const Project& p,const std::filesystem::path& path,std::stop_token stop={}) {
    validate(p);bigtiff::detail::cancel(stop);native_netpbm::validate_target(path,native_netpbm::Target::BigTiff);
    bigtiff::detail::Staging stage(path);std::ofstream out(stage.path(),std::ios::binary|std::ios::trunc);
    if (!out) throw std::runtime_error("Cannot create staged native project");
    out.write(signature.data(),8);put(out,static_cast<std::uint32_t>(p.header.overlays.size()));put(out,static_cast<std::uint32_t>(p.header.icc.size()));
    for (const auto& v:p.header.overlays) {put(out,static_cast<unsigned>(v.x+max_dimension));put(out,static_cast<unsigned>(v.y+max_dimension));put(out,v.opacity);put(out,static_cast<unsigned>(v.blend));}
    if (!p.header.icc.empty()) out.write(reinterpret_cast<const char*>(p.header.icc.data()),static_cast<std::streamsize>(p.header.icc.size()));
    for (const auto& plane:p.planes) write_native_sparse_record(*plane,out,stop);
    out.close();if (!out) throw std::runtime_error("Cannot flush native project");
    bigtiff::detail::cancel(stop);std::filesystem::create_hard_link(stage.path(),path);
}
// Import separate image files using one bounded cache budget and a shared RGB encoding.
[[nodiscard]] inline Project create(const std::filesystem::path& base,std::span<const native_netpbm::FileLayer> overlays,
        std::stop_token stop={},std::size_t cache_mib=128) {
    const auto cache=cache_per_plane(overlays.size(),cache_mib);Project p;
    for (const auto& v:overlays) p.header.overlays.push_back({v.x,v.y,v.opacity,v.blend});
    validate(p.header);auto first=native_netpbm::load(base,stop,cache);p.header.icc=std::move(first.icc);p.planes.push_back(std::move(first.image));
    for (const auto& v:overlays) {
        auto next=native_netpbm::load(v.path,stop,cache);
        if (next.icc!=p.header.icc) throw std::invalid_argument("Native project requires matching RGB ICC bytes or all untagged sources");
        p.planes.push_back(std::move(next.image));
    }
    validate(p);return p;
}
// Validate an edit including a complete overlay permutation before touching project ownership.
inline void validate(const Edit& edit) {
    validate(edit.original);const auto n=edit.original.overlays.size();
    if (edit.placements.size()!=n||edit.order.size()!=n||(edit.plane&&*edit.plane>n)||(!edit.plane&&edit.raster.operation!=native_edit::Operation::None)) throw std::invalid_argument("Invalid native project edit extent");
    std::array<bool,native_composite::overlay_limit> seen{};
    for (const auto i:edit.order) {if (i>=n||seen[i]) throw std::invalid_argument("Native overlay order must be a permutation");seen[i]=true;}
    for (const auto& v:edit.placements) {native_composite::validate(v.x,v.y,v.opacity);native_composite::validate_blend(v.blend);}
    native_edit::validate(edit.raster);
}
// Apply one plane derivative and reorder/replace descriptors without mutating source files.
inline void apply(Project& p,const Edit& edit,std::stop_token stop={}) {
    validate(p);validate(edit);bigtiff::detail::cancel(stop);
    if (p.header!=edit.original) throw std::invalid_argument("Native project header changed since inspection");
    std::vector<Placement> placements;std::vector<std::unique_ptr<Image>> reordered;
    placements.reserve(edit.order.size());reordered.reserve(p.planes.size());
    for (const auto i:edit.order) placements.push_back(edit.placements[i]);
    if (edit.plane) if (auto changed=native_edit::apply(*p.planes[*edit.plane],edit.raster,stop)) p.planes[*edit.plane]=std::move(changed);
    reordered.push_back(std::move(p.planes[0]));for (const auto i:edit.order) reordered.push_back(std::move(p.planes[i+1U]));
    p.planes=std::move(reordered);p.header.overlays=std::move(placements);
}
// Flatten only on demand; the source layers and common ICC bytes remain independently available.
[[nodiscard]] inline std::unique_ptr<Image> render(const Project& p,std::size_t cache_mib=128,std::stop_token stop={}) {
    validate(p);const auto cache=cache_per_plane(p.header.overlays.size(),cache_mib);
    std::vector<native_composite::Layer> layers;layers.reserve(p.header.overlays.size());
    for (std::size_t i=0;i<p.header.overlays.size();++i) {const auto v=p.header.overlays[i];layers.push_back({p.planes[i+1U].get(),v.x,v.y,v.opacity,v.blend});}
    return native_composite::compose(*p.planes[0],layers,cache,stop);
}
// Execute one file job; a missing target encoder requests a new editable project.
inline void process(const std::filesystem::path& source,std::span<const native_netpbm::FileLayer> overlays,
        const std::filesystem::path& target,std::optional<native_netpbm::Target> format,const Edit* edit,
        std::stop_token stop={},std::size_t cache_mib=128) {
    bigtiff::detail::cancel(stop);native_netpbm::validate_target(target,format.value_or(native_netpbm::Target::BigTiff));
    if (edit&&!overlays.empty()) throw std::invalid_argument("Native edit cannot import additional layers");
    if (edit) validate(*edit);
    auto p=edit?read(source,stop,cache_mib):create(source,overlays,stop,cache_mib);
    if (format==native_netpbm::Target::Pam&&!p.header.icc.empty()) throw std::invalid_argument("PAM cannot preserve this ICC profile");
    if (edit) apply(p,*edit,stop);
    if (!format) {write(p,target,stop);return;}
    auto result=render(p,cache_mib,stop);native_netpbm::save(*result,p.header.icc,target,*format,stop);
}
} // namespace bps::native_layer_project
