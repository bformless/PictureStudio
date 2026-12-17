#pragma once
#include "difference_summary.hpp"

#include "native_netpbm.hpp"
#include "sha256.hpp"
#include "version.hpp"
#include <iterator>
#include <locale>
#include <optional>
#include <string_view>

namespace bps::native_forensic {
// Full code histograms, stored on the heap rather than the native UI thread stack.
using Histogram=std::vector<std::array<std::uint64_t,4>>;
inline constexpr std::string_view digest_scheme="PictureStudio.RGBA16.Sparse256.V1";
inline constexpr std::string_view region_digest_scheme="PictureStudio.RGBA16.Sparse256.Region.V1";
// Exact counts include hidden straight RGB and implicit transparent black pixels.
struct Evidence {
    Histogram codes=Histogram(65536U);
    std::uint64_t opaque=0,partial=0,hidden=0;
    cs::Sha256 digest;
};
// Optional comparison contains absolute code differences, not a perceptual metric.
struct Measurement {
    cs::DifferenceSummary summary;
    Evidence source;
    std::optional<Evidence> reference;
    Histogram differences;
    std::uint64_t changed=0,total=0;
    int width=0,height=0;
    Rect region{};
    bool partial_region=false;
};
// Feed two coordinates using explicit big-endian unsigned representation.
inline void pair(cs::Sha256& digest,unsigned a,unsigned b) {
    std::array<unsigned char,8> bytes{};
    for (unsigned i=0;i<4U;++i) {bytes[i]=static_cast<unsigned char>(a>>(24U-i*8U));bytes[4U+i]=static_cast<unsigned char>(b>>(24U-i*8U));}
    digest.update(bytes);
}
// Start from a complete transparent black logical plane.
inline void initialize(Evidence& e,const Measurement& m) {
    e.codes[0].fill(m.total);
    const auto scheme=m.partial_region?region_digest_scheme:digest_scheme;
    e.digest.update({reinterpret_cast<const unsigned char*>(scheme.data()),scheme.size()});
    pair(e.digest,static_cast<unsigned>(m.width),static_cast<unsigned>(m.height));
    if (m.partial_region) {
        pair(e.digest,static_cast<unsigned>(m.region.x),static_cast<unsigned>(m.region.y));
        pair(e.digest,static_cast<unsigned>(m.region.w),static_cast<unsigned>(m.region.h));
    }
}
// Convert straight RGBA16 components to an ordered array without an object-byte dependency.
[[nodiscard]] inline std::array<unsigned,4> channels(Pixel p) noexcept {return {p.r,p.g,p.b,p.a};}
// Transfer one count from the implicit-zero bin to the measured code.
inline void count(Histogram& h,unsigned channel,unsigned code) noexcept {
    if (code) {--h[0][channel];++h[code][channel];}
}
// Accumulate an independently valid tile, hashing nonzero logical tiles only.
inline void accumulate(Evidence& e,const Tile& tile,int tx,int ty,Rect local,std::stop_token stop) {
    bool occupied=false;
    for (int y=local.y;y<local.y+local.h&&!occupied;++y) for (int x=local.x;x<local.x+local.w;++x) if (tile[static_cast<std::size_t>(y)*tile_size+static_cast<unsigned>(x)]!=Pixel{}) {occupied=true;break;}
    if (!occupied) return;
    pair(e.digest,static_cast<unsigned>(tx),static_cast<unsigned>(ty));
    std::array<unsigned char,tile_size*8U> row{};
    for (int y=local.y;y<local.y+local.h;++y) {
        bigtiff::detail::cancel(stop);
        std::size_t k=0;
        for (int x=local.x;x<local.x+local.w;++x) {
            const auto p=tile[static_cast<std::size_t>(y)*tile_size+static_cast<unsigned>(x)];const auto v=channels(p);
            e.opaque+=p.a==65535U;e.partial+=p.a!=0U&&p.a!=65535U;e.hidden+=!p.a&&(p.r||p.g||p.b);
            for (unsigned c=0;c<4U;++c) {count(e.codes,c,v[c]);row[k++]=static_cast<unsigned char>(v[c]>>8U);row[k++]=static_cast<unsigned char>(v[c]);}
        }
        e.digest.update(std::span<const unsigned char>(row).first(k));
    }
}
// Measure a validated rectangle or the entire plane without materializing a crop.
// Absent tiles are implicit zeros, and pixels outside the rectangle are ignored.
[[nodiscard]] inline Measurement measure(const Image& source,const Image* reference=nullptr,std::stop_token stop={},
        std::optional<Rect> region={}) {
    bigtiff::detail::cancel(stop);
    if (reference&&(source.width()!=reference->width()||source.height()!=reference->height())) throw std::invalid_argument("Native forensic comparison requires equal dimensions");
    Measurement result;result.width=source.width();result.height=source.height();
    const auto r=region.value_or(Rect{0,0,result.width,result.height});
    if (r.x<0||r.y<0||r.w<1||r.h<1||r.x>=result.width||r.y>=result.height||r.w>result.width-r.x||r.h>result.height-r.y)
        throw std::invalid_argument("Native measurement rectangle must be wholly inside source dimensions");
    result.region=r;result.partial_region=r.x||r.y||r.w!=result.width||r.h!=result.height;
    result.total=static_cast<std::uint64_t>(r.w)*static_cast<unsigned>(r.h);
    initialize(result.source,result);
    auto keys=source.stored_tiles();
    if (reference) {
        result.reference.emplace();initialize(*result.reference,result);
        result.differences.resize(65536U);result.differences[0].fill(result.total);
        const auto other=reference->stored_tiles();std::vector<std::uint64_t> all;all.reserve(keys.size()+other.size());
        std::set_union(keys.begin(),keys.end(),other.begin(),other.end(),std::back_inserter(all));keys=std::move(all);
    }
    Tile a(tile_count),b(tile_count);
    for (const auto id:keys) {
        bigtiff::detail::cancel(stop);
        const int tx=static_cast<int>(id%static_cast<unsigned>(source.columns())),ty=static_cast<int>(id/static_cast<unsigned>(source.columns()));
        const auto local=intersect({r.x-tx*tile_size,r.y-ty*tile_size,r.w,r.h},tile_size,tile_size);
        if (!local.w||!local.h) continue;
        source.read_tile(tx,ty,a);accumulate(result.source,a,tx,ty,local,stop);
        if (!reference) continue;
        reference->read_tile(tx,ty,b);accumulate(*result.reference,b,tx,ty,local,stop);
        for (int y=local.y;y<local.y+local.h;++y) {
            bigtiff::detail::cancel(stop);
            for (int x=local.x;x<local.x+local.w;++x) {
                const auto i=static_cast<std::size_t>(y)*tile_size+static_cast<unsigned>(x);
                if (a[i]==b[i]) continue;
                ++result.changed;const auto av=channels(a[i]),bv=channels(b[i]);
                result.summary.include(unsigned(tx*tile_size+x),unsigned(ty*tile_size+y));
                for (unsigned c=0;c<4U;++c) {
                    const auto delta=std::max(av[c],bv[c])-std::min(av[c],bv[c]);
                    count(result.differences,c,delta);result.summary.add(c,delta);
                }
            }
        }
    }
    bigtiff::detail::cancel(stop);return result;
}
// Serialize nonzero histogram bins; every omitted bin has count zero.
inline void histogram(std::ostream& out,const Histogram& values,std::stop_token stop) {
    out<<'[';
    for (unsigned c=0;c<4U;++c) {
        if (c) out<<',';
        out<<'[';bool first=true;
        for (unsigned k=0;k<65536U;++k) {
            if (!(k%1024U)) bigtiff::detail::cancel(stop);
            if (values[k][c]) {if (!first) out<<',';first=false;out<<'['<<k<<','<<values[k][c]<<']';}
        }
        out<<']';
    }
    out<<']';
}
// Report code statistics and the canonical decoded-plane identifier.
inline void evidence(std::ostream& out,const Evidence& e,std::uint64_t total,std::stop_token stop) {
    out<<"{\"raster_sha256\":\""<<e.digest.hex_digest()<<"\",\"opaque\":"<<e.opaque<<",\"partial_alpha\":"<<e.partial
        <<",\"transparent\":"<<total-e.opaque-e.partial<<",\"hidden_rgb\":"<<e.hidden<<",\"histograms\":";
    histogram(out,e.codes,stop);out<<'}';
}
// Stream PBM rows in tile-height bands; black denotes a threshold crossing.
// Coordinates outside the requested ROI remain white in the full-size output.
inline void difference_mask(const Image& a,const Image& b,Rect r,unsigned threshold,
                            std::ostream& out,std::stop_token stop={}) {
    bigtiff::detail::cancel(stop);
    if (a.width()!=b.width() || a.height()!=b.height() || !threshold || threshold>65535U ||
        r.x<0 || r.y<0 || r.w<=0 || r.h<=0 || r.x>a.width()-r.w || r.y>a.height()-r.h)
        throw std::invalid_argument("Invalid native comparison mask geometry or threshold");
    const auto stride=static_cast<unsigned>((a.width()+7)/8);
    out.imbue(std::locale::classic());
    out<<"P4\n# max absolute RGBA16 delta >= "<<threshold<<"\n"<<a.width()<<" "<<a.height()<<"\n";
    std::vector<unsigned char> band(stride*tile_size);
    // Skip pairs known to be transparent black without reading either tile.
    std::vector<unsigned char> occupied(std::size_t(a.rows())*a.columns());
    for (const auto id:a.stored_tiles()) occupied.at(id)=1U;
    for (const auto id:b.stored_tiles()) occupied.at(id)=1U;
    Tile first(tile_count),second(tile_count);
    for (int ty=0;ty<a.rows();++ty) {
        bigtiff::detail::cancel(stop);
        const int base=ty*tile_size,rows=std::min(tile_size,a.height()-base);
        std::fill_n(band.begin(),stride*static_cast<unsigned>(rows),0U);
        const int top=std::max(base,r.y),bottom=std::min(base+rows,r.y+r.h);
        if (top<bottom) for (int tx=r.x/tile_size;tx<=(r.x+r.w-1)/tile_size;++tx) {
            bigtiff::detail::cancel(stop);
            if (!occupied[std::size_t(ty)*a.columns()+tx]) continue;
            a.read_tile(tx,ty,first);b.read_tile(tx,ty,second);
            const int left=std::max(tx*tile_size,r.x),right=std::min((tx+1)*tile_size,r.x+r.w);
            for (int y=top;y<bottom;++y) for (int x=left;x<right;++x) {
                const auto i=static_cast<unsigned>((y-base)*tile_size+x-tx*tile_size);
                if (first[i]==second[i]) continue;
                const auto p=channels(first[i]),q=channels(second[i]);
                for (unsigned c=0;c<4U;++c) if (std::max(p[c],q[c])-std::min(p[c],q[c])>=threshold) {
                    const auto byte=static_cast<unsigned>(y-base)*stride+static_cast<unsigned>(x)/8U;
                    band[byte]|=static_cast<unsigned char>(0x80U>>(static_cast<unsigned>(x)%8U));
                    break;
                }
            }
        }
        if (!out.write(reinterpret_cast<const char*>(band.data()),stride*static_cast<unsigned>(rows)))
            throw std::runtime_error("Cannot write native comparison mask");
    }
    bigtiff::detail::cancel(stop);
}

// Publish a report of exact native code measurements, never a manipulation verdict.
inline void report(const std::filesystem::path& source,const std::optional<std::filesystem::path>& reference,
        const std::filesystem::path& destination,std::stop_token stop={},std::size_t cache_mib=128,std::optional<Rect> region={},unsigned mask_threshold=0) {
    bigtiff::detail::cancel(stop);native_netpbm::validate_target(destination,native_netpbm::Target::BigTiff);
    if (cache_mib<(reference?2U:1U)||cache_mib>2048U) throw std::invalid_argument("Invalid native forensic cache budget");
    const auto cache=cache_mib/(reference?2U:1U);
    auto a=native_netpbm::load(source,stop,cache);std::optional<bigtiff::Raster> b;
    if (reference) {b.emplace(native_netpbm::load(*reference,stop,cache));if (a.icc!=b->icc) throw std::invalid_argument("Native forensic comparison requires identical ICC bytes or both untagged");}

    bigtiff::detail::Staging stage(destination);std::ofstream out(stage.path(),std::ios::binary|std::ios::trunc);
    if (!out) throw std::runtime_error("Cannot create staged native forensic report");
    if (mask_threshold) {
        if (!b) throw std::invalid_argument("Mask export requires a reference");
        difference_mask(*a.image,*b->image,region.value_or(Rect{0,0,a.image->width(),a.image->height()}),mask_threshold,out,stop);
        out.close();if (!out) throw std::runtime_error("Cannot flush comparison mask");
        bigtiff::detail::cancel(stop);std::filesystem::create_hard_link(stage.path(),destination);
        return;
    }
    const auto result=measure(*a.image,b?b->image.get():nullptr,stop,region);
    out.imbue(std::locale::classic());std::string version;for (wchar_t c:cs::program_version) if (c) version.push_back(static_cast<char>(c));
    out<<"{\n\"schema\":\""<<(result.partial_region?"picturestudio.native_rgba16.region_measurement.v1":"picturestudio.native_rgba16.measurement.v1")
        <<"\",\n\"program_version\":\""<<version<<"\",\n\"digest_scheme\":\""<<(result.partial_region?region_digest_scheme:digest_scheme)
        <<"\",\n\"sample_model\":\"decoded_straight_RGBA16_including_hidden_RGB\",\n\"width\":"<<result.width<<",\"height\":"<<result.height<<",\"pixels\":"<<result.total;
    if (result.partial_region) out<<",\n\"region\":["<<result.region.x<<','<<result.region.y<<','<<result.region.w<<','<<result.region.h<<']';
    out<<",\n\"channel_order\":\"RGBA\",\"histogram_encoding\":\"nonzero_code_count_pairs\",\n\"icc_sha256\":";
    if (a.icc.empty()) out<<"null";else {cs::Sha256 sha;sha.update(a.icc);out<<'"'<<sha.hex_digest()<<'"';}
    out<<",\n\"source\":";evidence(out,result.source,result.total,stop);out<<",\n\"reference\":";
    if (result.reference) evidence(out,*result.reference,result.total,stop);else out<<"null";
    out<<",\n\"comparison\":";
    if (result.reference) {out<<"{\"changed_pixels\":"<<result.changed;result.summary.write(out,4);out<<",\"absolute_code_difference_histograms\":";histogram(out,result.differences,stop);out<<'}';}else out<<"null";
    out<<",\n\"limitations\":\"Decoded integer codes only; not source file hashes, colorimetric differences, provenance authentication or a manipulation verdict. Untagged encoding is assumed common for comparisons.\"\n}\n";
    out.close();if (!out) throw std::runtime_error("Cannot flush native forensic report");
    bigtiff::detail::cancel(stop);std::filesystem::create_hard_link(stage.path(),destination);
}
} // namespace bps::native_forensic
