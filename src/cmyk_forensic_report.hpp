#pragma once
#include "difference_summary.hpp"

#include "cmyk_document.hpp"
#include "sha256.hpp"
#include "version.hpp"
#include <locale>
#include <optional>
#include <sstream>
#include <stop_token>
#include <string_view>

namespace cs::ink::forensic {
inline constexpr std::string_view digest_scheme="PictureStudio.CMYK8.Region.V1";
using Histogram=std::array<std::array<std::uint64_t,256>,5>;
// Exact native code statistics; alpha counters are meaningful only for CMYKA.
struct Evidence {
    Histogram codes{};
    std::uint64_t opaque=0,partial=0,transparent=0,hidden=0;
    Sha256 digest;
};
// A selected-region measurement in one explicit device sample encoding.
struct Measurement {
    Evidence source;
    std::optional<Evidence> reference;
    cs::DifferenceSummary summary;
    Histogram differences{};
    std::uint64_t changed=0,total=0;
    unsigned width=0,height=0,channels=0;
    Region region{};
    std::optional<std::string> icc_digest;
};
// Abort before a result is published; measurement never mutates its inputs.
inline void cancel(std::stop_token stop) {
    if (stop.stop_requested()) throw std::runtime_error("CMYK measurement canceled");
}
// Hash a fixed-width field in network byte order, independently of object layout.
inline void field(Sha256& hash,std::uint32_t x) {
    const std::array<unsigned char,4> bytes{static_cast<unsigned char>(x>>24U),static_cast<unsigned char>(x>>16U),
        static_cast<unsigned char>(x>>8U),static_cast<unsigned char>(x)};
    hash.update(bytes);
}
// Identify the measured rectangle, channel count and ordered decoded sample codes.
inline void initialize(Evidence& e,Region r,unsigned channels) {
    e.digest.update({reinterpret_cast<const unsigned char*>(digest_scheme.data()),digest_scheme.size()});
    field(e.digest,r.w);field(e.digest,r.h);field(e.digest,channels);
}
// Count a sample and append exactly its declared channels to the row buffer.
inline void accumulate(Evidence& e,Sample p,unsigned channels,std::span<unsigned char> row) {
    for (unsigned c=0;c<channels;++c) {
        const auto v=channel(p,c);++e.codes[c][v];row[c]=static_cast<unsigned char>(v);
    }
    if (channels==4U) ++e.opaque;
    else {
        const auto alpha=channel(p,4);
        e.opaque+=alpha==255U;e.partial+=alpha>0U&&alpha<255U;e.transparent+=alpha==0U;
        e.hidden+=alpha==0U&&(p&0xffffffffULL)!=0U;
    }
}
// Raw code comparisons require matching channel models and profile bytes.
inline void validate_reference(const State& source,const State* reference) {
    if (reference && (reference->width()!=source.width() || reference->height()!=source.height() ||
            reference->channels()!=source.channels() || !std::ranges::equal(reference->profile(),source.profile())))
        throw std::invalid_argument("CMYK comparison requires equal dimensions, channel count and ICC bytes");
}
// Write P4 one row at a time. A black bit means any channel meets the threshold.
inline void difference_mask(const State& source,const State& reference,Region r,unsigned threshold,
                            std::ostream& out,std::stop_token stop={}) {
    cancel(stop);validate_region(source,r);validate_reference(source,&reference);
    if (!threshold || threshold>255) throw std::invalid_argument("Invalid ink mask threshold");
    const auto header="P4\n"+std::to_string(source.width())+" "+std::to_string(source.height())+"\n";
    out.write(header.data(),static_cast<std::streamsize>(header.size()));
    std::vector<unsigned char> row((source.width()+7U)/8U);
    for (unsigned y=0;y<source.height();++y) {
        cancel(stop);
        std::fill(row.begin(),row.end(),0);
        if (y>=r.y && y<r.y+r.h) for (unsigned x=r.x;x<r.x+r.w;++x) {
            const auto pos=static_cast<std::size_t>(y)*source.width()+x;
            const auto a=source.pixels()[pos],b=reference.pixels()[pos];
            for (unsigned c=0;c<source.channels();++c) {
                const auto u=channel(a,c),v=channel(b,c);
                if (std::max(u,v)-std::min(u,v)>=threshold) {
                    row[x/8U]|=static_cast<unsigned char>(128U>>(x%8U));break;
                }
            }
        }
        out.write(reinterpret_cast<const char*>(row.data()),static_cast<std::streamsize>(row.size()));
        if (!out) throw std::runtime_error("Cannot write ink mask");
    }
    cancel(stop);
}
// Measure committed native samples, optionally against an equal-encoding reference.
// A reference covers the same full image dimensions; only the selected region is read.
[[nodiscard]] inline Measurement measure(const State& source,Region r,const State* reference=nullptr,std::stop_token stop={}) {
    cancel(stop);validate_region(source,r);
    validate_reference(source,reference);
    Measurement result;
    result.width=source.width();result.height=source.height();result.channels=source.channels();result.region=r;
    result.total=static_cast<std::uint64_t>(r.w)*r.h;
    if (!source.profile().empty()) {Sha256 hash;hash.update(source.profile());result.icc_digest=hash.hex_digest();}
    initialize(result.source,r,result.channels);
    if (reference) {result.reference.emplace();initialize(*result.reference,r,result.channels);}
    const auto stride=static_cast<std::size_t>(r.w)*result.channels;
    std::vector<unsigned char> a(stride),b(reference?stride:0U);
    for (unsigned y=0;y<r.h;++y) {
        cancel(stop);
        const auto offset=static_cast<std::size_t>(r.y+y)*source.width()+r.x;
        for (unsigned x=0;x<r.w;++x) {
            const auto p=source.pixels()[offset+x];const auto pos=static_cast<std::size_t>(x)*result.channels;
            accumulate(result.source,p,result.channels,std::span<unsigned char>(a).subspan(pos,result.channels));
            if (!reference) continue;
            const auto q=reference->pixels()[offset+x];
            accumulate(*result.reference,q,result.channels,std::span<unsigned char>(b).subspan(pos,result.channels));
            if (p!=q) {++result.changed;result.summary.include(r.x+x,r.y+y);}
            for (unsigned c=0;c<result.channels;++c) {
                const auto u=channel(p,c),v=channel(q,c);
                const auto delta=std::max(u,v)-std::min(u,v);
                ++result.differences[c][delta];result.summary.add(c,delta);
            }
        }
        result.source.digest.update(a);
        if (reference) result.reference->digest.update(b);
    }
    cancel(stop);return result;
}
// Serialize nonzero code/count pairs in the declared channel order.
inline void histogram(std::ostream& out,const Histogram& values,unsigned channels) {
    out<<'[';
    for (unsigned c=0;c<channels;++c) {
        if (c) out<<',';
        out<<'[';bool first=true;
        for (unsigned k=0;k<256U;++k) if (values[c][k]) {
            if (!first) out<<',';
            first=false;out<<'['<<k<<','<<values[c][k]<<']';
        }
        out<<']';
    }
    out<<']';
}
// Write the measured decoded sample evidence without any file or user metadata.
inline void evidence(std::ostream& out,const Evidence& e,unsigned channels) {
    out<<"{\"raster_sha256\":\""<<e.digest.hex_digest()<<"\",\"opaque\":"<<e.opaque
       <<",\"partial_alpha\":"<<e.partial<<",\"transparent\":"<<e.transparent<<",\"hidden_inks\":"<<e.hidden<<",\"histograms\":";
    histogram(out,e.codes,channels);out<<'}';
}
// Create a machine-readable report from validated states, with no perceptual or authenticity inference.
[[nodiscard]] inline std::string report(const State& source,Region r,const State* reference=nullptr,std::stop_token stop={}) {
    const auto m=measure(source,r,reference,stop);
    std::ostringstream out;out.imbue(std::locale::classic());
    std::string version;for (wchar_t c:cs::program_version) if (c) version.push_back(static_cast<char>(c));
    out<<"{\n\"schema\":\"picturestudio.native_cmyk8.measurement.v1\",\n\"program_version\":\""<<version
       <<"\",\n\"digest_scheme\":\""<<digest_scheme<<"\",\n\"sample_model\":\"decoded_device_ink_codes_including_hidden_inks\",\n\"channel_order\":\""
       <<(m.channels==5U?"CMYKA":"CMYK")<<"\",\n\"width\":"<<m.width<<",\"height\":"<<m.height<<",\"region\":["<<r.x<<','<<r.y<<','<<r.w<<','<<r.h
       <<"],\"pixels\":"<<m.total<<",\n\"histogram_encoding\":\"nonzero_code_count_pairs\",\n\"icc_sha256\":";
    if (m.icc_digest) out<<'"'<<*m.icc_digest<<'"';else out<<"null";
    out<<",\n\"source\":";evidence(out,m.source,m.channels);out<<",\n\"reference\":";
    if (m.reference) evidence(out,*m.reference,m.channels);else out<<"null";
    out<<",\n\"comparison\":";
    if (m.reference) {out<<"{\"changed_pixels\":"<<m.changed;m.summary.write(out,m.channels);out<<",\"absolute_code_difference_histograms\":";histogram(out,m.differences,m.channels);out<<'}';}
    else out<<"null";
    out<<",\n\"limitations\":\"Selected decoded device codes, not a file hash, color difference, provenance authentication or manipulation verdict. Untagged encoding is assumed common for comparisons.\"\n}\n";
    cancel(stop);if (!out) throw std::runtime_error("Cannot serialize CMYK measurement");return out.str();
}
} // namespace cs::ink::forensic
