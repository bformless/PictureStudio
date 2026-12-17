#pragma once

#include "forensic.hpp"
#include "sha256.hpp"
#include "version.hpp"
#include <locale>
#include <sstream>

namespace cs::forensic {
// Identify logical decoded ARGB8 pixels, not original file bytes or acquisition history.
// Encoding: ASCII domain tag, BE32 width/height, then nonzero logical tiles in y/x order.
// Each tile record contains BE32 tx/ty and all valid pixels in row-major ARGB byte order.
// All-zero tiles and edge padding are omitted, so storage allocation does not affect the digest.
[[nodiscard]] inline std::string raster_digest(TiledImage& image,std::stop_token stop={}) {
    checkpoint(stop);Sha256 digest;
    constexpr std::string_view tag="PictureStudio.ARGB8.Sparse256.V1";
    digest.update({reinterpret_cast<const unsigned char*>(tag.data()),tag.size()});
    // Feed a pair of fixed-width unsigned coordinates in canonical big-endian order.
    const auto pair=[&](unsigned x,unsigned y) {
        std::array<unsigned char,8> bytes{};
        for (unsigned i=0;i<4U;++i) {
            bytes[i]=static_cast<unsigned char>(x>>(24U-i*8U));bytes[4U+i]=static_cast<unsigned char>(y>>(24U-i*8U));
        }
        digest.update(bytes);
    };
    pair(static_cast<unsigned>(image.width()),static_cast<unsigned>(image.height()));
    auto keys=image.written_tiles();
    // Normalize traversal independently of cache or map iteration order.
    std::sort(keys.begin(),keys.end(),[](Point a,Point b){return a.y!=b.y?a.y<b.y:a.x<b.x;});
    std::array<unsigned char,static_cast<std::size_t>(tile_side)*4U> row{};
    for (Point t:keys) {
        checkpoint(stop);
        const auto& tile=image.tile(t.x,t.y);
        const int w=std::min(tile_side,image.width()-t.x*tile_side),h=std::min(tile_side,image.height()-t.y*tile_side);
        bool nonzero=false;
        for (int y=0;y<h&&!nonzero;++y) for (int x=0;x<w;++x)
            if (tile[static_cast<std::size_t>(y)*tile_side+static_cast<unsigned>(x)]) {nonzero=true;break;}
        if (!nonzero) continue;
        pair(static_cast<unsigned>(t.x),static_cast<unsigned>(t.y));
        for (int y=0;y<h;++y) {
            for (int x=0;x<w;++x) {
                const auto p=tile[static_cast<std::size_t>(y)*tile_side+static_cast<unsigned>(x)];
                const auto i=static_cast<std::size_t>(x)*4U;
                for (unsigned c=0;c<4U;++c) row[i+c]=static_cast<unsigned char>(p>>(24U-c*8U));
            }
            digest.update(std::span<const unsigned char>(row).first(static_cast<std::size_t>(w)*4U));
        }
    }
    checkpoint(stop);return digest.hex_digest();
}
// Limit the export to immutable measured inputs; never include private paths or user text.
struct EvidenceDigests {std::string source,reference;};
// Validate the exact lowercase SHA-256 representation, not the truth of a supplied digest.
[[nodiscard]] inline bool valid_digest(std::string_view value) noexcept {
    return value.size()==64U && value.find_first_not_of("0123456789abcdef")==std::string_view::npos;
}
// Stable report context distinguishes an active layer from an edited Cleaner snapshot.
enum class ReportContext { ActiveRaster, CleanerCandidate };
// Serialize deterministic locale-independent JSON with exact integer values and all 256 bins.
// No classifier, signature, original compressed-file identity or color calibration is asserted.
[[nodiscard]] inline std::string measurement_report(const Settings& s,const Stats& stats,Rect region,
    const EvidenceDigests& evidence,ReportContext context) {
    validate(s);
    const bool reference=s.method==Method::Difference||s.method==Method::ErrorLevel;
    if (!valid_digest(evidence.source)||(reference?!valid_digest(evidence.reference):!evidence.reference.empty()))
        throw std::invalid_argument("Incomplete forensic raster identifiers");
    if (context!=ReportContext::ActiveRaster&&context!=ReportContext::CleanerCandidate) throw std::invalid_argument("Invalid report context");
    if (region.x<0||region.y<0||region.w<1||region.h<1||region.x>max_dimension||region.y>max_dimension||
        region.w>max_dimension-region.x||region.h>max_dimension-region.y) throw std::invalid_argument("Invalid forensic report region");
    const auto area=static_cast<std::uint64_t>(region.w)*static_cast<unsigned>(region.h);
    if (stats.examined>area||stats.nonzero>stats.examined||stats.flagged>stats.nonzero) throw std::invalid_argument("Invalid forensic measurement counts");
    std::uint64_t total=0,flagged=0;
    for (unsigned i=0;i<256U;++i) {
        if (stats.histogram[i]>stats.examined-total) throw std::invalid_argument("Invalid forensic histogram");
        total+=stats.histogram[i];if (i>=s.threshold) flagged+=stats.histogram[i];
    }
    if (total!=stats.examined||stats.examined-stats.histogram[0]!=stats.nonzero||flagged!=stats.flagged)
        throw std::invalid_argument("Inconsistent forensic histogram");
    std::ostringstream out;out.imbue(std::locale::classic());
    // Program version is an ASCII compile-time constant; do not emit arbitrary strings.
    std::string version;for (wchar_t c:program_version) {if (c) version.push_back(static_cast<char>(c));}
    out<<"{\n  \"schema\": \"picturestudio.forensic.measurement.v1\",\n  \"program_version\": \""<<version
        <<"\",\n  \"context\": \""<<(context==ReportContext::ActiveRaster?"active_raster":"cleaner_candidate")
        <<"\",\n  \"sample_model\": \"decoded_straight_ARGB8\",\n  \"digest_scheme\": \"PictureStudio.ARGB8.Sparse256.V1\",\n  \"source_raster_sha256\": \""<<evidence.source<<"\",\n  \"reference_raster_sha256\": ";
    if (reference) out<<'"'<<evidence.reference<<'"';else out<<"null";
    out<<",\n  \"reference_kind\": \""<<(s.method==Method::ErrorLevel?"jpeg_recompression":reference?(context==ReportContext::CleanerCandidate?"original_region":"decoded_reference"):"none")
        <<"\",\n  \"region\": {\"x\":"<<region.x<<",\"y\":"<<region.y<<",\"width\":"<<region.w<<",\"height\":"<<region.h<<"},\n"
        <<"  \"method_id\": "<<static_cast<unsigned>(s.method)<<",\n  \"method\": \""<<name(s.method)<<"\",\n"
        <<"  \"count_unit\": \""<<(clone_origin_method(s.method)?"eligible_block_origins":"evaluated_pixels")<<"\",\n"
        <<"  \"overlay_semantics\": \""<<(clone_origin_method(s.method)?"union_of_matched_8x8_blocks":"raw_score_per_pixel_with_display_gain")<<"\",\n"
        <<"  \"parameters\": {\"gain\":"<<s.gain<<",\"channel\":"<<s.channel<<",\"bit\":"<<s.bit<<",\"low\":"<<s.low<<",\"high\":"<<s.high
        <<",\"threshold\":"<<s.threshold<<",\"max_delta\":"<<s.max_delta<<",\"jpeg_quality\":"<<s.quality<<"},\n"
        <<"  \"examined\": "<<stats.examined<<",\n  \"nonzero\": "<<stats.nonzero<<",\n  \"flagged\": "<<stats.flagged
        <<",\n  \"clone_blocks\": "<<stats.clone_blocks<<",\n  \"clone_groups\": "<<stats.clone_groups<<",\n  \"channels\": [";
    constexpr std::array<const char*,4> names{"R","G","B","A"};
    const unsigned channels=s.method==Method::ErrorLevel?3U:reference?4U:0U;
    for (unsigned i=0;i<channels;++i) {
        if (i) out<<',';
        if (stats.different[i]>stats.examined||stats.maximum[i]>255U||stats.absolute[i]>stats.examined*255U||stats.squared[i]>stats.examined*65025U)
            throw std::invalid_argument("Invalid channel statistics");
        out<<"{\"name\":\""<<names[i]<<"\",\"different\":"<<stats.different[i]<<",\"maximum\":"<<stats.maximum[i]
            <<",\"absolute_sum\":"<<stats.absolute[i]<<",\"squared_sum\":"<<stats.squared[i]<<'}';
    }
    out<<"],\n  \"histogram_raw_score\": [";
    for (unsigned i=0;i<256U;++i) {if (i) out<<',';out<<stats.histogram[i];}
    out<<"],\n  \"limitations\": \"Descriptive decoded-sample measurement; not an original file hash, signature, color-calibrated result, authenticity verdict or AI classifier.\"\n}\n";
    if (!out) throw std::runtime_error("Cannot create forensic measurement report");
    return out.str();
}
} // namespace cs::forensic
