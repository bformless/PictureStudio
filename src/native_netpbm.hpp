#pragma once

#include "core.hpp"
#include "netpbm_reader.hpp"
#include "bigtiff_rgba16.hpp"
#if !defined(BPS_BIGTIFF_RGBA16_API_REVISION) || BPS_BIGTIFF_RGBA16_API_REVISION < 2
#error "PictureStudio native TIFF header mismatch: replace the complete src tree with the matching release."
#endif
#include "native_png.hpp"
#include "native_raster_edit.hpp"
#include "native_composite.hpp"
#if !defined(BPS_NATIVE_COMPOSITE_API_REVISION) || BPS_NATIVE_COMPOSITE_API_REVISION < 2
#error "PictureStudio native composition header mismatch: replace the complete src tree with the matching release."
#endif

// Identify the native FileLayer, compose and classic TIFF target contract.
#define BPS_NATIVE_NETPBM_API_REVISION 3
#include <array>
#include <fstream>
#include <span>
#include <vector>

namespace bps::native_netpbm {
// Work on groups of tile columns, limiting decoded staging to eight MiB.
inline constexpr int group_tiles=16;
static_assert(std::numeric_limits<std::streamoff>::digits>=37, "Native PAM requires at least 37-bit signed stream offsets");
// Scale a valid integer code to the full 16-bit range; MAXVAL=65535 is exact.
[[nodiscard]] inline std::uint16_t normalized(unsigned value,unsigned maximum) {
    if (!maximum||maximum>65535U||value>maximum) throw std::invalid_argument("Invalid native Netpbm sample");
    return static_cast<std::uint16_t>((value*65535ULL+maximum/2U)/maximum);
}
// Convert one explicitly identified gray or RGB tuple, preserving straight alpha.
[[nodiscard]] inline Pixel decode(std::span<const unsigned char> data,const cs::netpbm::Header& h) {
    const auto sample_bytes=h.maxval>255U?2U:1U;
    if (h.depth<1U||h.depth>4U||data.size()!=h.depth*sample_bytes) throw std::invalid_argument("Invalid native Netpbm tuple extent");
    // Decode big-endian samples without alignment or host-endian assumptions.
    const auto code=[&](unsigned channel) {
        const auto i=channel*sample_bytes;
        return normalized(sample_bytes==2U?(static_cast<unsigned>(data[i])<<8U)|data[i+1U]:data[i],h.maxval);
    };
    using L=cs::netpbm::Layout;
    switch (h.layout) {
    case L::Gray: {if (h.depth!=1U) break;const auto g=code(0);return {g,g,g,65535U};}
    case L::GrayAlpha: {if (h.depth!=2U) break;const auto g=code(0);return {g,g,g,code(1)};}
    case L::Rgb: if (h.depth==3U) return {code(0),code(1),code(2),65535U};break;
    case L::Rgba: if (h.depth==4U) return {code(0),code(1),code(2),code(3)};break;
    default:break;
    }
    throw std::invalid_argument("Unsupported native Netpbm tuple");
}
// Read packed P4 or binary P5/P6/P7 gray/RGB(A) into disk-backed RGBA16 storage.
// A complete rectangular image is required; no implicit color-space conversion.
[[nodiscard]] inline std::unique_ptr<Image> read(std::istream& in,std::stop_token stop={},std::size_t cache_mib=128) {
    bigtiff::detail::cancel(stop);
    const auto h=cs::netpbm::read_header(in);
    if (h.kind<4U||h.kind>7U||cs::netpbm::ink_layout(h.layout))
        throw std::invalid_argument("Native conversion requires binary gray/RGB(A) P4, P5, P6 or P7");
    const bool packed=h.kind==4U;
    static_assert(tile_size%8==0);
    const auto row_bytes=cs::netpbm::row_bytes(h);
    cs::netpbm::validate_binary_extent(in,row_bytes,h.height);
    const auto start=in.tellg();
    auto image=std::make_unique<Image>(static_cast<int>(h.width),static_cast<int>(h.height),cache_mib);
    const auto stride=h.depth*(h.maxval>255U?2U:1U);
    const int groups=std::min(group_tiles,image->columns());
    std::vector<Tile> tiles(static_cast<std::size_t>(groups),Tile(tile_count));
    std::vector<unsigned char> row(packed?static_cast<std::size_t>(groups)*tile_size/8U:static_cast<std::size_t>(groups)*tile_size*stride);
    for (int ty=0;ty<image->rows();++ty) {
        const int rows=std::min(tile_size,image->height()-ty*tile_size);
        for (int tx=0;tx<image->columns();tx+=groups) {
            bigtiff::detail::cancel(stop);
            const int count=std::min(groups,image->columns()-tx),width=std::min(count*tile_size,image->width()-tx*tile_size);
            const auto used=packed?(static_cast<std::size_t>(width)+7U)/8U:static_cast<std::size_t>(width)*stride;
            std::array<bool,group_tiles> occupied{};
            for (int t=0;t<count;++t) std::fill(tiles[static_cast<std::size_t>(t)].begin(),tiles[static_cast<std::size_t>(t)].end(),Pixel{});
            for (int y=0;y<rows;++y) {
                bigtiff::detail::cancel(stop);
                const auto offset=static_cast<std::uint64_t>(ty*tile_size+y)*row_bytes+(packed?static_cast<std::uint64_t>(tx*tile_size)/8U:static_cast<std::uint64_t>(tx*tile_size)*stride);
                in.seekg(start+static_cast<std::streamoff>(offset));
                if (!in||!in.read(reinterpret_cast<char*>(row.data()),static_cast<std::streamsize>(used))) throw std::runtime_error("Cannot read native Netpbm row segment");
                for (int x=0;x<width;++x) {
                    Pixel p;
                    if (packed) {
                        // PBM uses MSB-first bits, with one denoting black.
                        const auto gray=static_cast<std::uint16_t>((row[static_cast<std::size_t>(x)/8U]&(128U>>(static_cast<unsigned>(x)%8U)))?0U:65535U);
                        p={gray,gray,gray,65535U};
                    } else p=decode(std::span<const unsigned char>(row).subspan(static_cast<std::size_t>(x)*stride,stride),h);
                    const auto t=static_cast<std::size_t>(x/tile_size);
                    tiles[t][static_cast<std::size_t>(y)*tile_size+static_cast<unsigned>(x%tile_size)]=p;occupied[t]|=p!=Pixel{};
                }
            }
            for (int t=0;t<count;++t) if (occupied[static_cast<std::size_t>(t)]) image->write_tile(tx+t,ty,tiles[static_cast<std::size_t>(t)]);
        }
    }
    bigtiff::detail::cancel(stop);return image;
}
// Open a seekable source without routing through the eight-bit editor.
[[nodiscard]] inline std::unique_ptr<Image> read(const std::filesystem::path& path,std::stop_token stop={},std::size_t cache_mib=128) {
    std::ifstream in(path,std::ios::binary);if (!in) throw std::runtime_error("Cannot open native Netpbm source");
    return read(in,stop,cache_mib);
}
// Write a single straight RGBA16 PAM to a seekable staged stream. No channel or alpha is discarded.
inline void write(const Image& image,std::ostream& out,std::stop_token stop={}) {
    bigtiff::detail::cancel(stop);
    out<<"P7\nWIDTH "<<std::to_string(image.width())<<"\nHEIGHT "<<std::to_string(image.height())<<"\nDEPTH 4\nMAXVAL 65535\nTUPLTYPE RGB_ALPHA\nENDHDR\n";
    const auto start=out.tellp();if (!out||start==std::ostream::pos_type(-1)) throw std::runtime_error("Cannot write native PAM header");
    const int groups=std::min(group_tiles,image.columns());
    std::vector<Tile> tiles(static_cast<std::size_t>(groups),Tile(tile_count));
    std::vector<unsigned char> row(static_cast<std::size_t>(groups)*tile_size*8U);
    const auto row_bytes=static_cast<std::uint64_t>(image.width())*8U;
    for (int ty=0;ty<image.rows();++ty) {
        const int rows=std::min(tile_size,image.height()-ty*tile_size);
        for (int tx=0;tx<image.columns();tx+=groups) {
            bigtiff::detail::cancel(stop);
            const int count=std::min(groups,image.columns()-tx),width=std::min(count*tile_size,image.width()-tx*tile_size);
            for (int t=0;t<count;++t) image.read_tile(tx+t,ty,tiles[static_cast<std::size_t>(t)]);
            for (int y=0;y<rows;++y) {
                bigtiff::detail::cancel(stop);
                std::size_t k=0;
                for (int x=0;x<width;++x) {
                    const auto p=tiles[static_cast<std::size_t>(x/tile_size)][static_cast<std::size_t>(y)*tile_size+static_cast<unsigned>(x%tile_size)];
                    for (const auto c:{p.r,p.g,p.b,p.a}) {row[k++]=static_cast<unsigned char>(c>>8U);row[k++]=static_cast<unsigned char>(c);}
                }
                const auto offset=static_cast<std::uint64_t>(ty*tile_size+y)*row_bytes+static_cast<std::uint64_t>(tx*tile_size)*8U;
                out.seekp(start+static_cast<std::streamoff>(offset));
                if (!out||!out.write(reinterpret_cast<const char*>(row.data()),static_cast<std::streamsize>(k))) throw std::runtime_error("Cannot write native PAM row segment");
            }
        }
    }
    out.seekp(0,std::ios::end);
    if (!out||out.tellp()!=start+static_cast<std::streamoff>(row_bytes*static_cast<unsigned>(image.height()))) throw std::runtime_error("Native PAM extent mismatch");
    bigtiff::detail::cancel(stop);
}
// Publish a new PAM only after full encoding and flush; never replace the source or another file.
inline void write(const Image& image,const std::filesystem::path& target,std::stop_token stop={}) {
    bigtiff::detail::cancel(stop);
    if (std::filesystem::symlink_status(target).type()!=std::filesystem::file_type::not_found)
        throw std::filesystem::filesystem_error("Native PAM destination exists",target,std::make_error_code(std::errc::file_exists));
    bigtiff::detail::Staging stage(target);
    std::ofstream out(stage.path(),std::ios::binary|std::ios::trunc);if (!out) throw std::runtime_error("Cannot create native PAM staging file");
    write(image,out,stop);out.close();if (!out) throw std::runtime_error("Cannot flush native PAM");
    bigtiff::detail::cancel(stop);std::filesystem::create_hard_link(stage.path(),target);
}
// Select the explicit output encoder without changing existing boolean callers.
enum class Target {BigTiff,Pam,Png,ClassicTiff};
// Refuse invalid format identifiers and any preexisting output path.
inline void validate_target(const std::filesystem::path& target,Target format) {
    if (format!=Target::BigTiff&&format!=Target::Pam&&format!=Target::Png&&format!=Target::ClassicTiff)
        throw std::invalid_argument("Invalid native target format");
    if (std::filesystem::symlink_status(target).type()!=std::filesystem::file_type::not_found)
        throw std::filesystem::filesystem_error("Native destination exists",target,std::make_error_code(std::errc::file_exists));
}
// Read the actual signature; never fall back to an eight-bit visual decoder.
[[nodiscard]] inline bigtiff::Raster load(const std::filesystem::path& source,std::stop_token stop={},std::size_t cache_mib=128) {
    bigtiff::detail::cancel(stop);
    std::ifstream in(source,std::ios::binary);if (!in) throw std::runtime_error("Cannot open native source");
    std::array<char,8> bytes{};in.read(bytes.data(),static_cast<std::streamsize>(bytes.size()));
    if (in.bad()||in.gcount()<4) throw std::invalid_argument("Invalid native source signature");
    const std::string_view sig(bytes.data(),static_cast<std::size_t>(in.gcount()));in.close();
    if (sig.starts_with(std::string_view("II\x2b\0",4U))||sig.starts_with(std::string_view("MM\0\x2b",4U))||
        sig.starts_with(std::string_view("II\x2a\0",4U))||sig.starts_with(std::string_view("MM\0\x2a",4U)))
        return bigtiff::read(source,stop,cache_mib);
    if (sig==std::string_view("\x89PNG\r\n\x1a\n",8U)) return native_png::read(source,stop,cache_mib);
    bigtiff::Raster raster;
    raster.image=(sig[0]=='P'&&(sig[1]>='4'&&sig[1]<='7')&&cs::netpbm::space(sig[2]))?
        read(source,stop,cache_mib):read_native(source,stop,cache_mib);
    return raster;
}
// Route a validated native plane and its opaque profile to one explicit encoder.
inline void save(const Image& image,std::span<const unsigned char> icc,const std::filesystem::path& target,Target format,std::stop_token stop={},native_png::Layout png_layout=native_png::Layout::Rgba16) {
    validate_target(target,format);
    switch (format) {
        case Target::Pam:
            if (!icc.empty()) throw std::invalid_argument("PAM cannot preserve this ICC profile; choose TIFF or PNG");
            write(image,target,stop);break;
        case Target::Png:native_png::write(image,target,icc,stop,false,6U,png_layout);break;
        case Target::ClassicTiff:bigtiff::write_classic(image,target,icc,stop);break;
        case Target::BigTiff:bigtiff::write(image,target,icc,stop);break;
    }
}
// Convert a native raster, preserving RGB ICC in TIFF or PNG; PAM cannot carry it.
inline void convert(const std::filesystem::path& source,const std::filesystem::path& target,Target format,std::stop_token stop={},std::size_t cache_mib=128,const native_edit::Settings& edit={},native_png::Layout png_layout=native_png::Layout::Rgba16) {
    bigtiff::detail::cancel(stop);native_edit::validate(edit);validate_target(target,format);
    auto raster=load(source,stop,cache_mib);
    if (format==Target::Pam&&!raster.icc.empty()) throw std::invalid_argument("PAM cannot preserve this ICC profile; choose TIFF or PNG");
    if (auto derivative=native_edit::apply(*raster.image,edit,stop)) raster.image=std::move(derivative);
    save(*raster.image,raster.icc,target,format,stop,png_layout);
}
// Define an independently loaded overlay; the base defines the output dimensions.
struct FileLayer {std::filesystem::path path;int x=0,y=0;unsigned opacity=65535U;native_composite::Blend blend=native_composite::Blend::Normal;};
// Compose one to seven overlays, bottom to top, on a separate native derivative.
// All profiles must be byte-identical (or absent); no unrequested color conversion.
inline void compose(const std::filesystem::path& base,std::span<const FileLayer> overlays,const std::filesystem::path& target,
        Target format,std::stop_token stop={},std::size_t cache_mib=128) {
    bigtiff::detail::cancel(stop);validate_target(target,format);
    if (overlays.empty()||overlays.size()>native_composite::overlay_limit||cache_mib<overlays.size()+2U||cache_mib>2048U)
        throw std::invalid_argument("Invalid native composition layer count or total cache budget");
    for (const auto& layer:overlays) {native_composite::validate(layer.x,layer.y,layer.opacity);native_composite::validate_blend(layer.blend);}
    const auto per_plane=cache_mib/(overlays.size()+2U);
    auto first=load(base,stop,per_plane);
    if (format==Target::Pam&&!first.icc.empty()) throw std::invalid_argument("PAM cannot preserve this ICC profile; choose TIFF or PNG");
    std::vector<bigtiff::Raster> loaded;loaded.reserve(overlays.size());
    std::vector<native_composite::Layer> layers;layers.reserve(overlays.size());
    for (const auto& layer:overlays) {
        auto next=load(layer.path,stop,per_plane);
        if (next.icc!=first.icc) throw std::invalid_argument("Native layers require identical RGB ICC bytes or all untagged sources");
        layers.push_back({next.image.get(),layer.x,layer.y,layer.opacity,layer.blend});loaded.push_back(std::move(next));
    }
    const auto result=native_composite::compose(*first.image,layers,per_plane,stop);
    save(*result,first.icc,target,format,stop);
}
// Preserve the pre-existing BigTIFF/PAM interface for established callers.
inline void convert(const std::filesystem::path& source,const std::filesystem::path& target,bool to_pam,std::stop_token stop={},std::size_t cache_mib=128) {
    convert(source,target,to_pam?Target::Pam:Target::BigTiff,stop,cache_mib);
}
} // namespace bps::native_netpbm
