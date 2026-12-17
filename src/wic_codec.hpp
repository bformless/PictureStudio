#pragma once

#include "raster.hpp"
#include "indexed_codec.hpp"
#include "png_codec.hpp"
#include "png_reader.hpp"
#include "vector_texture.hpp"
#include "export_features.hpp"
#include "netpbm_writer.hpp"

#include <functional>
#include <memory>
#include <optional>
#include <stop_token>
#include <string>
#include <vector>

namespace cs {

class Document;

// Read the installed decoder's frame count without decoding pixels.
[[nodiscard]] unsigned wic_frame_count(const std::wstring& path);
// Preserve supported native WIC channels in a new uncompressed TIFF.
void extract_native_frame(const std::wstring& path,unsigned index,const std::filesystem::path& target,
                          std::stop_token stop,const std::function<void(unsigned)>& progress,
                          Document& mask,unsigned gain,const ExportMetadata& fields);
// Decode scanline bands into a disk-backed tile image with cancellation and progress.
// The progress callback executes on the calling thread.
[[nodiscard]] LoadedImage load_image_with_preview(const std::wstring& path, std::size_t cache_bytes,
                                                  std::stop_token stop = {},
                                                  const std::function<void(unsigned)>& progress = {},
                                                  int max_side = max_dimension,
                                                  std::optional<std::uint64_t> source_plane = {});
// Decode a first image frame for insertion as an additional raster layer.
[[nodiscard]] std::unique_ptr<TiledImage> load_image(const std::wstring& path);
// Import an immutable bounded raster texture through the same format dispatch.
[[nodiscard]] VectorTexturePtr load_image_texture(const std::wstring& path);
// Provide format-specific settings; requested unsupported settings are rejected.
struct ImageExportOptions {
    enum class TiffCompression { None, Lzw, Zip };
    double jpeg_quality = 90; // 1..100, WIC ImageQuality.
    unsigned png_palette_colors = 0; // 0 = selected truecolor mode, 2..256 = indexed PNG.
    bool png_interlaced = false;
    PngOptions png{}; // Lossless PNG export settings including bounded metadata policy.
    bool png_optimize = false; // Three complete lossless encodes at compression level 9.
    bool bmp_transparency = true;
    IndexedOptions gif{};
    TiffCompression tiff_compression = TiffCompression::Lzw;
    unsigned jpeg_subsampling=0U; // WIC default, 420, 422, 444, 440.
    bool generic_alpha=true; // Explicit pixel format for other installed WIC encoders.
    bool netpbm_ascii=false;
    bool tga_rle=true; // Native TGA scanline packets; false writes uncompressed pixels.
    unsigned pbm_threshold=128U;
    Pixel matte=0xffffffffU;
    std::vector<Pixel> source_transparent_colors{};
    ExportMetadata metadata{};

};

// Enumerate native output extensions plus the extensions advertised by installed WIC encoders.
[[nodiscard]] std::vector<std::wstring> available_export_extensions();
// Import supported source text fields, without promising an arbitrary metadata roundtrip.
[[nodiscard]] ExportMetadata read_image_export_metadata(const std::wstring& path,unsigned index=0);
// Show bounded source metadata without decoding or modifying raster samples.
[[nodiscard]] std::wstring read_image_metadata_report(const std::wstring& path);

inline constexpr std::size_t export_preview_pixel_limit=8U*1024U*1024U;
inline constexpr int export_preview_side_limit=8192;
// A real encoded file's byte count and exact decoded raster, if the installed decoder can read it.
struct EncodedExportPreview {
    std::uintmax_t bytes{};
    std::vector<Pixel> pixels;
    std::string decode_warning;
};
// Encode an immutable bounded snapshot using the real final-export pipeline in private staging.
[[nodiscard]] EncodedExportPreview preview_image_export(std::span<const Pixel> pixels,int width,int height,
    const std::wstring& extension,const ImageExportOptions& options,std::stop_token stop={},
    const std::function<void(unsigned)>& progress={});

// Stream a single image to PNG/JPEG/BMP/TIFF or palette-reduced static GIF.
void save_image(TiledImage& image, const std::wstring& path,
                const ImageExportOptions& options = {});
// Stream one raster with explicit cancellation, preserving the original save_image API.
void save_image_cancellable(TiledImage& image, const std::wstring& path,
                            const ImageExportOptions& options, std::stop_token stop,
                            const std::function<void(unsigned)>& progress = {});
// Recompress a fully opaque ARGB8 raster to a private JPEG and decode it for ELA.
[[nodiscard]] std::unique_ptr<TiledImage> forensic_jpeg_roundtrip(TiledImage& image,unsigned quality,
    std::stop_token stop={},const std::function<void(unsigned)>& progress={});
// Encode composite document tiles directly without constructing a second full-resolution image.
void save_document_image(Document& document, const std::wstring& path,
                         const ImageExportOptions& options = {}, std::stop_token stop = {},
                         const std::function<void(unsigned)>& progress = {});

// Encode a half-open document selection without modifying the document or metadata.
void save_document_region_image(Document& document, Rect region, const std::wstring& path,
    const ImageExportOptions& options, std::stop_token stop,
    const std::function<void(unsigned)>& progress = {}, const PixelSelection* mask=nullptr);

} // namespace cs
