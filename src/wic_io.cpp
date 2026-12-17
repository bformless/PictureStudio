#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <objbase.h>
#include <oleauto.h>
#include <wincodec.h>
#include <propidl.h>
#include "wic_io.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cwctype>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace bps {
namespace {
// Own one COM interface and release it on every error path.
template <class T> class Com {
public:
    ~Com() { if (ptr_) ptr_->Release(); }
    Com() = default;
    Com(const Com&) = delete;
    Com& operator=(const Com&) = delete;
    Com(Com&& other) noexcept : ptr_(std::exchange(other.ptr_, nullptr)) {}
    Com& operator=(Com&& other) noexcept {
        if (this != &other) { if (ptr_) ptr_->Release(); ptr_ = std::exchange(other.ptr_, nullptr); }
        return *this;
    }
    [[nodiscard]] T* get() const noexcept { return ptr_; }
    [[nodiscard]] T** out() noexcept { return &ptr_; }
    [[nodiscard]] T* operator->() const noexcept { return ptr_; }
private: T* ptr_{};
};
// Translate one COM failure into an actionable HRESULT diagnostic.
void checked(HRESULT h, const char* action) {
    if (FAILED(h)) throw std::runtime_error(std::string(action) + " HRESULT=" + std::to_string(static_cast<std::uint32_t>(h)));
}
// Initialize WIC on the worker's COM apartment; close only if this call succeeded.
class Apartment {
public:
    Apartment() {
        const HRESULT h = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        checked(h, "CoInitializeEx");
    }
    ~Apartment() { CoUninitialize(); }
    Apartment(const Apartment&) = delete;
    Apartment& operator=(const Apartment&) = delete;
};
// Create the OS-backed decoder/encoder factory after COM initialization.
[[nodiscard]] Com<IWICImagingFactory> factory() {
    Com<IWICImagingFactory> value;
    checked(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
                             IID_PPV_ARGS(value.out())), "Create WIC factory");
    return value;
}
// Return an in-domain unsigned integer while avoiding accidental 32-bit overflow.
[[nodiscard]] UINT bounded_uint(std::uint64_t value, const char* operation) {
    if (value > std::numeric_limits<UINT>::max()) throw std::overflow_error(operation);
    return static_cast<UINT>(value);
}
// Return a lower-case extension without assuming an OS locale for Unicode.
[[nodiscard]] std::wstring extension(const std::filesystem::path& filename) {
    std::wstring ext = filename.extension().wstring();
    for (wchar_t& ch : ext) ch = static_cast<wchar_t>(std::towlower(ch));
    return ext;
}
// Report whether a pixel format can preserve 16-bit integer RGBA without downconversion.
[[nodiscard]] bool is_supported_wic_depth(const std::wstring& ext, OutputDepth depth) {
    if (depth == OutputDepth::RGBA16) return ext == L".png" || ext == L".tif" || ext == L".tiff";
    if (depth == OutputDepth::Indexed8) return ext == L".gif" || ext == L".png" || ext == L".tif" || ext == L".tiff";
    return true;
}
// Identify built-in WIC containers or the optional WebP container identifier.
[[nodiscard]] GUID container(const std::wstring& ext) {
    if (ext == L".png") return GUID_ContainerFormatPng;
    if (ext == L".bmp") return GUID_ContainerFormatBmp;
    if (ext == L".tif" || ext == L".tiff") return GUID_ContainerFormatTiff;
    if (ext == L".jpg" || ext == L".jpeg") return GUID_ContainerFormatJpeg;
    if (ext == L".gif") return GUID_ContainerFormatGif;
    if (ext == L".webp") {
        // Known Microsoft WIC container identifier; requires an installed WebP encoder.
        return {0xe094b0e2U, 0x67f2U, 0x45b3U, {0xb0U, 0xeaU, 0x11U, 0x53U, 0x37U, 0xcaU, 0x7cU, 0xf3U}};
    }
    throw std::invalid_argument("This extension has no WIC encoder");
}
// Reject cancellation between scanline operations without modifying the original destination.
void cancellation(std::stop_token stop) {
    if (stop.stop_requested()) throw std::runtime_error("Image I/O cancelled");
}
// Convert a native RGBA16 sample into one packed eight-bit preview pixel.
[[nodiscard]] std::uint32_t preview_color(Pixel p) noexcept {
    return (static_cast<std::uint32_t>(reduce8(p.a)) << 24U) |
           (static_cast<std::uint32_t>(reduce8(p.r)) << 16U) |
           (static_cast<std::uint32_t>(reduce8(p.g)) << 8U) | reduce8(p.b);
}
// Prepare a bounded preview to avoid constructing huge full-image screen buffers.
[[nodiscard]] Preview create_preview(int width, int height) {
    constexpr double limit = 1536.0;
    const double shrink = (std::min)(1.0, limit / static_cast<double>((std::max)(width, height)));
    Preview out;
    out.width = (std::max)(1, static_cast<int>(std::lround(shrink * width)));
    out.height = (std::max)(1, static_cast<int>(std::lround(shrink * height)));
    out.bgra.resize(static_cast<std::size_t>(out.width) * static_cast<std::size_t>(out.height));
    return out;
}
// Build the preview from a lossless native file without a full-resolution allocation.
[[nodiscard]] Preview preview_from_image(const Image& image) {
    auto preview = create_preview(image.width(), image.height());
    std::vector<Pixel> source_row(static_cast<std::size_t>(image.width()));
    for (int y = 0; y < preview.height; ++y) {
        const int sy = (std::min)(image.height() - 1, static_cast<int>(
            (static_cast<std::int64_t>(2 * y + 1) * image.height()) / (2 * static_cast<std::int64_t>(preview.height))));
        image.read_row(sy, 0, source_row);
        for (int x = 0; x < preview.width; ++x) {
            const int sx = (std::min)(image.width() - 1, static_cast<int>(
                (static_cast<std::int64_t>(2 * x + 1) * image.width()) / (2 * static_cast<std::int64_t>(preview.width))));
            preview.bgra[static_cast<std::size_t>(y) * preview.width + static_cast<std::size_t>(x)] =
                preview_color(source_row[static_cast<std::size_t>(sx)]);
        }
    }
    return preview;
}
// Set one encoder-specific float or byte property before frame initialization.
void encoder_property(IPropertyBag2* bag, wchar_t* name, VARIANT value) {
    if (!bag) throw std::runtime_error("No encoder property bag");
    PROPBAG2 property{};
    property.pstrName = name;
    checked(bag->Write(1, &property, &value), "Set encoder option");
}
// Generate a bounded, directly quantizable palette without per-pixel nearest-neighbor searches.
struct Palette {
    std::vector<WICColor> colors;
    unsigned red = 1, green = 1, blue = 1;
    bool grayscale = false;
    bool transparent = false;
    // Return the nearest uniform-grid palette index using only integer operations.
    [[nodiscard]] BYTE index(Pixel p) const noexcept {
        if (transparent && p.a < 32768U) return 0;
        const unsigned base = transparent ? 1U : 0U;
        if (grayscale) {
            const unsigned count = static_cast<unsigned>(colors.size()) - base;
            const unsigned lum = (2126U * reduce8(p.r) + 7152U * reduce8(p.g) + 722U * reduce8(p.b) + 5000U) / 10000U;
            const unsigned ix = (lum * (count - 1U) + 127U) / 255U;
            return static_cast<BYTE>(base + ix);
        }
        const auto quant = [](std::uint8_t v, unsigned levels) noexcept { return (static_cast<unsigned>(v) * (levels - 1U) + 127U) / 255U; };
        const unsigned r = quant(reduce8(p.r), red);
        const unsigned g = quant(reduce8(p.g), green);
        const unsigned b = quant(reduce8(p.b), blue);
        return static_cast<BYTE>(base + (r * green + g) * blue + b);
    }
};
// Construct RGB grid or grayscale palette with an optional transparent first index.
[[nodiscard]] Palette make_palette(int colors, bool transparent) {
    if (colors < 2 || colors > 256) throw std::invalid_argument("Palette colors outside 2..256");
    Palette palette;
    palette.transparent = transparent;
    const unsigned usable = static_cast<unsigned>(colors) - (transparent ? 1U : 0U);
    palette.grayscale = usable <= 8;
    if (!palette.grayscale) {
        palette.red = (std::max)(1U, static_cast<unsigned>(std::floor(std::cbrt(static_cast<double>(usable)))));
        palette.green = (std::max)(1U, static_cast<unsigned>(std::floor(
            std::sqrt(static_cast<double>(usable / palette.red)))));
        palette.blue = (std::max)(1U, usable / (palette.red * palette.green));
    }
    palette.colors.reserve(static_cast<std::size_t>(colors));
    if (transparent) palette.colors.push_back(0x00000000U);
    const unsigned cells = palette.grayscale ? usable : palette.red * palette.green * palette.blue;
    for (unsigned i = 0; i < cells; ++i) {
        unsigned r, g, b;
        if (palette.grayscale) r = g = b = usable > 1 ? i * 255U / (usable - 1U) : 255U;
        else {
            const unsigned ir = i / (palette.green * palette.blue);
            const unsigned ig = (i / palette.blue) % palette.green;
            const unsigned ib = i % palette.blue;
            r = palette.red > 1 ? ir * 255U / (palette.red - 1U) : 127U;
            g = palette.green > 1 ? ig * 255U / (palette.green - 1U) : 127U;
            b = palette.blue > 1 ? ib * 255U / (palette.blue - 1U) : 127U;
        }
        palette.colors.push_back(0xFF000000U | (r << 16U) | (g << 8U) | b);
    }
    return palette;
}
// Determine whether transparent GIF/PNG palette entry is actually needed.
[[nodiscard]] bool uses_transparency(const Image& image, std::stop_token stop) {
    std::vector<Pixel> row(static_cast<std::size_t>(image.width()));
    for (int y = 0; y < image.height(); ++y) {
        cancellation(stop);
        image.read_row(y, 0, row);
        if (std::any_of(row.begin(), row.end(), [](Pixel p) noexcept { return p.a < 32768U; })) return true;
    }
    return false;
}
// Commit a completely written temporary output atomically within the same directory.
void commit_file(const std::filesystem::path& temp, const std::filesystem::path& target) {
    if (!MoveFileExW(temp.c_str(), target.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
        throw std::runtime_error("Cannot replace target file (Win32=" + std::to_string(GetLastError()) + ")");
}
// Serialize a single WIC raster, refusing implicit format/depth conversions.
void encode_wic(const Image& image, const std::filesystem::path& destination,
                const std::wstring& ext, const SaveOptions& options,
                std::stop_token stop, const std::function<void(unsigned)>& progress) {
    Apartment apartment;
    auto api = factory();
    const GUID format_id = container(ext);
    if (!is_supported_wic_depth(ext, options.depth))
        throw std::invalid_argument("Selected file format cannot store the requested bit depth");
    if (ext == L".gif" && options.depth != OutputDepth::Indexed8)
        throw std::invalid_argument("GIF must use the indexed palette setting");
    if ((ext == L".jpg" || ext == L".jpeg" || ext == L".webp") && options.depth != OutputDepth::RGBA8)
        throw std::invalid_argument("Select 8-bit output for JPEG/WebP");
    if (ext == L".bmp" && options.depth != OutputDepth::RGBA8)
        throw std::invalid_argument("Select RGBA8 output for BMP");
    Com<IWICStream> stream;
    checked(api->CreateStream(stream.out()), "Create WIC output stream");
    checked(stream->InitializeFromFilename(destination.c_str(), GENERIC_WRITE), "Create image output");
    Com<IWICBitmapEncoder> encoder;
    checked(api->CreateEncoder(format_id, nullptr, encoder.out()), "Create requested codec encoder");
    checked(encoder->Initialize(stream.get(), WICBitmapEncoderNoCache), "Initialize image encoder");
    const bool indexed = options.depth == OutputDepth::Indexed8;
    const bool palette_alpha = indexed && uses_transparency(image, stop);
    Palette colors;
    Com<IWICPalette> palette;
    if (indexed) {
        colors = make_palette(options.palette_colors, palette_alpha);
        checked(api->CreatePalette(palette.out()), "Create WIC palette");
        checked(palette->InitializeCustom(colors.colors.data(), static_cast<UINT>(colors.colors.size())),
                "Assign indexed palette");
        if (ext == L".gif") checked(encoder->SetPalette(palette.get()), "Assign GIF global palette");
    }
    Com<IWICBitmapFrameEncode> frame;
    Com<IPropertyBag2> bag;
    checked(encoder->CreateNewFrame(frame.out(), bag.out()), "Create output frame");
    if (ext == L".jpg" || ext == L".jpeg" || ext == L".webp") {
        VARIANT v{}; v.vt = VT_R4; v.fltVal = static_cast<float>(options.quality) / 100.0F;
        // Optional third-party WebP encoders may not expose ImageQuality; reject unsupported options explicitly.
        encoder_property(bag.get(), const_cast<wchar_t*>(L"ImageQuality"), v);
    }
    if (ext == L".png") {
        VARIANT v{}; v.vt = VT_BOOL; v.boolVal = options.png_interlaced ? VARIANT_TRUE : VARIANT_FALSE;
        encoder_property(bag.get(), const_cast<wchar_t*>(L"InterlaceOption"), v);
    }
    if (ext == L".bmp") {
        VARIANT v{}; v.vt = VT_BOOL; v.boolVal = VARIANT_TRUE;
        encoder_property(bag.get(), const_cast<wchar_t*>(L"EnableV5Header32bppBGRA"), v);
    }
    if (ext == L".tiff" || ext == L".tif") {
        if (options.tiff != TiffCompression::Default) {
            VARIANT v{}; v.vt = VT_UI1;
            v.bVal = static_cast<BYTE>(options.tiff == TiffCompression::None ? WICTiffCompressionNone :
                     options.tiff == TiffCompression::Lzw ? WICTiffCompressionLZW : WICTiffCompressionZIP);
            encoder_property(bag.get(), const_cast<wchar_t*>(L"TiffCompressionMethod"), v);
        }
    }
    checked(frame->Initialize(bag.get()), "Initialize image frame");
    checked(frame->SetSize(static_cast<UINT>(image.width()), static_cast<UINT>(image.height())), "Set output size");
    WICPixelFormatGUID depth = indexed ? GUID_WICPixelFormat8bppIndexed :
         options.depth == OutputDepth::RGBA16 ? GUID_WICPixelFormat64bppRGBA :
         (ext == L".jpg" || ext == L".jpeg") ? GUID_WICPixelFormat24bppBGR : GUID_WICPixelFormat32bppBGRA;
    const WICPixelFormatGUID requested = depth;
    checked(frame->SetPixelFormat(&depth), "Request output pixel format");
    if (!IsEqualGUID(requested, depth))
        throw std::runtime_error("Codec rejected requested bit depth; no silent conversion performed");
    if (indexed) checked(frame->SetPalette(palette.get()), "Set indexed output palette");
    const UINT channels = indexed ? 1U : options.depth == OutputDepth::RGBA16 ? 8U :
                          (ext == L".jpg" || ext == L".jpeg") ? 3U : 4U;
    const UINT stride = bounded_uint(static_cast<std::uint64_t>(image.width()) * channels, "Output stride exceeds WIC limit");
    const int rows_per_band = static_cast<int>((std::min)(256ULL, (std::max)(1ULL, 4ULL * 1024ULL * 1024ULL / stride)));
    std::vector<BYTE> bytes(static_cast<std::size_t>(stride) * static_cast<std::size_t>(rows_per_band));
    std::vector<Pixel> source_row(static_cast<std::size_t>(image.width()));
    for (int y0 = 0; y0 < image.height(); y0 += rows_per_band) {
        cancellation(stop);
        const int h = (std::min)(rows_per_band, image.height() - y0);
        for (int y = 0; y < h; ++y) {
            image.read_row(y0 + y, 0, source_row);
            BYTE* destination_row = bytes.data() + static_cast<std::size_t>(y) * stride;
            for (int x = 0; x < image.width(); ++x) {
                const Pixel p = source_row[static_cast<std::size_t>(x)];
                BYTE* output = destination_row + static_cast<std::size_t>(x) * channels;
                if (indexed) output[0] = colors.index(p);
                else if (channels == 8U) {
                    const std::array<std::uint16_t, 4> component = {p.r, p.g, p.b, p.a};
                    for (std::size_t c = 0; c < 4U; ++c) {
                        output[c * 2U] = static_cast<BYTE>(component[c] & 255U);
                        output[c * 2U + 1U] = static_cast<BYTE>(component[c] >> 8U);
                    }
                } else {
                    // RGB-only JPEG output is explicitly flattened against opaque white.
                    const Pixel rendered = channels == 3U ? Pixel{
                        static_cast<std::uint16_t>((static_cast<std::uint64_t>(p.r) * p.a + static_cast<std::uint64_t>(65535U) * (65535U - p.a) + 32767U) / 65535U),
                        static_cast<std::uint16_t>((static_cast<std::uint64_t>(p.g) * p.a + static_cast<std::uint64_t>(65535U) * (65535U - p.a) + 32767U) / 65535U),
                        static_cast<std::uint16_t>((static_cast<std::uint64_t>(p.b) * p.a + static_cast<std::uint64_t>(65535U) * (65535U - p.a) + 32767U) / 65535U), 65535U} : p;
                    output[0] = reduce8(rendered.b); output[1] = reduce8(rendered.g); output[2] = reduce8(rendered.r);
                    if (channels == 4U) output[3] = reduce8(rendered.a);
                }
            }
        }
        checked(frame->WritePixels(static_cast<UINT>(h), stride,
                                   bounded_uint(static_cast<std::uint64_t>(stride) * h, "Output buffer too large"),
                                   bytes.data()), "Write WIC scanline band");
        if (progress) progress(static_cast<unsigned>(static_cast<std::uint64_t>(y0 + h) * 100U / static_cast<unsigned>(image.height())));
    }
    if (ext == L".gif" && palette_alpha) {
        // GIF is binary-transparent; indexed color zero is reserved for transparent samples.
        Com<IWICMetadataQueryWriter> metadata;
        checked(frame->GetMetadataQueryWriter(metadata.out()), "Get GIF frame metadata writer");
        PROPVARIANT index{};
        index.vt = VT_UI1;
        index.bVal = 0;
        checked(metadata->SetMetadataByName(L"/grctlext/TransparentColorIndex", &index), "GIF transparent index");
        PROPVARIANT transparency{};
        transparency.vt = VT_BOOL;
        transparency.boolVal = VARIANT_TRUE;
        checked(metadata->SetMetadataByName(L"/grctlext/TransparencyFlag", &transparency), "GIF transparency flag");
    }
    checked(frame->Commit(), "Commit image frame");
    checked(encoder->Commit(), "Commit image encoder");
}
// Generate a PNG-embedded ICO from one <=256-pixel raster (WIC itself has no ICO encoder).
void save_icon(const Image& image, const std::filesystem::path& target, std::stop_token stop) {
    if (image.width() > 256 || image.height() > 256)
        throw std::invalid_argument("ICO output supports images no larger than 256 x 256 pixels");
    std::filesystem::path png = target;
    png += L".bpsicon.png";
    std::filesystem::path temp = target;
    temp += L".bpswriting";
    try {
        SaveOptions options{};
        options.depth = OutputDepth::RGBA8;
        encode_wic(image, png, L".png", options, stop, {});
        std::ifstream in(png, std::ios::binary | std::ios::ate);
        if (!in) throw std::runtime_error("Cannot read ICO PNG frame");
        const auto length = in.tellg();
        if (length <= 0 || static_cast<std::uint64_t>(length) > std::numeric_limits<std::uint32_t>::max())
            throw std::runtime_error("ICO PNG frame exceeds format limits");
        std::vector<char> png_bytes(static_cast<std::size_t>(length));
        in.seekg(0);
        if (!in.read(png_bytes.data(), length)) throw std::runtime_error("Read ICO PNG payload");
        std::ofstream out(temp, std::ios::binary | std::ios::trunc);
        if (!out) throw std::runtime_error("Cannot create temporary ICO");
        const auto put16 = [&out](unsigned n) { out.put(static_cast<char>(n & 255U)); out.put(static_cast<char>((n >> 8U) & 255U)); };
        const auto put32 = [&out](std::uint32_t n) { for (unsigned i = 0; i < 4U; ++i) out.put(static_cast<char>((n >> (8U * i)) & 255U)); };
        put16(0); put16(1); put16(1);
        out.put(static_cast<char>(image.width() == 256 ? 0 : image.width()));
        out.put(static_cast<char>(image.height() == 256 ? 0 : image.height()));
        out.put(0); out.put(0); put16(1); put16(32);
        put32(static_cast<std::uint32_t>(png_bytes.size())); put32(22);
        out.write(png_bytes.data(), static_cast<std::streamsize>(png_bytes.size()));
        out.close();
        if (!out) throw std::runtime_error("ICO flush failed");
        commit_file(temp, target);
    } catch (...) {
        std::error_code ec; std::filesystem::remove(png, ec); std::filesystem::remove(temp, ec); throw;
    }
    std::error_code ec; std::filesystem::remove(png, ec);
}
} // namespace

// Return a normalized extension for caller-side codec-specific options.
std::wstring file_extension(const std::filesystem::path& filename) { return extension(filename); }

// Decode one frame as RGBA16 with a bounded scanline band and a cached preview.
Loaded load_image(const std::filesystem::path& path, std::size_t cache_mib, std::stop_token stop,
                  const std::function<void(unsigned)>& progress) {
    if (extension(path) == L".bpsr") {
        Loaded result;
        result.image = read_native(path, stop, cache_mib);
        result.preview = preview_from_image(*result.image);
        if (progress) progress(100);
        return result;
    }
    Apartment apartment;
    auto api = factory();
    Com<IWICBitmapDecoder> decoder;
    checked(api->CreateDecoderFromFilename(path.c_str(), nullptr, GENERIC_READ,
                                           WICDecodeMetadataCacheOnDemand, decoder.out()),
            "Open image; verify installed RAW/WebP decoder");
    Loaded result;
    UINT frames = 0;
    checked(decoder->GetFrameCount(&frames), "Get frame count");
    if (frames == 0) throw std::runtime_error("Image file has no image frames");
    result.frames = frames;
    Com<IWICBitmapFrameDecode> frame;
    checked(decoder->GetFrame(0, frame.out()), "Decode first frame");
    UINT w = 0, h = 0;
    checked(frame->GetSize(&w, &h), "Get image dimensions");
    if (w == 0 || h == 0 || w > max_dimension || h > max_dimension || static_cast<std::uint64_t>(w) * h > max_pixels)
        throw std::invalid_argument("Image dimensions exceed configured limits");
    Com<IWICFormatConverter> converter;
    checked(api->CreateFormatConverter(converter.out()), "Create 64-bit pixel converter");
    HRESULT conversion = converter->Initialize(frame.get(), GUID_WICPixelFormat64bppRGBA,
                                               WICBitmapDitherTypeNone, nullptr, 0.0, WICBitmapPaletteTypeCustom);
    if (FAILED(conversion)) {
        // This fallback is not silent; the GUI must report precision reduction.
        result.truncated_to_8bit = true;
        converter = Com<IWICFormatConverter>{};
        checked(api->CreateFormatConverter(converter.out()), "Create 32-bit fallback converter");
        checked(converter->Initialize(frame.get(), GUID_WICPixelFormat32bppBGRA,
                                      WICBitmapDitherTypeNone, nullptr, 0.0, WICBitmapPaletteTypeCustom),
                "Convert image to 8-bit fallback");
    }
    result.image = std::make_unique<Image>(static_cast<int>(w), static_cast<int>(h), cache_mib);
    result.preview = create_preview(static_cast<int>(w), static_cast<int>(h));
    const UINT bytes_per_pixel = result.truncated_to_8bit ? 4U : 8U;
    const UINT stride = bounded_uint(static_cast<std::uint64_t>(w) * bytes_per_pixel, "Image scanline stride overflow");
    const int band_rows = static_cast<int>((std::min)(static_cast<std::uint64_t>(tile_size),
                                      (std::max)(1ULL, 8ULL * 1024ULL * 1024ULL / stride)));
    std::vector<BYTE> raw(static_cast<std::size_t>(stride) * static_cast<std::size_t>(band_rows));
    int next_preview = 0;
    for (int ty = 0; ty < result.image->rows(); ++ty) {
        std::vector<Tile> strip(static_cast<std::size_t>(result.image->columns()), Tile(tile_count));
        std::vector<bool> occupied(static_cast<std::size_t>(result.image->columns()), false);
        const int ybegin = ty * tile_size;
        const int yend = (std::min)(static_cast<int>(h), ybegin + tile_size);
        for (int y0 = ybegin; y0 < yend; y0 += band_rows) {
            cancellation(stop);
            const int count = (std::min)(band_rows, yend - y0);
            WICRect area{0, y0, static_cast<int>(w), count};
            checked(converter->CopyPixels(&area, stride,
                                          bounded_uint(static_cast<std::uint64_t>(stride) * count, "Decode band byte count overflow"),
                                          raw.data()), "Decode WIC scanline band");
            for (int by = 0; by < count; ++by) {
                const BYTE* src = raw.data() + static_cast<std::size_t>(by) * stride;
                for (UINT x = 0; x < w; ++x) {
                    const BYTE* b = src + static_cast<std::size_t>(x) * bytes_per_pixel;
                    Pixel p{};
                    if (!result.truncated_to_8bit) {
                        const auto read16 = [b](std::size_t index) -> std::uint16_t {
                            return static_cast<std::uint16_t>(static_cast<unsigned>(b[index]) |
                                                              (static_cast<unsigned>(b[index + 1U]) << 8U));
                        };
                        p = {read16(0), read16(2), read16(4), read16(6)};
                    } else p = rgba8(b[2], b[1], b[0], b[3]);
                    const auto tx = static_cast<std::size_t>(x / tile_size);
                    strip[tx][static_cast<std::size_t>((y0 + by) % tile_size) * tile_size + (x % tile_size)] = p;
                    if (p.r != 0 || p.g != 0 || p.b != 0 || p.a != 0) occupied[tx] = true;
                }
            }
            while (next_preview < result.preview.height) {
                const int sy = (std::min)(static_cast<int>(h) - 1, static_cast<int>(
                    (static_cast<std::int64_t>(2 * next_preview + 1) * h) / (2 * static_cast<std::int64_t>(result.preview.height))));
                if (sy >= y0 + count) break;
                if (sy < y0) throw std::runtime_error("Preview decoding order failure");
                const BYTE* src = raw.data() + static_cast<std::size_t>(sy - y0) * stride;
                for (int px = 0; px < result.preview.width; ++px) {
                    const int sx = (std::min)(static_cast<int>(w) - 1, static_cast<int>(
                        (static_cast<std::int64_t>(2 * px + 1) * w) / (2 * static_cast<std::int64_t>(result.preview.width))));
                    const BYTE* b = src + static_cast<std::size_t>(sx) * bytes_per_pixel;
                    Pixel p{};
                    if (!result.truncated_to_8bit) {
                        const auto r16 = [b](std::size_t i) -> std::uint16_t {
                            return static_cast<std::uint16_t>(static_cast<unsigned>(b[i]) |
                                                              (static_cast<unsigned>(b[i + 1U]) << 8U));
                        };
                        p = {r16(0), r16(2), r16(4), r16(6)};
                    } else p = rgba8(b[2], b[1], b[0], b[3]);
                    result.preview.bgra[static_cast<std::size_t>(next_preview) * result.preview.width + static_cast<std::size_t>(px)] = preview_color(p);
                }
                ++next_preview;
            }
            if (progress) progress(static_cast<unsigned>((static_cast<std::uint64_t>(y0 + count) * 100U) / h));
        }
        for (int tx = 0; tx < result.image->columns(); ++tx)
            if (occupied[static_cast<std::size_t>(tx)])
                result.image->write_tile(tx, ty, strip[static_cast<std::size_t>(tx)]);
    }
    if (next_preview != result.preview.height) throw std::runtime_error("Decoded preview incomplete");
    return result;
}
// Commit only a successful, complete export; leave the prior destination intact on error.
void save_image(const Image& image, const std::filesystem::path& path, const SaveOptions& options,
                std::stop_token stop, const std::function<void(unsigned)>& progress) {
    if (options.quality < 1 || options.quality > 100) throw std::invalid_argument("Quality must be 1..100");
    if (options.palette_colors < 2 || options.palette_colors > 256)
        throw std::invalid_argument("Indexed palette must be 2..256 colors");
    const std::wstring ext = extension(path);
    if (ext == L".bpsr") {
        std::filesystem::path temporary = path;
        temporary += L".bpsnative";
        try { write_native(image, temporary, stop); commit_file(temporary, path); }
        catch (...) { std::error_code ec; std::filesystem::remove(temporary, ec); throw; }
        if (progress) progress(100);
        return;
    }
    if (ext == L".ico") { save_icon(image, path, stop); if (progress) progress(100); return; }
    if (ext == L".svg" || ext == L".raw")
        throw std::invalid_argument("SVG vectors and camera RAW encoding are not implemented");
    std::filesystem::path temp = path;
    temp += L".bpswriting";
    try {
        encode_wic(image, temp, ext, options, stop, progress);
        commit_file(temp, path);
    } catch (...) { std::error_code ec; std::filesystem::remove(temp, ec); throw; }
}
} // namespace bps
