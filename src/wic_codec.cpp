#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <objbase.h>
#include <ocidl.h>
#include <propidl.h>
#include <wincodec.h>

#include "wic_codec.hpp"
#include "dense_tiff.hpp"
#include "image_input.hpp"
#include "image_metadata.hpp"
#include "scientific_preview.hpp"
#include "netpbm_reader.hpp"
#include "qoi_codec.hpp"
#include "tga_codec.hpp"
#include "pat_codec.hpp"
#include "metadata_exchange.hpp"
#include "forensic.hpp"
#include "pixel_io.hpp"
#include "document.hpp"
#include "document_ops.hpp"
#include "native_gain.hpp"
#include "studio_workspace.hpp"
#include "viewport_zoom.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stop_token>
#include <cstdint>
#include <cwctype>
#include <filesystem>
#include <functional>
#include <limits>
#include <locale>
#include <sstream>
#include <memory>
#include <optional>
#include <fstream>
#include <stdexcept>
#include <system_error>
#include <string>
#include <vector>
#include <utility>

namespace cs {
namespace {

// Release a COM interface when its owning scope exits.
template <typename T>
class ComOwner {
public:
    ComOwner() = default;
    ~ComOwner() { if (pointer_) pointer_->Release(); }
    ComOwner(const ComOwner&) = delete;
    ComOwner& operator=(const ComOwner&) = delete;
    ComOwner(ComOwner&& other) noexcept : pointer_(std::exchange(other.pointer_, nullptr)) {}
    ComOwner& operator=(ComOwner&& other) noexcept {
        if (this != &other) {
            if (pointer_) pointer_->Release();
            pointer_ = std::exchange(other.pointer_, nullptr);
        }
        return *this;
    }
    [[nodiscard]] T* get() const noexcept { return pointer_; }
    // Produce a write-only interface pointer for COM creation calls.
    [[nodiscard]] T** out() noexcept { return &pointer_; }
    // Allow calling methods on an owned COM interface.
    [[nodiscard]] T* operator->() const noexcept { return pointer_; }
private:
    T* pointer_ = nullptr;
};

// Convert HRESULT errors into exceptions without throwing during cleanup.
void checked(HRESULT code, const char* operation) {
    if (FAILED(code)) throw std::runtime_error(std::string(operation) + " (HRESULT " +
                                             std::to_string(static_cast<unsigned long>(code)) + ")");
}

// Create the system-provided image codec factory on a COM-initialized thread.
ComOwner<IWICImagingFactory> create_factory() {
    ComOwner<IWICImagingFactory> factory;
    checked(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
                             IID_PPV_ARGS(factory.out())), "Create WIC factory");
    return factory;
}

// Extract a lowercase extension using standard filesystem APIs.
std::wstring extension_of(const std::wstring& path) {
    std::wstring extension = std::filesystem::path(path).extension().wstring();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](wchar_t c) { return static_cast<wchar_t>(std::towlower(c)); });
    return extension;
}

// Distinguish built-in codec policy from an explicitly discovered WIC encoder.
enum class OutputKind { Jpeg, Bmp, Tiff, Generic };
struct Format {
    GUID container{};
    OutputKind kind{};
    bool has_alpha=false;
    std::optional<GUID> encoder;
};

// Validate a literal extension; reject paths, wildcards and native project suffixes.
[[nodiscard]] bool safe_export_extension(std::wstring_view ext) noexcept {
    if (ext.size()<2U || ext.size()>17U || ext.front()!=L'.' || ext==L".cera" || ext==L".ceraink" || ext==L".pf20") return false;
    for (const wchar_t ch:ext.substr(1U)) if (!((ch>=L'a' && ch<=L'z') || (ch>=L'0' && ch<=L'9'))) return false;
    return true;
}

// A registered WIC encoder advertises a finite set of literal file extensions.
struct InstalledEncoder {GUID clsid{};GUID container{};std::vector<std::wstring> extensions;};

// Enumerate existing local encoders; never download or register external components.
[[nodiscard]] std::vector<InstalledEncoder> installed_encoders(IWICImagingFactory& factory) {
    ComOwner<IEnumUnknown> enumeration;
    checked(factory.CreateComponentEnumerator(WICEncoder,WICComponentEnumerateDefault,enumeration.out()),"Enumerate WIC encoders");
    std::vector<InstalledEncoder> encoders;
    for (unsigned attempt=0;attempt<1024U;++attempt) {
        ComOwner<IUnknown> unknown;ULONG count=0;
        const HRESULT status=enumeration->Next(1,unknown.out(),&count);
        if (status==S_FALSE) return encoders;
        checked(status,"Read WIC encoder enumeration");
        if (count!=1U || !unknown.get()) throw std::runtime_error("Invalid WIC encoder enumeration");
        ComOwner<IWICBitmapCodecInfo> info;
        if (FAILED(unknown->QueryInterface(IID_PPV_ARGS(info.out())))) continue;
        UINT length=0;
        if (FAILED(info->GetFileExtensions(0,nullptr,&length)) || !length || length>4096U) continue;
        std::wstring extensions(length,L'\0');
        if (FAILED(info->GetFileExtensions(length,extensions.data(),&length))) continue;
        const auto zero=extensions.find(L'\0');if (zero!=std::wstring::npos) extensions.resize(zero);
        InstalledEncoder encoder;
        if (FAILED(info->GetCLSID(&encoder.clsid)) || FAILED(info->GetContainerFormat(&encoder.container))) continue;
        for (std::size_t first=0;first<extensions.size();) {
            first=extensions.find_first_not_of(L",; \t\r\n",first);if (first==std::wstring::npos) break;
            const auto end=extensions.find_first_of(L",; \t\r\n",first);
            auto ext=extensions.substr(first,end==std::wstring::npos?end:end-first);
            if (ext.starts_with(L"*.")) ext.erase(0,1U);
            std::transform(ext.begin(),ext.end(),ext.begin(),
                // Normalize only the ASCII extension alphabet.
                [](wchar_t ch){return static_cast<wchar_t>(ch>=L'A' && ch<=L'Z'?ch+(L'a'-L'A'):ch);});
            if (safe_export_extension(ext)) encoder.extensions.push_back(std::move(ext));
            if (end==std::wstring::npos) break;first=end+1U;
        }
        if (!encoder.extensions.empty()) encoders.push_back(std::move(encoder));
    }
    throw std::runtime_error("WIC encoder enumeration exceeds limit");
}

// Identify portable Netpbm export families, including conventional PNM as pixmap.
[[nodiscard]] std::optional<netpbm::Output> netpbm_output(std::wstring_view ext) noexcept {
    if (ext==L".pbm") return netpbm::Output::Bitmap;
    if (ext==L".pgm") return netpbm::Output::Gray;
    if (ext==L".ppm" || ext==L".pnm") return netpbm::Output::Rgb;
    if (ext==L".pam") return netpbm::Output::Rgba;
    return std::nullopt;
}

// Match an installed encoder by an exact advertised extension, not by substring.
Format select_format(const std::wstring& ext,IWICImagingFactory& factory,const ImageExportOptions& options) {
    if (ext==L".jpg" || ext==L".jpeg" || ext==L".jpe" || ext==L".jfif") return {GUID_ContainerFormatJpeg,OutputKind::Jpeg,false,{}};
    if (ext==L".bmp" || ext==L".dib") return {GUID_ContainerFormatBmp,OutputKind::Bmp,options.bmp_transparency,{}};
    if (ext==L".tif" || ext==L".tiff") return {GUID_ContainerFormatTiff,OutputKind::Tiff,true,{}};
    if (!safe_export_extension(ext)) throw std::invalid_argument("Invalid export file extension");
    for (const auto& encoder:installed_encoders(factory))
        if (std::find(encoder.extensions.begin(),encoder.extensions.end(),ext)!=encoder.extensions.end())
            return {encoder.container,OutputKind::Generic,options.generic_alpha,encoder.clsid};
    throw std::invalid_argument("No installed WIC encoder advertises this export file extension");
}

// Export XMP with compatible ASCII mirrors in the same frame.
void write_tiff_text(IWICBitmapFrameEncode& frame,const ExportMetadata& metadata) {
    if (!metadata.has_text()) return;
    auto packet=jpeg_xmp_packet(metadata);
    constexpr std::array<unsigned,5> tags{269U,315U,270U,33432U,305U};
    ComOwner<IWICMetadataQueryWriter> writer;
    checked(frame.GetMetadataQueryWriter(writer.out()),"Get TIFF metadata writer");
    // Store UTF-8 in XMP and mirror representable fields in legacy ASCII tags.
    PROPVARIANT xmp{};xmp.vt=VT_VECTOR|VT_UI1;
    xmp.caub.cElems=static_cast<ULONG>(packet.size());
    xmp.caub.pElems=reinterpret_cast<BYTE*>(packet.data());
    checked(writer->SetMetadataByName(L"/ifd/{ushort=700}",&xmp),"Write TIFF XMP packet");
    for (std::size_t i=0;i<tags.size();++i) if (!metadata.text[i].empty()) {
        // Never reinterpret UTF-8 bytes as a local Windows code page.
        if (std::any_of(metadata.text[i].begin(),metadata.text[i].end(),[](unsigned char c){return c>127U;})) continue;
        const auto query=L"/ifd/{ushort="+std::to_wstring(tags[i])+L"}";
        PROPVARIANT value{};value.vt=VT_LPSTR;value.pszVal=const_cast<char*>(metadata.text[i].c_str());
        checked(writer->SetMetadataByName(query.c_str(),&value),"Write TIFF text metadata");
    }
}

// Set an encoder property only when it applies to the chosen format.
void set_encoder_option(IPropertyBag2& bag, const wchar_t* name, VARIANT value) {
    PROPBAG2 property{};
    property.pstrName = const_cast<wchar_t*>(name);
    checked(bag.Write(1, &property, &value), "Configure image encoder");
}

// Normalize an output path for extended-length Windows file operations.
[[nodiscard]] std::wstring native_output_path(const std::wstring& path) {
    if (path.empty()) throw std::invalid_argument("Image output path cannot be empty");
    if (path.compare(0, 4, L"\\\\?\\") == 0) return path;
    const DWORD required = GetFullPathNameW(path.c_str(), 0U, nullptr, nullptr);
    if (required == 0U)
        throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                "Resolve image output path");
    std::wstring full(required, L'\0');
    const DWORD length = GetFullPathNameW(path.c_str(), required, full.data(), nullptr);
    if (length == 0U)
        throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                "Resolve image output path");
    if (length >= required)
        throw std::runtime_error("Output path grew while resolving its absolute name");
    full.resize(length);
    if (full.compare(0, 2, L"\\\\") == 0)
        return L"\\\\?\\UNC\\" + full.substr(2U);
    if (full.size() < 3U || full[1] != L':' || full[2] != L'\\')
        throw std::invalid_argument("Image output path is not an absolute file path");
    return L"\\\\?\\" + full;
}

// Atomically reserve a short, unpredictable file in the output directory.
[[nodiscard]] std::wstring reserve_output_neighbor(const std::wstring& native_target,const wchar_t* suffix=L".tmp") {
    const auto directory = std::filesystem::path(native_target).parent_path();
    constexpr wchar_t hexadecimal[] = L"0123456789abcdef";
    for (unsigned attempt = 0U; attempt < 16U; ++attempt) {
        GUID random{};
        checked(CoCreateGuid(&random), "Generate temporary output name");
        const auto* raw = reinterpret_cast<const unsigned char*>(&random);
        std::wstring name = L"~ce";
        name.reserve(23U);
        for (std::size_t i = 0; i < 8U; ++i) {
            name.push_back(hexadecimal[raw[i] >> 4U]);
            name.push_back(hexadecimal[raw[i] & 15U]);
        }
        name += suffix;
        const std::wstring candidate = (directory / name).wstring();
        const HANDLE handle = CreateFileW(candidate.c_str(), GENERIC_WRITE, 0U, nullptr,
                                          CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (handle != INVALID_HANDLE_VALUE) {
            CloseHandle(handle);
            return candidate;
        }
        const DWORD error = GetLastError();
        if (error != ERROR_FILE_EXISTS && error != ERROR_ALREADY_EXISTS)
            throw std::system_error(static_cast<int>(error), std::system_category(),
                                    "Cannot reserve temporary image output in destination directory");
    }
    throw std::runtime_error("Cannot reserve a unique temporary image output name");
}

// Delete an unfinished staging file on every return or exception path.
class TemporaryOutput {
public:
    explicit TemporaryOutput(const std::wstring& target,const wchar_t* suffix=L".tmp") : path_(reserve_output_neighbor(target,suffix)) {}
    ~TemporaryOutput() noexcept { if (!path_.empty()) DeleteFileW(path_.c_str()); }
    TemporaryOutput(const TemporaryOutput&) = delete;
    TemporaryOutput& operator=(const TemporaryOutput&) = delete;
    [[nodiscard]] const std::wstring& path() const noexcept { return path_; }
private:
    std::wstring path_;
};

} // namespace

// Expose the true local encoder extension catalogue and the portable native encoders.
std::vector<std::wstring> available_export_extensions() {
    std::vector<std::wstring> result{L".png",L".jpg",L".jpeg",L".bmp",L".tif",L".tiff",L".gif",L".ico",L".pbm",L".pgm",L".ppm",L".pnm",L".pam",L".qoi",L".tga",L".pat"};
    const auto factory=create_factory();
    for (const auto& encoder:installed_encoders(*factory.get())) for (const auto& ext:encoder.extensions)
        if (std::find(result.begin(),result.end(),ext)==result.end()) result.push_back(ext);
    return result;
}

// Read managed PNG, TGA or JPEG/TIFF IFD text without modifying the source.
ExportMetadata read_image_export_metadata(const std::wstring& path,unsigned index) {
    const auto kind=probe_image_file(std::filesystem::path(path));
    if (kind==ImageInputKind::Png) return read_png_export_metadata(path);
    if (kind==ImageInputKind::Jpeg) {
        std::ifstream input(std::filesystem::path(path),std::ios::binary);
        if (const auto fields=studio_jpeg_text(input)) return *fields;
    }
    if (kind==ImageInputKind::Tga) {
        std::ifstream input(std::filesystem::path(path),std::ios::binary);
        if (!input) throw std::runtime_error("Cannot open TGA metadata source");
        return tga::read_metadata(input);
    }
    if (kind==ImageInputKind::Pat) {
        std::ifstream input(std::filesystem::path(path),std::ios::binary);
        if (!input) throw std::runtime_error("Cannot open PAT metadata source");
        return pat::read_metadata(input);
    }
    if (kind!=ImageInputKind::Jpeg && kind!=ImageInputKind::Tiff) throw std::invalid_argument("Source text import supports PNG, TGA, PAT and JPEG/TIFF IFD fields only");
    const auto factory=create_factory();ComOwner<IWICBitmapDecoder> decoder;
    checked(factory->CreateDecoderFromFilename(path.c_str(),nullptr,GENERIC_READ,WICDecodeMetadataCacheOnDemand,decoder.out()),"Read source metadata");
    ComOwner<IWICBitmapFrameDecode> frame;checked(decoder->GetFrame(index,frame.out()),"Read source metadata frame");
    ComOwner<IWICMetadataQueryReader> reader;checked(frame->GetMetadataQueryReader(reader.out()),"Read source metadata fields");
    if (kind==ImageInputKind::Tiff) {
        // Release the reader's allocation on every exit path.
        struct Packet {
            PROPVARIANT value{};
            // WIC owns the storage until the variant is cleared.
            ~Packet() {PropVariantClear(&value);}
        } packet;
        auto& v=packet.value;
        if (SUCCEEDED(reader->GetMetadataByName(L"/ifd/{ushort=700}",&v)) &&
            v.vt==(VT_VECTOR|VT_UI1) && v.caub.pElems && v.caub.cElems<=512U*1024U) {
            try {return studio_xmp({reinterpret_cast<const char*>(v.caub.pElems),v.caub.cElems});}
            catch (const std::invalid_argument&) {} // Foreign packet: use IFD fields.
            catch (const std::length_error&) {} // Outside the managed field limits.
        }
    }
    ExportMetadata result;result.edit=true;
    constexpr std::array<unsigned,5> tags{269U,315U,270U,33432U,305U};
    for (std::size_t i=0;i<tags.size();++i) {
        const auto query=std::wstring(kind==ImageInputKind::Jpeg?L"/app1/ifd/{ushort=":L"/ifd/{ushort=")+std::to_wstring(tags[i])+L"}";
        // Clear WIC-owned metadata storage even when text conversion fails.
        struct Value {PROPVARIANT data{};~Value(){PropVariantClear(&data);}} value;
        const HRESULT status=reader->GetMetadataByName(query.c_str(),&value.data);
        if (status==WINCODEC_ERR_PROPERTYNOTFOUND || status==WINCODEC_ERR_UNSUPPORTEDOPERATION) continue;
        checked(status,"Read IFD text field");
        if (value.data.vt!=VT_LPSTR || !value.data.pszVal) continue;
        std::size_t n=0;while (n<=ExportMetadata::field_limit && value.data.pszVal[n]) ++n;
        if (n>ExportMetadata::field_limit) throw std::invalid_argument("Source IFD text exceeds import limit");
        const std::string text(value.data.pszVal,n);
        // IFD strings are nominally ASCII; preserve Latin-1 legacy bytes as a visible approximation.
        result.text[i]=latin1_utf8(text);
    }
    result.validate();return result;
}

namespace {
// Convert a bounded validated UTF-8 report without relying on the system code page.
[[nodiscard]] std::wstring metadata_wide(std::string_view text){
    if(text.empty())return {};
    if(text.size()>4U*1024U*1024U)throw std::length_error("Metadata text exceeds budget");
    const int n=MultiByteToWideChar(CP_UTF8,MB_ERR_INVALID_CHARS,text.data(),static_cast<int>(text.size()),nullptr,0);
    if(n<=0)throw std::invalid_argument("Invalid metadata UTF-8");
    std::wstring result(static_cast<std::size_t>(n),L'\0');
    if(MultiByteToWideChar(CP_UTF8,MB_ERR_INVALID_CHARS,text.data(),static_cast<int>(text.size()),result.data(),n)!=n)throw std::runtime_error("Metadata text conversion failed");
    return result;
}
// Format a GUID using its documented canonical Windows string representation.
[[nodiscard]] std::wstring metadata_guid(const GUID& guid){
    std::array<wchar_t,39> text{};if(!StringFromGUID2(guid,text.data(),static_cast<int>(text.size())))throw std::runtime_error("Cannot format metadata GUID");
    return std::wstring(text.data());
}
// Limit individual values and escape control characters unsuitable for text display.
[[nodiscard]] std::wstring metadata_text(const wchar_t* text,std::size_t length){
    if(!text)return L"(null)";
    constexpr std::size_t limit=16384U;
    const auto n=std::min(length,limit);std::wstring result(text,n);
    for(auto& c:result)if(c<L' '&&c!=L'\t'&&c!=L'\r'&&c!=L'\n')c=L'?';
    if(n<length)result+=L" [value truncated]";
    return result;
}
// Read no more than the per-value budget from an allocated, terminated COM string.
template<class Char> [[nodiscard]] std::size_t metadata_length(const Char* text){
    if(!text)return 0;
    std::size_t n=0;while(n<=16384U&&text[n]!=Char{})++n;return n;
}
// Describe supported PROPVARIANT scalar types; do not pretend opaque payloads are text.
[[nodiscard]] std::wstring metadata_value(const PROPVARIANT& v){
    switch(v.vt){
        case VT_EMPTY:return L"(empty)";
        case VT_NULL:return L"(null)";
        case VT_I1:return std::to_wstring(static_cast<int>(v.cVal));
        case VT_UI1:return std::to_wstring(static_cast<unsigned>(v.bVal));
        case VT_I2:return std::to_wstring(v.iVal);
        case VT_UI2:return std::to_wstring(v.uiVal);
        case VT_I4:return std::to_wstring(v.lVal);
        case VT_UI4:return std::to_wstring(v.ulVal);
        case VT_I8:return std::to_wstring(v.hVal.QuadPart);
        case VT_UI8:return std::to_wstring(v.uhVal.QuadPart);
        case VT_R4:case VT_R8:{
            // Preserve sufficient significant digits for binary64 round trips.
            std::wostringstream out;out.imbue(std::locale::classic());out.precision(std::numeric_limits<double>::max_digits10);
            out<<(v.vt==VT_R4?static_cast<double>(v.fltVal):v.dblVal);return out.str();
        }
        case VT_BOOL:return v.boolVal==VARIANT_FALSE?L"false":L"true";
        case VT_LPWSTR:return metadata_text(v.pwszVal,metadata_length(v.pwszVal));
        case VT_BSTR:return metadata_text(v.bstrVal,metadata_length(v.bstrVal));
        case VT_LPSTR:{
            if(!v.pszVal)return L"(null)";
            const auto length=metadata_length(v.pszVal);const auto n=std::min<std::size_t>(16384U,length);
            // Metadata code pages are format-dependent; UTF-8 is preferred, Latin-1 is explicitly labelled otherwise.
            const std::string text(v.pszVal,n);const bool utf8=valid_utf8(text);
            auto wide=metadata_wide(utf8?text:latin1_utf8(text));
            auto result=metadata_text(wide.data(),wide.size());if(!utf8)result+=L" [Latin-1 display]";
            if(length>n)result+=L" [value truncated]";
            return result;
        }
        case VT_CLSID:return v.puuid?metadata_guid(*v.puuid):L"(null GUID)";
        case VT_FILETIME:{
            SYSTEMTIME t{};if(!FileTimeToSystemTime(&v.filetime,&t))return L"(invalid FILETIME)";
            return std::to_wstring(t.wYear)+L"-"+std::to_wstring(t.wMonth)+L"-"+std::to_wstring(t.wDay)+L" "+std::to_wstring(t.wHour)+L":"+std::to_wstring(t.wMinute)+L":"+std::to_wstring(t.wSecond)+L" UTC";
        }
        case VT_BLOB:return std::to_wstring(v.blob.cbSize)+L" bytes (binary payload not expanded)";
        case VT_VECTOR|VT_UI1:return std::to_wstring(v.caub.cElems)+L" bytes (binary payload not expanded)";
        default:return L"(value type "+std::to_wstring(v.vt)+L" not expanded)";
    }
}
// Bound enumeration count, recursion and rendered output independently of file dimensions.
class MetadataListing {
    std::wstring report_;unsigned items_{};bool truncated_{};
    static constexpr std::size_t limit=4U*1024U*1024U;
public:
    // Append a line or retain a visible report-budget marker.
    void add(std::wstring_view line){
        if(truncated_)return;
        if(line.size()+1U>limit-128U-report_.size()){
            report_+=L"\n[Metadata report limit reached; remaining entries not displayed.]\n";truncated_=true;return;
        }
        report_.append(line);report_+=L'\n';
    }
    // Walk nested reader objects without assuming every codec exposes the same schema.
    void scan(IWICMetadataQueryReader& reader,std::wstring prefix,unsigned depth){
        if(depth>=8U){add(prefix+L" [nested metadata depth limit]");return;}
        ComOwner<IEnumString> entries;const HRESULT status=reader.GetEnumerator(entries.out());
        if(FAILED(status)){add(prefix+L" [metadata enumeration unavailable; HRESULT "+std::to_wstring(static_cast<unsigned long>(status))+L"]");return;}
        if(!entries.get()){add(prefix+L" [no metadata enumerator]");return;}
        while(!truncated_){
            // Free the query name and its result on every exit path.
            struct Query {LPOLESTR name{};~Query(){CoTaskMemFree(name);}} query;
            ULONG fetched=0;const HRESULT next=entries->Next(1,&query.name,&fetched);
            if(next==S_FALSE)return;
            if(FAILED(next)||fetched!=1U||!query.name){add(prefix+L" [metadata enumeration incomplete]");return;}
            if(items_>=8192U){add(L"[Metadata entry limit reached; remaining entries not displayed.]");truncated_=true;return;}++items_;
            const auto len=metadata_length(query.name);
            if(len>16384U){add(prefix+L" [oversized metadata query omitted]");continue;}
            const auto key=prefix+std::wstring(query.name,len);
            struct Value {PROPVARIANT data{};~Value(){PropVariantClear(&data);}} value;
            const HRESULT read=reader.GetMetadataByName(query.name,&value.data);
            if(FAILED(read)){add(key+L" = [read failed; HRESULT "+std::to_wstring(static_cast<unsigned long>(read))+L"]");continue;}
            if(value.data.vt==VT_UNKNOWN&&value.data.punkVal){
                ComOwner<IWICMetadataQueryReader> child;
                if(SUCCEEDED(value.data.punkVal->QueryInterface(IID_PPV_ARGS(child.out())))&&child.get())scan(*child.get(),key+L"/",depth+1U);
                else add(key+L" = [opaque metadata object]");
            }else add(key+L" = "+metadata_value(value.data));
        }
    }
    // Transfer the finished bounded listing to its read-only viewer.
    [[nodiscard]] std::wstring finish(){return std::move(report_);}
};
} // namespace

// Inspect portable headers first, then metadata advertised by the installed WIC decoder.
std::wstring read_image_metadata_report(const std::wstring& path){
    const auto native=native_image_metadata(std::filesystem::path(path));
    std::wstring heading=L"Source file: "+path+L"\nFile size: "+std::to_wstring(std::filesystem::file_size(std::filesystem::path(path)))+L" bytes\nRead-only source inspection; not the edited document.\n\n";
    if(native)return heading+metadata_wide(*native);
    const auto factory=create_factory();ComOwner<IWICBitmapDecoder> decoder;
    checked(factory->CreateDecoderFromFilename(path.c_str(),nullptr,GENERIC_READ,WICDecodeMetadataCacheOnDemand,decoder.out()),"Open source metadata; installed decoder required");
    MetadataListing listing;listing.add(L"Installed WIC decoder metadata (only fields and types exposed by the codec).");
    GUID format{};checked(decoder->GetContainerFormat(&format),"Read image container format");listing.add(L"Container GUID: "+metadata_guid(format));
    UINT frames=0;checked(decoder->GetFrameCount(&frames),"Read metadata frame count");listing.add(L"Frames: "+std::to_wstring(frames));
    ComOwner<IWICMetadataQueryReader> container;
    if(SUCCEEDED(decoder->GetMetadataQueryReader(container.out()))&&container.get())listing.scan(*container.get(),L"Container ",0U);
    for(UINT i=0;i<std::min<UINT>(frames,64U);++i){
        ComOwner<IWICBitmapFrameDecode> frame;checked(decoder->GetFrame(i,frame.out()),"Read metadata frame");
        UINT w=0,h=0;checked(frame->GetSize(&w,&h),"Read metadata dimensions");listing.add(L"\nFrame "+std::to_wstring(i+1U)+L": "+std::to_wstring(w)+L" x "+std::to_wstring(h));
        WICPixelFormatGUID pixel{};checked(frame->GetPixelFormat(&pixel),"Read metadata pixel format");listing.add(L"Pixel format GUID: "+metadata_guid(pixel));
        ComOwner<IWICComponentInfo> component;ComOwner<IWICPixelFormatInfo> info;
        if(SUCCEEDED(factory->CreateComponentInfo(pixel,component.out()))&&component.get()&&SUCCEEDED(component->QueryInterface(IID_PPV_ARGS(info.out())))&&info.get()){
            UINT bits=0,channels=0;if(SUCCEEDED(info->GetBitsPerPixel(&bits)))listing.add(L"Bits per pixel: "+std::to_wstring(bits));
            if(SUCCEEDED(info->GetChannelCount(&channels)))listing.add(L"Channels: "+std::to_wstring(channels));
        }
        double x=0,y=0;if(SUCCEEDED(frame->GetResolution(&x,&y)))listing.add(L"Decoder DPI: "+std::to_wstring(x)+L" x "+std::to_wstring(y));
        UINT colors=0;if(SUCCEEDED(frame->GetColorContexts(0,nullptr,&colors)))listing.add(L"Reported color contexts: "+std::to_wstring(colors));
        ComOwner<IWICMetadataQueryReader> reader;
        if(SUCCEEDED(frame->GetMetadataQueryReader(reader.out()))&&reader.get())listing.scan(*reader.get(),L"Frame ",0U);
        else listing.add(L"Frame metadata query reader unavailable.");
    }
    if(frames>64U)listing.add(L"[Only the first 64 frames are inspected.]");
    listing.add(L"Metadata values are not interpreted as WCS, ICC transforms, or validated EXIF semantics.");
    return heading+listing.finish();
}

// Reuse a single WIC context with bounded profile storage.
static std::vector<unsigned char> frame_profile(IWICImagingFactory* factory,IWICBitmapFrameDecode* frame) {
    UINT contexts=0;const HRESULT status=frame->GetColorContexts(0,nullptr,&contexts);
    if (FAILED(status) && status!=WINCODEC_ERR_UNSUPPORTEDOPERATION && status!=WINCODEC_ERR_PROPERTYNOTFOUND) checked(status,"Read color context count");
    if (contexts>1) throw std::invalid_argument("Multiple source color contexts require explicit selection");
    std::vector<unsigned char> profile;
    if (contexts==1) {
        ComOwner<IWICColorContext> context;checked(factory->CreateColorContext(context.out()),"Create color context");
        IWICColorContext* ptr=context.get();UINT actual=0;
        checked(frame->GetColorContexts(1,&ptr,&actual),"Read color context");
        if (actual!=1 || ptr!=context.get()) throw std::runtime_error("Unexpected WIC color context result");
        WICColorContextType type{};checked(context->GetType(&type),"Read color context type");
        if (type!=WICColorContextProfile) throw std::invalid_argument("Unsupported native color context");
        UINT bytes=0;checked(context->GetProfileBytes(0,nullptr,&bytes),"Read ICC size");
        if (!bytes || bytes>ink::profile_limit) throw std::invalid_argument("Invalid ICC profile size");
        profile.resize(bytes);checked(context->GetProfileBytes(bytes,profile.data(),&actual),"Read ICC bytes");
        if (actual!=bytes) throw std::runtime_error("ICC size changed during read");
    }
    return profile;
}

// Open a decoder on demand and reject empty containers.
static unsigned open_frames(IWICImagingFactory* factory,const std::wstring& path,ComOwner<IWICBitmapDecoder>& decoder) {
    checked(factory->CreateDecoderFromFilename(path.c_str(),nullptr,GENERIC_READ,WICDecodeMetadataCacheOnDemand,decoder.out()),"Open WIC frames");
    UINT count=0;checked(decoder->GetFrameCount(&count),"Read frame count");
    if (!count) throw std::invalid_argument("No decodable frames");
    return count;
}

// Do not allocate a bitmap just to populate the frame selector.
unsigned wic_frame_count(const std::wstring& path) {
    const auto factory=create_factory();ComOwner<IWICBitmapDecoder> decoder;
    return open_frames(factory.get(),path,decoder);
}

// Match decoder layouts explicitly. Packed BGR, premultiplied and indexed input are rejected.
void extract_native_frame(const std::wstring& path,unsigned index,const std::filesystem::path& target,
                          std::stop_token stop,const std::function<void(unsigned)>& progress,
                          Document& mask,unsigned gain,const ExportMetadata& fields) {
    bps::bigtiff::detail::cancel(stop);
    const auto factory=create_factory();ComOwner<IWICBitmapDecoder> decoder;
    if (index>=open_frames(factory.get(),path,decoder)) throw std::out_of_range("Frame no longer available");
    ComOwner<IWICBitmapFrameDecode> frame;
    checked(decoder->GetFrame(index,frame.out()),"Read selected native frame");
    WICPixelFormatGUID fmt{};checked(frame->GetPixelFormat(&fmt),"Read native format");
    dense::Layout l{};checked(frame->GetSize(&l.width,&l.height),"Read native dimensions");
    if (IsEqualGUID(fmt,GUID_WICPixelFormat48bppRGB)) l.bits=16;
    else if (IsEqualGUID(fmt,GUID_WICPixelFormat64bppRGBA)) {l.bits=16;l.alpha=true;}
    else if (IsEqualGUID(fmt,GUID_WICPixelFormat96bppRGBFloat)) {l.bits=32;l.floating=true;}
    else if (IsEqualGUID(fmt,GUID_WICPixelFormat128bppRGBAFloat)) {l.bits=32;l.floating=true;l.alpha=true;}
    else if (IsEqualGUID(fmt,GUID_WICPixelFormat32bppCMYK)) {l.bits=8;l.ink=true;}
    else if (IsEqualGUID(fmt,GUID_WICPixelFormat40bppCMYKAlpha)) {l.bits=8;l.ink=true;l.alpha=true;}
    else if (IsEqualGUID(fmt,GUID_WICPixelFormat64bppCMYK)) {l.bits=16;l.ink=true;}
    else if (IsEqualGUID(fmt,GUID_WICPixelFormat80bppCMYKAlpha)) {l.bits=16;l.ink=true;l.alpha=true;}
    else throw std::invalid_argument("Decoder must supply straight RGB(A)16, RGB(A) float32 or CMYK(A)8/16");
    const auto icc=frame_profile(factory.get(),frame.get());
    const auto ext=target.extension().wstring();
    const bool big=!lstrcmpiW(ext.c_str(),L".btf");
    if (!big && lstrcmpiW(ext.c_str(),L".tif") && lstrcmpiW(ext.c_str(),L".tiff"))
        throw std::invalid_argument("Choose a .tif, .tiff or .btf destination");
    if (std::filesystem::exists(target)) throw std::invalid_argument("Choose a new target");
    bps::bigtiff::detail::Staging stage(target);
    std::ofstream out(stage.path(),std::ios::binary);
    const auto packet=jpeg_xmp_packet(fields);
    // WIC returns little-endian decoder samples on the supported Windows x64 target.
    dense::write(out,l,big,icc,[&](unsigned y,unsigned n,unsigned pitch,std::span<unsigned char> data) {
        const WICRect rect{0,static_cast<int>(y),static_cast<int>(l.width),static_cast<int>(n)};
        checked(frame->CopyPixels(&rect,pitch,static_cast<UINT>(data.size()),data.data()),"Copy native WIC strip");
        if (gain!=100U) dense::apply_gain(mask,l,y,n,data,gain,stop);
        if (progress) progress((y+n)*100U/l.height);
    },stop,packet);
    out.close();if (!out) throw std::runtime_error("Cannot flush extracted frame");
    bps::bigtiff::detail::cancel(stop);std::filesystem::create_hard_link(stage.path(),target);
}

// Read a compressed frame in monotonically increasing scanline bands, never revisiting a decoder region.
LoadedImage load_image_with_preview(const std::wstring& path, std::size_t cache_bytes,
                                    std::stop_token stop, const std::function<void(unsigned)>& progress,int max_side,std::optional<std::uint64_t> source_plane) {
    if (cache_bytes < sizeof(Tile) || max_side<1 || max_side>max_dimension)
        throw std::invalid_argument("Invalid image import resource limit");
    if (stop.stop_requested()) throw std::runtime_error("Image import cancelled");
    ImageInputKind kind;
    {
        std::ifstream stream(std::filesystem::path(path),std::ios::binary);
        if (!stream) throw std::runtime_error("Cannot open image input file");
        kind=probe_image_input(stream,legacy_tga_suffix(std::filesystem::path(path)),fits_gzip_suffix(std::filesystem::path(path)),npz_suffix(std::filesystem::path(path)));
        // Recognized portable formats remain strict; never mask parser failures with WIC.
        if (selectable_scientific_planes(kind) || kind==ImageInputKind::Scientific) {
            stream.close();return bps::science::read_scientific_preview(std::filesystem::path(path),cache_bytes,stop,progress,max_side,source_plane);
        }
        if (source_plane && !wic_container(kind)) throw std::invalid_argument("Frame selection requires a WIC container");
        if (kind==ImageInputKind::Png) return read_png_stream(stream,cache_bytes,stop,progress,max_side);
        if (kind==ImageInputKind::Netpbm) return netpbm::read(stream,cache_bytes,stop,progress,max_side);
        if (kind==ImageInputKind::Qoi) return qoi::read(stream,cache_bytes,stop,progress,max_side);
        if (kind==ImageInputKind::Tga) return tga::read(stream,cache_bytes,stop,progress,max_side);
        if (kind==ImageInputKind::Pat) return pat::read(stream,cache_bytes,stop,progress,max_side);
        if (kind==ImageInputKind::Project || kind==ImageInputKind::InkProject)
            throw std::invalid_argument("Open the native project in its document workspace, not as a raster");
    }
    const auto factory=create_factory();
    ComOwner<IWICStream> stream;
    checked(factory->CreateStream(stream.out()),"Create WIC input stream");
    checked(stream->InitializeFromFilename(path.c_str(),GENERIC_READ),"Open WIC input stream");
    ComOwner<IWICBitmapDecoder> decoder;
    // WIC discovers installed decoders using content patterns, including optional codecs.
    checked(factory->CreateDecoderFromStream(stream.get(),nullptr,WICDecodeMetadataCacheOnDemand,decoder.out()),
        kind==ImageInputKind::Webp?"Decode WebP; verify the file and installed Windows WebP Image Extension":
            "Decode image; verify the file and installed WIC decoder");
    UINT frames=0;
    checked(decoder->GetFrameCount(&frames),"Read image frame count");
    if (!frames) throw std::invalid_argument("Image contains no frames");
    ComOwner<IWICBitmapFrameDecode> frame;
    const auto index=source_plane.value_or(0);
    if (index>=frames) throw std::out_of_range("Selected frame no longer exists");
    checked(decoder->GetFrame(static_cast<UINT>(index), frame.out()), "Read selected image frame");
    UINT width = 0, height = 0;
    checked(frame->GetSize(&width, &height), "Read image dimensions");
    bool precision_reduced = false;
    WICPixelFormatGUID source_format{};
    checked(frame->GetPixelFormat(&source_format), "Read input pixel format");
    ComOwner<IWICComponentInfo> component_info;
    checked(factory->CreateComponentInfo(source_format, component_info.out()), "Inspect source pixel format");
    ComOwner<IWICPixelFormatInfo> pixel_info;
    checked(component_info->QueryInterface(IID_PPV_ARGS(pixel_info.out())), "Inspect input channel depth");
    UINT bits = 0, channels = 0;
    checked(pixel_info->GetBitsPerPixel(&bits), "Read source bit depth");
    checked(pixel_info->GetChannelCount(&channels), "Read source channel count");
    precision_reduced = channels != 0U && bits / channels > 8U;

    if (width == 0 || height == 0 || width > static_cast<UINT>(max_side) ||
        height > static_cast<UINT>(max_side)) {
        throw std::invalid_argument("Image dimensions exceed the supported range");
    }
    ComOwner<IWICFormatConverter> converter;
    checked(factory->CreateFormatConverter(converter.out()), "Create pixel converter");
    checked(converter->Initialize(frame.get(), GUID_WICPixelFormat32bppBGRA, WICBitmapDitherTypeNone,
                                  nullptr, 0.0, WICBitmapPaletteTypeCustom), "Convert pixels to BGRA");
    auto raster = std::make_unique<TiledImage>(static_cast<int>(width), static_cast<int>(height));
    raster->set_cache_byte_limit(cache_bytes);
    constexpr std::size_t preview_side = 2048U;
    const double shrink = (std::min)(1.0, static_cast<double>(preview_side) /
                                           static_cast<double>((std::max)(width, height)));
    ImagePreview preview;
    preview.width = (std::max)(1, static_cast<int>(std::lround(static_cast<double>(width) * shrink)));
    preview.height = (std::max)(1, static_cast<int>(std::lround(static_cast<double>(height) * shrink)));
    preview.pixels.resize(static_cast<std::size_t>(preview.width) * static_cast<std::size_t>(preview.height));
    constexpr std::size_t decode_budget = 8ULL * 1024ULL * 1024ULL;
    const auto pitch = static_cast<std::size_t>(width) * 4U;
    const int rows_per_band = static_cast<int>((std::clamp)(decode_budget / pitch, std::size_t{1},
                                                           static_cast<std::size_t>(tile_side)));
    std::vector<BYTE> bytes(pitch * static_cast<std::size_t>(rows_per_band));
    const int tile_columns = raster->tile_columns();
    AreaOverview overview(raster->width(),raster->height(),preview.width,preview.height,preview.pixels);
    for (int ty = 0; ty < raster->tile_rows(); ++ty) {
        if (stop.stop_requested()) throw std::runtime_error("Image import cancelled");
        const int first_y = ty * tile_side;
        const int last_y = (std::min)(raster->height(), first_y + tile_side);
        // Only one image-height tile strip is staged; no full-resolution image allocation.
        std::vector<Tile> strip(static_cast<std::size_t>(tile_columns));
        std::vector<unsigned char> occupied(static_cast<std::size_t>(tile_columns), 0);
        for (int band_y = first_y; band_y < last_y; band_y += rows_per_band) {
            if (stop.stop_requested()) throw std::runtime_error("Image import cancelled");
            const int count = (std::min)(rows_per_band, last_y - band_y);
            WICRect rect{0, band_y, static_cast<int>(width), count};
            checked(converter->CopyPixels(&rect, static_cast<UINT>(pitch),
                                          static_cast<UINT>(pitch * static_cast<std::size_t>(count)), bytes.data()),
                    "Decode scanline band");
            for (int by = 0; by < count; ++by) {
                const BYTE* source_row = bytes.data() + static_cast<std::size_t>(by) * pitch;
                for (int tx = 0; tx < tile_columns; ++tx) {
                    const int start_x = tx * tile_side;
                    const int columns = (std::min)(tile_side, raster->width() - start_x);
                    Pixel* destination = strip[static_cast<std::size_t>(tx)].data() +
                                         static_cast<std::size_t>((band_y + by) % tile_side) * tile_side;
                    for (int x = 0; x < columns; ++x) {
                        const Pixel pixel = from_bgra(source_row + (static_cast<std::size_t>(start_x + x) * 4U));
                        destination[x] = pixel;
                        occupied[static_cast<std::size_t>(tx)] |= static_cast<unsigned char>(pixel != 0);
                    }
                }
            }
            for (int by=0;by<count;++by) {
                const int y=band_y+by;
                if (stop.stop_requested()) throw std::runtime_error("Image preview cancelled");
                // Integrate the decoded ARGB values without decoding the scanline twice.
                overview.push_row(y,[&strip,y](int x) noexcept {
                    return strip[static_cast<std::size_t>(x/tile_side)][
                        static_cast<std::size_t>(y%tile_side)*tile_side+static_cast<std::size_t>(x%tile_side)];
                });
            }
            if (progress) progress(static_cast<unsigned>(
                static_cast<std::uint64_t>(band_y + count) * 100ULL / height));
        }
        for (int tx = 0; tx < tile_columns; ++tx) {
            if (occupied[static_cast<std::size_t>(tx)] != 0)
                raster->write_tile(tx, ty, strip[static_cast<std::size_t>(tx)]);
        }
    }
    overview.finish();
    return {std::move(raster), std::move(preview), precision_reduced, frames};
}

// Preserve the simple import API for adding images as raster layers.
std::unique_ptr<TiledImage> load_image(const std::wstring& path) {
    auto loaded = load_image_with_preview(path, 128U * bytes_per_mib);
    return std::move(loaded.image);
}

// Keep the existing texture file/side budgets while accepting every supported raster decoder.
VectorTexturePtr load_image_texture(const std::wstring& path) {
    if (std::filesystem::file_size(std::filesystem::path(path))>16U*bytes_per_mib)
        throw std::invalid_argument("Texture file exceeds the 16 MiB input limit");
    auto loaded=load_image_with_preview(path,4U*bytes_per_mib,{}, {},static_cast<int>(texture_side_limit));
    return std::make_shared<const VectorTexture>(static_cast<unsigned>(loaded.preview.width),
        static_cast<unsigned>(loaded.preview.height),std::move(loaded.preview.pixels));
}

// Stream supplied tiles into WIC; this helper is private to the translation unit.
static void save_tiled_source(int width, int height, const std::wstring& path,
                       const TileSupplier& original_supply, const ImageExportOptions& options,
                       std::stop_token stop,
                       const std::function<void(unsigned)>& progress) {
    if (!valid_half_percent(options.jpeg_quality,1.0) ||
        (options.png_palette_colors != 0U &&
         (options.png_palette_colors < 2U || options.png_palette_colors > 256U)) ||
        (options.png_optimize && (options.png_palette_colors != 0U ||
                                  options.png.color == PngOptions::Color::Indexed8)))
        throw std::invalid_argument("Invalid JPEG quality, PNG palette size or lossless optimization mode");
    if (!valid_image_dimensions(width,height) || !original_supply || options.jpeg_subsampling>4U || options.pbm_threshold>255U)
        throw std::invalid_argument("Invalid image export source or codec options");
    if (stop.stop_requested()) throw std::runtime_error("Image export cancelled");
    options.metadata.validate();
    const auto ext=extension_of(path);
    const auto pnm=netpbm_output(ext);
    const bool is_png=ext==L".png",is_gif=ext==L".gif",is_ico=ext==L".ico",is_qoi=ext==L".qoi",is_tga=ext==L".tga",is_pat=ext==L".pat";
    if (is_pat&&(width>pat::dimension_limit||height>pat::dimension_limit)) throw std::invalid_argument("PAT dimensions cannot exceed 10000 pixels per axis");
    if (is_tga&&(width>tga::dimension_limit||height>tga::dimension_limit)) throw std::invalid_argument("TGA dimensions cannot exceed 65535 pixels per axis");
    const bool is_jpeg=ext==L".jpg" || ext==L".jpeg" || ext==L".jpe" || ext==L".jfif";
    const bool is_tiff=ext==L".tif" || ext==L".tiff";
    const bool is_bmp=ext==L".bmp" || ext==L".dib";
    const bool indexed=options.png_palette_colors!=0U || options.png.color==PngOptions::Color::Indexed8;
    const bool alpha=is_png?(indexed?options.png.palette_transparency:options.png.color!=PngOptions::Color::Rgb24):
        is_gif?options.gif.transparency:is_ico||is_tiff?true:pnm?*pnm==netpbm::Output::Rgba:is_jpeg?false:is_bmp?options.bmp_transparency:options.generic_alpha;
    const ExportColorKeys keys(options.source_transparent_colors);
    if (!keys.empty() && !alpha) throw std::invalid_argument("Selected transparent colors require an alpha-capable export mode");
    if (options.metadata.has_text() && !is_png && !is_gif && !is_jpeg && !is_tiff && !is_tga && !is_pat)
        throw std::invalid_argument("Text metadata writing is not implemented for this output format");
    if (is_jpeg && options.metadata.has_text() && jpeg_xmp_packet(options.metadata).size()+31U>65535U)
        throw std::invalid_argument("JPEG XMP exceeds one APP1 segment");
    if (is_tga) tga::validate_metadata(options.metadata);
    if (is_pat) pat::validate_metadata(options.metadata);
    if (is_gif && options.metadata.has_text()) options.metadata.require_ascii();

    TileSupplier keyed;
    if (!keys.empty()) {
        // Apply export-only exact RGB keys on caller scratch, never on a document-owned tile.
        keyed=[&](int tx,int ty,Tile& scratch)->const Tile& {const auto& original=original_supply(tx,ty,scratch);keys.apply_tile(original,scratch);return scratch;};
    }
    const TileSupplier& supply=keys.empty()?original_supply:keyed;
    const std::wstring output_path = native_output_path(path);
    const TemporaryOutput staging(output_path);
    const std::wstring& temp = staging.path();
    std::optional<TemporaryOutput> alternate;
    std::wstring publish_path = temp;
    // Release COM encoders and file streams before replacing the destination.
    {
        if (is_png) {
            PngOptions png = options.png;
            png.interlaced = options.png_interlaced;
            png.palette_matte=options.matte;
            if (options.metadata.edit) png.text_metadata=options.metadata;
            if (options.png_palette_colors != 0U) {
                png.color = PngOptions::Color::Indexed8;
                png.palette_colors = options.png_palette_colors;
                png.alpha_threshold = options.gif.alpha_threshold;
            }
            const auto encode = [&](const std::wstring& destination, PngOptions settings,
                                    const std::function<void(unsigned)>& report) {
                std::ofstream stream(std::filesystem::path(destination), std::ios::binary | std::ios::trunc);
                if (!stream) throw std::runtime_error("Cannot open reserved temporary PNG output");
                write_png(stream, width, height, supply, settings, stop, report);
                stream.close();
                if (!stream) throw std::runtime_error("Cannot finalize PNG output");
            };
            if (!options.png_optimize) {
                encode(temp, png, progress);
            } else {
                constexpr std::array<PngOptions::Filter, 3> strategies{
                    PngOptions::Filter::Adaptive, PngOptions::Filter::Paeth,
                    PngOptions::Filter::Up};
                png.compression_level = 9U;
                if (png.color == PngOptions::Color::Automatic)
                    png.color = resolve_png_automatic_color(width, height, supply, stop);
                alternate.emplace(output_path);
                std::wstring best = temp;
                std::wstring scratch = alternate->path();
                std::uintmax_t best_size = std::numeric_limits<std::uintmax_t>::max();
                for (std::size_t i = 0; i < strategies.size(); ++i) {
                    if (stop.stop_requested()) throw std::runtime_error("PNG optimization cancelled");
                    png.filter = strategies[i];
                    const std::wstring& destination = i == 0U ? best : scratch;
                    encode(destination, png, progress ?
                        std::function<void(unsigned)>{[&, i](unsigned percent) {
                            progress(static_cast<unsigned>((i * 100U + percent) / strategies.size()));
                        }} : std::function<void(unsigned)>{});
                    const auto size = std::filesystem::file_size(std::filesystem::path(destination));
                    if (size < best_size) {
                        best_size = size;
                        if (i != 0U) best.swap(scratch);
                    }
                }
                publish_path = best;
                if (progress) progress(100U);
            }
        } else if (is_gif || is_ico || is_qoi || is_tga || is_pat || pnm) {
            std::ofstream stream(std::filesystem::path(temp),std::ios::binary|std::ios::trunc);
            if (!stream) throw std::runtime_error("Cannot create temporary encoded image");
            if (is_gif) {
                auto gif=options.gif;gif.matte=options.matte;if (options.metadata.edit) gif.metadata=options.metadata;
                write_gif(stream,width,height,supply,std::move(gif),stop,progress);
            } else if (is_ico) write_ico(stream,width,height,supply,stop,progress);
            else if (is_qoi) qoi::write(stream,width,height,supply,options.generic_alpha,options.matte,stop,progress);
            else if (is_tga) tga::write(stream,width,height,supply,options.generic_alpha,options.tga_rle,options.matte,stop,progress,options.metadata);
            else if (is_pat) pat::write(stream,width,height,supply,options.generic_alpha,options.matte,stop,progress,options.metadata);
            else netpbm::write(stream,width,height,supply,{*pnm,options.netpbm_ascii,options.pbm_threshold,options.matte},stop,progress);
            stream.close();if (!stream) throw std::runtime_error("Cannot close temporary encoded image");
        } else {
            const auto factory=create_factory();const Format format=select_format(ext,*factory.get(),options);
                ComOwner<IWICStream> stream;
                checked(factory->CreateStream(stream.out()), "Create output stream");
                checked(stream->InitializeFromFilename(temp.c_str(), GENERIC_WRITE), "Open temporary output");
                ComOwner<IWICBitmapEncoder> encoder;
                if (format.encoder) checked(CoCreateInstance(*format.encoder,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(encoder.out())),"Create advertised WIC encoder");
                else checked(factory->CreateEncoder(format.container,nullptr,encoder.out()),"Create WIC encoder");
                checked(encoder->Initialize(stream.get(), WICBitmapEncoderNoCache), "Initialize WIC encoder");
                ComOwner<IWICBitmapFrameEncode> frame;
                ComOwner<IPropertyBag2> settings;
                checked(encoder->CreateNewFrame(frame.out(), settings.out()), "Create output image frame");
                if (format.kind == OutputKind::Jpeg) {
                    VARIANT value{};
                    value.vt = VT_R4;
                    value.fltVal = static_cast<float>(options.jpeg_quality) / 100.0f;
                    set_encoder_option(*settings.get(), L"ImageQuality", value);
                    if (options.jpeg_subsampling) {VARIANT chroma{};chroma.vt=VT_UI1;chroma.bVal=static_cast<BYTE>(options.jpeg_subsampling);set_encoder_option(*settings.get(),L"JpegYCrCbSubsampling",chroma);}
                } else if (format.kind == OutputKind::Tiff) {
                    VARIANT value{};
                    value.vt = VT_UI1;
                    value.bVal = static_cast<BYTE>(
                        options.tiff_compression == ImageExportOptions::TiffCompression::None ? WICTiffCompressionNone :
                        options.tiff_compression == ImageExportOptions::TiffCompression::Zip ? WICTiffCompressionZIP :
                        WICTiffCompressionLZW);
                    set_encoder_option(*settings.get(), L"TiffCompressionMethod", value);
                } else if (format.kind == OutputKind::Bmp && options.bmp_transparency) {
                    VARIANT value{};
                    value.vt = VT_BOOL;
                    value.boolVal = VARIANT_TRUE;
                    set_encoder_option(*settings.get(), L"EnableV5Header32bppBGRA", value);
                }
                checked(frame->Initialize(settings.get()), "Initialize image frame");
                checked(frame->SetSize(static_cast<UINT>(width), static_cast<UINT>(height)),
                        "Set output image dimensions");
                WICPixelFormatGUID actual = format.has_alpha ?
                    GUID_WICPixelFormat32bppBGRA : GUID_WICPixelFormat24bppBGR;
                const WICPixelFormatGUID requested = actual;
                checked(frame->SetPixelFormat(&actual), "Choose output pixel format");
                if (!IsEqualGUID(actual, requested))
                    throw std::runtime_error("The encoder rejected the requested pixel format; no silent conversion was made");
                if (format.kind==OutputKind::Tiff) write_tiff_text(*frame.get(),options.metadata);
                const UINT channels = format.has_alpha ? 4U : 3U;
                const UINT stride = static_cast<UINT>(width) * channels;
                constexpr std::size_t buffer_budget = 8ULL * 1024 * 1024;
                const int rows_per_band = static_cast<int>(std::clamp<std::size_t>(buffer_budget / stride, 1, tile_side));
                std::vector<BYTE> band(static_cast<std::size_t>(stride) * rows_per_band);
                auto scratch = std::make_unique<Tile>();
                for (int band_y = 0; band_y < height; band_y += rows_per_band) {
                    if (stop.stop_requested()) throw std::runtime_error("Image export cancelled");
                    const int count = std::min(rows_per_band, height - band_y);
                    const int first_tile_y = band_y / tile_side;
                    const int last_tile_y = (band_y + count - 1) / tile_side;
                    for (int ty = first_tile_y; ty <= last_tile_y; ++ty) {
                        const int row_start = std::max(band_y, ty * tile_side);
                        const int row_end = std::min(band_y + count, (ty + 1) * tile_side);
                        for (int tx = 0; tx < (width + tile_side - 1) / tile_side; ++tx) {
                            const int x_start = tx * tile_side;
                            const int columns = std::min(tile_side, width - x_start);
                            const Tile& source = supply(tx, ty, *scratch);
                            for (int y = row_start; y < row_end; ++y) {
                                BYTE* output = band.data() + static_cast<std::size_t>(y - band_y) * stride +
                                               static_cast<std::size_t>(x_start) * channels;
                                const Pixel* input = source.data() + static_cast<std::size_t>(y % tile_side) * tile_side;
                                for (int x = 0; x < columns; ++x) {
                                    BYTE* target = output + static_cast<std::size_t>(x) * channels;
                                    to_bgr_bytes(target, input[x], format.has_alpha,options.matte);
                                }
                            }
                        }
                    }
                    checked(frame->WritePixels(static_cast<UINT>(count), stride,
                                               static_cast<UINT>(static_cast<std::size_t>(stride) * count), band.data()),
                            "Encode pixel band");
                    if (progress) progress(static_cast<unsigned>(
                        static_cast<std::uint64_t>(band_y + count) * 100ULL /
                        static_cast<std::uint64_t>(height)));
                }
                checked(frame->Commit(), "Complete output frame");
                checked(encoder->Commit(), "Complete encoded image");
        }
    }
    if (is_jpeg && options.metadata.has_text()) {
        alternate.emplace(output_path);
        std::ifstream in(std::filesystem::path(temp),std::ios::binary);
        std::ofstream out(std::filesystem::path(alternate->path()),std::ios::binary|std::ios::trunc);
        if (!in || !out) throw std::runtime_error("Cannot stage JPEG XMP metadata");
        insert_jpeg_xmp(in,out,options.metadata,stop);out.close();
        if (!out) throw std::runtime_error("Cannot finalize JPEG XMP metadata");
        publish_path=alternate->path();
    }
    if (stop.stop_requested()) throw std::runtime_error("Image export cancelled");
    if (!MoveFileExW(publish_path.c_str(), output_path.c_str(),
                     MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
        throw std::system_error(static_cast<int>(GetLastError()), std::system_category(),
                                "Cannot replace output target (permissions or locked file?)");
}

// Run the same encoder as final export and retain the actual decoded pixel values, not an approximation.
EncodedExportPreview preview_image_export(std::span<const Pixel> pixels,int width,int height,const std::wstring& extension,
    const ImageExportOptions& options,std::stop_token stop,const std::function<void(unsigned)>& progress) {
    if (!valid_image_dimensions(width,height) || width>export_preview_side_limit || height>export_preview_side_limit ||
        pixels.size()!=static_cast<std::uint64_t>(width)*static_cast<unsigned>(height) || pixels.size()>export_preview_pixel_limit || !safe_export_extension(extension))
        throw std::invalid_argument("Full export preview exceeds the bounded snapshot limit or has an invalid extension");
    const auto target=native_output_path((std::filesystem::temp_directory_path()/(L"picturestudio-export"+extension)).wstring());
    const TemporaryOutput temporary(target,extension.c_str());
    // Encode an immutable snapshot, with no GUI/document access from this worker.
    save_tiled_source(width,height,temporary.path(),[&](int tx,int ty,Tile& scratch)->const Tile& {export_snapshot_tile(pixels,width,height,tx,ty,scratch);return scratch;},options,stop,
        // Reserve the last quarter for decoding the actual encoded file.
        [&](unsigned percent){if (progress) progress(percent*3U/4U);});
    EncodedExportPreview result;result.bytes=std::filesystem::file_size(std::filesystem::path(temporary.path()));
    try {
        auto loaded=load_image_with_preview(temporary.path(),32U*bytes_per_mib,stop,
            // Report decoder progress without using the UI thread.
            [&](unsigned percent){if (progress) progress(75U+percent/4U);});
        if (loaded.image->width()!=width || loaded.image->height()!=height) throw std::runtime_error("Export roundtrip changed image dimensions");
        if (loaded.precision_reduced) throw std::runtime_error("Export decoder cannot provide exact ARGB8 preview precision");
        result.pixels.resize(pixels.size());
        for (int ty=0;ty<loaded.image->tile_rows();++ty) for (int tx=0;tx<loaded.image->tile_columns();++tx) {
            if (stop.stop_requested()) throw std::runtime_error("Export preview cancelled");
            const auto& tile=loaded.image->tile(tx,ty);
            const int rows=std::min(tile_side,height-ty*tile_side),columns=std::min(tile_side,width-tx*tile_side);
            for (int y=0;y<rows;++y) std::copy_n(tile.data()+static_cast<std::size_t>(y)*tile_side,columns,
                result.pixels.data()+static_cast<std::size_t>(ty*tile_side+y)*static_cast<std::size_t>(width)+static_cast<std::size_t>(tx*tile_side));
        }
    } catch (const std::exception& e) {if (stop.stop_requested()) throw;result.pixels.clear();result.decode_warning=e.what();}
    return result;
}

// Preserve the raster-only output path for independent image buffers.
void save_image(TiledImage& image, const std::wstring& path, const ImageExportOptions& options) {
    save_image_cancellable(image, path, options, {}, {});
}

// Stream one raster with explicit cancellation and progress for PixelCleaner.
void save_image_cancellable(TiledImage& image, const std::wstring& path,
                            const ImageExportOptions& options, std::stop_token stop,
                            const std::function<void(unsigned)>& progress) {
    // Borrow one tile at a time; the synchronous writer does not retain references.
    save_tiled_source(image.width(), image.height(), path,
        [&](int tx, int ty, Tile&) -> const Tile& { return image.tile(tx, ty); }, options, stop, progress);
}

// Stage a real codec roundtrip in an independently reserved temporary file.
std::unique_ptr<TiledImage> forensic_jpeg_roundtrip(TiledImage& image,unsigned quality,
    std::stop_token stop,const std::function<void(unsigned)>& progress) {
    if (quality<1U || quality>100U) throw std::invalid_argument("Invalid forensic JPEG quality");
    forensic::require_opaque(image,stop);
    const auto target=native_output_path((std::filesystem::temp_directory_path()/L"picturestudio-forensics.jpg").wstring());
    const TemporaryOutput temporary(target,L".jpg");
    ImageExportOptions options;options.jpeg_quality=static_cast<double>(quality);
    // Reserve half the progress range for each codec stage.
    save_image_cancellable(image,temporary.path(),options,stop,[&](unsigned percent){if (progress) progress(percent/2U);});
    auto loaded=load_image_with_preview(temporary.path(),32U*bytes_per_mib,stop,
        [&](unsigned percent){if (progress) progress(50U+percent/2U);});
    if (loaded.precision_reduced) throw std::runtime_error("Unexpected JPEG precision conversion");
    forensic::same_shape(image,*loaded.image);
    return std::move(loaded.image);
}

// Render one document tile at a time and publish only a fully encoded file.
void save_document_image(Document& document, const std::wstring& path,
                         const ImageExportOptions& options, std::stop_token stop,
                         const std::function<void(unsigned)>& progress) {
    const auto frame=document.canvas_bounds();
    auto scratch=std::make_unique<Tile>();
    // The exported dimensions are the logical canvas, not the retained workspace.
    save_tiled_source(frame.w,frame.h,path,[&](int tx,int ty,Tile& output)->const Tile& {
        if (stop.stop_requested()) throw std::runtime_error("Image export cancelled");
        render_region_tile(document,frame,tx,ty,output,*scratch);return output;
    },options,stop,progress);
}

// Stream the composited area through the same format encoders as a full document.
void save_document_region_image(Document& document, Rect region, const std::wstring& path,
    const ImageExportOptions& options, std::stop_token stop,
    const std::function<void(unsigned)>& progress,const PixelSelection* mask) {
    if (!studio_region(region,document.width(),document.height()))
        throw std::invalid_argument("Export area is outside the document");
    if (options.png.metadata==PngOptions::Metadata::PreserveSafe)
        throw std::invalid_argument("Source metadata is not copied to an exported region");
    auto scratch=std::make_unique<Tile>();
    // Reuse a single source scratch tile for each synchronous encoder callback.
    save_tiled_source(region.w,region.h,path,[&](int tx,int ty,Tile& output)->const Tile& {
        if (stop.stop_requested()) throw std::runtime_error("Image export cancelled");
        render_region_tile(document,region,tx,ty,output,*scratch,mask);
        return output;
    },options,stop,progress);
}

} // namespace cs

#include "cmyk_wic.hpp"

namespace cs::ink {
// Use native decoder channels directly, never IWICFormatConverter's RGB output.
State load_wic(const std::filesystem::path& path) {
    auto factory=create_factory();ComOwner<IWICBitmapDecoder> decoder;
    checked(factory->CreateDecoderFromFilename(path.c_str(),nullptr,GENERIC_READ,WICDecodeMetadataCacheOnDemand,decoder.out()),"Open native CMYK image");
    UINT frames=0;checked(decoder->GetFrameCount(&frames),"Read CMYK frame count");
    if (frames!=1) throw std::invalid_argument("Native CMYK requires a single image frame");
    ComOwner<IWICBitmapFrameDecode> frame;checked(decoder->GetFrame(0,frame.out()),"Read CMYK frame");
    WICPixelFormatGUID fmt{};checked(frame->GetPixelFormat(&fmt),"Read native CMYK pixel format");
    const bool alpha=IsEqualGUID(fmt,GUID_WICPixelFormat40bppCMYKAlpha)!=FALSE;
    if (!alpha && !IsEqualGUID(fmt,GUID_WICPixelFormat32bppCMYK)) throw std::invalid_argument("Native workspace requires 8-bit CMYK or CMYKA; no RGB conversion");
    UINT w=0,h=0;checked(frame->GetSize(&w,&h),"Read CMYK dimensions");const auto n=area(w,h);
    auto profile=frame_profile(factory.get(),frame.get());
    validate_profile(profile);
    const UINT depth=alpha?5U:4U;std::vector<Sample> samples(n);
    const UINT band=std::min(h,64U);std::vector<BYTE> buffer(static_cast<std::size_t>(w)*band*depth);
    for (UINT y=0;y<h;) {
        const UINT rows=std::min(band,h-y);const WICRect rect{0,static_cast<INT>(y),static_cast<INT>(w),static_cast<INT>(rows)};
        checked(frame->CopyPixels(&rect,w*depth,w*depth*rows,buffer.data()),"Copy native CMYK samples");
        for (std::size_t i=0;i<static_cast<std::size_t>(w)*rows;++i) {
            Sample p=0;for (unsigned c=0;c<depth;++c) p|=Sample(buffer[i*depth+c])<<(8U*c);
            samples[static_cast<std::size_t>(y)*w+i]=p;
        }
        y+=rows;
    }
    return State(w,h,alpha,std::move(samples),std::move(profile));
}
// Perform an explicit WIC source-profile to sRGB display transform; never alter native samples.
std::vector<std::uint32_t> icc_preview(std::span<const Sample> pixels,unsigned width,unsigned height,bool alpha,
    std::span<const unsigned char> profile) {
    const auto n=area(width,height);validate_profile(profile);
    if (pixels.size()!=n || profile.empty() || n>2'000'000) throw std::invalid_argument("Invalid ICC preview input");
    auto factory=create_factory();ComOwner<IWICColorContext> src,dst;
    checked(factory->CreateColorContext(src.out()),"Create source color context");
    checked(factory->CreateColorContext(dst.out()),"Create sRGB color context");
    checked(src->InitializeFromMemory(profile.data(),static_cast<UINT>(profile.size())),"Initialize CMYK ICC profile");
    checked(dst->InitializeFromExifColorSpace(1),"Initialize sRGB color context");
    std::vector<BYTE> ink(n*4U),rgb(n*3U);
    for (std::size_t i=0;i<n;++i) for (unsigned c=0;c<4;++c) ink[i*4U+c]=static_cast<BYTE>(channel(pixels[i],c));
    ComOwner<IWICBitmap> bitmap;checked(factory->CreateBitmapFromMemory(width,height,GUID_WICPixelFormat32bppCMYK,width*4U,static_cast<UINT>(ink.size()),ink.data(),bitmap.out()),"Create native preview bitmap");
    ComOwner<IWICColorTransform> transform;checked(factory->CreateColorTransformer(transform.out()),"Create ICC transform");
    checked(transform->Initialize(bitmap.get(),src.get(),dst.get(),GUID_WICPixelFormat24bppBGR),"Transform CMYK to sRGB");
    checked(transform->CopyPixels(nullptr,width*3U,static_cast<UINT>(rgb.size()),rgb.data()),"Read transformed preview");
    std::vector<std::uint32_t> result(n);
    for (std::size_t i=0;i<n;++i) result[i]=cs::rgba(rgb[i*3U+2U],rgb[i*3U+1U],rgb[i*3U],alpha?channel(pixels[i],4):255U);
    return result;
}
} // namespace cs::ink
