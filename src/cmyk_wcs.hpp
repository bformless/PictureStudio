#pragma once
#include "cmyk_document.hpp"
#include "raster.hpp"
#include <windows.h>
#include <icm.h>
#include <system_error>
#if defined(_MSC_VER)
#pragma comment(lib,"Mscms.lib")
#endif

// Windows-only WCS/ICC adapter; the portable document has no OS dependency.
namespace cs::ink {
namespace wcs_detail {
// Report the actual native error without replacing it with a color approximation.
[[noreturn]] inline void fail(const char* operation) {
    throw std::system_error(static_cast<int>(GetLastError()),std::system_category(),operation);
}
// Own a read-only in-memory ICC handle, with no file writes or profile installation.
class Profile {
public:
    // Open a validated nonempty profile through the documented mutable buffer API.
    explicit Profile(std::span<const unsigned char> bytes):bytes_(bytes.begin(),bytes.end()) {
        PROFILE p{PROFILE_MEMBUFFER,bytes_.data(),static_cast<DWORD>(bytes_.size())};
        value_=OpenColorProfileW(&p,PROFILE_READ,0,OPEN_EXISTING);
        if (!value_) fail("Open ICC profile");
    }
    // Close only a successfully created profile handle.
    ~Profile() {if (value_) CloseColorProfile(value_);}
    Profile(const Profile&)=delete;Profile& operator=(const Profile&)=delete;
    // Borrow the handle for the transform lifetime.
    [[nodiscard]] HPROFILE get() const noexcept {return value_;}
private:
    std::vector<unsigned char> bytes_; // Retain backing memory until the profile handle closes.
    HPROFILE value_{};
};
// Own a two-profile transform; source/destination handles outlive it.
class Transform {
public:
    // Request one of the four ICC intents; do not silently substitute another profile.
    Transform(const Profile& source,const Profile& target,unsigned intent) {
        if (intent>3U) throw std::invalid_argument("Invalid ICC rendering intent");
        std::array<HPROFILE,2> profiles{source.get(),target.get()};
        std::array<DWORD,2> native_intents{static_cast<DWORD>(intent),static_cast<DWORD>(intent)};
        value_=CreateMultiProfileTransform(profiles.data(),static_cast<DWORD>(profiles.size()),native_intents.data(),static_cast<DWORD>(native_intents.size()),BEST_MODE,INDEX_DONT_CARE);
        if (!value_) fail("Create ICC transform");
    }
    // Release the native transform before its profiles.
    ~Transform() {if (value_) DeleteColorTransform(value_);}
    Transform(const Transform&)=delete;Transform& operator=(const Transform&)=delete;
    // Translate a bounded row of CMYK bytes into CMYK or RGBx bytes.
    void row(std::span<unsigned char> src,std::span<unsigned char> dst,BMFORMAT format) const {
        if (src.empty() || src.size()!=dst.size() || src.size()%4U || src.size()>4096U*4U)
            throw std::invalid_argument("Invalid ICC row");
        const auto stride=static_cast<DWORD>(src.size());
        // Microsoft BMFORMAT table: KYMCQUADS stores C,M,Y,K in ascending byte addresses.
        if (!TranslateBitmapBits(value_,src.data(),BM_KYMCQUADS,stride/4U,1,stride,dst.data(),format,stride,nullptr,0))
            fail("Translate native ICC samples");
    }
private:HTRANSFORM value_{};
};
// Convert a native CMYK stream in bounded chunks; output packing is caller-defined.
template<class Store> void translate(std::span<const Sample> pixels,std::span<const unsigned char> source,
    std::span<const unsigned char> target,unsigned intent,BMFORMAT format,Store store) {
    if (source.empty() || target.empty() || pixels.empty() || pixels.size()>pixel_limit) throw std::invalid_argument("Invalid ICC transform input");
    Profile a(source),b(target);Transform transform(a,b,intent);
    // One bounded allocation; source and destination remain disjoint.
    const auto bytes=4U*std::min<std::size_t>(4096U,pixels.size());
    std::vector<unsigned char> buffer(2U*bytes);
    auto src=std::span(buffer).first(bytes),dst=std::span(buffer).subspan(bytes);
    for (std::size_t offset=0;offset<pixels.size();) {
        const auto n=std::min<std::size_t>(4096U,pixels.size()-offset);
        for (std::size_t i=0;i<n;++i) for (unsigned c=0;c<4;++c) src[i*4U+c]=static_cast<unsigned char>(channel(pixels[offset+i],c));
        transform.row(src.first(n*4U),dst.first(n*4U),format);
        for (std::size_t i=0;i<n;++i) store(offset+i,dst.data()+i*4U);
        offset+=n;
    }
}
} // namespace wcs_detail
// Convert actual ink values between assigned CMYK profiles, preserving alpha exactly.
[[nodiscard]] inline std::vector<Sample> wcs_convert(std::span<const Sample> pixels,std::span<const unsigned char> source,
    std::span<const unsigned char> target,unsigned intent) {
    validate_profile(source);validate_profile(target);
    if (source.empty() || target.empty() || intent>3U || pixels.empty() || pixels.size()>pixel_limit) throw std::invalid_argument("Invalid CMYK conversion input");
    if (std::equal(source.begin(),source.end(),target.begin(),target.end())) return {pixels.begin(),pixels.end()};
    std::vector<Sample> result(pixels.size());
    // Retain every original alpha byte; only the four device channels are converted.
    wcs_detail::translate(pixels,source,target,intent,BM_KYMCQUADS,[&](std::size_t i,const unsigned char* b){result[i]=pack(b[0],b[1],b[2],b[3],channel(pixels[i],4));});
    return result;
}
// Produce monitor device RGB; optional print simulation is a separate CMYK transform.
[[nodiscard]] inline std::vector<std::uint32_t> wcs_monitor(std::span<const Sample> pixels,bool alpha,
    std::span<const unsigned char> source,std::span<const unsigned char> monitor,std::span<const unsigned char> proof,unsigned intent) {
    validate_profile(source);validate_monitor_profile(monitor);
    if (source.empty() || pixels.empty() || pixels.size()>2'000'000U || intent>3U) throw std::invalid_argument("Invalid managed preview input");
    std::vector<Sample> simulated;
    if (!proof.empty()) {validate_proof_profile(proof);simulated=wcs_convert(pixels,source,proof,intent);pixels=simulated;source=proof;}
    std::vector<std::uint32_t> result(pixels.size());
    // xBGRQUADS stores R,G,B,unused in ascending bytes; absolute intent simulates paper white.
    wcs_detail::translate(pixels,source,monitor,proof.empty()?1U:3U,BM_xBGRQUADS,[&](std::size_t i,const unsigned char* b){
        result[i]=cs::rgba(b[0],b[1],b[2],alpha?channel(pixels[i],4):255U);
    });
    return result;
}
} // namespace cs::ink
