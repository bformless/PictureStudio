#pragma once

#include "bigtiff_rgba16.hpp"
#include "deflate20.hpp"
#include "png_reader.hpp"
#include "scientific_compression.hpp"
#include <bit>
#include <charconv>
#include <cfenv>
#include <cmath>
#include <limits>
#include <cstring>
#include <optional>
#include <map>
#include <set>
#include <sstream>
#include <string_view>
#include <variant>

namespace bps::science {
// Persist sample bits independently of the eight-bit editor. FP8 is explicitly E5M2.
enum class Sample : unsigned char { U8=1,U16,U32,U64,I8,I16,I32,I64,F8E5M2,F16,F32,F64 };
enum class Format { Fits,BigTiff,Packed,Npy,Pfm,Raw,Npz,Exr,Tiff };
// Preserve identity copies by default; request an explicit TIFF encoding to rewrite.
enum class Compression { Preserve,None,PackBits,Deflate,Lzw,Rle,DeflatePredictor,LzwPredictor,Zips,Gzip,GzipShuffle,Rice };
enum class Operation { Copy,FlipX,FlipY,Crop,Subtract };
// One monochrome plane, row zero first in the encoded array; no implicit sky orientation.
struct Layout {int width{},height{};Sample sample{};};
// A headerless plane requires independently supplied geometry, type and byte order.
struct RawSpec {Layout layout{};bool little=true;};
// Geometry uses stored array coordinates and an explicit metadata-loss opt-in.
struct Edit {Operation operation=Operation::Copy;Rect area{};bool discard_metadata=false;std::optional<std::filesystem::path> reference;Compression compression=Compression::Preserve;std::optional<RawSpec> source_raw,reference_raw;std::optional<std::uint64_t> source_plane,reference_plane;};
using Bytes=std::vector<unsigned char>;
namespace detail {
using bigtiff::detail::cancel;
using bigtiff::detail::range;
inline constexpr std::uint64_t limit=bigtiff::file_limit;
inline constexpr std::size_t fits_block=2880,card_size=80,header_limit=1024U*1024U;
// Return the exact storage width, rejecting unknown packed sample identifiers.
[[nodiscard]] inline unsigned width(Sample s) {
    switch(s) {
        case Sample::U8:case Sample::I8:case Sample::F8E5M2:return 1;
        case Sample::U16:case Sample::I16:case Sample::F16:return 2;
        case Sample::U32:case Sample::I32:case Sample::F32:return 4;
        case Sample::U64:case Sample::I64:case Sample::F64:return 8;
    }
    throw std::invalid_argument("Unknown scientific sample type");
}
// Distinguish signed integer samples from unsigned and floating samples.
[[nodiscard]] inline bool signed_integer(Sample s) noexcept {return s>=Sample::I8 && s<=Sample::I64;}
// Identify the explicit binary floating encodings.
[[nodiscard]] inline bool floating(Sample s) noexcept {return s>=Sample::F8E5M2 && s<=Sample::F64;}
// Validate the plane geometry and byte extent before allocation or I/O.
[[nodiscard]] inline std::uint64_t extent(Layout l) {
    if(l.width<1 || l.height<1 || l.width>max_dimension || l.height>max_dimension)
        throw std::invalid_argument("Scientific image dimensions outside limits");
    const auto n=static_cast<std::uint64_t>(l.width)*static_cast<unsigned>(l.height)*width(l.sample);
    if(n>limit) throw std::length_error("Scientific image exceeds file budget");
    return n;
}
// Bind one immutable seekable input with a checked file extent.
class File {
    std::ifstream in_;Bytes memory_;std::uint64_t size_{};
public:
    // Open once; no decoded sample is routed through an integer or float display conversion.
    explicit File(const std::filesystem::path& path):in_(path,std::ios::binary|std::ios::ate) {
        const auto n=in_.tellg();if(!in_ || n<1 || static_cast<std::uint64_t>(n)>limit)
            throw std::runtime_error("Invalid scientific input file extent");
        size_=static_cast<std::uint64_t>(n);
    }
    // Own a validated bounded decompressed FITS member.
    explicit File(Bytes bytes):memory_(std::move(bytes)),size_(memory_.size()){
        if(!size_||size_>limit)throw std::invalid_argument("Invalid in-memory scientific input extent");
    }
    // Return the size established by the open stream.
    [[nodiscard]] std::uint64_t size() const noexcept {return size_;}
    // Read exactly the requested validated interval.
    void read(std::uint64_t at,std::span<unsigned char> b) {
        range(at,b.size(),size_);if(b.empty())return;
        if(!memory_.empty()){std::copy_n(memory_.data()+static_cast<std::size_t>(at),b.size(),b.data());return;}
        in_.seekg(static_cast<std::streamoff>(at));
        if(!in_.read(reinterpret_cast<char*>(b.data()),static_cast<std::streamsize>(b.size())))
            throw std::runtime_error("Scientific input read failed");
    }
};
// Write exactly one byte span or propagate a stream error.
inline void write(std::ostream& out,std::span<const unsigned char> data) {
    if(!out.write(reinterpret_cast<const char*>(data.data()),static_cast<std::streamsize>(data.size())))
        throw std::runtime_error("Scientific output write failed");
}
// Copy from the same validated file handle; do not reopen an unchecked pathname.
template<class Reader> inline void copy_bytes(Reader& file,std::ostream& out,std::stop_token stop){
    Bytes bytes(1U<<20U);
    for(std::uint64_t at=0;at<file.size();){
        cancel(stop);const auto n=static_cast<std::size_t>(std::min<std::uint64_t>(bytes.size(),file.size()-at));
        auto b=std::span<unsigned char>(bytes).first(n);file.read(at,b);write(out,b);at+=n;
    }
}
// Trim FITS ASCII padding without interpreting quoted values.
[[nodiscard]] inline std::string_view trim(std::string_view s) noexcept {
    const auto first=s.find_first_not_of(' ');if(first==std::string_view::npos)return {};
    return s.substr(first,s.find_last_not_of(' ')-first+1);
}
// Read a mandatory numeric/logical card field before an optional comment.
[[nodiscard]] inline std::string_view value(std::string_view card) {
    if(card.size()!=80 || card.substr(8,2)!="= ")throw std::invalid_argument("Missing FITS value indicator");
    bool quoted=false;
    for(std::size_t i=10;i<card.size();++i){
        if(card[i]=='\''){
            if(quoted&&i+1U<card.size()&&card[i+1U]=='\''){++i;continue;}
            quoted=!quoted;
        }else if(card[i]=='/'&&!quoted)return trim(card.substr(10,i-10));
    }
    if(quoted)throw std::invalid_argument("Unterminated FITS string");
    return trim(card.substr(10));
}
// Parse a FITS decimal integer exactly, including integral decimal/scientific notation.
// This avoids rounding BZERO=2^63 through binary64 and rejects nonintegral scales.
[[nodiscard]] inline std::pair<bool,std::uint64_t> integer(std::string_view s) {
    s=trim(s);bool neg=false;if(!s.empty() && (s.front()=='-'||s.front()=='+')){neg=s.front()=='-';s.remove_prefix(1);}
    std::string digits;digits.reserve(s.size());int frac=0;bool point=false;std::size_t i=0;
    for(;i<s.size();++i){const char c=s[i];if(c=='.'&&!point){point=true;continue;}if(c<'0'||c>'9')break;digits.push_back(c);if(point)++frac;}
    if(digits.empty())throw std::invalid_argument("Invalid FITS decimal integer");
    int exp=0;if(i<s.size()) {
        if(s[i]!='E'&&s[i]!='D'&&s[i]!='e'&&s[i]!='d')throw std::invalid_argument("Invalid FITS integer exponent");
        auto e=s.substr(i+1);if(!e.empty()&&e.front()=='+')e.remove_prefix(1);
        const auto parsed=std::from_chars(e.data(),e.data()+e.size(),exp);
        if(e.empty()||parsed.ec!=std::errc{}||parsed.ptr!=e.data()+e.size()||exp<-1000||exp>1000)
            throw std::invalid_argument("Invalid FITS exponent");
    }
    const auto first=digits.find_first_not_of('0');if(first==std::string::npos)return {false,0};digits.erase(0,first);
    const int shift=exp-frac;
    if(shift<0){
        const auto n=static_cast<std::size_t>(-shift);
        if(n>=digits.size()||digits.find_first_not_of('0',digits.size()-n)!=std::string::npos)
            throw std::invalid_argument("Nonintegral FITS scaling unsupported");
        digits.resize(digits.size()-n);
    }
    else {if(shift>20||digits.size()+static_cast<unsigned>(shift)>20U)throw std::out_of_range("FITS integer outside uint64");digits.append(static_cast<std::size_t>(shift),'0');}
    std::uint64_t n=0;const auto parsed=std::from_chars(digits.data(),digits.data()+digits.size(),n);
    if(parsed.ec!=std::errc{}||parsed.ptr!=digits.data()+digits.size())throw std::out_of_range("FITS integer outside uint64");
    return {neg,n};
}
// Read a strictly positive dimension from a mandatory FITS card.
[[nodiscard]] inline int dimension(std::string_view s) {
    const auto [neg,n]=integer(s);if(neg||n<1||n>max_dimension)throw std::invalid_argument("Invalid FITS axis extent");return static_cast<int>(n);
}
// Determine the native logical sample type without losing unsigned high bits.
[[nodiscard]] inline Sample fits_sample(int bitpix,std::pair<bool,std::uint64_t> zero) {
    if(bitpix==8){if(zero==std::pair{false,std::uint64_t{0}})return Sample::U8;if(zero==std::pair{true,std::uint64_t{128}})return Sample::I8;}
    if(bitpix==-32&&zero.second==0)return Sample::F32;
    if(bitpix==-64&&zero.second==0)return Sample::F64;
    if(bitpix==16||bitpix==32||bitpix==64) {
        if(!zero.first&&zero.second==(std::uint64_t{1}<<(bitpix-1)))return bitpix==16?Sample::U16:bitpix==32?Sample::U32:Sample::U64;
        if(zero.second==0)return bitpix==16?Sample::I16:bitpix==32?Sample::I32:Sample::I64;
    }
    throw std::invalid_argument("Unsupported FITS BITPIX/BZERO convention");
}
// XOR the encoded sign bit for FITS pseudo-unsigned and signed-byte conventions.
[[nodiscard]] inline bool biased(Sample s) noexcept {return s==Sample::U16||s==Sample::U32||s==Sample::U64||s==Sample::I8;}
// Validate a caller-owned row exactly before reading or writing it.
inline void row_check(Layout l,int y,std::size_t bytes) {
    if(y<0||y>=l.height||bytes!=static_cast<std::size_t>(l.width)*width(l.sample))throw std::out_of_range("Invalid scientific row");
}
// Convert one encoded sample's byte order in place without interpreting its value.
inline void swap_order(std::span<unsigned char> row,unsigned n) noexcept {
    if(n>1)for(std::size_t i=0;i<row.size();i+=n)std::reverse(row.begin()+static_cast<std::ptrdiff_t>(i),row.begin()+static_cast<std::ptrdiff_t>(i+n));
}
// Map FITS raw bytes to/from little-endian logical codes; the two directions are inverse.
inline void from_fits(std::span<unsigned char> row,Sample s) {
    const auto n=width(s);swap_order(row,n);if(biased(s))for(std::size_t i=n-1;i<row.size();i+=n)row[i]^=0x80U;
}
inline void to_fits(std::span<unsigned char> row,Sample s) {
    const auto n=width(s);if(biased(s))for(std::size_t i=n-1;i<row.size();i+=n)row[i]^=0x80U;swap_order(row,n);
}
// Parse a bounded gzip member and validate exact decoded length, CRC and ISIZE.
inline void gunzip(std::span<const unsigned char> src,std::span<unsigned char> dst,std::stop_token stop){
    using bigtiff::detail::number;
    if(src.size()<18U||src[0]!=31U||src[1]!=139U||src[2]!=8U||(src[3]&0xe0U))throw std::invalid_argument("Invalid gzip header");
    const auto flags=src[3];const auto end=src.size()-8U;std::size_t at=10;
    if(flags&4U){range(at,2,end);const auto n=number(src.subspan(at,2),true);at+=2;range(at,n,end);at+=static_cast<std::size_t>(n);}
    // Skip only terminated optional metadata fields within the member header.
    const auto skip=[&](){while(at<end&&src[at])++at;if(at==end)throw std::invalid_argument("Unterminated gzip header field");++at;};
    if(flags&8U)skip();
    if(flags&16U)skip();
    if(flags&2U){range(at,2,end);const auto expected=number(src.subspan(at,2),true);const std::uint32_t crc=~cs::detail::crc32_update(0xffffffffU,src.data(),at);if(static_cast<std::uint64_t>(crc&65535U)!=expected)throw std::invalid_argument("Invalid gzip header CRC");at+=2;}
    if(at>=end||number(src.last(4),true)!=dst.size())throw std::invalid_argument("Invalid gzip payload extent");
    cs::inflate_exact(src.subspan(at,end-at),dst,true,stop);
    const std::uint32_t actual_crc=~cs::detail::crc32_update(0xffffffffU,dst.data(),dst.size());
    if(number(src.subspan(end,4),true)!=static_cast<std::uint64_t>(actual_crc))throw std::invalid_argument("Invalid gzip data CRC");
}
// Unwrap one bounded gzip member; verify the FITS identity before scanning HDUs.
[[nodiscard]] inline File unwrap_fits(File file,std::stop_token stop){
    std::array<unsigned char,2> magic{};file.read(0,magic);
    if(magic[0]!=31U||magic[1]!=139U)return file;
    if(file.size()<18U||file.size()>compression::block_budget+1048576U)throw std::length_error("FITS gzip input exceeds member budget");
    std::array<unsigned char,4> trailer{};file.read(file.size()-4U,trailer);
    const auto size=bigtiff::detail::number(trailer,true);
    if(size<fits_block||size%fits_block||size>compression::block_budget)throw std::length_error("FITS gzip decoded extent outside 64 MiB budget");
    cancel(stop);Bytes packed(static_cast<std::size_t>(file.size()));file.read(0,packed);
    Bytes plain(static_cast<std::size_t>(size));gunzip(packed,plain,stop);
    if(!std::equal(plain.begin(),plain.begin()+8U,"SIMPLE  "))throw std::invalid_argument("Gzip member is not FITS");
    return File(std::move(plain));
}
// Encode one exact gzip member from a bounded block using the native DEFLATE codec.
[[nodiscard]] inline Bytes gzip(std::span<const unsigned char> src,std::stop_token stop){
    auto payload=compression::deflate(src,true,stop);Bytes result;result.reserve(payload.size()+18U);
    constexpr std::array<unsigned char,10> head{31,139,8,0,0,0,0,0,0,255};result.insert(result.end(),head.begin(),head.end());result.insert(result.end(),payload.begin(),payload.end());
    const auto crc=~cs::detail::crc32_update(0xffffffffU,src.data(),src.size());
    for(unsigned i=0;i<4;++i)result.push_back(static_cast<unsigned char>(crc>>(8U*i)));
    for(unsigned i=0;i<4;++i)result.push_back(static_cast<unsigned char>(src.size()>>(8U*i)));
    return result;
}
// Hold FITS header cards in an immutable bounded map for the compressed-image convention.
struct FitsCards {
    std::map<std::string,std::string,std::less<>> values;
    std::vector<std::string> order;
    std::uint64_t end{};
    bool commentary{};
};
// Disallow duplicate structural, calibration and compressed-table fields.
[[nodiscard]] inline bool fits_unique(std::string_view key) noexcept {
    return key=="SIMPLE"||key=="XTENSION"||key=="BITPIX"||key=="NAXIS"||key.starts_with("NAXIS")||
        key=="PCOUNT"||key=="GCOUNT"||key=="GROUPS"||key=="EXTEND"||key=="BSCALE"||key=="BZERO"||key=="BLANK"||
        key=="TFIELDS"||key=="THEAP"||key.starts_with("TFORM")||key.starts_with("TTYPE")||key.starts_with("TBCOL")||
        key.starts_with("TSCAL")||key.starts_with("TZERO")||key.starts_with("TNULL")||
        key.starts_with("ZBITPIX")||key.starts_with("ZNAXIS")||key.starts_with("ZTILE")||key.starts_with("ZCMPTYPE")||
        key.starts_with("ZNAME")||key.starts_with("ZVAL")||key=="ZIMAGE"||key=="ZTABLE"||key=="ZQUANTIZ"||key=="ZSCALE"||key=="ZZERO";
}
// Read and validate a complete header with unique structural/value keywords.
[[nodiscard]] inline FitsCards fits_cards(File& file,std::uint64_t start,std::stop_token stop){
    FitsCards out;bool done=false;std::array<unsigned char,fits_block> block{};
    for(auto at=start;!done;at+=fits_block){
        cancel(stop);if(at-start+fits_block>header_limit)throw std::length_error("FITS compressed image header exceeds budget");file.read(at,block);
        for(std::size_t off=0;off<block.size();off+=card_size){
            const std::string_view c(reinterpret_cast<const char*>(block.data()+off),card_size);
            for(char ch:c)if(ch<' '||ch>'~')throw std::invalid_argument("Non-ASCII FITS header");
            const auto key=trim(c.substr(0,8));
            if(done){if(!trim(c).empty())throw std::invalid_argument("Invalid FITS header padding");continue;}
            if(key=="END"){if(!trim(c.substr(8)).empty())throw std::invalid_argument("Invalid FITS END");done=true;continue;}
            out.order.emplace_back(key);
            if(key.empty()||key=="COMMENT"||key=="HISTORY"){if(!trim(c).empty())out.commentary=true;continue;}
            if(c.substr(8,2)!="= "){out.commentary=true;continue;}
            if(!out.values.emplace(std::string(key),std::string(value(c))).second){
                if(fits_unique(key))throw std::invalid_argument("Duplicate structural FITS keyword");
                out.commentary=true; // Legacy files may repeat nonstructural metadata.
            }
        }
        out.end=at+fits_block;
    }
    return out;
}
// Read a mandatory card value without inventing a missing keyword.
[[nodiscard]] inline std::string_view fits_required(const FitsCards& h,std::string_view key){const auto it=h.values.find(key);if(it==h.values.end())throw std::invalid_argument("Missing mandatory FITS keyword");return it->second;}
// Parse a nonnegative FITS integer and reject a negative representation.
[[nodiscard]] inline std::uint64_t fits_unsigned(std::string_view s){const auto [neg,n]=integer(s);if(neg)throw std::invalid_argument("Negative FITS extent");return n;}
// Read a quoted ASCII keyword and remove only FITS internal right padding.
[[nodiscard]] inline std::string_view fits_string(std::string_view s){s=trim(s);if(s.size()<2U||s.front()!='\''||s.back()!='\'')throw std::invalid_argument("Invalid FITS string value");return trim(s.substr(1,s.size()-2U));}
// Multiply extents only when the result fits the file budget.
[[nodiscard]] inline std::uint64_t fits_product(std::uint64_t a,std::uint64_t b){
    if(a&&b>limit/a)throw std::length_error("FITS data extent exceeds budget");
    return a*b;
}
// Parse a finite FITS real independently of the process locale.
[[nodiscard]] inline double fits_real(std::string_view text){
    std::string s(trim(text));for(auto& c:s)if(c=='D'||c=='d')c='E';
    std::string_view v(s);if(v.starts_with('+'))v.remove_prefix(1);
    double n{};const auto r=std::from_chars(v.data(),v.data()+v.size(),n,std::chars_format::general);
    if(v.empty()||r.ec!=std::errc{}||r.ptr!=v.data()+v.size()||!std::isfinite(n))throw std::invalid_argument("Invalid FITS real value");
    return n;
}
// Hold the selected HDU and its zero-based plane offset, without materializing a cube.
struct FitsSelection {
    FitsCards cards;
    Layout layout{};
    std::uint64_t hdu{},plane{},planes{},data_bytes{},plane_offset{};
    unsigned frames{};
    int bitpix{};
    bool compressed{},metadata{};
};
// Read optional nonnegative structural integers with explicit defaults.
[[nodiscard]] inline std::uint64_t fits_optional_unsigned(const FitsCards& h,std::string_view key,std::uint64_t fallback){
    const auto p=h.values.find(key);return p==h.values.end()?fallback:fits_unsigned(p->second);
}
// Validate the standard BITPIX domain before calculating HDU data extents.
[[nodiscard]] inline int fits_bitpix(const FitsCards& h,std::string_view key){
    const auto [neg,n]=integer(fits_required(h,key));
    if((neg&&(n!=32U&&n!=64U))||(!neg&&(n!=8U&&n!=16U&&n!=32U&&n!=64U)))throw std::invalid_argument("Unsupported FITS BITPIX");
    return neg?-static_cast<int>(n):static_cast<int>(n);
}
// Validate mandatory card positions, including all declared axis dimensions.
inline void fits_order(const FitsCards& h,bool primary,std::uint64_t axes){
    if(h.order.size()<3U+axes+(primary?0U:2U)||h.order[0]!=(primary?"SIMPLE":"XTENSION")||h.order[1]!="BITPIX"||h.order[2]!="NAXIS")throw std::invalid_argument("Invalid mandatory FITS card order");
    for(std::uint64_t i=1;i<=axes;++i)if(h.order[static_cast<std::size_t>(i+2U)]!="NAXIS"+std::to_string(i))throw std::invalid_argument("Invalid FITS axis card order");
    for(const auto& item:h.values){
        const auto key=std::string_view(item.first);
        if(key.starts_with("NAXIS")&&key!="NAXIS"){
            auto suffix=key.substr(5);unsigned i{};const auto r=std::from_chars(suffix.data(),suffix.data()+suffix.size(),i);
            if(suffix.empty()||suffix.front()=='0'||r.ec!=std::errc{}||r.ptr!=suffix.data()+suffix.size()||!i||i>axes)throw std::invalid_argument("Unexpected FITS axis card");
        }
        if((primary&&key=="XTENSION")||(!primary&&key=="SIMPLE"))throw std::invalid_argument("Conflicting FITS HDU signature");
    }
    if(!primary&&(h.order[static_cast<std::size_t>(axes+3U)]!="PCOUNT"||h.order[static_cast<std::size_t>(axes+4U)]!="GCOUNT"))throw std::invalid_argument("Invalid FITS extension card order");
}
// Check typed HDU padding without reading or interpreting table contents.
inline void fits_padding(File& file,std::uint64_t at,std::size_t count,unsigned char expected){
    std::array<unsigned char,fits_block> pad{};auto b=std::span<unsigned char>(pad).first(count);file.read(at,b);
    if(std::any_of(b.begin(),b.end(),[expected](unsigned char c){return c!=expected;}))throw std::invalid_argument("Invalid FITS data padding");
}
// Append an exact, bounded card listing; never interpret table payloads as metadata strings.
inline void fits_report_header(File& file,std::string& report,std::uint64_t index,std::uint64_t start,
        std::uint64_t end,std::uint64_t bytes,std::string_view type,std::uint64_t planes,std::stop_token stop){
    constexpr std::size_t report_limit=4U*1024U*1024U;
    // Refuse oversized listings instead of silently omitting cards.
    const auto append=[&report](std::string_view line){
        if(line.size()>report_limit-report.size())throw std::length_error("FITS metadata listing exceeds 4 MiB budget");
        report.append(line);
    };
    append("\nHDU "+std::to_string(index)+" ("+std::string(type)+")\n");
    append("Header offset: "+std::to_string(start)+"; data offset: "+std::to_string(end)+
        "; data bytes: "+std::to_string(bytes)+"; image planes: "+std::to_string(planes)+"\n");
    std::array<unsigned char,fits_block> block{};
    for(auto at=start;at<end;at+=fits_block){
        cancel(stop);file.read(at,block);
        for(std::size_t off=0;off<block.size();off+=card_size){
            const std::string_view card(reinterpret_cast<const char*>(block.data()+off),card_size);
            append(card);append("\n");if(card.substr(0,8)=="END     ")return;
        }
    }
    throw std::logic_error("Missing previously validated FITS END card");
}
// Display bounded ASCII table fields verbatim; never apply numeric scaling or WCS transforms.
inline void fits_report_ascii_table(File& file,std::string& report,const FitsCards& h,
        std::uint64_t row_bytes,std::uint64_t rows,std::stop_token stop){
    // Keep the table preview inside the same report budget as the header cards.
    const auto append=[&report](std::string_view text){
        if(text.size()>4U*1024U*1024U-report.size())throw std::length_error("FITS metadata listing exceeds 4 MiB budget");
        report.append(text);
    };
    if(row_bytes>65536U){append("ASCII table values omitted: row exceeds 64 KiB budget.\n");return;}
    struct Field{std::size_t offset{},width{};std::string name;};
    std::vector<Field> fields;
    try{
        const auto count=fits_unsigned(fits_required(h,"TFIELDS"));
        if(count>999U)throw std::invalid_argument("ASCII table field count outside FITS limits");
        fields.reserve(static_cast<std::size_t>(count));
        for(std::uint64_t i=1;i<=count;++i){
            const auto suffix=std::to_string(i);const auto format=fits_string(fits_required(h,"TFORM"+suffix));
            if(format.size()<2U||std::string_view("AIFED").find(format.front())==std::string_view::npos)throw std::invalid_argument("Unsupported ASCII table field format");
            std::uint64_t width{};const auto first=format.data()+1U,last=format.data()+format.size();
            const auto number=std::from_chars(first,last,width);
            if(number.ec!=std::errc{}||number.ptr==first||!width)throw std::invalid_argument("Invalid ASCII table field width");
            if(format.front()=='A'||format.front()=='I'){
                if(number.ptr!=last)throw std::invalid_argument("Invalid ASCII character or integer format");
            }else{
                unsigned decimals{};if(number.ptr==last||*number.ptr!='.')throw std::invalid_argument("Invalid ASCII real format");
                const auto d=std::from_chars(number.ptr+1U,last,decimals);
                if(d.ec!=std::errc{}||d.ptr!=last||decimals>=width)throw std::invalid_argument("Invalid ASCII real precision");
            }
            const auto start=fits_unsigned(fits_required(h,"TBCOL"+suffix));
            if(!start||start-1U>row_bytes||width>row_bytes-(start-1U))throw std::invalid_argument("ASCII table field outside row");
            const auto it=h.values.find("TTYPE"+suffix);
            auto name=it==h.values.end()?"Field "+suffix:std::string(fits_string(it->second));
            fields.push_back({static_cast<std::size_t>(start-1U),static_cast<std::size_t>(width),std::move(name)});
        }
        // Refuse ambiguous overlapping columns while retaining the original header listing.
        auto sorted=fields;
        std::sort(sorted.begin(),sorted.end(),[](const Field& a,const Field& b){return a.offset<b.offset;});
        for(std::size_t i=1;i<sorted.size();++i)if(sorted[i-1U].offset+sorted[i-1U].width>sorted[i].offset)throw std::invalid_argument("Overlapping ASCII table fields");
    }catch(const std::invalid_argument&){append("ASCII table values omitted: unsupported or invalid field schema.\n");return;}
    catch(const std::out_of_range&){append("ASCII table values omitted: field extent exceeds budget.\n");return;}
    const auto shown=std::min<std::uint64_t>(rows,16U);
    append("ASCII table values (raw stored field text, no calibration; showing "+std::to_string(shown)+" of "+std::to_string(rows)+" rows):\n");
    Bytes row(static_cast<std::size_t>(row_bytes));
    for(std::uint64_t i=0;i<shown;++i){
        cancel(stop);file.read(h.end+i*row_bytes,row);
        if(std::any_of(row.begin(),row.end(),[](unsigned char c){return c<32U||c>126U;})){
            append("Row "+std::to_string(i+1U)+" omitted: non-ASCII table data.\n");continue;
        }
        for(const auto& field:fields){
            const auto text=std::string_view(reinterpret_cast<const char*>(row.data()+field.offset),field.width);
            append("Row "+std::to_string(i+1U)+" | "+field.name+" = [");append(text);append("]\n");
        }
    }
}
// Fixed-width FITS table element sizes; X is packed separately.
[[nodiscard]] inline unsigned fits_table_element(char type) {
    switch(type){
        case 'L':case 'A':case 'B':return 1U;
        case 'I':return 2U;
        case 'J':case 'E':return 4U;
        case 'K':case 'D':case 'C':return 8U;
        case 'M':return 16U;
        case 'X':return 0U;
        default:throw std::invalid_argument("Unsupported FITS binary table element");
    }
}
// Compute a packed field extent without overflowing the table budget.
[[nodiscard]] inline std::uint64_t fits_table_extent(char type,std::uint64_t count) {
    const auto n=fits_table_element(type);
    return n?fits_product(count,n):count/8U+static_cast<unsigned>(count%8U!=0U);
}
// Render exact raw codes as hexadecimal, including undefined float payloads.
[[nodiscard]] inline std::string fits_hex(std::uint64_t value,unsigned n) {
    constexpr std::string_view digits="0123456789ABCDEF";
    std::string result(2U+2U*n,'0');result[1]='x';
    for(unsigned i=0;i<2U*n;++i)result[result.size()-1U-i]=digits[static_cast<std::size_t>((value>>(4U*i))&15U)];
    return result;
}
// Render an IEEE scalar with an exact code and a round-trip decimal representation.
template<class F,class U> [[nodiscard]] inline std::string fits_table_float(U code) {
    static_assert(sizeof(F)==sizeof(U)&&std::numeric_limits<F>::is_iec559);
    constexpr unsigned frac=std::numeric_limits<F>::digits-1U;
    constexpr U mask=(U{1}<<frac)-1U;
    constexpr U exponent=(std::numeric_limits<U>::max()>>1U)&~mask;
    const auto hex=fits_hex(code,sizeof(U));std::string value;
    if((code&exponent)==exponent)value=(code&mask)?"NaN":(code>>(sizeof(U)*8U-1U)?"-Inf":"+Inf");
    else{
        std::array<char,64> buf{};const auto r=std::to_chars(buf.data(),buf.data()+buf.size(),std::bit_cast<F>(code),std::chars_format::general);
        if(r.ec!=std::errc{})throw std::logic_error("FITS floating text conversion failed");
        value.assign(buf.data(),r.ptr);
    }
    return value+" ("+hex+")";
}
// Escape text bytes without emitting control characters into a metadata report.
[[nodiscard]] inline std::string fits_table_text(std::span<const unsigned char> bytes) {
    std::string out;
    for(const auto c:bytes){
        if(c>=32U&&c<=126U&&c!='\\'&&c!='['&&c!=']')out.push_back(static_cast<char>(c));
        else out+="\\x"+fits_hex(c,1).substr(2);
    }
    return out;
}
// Render one fixed-width element from big-endian stored bytes; no TSCAL/TZERO applied.
[[nodiscard]] inline std::string fits_table_value(char type,std::span<const unsigned char> bytes) {
    using bigtiff::detail::number;
    switch(type){
        case 'L':return bytes[0]=='T'?"T":bytes[0]=='F'?"F":bytes[0]==0U?"undefined":"invalid "+fits_hex(bytes[0],1);
        case 'B':return std::to_string(bytes[0]);
        case 'I':return std::to_string(std::bit_cast<std::int16_t>(static_cast<std::uint16_t>(number(bytes,false))));
        case 'J':return std::to_string(std::bit_cast<std::int32_t>(static_cast<std::uint32_t>(number(bytes,false))));
        case 'K':return std::to_string(std::bit_cast<std::int64_t>(number(bytes,false)));
        case 'E':return fits_table_float<float>(static_cast<std::uint32_t>(number(bytes,false)));
        case 'D':return fits_table_float<double>(number(bytes,false));
        case 'C':return "("+fits_table_float<float>(static_cast<std::uint32_t>(number(bytes.first(4),false)))+", "+fits_table_float<float>(static_cast<std::uint32_t>(number(bytes.last(4),false)))+")";
        case 'M':return "("+fits_table_float<double>(number(bytes.first(8),false))+", "+fits_table_float<double>(number(bytes.last(8),false))+")";
        default:throw std::logic_error("Unexpected FITS table value type");
    }
}
// Read only the bounded initial elements of one fixed or heap array.
[[nodiscard]] inline std::string fits_table_values(char type,std::uint64_t count,std::span<const unsigned char> bytes) {
    const auto shown=std::min<std::uint64_t>(count,type=='A'?64U:16U);
    std::string out="[";
    if(type=='A')out+=fits_table_text(bytes.first(static_cast<std::size_t>(shown)));
    else{
        const auto n=fits_table_element(type);
        for(std::size_t i=0;i<shown;++i){
            if(i)out+=", ";
            if(type=='X')out+=(bytes[i/8U]&(128U>>(i%8U)))?'1':'0';
            else out+=fits_table_value(type,bytes.subspan(i*n,n));
        }
    }
    if(shown<count)out+=" ... ("+std::to_string(count)+" elements)";
    return out+"]";
}
// Describe a validated binary table field and optional heap element type.
struct FitsBinaryField {
    std::size_t offset{},bytes{};std::uint64_t count{};char type{},heap_type{};
    std::optional<std::uint64_t> maximum;std::string name;
};
// Parse sequential TFORM fields and verify NAXIS1 exactly, including zero repeats.
[[nodiscard]] inline std::vector<FitsBinaryField> fits_binary_fields(const FitsCards& h,std::uint64_t row_bytes) {
    const auto count=fits_unsigned(fits_required(h,"TFIELDS"));
    if(count>999U)throw std::invalid_argument("Invalid binary table field count");
    std::vector<FitsBinaryField> fields;fields.reserve(static_cast<std::size_t>(count));std::uint64_t at=0;
    for(std::uint64_t i=1;i<=count;++i){
        const auto key=std::to_string(i);auto form=fits_string(fits_required(h,"TFORM"+key));
        FitsBinaryField field;field.count=1U;
        if(!form.empty()&&form.front()>='0'&&form.front()<='9'){
            const auto r=std::from_chars(form.data(),form.data()+form.size(),field.count);
            if(r.ec!=std::errc{})throw std::invalid_argument("Invalid FITS binary repeat count");
            form.remove_prefix(static_cast<std::size_t>(r.ptr-form.data()));
        }
        if(form.empty())throw std::invalid_argument("Missing binary table type");
        field.type=form.front();form.remove_prefix(1);
        std::uint64_t bytes{};
        if(field.type=='P'||field.type=='Q'){
            if(field.count>1U||form.empty())throw std::invalid_argument("Invalid FITS heap descriptor");
            field.heap_type=form.front();form.remove_prefix(1);static_cast<void>(fits_table_element(field.heap_type));
            if(!form.empty()){
                if(form.size()<3U||form.front()!='('||form.back()!=')')throw std::invalid_argument("Invalid FITS heap maximum");
                field.maximum=fits_unsigned(form.substr(1,form.size()-2U));form={};
            }
            bytes=field.count*(field.type=='P'?8U:16U);
        }else bytes=fits_table_extent(field.type,field.count);
        if(!form.empty()||bytes>row_bytes-at)throw std::invalid_argument("Invalid FITS binary field extent");
        field.offset=static_cast<std::size_t>(at);field.bytes=static_cast<std::size_t>(bytes);at+=bytes;
        const auto name=h.values.find("TTYPE"+key);
        field.name=name==h.values.end()?"Field "+key:std::string(fits_string(name->second));
        fields.push_back(std::move(field));
    }
    if(at!=row_bytes)throw std::invalid_argument("FITS binary row width mismatch");
    return fields;
}
// Validate heap descriptors before reading a small prefix of the referenced array.
[[nodiscard]] inline std::string fits_heap_preview(File& file,const FitsBinaryField& field,
        std::span<const unsigned char> descriptor,std::uint64_t heap_start,std::uint64_t heap_bytes) {
    const unsigned n=field.type=='P'?4U:8U;
    const auto count=bigtiff::detail::number(descriptor.first(n),false),offset=bigtiff::detail::number(descriptor.last(n),false);
    const auto sign=std::uint64_t{1}<<(n*8U-1U);
    if((count&sign)||(offset&sign)||(field.maximum&&count>*field.maximum)||offset>heap_bytes)
        return "[invalid heap descriptor]";
    std::uint64_t bytes{};
    try{bytes=fits_table_extent(field.heap_type,count);}catch(const std::length_error&){return "[invalid heap descriptor]";}
    if(bytes>heap_bytes-offset)return "[invalid heap descriptor]";
    const auto shown=std::min<std::uint64_t>(count,field.heap_type=='A'?64U:16U);
    Bytes prefix(static_cast<std::size_t>(fits_table_extent(field.heap_type,shown)));
    file.read(heap_start+offset,prefix);
    return "count="+std::to_string(count)+"; heap offset="+std::to_string(offset)+"; "+fits_table_values(field.heap_type,count,prefix);
}
// Read a bounded ordinary BINTABLE preview from the validated HDU, never compressed table bytes.
inline void fits_report_binary_table(File& file,std::string& report,const FitsCards& h,
        std::uint64_t row_bytes,std::uint64_t rows,std::uint64_t data_bytes,std::stop_token stop) {
    // Enforce the report budget independently of the payload dimensions.
    const auto append=[&report](std::string_view s){
        if(s.size()>4U*1024U*1024U-report.size())throw std::length_error("FITS metadata listing exceeds 4 MiB budget");
        report.append(s);
    };
    if(row_bytes>65536U){append("Binary table values omitted: row exceeds 64 KiB budget.\n");return;}
    std::vector<FitsBinaryField> fields;std::uint64_t heap{};
    try{
        const auto main=fits_product(row_bytes,rows);heap=fits_optional_unsigned(h,"THEAP",main);
        if(heap<main||heap>data_bytes)throw std::invalid_argument("Invalid binary table heap");
        fields=fits_binary_fields(h,row_bytes);
    }catch(const std::invalid_argument&){append("Binary table values omitted: unsupported or invalid field schema.\n");return;}
    catch(const std::length_error&){append("Binary table values omitted: field extent exceeds budget.\n");return;}
    catch(const std::out_of_range&){append("Binary table values omitted: field extent exceeds budget.\n");return;}
    const auto shown=std::min<std::uint64_t>(rows,16U);
    append("Binary table values (raw stored values, no calibration; showing "+std::to_string(shown)+" of "+std::to_string(rows)+" rows; max 16 numeric/bit elements or 64 text bytes per field):\n");
    Bytes row(static_cast<std::size_t>(row_bytes));
    for(std::uint64_t i=0;i<shown;++i){
        cancel(stop);file.read(h.end+i*row_bytes,row);
        for(const auto& field:fields){
            const auto bytes=std::span<const unsigned char>(row).subspan(field.offset,field.bytes);
            append("Binary row "+std::to_string(i+1U)+" | "+field.name+" = ");
            if(!field.count)append("[]");
            else if(field.heap_type)append(fits_heap_preview(file,field,bytes,h.end+heap,data_bytes-heap));
            else append(fits_table_values(field.type,field.count,bytes));
            append("\n");
        }
    }
}
// Fold a 64-bit subtotal with end-around carry. Preserve both one's-complement zero encodings.
[[nodiscard]] inline std::uint32_t fits_fold(std::uint64_t total) noexcept {
    while (total>0xffffffffULL) total=(total&0xffffffffULL)+(total>>32U);
    return static_cast<std::uint32_t>(total);
}
// Sum aligned big-endian words in bounded chunks, including the original FITS padding.
[[nodiscard]] inline std::uint32_t fits_sum(File& file,std::uint64_t first,std::uint64_t end,std::stop_token stop) {
    if (end<first || (end-first)%4U) throw std::invalid_argument("Invalid FITS checksum span");
    Bytes buffer(static_cast<std::size_t>(std::min<std::uint64_t>(end-first,256U*1024U)));
    std::uint64_t total=0;
    while (first<end) {
        cancel(stop);
        const auto n=static_cast<std::size_t>(std::min<std::uint64_t>(end-first,buffer.size()));
        file.read(first,std::span<unsigned char>(buffer).first(n));
        // At most 65536 words plus a folded subtotal, strictly below 2^49.
        for (std::size_t i=0;i<n;i+=4U)
            total+=(std::uint32_t{buffer[i]}<<24U)|(std::uint32_t{buffer[i+1U]}<<16U)|
                (std::uint32_t{buffer[i+2U]}<<8U)|std::uint32_t{buffer[i+3U]};
        total=fits_fold(total);first+=n;
    }
    return static_cast<std::uint32_t>(total);
}
// Check optional integrity cards without conflating a matching sum with provenance.
inline void fits_report_sums(File& file,std::string& report,const FitsCards& h,std::uint64_t start,
        std::uint64_t end,std::uint64_t& remaining,std::stop_token stop) {
    const auto data_count=std::count(h.order.begin(),h.order.end(),"DATASUM");
    const auto hdu_count=std::count(h.order.begin(),h.order.end(),"CHECKSUM");
    if (!data_count && !hdu_count) return;
    std::string line;
    if (end-start>remaining) line="FITS checksums: not checked (inspection read budget).\n";
    else {
        remaining-=end-start;
        const auto data=fits_sum(file,h.end,end,stop);
        if (data_count) {
            std::string_view status="invalid keyword";
            if (data_count==1 && h.values.contains("DATASUM")) {
                auto text=trim(fits_required(h,"DATASUM"));
                if (text.size()>=2 && text.front()=='\'' && text.back()=='\'') text=trim(text.substr(1,text.size()-2U));
                std::uint32_t expected=0;
                const auto parsed=std::from_chars(text.data(),text.data()+text.size(),expected);
                if (parsed.ec==std::errc{} && parsed.ptr==text.data()+text.size()) status=expected==data?"match":"MISMATCH";
            }
            line+="DATASUM: ";line+=status;line+=" (computed "+std::to_string(data)+")\n";
        }
        if (hdu_count) {
            std::string_view status="invalid keyword";
            if (hdu_count==1 && h.values.contains("CHECKSUM")) {
                const auto text=trim(fits_required(h,"CHECKSUM"));
                // The encoded complement consists of exactly sixteen ASCII letters or digits.
                if (text.size()==18 && text.front()=='\'' && text.back()=='\'' &&
                    std::all_of(text.begin()+1,text.end()-1,[](char c) {
                        return (c>='a'&&c<='z') || (c>='A'&&c<='Z') || (c>='0'&&c<='9');
                    })) {
                    const auto header=fits_sum(file,start,h.end,stop);
                    status=fits_fold(static_cast<std::uint64_t>(header)+data)==0xffffffffU?"match":"MISMATCH";
                }
            }
            line+="CHECKSUM: ";line+=status;line+=" (whole HDU)\n";
        }
    }
    if (line.size()>4U*1024U*1024U-report.size()) throw std::length_error("FITS metadata listing exceeds 4 MiB budget");
    report+=line;
}
// Walk every bounded HDU. Enumerate image planes in file order; never treat tables as pixels.
[[nodiscard]] inline std::optional<FitsSelection> fits_scan(File& file,std::uint64_t wanted,std::stop_token stop,std::string* report=nullptr){
    if(file.size()%fits_block)throw std::invalid_argument("FITS file is not block aligned");
    std::optional<FitsSelection> selected;std::uint64_t total=0,index=0;
    std::uint64_t checksum_budget=256U*1024U*1024U;
    for(std::uint64_t start=0;start<file.size();++index){
        cancel(stop);if(index>=65536U)throw std::length_error("FITS HDU count exceeds budget");
        auto h=fits_cards(file,start,stop);const bool primary=index==0;
        if(primary&&fits_required(h,"SIMPLE")!="T")throw std::invalid_argument("Not a conforming FITS primary HDU");
        const auto type=primary?std::string_view{}:fits_string(fits_required(h,"XTENSION"));
        const auto bp=fits_bitpix(h,"BITPIX");const auto n=static_cast<unsigned>(std::abs(bp))/8U;
        const auto axes=fits_unsigned(fits_required(h,"NAXIS"));if(axes>999U)throw std::invalid_argument("Invalid FITS axis count");
        fits_order(h,primary,axes);
        const bool groups=h.values.contains("GROUPS")&&fits_required(h,"GROUPS")=="T";
        if(h.values.contains("GROUPS")&&fits_required(h,"GROUPS")!="T"&&fits_required(h,"GROUPS")!="F")throw std::invalid_argument("Invalid FITS GROUPS value");
        if(groups&&(!primary||axes<2U||fits_unsigned(fits_required(h,"NAXIS1"))!=0U))throw std::invalid_argument("Invalid FITS random groups structure");
        const auto pc=fits_optional_unsigned(h,"PCOUNT",0U),gc=fits_optional_unsigned(h,"GCOUNT",1U);
        if(!gc||pc>limit||(!groups&&(primary||type=="IMAGE")&&(pc!=0U||gc!=1U)))throw std::invalid_argument("Invalid FITS group counts");
        if(groups&&(!h.values.contains("PCOUNT")||!h.values.contains("GCOUNT")))throw std::invalid_argument("Missing FITS random group counts");
        std::uint64_t elements=axes?1U:0U,w=0,height=1,planes=1;
        for(std::uint64_t i=1;i<=axes;++i){
            const auto v=fits_unsigned(fits_required(h,"NAXIS"+std::to_string(i)));
            if(i==1U)w=v;else if(i==2U)height=v;else planes=fits_product(planes,v);
            if(!(groups&&i==1U))elements=fits_product(elements,v);
        }
        if(pc>limit-elements)throw std::length_error("FITS PCOUNT exceeds budget");
        const auto bytes=fits_product(fits_product(elements+pc,gc),n);
        const auto padded=(bytes+fits_block-1U)/fits_block*fits_block;
        range(h.end,padded,file.size());const auto next=h.end+padded;
        if(type=="TABLE"||type=="BINTABLE"){
            if(bp!=8||axes!=2U||gc!=1U||(type=="TABLE"&&pc!=0U))throw std::invalid_argument("Invalid FITS table structure");
        }
        if(padded!=bytes&&(primary||type=="IMAGE"||type=="TABLE"||type=="BINTABLE"))fits_padding(file,h.end+bytes,static_cast<std::size_t>(padded-bytes),type=="TABLE"?32U:0U);
        const bool compressed=type=="BINTABLE"&&h.values.contains("ZIMAGE")&&fits_required(h,"ZIMAGE")=="T";
        const bool image=!groups&&(primary||type=="IMAGE")&&axes&&elements;
        int image_bp=bp;
        if(compressed){
            // Count the image planes declared by the compressed HDU.
            const auto zaxes=fits_unsigned(fits_required(h,"ZNAXIS"));if(zaxes<1U||zaxes>999U)throw std::invalid_argument("Invalid compressed FITS axis count");
            image_bp=fits_bitpix(h,"ZBITPIX");w=fits_unsigned(fits_required(h,"ZNAXIS1"));height=zaxes>=2U?fits_unsigned(fits_required(h,"ZNAXIS2")):1U;planes=1;
            for(std::uint64_t i=3;i<=zaxes;++i)planes=fits_product(planes,fits_unsigned(fits_required(h,"ZNAXIS"+std::to_string(i))));
        }
        if(report){
            fits_report_header(file,*report,index,start,h.end,bytes,
                primary?std::string_view("PRIMARY"):type,(image||compressed)&&w&&height?planes:0U,stop);
            fits_report_sums(file,*report,h,start,next,checksum_budget,stop);
            if(type=="TABLE")fits_report_ascii_table(file,*report,h,w,height,stop);
            if(type=="BINTABLE"){
                if(compressed||(h.values.contains("ZTABLE")&&fits_required(h,"ZTABLE")=="T")){
                    constexpr std::string_view note="Compressed table/image: encoded table values are not previewed.\n";
                    if(note.size()>4U*1024U*1024U-report->size())throw std::length_error("FITS metadata listing exceeds 4 MiB budget");
                    report->append(note);
                }
                else fits_report_binary_table(file,*report,h,w,height,bytes,stop);
            }
        }
        if((image||compressed)&&w&&height&&planes){
            if(planes>std::numeric_limits<unsigned>::max()-total)throw std::length_error("FITS image plane count exceeds budget");
            if(!selected&&wanted>=total&&wanted-total<planes){
                if(w>max_dimension||height>max_dimension)throw std::length_error("FITS image dimensions exceed limit");
                const auto raw=fits_sample(image_bp,{false,0});Layout l{static_cast<int>(w),static_cast<int>(height),raw};
                const auto plane=wanted-total;
                const auto offset=compressed?0U:fits_product(plane,extent(l));
                if(!compressed)range(offset,extent(l),bytes);
                bool metadata=h.commentary||!primary||axes!=2U||planes!=1U;
                for(const auto& item:h.values)if(item.first!="SIMPLE"&&item.first!="BITPIX"&&item.first!="NAXIS"&&item.first!="NAXIS1"&&item.first!="NAXIS2"&&item.first!="BSCALE"&&item.first!="BZERO")metadata=true;
                selected.emplace(FitsSelection{std::move(h),l,index,plane,planes,bytes,offset,0U,image_bp,compressed,metadata});
            }
            total+=planes;
        }
        start=next;
    }
    if(report){
        const auto summary="\nTotal HDUs: "+std::to_string(index)+"; total image planes: "+std::to_string(total)+"\n";
        if(report->size()>4U*1024U*1024U||summary.size()>4U*1024U*1024U-report->size())throw std::length_error("FITS metadata listing exceeds 4 MiB budget");
        report->append(summary);
    }
    if(selected){selected->frames=static_cast<unsigned>(total);selected->metadata=selected->metadata||index!=1U;}
    else if(!report)throw std::invalid_argument(total?"FITS image plane index outside range":"FITS contains no supported image array (table/random groups only)");
    return selected;
}
// Require an actual selected image for the native pixel-processing path.
[[nodiscard]] inline FitsSelection fits_select(File& file,std::uint64_t wanted,std::stop_token stop){
    auto selected=fits_scan(file,wanted,stop);return std::move(selected.value());
}
// Keep physical calibration separate from the exact stored sample representation.
struct FitsCalibration {Sample sample{};double scale=1.0,zero=0.0;std::optional<std::uint64_t> blank;};
// Recognize exact FITS unsigned mappings and retain raw calibration for display-only inputs.
[[nodiscard]] inline FitsCalibration fits_calibration(const FitsCards& h,int bitpix,bool display){
    FitsCalibration c;c.sample=fits_sample(bitpix,{false,0});
    const auto s=h.values.find("BSCALE"),z=h.values.find("BZERO"),b=h.values.find("BLANK");
    if(s!=h.values.end())c.scale=fits_real(s->second);
    if(z!=h.values.end())c.zero=fits_real(z->second);
    if(c.scale==0.0)throw std::invalid_argument("Zero FITS BSCALE");
    bool exact=false;
    try{
        if(s==h.values.end()||integer(s->second)==std::pair{false,std::uint64_t{1}}){
            c.sample=fits_sample(bitpix,z==h.values.end()?std::pair{false,std::uint64_t{0}}:integer(z->second));exact=true;
        }
    }catch(const std::invalid_argument&){}catch(const std::out_of_range&){}
    if(exact){c.scale=1.0;c.zero=0.0;}else if(!display)throw std::invalid_argument("Nonunit or noncanonical FITS calibration requires display import; native conversion refused");
    if(b!=h.values.end()&&bitpix>0){
        const auto [negative,n]=integer(b->second);const auto bits=static_cast<unsigned>(bitpix);
        const auto mask=bits==64U?std::numeric_limits<std::uint64_t>::max():(std::uint64_t{1}<<bits)-1U;
        const auto sign=std::uint64_t{1}<<(bits-1U);
        if((bits==8U&&(negative||n>255U))||(bits!=8U&&((negative&&n>sign)||(!negative&&n>=sign))))throw std::invalid_argument("FITS BLANK outside stored sample domain");
        auto code=(negative?std::uint64_t{0}-n:n)&mask;if(biased(c.sample))code^=sign;c.blank=code;
    }
    return c;
}
// Read one selected native plane; preserve the complete input on identity copies.
class Fits {
    File file_;Layout layout_{};std::uint64_t data_{};bool metadata_{};unsigned frames_{};
    FitsCalibration calibration_;
public:
    // Keep exact unsigned bias mappings. Arbitrary calibration is display-only, never a native derivative.
    Fits(File file,FitsSelection selected,bool display=false):file_(std::move(file)),layout_(selected.layout),data_(selected.cards.end+selected.plane_offset),metadata_(selected.metadata),frames_(selected.frames),calibration_(fits_calibration(selected.cards,selected.bitpix,display)){
        layout_.sample=calibration_.sample;
    }
    // Return the native logical sample layout.
    [[nodiscard]] Layout layout()const noexcept{return layout_;}
    // Indicate lost metadata and unselected arrays on derivative output.
    [[nodiscard]] bool metadata()const noexcept{return metadata_;}
    // Count all enumerated image planes for the display warning.
    [[nodiscard]] unsigned frames()const noexcept{return frames_;}
    // Return the residual physical scale for display, after exact bias normalization.
    [[nodiscard]] double scale()const noexcept{return calibration_.scale;}
    // Return the residual physical offset for display, after exact bias normalization.
    [[nodiscard]] double zero()const noexcept{return calibration_.zero;}
    // Return the exact undefined integer code in the normalized row representation.
    [[nodiscard]] std::optional<std::uint64_t> blank()const noexcept{return calibration_.blank;}
    // Copy every HDU, preserving all cards, planes and tables verbatim.
    void copy(std::ostream& out,std::stop_token stop){copy_bytes(file_,out,stop);}
    // Read one selected native row without changing its sample precision.
    void row(int y,std::span<unsigned char> dst){row_check(layout_,y,dst.size());file_.read(data_+static_cast<std::uint64_t>(y)*dst.size(),dst);from_fits(dst,layout_.sample);}
};
// Read one selected plane of an unquantized tiled compressed FITS image.
class FitsCompressed {
    File file_;Layout layout_{};bool metadata_{},shuffle_{},rice_{};unsigned rice_block_=32,frames_=1;std::stop_token stop_;FitsCalibration calibration_;
    std::uint64_t tw_{},th_{},nx_{},ny_{},base_tile_{},local_plane_{};
    // Store only nontrivial higher dimensions; unit axes do not change indexing.
    struct Axis {std::uint64_t length,tile,grid;};
    std::vector<Axis> higher_;
    // Describe one checked compressed tile payload.
    struct Tile {std::uint64_t at;std::size_t size;};
    std::vector<Tile> tiles_;Bytes packed_,decoded_,scratch_;std::size_t cached_=std::numeric_limits<std::size_t>::max();
    // Return the clipped logical tile dimensions; FITS edges have no tile padding.
    [[nodiscard]] std::pair<std::uint64_t,std::uint64_t> tile_shape(std::size_t i)const{return {std::min(tw_,static_cast<std::uint64_t>(layout_.width)-(i%nx_)*tw_),std::min(th_,static_cast<std::uint64_t>(layout_.height)-(i/nx_%ny_)*th_)};}
    // Compute the number of clipped higher-axis planes in a particular tile.
    [[nodiscard]] std::uint64_t tile_planes(std::size_t i)const noexcept{
        std::uint64_t planes=1,index=i/(nx_*ny_);
        for(const auto& a:higher_){planes*=std::min(a.tile,a.length-(index%a.grid)*a.tile);index/=a.grid;}
        return planes;
    }
    // Restore one exact tile, reversing GZIP_2 byte planes before FITS normalization.
    void block(std::size_t i){
        if(cached_==i)return;
        cancel(stop_);const auto t=tiles_.at(i);const auto [w,h]=tile_shape(i);const auto n=width(layout_.sample);const auto samples=static_cast<std::size_t>(w*h*tile_planes(i));decoded_.resize(samples*n);packed_.resize(t.size);file_.read(t.at,packed_);
        if(rice_)compression::unrice(packed_,decoded_,n,rice_block_,stop_);
        else if(shuffle_&&n>1U){scratch_.resize(decoded_.size());gunzip(packed_,scratch_,stop_);for(std::size_t x=0;x<samples;++x)for(unsigned b=0;b<n;++b)decoded_[x*n+b]=scratch_[static_cast<std::size_t>(b)*samples+x];}
        else gunzip(packed_,decoded_,stop_);
        from_fits(decoded_,layout_.sample);cached_=i;
    }
public:
    // Validate the primary HDU, one-column P/Q descriptor table, heap and exact tile grid.
    FitsCompressed(File file,FitsSelection selected,std::stop_token stop,bool display=false):file_(std::move(file)),frames_(selected.frames),stop_(stop){
        using bigtiff::detail::number;
        const auto primary=fits_cards(file_,0,stop);const auto& h=selected.cards;
        const bool standard_pair=selected.hdu==1U&&fits_unsigned(fits_required(primary,"NAXIS"))==0U&&
            h.end+(selected.data_bytes+fits_block-1U)/fits_block*fits_block==file_.size();
        metadata_=!standard_pair||frames_!=1U||primary.commentary||h.commentary;
        for(const auto& item:primary.values)if(item.first!="SIMPLE"&&item.first!="BITPIX"&&item.first!="NAXIS"&&item.first!="EXTEND")metadata_=true;
        // Retrieve mandatory values by exact keyword.
        const auto val=[&](std::string_view key){return fits_required(h,key);};
        // Parse a mandatory nonnegative structural integer.
        const auto num=[&](std::string_view key){return fits_unsigned(val(key));};
        if(fits_string(val("XTENSION"))!="BINTABLE"||num("BITPIX")!=8U||num("NAXIS")!=2U||num("GCOUNT")!=1U||num("TFIELDS")!=1U||val("ZIMAGE")!="T"||fits_string(val("TTYPE1"))!="COMPRESSED_DATA")throw std::invalid_argument("Unsupported FITS compressed table layout");
        const auto method=fits_string(val("ZCMPTYPE"));if(method!="GZIP_1"&&method!="GZIP_2"&&method!="RICE_1"&&method!="RICE_ONE")throw std::invalid_argument("Unsupported FITS tile compression");shuffle_=method=="GZIP_2";rice_=method=="RICE_1"||method=="RICE_ONE";
        const auto [neg,bp]=integer(val("ZBITPIX"));if(bp>64U)throw std::invalid_argument("Invalid ZBITPIX");
        const auto q=h.values.find("ZQUANTIZ");if((neg&&q==h.values.end())||(q!=h.values.end()&&fits_string(q->second)!="NONE")||h.values.contains("ZSCALE")||h.values.contains("ZZERO")||h.values.contains("TSCAL1")||h.values.contains("TZERO1")||h.values.contains("TNULL1"))throw std::invalid_argument("Quantized or scaled compressed FITS table unsupported");
        calibration_=fits_calibration(h,neg?-static_cast<int>(bp):static_cast<int>(bp),display);layout_.sample=calibration_.sample;
        const auto axes=num("ZNAXIS");if(!axes||axes>999U)throw std::invalid_argument("Invalid FITS compressed axis count");
        layout_.width=dimension(val("ZNAXIS1"));layout_.height=axes>=2U?dimension(val("ZNAXIS2")):1;(void)extent(layout_);
        metadata_=metadata_||axes!=2U;
        for(const auto& item:h.values){
            const auto key=std::string_view(item.first);const auto prefix=key.starts_with("ZNAXIS")?std::string_view("ZNAXIS"):key.starts_with("ZTILE")?std::string_view("ZTILE"):std::string_view{};
            if(prefix.empty()||key=="ZNAXIS")continue;
            const auto suffix=key.substr(prefix.size());unsigned axis{};const auto r=std::from_chars(suffix.data(),suffix.data()+suffix.size(),axis);
            if(suffix.empty()||suffix.front()=='0'||r.ec!=std::errc{}||r.ptr!=suffix.data()+suffix.size()||!axis||axis>axes)throw std::invalid_argument("Unexpected compressed FITS axis card");
        }
        if(rice_){
            if(floating(layout_.sample)||width(layout_.sample)>4U)throw std::invalid_argument("FITS Rice requires 8/16/32-bit integer samples");
            unsigned bytepix=4;bool have_block=false,have_bytes=false;
            for(unsigned index=1;index<=9U;++index){const auto suffix=std::to_string(index);const auto key=h.values.find("ZNAME"+suffix),v=h.values.find("ZVAL"+suffix);if(key==h.values.end()&&v==h.values.end())continue;
                if(key==h.values.end()||v==h.values.end())throw std::invalid_argument("Unpaired FITS Rice parameter");
                const auto name=fits_string(key->second);const auto n=fits_unsigned(v->second);
                if(name=="BLOCKSIZE"&&!have_block&&(n==16U||n==32U)){rice_block_=static_cast<unsigned>(n);have_block=true;}
                else if(name=="BYTEPIX"&&!have_bytes&&(n==1U||n==2U||n==4U)){bytepix=static_cast<unsigned>(n);have_bytes=true;}
                else throw std::invalid_argument("Unsupported FITS Rice parameter");}
            if(bytepix!=width(layout_.sample))throw std::invalid_argument("FITS Rice byte width mismatch");
        }
        for(const auto& item:h.values){const auto k=std::string_view(item.first);if(k.starts_with("ZNAME")||k.starts_with("ZVAL")){if(!rice_||k.size()!=(k.starts_with("ZNAME")?6U:5U)||k.back()<'1'||k.back()>'9')throw std::invalid_argument("Unsupported FITS codec parameter");}}

        // Clip the requested tile to the axis length; last tiles may contain fewer samples.
        const auto axis=[&](std::uint64_t i,std::uint64_t length,std::uint64_t fallback){
            const auto key="ZTILE"+std::to_string(i);const auto size=fits_optional_unsigned(h,key,fallback);
            if(!size||!length)throw std::invalid_argument("Invalid FITS compressed tile size");
            return std::min(size,length);
        };
        tw_=axis(1U,static_cast<unsigned>(layout_.width),static_cast<unsigned>(layout_.width));
        th_=axes>=2U?axis(2U,static_cast<unsigned>(layout_.height),1U):1U;
        nx_=1U+(static_cast<unsigned>(layout_.width)-1U)/tw_;ny_=1U+(static_cast<unsigned>(layout_.height)-1U)/th_;
        auto count=nx_*ny_,tile_bytes=fits_product(fits_product(tw_,th_),width(layout_.sample));
        std::uint64_t plane=selected.plane,local_stride=1;
        for(std::uint64_t i=3;i<=axes;++i){
            const auto length=num("ZNAXIS"+std::to_string(i));const auto tile=axis(i,length,1U);
            const auto grid=1U+(length-1U)/tile;
            if(length>1U){
                const auto coord=plane%length,group=coord/tile,local=coord%tile;
                base_tile_+=fits_product(group,count);
                local_plane_+=fits_product(local,local_stride);
                local_stride=fits_product(local_stride,std::min(tile,length-group*tile));
                higher_.push_back({length,tile,grid});
            }
            plane/=length;count=fits_product(count,grid);tile_bytes=fits_product(tile_bytes,tile);
            if(count>bigtiff::block_limit||tile_bytes>compression::block_budget)throw std::length_error("FITS compressed grid or block exceeds budget");
        }
        if(plane||count>bigtiff::block_limit||tile_bytes>compression::block_budget||num("NAXIS2")!=count)throw std::invalid_argument("Invalid FITS compressed tile count or extent");
        auto form=fits_string(val("TFORM1"));if(form.starts_with('1'))form.remove_prefix(1);const bool wide=form.starts_with("QB");
        if(!wide&&!form.starts_with("PB"))throw std::invalid_argument("FITS compressed table requires P/Q byte descriptors");
        form.remove_prefix(2);if(!form.empty()){if(form.size()<3U||form.front()!='('||form.back()!=')')throw std::invalid_argument("Invalid FITS descriptor maximum");(void)fits_unsigned(form.substr(1,form.size()-2U));}
        const unsigned field=wide?8U:4U;const auto stride=2U*field;if(num("NAXIS1")!=stride)throw std::invalid_argument("Invalid FITS descriptor width");
        const auto table_bytes=count*stride,pc=num("PCOUNT");if(pc>limit-table_bytes)throw std::length_error("FITS heap exceeds budget");const auto data_bytes=table_bytes+pc;
        const auto theap=h.values.find("THEAP");const auto heap=theap==h.values.end()?table_bytes:fits_unsigned(theap->second);
        if(heap<table_bytes||heap>data_bytes)throw std::invalid_argument("Invalid FITS heap offset");
        const auto padded=(data_bytes+fits_block-1U)/fits_block*fits_block;
        if(padded!=((selected.data_bytes+fits_block-1U)/fits_block*fits_block)||data_bytes!=selected.data_bytes)throw std::invalid_argument("Inconsistent FITS compressed table extent");
        range(h.end,padded,file_.size());
        std::array<unsigned char,fits_block> padding{};const auto pad=static_cast<std::size_t>(padded-data_bytes);if(pad){file_.read(h.end+data_bytes,std::span<unsigned char>(padding).first(pad));if(std::any_of(padding.begin(),padding.begin()+static_cast<std::ptrdiff_t>(pad),[](unsigned char v){return v!=0;}))throw std::invalid_argument("Invalid FITS table padding");}
        std::vector<std::pair<std::uint64_t,std::uint64_t>> intervals;tiles_.reserve(static_cast<std::size_t>(count));intervals.reserve(static_cast<std::size_t>(count));
        for(std::uint64_t i=0;i<count;++i){cancel(stop);std::array<unsigned char,16> bytes{};auto b=std::span<unsigned char>(bytes).first(stride);file_.read(h.end+i*stride,b);const auto size=number(b.first(field),false),offset=number(b.subspan(field),false);const auto signed_max=(std::uint64_t{1}<<(field*8U-1U))-1U;
            if(size<(rice_?width(layout_.sample)+1U:18U)||size>compression::block_budget+1048576U||size>signed_max||offset>signed_max)throw std::invalid_argument("Invalid FITS compressed tile descriptor");
            range(offset,size,data_bytes-heap);tiles_.push_back({h.end+heap+offset,static_cast<std::size_t>(size)});intervals.emplace_back(offset,offset+size);}
        std::sort(intervals.begin(),intervals.end());std::uint64_t end=0;for(const auto& item:intervals){if(item.first<end)throw std::invalid_argument("Overlapping FITS compressed tiles");if(item.first!=end)metadata_=true;end=item.second;}if(end!=data_bytes-heap||heap!=table_bytes)metadata_=true;
        constexpr std::array<std::string_view,23> structural{"XTENSION","BITPIX","NAXIS","NAXIS1","NAXIS2","PCOUNT","GCOUNT","TFIELDS","TTYPE1","TFORM1","THEAP","ZIMAGE","ZBITPIX","ZNAXIS","ZNAXIS1","ZNAXIS2","ZTILE1","ZTILE2","ZCMPTYPE","ZQUANTIZ","BSCALE","BZERO","ZSIMPLE"};
        for(const auto& item:h.values)if(std::find(structural.begin(),structural.end(),item.first)==structural.end()&&!(rice_&&(item.first.starts_with("ZNAME")||item.first.starts_with("ZVAL"))))metadata_=true;
    }
    // Return the exact unquantized scientific sample domain.
    [[nodiscard]] Layout layout()const noexcept{return layout_;}
    // Count image planes in the enclosing file.
    [[nodiscard]] unsigned frames()const noexcept{return frames_;}
    // Return the residual physical scale for display.
    [[nodiscard]] double scale()const noexcept{return calibration_.scale;}
    // Return the residual physical offset for display.
    [[nodiscard]] double zero()const noexcept{return calibration_.zero;}
    // Return the undefined integer code in the normalized row representation.
    [[nodiscard]] std::optional<std::uint64_t> blank()const noexcept{return calibration_.blank;}
    // Indicate ancillary cards and opaque gaps that a derivative would discard.
    [[nodiscard]] bool metadata()const noexcept{return metadata_;}
    // Validate all tile CRCs and preserve the original bytes.
    void copy(std::ostream& out,std::stop_token stop){for(std::size_t i=0;i<tiles_.size();++i){cancel(stop);block(i);}copy_bytes(file_,out,stop);}
    // Read one logical row across clipped FITS tiles without changing sample bits.
    void row(int y,std::span<unsigned char> dst){row_check(layout_,y,dst.size());const auto yy=static_cast<std::uint64_t>(y);const auto n=width(layout_.sample);for(std::uint64_t x=0;x<nx_;++x){const auto i=static_cast<std::size_t>(base_tile_+(yy/th_)*nx_+x);block(i);const auto [w,h]=tile_shape(i);const auto bytes=static_cast<std::size_t>(w*n);std::copy_n(decoded_.data()+static_cast<std::size_t>(local_plane_*h+yy%th_)*bytes,bytes,dst.data()+static_cast<std::size_t>(x*tw_*n));}}
};
// Single-page monochrome TIFF reader with validated strips or tiles and bounded codecs.
class Tiff {
    bigtiff::detail::Reader file_;Layout layout_{};bool metadata_{};bool tiled_{};
    std::uint64_t rows_{},tw_{},th_{},compression_=1,predictor_=1;
    std::vector<std::uint64_t> offsets_,counts_;Bytes compressed_,decoded_,predictor_scratch_;
    std::size_t cached_=std::numeric_limits<std::size_t>::max();std::stop_token stop_;
    // Compute the exact uncompressed block size, including tile padding.
    [[nodiscard]] std::uint64_t block_bytes(std::size_t index)const {
        return (tiled_?tw_*th_:static_cast<std::uint64_t>(layout_.width)*std::min(rows_,static_cast<std::uint64_t>(layout_.height)-index*rows_))*width(layout_.sample);
    }
    // Decode one independently compressed block and cache it for sequential row reads.
    void block(std::size_t index){
        if(cached_==index)return;
        cancel(stop_);const auto expected=block_bytes(index);compressed_.resize(static_cast<std::size_t>(counts_.at(index)));decoded_.resize(static_cast<std::size_t>(expected));
        file_.read(offsets_.at(index),compressed_);
        if(compression_==32773U)compression::unpack_bits(compressed_,decoded_,static_cast<std::size_t>(tiled_?tw_:layout_.width)*width(layout_.sample),stop_);
        else if(compression_==5U)compression::unlzw(compressed_,decoded_,stop_);
        else cs::inflate_exact(compressed_,decoded_,false,stop_);
        // Undo integer or floating byte-plane differencing before cropping a tile fragment.
        if(predictor_!=1U){const auto n=width(layout_.sample);const auto stride=static_cast<std::size_t>(tiled_?tw_:layout_.width)*n;
            for(std::size_t at=0;at<decoded_.size();at+=stride){cancel(stop_);auto row=std::span<unsigned char>(decoded_).subspan(at,stride);
                if(predictor_==2U)compression::undo_predictor(row,n,file_.little());
                else compression::undo_float_predictor(row,n,file_.little(),predictor_scratch_);}}
        cached_=index;
    }
    // Read a contiguous fragment in stored file byte order.
    void fragment(std::size_t index,std::uint64_t offset,std::span<unsigned char> dst){
        if(compression_==1U)file_.read(offsets_.at(index)+offset,dst);
        else {block(index);range(offset,dst.size(),decoded_.size());std::copy_n(decoded_.data()+static_cast<std::size_t>(offset),dst.size(),dst.data());}
    }
public:
    // Reuse directory/range validation; allow explicit integer and binary floating samples.
    explicit Tiff(const std::filesystem::path& path,std::stop_token stop):file_(path),stop_(stop) {
        using namespace bigtiff::detail;std::vector<Interval> ranges;const auto entries=directory(file_,ranges);
        // Read one optional scalar tag with a defined default.
        const auto tag=[&](unsigned t,std::uint64_t fallback=0){return scalar(file_,entries,t,fallback);};
        const auto w=tag(256),h=tag(257),bits=tag(258,1),format=tag(339,1);
        compression_=tag(259,1);predictor_=tag(317,1);
        if(w<1||h<1||w>max_dimension||h>max_dimension||tag(277,1)!=1||tag(262)!=1||(compression_!=1&&compression_!=5&&compression_!=8&&compression_!=32946&&compression_!=32773)||tag(284,1)!=1||tag(274,1)!=1||tag(266,1)!=1||(predictor_!=1&&!(((predictor_==2&&format!=3)||(predictor_==3&&format==3))&&(compression_==5||compression_==8||compression_==32946)))||tag(254,0)!=0||tag(255,1)!=1)
            throw std::invalid_argument("Scientific TIFF requires supported compression and top-left MinIsBlack monochrome samples");
        if(format==1&&(bits==8||bits==16||bits==32||bits==64))layout_.sample=bits==8?Sample::U8:bits==16?Sample::U16:bits==32?Sample::U32:Sample::U64;
        else if(format==2&&(bits==8||bits==16||bits==32||bits==64))layout_.sample=bits==8?Sample::I8:bits==16?Sample::I16:bits==32?Sample::I32:Sample::I64;
        else if(format==3&&(bits==16||bits==32||bits==64))layout_.sample=bits==16?Sample::F16:bits==32?Sample::F32:Sample::F64;
        else throw std::invalid_argument("Unsupported scientific TIFF sample encoding");
        layout_.width=static_cast<int>(w);layout_.height=static_cast<int>(h);(void)extent(layout_);
        for(unsigned t:{301U,320U,330U,338U,32997U,32998U})if(find(entries,t))throw std::invalid_argument("Unsupported scientific TIFF layout or transfer function");
        tiled_=find(entries,322)||find(entries,323)||find(entries,324)||find(entries,325);
        std::uint64_t count=0;if(tiled_){if(find(entries,273)||find(entries,278)||find(entries,279))throw std::invalid_argument("Mixed TIFF strips and tiles");tw_=tag(322);th_=tag(323);if(!tw_||!th_||tw_>1024||th_>1024||tw_%16||th_%16)throw std::invalid_argument("Invalid scientific TIFF tile size");count=((w+tw_-1)/tw_)*((h+th_-1)/th_);}
        else{
            // BigTIFF permits a wide integer count; clamp before the ceiling division.
            const auto* strip_rows=find(entries,278);rows_=strip_rows?integers(file_,strip_rows,1,true).front():0xffffffffU;
            if(!rows_)throw std::invalid_argument("Invalid scientific TIFF strip rows");
            rows_=std::min(rows_,h);count=1U+(h-1U)/rows_;
        }
        if(!count||count>bigtiff::block_limit)throw std::length_error("Scientific TIFF block count outside budget");
        offsets_=integers(file_,find(entries,tiled_?324:273),static_cast<std::size_t>(count),true);
        counts_=integers(file_,find(entries,tiled_?325:279),static_cast<std::size_t>(count),true);
        for(std::size_t i=0;i<counts_.size();++i){
            cancel(stop);const auto expected=block_bytes(i);
            if(!counts_[i]||(compression_==1&&counts_[i]!=expected))throw std::invalid_argument("Scientific TIFF block length mismatch");
            if(compression_!=1&&(counts_[i]>compression::block_budget||expected>compression::block_budget))throw std::length_error("Compressed scientific TIFF block exceeds budget");
            range(offsets_[i],counts_[i],file_.size());ranges.push_back({offsets_[i],offsets_[i]+counts_[i],true});
        }
        validate_ranges(ranges);
        // Unknown/ancillary tags require an explicit loss decision for a derivative.
        constexpr std::array<unsigned,17> structural{254,255,256,257,258,259,262,266,273,274,277,278,279,284,317,322,323};
        for(const auto& e:entries)if(e.tag!=324&&e.tag!=325&&e.tag!=339&&std::find(structural.begin(),structural.end(),e.tag)==structural.end())metadata_=true;
    }
    // Return the exact sample domain, including the half-float TIFF convention.
    [[nodiscard]] Layout layout()const noexcept{return layout_;}
    // Report ancillary TIFF tags not represented in a newly encoded derivative.
    [[nodiscard]] bool metadata()const noexcept{return metadata_;}
    // Distinguish classic TIFF from BigTIFF before an identity copy.
    [[nodiscard]] bool big()const noexcept{return file_.field_width()==8U;}
    // Preserve all validated BigTIFF bytes on identity copies.
    void copy(std::ostream& out,std::stop_token stop){
        if(compression_!=1)for(std::size_t i=0;i<counts_.size();++i){cancel(stop);block(i);}
        copy_bytes(file_,out,stop);
    }
    // Read a contiguous row using bounded tile fragments or a strip offset.
    void row(int y,std::span<unsigned char> dst){
        row_check(layout_,y,dst.size());const auto n=width(layout_.sample);const auto yy=static_cast<std::uint64_t>(y);
        if(!tiled_)fragment(static_cast<std::size_t>(yy/rows_),(yy%rows_)*dst.size(),dst);
        else{const auto w=static_cast<std::uint64_t>(layout_.width),cols=(w+tw_-1)/tw_;for(std::uint64_t x=0;x<w;x+=tw_){const auto i=(yy/th_)*cols+x/tw_;fragment(static_cast<std::size_t>(i),(yy%th_)*tw_*n,dst.subspan(static_cast<std::size_t>(x*n),static_cast<std::size_t>(std::min(tw_,w-x)*n)));}}
        if(!file_.little())swap_order(dst,n);
    }
};
// Read the explicitly versioned packed native monochrome plane, including FP8 E5M2.
class Packed {
    File file_;Layout layout_{};
public:
    // Reject invalid reserved bytes, unknown encodings and trailing/truncated data.
    explicit Packed(const std::filesystem::path& path):file_(path){std::array<unsigned char,24> h{};file_.read(0,h);if(!std::equal(h.begin(),h.begin()+8,"BPSMONO1"))throw std::invalid_argument("Invalid packed scientific signature");
        const auto s=std::span<const unsigned char>(h);const auto w=bigtiff::detail::number(s.subspan(8,4),true),v=bigtiff::detail::number(s.subspan(12,4),true);
        if(w>max_dimension||v>max_dimension||std::any_of(h.begin()+17,h.end(),[](unsigned char c){return c!=0;}))throw std::invalid_argument("Invalid packed scientific header");
        layout_={static_cast<int>(w),static_cast<int>(v),static_cast<Sample>(h[16])};if(extent(layout_)+h.size()!=file_.size())throw std::invalid_argument("Invalid packed scientific length");}
    // Return the encoded type and geometry.
    [[nodiscard]] Layout layout()const noexcept{return layout_;}
    // Packed v1 has no ancillary metadata; do not imply that it stores WCS.
    [[nodiscard]] bool metadata()const noexcept{return false;}
    // Copy an unchanged packed plane without reinterpretation.
    void copy(std::ostream& out,std::stop_token stop){copy_bytes(file_,out,stop);}
    // Read one canonical little-endian row.
    void row(int y,std::span<unsigned char> dst){row_check(layout_,y,dst.size());file_.read(24U+static_cast<std::uint64_t>(y)*dst.size(),dst);}
};
// Parse the restricted primitive-array dictionary without evaluating Python expressions.
class NpyHeader {
    std::string_view text_;
    std::size_t pos_{};
    // Skip only ASCII whitespace in the header grammar.
    void ws() noexcept {
        while(pos_<text_.size() && std::string_view(" \t\r\n").find(text_[pos_])!=std::string_view::npos)++pos_;
    }
public:
    // Borrow the bounded header for one synchronous parse.
    explicit NpyHeader(std::string_view text):text_(text){}
    // Consume a literal token at the current grammar position.
    bool take(std::string_view token) noexcept {
        ws();if(!text_.substr(pos_).starts_with(token))return false;
        pos_+=token.size();return true;
    }
    // Require one literal punctuation or keyword token.
    void expect(std::string_view token){if(!take(token))throw std::invalid_argument("Invalid NPY header grammar");}
    // Read a short quoted ASCII key or scalar dtype descriptor.
    [[nodiscard]] std::string_view quoted(){
        ws();if(pos_==text_.size()||(text_[pos_]!='\''&&text_[pos_]!='"'))throw std::invalid_argument("Expected NPY quoted field");
        const char quote=text_[pos_++];const auto start=pos_;
        while(pos_<text_.size()&&text_[pos_]!=quote){const auto c=static_cast<unsigned char>(text_[pos_++]);if(c<32||c>126||c=='\\')throw std::invalid_argument("Unsupported NPY quoted field");}
        if(pos_==text_.size())throw std::invalid_argument("Unterminated NPY field");
        const auto result=text_.substr(start,pos_-start);++pos_;return result;
    }
    // Read a positive image dimension without accepting expressions or signs.
    [[nodiscard]] int dim(){
        ws();const auto begin=text_.data()+pos_;int value{};
        const auto parsed=std::from_chars(begin,text_.data()+text_.size(),value);
        if(parsed.ec!=std::errc{}||value<1||value>max_dimension)throw std::invalid_argument("Invalid NPY dimension");
        pos_=static_cast<std::size_t>(parsed.ptr-text_.data());return value;
    }
    // Reject content after the closed dictionary except padding whitespace.
    void finish(){ws();if(pos_!=text_.size())throw std::invalid_argument("Trailing NPY header content");}
};
// One native NPY plane with explicit byte order and array order.
struct ArrayInfo {
    Layout layout{};std::uint64_t data{},stride=1;unsigned planes=1;
    std::vector<int> shape;bool little=true;bool fortran=false;
};
// Map only standard primitive NumPy integer and IEEE float encodings.
[[nodiscard]] inline Sample npy_sample(std::string_view d){
    if(d.size()!=3||(d[0]!='<'&&d[0]!='>'&&d[0]!='|'))throw std::invalid_argument("Unsupported NPY dtype");
    if(d[0]=='|'&&d[2]!='1')throw std::invalid_argument("Missing NPY byte order");
    constexpr std::array<std::string_view,12> names{"u1","u2","u4","u8","i1","i2","i4","i8","","f2","f4","f8"};
    for(std::size_t i=0;i<names.size();++i)if(d.substr(1)==names[i])return static_cast<Sample>(i+1);
    throw std::invalid_argument("Unsupported NPY primitive sample type");
}
// Validate the primitive array and select a logical plane over its final two axes.
template<class Reader> [[nodiscard]] inline ArrayInfo npy_info(Reader& file,std::uint64_t plane=0){
    std::array<unsigned char,12> h{};file.read(0,std::span<unsigned char>(h).first(8));
    constexpr std::array<unsigned char,6> magic{147,'N','U','M','P','Y'};
    if(!std::equal(magic.begin(),magic.end(),h.begin())||h[7]!=0||h[6]<1||h[6]>3)throw std::invalid_argument("Unsupported NPY signature/version");
    const std::size_t prefix=h[6]==1?10:12;file.read(8,std::span<unsigned char>(h).subspan(8,prefix-8));
    const auto len=bigtiff::detail::number(std::span<const unsigned char>(h).subspan(8,prefix-8),true);
    if(!len||len>header_limit||(prefix+len)%16U!=0)throw std::invalid_argument("Invalid NPY header extent/alignment");
    std::string header(static_cast<std::size_t>(len),'\0');file.read(prefix,{reinterpret_cast<unsigned char*>(header.data()),header.size()});
    if(header.back()!='\n')throw std::invalid_argument("NPY header lacks newline");
    NpyHeader p(header);ArrayInfo info;unsigned seen=0;p.expect("{");
    for(;;){
        if(p.take("}"))break;
        const auto key=p.quoted();p.expect(":");unsigned bit=0;
        if(key=="descr"){bit=1;const auto d=p.quoted();info.layout.sample=npy_sample(d);info.little=d.front()!='>';}
        else if(key=="fortran_order"){bit=2;if(p.take("True"))info.fortran=true;else p.expect("False");}
        else if(key=="shape"){
            bit=4;p.expect("(");
            // Python singleton tuples require a comma; scalar tuples are empty.
            if(!p.take(")")){
                for(;;){
                    if(info.shape.size()==16U)throw std::length_error("NPY array rank exceeds 16");
                    info.shape.push_back(p.dim());
                    if(p.take(")")){
                        if(info.shape.size()==1U)throw std::invalid_argument("Invalid NPY singleton shape tuple");
                        break;
                    }
                    p.expect(",");if(p.take(")"))break;
                }
            }
        }
        else throw std::invalid_argument("Unsupported NPY header key");
        if(seen&bit)throw std::invalid_argument("Duplicate NPY header key");
        seen|=bit;if(p.take("}"))break;p.expect(",");
    }
    p.finish();if(seen!=7)throw std::invalid_argument("Incomplete NPY dictionary");
    info.data=prefix+len;
    const auto rank=info.shape.size();
    info.layout.width=rank?info.shape.back():1;
    info.layout.height=rank>1U?info.shape[rank-2U]:1;
    const auto plane_bytes=extent(info.layout);const auto leading=rank>2U?rank-2U:0U;
    std::uint64_t planes=1;
    for(std::size_t i=0;i<leading;++i)planes=fits_product(planes,static_cast<unsigned>(info.shape[i]));
    if(planes>std::numeric_limits<unsigned>::max()||plane>=planes||fits_product(planes,plane_bytes)!=file.size()-info.data)
        throw std::invalid_argument("NPY array extent or plane index mismatch");
    info.planes=static_cast<unsigned>(planes);
    if(!info.fortran)info.data+=plane*plane_bytes;
    else{
        // Enumerate leading coordinates in C order, then map them to Fortran storage order.
        std::uint64_t index=0;
        for(std::size_t i=leading;i>0;--i){
            const auto dim=static_cast<unsigned>(info.shape[i-1U]);index=plane%dim+dim*index;plane/=dim;
        }
        info.data+=index*width(info.layout.sample);info.stride=planes;
    }
    return info;
}
// Read C-order rows or bounded transposed bands from a Fortran-order plane.
template<class Reader> class ArrayRows {
    ArrayInfo info_;Bytes band_,column_;int first_=-1,count_{};std::stop_token stop_;
public:
    // Store only the layout; source ownership remains with the enclosing reader.
    explicit ArrayRows(ArrayInfo info,std::stop_token stop={}):info_(std::move(info)),stop_(stop){}
    // Reconstruct a top-down row with exact sample bits.
    void row(Reader& file,int y,std::span<unsigned char> dst){
        const auto l=info_.layout;row_check(l,y,dst.size());const auto n=width(l.sample);
        if(!info_.fortran)file.read(info_.data+static_cast<std::uint64_t>(y)*dst.size(),dst);
        else{
            if(first_<0||y<first_||y-first_>=count_){
                // Bound the transpose working set by eight MiB plus one column segment.
                const auto stride=info_.stride*n;constexpr std::uint64_t budget=8U*1024U*1024U;
                // Do not amplify I/O unboundedly for widely interleaved planes.
                const auto max_rows=info_.stride>64U?1U:std::min<std::uint64_t>(budget/dst.size(),1U+(budget-n)/stride);
                const int step=static_cast<int>(std::max<std::uint64_t>(1U,max_rows));
                first_=(y/step)*step;count_=std::min(step,l.height-first_);
                band_.resize(static_cast<std::size_t>(count_)*dst.size());
                column_.resize(static_cast<std::size_t>((count_-1U)*stride+n));
                for(int x=0;x<l.width;++x){
                    if(x%64==0)cancel(stop_);
                    file.read(info_.data+(static_cast<std::uint64_t>(x)*l.height+first_)*stride,column_);
                    for(int k=0;k<count_;++k)std::copy_n(column_.data()+static_cast<std::size_t>(k*stride),n,band_.data()+static_cast<std::size_t>(k)*dst.size()+static_cast<std::size_t>(x)*n);
                }
            }
            std::copy_n(band_.data()+static_cast<std::size_t>(y-first_)*dst.size(),dst.size(),dst.data());
        }
        if(!info_.little)swap_order(dst,n);
    }
};
// Primitive NPY array with native plane access; no executable or object dtype.
class Npy {
    File file_;ArrayInfo info_;ArrayRows<File> rows_;
public:
    // Validate the header before initializing row access.
    explicit Npy(const std::filesystem::path& path,std::uint64_t plane=0,std::stop_token stop={}):file_(path),info_(npy_info(file_,plane)),rows_(info_,stop){}
    // Expose native sample geometry.
    [[nodiscard]] Layout layout()const noexcept{return info_.layout;}
    // A derivative of a non-2D array discards its original shape.
    [[nodiscard]] bool metadata()const noexcept{return info_.shape.size()!=2U;}
    // Report the original array layout rather than the selected view alone.
    [[nodiscard]] const ArrayInfo& array_info()const noexcept{return info_;}
    // Enumerate the leading logical coordinates in row-major order.
    [[nodiscard]] unsigned frames()const noexcept{return info_.planes;}
    // Preserve the original storage order for an identity copy.
    void copy(std::ostream& out,std::stop_token stop){copy_bytes(file_,out,stop);}
    // Decode one row, preserving exact bits and ignoring host byte order.
    void row(int y,std::span<unsigned char> dst){rows_.row(file_,y,dst);}
};
// Read a bounded ASCII line from a PFM header without consuming raster whitespace.
[[nodiscard]] inline std::string pfm_line(File& file,std::uint64_t& offset){
    std::string line;for(;line.size()<256;){unsigned char c{};file.read(offset++,std::span<unsigned char>(&c,1));
        if(c=='\n'){if(!line.empty()&&line.back()=='\r')line.pop_back();return line;}
        if(c<32&&c!='\r'&&c!='\t')throw std::invalid_argument("Invalid PFM header");
        line.push_back(static_cast<char>(c));}
    throw std::invalid_argument("PFM header line exceeds budget");
}
// Read a standard bottom-up grayscale PFM with explicit unit scale and endian order.
class Pfm {
    File file_;Layout layout_{};std::uint64_t data_{};bool little_{};
public:
    // Reject unsupported color, nonunit scale, invalid geometry and trailing bytes.
    explicit Pfm(const std::filesystem::path& path):file_(path){
        if(pfm_line(file_,data_)!="Pf")throw std::invalid_argument("Only monochrome Pf PFM is supported");
        const auto dims=pfm_line(file_,data_);NpyHeader d(dims);layout_={d.dim(),d.dim(),Sample::F32};d.finish();
        const auto scale=pfm_line(file_,data_);double value{};const auto parsed=std::from_chars(scale.data(),scale.data()+scale.size(),value);
        if(parsed.ec!=std::errc{}||parsed.ptr!=scale.data()+scale.size()||(value!=1.0&&value!=-1.0))throw std::invalid_argument("PFM requires unit scale");
        little_=value<0;if(extent(layout_)!=file_.size()-data_)throw std::invalid_argument("PFM array extent mismatch");
    }
    // Expose the float32 plane geometry.
    [[nodiscard]] Layout layout()const noexcept{return layout_;}
    // Unit scale and byte order are represented by the native row contract.
    [[nodiscard]] bool metadata()const noexcept{return false;}
    // Retain original byte order and row order for an identity copy.
    void copy(std::ostream& out,std::stop_token stop){copy_bytes(file_,out,stop);}
    // Convert bottom-up file rows to canonical top-down native rows.
    void row(int y,std::span<unsigned char> dst){row_check(layout_,y,dst.size());file_.read(data_+static_cast<std::uint64_t>(layout_.height-1-y)*dst.size(),dst);if(!little_)swap_order(dst,4);}
};
// Read an explicitly described headerless scalar plane, never guessing its type or shape.
class Raw {
    File file_;RawSpec spec_;
public:
    // Match the exact file length to the caller-supplied descriptor.
    Raw(const std::filesystem::path& path,RawSpec spec):file_(path),spec_(spec){if(file_.size()!=extent(spec_.layout))throw std::invalid_argument("RAW extent does not match supplied descriptor");}
    // Return the declared geometry and native sample type.
    [[nodiscard]] Layout layout()const noexcept{return spec_.layout;}
    // The RAW descriptor is external, not embedded metadata.
    [[nodiscard]] bool metadata()const noexcept{return false;}
    // Copy bytes only when a caller has explicitly selected a matching representation.
    void copy(std::ostream& out,std::stop_token stop){copy_bytes(file_,out,stop);}
    // Read one row and normalize to canonical little-endian bit codes.
    void row(int y,std::span<unsigned char> dst){row_check(spec_.layout,y,dst.size());file_.read(static_cast<std::uint64_t>(y)*dst.size(),dst);if(!spec_.little)swap_order(dst,width(spec_.layout.sample));}
};
// Own a bounded decompressed NPY member; no filesystem extraction is performed.
class ArrayMemory {
    Bytes bytes_;
public:
    // Take ownership of the independently validated archive member.
    explicit ArrayMemory(Bytes bytes):bytes_(std::move(bytes)){}
    // Return the exact in-memory byte extent.
    [[nodiscard]] std::uint64_t size()const noexcept{return bytes_.size();}
    // Provide the same bounded random access contract as the file reader.
    void read(std::uint64_t at,std::span<unsigned char> dst){range(at,dst.size(),bytes_.size());if(!dst.empty())std::copy_n(bytes_.data()+static_cast<std::size_t>(at),dst.size(),dst.data());}
};
// Decode one fixed-width little-endian ZIP field from an already bounded record.
[[nodiscard]] inline std::uint64_t zip_number(std::span<const unsigned char> bytes,std::size_t at,unsigned n){
    if(at>bytes.size()||n>bytes.size()-at||n>8)throw std::invalid_argument("Truncated ZIP field");
    return bigtiff::detail::number(bytes.subspan(at,n),true);
}
// Check ZIP64 local size fields used by NumPy even for small array archives.
inline void zip_local_sizes(std::span<const unsigned char> extra,std::uint64_t a,std::uint64_t b,std::uint64_t expected_a,std::uint64_t expected_b){
    bool found=false;std::size_t pos=0;
    while(pos<extra.size()){
        const auto tag=zip_number(extra,pos,2),length=zip_number(extra,pos+2,2);pos+=4;
        if(length>extra.size()-pos)throw std::invalid_argument("Truncated ZIP extra field");
        if(tag==1){
            if(found)throw std::invalid_argument("Duplicate ZIP64 extra field");
            found=true;auto data=extra.subspan(pos,static_cast<std::size_t>(length));std::size_t k=0;
            if(a==0xffffffffU){a=zip_number(data,k,8);k+=8;}
            if(b==0xffffffffU){b=zip_number(data,k,8);k+=8;}
            if(k!=data.size())throw std::invalid_argument("Unsupported ZIP64 local size layout");
        }
        pos+=static_cast<std::size_t>(length);
    }
    if(a!=expected_a||b!=expected_b)throw std::invalid_argument("ZIP local and central sizes disagree");
}
// Keep member names as metadata only. Never interpret them as filesystem paths.
struct ArrayMember {
    std::string name;
    ArrayInfo info;
    unsigned first=0;
};
// One selected plane and the validated catalogue of all members in central-directory order.
struct NpzSelection {
    std::vector<ArrayMember> members;
    std::optional<ArrayMemory> selected;
    ArrayInfo info;
    unsigned planes=0;
};
// Validate every member, retaining only the selected payload. Bound aggregate decoded input.
[[nodiscard]] inline NpzSelection decode_npz(File& file,std::stop_token stop,std::uint64_t plane) {
    cancel(stop);
    if (file.size()<22 || file.size()>compression::block_budget+2U*1024U*1024U)
        throw std::length_error("NPZ input outside supported archive budget");
    std::array<unsigned char,22> end{};file.read(file.size()-end.size(),end);
    const auto count=zip_number(end,10,2);
    if (zip_number(end,0,4)!=0x06054b50U || zip_number(end,4,4) || zip_number(end,8,2)!=count ||
        count<1 || count>1024 || zip_number(end,20,2))
        throw std::invalid_argument("NPZ requires 1..1024 arrays on one disk without an archive comment");
    const auto cd_size=zip_number(end,12,4),cd_at=zip_number(end,16,4);
    if (cd_size<46*count || cd_size>header_limit || cd_at+cd_size!=file.size()-end.size())
        throw std::invalid_argument("Invalid NPZ central directory extent");
    Bytes cd(static_cast<std::size_t>(cd_size));file.read(cd_at,cd);
    NpzSelection out;out.members.reserve(static_cast<std::size_t>(count));
    std::map<std::uint64_t,std::uint64_t> intervals;
    std::set<std::string> names;
    std::size_t pos=0;std::uint64_t remaining=compression::block_budget;
    for (std::uint64_t index=0;index<count;++index) {
        cancel(stop);
        const auto record=std::span<const unsigned char>(cd).subspan(pos);
        const auto flags=zip_number(record,8,2),method=zip_number(record,10,2),crc=zip_number(record,16,4);
        const auto comp=zip_number(record,20,4),plain=zip_number(record,24,4),length=zip_number(record,28,2);
        const auto extra=zip_number(record,30,2),offset=zip_number(record,42,4);
        if (zip_number(record,0,4)!=0x02014b50U || (flags&~std::uint64_t{0x800}) || (method!=0 && method!=8) ||
            !plain || plain>remaining || !comp || comp>compression::block_budget+1048576U || !length || length>1024 ||
            46+length+extra>record.size() || zip_number(record,32,2) || zip_number(record,34,2) || offset+30>cd_at)
            throw std::invalid_argument("Unsupported NPZ directory entry or decoded data exceeds 64 MiB");
        remaining-=plain;
        const auto name=record.subspan(46,static_cast<std::size_t>(length));
        std::string key(reinterpret_cast<const char*>(name.data()),name.size());
        if (!key.ends_with(".npy") || key.find('\0')!=std::string::npos || !names.insert(key).second)
            throw std::invalid_argument("NPZ needs unique NPY member names");
        pos+=static_cast<std::size_t>(46+length+extra);
        std::array<unsigned char,30> local{};file.read(offset,local);
        const auto local_extra=zip_number(local,28,2);
        if (zip_number(local,0,4)!=0x04034b50U || zip_number(local,6,2)!=flags || zip_number(local,8,2)!=method ||
            zip_number(local,14,4)!=crc || zip_number(local,26,2)!=length)
            throw std::invalid_argument("NPZ local header disagrees with central directory");
        const auto data=offset+30+length+local_extra;
        if (data+comp>cd_at || !intervals.emplace(offset,data+comp).second)
            throw std::invalid_argument("Invalid NPZ member span");
        Bytes fields(static_cast<std::size_t>(length+local_extra));file.read(offset+30,fields);
        if (!std::equal(name.begin(),name.end(),fields.begin())) throw std::invalid_argument("NPZ entry names disagree");
        zip_local_sizes(std::span<const unsigned char>(fields).subspan(name.size()),
            zip_number(local,22,4),zip_number(local,18,4),plain,comp);
        Bytes result(static_cast<std::size_t>(plain));
        if (method==0) {
            if (comp!=plain) throw std::invalid_argument("Stored NPZ length mismatch");
            file.read(data,result);
        } else {
            Bytes compressed(static_cast<std::size_t>(comp));file.read(data,compressed);
            cs::inflate_exact(compressed,result,true,stop);
        }
        const std::uint32_t actual=~cs::detail::crc32_update(0xffffffffU,result.data(),result.size());
        if (actual!=static_cast<std::uint32_t>(crc)) throw std::invalid_argument("Invalid NPZ member CRC-32");
        ArrayMemory member(std::move(result));
        auto info=npy_info(member);
        if (info.planes>std::numeric_limits<unsigned>::max()-out.planes)
            throw std::length_error("NPZ image plane count outside range");
        const auto first=out.planes;out.planes+=info.planes;
        if (first<=plane && plane<out.planes) {
            out.info=plane==first?info:npy_info(member,plane-first);
            out.selected.emplace(std::move(member));
        }
        out.members.push_back({std::move(key),std::move(info),first});
    }
    // Directory order may differ from physical order. Reject gaps, overlaps and extra local members.
    std::uint64_t cursor=0;
    for (const auto& [begin,finish]:intervals) {
        if (begin!=cursor) throw std::invalid_argument("NPZ local records do not partition the archive");
        cursor=finish;
    }
    if (cursor!=cd_at || pos!=cd.size() || !out.selected) throw std::invalid_argument("Invalid NPZ extent or plane index");
    cancel(stop);return out;
}
// Use the same logical row accessor as NPY, including noncontiguous Fortran storage.
class Npz {
    File file_;NpzSelection data_;ArrayRows<ArrayMemory> rows_;
public:
    // Open one global image plane only after every array has passed validation.
    Npz(const std::filesystem::path& path,std::stop_token stop,std::uint64_t plane=0)
        :file_(path),data_(decode_npz(file_,stop,plane)),rows_(data_.info,stop){}
    // Describe the selected member's native scalar plane.
    [[nodiscard]] Layout layout()const noexcept{return data_.info.layout;}
    // New derivatives must explicitly acknowledge omitted arrays or a lost source shape.
    [[nodiscard]] bool metadata()const noexcept{return data_.members.size()!=1U || data_.info.shape.size()!=2U;}
    // Return the selected member's native array metadata.
    [[nodiscard]] const ArrayInfo& array_info()const noexcept{return data_.info;}
    // Borrow the catalogue for read-only inspection.
    [[nodiscard]] const std::vector<ArrayMember>& members()const noexcept{return data_.members;}
    // Count planes across all members in central-directory order.
    [[nodiscard]] unsigned frames()const noexcept{return data_.planes;}
    // Preserve all original bytes on same-format identity copies.
    void copy(std::ostream& out,std::stop_token stop){copy_bytes(file_,out,stop);}
    // Preserve exact stored words, including nonfinite float payloads.
    void row(int y,std::span<unsigned char> dst){rows_.row(*data_.selected,y,dst);}
};
// Native single-channel OpenEXR scanline codec. No conversion through display pixels.
// Lossless ZIP and RLE use an even/odd byte shuffle and modulo-256 delta prediction.
inline void exr_restore(Bytes& shuffled,std::span<unsigned char> plain) {
    if(shuffled.size()!=plain.size()||plain.empty())throw std::invalid_argument("Invalid EXR predictor extent");
    for(std::size_t i=1;i<shuffled.size();++i)shuffled[i]=static_cast<unsigned char>(static_cast<unsigned>(shuffled[i-1])+shuffled[i]+128U);
    const auto middle=(plain.size()+1U)/2U;
    for(std::size_t i=0;i<plain.size();++i)plain[i]=shuffled[(i%2U?middle:0U)+i/2U];
}
// Encode the reversible OpenEXR byte order and predictor.
[[nodiscard]] inline Bytes exr_predict(std::span<const unsigned char> plain) {
    if(plain.empty())throw std::invalid_argument("Empty EXR scanline block");
    Bytes shuffled(plain.size());const auto middle=(plain.size()+1U)/2U;
    for(std::size_t i=0;i<plain.size();++i)shuffled[(i%2U?middle:0U)+i/2U]=plain[i];
    for(auto i=shuffled.size()-1U;i>0;--i)shuffled[i]=static_cast<unsigned char>(static_cast<unsigned>(shuffled[i])+384U-shuffled[i-1]);
    return shuffled;
}
// Decode signed EXR RLE packet counts without signed-char implementation dependence.
inline void exr_unrle(std::span<const unsigned char> src,std::span<unsigned char> dst) {
    std::size_t at=0,pos=0;
    while(at<src.size()){
        const unsigned code=src[at++];const auto n=static_cast<std::size_t>(code>=128U?256U-code:code+1U);
        if(n>dst.size()-pos)throw std::invalid_argument("EXR RLE output overrun");
        if(code>=128U){if(n>src.size()-at)throw std::invalid_argument("Truncated EXR RLE literal");std::copy_n(src.data()+at,n,dst.data()+pos);at+=n;}
        else{if(at==src.size())throw std::invalid_argument("Truncated EXR RLE repeat");std::fill_n(dst.data()+pos,n,src[at++]);}
        pos+=n;
    }
    if(pos!=dst.size())throw std::invalid_argument("EXR RLE block length mismatch");
}
// Encode repeat runs of at least three bytes and bounded literal packets.
[[nodiscard]] inline Bytes exr_rle(std::span<const unsigned char> src) {
    Bytes result;result.reserve(src.size());std::size_t i=0;
    // Bound a candidate run to the common 127-byte EXR encoder limit.
    const auto run=[&](std::size_t start){std::size_t n=1;while(n<127U&&n<src.size()-start&&src[start+n]==src[start])++n;return n;};
    while(i<src.size()){
        const auto n=run(i);
        if(n>=3U){result.push_back(static_cast<unsigned char>(n-1U));result.push_back(src[i]);i+=n;continue;}
        const auto start=i;i+=n;
        while(i<src.size()&&i-start<127U){const auto r=run(i);if(r>=3U||r>127U-(i-start))break;i+=r;}
        result.push_back(static_cast<unsigned char>(256U-(i-start)));result.insert(result.end(),src.begin()+static_cast<std::ptrdiff_t>(start),src.begin()+static_cast<std::ptrdiff_t>(i));
    }
    return result;
}
// Interpret an EXR little-endian 32-bit signed coordinate exactly.
[[nodiscard]] inline std::int32_t exr_int(std::span<const unsigned char> data){return std::bit_cast<std::int32_t>(static_cast<std::uint32_t>(bigtiff::detail::number(data,true)));}
// Parse a bounded single-part scanline header, offset table and independent chunks.
class Exr {
    File file_;Layout layout_{};bool metadata_{};unsigned method_{},lines_=1;std::int32_t ymin_{};
    struct Chunk {std::uint64_t at;std::size_t size;}; // Validated compressed payload interval.
    std::vector<Chunk> chunks_;Bytes packed_,shuffled_,decoded_;std::size_t cached_=std::numeric_limits<std::size_t>::max();std::stop_token stop_;
    // Compute the native extent of one chunk, including a partial final ZIP block.
    [[nodiscard]] std::size_t chunk_bytes(std::size_t i)const{return static_cast<std::size_t>(layout_.width)*width(layout_.sample)*std::min<std::size_t>(lines_,static_cast<std::size_t>(layout_.height)-i*lines_);}
    // Decode raw fallback or a strictly smaller compressed chunk into canonical rows.
    void block(std::size_t i){
        if(cached_==i)return;
        cancel(stop_);const auto c=chunks_.at(i);decoded_.resize(chunk_bytes(i));
        if(c.size==decoded_.size())file_.read(c.at,decoded_);
        else{
            packed_.resize(c.size);file_.read(c.at,packed_);shuffled_.resize(decoded_.size());
            if(method_==1U)exr_unrle(packed_,shuffled_);else cs::inflate_exact(packed_,shuffled_,false,stop_);
            exr_restore(shuffled_,decoded_);
        }
        cached_=i;
    }
public:
    // Only one full-resolution UINT, HALF or FLOAT channel is supported; other layouts fail closed.
    explicit Exr(const std::filesystem::path& path,std::stop_token stop):file_(path),stop_(stop){
        using bigtiff::detail::number;
        Bytes header(static_cast<std::size_t>(std::min<std::uint64_t>(header_limit,file_.size())));file_.read(0,header);
        const auto bytes=std::span<const unsigned char>(header);
        if(bytes.size()<9U||number(bytes.first(4),true)!=20000630U||number(bytes.subspan(4,4),true)!=2U)throw std::invalid_argument("Unsupported EXR version or flags");
        std::size_t at=8;std::map<std::string,std::pair<std::string,std::span<const unsigned char>>,std::less<>> attrs;
        // Read a nonempty bounded attribute identifier (short-name version flags only).
        const auto str=[&](){const auto begin=at;while(at<bytes.size()&&bytes[at]!=0U){if(at-begin>=31U||bytes[at]<32U||bytes[at]>126U)throw std::invalid_argument("Invalid EXR attribute identifier");++at;}if(at==bytes.size()||at==begin)throw std::invalid_argument("Truncated EXR attribute identifier");const std::string result(reinterpret_cast<const char*>(bytes.data()+begin),at-begin);++at;return result;};
        while(at<bytes.size()&&bytes[at]){
            cancel(stop);auto name=str();auto type=str();range(at,4,bytes.size());const auto size=number(bytes.subspan(at,4),true);at+=4;range(at,size,bytes.size());
            if(attrs.size()>=256U||!attrs.emplace(std::move(name),std::pair{std::move(type),bytes.subspan(at,static_cast<std::size_t>(size))}).second)throw std::invalid_argument("Duplicate or excessive EXR attributes");
            at+=static_cast<std::size_t>(size);
        }
        if(at==bytes.size())throw std::invalid_argument("Unterminated EXR header");
        ++at;
        // Enforce mandatory attribute types and exact widths, with bounded variable chlist.
        const auto attr=[&](std::string_view name,std::string_view type,std::size_t size){const auto p=attrs.find(name);if(p==attrs.end()||p->second.first!=type||(size&&p->second.second.size()!=size))throw std::invalid_argument("Missing or invalid EXR attribute");return p->second.second;};
        const auto channels=attr("channels","chlist",0);const auto zero=std::find(channels.begin(),channels.end(),0U);const auto name_len=static_cast<std::size_t>(zero-channels.begin());
        if(!name_len||name_len>31U||channels.size()!=name_len+18U||channels.back()!=0U)throw std::invalid_argument("EXR requires exactly one channel");
        const auto ch=channels.subspan(name_len+1U,16U);const auto sample=number(ch.first(4),true);
        if(sample>2U||ch[4]>1U||ch[5]||ch[6]||ch[7]||number(ch.subspan(8,4),true)!=1U||number(ch.subspan(12,4),true)!=1U)throw std::invalid_argument("Unsupported EXR channel encoding or sampling");
        layout_.sample=sample==0U?Sample::U32:sample==1U?Sample::F16:Sample::F32;
        metadata_=name_len!=1U||channels[0]!='Y'||ch[4]!=0U;
        const auto dw=attr("dataWindow","box2i",16),display=attr("displayWindow","box2i",16);
        const auto xmin=exr_int(dw.first(4));ymin_=exr_int(dw.subspan(4,4));
        const auto w=static_cast<std::int64_t>(exr_int(dw.subspan(8,4)))-xmin+1,h=static_cast<std::int64_t>(exr_int(dw.subspan(12,4)))-ymin_+1;
        if(w<1||h<1||w>max_dimension||h>max_dimension)throw std::invalid_argument("Invalid EXR data window");
        layout_.width=static_cast<int>(w);layout_.height=static_cast<int>(h);(void)extent(layout_);
        metadata_=metadata_||xmin!=0||ymin_!=0||!std::equal(dw.begin(),dw.end(),display.begin());
        if(exr_int(display.subspan(8,4))<exr_int(display.first(4))||exr_int(display.subspan(12,4))<exr_int(display.subspan(4,4)))throw std::invalid_argument("Invalid EXR display window");
        method_=attr("compression","compression",1)[0];if(method_>3U)throw std::invalid_argument("Unsupported EXR compression (PIZ and other methods not supported)");lines_=method_==3U?16U:1U;
        if(attr("lineOrder","lineOrder",1)[0]>1U)throw std::invalid_argument("Unsupported EXR line order");
        const auto aspect=number(attr("pixelAspectRatio","float",4),true),screen_width=number(attr("screenWindowWidth","float",4),true),center=number(attr("screenWindowCenter","v2f",8),true);
        metadata_=metadata_||aspect!=0x3f800000U||screen_width!=0x3f800000U||center!=0U;
        // Extra attributes are not regenerated by the derivative writer.
        metadata_=metadata_||attrs.size()!=8U;
        const auto count=1U+(static_cast<std::size_t>(layout_.height)-1U)/lines_;
        const auto table_end=static_cast<std::uint64_t>(at)+count*8U;range(at,count*8U,file_.size());Bytes table(count*8U);file_.read(at,table);
        std::vector<std::pair<std::uint64_t,std::uint64_t>> intervals;intervals.reserve(count);chunks_.reserve(count);
        for(std::size_t i=0;i<count;++i){
            cancel(stop);const auto off=number(std::span<const unsigned char>(table).subspan(i*8U,8U),true);
            if(off<table_end)throw std::invalid_argument("EXR chunk overlaps header or offset table");
            std::array<unsigned char,8> chunk{};file_.read(off,chunk);const auto data=std::span<const unsigned char>(chunk);
            if(exr_int(data.first(4))!=static_cast<std::int64_t>(ymin_)+static_cast<std::int64_t>(i*lines_))throw std::invalid_argument("EXR chunk row mismatch");
            const auto size=number(data.subspan(4),true);const auto expected=chunk_bytes(i);
            if(!size||size>expected||(!method_&&size!=expected)||expected>compression::block_budget)throw std::invalid_argument("Invalid EXR chunk length");
            range(off+8U,size,file_.size());chunks_.push_back({off+8U,static_cast<std::size_t>(size)});intervals.emplace_back(off,off+8U+size);
        }
        std::sort(intervals.begin(),intervals.end());auto end=table_end;
        for(const auto& item:intervals){if(item.first<end)throw std::invalid_argument("Overlapping EXR chunks");if(item.first!=end)metadata_=true;end=item.second;}
        if(end!=file_.size())metadata_=true;
    }
    // Return native sample encoding and logical zero-based plane geometry.
    [[nodiscard]] Layout layout()const noexcept{return layout_;}
    // Indicate attributes or coordinate semantics that a derivative would discard.
    [[nodiscard]] bool metadata()const noexcept{return metadata_;}
    // Validate every compressed chunk before retaining the original bytes.
    void copy(std::ostream& out,std::stop_token stop){for(std::size_t i=0;i<chunks_.size();++i){cancel(stop);block(i);}copy_bytes(file_,out,stop);}
    // Read a complete top-down row without floating-point interpretation.
    void row(int y,std::span<unsigned char> dst){row_check(layout_,y,dst.size());const auto yy=static_cast<std::size_t>(y);block(yy/lines_);std::copy_n(decoded_.data()+(yy%lines_)*dst.size(),dst.size(),dst.data());}
};
// Write a single-channel scanline EXR, patching offsets only in the private staging file.
class ExrWriter {
    std::ostream& out_;Layout layout_;unsigned method_,lines_;std::stop_token stop_;std::size_t row_bytes_{};int written_{};
    std::uint64_t table_{};Bytes pending_;std::vector<std::uint64_t> offsets_;
    // Obtain a valid bounded seek position.
    [[nodiscard]] std::uint64_t position(){const auto p=out_.tellp();if(p<0||static_cast<std::uint64_t>(p)>limit)throw std::runtime_error("Invalid EXR output position");return static_cast<std::uint64_t>(p);}
    // Emit one typed attribute and its exact value bytes.
    void attribute(std::string_view name,std::string_view type,std::span<const unsigned char> value){out_.write(name.data(),static_cast<std::streamsize>(name.size()));out_.put('\0');out_.write(type.data(),static_cast<std::streamsize>(type.size()));out_.put('\0');bigtiff::detail::put(out_,value.size(),4);write(out_,value);}
    // Encode a complete scanline block; use raw fallback if compression does not shrink it.
    void flush(){
        if(pending_.empty())return;
        cancel(stop_);Bytes coded;
        if(method_){auto predicted=exr_predict(pending_);coded=method_==1U?exr_rle(predicted):compression::deflate(predicted,false,stop_);}
        const auto raw=std::span<const unsigned char>(pending_);const auto data=method_&&coded.size()<raw.size()?std::span<const unsigned char>(coded):raw;
        const auto p=position();if(p>limit-8U||data.size()>limit-p-8U)throw std::length_error("EXR output exceeds budget");
        offsets_.push_back(p);bigtiff::detail::put(out_,static_cast<std::uint64_t>(written_)-pending_.size()/row_bytes_,4);bigtiff::detail::put(out_,data.size(),4);write(out_,data);pending_.clear();
    }
public:
    // Canonical Y channel, origin zero, square pixels and increasing scanline order.
    ExrWriter(std::ostream& out,Layout l,Compression method,std::stop_token stop):out_(out),layout_(l),method_(method==Compression::None?0U:method==Compression::Rle?1U:method==Compression::Zips?2U:3U),lines_(method_==3U?16U:1U),stop_(stop){
        using bigtiff::detail::put;(void)extent(l);
        if(l.sample!=Sample::U32&&l.sample!=Sample::F16&&l.sample!=Sample::F32)throw std::invalid_argument("EXR output requires UINT32, HALF or FLOAT32");
        put(out_,20000630U,4);put(out_,2,4);
        std::array<unsigned char,19> channel{};channel[0]='Y';channel[2]=l.sample==Sample::U32?0U:l.sample==Sample::F16?1U:2U;channel[10]=1U;channel[14]=1U;attribute("channels","chlist",channel);
        const std::array<unsigned char,1> comp{static_cast<unsigned char>(method_)},zero{0};attribute("compression","compression",comp);
        std::array<unsigned char,16> window{};
        for(unsigned i=0;i<4U;++i){window[8U+i]=static_cast<unsigned char>(static_cast<unsigned>(l.width-1)>>(8U*i));window[12U+i]=static_cast<unsigned char>(static_cast<unsigned>(l.height-1)>>(8U*i));}
        attribute("dataWindow","box2i",window);attribute("displayWindow","box2i",window);attribute("lineOrder","lineOrder",zero);
        constexpr std::array<unsigned char,4> one{0,0,128,63};constexpr std::array<unsigned char,8> center{};
        attribute("pixelAspectRatio","float",one);attribute("screenWindowCenter","v2f",center);attribute("screenWindowWidth","float",one);out_.put('\0');
        table_=position();const auto count=1U+(static_cast<std::size_t>(l.height)-1U)/lines_;offsets_.reserve(count);for(std::size_t i=0;i<count;++i)put(out_,0,8);
        row_bytes_=static_cast<std::size_t>(l.width)*width(l.sample);pending_.reserve(row_bytes_*lines_);
    }
    // Consume a complete canonical row in increasing order.
    void row(std::span<const unsigned char> data){if(written_>=layout_.height||data.size()!=row_bytes_)throw std::logic_error("EXR writer row contract violated");pending_.insert(pending_.end(),data.begin(),data.end());++written_;if(pending_.size()==row_bytes_*lines_||written_==layout_.height)flush();}
    // Verify completeness and write the final offset table.
    void finish(){if(written_!=layout_.height||!pending_.empty()||offsets_.size()!=1U+(static_cast<std::size_t>(layout_.height)-1U)/lines_)throw std::logic_error("Incomplete EXR output");const auto end=position();out_.seekp(static_cast<std::streamoff>(table_));for(auto p:offsets_)bigtiff::detail::put(out_,p,8);out_.seekp(static_cast<std::streamoff>(end));if(!out_)throw std::runtime_error("Cannot finalize EXR offset table");}
};

// Select the actual input signature, not the filename suffix.
using Source=std::variant<Fits,Tiff,Packed,Npy,Pfm,Raw,Npz,Exr,FitsCompressed>;
[[nodiscard]] inline Source open(const std::filesystem::path& p,std::stop_token stop,std::optional<RawSpec> raw={},std::optional<std::uint64_t> plane={},bool display=false){
    cancel(stop);if(raw){if(plane)throw std::invalid_argument("Plane selection is not supported for RAW input");return Source(std::in_place_type<Raw>,p,*raw);}
    File file=unwrap_fits(File(p),stop);std::array<unsigned char,8> h{};file.read(0,h);
    if(std::equal(h.begin(),h.end(),"SIMPLE  ")){
        auto selected=fits_select(file,plane.value_or(0U),stop);
        if(selected.compressed)return Source(std::in_place_type<FitsCompressed>,std::move(file),std::move(selected),stop,display);
        return Source(std::in_place_type<Fits>,std::move(file),std::move(selected),display);
    }
    if(h[0]=='P'&&h[1]=='K'&&h[2]==3&&h[3]==4)return Source(std::in_place_type<Npz>,p,stop,plane.value_or(0U));
    if(h[0]==147&&std::equal(h.begin()+1,h.begin()+6,"NUMPY"))return Source(std::in_place_type<Npy>,p,plane.value_or(0U),stop);
    if(plane)throw std::invalid_argument("Plane selection requires FITS or NumPy input");
    if(std::equal(h.begin(),h.end(),"BPSMONO1"))return Source(std::in_place_type<Packed>,p);
    if(bigtiff::detail::number(std::span<const unsigned char>(h).first(4),true)==20000630U)return Source(std::in_place_type<Exr>,p,stop);
    if(h[0]=='P'&&h[1]=='f')return Source(std::in_place_type<Pfm>,p);
    if((h[0]=='I'&&h[1]=='I')||(h[0]=='M'&&h[1]=='M'))return Source(std::in_place_type<Tiff>,p,stop);
    throw std::invalid_argument("Unsupported scientific image signature");
}
// Expand binary16 or E5M2 to binary32 with exact finite values and mapped NaN payload bits.
[[nodiscard]] inline std::uint32_t promote(std::uint16_t bits,Sample kind) {
    if(kind!=Sample::F16&&kind!=Sample::F8E5M2)throw std::invalid_argument("Invalid narrow floating encoding");
    const unsigned f=kind==Sample::F16?10U:2U;const auto sign=static_cast<std::uint32_t>(bits>>(f+5U)&1U)<<31U;
    const auto exponent=(bits>>f)&31U;std::uint32_t fraction=bits&((1U<<f)-1U);
    if(exponent==31U)return sign|0x7f800000U|(fraction<<(23U-f));
    if(exponent)return sign|((static_cast<std::uint32_t>(exponent)+112U)<<23U)|(fraction<<(23U-f));
    if(!fraction)return sign;
    int e=-14;while(!(fraction&(1U<<f))){fraction<<=1U;--e;}
    return sign|(static_cast<std::uint32_t>(e+127)<<23U)|((fraction&((1U<<f)-1U))<<(23U-f));
}
// Round a finite result to a narrow IEEE-style format using nearest, ties-to-even.
// A double exactly represents the difference of two finite E5M2 or binary16 values.
[[nodiscard]] inline std::uint16_t narrow(double v,Sample sample) {
    const unsigned f=sample==Sample::F16?10U:2U;
    const auto sign=static_cast<std::uint16_t>(std::signbit(v)?1U<<(f+5U):0U);v=std::abs(v);
    const double maximum=std::ldexp(2.0-std::ldexp(1.0,-static_cast<int>(f)),15);
    if(!std::isfinite(v)||v>maximum)throw std::range_error("Scientific floating result outside finite sample range");
    if(v==0.0)return sign;
    // Round positive scaled mantissas exactly at integer half-way boundaries.
    const auto nearest=[](double x){const auto lo=static_cast<unsigned>(std::floor(x));const double rest=x-lo;return lo+(rest>0.5||(rest==0.5&&(lo&1U))?1U:0U);};
    int exp=0;std::frexp(v,&exp);--exp;
    if(exp<-14)return static_cast<std::uint16_t>(sign|nearest(std::ldexp(v,14+static_cast<int>(f))));
    auto q=nearest(std::ldexp(v,static_cast<int>(f)-exp));
    if(q==(2U<<f)){q>>=1U;++exp;}
    return static_cast<std::uint16_t>(sign|(static_cast<unsigned>(exp+15)<<f)|(q-(1U<<f)));
}
// Subtract two native sample codes, rejecting integer overflow and nonfinite arithmetic.
// Integer subtraction never routes a uint64 or int64 value through floating point.
[[nodiscard]] inline std::uint64_t subtract(std::uint64_t a,std::uint64_t b,Sample sample) {
    static_assert(sizeof(float)==4&&sizeof(double)==8&&std::numeric_limits<float>::is_iec559&&std::numeric_limits<double>::is_iec559);
    const auto n=width(sample);const auto sign=std::uint64_t{1}<<(n*8U-1U);
    const auto mask=n==8?std::numeric_limits<std::uint64_t>::max():(std::uint64_t{1}<<(n*8U))-1U;
    if(!floating(sample)){
        if(!signed_integer(sample)){if(a<b)throw std::range_error("Scientific unsigned subtraction underflow");return a-b;}
        const auto v=(a-b)&mask;
        if(((a^b)&(a^v)&sign)!=0)throw std::range_error("Scientific signed subtraction overflow");
        return v;
    }
    if(std::fegetround()!=FE_TONEAREST)throw std::range_error("Scientific floating arithmetic requires nearest rounding");
    if(sample==Sample::F8E5M2||sample==Sample::F16){
        const double x=std::bit_cast<float>(promote(static_cast<std::uint16_t>(a),sample)),y=std::bit_cast<float>(promote(static_cast<std::uint16_t>(b),sample));
        if(!std::isfinite(x)||!std::isfinite(y))throw std::range_error("Nonfinite scientific arithmetic input");
        return narrow(x-y,sample);
    }
    if(sample==Sample::F32){
        const auto x=std::bit_cast<float>(static_cast<std::uint32_t>(a)),y=std::bit_cast<float>(static_cast<std::uint32_t>(b));
        if(!std::isfinite(x)||!std::isfinite(y))throw std::range_error("Nonfinite scientific arithmetic input");
        const float v=x-y;if(!std::isfinite(v))throw std::range_error("Scientific binary32 result overflow");return std::bit_cast<std::uint32_t>(v);
    }
    const auto x=std::bit_cast<double>(a),y=std::bit_cast<double>(b);
    if(!std::isfinite(x)||!std::isfinite(y))throw std::range_error("Nonfinite scientific arithmetic input");
    const double v=x-y;if(!std::isfinite(v))throw std::range_error("Scientific binary64 result overflow");return std::bit_cast<std::uint64_t>(v);
}
// Encode a standard FITS card with a right-aligned numeric/logical field.
inline void card(std::string& header,std::string_view key,std::string_view v={}){if(key.size()>8||v.size()>20)throw std::logic_error("Invalid generated FITS card");std::string c(key);c.resize(8,' ');if(!v.empty()){c+="= ";if(v.front()!='\'')c.append(20-v.size(),' ');c+=v;}c.resize(80,' ');header+=c;}
// Write standard FITS primary header; narrow floats must already have been promoted.
inline void fits_header(std::ostream& out,Layout l){std::string h;card(h,"SIMPLE","T");const auto n=width(l.sample);const int bp=floating(l.sample)?-static_cast<int>(8*n):static_cast<int>(8*n);card(h,"BITPIX",std::to_string(bp));card(h,"NAXIS","2");card(h,"NAXIS1",std::to_string(l.width));card(h,"NAXIS2",std::to_string(l.height));if(biased(l.sample)){card(h,"BSCALE","1");card(h,"BZERO",l.sample==Sample::I8?"-128":std::to_string(std::uint64_t{1}<<(8*n-1U)));}card(h,"END");h.resize((h.size()+fits_block-1)/fits_block*fits_block,' ');if(!out.write(h.data(),static_cast<std::streamsize>(h.size())))throw std::runtime_error("FITS header write failed");}
// Write one FITS header and its mandatory ASCII space padding.
inline void fits_write_cards(std::ostream& out,std::string h){h.resize((h.size()+fits_block-1U)/fits_block*fits_block,' ');if(!out.write(h.data(),static_cast<std::streamsize>(h.size())))throw std::runtime_error("FITS header write failed");}
// Write a bounded FITS big-endian unsigned field for a table descriptor.
inline void fits_put(std::ostream& out,std::uint64_t value,unsigned n){std::array<unsigned char,8> bytes{};for(unsigned i=0;i<n;++i)bytes[n-1U-i]=static_cast<unsigned char>(value>>(i*8U));write(out,std::span<const unsigned char>(bytes).first(n));}
// Emit a lossless one-column tiled FITS extension with 64-bit Q descriptors.
class FitsCompressedWriter {
    std::ostream& out_;Layout layout_;bool shuffle_,rice_;std::stop_token stop_;int written_{};std::size_t row_bytes_{},rows_{},count_{};
    std::uint64_t pcount_{},table_{},heap_{};Bytes pending_,scratch_;std::vector<std::pair<std::uint64_t,std::uint64_t>> descriptors_;
    // Obtain a valid bounded output position before arithmetic or a table patch.
    [[nodiscard]] std::uint64_t position(){const auto p=out_.tellp();if(p<0||static_cast<std::uint64_t>(p)>limit)throw std::runtime_error("Invalid compressed FITS output position");return static_cast<std::uint64_t>(p);}
    // Encode one bounded block in big-endian FITS sample representation.
    void flush(){
        if(pending_.empty())return;
        cancel(stop_);auto data=std::span<const unsigned char>(pending_);const auto n=width(layout_.sample);
        if(shuffle_&&n>1U){scratch_.resize(data.size());const auto samples=data.size()/n;for(std::size_t x=0;x<samples;++x)for(unsigned b=0;b<n;++b)scratch_[static_cast<std::size_t>(b)*samples+x]=data[x*n+b];data=scratch_;}
        const auto coded=rice_?compression::rice(data,n,32,stop_):gzip(data,stop_);const auto p=position();if(coded.size()>limit-p)throw std::length_error("Compressed FITS output exceeds budget");descriptors_.emplace_back(coded.size(),p-heap_);write(out_,coded);pending_.clear();
    }
public:
    // Reserve an empty primary HDU, one compressed image table and its heap.
    FitsCompressedWriter(std::ostream& out,Layout l,Compression method,std::stop_token stop):out_(out),layout_(l),shuffle_(method==Compression::GzipShuffle),rice_(method==Compression::Rice),stop_(stop){
        (void)extent(l);const auto n=width(l.sample);if(rice_&&(floating(l.sample)||n>4U))throw std::invalid_argument("FITS Rice requires 8/16/32-bit integer samples");row_bytes_=static_cast<std::size_t>(l.width)*n;rows_=std::min<std::size_t>(l.height,std::max<std::size_t>(1,1048576U/row_bytes_));count_=1U+(static_cast<std::size_t>(l.height)-1U)/rows_;
        std::string h;card(h,"SIMPLE","T");card(h,"BITPIX","8");card(h,"NAXIS","0");card(h,"EXTEND","T");card(h,"END");fits_write_cards(out_,std::move(h));h.clear();
        card(h,"XTENSION","'BINTABLE'");card(h,"BITPIX","8");card(h,"NAXIS","2");card(h,"NAXIS1","16");card(h,"NAXIS2",std::to_string(count_));pcount_=position()+h.size();card(h,"PCOUNT","0");card(h,"GCOUNT","1");card(h,"TFIELDS","1");card(h,"TTYPE1","'COMPRESSED_DATA'");card(h,"TFORM1","'1QB'");card(h,"ZIMAGE","T");card(h,"ZBITPIX",std::to_string(floating(l.sample)?-static_cast<int>(n*8U):static_cast<int>(n*8U)));card(h,"ZNAXIS","2");card(h,"ZNAXIS1",std::to_string(l.width));card(h,"ZNAXIS2",std::to_string(l.height));card(h,"ZTILE1",std::to_string(l.width));card(h,"ZTILE2",std::to_string(rows_));card(h,"ZCMPTYPE",rice_?"'RICE_1'":shuffle_?"'GZIP_2'":"'GZIP_1'");if(rice_){card(h,"ZNAME1","'BLOCKSIZE'");card(h,"ZVAL1","32");card(h,"ZNAME2","'BYTEPIX'");card(h,"ZVAL2",std::to_string(n));}if(floating(l.sample))card(h,"ZQUANTIZ","'NONE'");if(biased(l.sample)){card(h,"BSCALE","1");card(h,"BZERO",l.sample==Sample::I8?"-128":std::to_string(std::uint64_t{1}<<(8U*n-1U)));}card(h,"END");fits_write_cards(out_,std::move(h));
        table_=position();heap_=table_+16U*count_;std::array<unsigned char,4096> zero{};for(auto i=table_;i<heap_;){cancel(stop_);const auto size=static_cast<std::size_t>(std::min<std::uint64_t>(zero.size(),heap_-i));write(out_,std::span<const unsigned char>(zero).first(size));i+=size;}
        pending_.reserve(row_bytes_*rows_);descriptors_.reserve(count_);
    }
    // Accept complete rows already converted to the FITS raw byte representation.
    void row(std::span<const unsigned char> bytes){if(written_>=layout_.height||bytes.size()!=row_bytes_)throw std::logic_error("Compressed FITS row contract violated");pending_.insert(pending_.end(),bytes.begin(),bytes.end());++written_;if(pending_.size()==rows_*row_bytes_||written_==layout_.height)flush();}
    // Patch the heap byte count and descriptors; pad the table to a FITS block boundary.
    void finish(){
        if(written_!=layout_.height||descriptors_.size()!=count_||!pending_.empty())throw std::logic_error("Incomplete compressed FITS image");
        const auto end=position();const auto pad=(fits_block-(end-table_)%fits_block)%fits_block;if(pad>limit-end)throw std::length_error("Compressed FITS padding exceeds budget");std::array<unsigned char,fits_block> zero{};write(out_,std::span<const unsigned char>(zero).first(static_cast<std::size_t>(pad)));
        out_.seekp(static_cast<std::streamoff>(pcount_));std::string h;card(h,"PCOUNT",std::to_string(end-heap_));out_.write(h.data(),static_cast<std::streamsize>(h.size()));
        out_.seekp(static_cast<std::streamoff>(table_));for(const auto& item:descriptors_){fits_put(out_,item.first,8);fits_put(out_,item.second,8);}out_.seekp(static_cast<std::streamoff>(end+pad));if(!out_)throw std::runtime_error("Cannot finalize compressed FITS table");
    }
};
// Emit a bounded strip-based BigTIFF directory using 64-bit offset and byte-count tags.
inline void tiff_header(std::ostream& out,Layout l){using namespace bigtiff::detail;const auto n=extent(l);const auto row=static_cast<std::uint64_t>(l.width)*width(l.sample);const auto rows=std::min<std::uint64_t>(l.height,std::max<std::uint64_t>(1,1048576U/row));const auto strips=(static_cast<std::uint64_t>(l.height)+rows-1)/rows;constexpr std::uint64_t tags=11,ifd_end=16+8+20*tags+8;const auto table=aligned(ifd_end),counts=table+(strips>1?8*strips:0),data=counts+(strips>1?8*strips:0);if(n>limit-data)throw std::length_error("BigTIFF output exceeds budget");
    out.write("II",2);put(out,43,2);put(out,8,2);put(out,0,2);put(out,16,8);put(out,tags,8);
    entry(out,256,4,1,l.width);entry(out,257,4,1,l.height);entry(out,258,3,1,width(l.sample)*8U);entry(out,259,3,1,1);entry(out,262,3,1,1);entry(out,273,16,strips,strips>1?table:data);entry(out,277,3,1,1);entry(out,278,4,1,rows);entry(out,279,16,strips,strips>1?counts:n);entry(out,284,3,1,1);entry(out,339,3,1,floating(l.sample)?3U:signed_integer(l.sample)?2U:1U);put(out,0,8);
    for(auto i=ifd_end;i<table;++i)out.put('\0');
    if(strips>1){for(std::uint64_t i=0;i<strips;++i)put(out,data+i*rows*row,8);for(std::uint64_t i=0;i<strips;++i)put(out,std::min(rows,static_cast<std::uint64_t>(l.height)-i*rows)*row,8);}if(!out)throw std::runtime_error("BigTIFF header write failed");}
// Write independent strips, patching checked classic or BigTIFF offset/count tables.
class CompressedTiffWriter {
    std::ostream& out_;Layout layout_;Compression method_;std::stop_token stop_;
    unsigned field_;std::uint64_t output_limit_;unsigned predictor_;
    std::uint64_t row_bytes_{},rows_{},strips_{},offset_table_{},count_table_{};
    std::uint64_t offset_field_{},count_field_{};int written_{};
    Bytes pending_,scratch_;std::vector<std::uint64_t> offsets_,counts_;
    // Read the current checked output position without accepting a failed tellp.
    [[nodiscard]] std::uint64_t position(){const auto pos=out_.tellp();if(pos<0||static_cast<std::uint64_t>(pos)>output_limit_)throw std::runtime_error("Invalid scientific TIFF output position");return static_cast<std::uint64_t>(pos);}
    // Publish one complete strip into the private staging stream.
    void flush(){
        if(pending_.empty())return;
        cancel(stop_);Bytes codes;
        if(predictor_!=1U){for(std::size_t at=0;at<pending_.size();at+=row_bytes_){cancel(stop_);auto row=std::span<unsigned char>(pending_).subspan(at,static_cast<std::size_t>(row_bytes_));
            if(predictor_==2U)compression::predict_integer(row,width(layout_.sample));else compression::predict_float(row,width(layout_.sample),scratch_);}}
        if(method_==Compression::PackBits){for(std::size_t at=0;at<pending_.size();at+=row_bytes_){cancel(stop_);compression::pack_bits(std::span<const unsigned char>(pending_).subspan(at,static_cast<std::size_t>(row_bytes_)),codes);}}
        else if(method_==Compression::Lzw||method_==Compression::LzwPredictor)codes=compression::lzw(pending_,stop_);
        else if(method_==Compression::Deflate||method_==Compression::DeflatePredictor)codes=compression::deflate(pending_,false,stop_);
        const auto data=method_==Compression::None||method_==Compression::Preserve?std::span<const unsigned char>(pending_):std::span<const unsigned char>(codes);
        const auto at=position();if(data.size()>output_limit_-at)throw std::length_error("Scientific TIFF output exceeds container budget");
        offsets_.push_back(at);counts_.push_back(data.size());write(out_,data);pending_.clear();
    }
public:
    // Reserve sorted directory entries and bounded offset/count tables in either grammar.
    CompressedTiffWriter(std::ostream& out,Layout l,Compression method,bool big,std::stop_token stop):out_(out),layout_(l),method_(method),stop_(stop),field_(big?8U:4U),output_limit_(big?limit:bigtiff::classic_file_limit),predictor_(method==Compression::DeflatePredictor||method==Compression::LzwPredictor?(floating(l.sample)?3U:2U):1U){
        using namespace bigtiff::detail;(void)extent(l);
        row_bytes_=static_cast<std::uint64_t>(l.width)*width(l.sample);rows_=std::min<std::uint64_t>(l.height,std::max<std::uint64_t>(1,1048576U/row_bytes_));strips_=1+(l.height-1U)/rows_;
        const std::uint64_t tags=predictor_==1U?11U:12U,ifd_end=big?16U+8U+20U*tags+8U:8U+2U+12U*tags+4U;
        offset_table_=aligned(ifd_end);count_table_=offset_table_+(strips_>1?field_*strips_:0);
        const auto data=count_table_+(strips_>1?field_*strips_:0);
        const unsigned code=method_==Compression::None||method_==Compression::Preserve?1U:method_==Compression::PackBits?32773U:method_==Compression::Lzw||method_==Compression::LzwPredictor?5U:8U;
        if(data>output_limit_||(code==1U&&extent(l)>output_limit_-data))throw std::length_error("Scientific TIFF output exceeds container budget");
        out_.write("II",2);put(out_,big?43U:42U,2);if(big){put(out_,8,2);put(out_,0,2);}put(out_,big?16U:8U,field_);put(out_,tags,big?8U:2U);
        // Emit one entry in the chosen directory grammar.
        const auto emit=[&](unsigned tag,unsigned type,std::uint64_t count,std::uint64_t value){entry(out_,tag,type,count,value,field_);};
        emit(256,4,1,l.width);emit(257,4,1,l.height);emit(258,3,1,width(l.sample)*8U);emit(259,3,1,code);emit(262,3,1,1);
        offset_field_=position()+4U+field_;emit(273,big?16U:4U,strips_,strips_>1?offset_table_:data);emit(277,3,1,1);emit(278,4,1,rows_);
        count_field_=position()+4U+field_;emit(279,big?16U:4U,strips_,strips_>1?count_table_:0U);emit(284,3,1,1);
        if(predictor_!=1U)emit(317,3,1,predictor_);
        emit(339,3,1,floating(l.sample)?3U:signed_integer(l.sample)?2U:1U);put(out_,0,field_);
        for(auto i=ifd_end;i<data;++i)out_.put('\0');
        if(!out_)throw std::runtime_error("Scientific TIFF directory write failed");
        pending_.reserve(static_cast<std::size_t>(row_bytes_*rows_));offsets_.reserve(static_cast<std::size_t>(strips_));counts_.reserve(static_cast<std::size_t>(strips_));
    }
    // Accept exactly one canonical top-down row; retain only a bounded strip.
    void row(std::span<const unsigned char> bytes){
        if(written_>=layout_.height||bytes.size()!=row_bytes_)throw std::logic_error("TIFF row contract violated");
        pending_.insert(pending_.end(),bytes.begin(),bytes.end());++written_;
        if(pending_.size()==rows_*row_bytes_||written_==layout_.height)flush();
    }
    // Patch tables and restore the stream end; never publish an incomplete image.
    void finish(){
        if(written_!=layout_.height||offsets_.size()!=strips_||!pending_.empty())throw std::logic_error("Incomplete scientific TIFF output");
        const auto end=position();using bigtiff::detail::put;
        out_.seekp(static_cast<std::streamoff>(strips_==1?offset_field_:offset_table_));for(auto v:offsets_)put(out_,v,field_);
        out_.seekp(static_cast<std::streamoff>(strips_==1?count_field_:count_table_));for(auto v:counts_)put(out_,v,field_);
        out_.seekp(static_cast<std::streamoff>(end));if(!out_)throw std::runtime_error("Cannot finalize scientific TIFF tables");
    }
};
// Emit the versioned internal packed format with exact sample identifiers.
inline void packed_header(std::ostream& out,Layout l){using bigtiff::detail::put;out.write("BPSMONO1",8);put(out,l.width,4);put(out,l.height,4);put(out,static_cast<unsigned char>(l.sample),1);put(out,0,7);}
// Generate a compatible NPY v1 header with C-order little-endian primitive samples.
inline void npy_header(std::ostream& out,Layout l){
    const auto n=width(l.sample);if(l.sample==Sample::F8E5M2)throw std::invalid_argument("NPY has no standard FP8 scalar descriptor");
    const char kind=floating(l.sample)?'f':signed_integer(l.sample)?'i':'u';
    std::string d;d+=n==1?'|':'<';d+=kind;d+=static_cast<char>('0'+n);
    std::string h="{'descr': '"+d+"', 'fortran_order': False, 'shape': ("+std::to_string(l.height)+", "+std::to_string(l.width)+"), }";
    h.append((64U-(10U+h.size()+1U)%64U)%64U,' ');h+='\n';
    if(extent(l)>limit-10U-h.size())throw std::length_error("NPY output exceeds budget");
    constexpr std::array<unsigned char,8> magic{147,'N','U','M','P','Y',1,0};write(out,magic);bigtiff::detail::put(out,h.size(),2);out.write(h.data(),static_cast<std::streamsize>(h.size()));
    if(!out)throw std::runtime_error("NPY header write failed");
}
// Emit a little-endian, unit-scale grayscale PFM header.
inline void pfm_header(std::ostream& out,Layout l){
    if(l.sample!=Sample::F32)throw std::invalid_argument("PFM requires float32 samples (no implicit narrowing)");
    const std::string h="Pf\n"+std::to_string(l.width)+" "+std::to_string(l.height)+"\n-1.0\n";
    if(extent(l)>limit-h.size())throw std::length_error("PFM output exceeds budget");
    out.write(h.data(),static_cast<std::streamsize>(h.size()));if(!out)throw std::runtime_error("PFM header write failed");
}
// Build one standard ZIP archive containing an NPY member, using STORE or raw DEFLATE.
inline void write_npz(std::ostream& out,std::span<const unsigned char> npy,Compression method,std::stop_token stop){
    using bigtiff::detail::put;
    if(npy.empty()||npy.size()>compression::block_budget)throw std::length_error("NPZ member exceeds 64 MiB decoded budget");
    const bool stored=method==Compression::None;Bytes compressed;
    if(!stored)compressed=compression::deflate(npy,true,stop);
    const auto data=stored?npy:std::span<const unsigned char>(compressed);
    const auto crc=~cs::detail::crc32_update(0xffffffffU,npy.data(),npy.size());
    constexpr std::string_view name="arr_0.npy";
    const auto cd_at=30U+name.size()+data.size(),cd_size=46U+name.size();const unsigned codec=stored?0U:8U;
    // Local file header, complete data, one central entry and exact end record.
    put(out,0x04034b50U,4);put(out,20,2);put(out,0,2);put(out,codec,2);put(out,0,2);put(out,33,2);put(out,crc,4);put(out,data.size(),4);put(out,npy.size(),4);put(out,name.size(),2);put(out,0,2);out.write(name.data(),static_cast<std::streamsize>(name.size()));
    write(out,data);cancel(stop);
    put(out,0x02014b50U,4);put(out,20,2);put(out,20,2);put(out,0,2);put(out,codec,2);put(out,0,2);put(out,33,2);put(out,crc,4);put(out,data.size(),4);put(out,npy.size(),4);put(out,name.size(),2);put(out,0,2);put(out,0,2);put(out,0,2);put(out,0,2);put(out,0,4);put(out,0,4);out.write(name.data(),static_cast<std::streamsize>(name.size()));
    put(out,0x06054b50U,4);put(out,0,2);put(out,0,2);put(out,1,2);put(out,1,2);put(out,cd_size,4);put(out,cd_at,4);put(out,0,2);
    if(!out)throw std::runtime_error("NPZ archive write failed");
}
} // namespace detail
// Inspect every HDU header in source order, including empty primary and table-only files.
[[nodiscard]] inline std::string inspect_fits_metadata(const std::filesystem::path& path,std::stop_token stop={}){
    auto file=detail::unwrap_fits(detail::File(path),stop);
    std::string report="FITS source header cards (80 ASCII characters per card).\n"
        "Offsets refer to the unwrapped FITS stream. Table previews show raw stored values; physical calibration, null conventions and WCS transforms are not applied.\n";
    static_cast<void>(detail::fits_scan(file,std::numeric_limits<std::uint64_t>::max(),stop,&report));return report;
}
// Expose validated native geometry and sample type without decoding or displaying pixels.
// Return the number of ordered FITS image planes, including image extensions.
[[nodiscard]] inline unsigned fits_plane_count(const std::filesystem::path& path,std::stop_token stop={}){
    auto file=detail::unwrap_fits(detail::File(path),stop);return detail::fits_select(file,0U,stop).frames;
}
// Inspect one selected FITS plane using the native, unscaled scientific contract.
[[nodiscard]] inline Layout inspect_fits_plane(const std::filesystem::path& path,std::uint64_t plane,std::stop_token stop={}){
    auto source=detail::open(path,stop,{},plane);
    if(!std::holds_alternative<detail::Fits>(source)&&!std::holds_alternative<detail::FitsCompressed>(source))
        throw std::invalid_argument("FITS plane inspection requires FITS input");
    // Borrow the exact native storage layout.
    return std::visit([](const auto& reader){return reader.layout();},source);
}
// Inspect the selected native plane and its logical plane count.
[[nodiscard]] inline std::pair<Layout,unsigned> inspect_plane(const std::filesystem::path& path,
        std::optional<std::uint64_t> plane={},std::stop_token stop={}){
    auto source=detail::open(path,stop,{},plane);
    // Single-plane formats expose no frame enumeration method.
    return std::visit([](const auto& reader)->std::pair<Layout,unsigned>{
        if constexpr(requires{reader.frames();})return {reader.layout(),reader.frames()};
        else return {reader.layout(),1U};
    },source);
}
// Copy only the validated descriptions, releasing decoded array storage after inspection.
[[nodiscard]] inline std::vector<detail::ArrayMember> inspect_numpy_members(const std::filesystem::path& path,std::stop_token stop={}) {
    auto source=detail::open(path,stop);
    if (const auto* npz=std::get_if<detail::Npz>(&source)) return npz->members();
    if (const auto* npy=std::get_if<detail::Npy>(&source)) return {{"",npy->array_info(),0}};
    throw std::invalid_argument("NumPy member inspection requires NPY or NPZ input");
}
// Borrow validated NPY/NPZ layout metadata for the read-only inspector.
[[nodiscard]] inline detail::ArrayInfo inspect_numpy_array(const std::filesystem::path& path,std::stop_token stop={}){
    auto source=detail::open(path,stop);
    // Only the primitive NumPy readers expose an array descriptor.
    return std::visit([](const auto& reader)->detail::ArrayInfo{
        if constexpr(requires{reader.array_info();})return reader.array_info();
        else throw std::invalid_argument("NumPy array metadata requires NPY or NPZ input");
    },source);
}
[[nodiscard]] inline Layout inspect(const std::filesystem::path& path,std::stop_token stop={}){auto source=detail::open(path,stop);return std::visit([](const auto& s){return s.layout();},source);}
// Write a packed native plane using a bounded row callback, without interpreting sample bits.
template<class FillRow> inline void write_packed(const std::filesystem::path& output,Layout layout,FillRow&& fill,std::stop_token stop={}) {
    using namespace detail;cancel(stop);const auto n=extent(layout);
    if(n>limit-24U)throw std::length_error("Packed scientific output exceeds budget");
    if(std::filesystem::symlink_status(output).type()!=std::filesystem::file_type::not_found)throw std::invalid_argument("Scientific destination already exists");
    bigtiff::detail::Staging stage(output);std::ofstream out(stage.path(),std::ios::binary|std::ios::trunc);
    if(!out)throw std::runtime_error("Cannot create packed scientific output");
    packed_header(out,layout);Bytes row(static_cast<std::size_t>(layout.width)*width(layout.sample));
    for(int y=0;y<layout.height;++y){cancel(stop);fill(y,std::span<unsigned char>(row));write(out,row);}
    out.close();if(!out)throw std::runtime_error("Cannot flush packed scientific output");
    cancel(stop);std::filesystem::create_hard_link(stage.path(),output);
}
// Produce a new scientific derivative with exact bit-permutation geometry and bounded row memory.
// FITS and BigTIFF promote FP8 to binary32; FITS also promotes binary16. No integer is converted via floating point.
inline void convert(const std::filesystem::path& input,const std::filesystem::path& output,Format format,Edit edit={},std::stop_token stop={}) {
    using namespace detail;cancel(stop);
    const bool tiff=format==Format::BigTiff||format==Format::Tiff;
    const auto c=edit.compression;
    const bool valid=c==Compression::Preserve||
        (c==Compression::None&&(tiff||format==Format::Fits||format==Format::Npz||format==Format::Exr))||
        (tiff&&(c==Compression::PackBits||c==Compression::Deflate||c==Compression::Lzw||c==Compression::DeflatePredictor||c==Compression::LzwPredictor))||
        ((format==Format::Npz||format==Format::Exr)&&c==Compression::Deflate)||
        (format==Format::Exr&&(c==Compression::Rle||c==Compression::Zips))||
        (format==Format::Fits&&(c==Compression::Gzip||c==Compression::GzipShuffle||c==Compression::Rice));
    if(format>Format::Tiff||edit.operation>Operation::Subtract||!valid)throw std::invalid_argument("Invalid scientific conversion operation");
    if(std::filesystem::symlink_status(output).type()!=std::filesystem::file_type::not_found)throw std::invalid_argument("Scientific destination already exists");
    auto source=open(input,stop,edit.source_raw,edit.source_plane);const auto original=std::visit([](const auto& s){return s.layout();},source);auto target=original;
    const bool same=(format==Format::Fits&&(std::holds_alternative<Fits>(source)||std::holds_alternative<FitsCompressed>(source)))||(tiff&&std::holds_alternative<Tiff>(source)&&(std::get<Tiff>(source).big()==(format==Format::BigTiff)))||(format==Format::Packed&&std::holds_alternative<Packed>(source))||(format==Format::Npy&&std::holds_alternative<Npy>(source))||(format==Format::Pfm&&std::holds_alternative<Pfm>(source))||(format==Format::Npz&&std::holds_alternative<Npz>(source))||(format==Format::Exr&&std::holds_alternative<Exr>(source));
    // Only a same-format identity copy can preserve arbitrary source metadata verbatim.
    const bool identity=edit.operation==Operation::Copy&&same&&edit.compression==Compression::Preserve&&!edit.source_plane;
    std::optional<Source> reference;
    if(edit.operation==Operation::Subtract){
        if(!edit.reference)throw std::invalid_argument("Scientific subtraction requires a reference image");
        reference.emplace(open(*edit.reference,stop,edit.reference_raw,edit.reference_plane));
        // Both calibrated planes must share exact geometry and sample encoding.
        const auto l=std::visit([](const auto& s){return s.layout();},*reference);
        if(l.width!=original.width||l.height!=original.height||l.sample!=original.sample)
            throw std::invalid_argument("Scientific subtraction requires identical dimensions and sample type");
        // Require an explicit metadata-loss decision for the calibration frame as well.
        if(!edit.discard_metadata&&std::visit([](const auto& s){return s.metadata();},*reference))
            throw std::invalid_argument("Scientific reference metadata requires explicit discard permission");
    }else if(edit.reference||edit.reference_raw||edit.reference_plane)throw std::invalid_argument("Unexpected scientific reference image");
    if(!identity&&!edit.discard_metadata&&std::visit([](const auto& s){return s.metadata();},source))throw std::invalid_argument("Scientific metadata/WCS would be lost; explicit discard permission required");
    if(edit.operation==Operation::Crop){const auto r=edit.area;if(r.x<0||r.y<0||r.w<1||r.h<1||r.x>original.width-r.w||r.y>original.height-r.h)throw std::invalid_argument("Scientific crop outside array");target.width=r.w;target.height=r.h;}
    if((format!=Format::Packed&&format!=Format::Raw&&original.sample==Sample::F8E5M2)||((format==Format::Fits||format==Format::Pfm)&&original.sample==Sample::F16))target.sample=Sample::F32;
    const auto size=extent(target);if(format==Format::Packed&&size>limit-24U)throw std::length_error("Packed scientific output exceeds budget");bigtiff::detail::Staging stage(output);std::ofstream out(stage.path(),std::ios::binary|std::ios::trunc);if(!out)throw std::runtime_error("Cannot create scientific output");
    // Copy directly from the file already validated above.
    if(identity)std::visit([&](auto& s){s.copy(out,stop);},source);
    else{
        std::optional<CompressedTiffWriter> compressed_tiff;std::optional<FitsCompressedWriter> compressed_fits;std::optional<ExrWriter> exr;Bytes npy_member;
        if(format==Format::Npz){
            std::ostringstream header(std::ios::binary|std::ios::out);npy_header(header,target);const auto h=header.str();
            if(size>compression::block_budget-h.size())throw std::length_error("NPZ member exceeds 64 MiB decoded budget");
            npy_member.reserve(static_cast<std::size_t>(size)+h.size());npy_member.insert(npy_member.end(),h.begin(),h.end());
        }
        else if(format==Format::Exr)exr.emplace(out,target,edit.compression,stop);
        else if(format==Format::Fits){if(c==Compression::Gzip||c==Compression::GzipShuffle||c==Compression::Rice)compressed_fits.emplace(out,target,c,stop);else fits_header(out,target);}
        else if(tiff){if(format==Format::Tiff||edit.compression>Compression::None)compressed_tiff.emplace(out,target,edit.compression,format==Format::BigTiff,stop);else tiff_header(out,target);}
        else if(format==Format::Packed)packed_header(out,target);else if(format==Format::Npy)npy_header(out,target);else if(format==Format::Pfm)pfm_header(out,target);
        const auto src_bytes=width(original.sample),dst_bytes=width(target.sample);Bytes row(static_cast<std::size_t>(original.width)*src_bytes),result(static_cast<std::size_t>(target.width)*dst_bytes),ref_row(reference?row.size():0U);
        for(int file_y=0;file_y<target.height;++file_y){cancel(stop);const int y=format==Format::Pfm?target.height-1-file_y:file_y;const int sy=edit.operation==Operation::FlipY?original.height-1-y:edit.operation==Operation::Crop?edit.area.y+y:y;
            // Decode both rows through the same canonical bit representation.
            std::visit([&](auto& s){s.row(sy,row);},source);
            if(reference){
                // Subtract matching samples in place before any required format promotion.
                std::visit([&](auto& s){s.row(sy,ref_row);},*reference);
                for(std::size_t i=0;i<row.size();i+=src_bytes){
                    const auto a=bigtiff::detail::number(std::span<const unsigned char>(row).subspan(i,src_bytes),true);
                    const auto b=bigtiff::detail::number(std::span<const unsigned char>(ref_row).subspan(i,src_bytes),true);
                    const auto code=subtract(a,b,original.sample);
                    for(unsigned k=0;k<src_bytes;++k)row[i+k]=static_cast<unsigned char>(code>>(8U*k));
                }
            }
            for(int x=0;x<target.width;++x){const int sx=edit.operation==Operation::FlipX?original.width-1-x:edit.operation==Operation::Crop?edit.area.x+x:x;const auto offset=static_cast<std::size_t>(sx)*src_bytes;auto* dst=result.data()+static_cast<std::size_t>(x)*dst_bytes;
                if(target.sample==original.sample)std::copy_n(row.data()+offset,src_bytes,dst);
                else{const auto bits=static_cast<std::uint16_t>(bigtiff::detail::number(std::span<const unsigned char>(row).subspan(offset,src_bytes),true));const auto p=promote(bits,original.sample);for(unsigned i=0;i<4;++i)dst[i]=static_cast<unsigned char>(p>>(8U*i));}}
            if(format==Format::Fits)to_fits(result,target.sample);
            if(compressed_tiff)compressed_tiff->row(result);else if(compressed_fits)compressed_fits->row(result);else if(exr)exr->row(result);else if(format==Format::Npz)npy_member.insert(npy_member.end(),result.begin(),result.end());else write(out,result);
        }
        if(compressed_tiff)compressed_tiff->finish();
        if(compressed_fits)compressed_fits->finish();
        if(exr)exr->finish();
        if(format==Format::Npz)write_npz(out,npy_member,edit.compression,stop);
        if(format==Format::Fits&&!compressed_fits){const auto padding=(fits_block-size%fits_block)%fits_block;std::array<unsigned char,fits_block> zero{};write(out,std::span<const unsigned char>(zero).first(static_cast<std::size_t>(padding)));}
    }
    out.close();if(!out)throw std::runtime_error("Cannot flush scientific output");cancel(stop);std::filesystem::create_hard_link(stage.path(),output);
}
} // namespace bps::science
