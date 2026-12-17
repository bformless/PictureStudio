#pragma once
#include "cmyk_document.hpp"
#include <limits>

namespace cs::ink {
// Distinguish unsupported but possibly valid TIFF encodings from malformed inputs.
class UnsupportedTiff:public std::runtime_error {
public:
    // Carry a reason for explicit format fallback.
    explicit UnsupportedTiff(const char* reason):std::runtime_error(reason) {}
};
// Bounded classic TIFF reader for uncompressed native chunky CMYK/CMYKA strips.
class TiffReader {
public:
    // Read a bounded byte-addressable file; support both classic TIFF byte orders.
    explicit TiffReader(std::istream& in) {
        constexpr std::size_t max_file=pixel_limit*5U+profile_limit+4U*1024U*1024U;
        in.seekg(0,std::ios::end);const auto n=in.tellg();
        if (n<8 || n>static_cast<std::streamoff>(max_file)) throw std::invalid_argument("TIFF size outside native bounds");
        bytes_.resize(static_cast<std::size_t>(n));in.seekg(0,std::ios::beg);
        in.read(reinterpret_cast<char*>(bytes_.data()),static_cast<std::streamsize>(bytes_.size()));
        if (!in || in.peek()!=std::char_traits<char>::eof()) throw std::runtime_error("TIFF input changed during read");
        if (bytes_[0]=='I' && bytes_[1]=='I') little_=true;
        else if (bytes_[0]!='M' || bytes_[1]!='M') throw std::invalid_argument("Invalid TIFF byte order");
        if (number(2,2)!=42) throw UnsupportedTiff("Only classic TIFF is supported by the native reader");
        const auto first=number(4,4);if (first<8) throw std::invalid_argument("Invalid TIFF directory offset");
        const auto count=number(first,2);if (count>4096) throw std::invalid_argument("TIFF directory exceeds limit");
        const std::size_t entries=static_cast<std::size_t>(first)+2U;
        extent(entries,12U*count+4U);
        if (number(entries+12U*count,4)!=0) throw UnsupportedTiff("Multiple TIFF directories require explicit frame selection");
        // Accept unsorted input but reject duplicate tags, including unknown tags.
        for (std::size_t i=0;i<count;++i) {
            const auto at=entries+12U*i;const auto tag=number(at,2);
            if (std::any_of(tags_.begin(),tags_.end(),[tag](const Entry& e){return e.tag==tag;})) throw std::invalid_argument("Duplicate TIFF tag");
            tags_.push_back({tag,number(at+2,2),number(at+4,4),at+8});
        }
    }
    // Decode native ink samples and exact ICC bytes, with no RGB transform.
    [[nodiscard]] State decode() const {
        const auto w=scalar(256),h=scalar(257);const auto n=area(w,h);
        const auto depth=scalar(277,1);if (depth!=4 && depth!=5) throw UnsupportedTiff("TIFF is not CMYK/CMYKA");
        if (scalar(262)!=5 || scalar(332,1)!=1 || scalar(334,4)!=4) throw UnsupportedTiff("TIFF is not standard separated CMYK");
        if (scalar(259,1)!=1 || scalar(284,1)!=1 || scalar(274,1)!=1 || scalar(266,1)!=1 || find(324))
            throw UnsupportedTiff("TIFF needs compression, planar, orientation or tile handling");
        const auto& bits=required(258);if (bits.count!=depth) throw std::invalid_argument("TIFF sample size count mismatch");
        for (unsigned i=0;i<depth;++i) if (value(bits,i)!=8) throw UnsupportedTiff("Native TIFF supports 8-bit channels");
        if (const auto* format=find(339)) {
            if (format->count!=depth) throw std::invalid_argument("TIFF sample format count mismatch");
            for (unsigned i=0;i<depth;++i) if (value(*format,i)!=1) throw UnsupportedTiff("Native TIFF supports unsigned samples");
        }
        if (depth==5) {if (scalar(338)!=2) throw UnsupportedTiff("Native TIFF requires independent unassociated alpha");}
        else if (find(338)) throw std::invalid_argument("CMYK TIFF has unexpected extra samples");
        const auto rows=scalar(278,h);if (!rows) throw std::invalid_argument("Invalid TIFF rows per strip");
        const auto strips=1U+(h-1U)/rows;const auto& offsets=required(273);const auto& counts=required(279);
        if (offsets.count!=strips || counts.count!=strips) throw std::invalid_argument("TIFF strip count mismatch");
        // Prove all strip extents and exact uncompressed lengths before allocating samples.
        for (unsigned s=0,y=0;s<strips;++s) {
            const auto r=std::min(rows,h-y);const auto length=static_cast<std::size_t>(w)*r*depth;
            if (value(counts,s)!=length) throw std::invalid_argument("TIFF strip byte count mismatch");
            extent(value(offsets,s),length);y+=r;
        }
        std::vector<unsigned char> profile;
        if (const auto* e=find(34675)) {
            if (e->type!=7 || e->count<132 || e->count>profile_limit) throw std::invalid_argument("Invalid TIFF ICC tag");
            const auto at=data(*e,1);profile.assign(bytes_.begin()+static_cast<std::ptrdiff_t>(at),bytes_.begin()+static_cast<std::ptrdiff_t>(at+e->count));validate_profile(profile);
        }
        std::vector<Sample> samples(n);
        for (unsigned s=0,y=0;s<strips;++s) {
            const auto r=std::min(rows,h-y),at=value(offsets,s);const auto length=static_cast<std::size_t>(w)*r;
            for (std::size_t i=0;i<length;++i) {
                Sample p=0;for (unsigned c=0;c<depth;++c) p|=Sample(bytes_[static_cast<std::size_t>(at)+i*depth+c])<<(8U*c);
                samples[static_cast<std::size_t>(y)*w+i]=p;
            }
            y+=r;
        }
        return State(w,h,depth==5,std::move(samples),std::move(profile));
    }
private:
    // Store tag metadata without retaining pointers into mutable buffers.
    struct Entry {std::uint32_t tag,type,count;std::size_t inline_at;};
    std::vector<unsigned char> bytes_;std::vector<Entry> tags_;bool little_=false;
    // Validate a byte extent without overflow.
    void extent(std::size_t at,std::size_t count) const {
        if (at>bytes_.size() || count>bytes_.size()-at) throw std::invalid_argument("TIFF field outside file");
    }
    // Decode an integer of explicitly specified width and file byte order.
    [[nodiscard]] std::uint32_t number(std::size_t at,unsigned count) const {
        extent(at,count);std::uint32_t result=0;
        for (unsigned i=0;i<count;++i) result|=std::uint32_t(bytes_[at+i])<<(8U*(little_?i:count-1U-i));
        return result;
    }
    // Find a tag or return absence, not an invented value.
    [[nodiscard]] const Entry* find(unsigned tag) const noexcept {
        for (const auto& e:tags_) if (e.tag==tag) return &e;
        return nullptr;
    }
    // Require one present directory tag.
    [[nodiscard]] const Entry& required(unsigned tag) const {
        const auto* e=find(tag);if (!e) throw std::invalid_argument("Missing required TIFF tag");return *e;
    }
    // Resolve inline or indirect tag data and validate the full extent.
    [[nodiscard]] std::size_t data(const Entry& e,unsigned unit) const {
        const std::uint64_t size=std::uint64_t(e.count)*unit;if (size>bytes_.size()) throw std::invalid_argument("TIFF field length exceeds file");
        const auto at=size<=4?e.inline_at:static_cast<std::size_t>(number(e.inline_at,4));extent(at,static_cast<std::size_t>(size));return at;
    }
    // Read one SHORT or LONG value from a complete, validated field.
    [[nodiscard]] std::uint32_t value(const Entry& e,unsigned i) const {
        if (i>=e.count || (e.type!=3 && e.type!=4)) throw std::invalid_argument("Invalid TIFF integer field");
        const unsigned unit=e.type==3?2U:4U;return number(data(e,unit)+static_cast<std::size_t>(i)*unit,unit);
    }
    // Require an explicit scalar integer value.
    [[nodiscard]] std::uint32_t scalar(unsigned tag) const {
        const auto& e=required(tag);if (e.count!=1) throw std::invalid_argument("TIFF scalar count mismatch");return value(e,0);
    }
    // Apply only a specification-defined or declared supported default.
    [[nodiscard]] std::uint32_t scalar(unsigned tag,unsigned fallback) const {return find(tag)?scalar(tag):fallback;}
};
// Import a bounded uncompressed classic TIFF without a platform codec.
[[nodiscard]] inline State load_tiff(std::istream& in) {return TiffReader(in).decode();}
} // namespace cs::ink
