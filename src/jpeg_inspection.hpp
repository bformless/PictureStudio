#pragma once

#include "sha256.hpp"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <istream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <vector>

namespace cs::jpeg_inspection {

inline constexpr std::uint64_t max_file_bytes=64ULL*1024U*1024U;
inline constexpr std::size_t max_segments=4096,max_tables=1024;

// Record all observed definitions in original zig-zag order, not a quality guess.
struct Quantization {
    std::uint64_t offset{};
    unsigned id{},bits{};
    std::array<unsigned,64> values{};
};
// Retain the component's stored sampling factors and quantization selector.
struct Component {unsigned id{},horizontal{},vertical{},table{};};
// Describe the first complete marker stream; trailing bytes are counted separately.
struct Inspection {
    unsigned process{},width{},height{},precision{},scans{},comments{},jfif{},exif{},icc{},adobe{};
    std::uint64_t bytes{},end_offset{},restarts{},stuffed{};
    std::array<unsigned,16> app{};
    std::vector<Component> components;
    std::vector<Quantization> tables;
    std::string sha256; // Hash of the complete consumed stream, including trailing bytes.
};

namespace detail {
// Read sequentially with fixed memory, a byte budget and cooperative cancellation.
class Reader {
    std::istream& input_;
    std::stop_token stop_;
    std::uint64_t limit_,offset_{};
    // Own a fixed-capacity read buffer outside the caller stack.
    std::vector<char> buffer_;
    std::size_t pos_{},size_{};
    Sha256* digest_{};
public:
    // Bind one caller-owned binary stream; no seeks or writes.
    Reader(std::istream& input,std::uint64_t limit,std::stop_token stop,Sha256* digest=nullptr)
        :input_(input),stop_(stop),limit_(limit),buffer_(16384U),digest_(digest) {}
    // Return the number of consumed bytes, excluding buffered unread bytes.
    [[nodiscard]] std::uint64_t offset() const noexcept {return offset_;}
    // Return -1 only on clean EOF; reject I/O failure and budget overflow.
    int next() {
        if (pos_==size_) {
            if (stop_.stop_requested()) throw std::runtime_error("JPEG inspection cancelled");
            // Read at most one byte past the budget to distinguish EOF from overflow.
            const auto request=static_cast<std::streamsize>(std::min<std::uint64_t>(buffer_.size(),limit_-offset_+1U));
            if (input_.bad() || (input_.fail()&&!input_.eof())) throw std::runtime_error("JPEG read failed");
            if (input_.eof()) return -1;
            input_.read(buffer_.data(),request);
            if (input_.bad() || (input_.fail()&&!input_.eof())) throw std::runtime_error("JPEG read failed");
            size_=static_cast<std::size_t>(input_.gcount());pos_=0;
            if (!size_) {if (!input_.eof()) throw std::runtime_error("JPEG read failed");return -1;}
            // Hash the same bytes as the parser; an over-budget read cannot publish a digest.
            if (digest_) digest_->update({reinterpret_cast<const unsigned char*>(buffer_.data()),size_});
        }
        if (offset_==limit_) throw std::length_error("JPEG inspection byte budget exceeded");
        ++offset_;return static_cast<unsigned char>(buffer_[pos_++]);
    }
    // Require one byte from a structural field.
    unsigned byte() {const int n=next();if (n<0) throw std::invalid_argument("Truncated JPEG marker stream");return static_cast<unsigned>(n);}
    // Decode an unsigned big-endian segment length.
    unsigned word() {const auto hi=byte(),lo=byte();return hi*256U+lo;}
};
// Identify fixed binary metadata signatures without interpreting private data.
template<std::size_t N> bool prefix(const std::vector<unsigned char>& b,const char (&s)[N]) {
    if (b.size()<N-1U) return false;
    for (std::size_t i=0;i<N-1U;++i) if (b[i]!=static_cast<unsigned char>(s[i])) return false;
    return true;
}
// Decode an already bounds-checked big-endian field in one segment.
inline unsigned word(const std::vector<unsigned char>& b,std::size_t at) noexcept {return static_cast<unsigned>(b[at])*256U+b[at+1U];}
// Validate the explicitly supported single DCT frame header.
inline void frame(Inspection& r,unsigned marker,const std::vector<unsigned char>& b) {
    if (r.process || b.size()<6U) throw std::invalid_argument("Invalid or multiple JPEG frames");
    const auto count=static_cast<unsigned>(b[5]);
    if (!count || b.size()!=6U+3U*count || (marker==0xc2U && count>4U)) throw std::invalid_argument("Invalid JPEG frame component count");
    r.precision=b[0];r.height=word(b,1);r.width=word(b,3);
    if (!r.width || !r.height || (r.precision!=8U && (marker==0xc0U || r.precision!=12U))) throw std::invalid_argument("Unsupported JPEG sample precision or deferred dimensions");
    r.process=marker;std::array<bool,256> ids{};
    for (std::size_t i=0;i<count;++i) {
        const std::size_t k=6U+3U*i;const unsigned id=b[k],h=b[k+1U]>>4U,v=b[k+1U]&15U,t=b[k+2U];
        if (ids[id] || h<1U || h>4U || v<1U || v>4U || t>3U) throw std::invalid_argument("Invalid JPEG frame component");
        ids[id]=true;r.components.push_back({id,h,v,t});
    }
}
// Parse every DQT definition, including replacements, without estimating quality.
inline void quantization(Inspection& r,std::uint64_t offset,const std::vector<unsigned char>& b,std::array<unsigned,4>& current) {
    if (b.empty()) throw std::invalid_argument("Empty JPEG DQT segment");
    std::size_t p=0;
    while (p<b.size()) {
        if (r.tables.size()==max_tables) throw std::length_error("JPEG DQT count exceeds budget");
        const unsigned flags=b[p++],size=flags>>4U,id=flags&15U;
        if (size>1U || id>3U || b.size()-p<64U*(size+1U)) throw std::invalid_argument("Invalid JPEG DQT definition");
        Quantization q;q.offset=offset;q.id=id;q.bits=8U*(size+1U);
        for (auto& v:q.values) {
            v=b[p++];if (size) v=v*256U+b[p++];
            if (!v) throw std::invalid_argument("Zero JPEG quantization entry");
        }
        current[id]=q.bits;r.tables.push_back(q);
    }
}
// Check scan framing and referenced quantization tables; do not decode entropy data.
inline void scan(Inspection& r,const std::vector<unsigned char>& b,const std::array<unsigned,4>& current) {
    if (!r.process || b.size()<4U) throw std::invalid_argument("JPEG scan before frame or truncated scan");
    const unsigned n=b[0];
    if (!n || n>4U || n>r.components.size() || b.size()!=4U+2U*n) throw std::invalid_argument("Invalid JPEG scan length");
    std::array<bool,256> ids{};unsigned blocks=0;
    for (std::size_t i=0;i<n;++i) {
        const unsigned id=b[1U+2U*i],selector=b[2U+2U*i];
        // Match the declared component identifier rather than assuming RGB ordering.
        const auto c=std::find_if(r.components.begin(),r.components.end(),[id](const Component& x){return x.id==id;});
        if (ids[id] || c==r.components.end() || selector>>4U>3U || (selector&15U)>3U) throw std::invalid_argument("Invalid JPEG scan component");
        ids[id]=true;blocks+=c->horizontal*c->vertical;
        if (!current[c->table] || (r.precision==8U && current[c->table]!=8U)) throw std::invalid_argument("Missing or incompatible JPEG quantization table");
    }
    if (n>1U && blocks>10U) throw std::invalid_argument("Invalid JPEG interleaved sampling");
    const unsigned first=b[1U+2U*n],last=b[2U+2U*n],approx=b[3U+2U*n];
    if (r.process==0xc2U) {
        if (first>last || last>63U || (!first&&last) || (first&&n!=1U) || (approx>>4U)>13U || (approx&15U)>13U) throw std::invalid_argument("Invalid progressive JPEG scan parameters");
    } else if (first!=0U || last!=63U || approx!=0U) throw std::invalid_argument("Invalid sequential JPEG scan parameters");
    ++r.scans;
}
} // namespace detail

// Inspect an original JPEG byte stream, with explicit bounded non-decoding scope.
[[nodiscard]] inline Inspection inspect(std::istream& input,std::uint64_t limit=max_file_bytes,std::stop_token stop={}) {
    if (!limit || limit>max_file_bytes) throw std::invalid_argument("Invalid JPEG inspection budget");
    Sha256 digest;detail::Reader reader(input,limit,stop,&digest);Inspection r;std::array<unsigned,4> current{};
    if (reader.byte()!=0xffU || reader.byte()!=0xd8U) throw std::invalid_argument("JPEG SOI marker not found");
    bool entropy=false;std::size_t segments=0;
    for (;;) {
        unsigned marker=reader.byte();
        if (marker!=0xffU) {if (entropy) continue;throw std::invalid_argument("Expected JPEG marker");}
        auto offset=reader.offset()-1U;
        do {marker=reader.byte();if (marker==0xffU) offset=reader.offset()-1U;} while (marker==0xffU);
        if (entropy && marker==0U) {++r.stuffed;continue;}
        if (entropy && marker>=0xd0U && marker<=0xd7U) {++r.restarts;continue;}
        entropy=false;
        if (++segments>max_segments) throw std::length_error("JPEG segment count exceeds budget");
        if (marker==0xd9U) {
            if (!r.process || !r.scans) throw std::invalid_argument("JPEG EOI before image scan");
            r.end_offset=reader.offset();break;
        }
        const bool app=marker>=0xe0U && marker<=0xefU;
        if (!app && marker!=0xfeU && marker!=0xdbU && marker!=0xc0U && marker!=0xc1U && marker!=0xc2U && marker!=0xc4U && marker!=0xddU && marker!=0xdaU) throw std::invalid_argument("Unsupported or misplaced JPEG marker");
        const auto length=reader.word();if (length<2U) throw std::invalid_argument("Invalid JPEG segment length");
        std::vector<unsigned char> data(length-2U);
        for (auto& x:data) x=static_cast<unsigned char>(reader.byte());
        if (marker==0xdbU) detail::quantization(r,offset,data,current);
        else if (marker==0xc0U || marker==0xc1U || marker==0xc2U) detail::frame(r,marker,data);
        else if (marker==0xdaU) {detail::scan(r,data,current);entropy=true;}
        else if (marker==0xddU && data.size()!=2U) throw std::invalid_argument("Invalid JPEG restart interval length");
        else if (marker==0xfeU) ++r.comments;
        else if (app) {
            ++r.app[marker-0xe0U];
            if (marker==0xe0U && detail::prefix(data,"JFIF\0")) ++r.jfif;
            if (marker==0xe1U && detail::prefix(data,"Exif\0\0")) ++r.exif;
            if (marker==0xe2U && detail::prefix(data,"ICC_PROFILE\0")) ++r.icc;
            if (marker==0xeeU && detail::prefix(data,"Adobe")) ++r.adobe;
        }
    }
    while (reader.next()>=0) {}
    r.bytes=reader.offset();r.sha256=digest.hex_digest();return r;
}

// Format a deterministic plain-text report; no decoded-content or authenticity verdict.
[[nodiscard]] inline std::string report(const Inspection& r) {
    std::ostringstream s;s.imbue(std::locale::classic());
    s<<"JPEG marker inspection (T.81 Annex B; no entropy decoding)\n"
     <<"Process: SOF"<<r.process-0xc0U<<"; width: "<<r.width<<"; height: "<<r.height<<"; sample bits: "<<r.precision<<"\n"
     <<"File bytes: "<<r.bytes<<"; first EOI end: "<<r.end_offset<<"; trailing bytes: "<<r.bytes-r.end_offset<<"\n"
     <<"Scans: "<<r.scans<<"; restart markers: "<<r.restarts<<"; stuffed bytes: "<<r.stuffed<<"\n"
     <<"Recognized metadata signatures (not validated): JFIF "<<r.jfif<<", Exif "<<r.exif<<", ICC "<<r.icc<<", Adobe "<<r.adobe<<"; COM "<<r.comments<<"\n";
    s<<"SHA-256 of bytes read (including trailing data): "<<r.sha256<<'\n';
    for (std::size_t i=0;i<r.app.size();++i) if (r.app[i]) s<<"APP"<<i<<" segments: "<<r.app[i]<<"\n";
    for (const auto& c:r.components) s<<"Component "<<c.id<<": sampling "<<c.horizontal<<"x"<<c.vertical<<", DQT "<<c.table<<"\n";
    s<<"DQT definitions: "<<r.tables.size()<<" (file order, zig-zag coefficient order)\n";
    for (const auto& q:r.tables) {
        s<<"DQT at byte "<<q.offset<<", id "<<q.id<<", bits "<<q.bits<<"\n";
        for (std::size_t i=0;i<q.values.size();++i) s<<q.values[i]<<(i%8U==7U?'\n':' ');
    }
    s<<"Scope: first SOI..EOI marker stream; Huffman tables and entropy semantics not validated.\n"
     <<"No DCT coefficients, double-compression inference, quality estimate, metadata authentication or authenticity verdict.\n";
    return s.str();
}
} // namespace cs::jpeg_inspection
