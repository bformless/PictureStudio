#pragma once

#include "jpeg_inspection.hpp"
#include <limits>
#include <memory>

namespace cs::jpeg_inspection {
inline constexpr std::uint64_t coefficient_block_limit=2'000'000;
inline constexpr int coefficient_min=-2047,coefficient_max=2047;
inline constexpr std::size_t coefficient_bins=4095;

// Frequency data for actual component blocks, excluding interleaved padding.
// Coefficients use the original JPEG zig-zag order, not reconstructed pixels.
struct CoefficientComponent {
    unsigned id{},columns{},rows{};
    std::uint64_t blocks{},padding{};
    std::vector<std::uint32_t> frequencies;
    // Return the observed signed coefficient count at a checked index.
    [[nodiscard]] std::uint32_t count(unsigned k,int value) const {
        if (k>=64U || value<coefficient_min || value>coefficient_max || frequencies.size()!=64U*coefficient_bins)
            throw std::invalid_argument("Invalid JPEG coefficient histogram index");
        return frequencies[static_cast<std::size_t>(k)*coefficient_bins+static_cast<std::size_t>(value-coefficient_min)];
    }
};
// Retain the component-local grids and actual counted restart markers.
struct CoefficientInspection {
    unsigned width{},height{},restart_interval{};
    std::uint64_t mcus{},restarts{},encoded_blocks{},end_offset{},bytes{};
    std::vector<CoefficientComponent> components;
};

namespace coefficient_detail {
// Canonical Huffman table; the first code and symbol offset are stored per length.
struct Huffman {
    std::array<unsigned,17> first{},counts{},offsets{};
    std::array<unsigned,256> symbols{};
    bool present=false;
};
using Tables=std::array<std::array<Huffman,4>,2>;

// Parse and validate a DHT payload without allocating a dense prefix table.
inline void huffman_tables(Tables& tables,const std::vector<unsigned char>& b,bool progressive=false) {
    if (b.empty()) throw std::invalid_argument("Empty JPEG DHT segment");
    std::size_t p=0;
    while (p<b.size()) {
        if (b.size()-p<17U) throw std::invalid_argument("Truncated JPEG Huffman table");
        const unsigned flags=b[p++],kind=flags>>4U,id=flags&15U;
        if (kind>1U || id>3U) throw std::invalid_argument("Invalid JPEG Huffman table selector");
        Huffman t;unsigned code=0,total=0;
        for (unsigned len=1;len<=16U;++len) {
            const unsigned n=b[p++],capacity=1U<<len;
            // JPEG forbids an all-ones code, including at the last populated length.
            if (n>capacity-code || (n && code+n==capacity) || n>256U-total)
                throw std::invalid_argument("Invalid JPEG canonical Huffman code lengths");
            t.first[len]=code;t.counts[len]=n;t.offsets[len]=total;
            total+=n;code=(code+n)*2U;
        }
        if (!total || total>b.size()-p) throw std::invalid_argument("Truncated or empty JPEG Huffman symbols");
        for (unsigned i=0;i<total;++i) {
            const unsigned symbol=b[p++];
            if (kind==0U && symbol>11U) throw std::invalid_argument("Invalid baseline JPEG DC category");
            if (kind==1U && ((symbol&15U)>10U || (!progressive && !(symbol&15U) && symbol!=0U && symbol!=0xf0U)))
                throw std::invalid_argument("Invalid baseline JPEG AC symbol");
            t.symbols[i]=symbol;
        }
        t.present=true;tables[kind][id]=t;
    }
}

// Read entropy bytes MSB first, unstuffing only FF00. Markers must occur at
// explicitly expected restart or end positions, never inside a coefficient.
class Entropy {
    detail::Reader& reader_;
    unsigned data_=0,left_=0;
public:
    // Borrow the underlying bounded byte reader at the first entropy byte.
    explicit Entropy(detail::Reader& reader):reader_(reader) {}
    // Consume a single coded bit; reject unexpected markers.
    unsigned bit() {
        if (!left_) {
            data_=reader_.byte();
            if (data_==0xffU && reader_.byte()!=0U) throw std::invalid_argument("Unexpected JPEG entropy marker");
            left_=8U;
        }
        return (data_>>(--left_))&1U;
    }
    // Decode one prefix using the canonical intervals for lengths 1..16.
    unsigned symbol(const Huffman& t) {
        unsigned code=0;
        for (unsigned len=1;len<=16U;++len) {
            code=code*2U+bit();
            if (code>=t.first[len] && code-t.first[len]<t.counts[len])
                return t.symbols[t.offsets[len]+code-t.first[len]];
        }
        throw std::invalid_argument("Invalid JPEG Huffman code");
    }
    // Read an unsigned extension field, at most fourteen bits in supported scans.
    unsigned field(unsigned size) {
        if (size>14U) throw std::invalid_argument("JPEG entropy field exceeds supported width");
        unsigned n=0;for (unsigned i=0;i<size;++i) n=n*2U+bit();return n;
    }
    // Decode JPEG receive/extend: leading-zero magnitudes represent negatives.
    int magnitude(unsigned size) {
        if (!size) return 0;
        const unsigned n=field(size);
        return n<(1U<<(size-1U))?static_cast<int>(n)-static_cast<int>((1U<<size)-1U):static_cast<int>(n);
    }
    // Require one-bit fill padding followed by a marker; allow FF fill.
    unsigned boundary() {
        const unsigned pad=(1U<<left_)-1U;
        if ((data_&pad)!=pad) throw std::invalid_argument("Invalid JPEG entropy padding bits");
        left_=0;
        if (reader_.byte()!=0xffU) throw std::invalid_argument("Expected JPEG entropy boundary marker");
        unsigned m;do {m=reader_.byte();} while (m==0xffU);
        if (!m) throw std::invalid_argument("Unexpected stuffed byte at JPEG entropy boundary");
        return m;
    }
    // Require the specific restart or end marker.
    void marker(unsigned expected) {
        if (boundary()!=expected) throw std::invalid_argument("Unexpected JPEG restart or end marker");
    }
};

// Bind scan component order, Huffman selectors and independent DC predictor.
struct ScanComponent {std::size_t index{};unsigned dc{},ac{},h{},v{};int predictor{};};
// Accumulate a nonzero coefficient only for a real, non-padding block.
inline void observe(CoefficientComponent& c,unsigned k,int value) {
    if (value<coefficient_min || value>coefficient_max) throw std::invalid_argument("JPEG coefficient exceeds analysis range");
    if (value) ++c.frequencies[static_cast<std::size_t>(k)*coefficient_bins+static_cast<std::size_t>(value-coefficient_min)];
}
// Decode exactly one block; padding blocks still update DC prediction.
inline void block(Entropy& bits,const Tables& tables,ScanComponent& scan,CoefficientComponent& out,bool real) {
    scan.predictor+=bits.magnitude(bits.symbol(tables[0][scan.dc]));
    if (scan.predictor<coefficient_min || scan.predictor>coefficient_max) throw std::invalid_argument("JPEG DC predictor exceeds analysis range");
    if (real) {++out.blocks;observe(out,0,scan.predictor);}else ++out.padding;
    unsigned k=1;
    while (k<64U) {
        const unsigned symbol=bits.symbol(tables[1][scan.ac]),size=symbol&15U,run=symbol>>4U;
        if (!size) {
            if (!run) break;
            if (run!=15U || k+16U>64U) throw std::invalid_argument("JPEG zero run exceeds block");
            k+=16U;continue;
        }
        if (k+run>=64U) throw std::invalid_argument("JPEG AC run exceeds block");
        k+=run;const int value=bits.magnitude(size);
        if (real) observe(out,k,value);
        ++k;
    }
}
// Compute ceil(n/d) for bounded nonnegative image dimensions.
[[nodiscard]] inline unsigned ceil_div(unsigned n,unsigned d) noexcept {return n/d+static_cast<unsigned>(n%d!=0U);}
} // namespace coefficient_detail

// Decode a bounded SOF0 single-scan Huffman JPEG to signed quantized coefficient
// histograms. Progressive, multi-scan and other JPEG processes are intentionally
// refused; the original marker inspection remains available for them.
[[nodiscard]] inline CoefficientInspection inspect_coefficients(std::istream& input,
    std::uint64_t limit=max_file_bytes,std::stop_token stop={}) {
    using namespace coefficient_detail;
    if (!limit || limit>max_file_bytes) throw std::invalid_argument("Invalid JPEG inspection budget");
    detail::Reader reader(input,limit,stop);Inspection frame;std::array<unsigned,4> quant{};
    // Keep the eight canonical Huffman tables off the caller stack.
    const auto table_storage=std::make_unique<Tables>();auto& tables=*table_storage;
    CoefficientInspection result;std::vector<ScanComponent> scan;
    if (reader.byte()!=0xffU || reader.byte()!=0xd8U) throw std::invalid_argument("JPEG SOI marker not found");
    for (std::size_t segments=0;;) {
        if (++segments>max_segments) throw std::length_error("JPEG segment count exceeds budget");
        if (reader.byte()!=0xffU) throw std::invalid_argument("Expected JPEG marker");
        unsigned marker;do {marker=reader.byte();} while (marker==0xffU);
        const auto offset=reader.offset()-2U;
        const bool app=marker>=0xe0U && marker<=0xefU;
        if (!app && marker!=0xfeU && marker!=0xdbU && marker!=0xc0U && marker!=0xc4U && marker!=0xddU && marker!=0xdaU)
            throw std::invalid_argument("Coefficient inspection requires one baseline SOF0 Huffman scan");
        const auto length=reader.word();if (length<2U) throw std::invalid_argument("Invalid JPEG segment length");
        std::vector<unsigned char> data(length-2U);for (auto& x:data) x=static_cast<unsigned char>(reader.byte());
        if (marker==0xdbU) detail::quantization(frame,offset,data,quant);
        else if (marker==0xc0U) detail::frame(frame,marker,data);
        else if (marker==0xc4U) huffman_tables(tables,data);
        else if (marker==0xddU) {
            if (data.size()!=2U) throw std::invalid_argument("Invalid JPEG restart interval length");
            result.restart_interval=detail::word(data,0);
        } else if (marker==0xdaU) {
            detail::scan(frame,data,quant);
            if (data[0]!=frame.components.size()) throw std::invalid_argument("Coefficient inspection requires one complete scan");
            for (std::size_t i=0;i<data[0];++i) {
                const unsigned id=data[1U+2U*i],selector=data[2U+2U*i];
                // The scan parser has already validated each unique component ID.
                const auto c=std::find_if(frame.components.begin(),frame.components.end(),[id](const Component& x){return x.id==id;});
                const auto dc=selector>>4U,ac=selector&15U;
                if (!tables[0][dc].present || !tables[1][ac].present) throw std::invalid_argument("Missing JPEG Huffman table");
                scan.push_back({static_cast<std::size_t>(c-frame.components.begin()),dc,ac,c->horizontal,c->vertical,0});
            }
            break;
        }
    }
    result.width=frame.width;result.height=frame.height;
    unsigned hmax=1,vmax=1,per_mcu=0;
    const bool interleaved=scan.size()>1U;
    for (auto& c:scan) {
        if (!interleaved) {c.h=1;c.v=1;}
        hmax=std::max(hmax,c.h);vmax=std::max(vmax,c.v);per_mcu+=c.h*c.v;
    }
    const unsigned cols=ceil_div(frame.width,8U*hmax),rows=ceil_div(frame.height,8U*vmax);
    result.mcus=static_cast<std::uint64_t>(cols)*rows;result.encoded_blocks=result.mcus*per_mcu;
    if (result.encoded_blocks>coefficient_block_limit) throw std::length_error("JPEG coefficient block budget exceeded");
    result.components.resize(scan.size());
    for (const auto& c:scan) {
        auto& out=result.components[c.index];out.id=frame.components[c.index].id;
        out.columns=ceil_div(frame.width*c.h,8U*hmax);out.rows=ceil_div(frame.height*c.v,8U*vmax);
        out.frequencies.resize(64U*coefficient_bins);
    }
    Entropy bits(reader);std::uint64_t done=0;
    for (unsigned y=0;y<rows;++y) for (unsigned x=0;x<cols;++x) {
        if (stop.stop_requested()) throw std::runtime_error("JPEG coefficient inspection cancelled");
        for (auto& c:scan) {
            auto& out=result.components[c.index];
            for (unsigned by=0;by<c.v;++by) for (unsigned bx=0;bx<c.h;++bx)
                block(bits,tables,c,out,x*c.h+bx<out.columns && y*c.v+by<out.rows);
        }
        ++done;
        if (result.restart_interval && done<result.mcus && done%result.restart_interval==0U) {
            bits.marker(0xd0U+static_cast<unsigned>(result.restarts%8U));++result.restarts;
            for (auto& c:scan) c.predictor=0;
        }
    }
    bits.marker(0xd9U);result.end_offset=reader.offset();
    while (reader.next()>=0) {}
    result.bytes=reader.offset();
    for (auto& c:result.components) for (unsigned k=0;k<64U;++k) {
        const auto first=static_cast<std::size_t>(k)*coefficient_bins;
        std::uint64_t nonzero=0;
        for (std::size_t i=0;i<coefficient_bins;++i) nonzero+=c.frequencies[first+i];
        if (nonzero>c.blocks || c.blocks!=static_cast<std::uint64_t>(c.columns)*c.rows) throw std::logic_error("JPEG coefficient count invariant");
        c.frequencies[first+static_cast<std::size_t>(-coefficient_min)]=static_cast<std::uint32_t>(c.blocks-nonzero);
    }
    return result;
}

// Emit exact integer histograms in file component and coefficient order.
[[nodiscard]] inline std::string coefficient_report(const CoefficientInspection& r) {
    std::ostringstream s;s.imbue(std::locale::classic());
    s<<"JPEG baseline quantized DCT coefficients (single SOF0 Huffman scan)\n"
     <<"Width: "<<r.width<<"; height: "<<r.height<<"; MCUs: "<<r.mcus<<"; encoded blocks: "<<r.encoded_blocks<<"\n"
     <<"Restart interval: "<<r.restart_interval<<"; restarts: "<<r.restarts<<"; file bytes: "<<r.bytes<<"; first EOI end: "<<r.end_offset<<"\n";
    for (const auto& c:r.components) {
        s<<"Component "<<c.id<<"; grid: "<<c.columns<<"x"<<c.rows<<"; blocks: "<<c.blocks<<"; padding: "<<c.padding<<"\n";
        for (unsigned k=0;k<64U;++k) {
            s<<"Coefficient "<<k<<":";
            for (int value=coefficient_min;value<=coefficient_max;++value) if (const auto n=c.count(k,value)) s<<' '<<value<<':'<<n;
            s<<'\n';
        }
    }
    s<<"Signed quantized coefficients in stored zig-zag order; interleaved padding excluded from histograms.\n"
     <<"No inverse DCT, double-compression inference, source authentication or manipulation verdict.\n";
    return s.str();
}
} // namespace cs::jpeg_inspection
