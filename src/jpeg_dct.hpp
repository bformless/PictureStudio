#pragma once

#include "jpeg_coefficients.hpp"

namespace cs::jpeg_inspection {
inline constexpr std::uint64_t progressive_block_limit=1'000'000;
inline constexpr std::uint64_t scan_block_visit_limit=8'000'000;

// Record one entropy scan, including its exact declared spectral/bit band.
struct DctScan {
    unsigned first{},last{},high{},low{},restart_interval{};
    std::uint64_t mcus{},visits{},restarts{};
    std::vector<unsigned> component_ids;
};
// Histograms of the final transmitted coefficient state, with scan provenance.
// A negative bit position means no spectral data was sent for that coefficient.
struct DctInspection {
    CoefficientInspection coefficients;
    unsigned process{};
    std::string sha256;
    std::vector<DctScan> scans;
    std::vector<std::array<int,64>> bit_positions;
    std::vector<Quantization> quantizers; // Actual table for each component at its initial scan.
};

namespace dct_detail {
using namespace coefficient_detail;
using Block=std::array<std::int16_t,64>;

// Store a checked signed coefficient; arithmetic precedes narrowing.
inline void assign(std::int16_t& destination,int value) {
    if (value<coefficient_min || value>coefficient_max)
        throw std::invalid_argument("JPEG coefficient exceeds analysis range");
    destination=static_cast<std::int16_t>(value);
}
// Apply an AC refinement bit to a previously nonzero coefficient.
inline void refine(Entropy& bits,std::int16_t& value,int step) {
    if (bits.bit()) assign(value,static_cast<int>(value)+(value>0?step:-step));
}
// Reconstruct one initial spectral band, carrying EOB runs between blocks.
inline void ac_first(Entropy& bits,const Huffman& table,Block& b,
    const DctScan& scan,unsigned& remaining) {
    if (remaining) {--remaining;return;}
    const int step=static_cast<int>(1U<<scan.low);
    for (unsigned k=scan.first;k<=scan.last;) {
        const unsigned symbol=bits.symbol(table),run=symbol>>4U,size=symbol&15U;
        if (!size) {
            if (run<15U) {remaining=(1U<<run)+bits.field(run)-1U;return;}
            if (scan.last+1U-k<16U) throw std::invalid_argument("Progressive JPEG zero run exceeds spectral band");
            k+=16U;
        } else {
            if (run>scan.last-k) throw std::invalid_argument("Progressive JPEG AC run exceeds spectral band");
            k+=run;assign(b[k],bits.magnitude(size)*step);++k;
        }
    }
}
// Refine existing nonzeros while inserting newly significant signed values.
// Zero runs count only coefficients that were zero before this scan.
inline void ac_refine(Entropy& bits,const Huffman& table,Block& b,
    const DctScan& scan,unsigned& remaining) {
    const int step=static_cast<int>(1U<<scan.low);
    unsigned k=scan.first;
    if (!remaining) {
        while (k<=scan.last) {
            const unsigned symbol=bits.symbol(table),run=symbol>>4U,size=symbol&15U;
            if (!size && run<15U) {remaining=(1U<<run)+bits.field(run);break;}
            if (size>1U) throw std::invalid_argument("Invalid progressive AC refinement symbol");
            const int new_value=size?(bits.bit()?step:-step):0;
            unsigned zeros=size?run:16U;
            bool finished=false;
            while (k<=scan.last) {
                auto& v=b[k++];
                if (v) {refine(bits,v,step);continue;}
                if (!zeros && size) {assign(v,new_value);finished=true;break;}
                --zeros;
                if (!zeros && !size) {finished=true;break;}
            }
            if (!finished) throw std::invalid_argument("Progressive AC refinement run exceeds spectral band");
        }
    }
    if (remaining) {
        for (;k<=scan.last;++k) if (b[k]) refine(bits,b[k],step);
        --remaining;
    }
}
// Decode one progressive data unit. Only the DC predictor includes dummy blocks.
inline void progressive_block(Entropy& bits,const Tables& tables,ScanComponent& component,
    Block& b,const DctScan& scan,unsigned& remaining) {
    const int step=static_cast<int>(1U<<scan.low);
    if (!scan.first) {
        if (!scan.high) {
            component.predictor+=bits.magnitude(bits.symbol(tables[0][component.dc]));
            if (component.predictor<coefficient_min || component.predictor>coefficient_max)
                throw std::invalid_argument("Progressive JPEG DC predictor exceeds analysis range");
            assign(b[0],component.predictor*step);
        } else if (bits.bit()) {
            // DC uses a floor-based point transform, so refinement adds even for negatives.
            assign(b[0],static_cast<int>(b[0])+step);
        }
    } else if (!scan.high) ac_first(bits,tables[1][component.ac],b,scan,remaining);
    else ac_refine(bits,tables[1][component.ac],b,scan,remaining);
}
// Require the canonical transition from unseen to initial to successive bits.
inline void advance(std::array<int,64>& positions,const DctScan& scan,bool progressive) {
    if (progressive && scan.first && positions[0]<0)
        throw std::invalid_argument("Progressive JPEG AC scan before DC scan");
    if (scan.high && scan.high!=scan.low+1U)
        throw std::invalid_argument("Invalid JPEG successive approximation transition");
    for (unsigned k=scan.first;k<=scan.last;++k) {
        if (positions[k]!=(scan.high?static_cast<int>(scan.high):-1))
            throw std::invalid_argument("Duplicate or out-of-order JPEG coefficient scan");
        positions[k]=static_cast<int>(scan.low);
    }
}
// Read a marker outside entropy-coded data, including legal FF fill bytes.
inline unsigned marker(detail::Reader& reader) {
    if (reader.byte()!=0xffU) throw std::invalid_argument("Expected JPEG marker");
    unsigned m;do {m=reader.byte();} while (m==0xffU);return m;
}
// Allocate only actual block grids; no padded blocks need persistent storage.
inline void initialize(const Inspection& frame,DctInspection& out,std::vector<std::vector<Block>>& stored,
    unsigned& hmax,unsigned& vmax) {
    if (frame.precision!=8U || frame.components.size()>4U)
        throw std::invalid_argument("DCT inspection supports up to four 8-bit components");
    out.process=frame.process;out.coefficients.width=frame.width;out.coefficients.height=frame.height;
    for (const auto& c:frame.components) {hmax=std::max(hmax,c.horizontal);vmax=std::max(vmax,c.vertical);}
    out.coefficients.components.resize(frame.components.size());
    out.bit_positions.resize(frame.components.size());out.quantizers.resize(frame.components.size());
    std::uint64_t blocks=0;
    for (std::size_t i=0;i<frame.components.size();++i) {
        const auto& c=frame.components[i];auto& dest=out.coefficients.components[i];
        dest.id=c.id;dest.columns=ceil_div(frame.width*c.horizontal,8U*hmax);
        dest.rows=ceil_div(frame.height*c.vertical,8U*vmax);
        blocks+=static_cast<std::uint64_t>(dest.columns)*dest.rows;
        out.bit_positions[i].fill(-1);
    }
    const bool progressive=frame.process==0xc2U;
    if (blocks>(progressive?progressive_block_limit:coefficient_block_limit))
        throw std::length_error("JPEG coefficient storage budget exceeded");
    for (auto& c:out.coefficients.components) c.frequencies.resize(64U*coefficient_bins);
    if (progressive) {
        stored.resize(frame.components.size());
        for (std::size_t i=0;i<stored.size();++i) {
            const auto& c=out.coefficients.components[i];
            stored[i].resize(static_cast<std::size_t>(c.columns)*c.rows);
        }
    }
}
// Check table symbols that have meaning only in progressive AC bands.
inline void validate_sequential_ac(const Huffman& table) {
    for (unsigned len=1;len<=16U;++len) for (unsigned i=0;i<table.counts[len];++i) {
        const auto symbol=table.symbols[table.offsets[len]+i];
        if (!(symbol&15U) && symbol!=0U && symbol!=0xf0U)
            throw std::invalid_argument("Invalid sequential JPEG AC symbol");
    }
}
// Decode a whole scan and return the next marker without consuming its length.
inline unsigned decode_scan(detail::Reader& reader,const Inspection& frame,const std::vector<unsigned char>& data,
    const Tables& tables,DctInspection& out,std::vector<std::vector<Block>>& stored,
    unsigned hmax,unsigned vmax,unsigned restart,std::stop_token stop) {
    auto& result=out.coefficients;
    const bool progressive=frame.process==0xc2U,interleaved=data[0]>1U;
    const unsigned n=data[0];DctScan scan;
    scan.first=data[1U+2U*n];scan.last=data[2U+2U*n];
    scan.high=data[3U+2U*n]>>4U;scan.low=data[3U+2U*n]&15U;scan.restart_interval=restart;
    std::vector<ScanComponent> components;unsigned per_mcu=0;
    for (unsigned i=0;i<n;++i) {
        const unsigned id=data[1U+2U*i],selector=data[2U+2U*i];
        // Scan header validation already proved this unique ID exists.
        const auto c=std::find_if(frame.components.begin(),frame.components.end(),[id](const Component& x){return x.id==id;});
        const auto index=static_cast<std::size_t>(c-frame.components.begin());
        const unsigned dc=selector>>4U,ac=selector&15U;
        if ((!progressive || (!scan.first && !scan.high)) && !tables[0][dc].present)
            throw std::invalid_argument("Missing JPEG DC Huffman table");
        if ((!progressive || scan.first) && !tables[1][ac].present)
            throw std::invalid_argument("Missing JPEG AC Huffman table");
        if (!progressive) validate_sequential_ac(tables[1][ac]);
        // Resolve the table in force at this scan; a progressive component cannot change quantizers.
        const auto q=std::find_if(frame.tables.rbegin(),frame.tables.rend(),[c](const Quantization& entry){return entry.id==c->table;});
        if (q==frame.tables.rend()) throw std::logic_error("Missing validated quantization definition");
        if (out.bit_positions[index][0]<0) out.quantizers[index]=*q;
        else if (out.quantizers[index].bits!=q->bits || out.quantizers[index].values!=q->values)
            throw std::invalid_argument("Quantization changed during progressive component scans");
        advance(out.bit_positions[index],scan,progressive);
        const unsigned h=interleaved?c->horizontal:1U,v=interleaved?c->vertical:1U;
        components.push_back({index,dc,ac,h,v,0});scan.component_ids.push_back(id);per_mcu+=h*v;
    }
    const auto& first=result.components[components.front().index];
    const unsigned cols=interleaved?ceil_div(frame.width,8U*hmax):first.columns;
    const unsigned rows=interleaved?ceil_div(frame.height,8U*vmax):first.rows;
    scan.mcus=static_cast<std::uint64_t>(cols)*rows;scan.visits=scan.mcus*per_mcu;
    const auto budget=progressive?scan_block_visit_limit:coefficient_block_limit;
    if (scan.visits>budget-result.encoded_blocks) throw std::length_error("JPEG cumulative scan work budget exceeded");
    Entropy bits(reader);unsigned remaining=0;std::uint64_t done=0;
    for (unsigned y=0;y<rows;++y) for (unsigned x=0;x<cols;++x) {
        if (stop.stop_requested()) throw std::runtime_error("JPEG coefficient inspection cancelled");
        for (auto& c:components) {
            auto& dest=result.components[c.index];
            for (unsigned by=0;by<c.v;++by) for (unsigned bx=0;bx<c.h;++bx) {
                const unsigned column=x*c.h+bx,row=y*c.v+by;
                const bool real=column<dest.columns && row<dest.rows;
                if (!progressive) block(bits,tables,c,dest,real);
                else if (real) progressive_block(bits,tables,c,stored[c.index][static_cast<std::size_t>(row)*dest.columns+column],scan,remaining);
                else {
                    Block dummy{};progressive_block(bits,tables,c,dummy,scan,remaining);
                    // Count each encoded padding position in the initial DC scan only.
                    if (!scan.high) ++dest.padding;
                }
            }
        }
        ++done;
        if (restart && done<scan.mcus && done%restart==0U) {
            if (remaining) throw std::invalid_argument("JPEG EOB run crosses restart boundary");
            bits.marker(0xd0U+static_cast<unsigned>(scan.restarts%8U));++scan.restarts;
            for (auto& c:components) c.predictor=0;
        }
    }
    if (remaining) throw std::invalid_argument("JPEG EOB run exceeds scan");
    const unsigned next=bits.boundary();
    result.mcus+=scan.mcus;result.encoded_blocks+=scan.visits;result.restarts+=scan.restarts;
    result.restart_interval=restart;out.scans.push_back(std::move(scan));return next;
}
// Count only real final blocks and verify one frequency entry per coefficient.
inline void finish(DctInspection& out,const std::vector<std::vector<Block>>& stored,std::stop_token stop) {
    for (std::size_t i=0;i<out.coefficients.components.size();++i) {
        auto& c=out.coefficients.components[i];
        if (out.bit_positions[i][0]<0) throw std::invalid_argument("Missing JPEG component DC scan");
        if (out.process==0xc2U) {
            c.blocks=stored[i].size();
            for (const auto& b:stored[i]) {
                if (stop.stop_requested()) throw std::runtime_error("JPEG coefficient inspection cancelled");
                for (unsigned k=0;k<64U;++k) observe(c,k,b[k]);
            }
        }
        if (c.blocks!=static_cast<std::uint64_t>(c.columns)*c.rows) throw std::logic_error("JPEG component block count invariant");
        for (unsigned k=0;k<64U;++k) {
            if (stop.stop_requested()) throw std::runtime_error("JPEG coefficient inspection cancelled");
            const auto first=static_cast<std::size_t>(k)*coefficient_bins;
            std::uint64_t nonzero=0;
            for (std::size_t j=0;j<coefficient_bins;++j) nonzero+=c.frequencies[first+j];
            if (nonzero>c.blocks) throw std::logic_error("JPEG coefficient count invariant");
            c.frequencies[first+static_cast<std::size_t>(-coefficient_min)]=static_cast<std::uint32_t>(c.blocks-nonzero);
        }
    }
}
} // namespace dct_detail

// Decode a single eight-bit Huffman DCT frame (SOF0/SOF1/SOF2).
// Sequential scans use streaming histograms; progressive scans use bounded
// real-block storage. Unknown processes and malformed transitions fail closed.
[[nodiscard]] inline DctInspection inspect_dct_coefficients(std::istream& input,
    std::uint64_t limit=max_file_bytes,std::stop_token stop={}) {
    using namespace dct_detail;
    if (!limit || limit>max_file_bytes) throw std::invalid_argument("Invalid JPEG inspection budget");
    Sha256 digest;detail::Reader reader(input,limit,stop,&digest);Inspection frame;std::array<unsigned,4> quant{};
    // Own one bounded table set across all scans and redefinitions.
    const auto table_storage=std::make_unique<Tables>();auto& tables=*table_storage;
    DctInspection result;std::vector<std::vector<Block>> stored;
    unsigned hmax=1,vmax=1,restart=0;
    if (reader.byte()!=0xffU || reader.byte()!=0xd8U) throw std::invalid_argument("JPEG SOI marker not found");
    unsigned m=marker(reader);
    for (std::size_t segments=0;;) {
        if (++segments>max_segments) throw std::length_error("JPEG segment count exceeds budget");
        if (m==0xd9U) {
            if (!frame.process || result.scans.empty()) throw std::invalid_argument("JPEG EOI before image scan");
            result.coefficients.end_offset=reader.offset();break;
        }
        const auto offset=reader.offset()-2U;
        const bool app=m>=0xe0U && m<=0xefU;
        if (!app && m!=0xfeU && m!=0xdbU && m!=0xc0U && m!=0xc1U && m!=0xc2U && m!=0xc4U && m!=0xddU && m!=0xdaU)
            throw std::invalid_argument("Unsupported JPEG DCT inspection marker or process");
        const auto length=reader.word();if (length<2U) throw std::invalid_argument("Invalid JPEG segment length");
        std::vector<unsigned char> data(length-2U);for (auto& x:data) x=static_cast<unsigned char>(reader.byte());
        if (m==0xdbU) detail::quantization(frame,offset,data,quant);
        else if (m==0xc0U || m==0xc1U || m==0xc2U) {detail::frame(frame,m,data);initialize(frame,result,stored,hmax,vmax);}
        else if (m==0xc4U) huffman_tables(tables,data,frame.process==0xc2U || !frame.process);
        else if (m==0xddU) {
            if (data.size()!=2U) throw std::invalid_argument("Invalid JPEG restart interval length");
            restart=detail::word(data,0);
        } else if (m==0xdaU) {
            detail::scan(frame,data,quant);
            m=decode_scan(reader,frame,data,tables,result,stored,hmax,vmax,restart,stop);continue;
        }
        m=marker(reader);
    }
    while (reader.next()>=0) {}
    result.coefficients.bytes=reader.offset();finish(result,stored,stop);result.sha256=digest.hex_digest();return result;
}

// Describe scan-level evidence separately from final signed histogram counts.
[[nodiscard]] inline std::string dct_report(const DctInspection& r) {
    std::ostringstream s;s.imbue(std::locale::classic());
    s<<"JPEG quantized DCT coefficients (8-bit Huffman SOF"<<r.process-0xc0U<<")\n"
     <<"Width: "<<r.coefficients.width<<"; height: "<<r.coefficients.height<<"; scans: "<<r.scans.size()
     <<"; cumulative MCUs: "<<r.coefficients.mcus<<"; block visits: "<<r.coefficients.encoded_blocks<<"\n"
     <<"Restart markers: "<<r.coefficients.restarts<<"; file bytes: "<<r.coefficients.bytes<<"; first EOI end: "<<r.coefficients.end_offset<<"\n";
    s<<"SHA-256 of bytes read (including trailing data): "<<r.sha256<<'\n';
    for (std::size_t i=0;i<r.scans.size();++i) {
        const auto& scan=r.scans[i];s<<"Scan "<<i+1U<<"; band: "<<scan.first<<'-'<<scan.last<<"; Ah/Al: "<<scan.high<<'/'<<scan.low
         <<"; restart interval: "<<scan.restart_interval<<"; restarts: "<<scan.restarts<<"; MCU/block visits: "<<scan.mcus<<'/'<<scan.visits<<"; components:";
        for (auto id:scan.component_ids) s<<' '<<id;
        s<<'\n';
    }
    for (std::size_t i=0;i<r.coefficients.components.size();++i) {
        const auto& c=r.coefficients.components[i];
        s<<"Component "<<c.id<<"; grid: "<<c.columns<<'x'<<c.rows<<"; blocks: "<<c.blocks<<"; initial padding: "<<c.padding<<"\n"
         <<"Final bit positions (-1 = untransmitted):";
        for (auto bit:r.bit_positions[i]) s<<' '<<bit;
        const auto& q=r.quantizers[i];s<<"\nQuantization table "<<q.id<<"; definition offset: "<<q.offset<<"; values:";
        for (auto value:q.values) s<<' '<<value;
        s<<'\n';
        for (unsigned k=0;k<64U;++k) {
            s<<"Coefficient "<<k<<":";
            for (int value=coefficient_min;value<=coefficient_max;++value) if (const auto n=c.count(k,value)) s<<' '<<value<<':'<<n;
            s<<'\n';
        }
    }
    s<<"Signed quantized coefficients in stored zig-zag order; untransmitted bands/bits remain zero; interleaved padding excluded.\n"
     <<"No inverse DCT, double-compression inference, source authentication or manipulation verdict.\n";
    return s.str();
}
} // namespace cs::jpeg_inspection
