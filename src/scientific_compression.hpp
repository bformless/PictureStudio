#pragma once

#include "deflate20.hpp"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <stop_token>
#include <vector>

namespace bps::science::compression {
using Bytes=std::vector<unsigned char>;
inline constexpr std::size_t block_budget=64U*1024U*1024U;

// Stop long-running bounded codec operations without publishing partial output.
inline void check_stop(std::stop_token stop){if(stop.stop_requested())throw std::runtime_error("Scientific compression cancelled");}

// Encode one PackBits scanline, never combining packets across row boundaries.
inline void pack_bits(std::span<const unsigned char> row,Bytes& out){
    std::size_t pos=0;
    // Count at most 128 consecutive equal bytes from a valid position.
    const auto run=[&](std::size_t at){std::size_t n=1;while(n<128&&n<row.size()-at&&row[at+n]==row[at])++n;return n;};
    while(pos<row.size()){
        const auto count=run(pos);
        if(count>=3){out.push_back(static_cast<unsigned char>(257U-count));out.push_back(row[pos]);pos+=count;continue;}
        const auto first=pos;pos+=count;
        while(pos<row.size()&&pos-first<128){const auto n=run(pos);if(n>=3)break;pos+=std::min(n,128U-(pos-first));}
        out.push_back(static_cast<unsigned char>(pos-first-1));out.insert(out.end(),row.begin()+static_cast<std::ptrdiff_t>(first),row.begin()+static_cast<std::ptrdiff_t>(pos));
    }
}

// Decode a strip of independently packed rows, rejecting packet or extent overrun.
inline void unpack_bits(std::span<const unsigned char> source,std::span<unsigned char> out,std::size_t stride,std::stop_token stop={}){
    if(!stride||out.size()%stride)throw std::invalid_argument("Invalid PackBits row extent");
    std::size_t in=0,pos=0;
    while(pos<out.size()){
        if(pos%stride==0)check_stop(stop);
        if(in==source.size())throw std::invalid_argument("Truncated PackBits payload");
        const unsigned tag=source[in++];if(tag==128U)continue;
        const auto count=static_cast<std::size_t>(tag<128U?tag+1U:257U-tag);
        if(count>stride-pos%stride||count>out.size()-pos)throw std::invalid_argument("PackBits packet crosses row boundary");
        if(tag<128U){if(count>source.size()-in)throw std::invalid_argument("Truncated PackBits literal");std::copy_n(source.data()+in,count,out.data()+pos);in+=count;}
        else {if(in==source.size())throw std::invalid_argument("Truncated PackBits repeat");std::fill_n(out.data()+pos,count,source[in++]);}
        pos+=count;
    }
    while(in<source.size()&&source[in]==128U)++in;
    if(in!=source.size())throw std::invalid_argument("Trailing PackBits payload");
    check_stop(stop);
}

// Undo TIFF Predictor 2 modulo each integer sample width, independent of host endian.
inline void undo_predictor(std::span<unsigned char> row,unsigned n,bool little){
    if(!n||n>8||row.size()%n)throw std::invalid_argument("Invalid TIFF predictor sample width");
    for(std::size_t i=n;i<row.size();i+=n){
        unsigned carry=0;
        for(unsigned j=0;j<n;++j){const auto k=i+(little?j:n-1U-j);const unsigned sum=row[k]+row[k-n]+carry;row[k]=static_cast<unsigned char>(sum&255U);carry=sum>>8U;}
    }
}

// Undo TIFF floating-point Predictor 3 in significance-plane order.
// A single-channel row uses stride one over the entire shuffled byte stream.
inline void undo_float_predictor(std::span<unsigned char> row,unsigned n,bool little,Bytes& scratch){
    if((n!=2U&&n!=4U&&n!=8U)||row.empty()||row.size()%n)throw std::invalid_argument("Invalid TIFF floating predictor sample width");
    scratch.resize(row.size());
    for(std::size_t i=1;i<row.size();++i)row[i]=static_cast<unsigned char>(static_cast<unsigned>(row[i])+row[i-1]);
    const auto samples=row.size()/n;
    for(std::size_t x=0;x<samples;++x)for(unsigned b=0;b<n;++b)scratch[x*n+b]=row[static_cast<std::size_t>(little?n-1U-b:b)*samples+x];
    std::copy(scratch.begin(),scratch.end(),row.begin());
}

// Apply TIFF Predictor 2 to little-endian integer words, backwards in place.
inline void predict_integer(std::span<unsigned char> row,unsigned n){
    if(!n||n>8U||row.empty()||row.size()%n)throw std::invalid_argument("Invalid TIFF integer predictor extent");
    for(std::size_t end=row.size();end>n;end-=n){
        const auto i=end-n;unsigned borrow=0;
        for(unsigned b=0;b<n;++b){const unsigned a=row[i+b],sub=static_cast<unsigned>(row[i+b-n])+borrow;row[i+b]=static_cast<unsigned char>(a-sub);borrow=a<sub?1U:0U;}
    }
}

// Apply TIFF Predictor 3 to little-endian floating bit patterns without FP arithmetic.
inline void predict_float(std::span<unsigned char> row,unsigned n,Bytes& scratch){
    if((n!=2U&&n!=4U&&n!=8U)||row.empty()||row.size()%n)throw std::invalid_argument("Invalid TIFF floating predictor extent");
    scratch.resize(row.size());const auto samples=row.size()/n;
    for(std::size_t x=0;x<samples;++x)for(unsigned b=0;b<n;++b)scratch[static_cast<std::size_t>(n-1U-b)*samples+x]=row[x*n+b];
    for(auto i=scratch.size()-1U;i>0;--i)scratch[i]=static_cast<unsigned char>(static_cast<unsigned>(scratch[i])-scratch[i-1U]);
    std::copy(scratch.begin(),scratch.end(),row.begin());
}

// Decode TIFF MSB-first LZW with the TIFF early-change code-width convention.
inline void unlzw(std::span<const unsigned char> src,std::span<unsigned char> dst,std::stop_token stop={}){
    std::array<std::uint16_t,4096> prefix{};std::array<unsigned char,4096> suffix{},stack{};
    unsigned next=258,bits=9,previous=4096,buffered=0;std::uint32_t buffer=0;
    std::size_t at=0,out=0;bool cleared=false;
    // Consume a complete MSB-first code, bounded by the strip extent.
    const auto code=[&](){while(buffered<bits){if(at==src.size())throw std::invalid_argument("Truncated TIFF LZW code");buffer=(buffer<<8U)|src[at++];buffered+=8;}
        buffered-=bits;return static_cast<unsigned>((buffer>>buffered)&((1U<<bits)-1U));};
    // Expand a defined dictionary code into a reverse stack without recursion.
    const auto expand=[&](unsigned c){std::size_t count=0;while(c>=256){if(c<258||c>=next||count>=stack.size()-1||prefix[c]>=c)throw std::invalid_argument("Invalid TIFF LZW dictionary chain");stack[count++]=suffix[c];c=prefix[c];}stack[count++]=static_cast<unsigned char>(c);return count;};
    for(;;){
        if((at&65535U)==0U||out%65536U==0U)check_stop(stop);
        const unsigned c=code();
        if(c==256U){next=258;bits=9;previous=4096;cleared=true;continue;}
        if(!cleared)throw std::invalid_argument("TIFF LZW lacks initial clear code");
        if(c==257U)break;
        const bool extra=c==next&&previous<4096U&&next<4096U;
        if(c>=next&&!extra)throw std::invalid_argument("Undefined TIFF LZW code");
        const auto count=expand(extra?previous:c);const auto first=stack[count-1];
        if(count+static_cast<unsigned>(extra)>dst.size()-out)throw std::invalid_argument("TIFF LZW output exceeds block extent");
        for(auto i=count;i>0;--i)dst[out++]=stack[i-1];
        if(extra)dst[out++]=first;
        if(previous<4096U&&next<4096U){prefix[next]=static_cast<std::uint16_t>(previous);suffix[next]=first;++next;if(bits<12U&&next==(1U<<bits)-1U)++bits;}
        previous=c;
    }
    if(out!=dst.size()||at!=src.size())throw std::invalid_argument("TIFF LZW block length mismatch");
    check_stop(stop);
}

// Encode an independent TIFF LZW strip using a bounded prefix dictionary.
[[nodiscard]] inline Bytes lzw(std::span<const unsigned char> src,std::stop_token stop={}){
    if(src.empty()||src.size()>block_budget)throw std::invalid_argument("Invalid LZW block extent");
    Bytes out;out.reserve(src.size()/2);std::array<std::uint32_t,8192> keys{};std::array<std::uint16_t,8192> values{};
    unsigned next=258,bits=9,buffered=0;std::uint32_t buffer=0;
    // Emit one MSB-first dictionary code at the current width.
    const auto emit=[&](unsigned c){buffer=(buffer<<bits)|c;buffered+=bits;while(buffered>=8U){buffered-=8;out.push_back(static_cast<unsigned char>(buffer>>buffered));}};
    emit(256);unsigned current=src.front();
    for(std::size_t i=1;i<src.size();++i){
        if((i&65535U)==0U)check_stop(stop);
        const auto ch=src[i];const auto key=(static_cast<std::uint32_t>(current)<<8U)+ch+1U;
        auto slot=static_cast<std::size_t>((key*2654435761U)>>19U);
        while(keys[slot]&&keys[slot]!=key)slot=(slot+1U)&8191U;
        if(keys[slot]){current=values[slot];continue;}
        emit(current);
        if(next<4096U){keys[slot]=key;values[slot]=static_cast<std::uint16_t>(next++);if(bits<12U&&next==(1U<<bits))++bits;}
        else {emit(256);keys.fill(0);next=258;bits=9;}
        current=ch;
    }
    emit(current);
    // The decoder creates its last dictionary entry before reading EOI.
    if(bits<12U&&next==(1U<<bits)-1U)++bits;
    emit(257);if(buffered)out.push_back(static_cast<unsigned char>(buffer<<(8U-buffered)));
    check_stop(stop);return out;
}

// Consume a bounded, most-significant-bit-first Rice stream.
class RiceReader {
    std::span<const unsigned char> data_;std::size_t bit_{};
public:
    // Bind one validated compressed payload.
    explicit RiceReader(std::span<const unsigned char> data):data_(data){}
    // Read up to 32 bits without reading outside the payload.
    [[nodiscard]] std::uint32_t get(unsigned n){if(n>32U||n>data_.size()*8U-bit_)throw std::invalid_argument("Truncated FITS Rice stream");std::uint32_t v=0;for(unsigned i=0;i<n;++i,++bit_)v=(v<<1U)|((data_[bit_/8U]>>(7U-bit_%8U))&1U);return v;}
    // Count unary zero bits with a numerical bound independent of malicious data.
    [[nodiscard]] std::uint32_t unary(std::uint32_t limit){std::uint32_t q=0;while(!get(1)){if(q==limit)throw std::invalid_argument("FITS Rice quotient exceeds sample range");++q;}return q;}
    // Permit only zero padding in the final partial byte.
    void finish(){const auto rest=data_.size()*8U-bit_;if(rest>7U||get(static_cast<unsigned>(rest)))throw std::invalid_argument("Trailing FITS Rice payload");}
};
// Append bounded MSB-first fields to a private Rice payload.
class RiceWriter {
    Bytes data_;unsigned used_{};
public:
    // Reserve a conservative bound from the selected maximum coded size.
    explicit RiceWriter(std::size_t reserve){data_.reserve(reserve);}
    // Append a low-order bit field in network order.
    void put(std::uint32_t v,unsigned n){for(auto i=n;i>0;--i){if(!used_)data_.push_back(0);data_.back()|=static_cast<unsigned char>(((v>>(i-1U))&1U)<<(7U-used_));used_=(used_+1U)%8U;}}
    // Emit unary zeros and the stop bit, using whole zero octets when possible.
    void unary(std::uint32_t q){while(q&&used_){put(0,1);--q;}if(q>=8U){data_.insert(data_.end(),q/8U,0);q%=8U;}put(1,q+1U);}
    // Return the complete zero-padded payload.
    [[nodiscard]] Bytes finish(){return std::move(data_);}
};
// Validate the standard integer Rice parameter subset (1, 2 or 4 byte samples).
inline void rice_check(std::size_t bytes,unsigned n,unsigned block){if((n!=1U&&n!=2U&&n!=4U)||(block!=16U&&block!=32U)||!bytes||bytes%n||bytes>block_budget)throw std::invalid_argument("Unsupported FITS Rice parameters");}
// Decode modulo sample-width differences, with bounded unary and exact padding checks.
inline void unrice(std::span<const unsigned char> src,std::span<unsigned char> dst,unsigned n,unsigned block,std::stop_token stop){
    rice_check(dst.size(),n,block);const unsigned bits=n*8U,fsbits=n==1U?3U:n==2U?4U:5U,escape=n==1U?7U:n==2U?15U:26U;
    const auto mask=static_cast<std::uint32_t>((std::uint64_t{1}<<bits)-1U);RiceReader in(src);auto previous=in.get(bits);const auto samples=dst.size()/n;
    for(std::size_t at=0;at<samples;){if((at&16383U)==0U)check_stop(stop);const auto count=std::min<std::size_t>(block,samples-at);const auto mode=in.get(fsbits);if(mode>escape)throw std::invalid_argument("Reserved FITS Rice mode");
        for(std::size_t i=0;i<count;++i){std::uint32_t code=0;if(mode==escape)code=in.get(bits);else if(mode){const unsigned k=mode-1U;const auto q=in.unary(mask>>k);code=(q<<k)|in.get(k);}
            if(at+i==0U&&code)throw std::invalid_argument("Invalid initial FITS Rice difference");
            previous=(previous+((code>>1U)^(0U-(code&1U))))&mask;for(unsigned b=0;b<n;++b)dst[(at+i)*n+b]=static_cast<unsigned char>(previous>>(8U*(n-1U-b)));}
        at+=count;
    }
    in.finish();check_stop(stop);
}
// Encode blockwise Rice differences, choosing the least-bit legal mode per block.
[[nodiscard]] inline Bytes rice(std::span<const unsigned char> src,unsigned n,unsigned block,std::stop_token stop){
    rice_check(src.size(),n,block);const unsigned bits=n*8U,fsbits=n==1U?3U:n==2U?4U:5U,escape=n==1U?7U:n==2U?15U:26U;const auto mask=static_cast<std::uint32_t>((std::uint64_t{1}<<bits)-1U);const auto samples=src.size()/n;
    // Load a big-endian word without signed arithmetic or host byte-order assumptions.
    const auto sample=[&](std::size_t i){std::uint32_t v=0;for(unsigned b=0;b<n;++b)v=(v<<8U)|src[i*n+b];return v;};
    RiceWriter out(src.size()+n+(samples+block-1U)/block+1U);auto previous=sample(0);out.put(previous,bits);std::array<std::uint32_t,32> codes{};
    for(std::size_t at=0;at<samples;){if((at&16383U)==0U)check_stop(stop);const auto count=std::min<std::size_t>(block,samples-at);std::uint32_t combined=0;
        for(std::size_t i=0;i<count;++i){const auto current=sample(at+i);const auto delta=(current-previous)&mask;codes[i]=((delta<<1U)^(0U-(delta>>(bits-1U))))&mask;combined|=codes[i];previous=current;}
        unsigned mode=escape;std::uint64_t best=count*bits;if(!combined)mode=0;
        else for(unsigned k=0;k+1U<escape;++k){std::uint64_t cost=count*(k+1U);for(std::size_t i=0;i<count&&cost<best;++i)cost+=codes[i]>>k;if(cost<best){best=cost;mode=k+1U;}}
        out.put(mode,fsbits);if(mode==escape){for(std::size_t i=0;i<count;++i)out.put(codes[i],bits);}
        else if(mode){const auto k=mode-1U,low=(std::uint32_t{1}<<k)-1U;for(std::size_t i=0;i<count;++i){out.unary(codes[i]>>k);out.put(codes[i]&low,k);}}
        at+=count;
    }
    check_stop(stop);return out.finish();
}

// Reuse the native bounded RFC1950 encoder; ZIP uses its raw RFC1951 payload.
[[nodiscard]] inline Bytes deflate(std::span<const unsigned char> src,bool raw,std::stop_token stop={}){
    check_stop(stop);Bytes out;
    // Consume encoder output synchronously with a checked compressed-byte budget.
    cs::detail::PngDeflateEncoder encoder(6,[&](const unsigned char* data,std::size_t n){check_stop(stop);if(n>block_budget+1048576U-out.size())throw std::length_error("Compressed block exceeds budget");out.insert(out.end(),data,data+n);});
    for(std::size_t at=0;at<src.size();){check_stop(stop);const auto n=std::min<std::size_t>(32768,src.size()-at);encoder.push(src.data()+at,n);at+=n;}
    encoder.finish();
    if(raw){if(out.size()<6)throw std::logic_error("Invalid generated zlib wrapper");out.resize(out.size()-4);out.erase(out.begin(),out.begin()+2);}
    return out;
}
} // namespace bps::science::compression
