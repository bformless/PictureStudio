#pragma once

#include "scientific_raster.hpp"
#include "viewport_zoom.hpp"

namespace bps::science {
// Convert a native scalar plane to an explicitly non-scientific ARGB8 display proxy.
namespace preview_detail {
// Interpret binary float codes without applying any physical calibration.
[[nodiscard]] inline double real(std::uint64_t code,Sample sample){
    static_assert(sizeof(float)==4&&sizeof(double)==8&&std::numeric_limits<float>::is_iec559&&std::numeric_limits<double>::is_iec559);
    if(sample==Sample::F64)return std::bit_cast<double>(code);
    if(sample==Sample::F32)return static_cast<double>(std::bit_cast<float>(static_cast<std::uint32_t>(code)));
    return static_cast<double>(std::bit_cast<float>(detail::promote(static_cast<std::uint16_t>(code),sample)));
}
// Map signed integer codes into a monotonically ordered unsigned domain.
[[nodiscard]] inline std::uint64_t ordered(std::uint64_t code,Sample s){
    return detail::signed_integer(s)?code^(std::uint64_t{1}<<(8U*detail::width(s)-1U)):code;
}
// Track exact integer extrema, or finite floating extrema, in a single bounded pass.
class Stretch {
    Sample sample_;std::optional<std::uint64_t> blank_;bool reverse_{},finite_{};
    std::uint64_t ilo_{},ihi_{};double flo_{},fhi_{};
public:
    // A nonzero affine scale affects normalized intensity only through its sign.
    Stretch(Sample sample,std::optional<std::uint64_t> blank,bool reverse):sample_(sample),blank_(blank),reverse_(reverse){}
    // Exclude undefined pixels before measuring the observed value range.
    void add(std::uint64_t code){
        if(blank_&&code==*blank_)return;
        if(detail::floating(sample_)){
            const double n=real(code,sample_);if(!std::isfinite(n))return;
            if(!finite_)flo_=fhi_=n;else{flo_=std::min(flo_,n);fhi_=std::max(fhi_,n);}
        }else{
            const auto n=ordered(code,sample_);if(!finite_)ilo_=ihi_=n;else{ilo_=std::min(ilo_,n);ihi_=std::max(ihi_,n);}
        }
        finite_=true;
    }
    // Quantize a finite sample after subtracting integer extrema without double rounding at large offsets.
    [[nodiscard]] cs::Pixel pixel(std::uint64_t code)const{
        if(!finite_||(blank_&&code==*blank_))return 0U;
        double t=.5;
        if(detail::floating(sample_)){
            const double n=real(code,sample_);if(!std::isfinite(n))return 0U;
            if(fhi_>flo_){
                // Halve before subtraction only when the full finite range overflows binary64.
                const double span=fhi_-flo_;
                t=std::isfinite(span)?(n-flo_)/span:(n*.5-flo_*.5)/(fhi_*.5-flo_*.5);
            }
        }else if(ihi_>ilo_){
            t=static_cast<double>(ordered(code,sample_)-ilo_)/static_cast<double>(ihi_-ilo_);
        }
        if(reverse_)t=1.0-t;
        const auto q=static_cast<unsigned>(std::clamp(t,0.0,1.0)*255.0+.5);
        return cs::rgba(q,q,q);
    }
};
// Read one exact little-endian scalar word from the validated row.
[[nodiscard]] inline std::uint64_t code(std::span<const unsigned char> row,std::size_t x,unsigned bytes){
    return bigtiff::detail::number(row.subspan(x*bytes,bytes),true);
}
// Render a disk-spillable image and bounded area overview from one selected plane.
template<class Reader>
[[nodiscard]] cs::LoadedImage render(Reader& reader,std::size_t cache_bytes,std::stop_token stop,
        const std::function<void(unsigned)>& progress,int max_side,bool fits){
    const auto l=reader.layout();const auto bytes=detail::width(l.sample);
    if(cache_bytes<sizeof(cs::Tile)||max_side<1||l.width>max_side||l.height>max_side)throw std::invalid_argument("Scientific preview dimensions or cache exceed limits");
    std::optional<std::uint64_t> blank;bool reverse=false;unsigned frames=1U;
    if constexpr(requires{reader.blank();reader.scale();}){blank=reader.blank();reverse=reader.scale()<0.;}
    if constexpr(requires{reader.frames();})frames=reader.frames();
    Stretch stretch(l.sample,blank,reverse);Bytes row(static_cast<std::size_t>(l.width)*bytes);
    for(int y=0;y<l.height;++y){
        detail::cancel(stop);reader.row(y,row);
        for(int x=0;x<l.width;++x)stretch.add(code(row,static_cast<std::size_t>(x),bytes));
        if(progress)progress(static_cast<unsigned>(static_cast<std::uint64_t>(y+1)*40U/static_cast<unsigned>(l.height)));
    }
    auto image=std::make_unique<cs::TiledImage>(l.width,l.height);image->set_cache_byte_limit(cache_bytes);
    const double scale=std::min(1.0,2048.0/static_cast<double>(std::max(l.width,l.height)));
    cs::ImagePreview preview;preview.width=std::max(1,static_cast<int>(std::lround(l.width*scale)));
    preview.height=std::max(1,static_cast<int>(std::lround(l.height*scale)));
    preview.pixels.resize(static_cast<std::size_t>(preview.width)*static_cast<std::size_t>(preview.height));
    cs::AreaOverview overview(l.width,l.height,preview.width,preview.height,preview.pixels);
    // Use one staged tile strip, matching the existing portable raster import contract.
    std::vector<cs::Tile> strip(static_cast<std::size_t>(image->tile_columns()));std::vector<unsigned char> occupied(strip.size());
    for(int y=0;y<l.height;++y){
        detail::cancel(stop);reader.row(fits?l.height-1-y:y,row);
        for(int x=0;x<l.width;++x){
            const auto p=stretch.pixel(code(row,static_cast<std::size_t>(x),bytes));const auto tx=static_cast<std::size_t>(x/cs::tile_side);
            strip[tx][static_cast<std::size_t>(y%cs::tile_side)*cs::tile_side+static_cast<std::size_t>(x%cs::tile_side)]=p;
            occupied[tx]|=static_cast<unsigned char>(p!=0U);
        }
        // Accumulate the preview before releasing completed tiles.
        overview.push_row(y,[&strip,y](int x) noexcept {
            return strip[static_cast<std::size_t>(x/cs::tile_side)][static_cast<std::size_t>(y%cs::tile_side)*cs::tile_side+static_cast<std::size_t>(x%cs::tile_side)];
        });
        if(y%cs::tile_side==cs::tile_side-1||y==l.height-1){
            for(std::size_t tx=0;tx<strip.size();++tx){
                if(occupied[tx])image->write_tile(static_cast<int>(tx),y/cs::tile_side,strip[tx]);
                strip[tx].fill(0U);occupied[tx]=0;
            }
        }
        if(progress)progress(40U+static_cast<unsigned>(static_cast<std::uint64_t>(y+1)*59U/static_cast<unsigned>(l.height)));
    }
    overview.finish();detail::cancel(stop);if(progress)progress(100U);
    // Even U8 samples may have been stretched: always mark this as a display conversion.
    return {std::move(image),std::move(preview),true,frames};
}
} // namespace preview_detail
// Decode a selected scalar plane for the ordinary editor; no original data is rewritten.
[[nodiscard]] inline cs::LoadedImage read_scientific_preview(const std::filesystem::path& path,std::size_t cache_bytes,
        std::stop_token stop={},const std::function<void(unsigned)>& progress={},int max_side=max_dimension,
        std::optional<std::uint64_t> plane={}){
    auto source=detail::open(path,stop,{},plane,true);
    const bool fits=std::holds_alternative<detail::Fits>(source)||std::holds_alternative<detail::FitsCompressed>(source);
    // Dispatch to the same portable native row readers as the scientific converter.
    return std::visit([&](auto& r){return preview_detail::render(r,cache_bytes,stop,progress,max_side,fits);},source);
}
} // namespace bps::science
