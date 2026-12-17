#pragma once
#include "dense_tiff.hpp"
#include "document_ops.hpp"
#include <cmath>
#include <cstring>

namespace cs::dense {
// Scale straight color or ink codes, leaving independent coverage untouched.
inline void gain_sample(unsigned char* pixel,Layout l,unsigned percent,unsigned coverage) {
    if (!coverage || percent==100U) return;
    const unsigned factor=100U*(255U-coverage)+percent*coverage;
    for (unsigned c=0;c<(l.ink?4U:3U);++c,pixel+=l.bits/8U) {
        if (l.floating) {
            float v;
            std::memcpy(&v,pixel,4);
            const double scaled=double(v)*factor/25500.0;
            if (!std::isfinite(scaled) || std::abs(scaled)>std::numeric_limits<float>::max())
                throw std::overflow_error("Non-finite or out-of-range HDR result");
            v=static_cast<float>(scaled);
            std::memcpy(pixel,&v,4);
        } else {
            const unsigned v=pixel[0]+(l.bits==16U?256U*pixel[1]:0U);
            const auto code=(std::uint64_t(v)*factor+12750U)/25500U;
            const auto clipped=std::min<std::uint64_t>(code,l.bits==16U?65535U:255U);
            pixel[0]=static_cast<unsigned char>(clipped);
            if (l.bits==16U) pixel[1]=static_cast<unsigned char>(clipped>>8U);
        }
    }
}

// Use the current composite and selection as a coverage mask in decoder coordinates.
inline void apply_gain(Document& doc,Layout l,unsigned y,unsigned n,std::span<unsigned char> data,
                       unsigned percent,std::stop_token stop={}) {
    const unsigned step=l.channels()*(l.bits/8U);
    if (l.width!=unsigned(doc.width()) || l.height!=unsigned(doc.height()) || percent>400U ||
        (l.floating?(l.bits!=32U || l.ink):(l.bits!=8U && l.bits!=16U)) ||
        y>=l.height || !n || n>l.height-y || data.size()!=std::uint64_t(step)*l.width*n)
        throw std::invalid_argument("Check native sample type, strip and matching canvas dimensions");
    auto tile=std::make_unique<Tile>(),scratch=std::make_unique<Tile>();
    for (unsigned ty=y/tile_side;ty<=(y+n-1U)/tile_side;++ty) {
        for (unsigned tx=0;tx*tile_side<l.width;++tx) {
            bps::bigtiff::detail::cancel(stop);
            render_region_tile(doc,{0,0,doc.width(),doc.height()},int(tx),int(ty),*tile,*scratch,doc.pixel_selection().get());
            const unsigned x0=tx*tile_side,y0=ty*tile_side;
            for (unsigned row=std::max(y,y0);row<std::min(y+n,y0+tile_side);++row) {
                auto* p=data.data()+(std::size_t(row-y)*l.width+x0)*step;
                const auto* mask=tile->data()+(row-y0)*tile_side;
                for (unsigned x=0;x<std::min(l.width-x0,unsigned(tile_side));++x,p+=step)
                    gain_sample(p,l,percent,mask[x]>>24U);
            }
        }
    }
}
} // namespace cs::dense
