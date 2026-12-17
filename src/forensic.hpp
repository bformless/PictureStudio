#pragma once

#include "raster.hpp"
#include "selection_mask.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <stdexcept>
#include <stop_token>
#include <vector>

namespace cs::forensic {
// Descriptive encoded-sample measurements, not authenticity classifications.
enum class Method : unsigned { HighPass, Noise, ChannelSpread, LevelSweep, BitPlane, Grid8, CloneBlocks, Isolated, Difference, ErrorLevel, ShiftedCloneBlocks, OrthogonalCloneBlocks, OffsetCloneBlocks };
// All thresholds are in raw 8-bit sample units before display gain.
struct Settings {
    Method method=Method::HighPass;
    unsigned gain=8,channel=0,bit=0,low=0,high=255,threshold=1,max_delta=8,quality=90;
};
// Aggregate exact counts, including virtual transparent samples for comparisons.
struct Stats {
    std::uint64_t examined=0,nonzero=0,flagged=0,clone_blocks=0,clone_groups=0;
    std::array<std::uint64_t,4> absolute{},squared{},different{};
    std::array<unsigned,4> maximum{};
    std::array<std::uint64_t,256> histogram{};
};
// Own a diagnostic overlay; zero response is transparent, not an edit.
struct Result { std::unique_ptr<TiledImage> map; Stats stats; };
// A completed replacement and its exact raw-sample change count.
struct Repair { std::unique_ptr<TiledImage> image; std::uint64_t changed=0; };
using Progress=std::function<void(unsigned)>;
inline constexpr std::size_t clone_limit=1'000'000;
inline constexpr std::size_t shifted_clone_position_limit=4U*1024U*1024U;

// Stop cooperatively before publishing a completed result.
inline void checkpoint(std::stop_token stop) {
    if (stop.stop_requested()) throw std::runtime_error("Forensic operation cancelled");
}
// Check the public measurement domain before accessing pixels or shifting bits.
inline void validate(const Settings& s) {
    if (static_cast<unsigned>(s.method)>static_cast<unsigned>(Method::OffsetCloneBlocks) ||
        s.gain<1 || s.gain>64 || s.channel>3 || s.bit>7 || s.low>=s.high || s.high>255 ||
        s.threshold<1 || s.threshold>255 || s.max_delta<1 || s.max_delta>255 || s.quality<1 || s.quality>100)
        throw std::invalid_argument("Invalid forensic parameters");
}
// Use a stable label for diagnostic layers and reports.
[[nodiscard]] inline const char* name(Method m) noexcept {
    switch (m) {
        case Method::HighPass:return "Luminance high-pass";
        case Method::Noise:return "Local median residual";
        case Method::ChannelSpread:return "RGB channel spread";
        case Method::LevelSweep:return "Level sweep";
        case Method::BitPlane:return "Bit plane";
        case Method::Grid8:return "8-pixel grid boundary contrast";
        case Method::CloneBlocks:return "Exact aligned 8x8 duplicate blocks";
        case Method::Isolated:return "Isolated sample deviation";
        case Method::Difference:return "Exact decoded RGBA difference";
        case Method::ErrorLevel:return "JPEG recompression residual";
        case Method::ShiftedCloneBlocks:return "Exact shifted 8x8 duplicate blocks";
        case Method::OrthogonalCloneBlocks:return "Exact rotated/reflected 8x8 duplicate blocks";
        case Method::OffsetCloneBlocks:return "Exact RGB-offset rotated/reflected 8x8 duplicate blocks";
    }
    return "Unknown method";
}
// All unaligned clone methods count block origins rather than covered pixels.
[[nodiscard]] constexpr bool clone_origin_method(Method m) noexcept {
    return m==Method::ShiftedCloneBlocks||m==Method::OrthogonalCloneBlocks||m==Method::OffsetCloneBlocks;
}
// Extract R,G,B,A in numeric ARGB storage, independently of endianness.
[[nodiscard]] constexpr unsigned sample(Pixel p,unsigned c) noexcept {
    return c<4U?(p>>(c==3?24U:16U-c*8U))&255U:0U;
}
// Compute absolute encoded-sample distance without signed overflow.
[[nodiscard]] constexpr unsigned delta(unsigned a,unsigned b) noexcept {return a>b?a-b:b-a;}
// Use fixed integer luma weights summing to 256 (not linear-light luminance).
[[nodiscard]] constexpr unsigned luma(Pixel p) noexcept {
    return (77U*sample(p,0)+150U*sample(p,1)+29U*sample(p,2)+128U)/256U;
}
// Compare the largest channel difference; alpha can be included explicitly.
[[nodiscard]] constexpr unsigned distance(Pixel a,Pixel b,unsigned channels=4) noexcept {
    unsigned d=0;
    for (unsigned c=0;c<std::min(channels,4U);++c) d=std::max(d,delta(sample(a,c),sample(b,c)));
    return d;
}
// Keep the scale explicit; zero response does not obscure the source layer.
[[nodiscard]] constexpr Pixel display(unsigned score,unsigned gain) noexcept {
    if (!score) return 0;
    const unsigned v=std::min(255U,score*gain);
    return rgba(v,v,v);
}
// Record one evaluated response with a separate threshold counter.
inline void observe(Stats& stats,unsigned score,unsigned threshold) noexcept {
    ++stats.examined;++stats.histogram[score];
    if (score) ++stats.nonzero;
    if (score>=threshold) ++stats.flagged;
}
// Represent a written tile and one real neighboring pixel on each side.
// A clipped halo avoids inventing pixels at the canvas boundary.
class Window {
public:
    // Allocate a fixed-size scratch buffer once and reuse across tiles.
    Window():data_(static_cast<std::size_t>(tile_side+2)*(tile_side+2)) {}
    // Copy neighboring samples while each source tile reference is valid.
    void load(TiledImage& image,Point t) {
        if (t.x<0 || t.y<0 || t.x>=image.tile_columns() || t.y>=image.tile_rows()) throw std::out_of_range("Invalid forensic tile");
        x_=t.x*tile_side;y_=t.y*tile_side;
        w_=std::min(tile_side,image.width()-x_);h_=std::min(tile_side,image.height()-y_);
        left_=std::max(0,x_-1);top_=std::max(0,y_-1);
        const int right=std::min(image.width(),x_+w_+1),bottom=std::min(image.height(),y_+h_+1);
        stride_=right-left_;rows_=bottom-top_;
        std::fill_n(data_.data(),static_cast<std::size_t>(stride_)*static_cast<std::size_t>(rows_),0U);
        for (int ty=top_/tile_side;ty<=(bottom-1)/tile_side;++ty)
            for (int tx=left_/tile_side;tx<=(right-1)/tile_side;++tx) {
                if (!image.has_written_tile(tx,ty)) continue;
                const auto& tile=image.tile(tx,ty);
                const int ox=tx*tile_side,oy=ty*tile_side;
                const int start=std::max(left_,ox),end=std::min(right,ox+tile_side);
                for (int y=std::max(top_,oy);y<std::min(bottom,oy+tile_side);++y)
                    std::copy_n(tile.data()+static_cast<std::size_t>(y-oy)*tile_side+static_cast<std::size_t>(start-ox),end-start,
                        data_.data()+static_cast<std::size_t>(y-top_)*static_cast<std::size_t>(stride_)+static_cast<std::size_t>(start-left_));
            }
    }
    // Read a known valid local coordinate (the caller checks the halo).
    [[nodiscard]] Pixel at(int x,int y) const noexcept {
        return data_[static_cast<std::size_t>(y-top_)*static_cast<std::size_t>(stride_)+static_cast<std::size_t>(x-left_)];
    }
    // Test whether a complete 3x3 neighborhood is available.
    [[nodiscard]] bool interior(int x,int y) const noexcept {
        return x>left_ && y>top_ && x+1<left_+stride_ && y+1<top_+rows_;
    }
    // Return the valid core bounds of this tile.
    [[nodiscard]] Rect core() const noexcept {return {x_,y_,w_,h_};}
private:
    std::vector<Pixel> data_;
    int x_=0,y_=0,w_=0,h_=0,left_=0,top_=0,stride_=0,rows_=0;
};
// Return the exact eight-neighbor consensus only for a complete equal-alpha ring.
[[nodiscard]] inline Pixel isolated_target(const Window& window,int x,int y,Pixel p) noexcept {
    if (!sample(p,3) || !window.interior(x,y)) return p;
    const auto target=window.at(x-1,y-1);
    if (target==p || sample(target,3)!=sample(p,3)) return p;
    for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx)
        if ((dx || dy) && window.at(x+dx,y+dy)!=target) return p;
    return target;
}
// Evaluate one local measurement; unsupported neighborhoods are not counted.
[[nodiscard]] inline bool response(const Window& window,int x,int y,const Settings& s,unsigned& score) noexcept {
    const Pixel p=window.at(x,y);score=0;
    // Bit planes are raw samples, including RGB under transparent pixels.
    if (s.method==Method::BitPlane) {score=((sample(p,s.channel)>>s.bit)&1U)*255U;return true;}
    if (!sample(p,3)) return false;
    if (s.method==Method::ChannelSpread) {
        const auto r=sample(p,0),g=sample(p,1),b=sample(p,2);
        score=std::max({r,g,b})-std::min({r,g,b});return true;
    }
    if (s.method==Method::LevelSweep) {
        const unsigned v=sample(p,s.channel);
        score=v<=s.low?0U:v>=s.high?255U:((v-s.low)*255U+(s.high-s.low)/2U)/(s.high-s.low);return true;
    }
    if (!window.interior(x,y)) return false;
    // Alpha transitions and missing data are not interpreted as color noise.
    for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx)
        if (sample(window.at(x+dx,y+dy),3)!=sample(p,3)) return false;
    if (s.method==Method::HighPass) {
        const unsigned sum=luma(window.at(x-1,y))+luma(window.at(x+1,y))+luma(window.at(x,y-1))+luma(window.at(x,y+1));
        score=(delta(4U*luma(p),sum)+2U)/4U;return true;
    }
    if (s.method==Method::Noise) {
        for (unsigned c=0;c<3;++c) {
            std::array<unsigned,9> v{};std::size_t i=0;
            for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) v[i++]=sample(window.at(x+dx,y+dy),c);
            std::nth_element(v.begin(),v.begin()+4,v.end());
            score=std::max(score,delta(sample(p,c),v[4]));
        }
        return true;
    }
    if (s.method==Method::Grid8) {
        // Fixed decoded-image origin; this is not a double-JPEG detector.
        if (x%8==0) score=std::max(score,delta(luma(p),luma(window.at(x-1,y))));
        if (y%8==0) score=std::max(score,delta(luma(p),luma(window.at(x,y-1))));
        return x%8==0 || y%8==0;
    }
    if (s.method==Method::Isolated) {score=distance(p,isolated_target(window,x,y,p),3);return true;}
    return false;
}
// Allocate a bounded disk-spillable output independent of input residency.
[[nodiscard]] inline std::unique_ptr<TiledImage> output(const TiledImage& source) {
    return std::make_unique<TiledImage>(source.width(),source.height(),32);
}
// Report progress in tile units using widened integer arithmetic.
inline void progress(const Progress& report,std::size_t done,std::size_t total) {
    if (report) report(total?static_cast<unsigned>(static_cast<std::uint64_t>(done)*100U/total):100U);
}
// Check exact shape before comparing decoded images.
inline void same_shape(const TiledImage& a,const TiledImage& b) {
    if (a.width()!=b.width() || a.height()!=b.height()) throw std::invalid_argument("Reference dimensions differ; no implicit alignment or scaling");
}
// Collect the union of sparse tile addresses without scanning empty canvas area.
[[nodiscard]] inline std::vector<Point> tile_union(TiledImage& a,TiledImage& b) {
    auto keys=a.written_tiles();const auto other=b.written_tiles();keys.insert(keys.end(),other.begin(),other.end());
    // Establish a row-major ordering independent of cache history.
    std::sort(keys.begin(),keys.end(),[](Point p,Point q){return p.y==q.y?p.x<q.x:p.y<q.y;});
    // Remove repeated addresses from the two input sets.
    keys.erase(std::unique(keys.begin(),keys.end(),[](Point p,Point q){return p.x==q.x && p.y==q.y;}),keys.end());
    return keys;
}
// Compare all raw RGBA samples (or RGB only for an explicitly opaque JPEG experiment).
[[nodiscard]] inline Result compare(TiledImage& source,TiledImage& reference,const Settings& s,std::stop_token stop={},const Progress& report={}) {
    validate(s);same_shape(source,reference);checkpoint(stop);
    if (s.method!=Method::Difference && s.method!=Method::ErrorLevel) throw std::invalid_argument("Invalid comparison mode");
    Result result{output(source),{}};auto scratch=std::make_unique<Tile>();
    auto first=std::make_unique<Tile>();const auto keys=tile_union(source,reference);std::size_t done=0;
    const unsigned channels=s.method==Method::ErrorLevel?3U:4U;
    if (channels==3U && keys.size()!=static_cast<std::size_t>(source.tile_columns())*static_cast<std::size_t>(source.tile_rows()))
        throw std::invalid_argument("JPEG residual requires two fully opaque decoded rasters");
    for (const Point t:keys) {
        checkpoint(stop);scratch->fill(0);*first=source.tile(t.x,t.y);
        const auto& second=reference.tile(t.x,t.y);
        const int w=std::min(tile_side,source.width()-t.x*tile_side),h=std::min(tile_side,source.height()-t.y*tile_side);
        bool any=false;
        for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
            const auto i=static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x);
            if (channels==3U && (sample((*first)[i],3)!=255U || sample(second[i],3)!=255U))
                throw std::invalid_argument("JPEG residual requires two fully opaque decoded rasters");
            unsigned score=0;
            for (unsigned c=0;c<channels;++c) {
                const unsigned d=delta(sample((*first)[i],c),sample(second[i],c));score=std::max(score,d);
                result.stats.absolute[c]+=d;result.stats.squared[c]+=d*d;
                result.stats.maximum[c]=std::max(result.stats.maximum[c],d);if (d) ++result.stats.different[c];
            }
            observe(result.stats,score,s.threshold);
            (*scratch)[i]=display(score,s.gain);any|=score!=0;
        }
        if (any) result.map->write_tile(t.x,t.y,*scratch);
        progress(report,++done,keys.size());
    }
    const auto total=static_cast<std::uint64_t>(source.width())*static_cast<std::uint64_t>(source.height());
    result.stats.histogram[0]+=total-result.stats.examined;result.stats.examined=total;
    checkpoint(stop);progress(report,keys.size(),keys.size());return result;
}
// Count actual raw sample changes without allocating a diagnostic raster.
[[nodiscard]] inline std::uint64_t count_changes(TiledImage& a,TiledImage& b,std::stop_token stop={}) {
    same_shape(a,b);checkpoint(stop);std::uint64_t count=0;
    if (&a==&b) return count;
    for (Point t:tile_union(a,b)) {
        checkpoint(stop);const auto& first=a.tile(t.x,t.y);const auto& second=b.tile(t.x,t.y);
        const int w=std::min(tile_side,a.width()-t.x*tile_side),h=std::min(tile_side,a.height()-t.y*tile_side);
        for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
            const auto i=static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x);
            count+=first[i]!=second[i];
        }
    }
    checkpoint(stop);return count;
}
// Require complete opacity before lossy JPEG roundtrips; no implicit matte.
inline void require_opaque(TiledImage& source,std::stop_token stop={}) {
    const auto keys=source.written_tiles();
    if (keys.size()!=static_cast<std::size_t>(source.tile_columns())*static_cast<std::size_t>(source.tile_rows()))
        throw std::invalid_argument("JPEG residual requires a fully opaque source raster");
    for (const Point t:keys) {
        checkpoint(stop);const auto& data=source.tile(t.x,t.y);
        const int w=std::min(tile_side,source.width()-t.x*tile_side),h=std::min(tile_side,source.height()-t.y*tile_side);
        for (int y=0;y<h;++y) for (int x=0;x<w;++x)
            if (sample(data[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)],3)!=255)
                throw std::invalid_argument("JPEG residual requires a fully opaque source raster");
    }
}
// A block hash is only an index; exact sample equality is checked on every match.
struct Block {std::uint64_t hash;Point origin;};
// Compare two nonoverlapping aligned 8x8 blocks without retaining cache references.
[[nodiscard]] inline bool block_equal(TiledImage& source,Point a,Point b) {
    for (int y=0;y<8;++y) for (int x=0;x<8;++x)
        if (source.pixel(a.x+x,a.y+y)!=source.pixel(b.x+x,b.y+y)) return false;
    return true;
}
// Mark exact nonuniform opaque duplicate blocks; bound both index and collision work.
[[nodiscard]] inline Result clone_blocks(TiledImage& source,const Settings& s,std::stop_token stop={},const Progress& report={}) {
    validate(s);checkpoint(stop);
    if (s.method!=Method::CloneBlocks) throw std::invalid_argument("Invalid duplicate-block mode");
    Result result{output(source),{}};
    std::vector<Block> blocks;const auto keys=source.written_tiles();std::size_t done=0;
    for (Point t:keys) {
        checkpoint(stop);const auto& tile=source.tile(t.x,t.y);
        const int w=std::min(tile_side,source.width()-t.x*tile_side),h=std::min(tile_side,source.height()-t.y*tile_side);
        for (int y=0;y+8<=h;y+=8) for (int x=0;x+8<=w;x+=8) {
            const Pixel first=tile[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)];
            std::uint64_t hash=14695981039346656037ULL;bool varying=false,opaque=true;
            for (int dy=0;dy<8;++dy) for (int dx=0;dx<8;++dx) {
                const auto p=tile[static_cast<std::size_t>(y+dy)*tile_side+static_cast<std::size_t>(x+dx)];
                varying|=p!=first;opaque&=sample(p,3)==255;hash^=p;hash*=1099511628211ULL;
            }
            if (!opaque || !varying) continue;
            if (blocks.size()>=clone_limit) throw std::length_error("Duplicate-block index exceeds one million blocks; analyze a smaller region");
            blocks.push_back({hash,{t.x*tile_side+x,t.y*tile_side+y}});
        }
        if (report) report(static_cast<unsigned>(static_cast<std::uint64_t>(++done)*50U/std::max<std::size_t>(1,keys.size())));
    }
    // Group hash candidates; sorting is bounded by the validated index size.
    // Order candidate hashes without treating a hash match as a proof.
    std::sort(blocks.begin(),blocks.end(),[](const Block& a,const Block& b){return a.hash<b.hash;});
    checkpoint(stop);
    result.stats.examined=static_cast<std::uint64_t>(blocks.size())*64U;
    // Mark all members of an exact equivalence class once it has two members.
    for (std::size_t start=0;start<blocks.size();) {
        checkpoint(stop);std::size_t end=start+1;
        while (end<blocks.size() && blocks[end].hash==blocks[start].hash) ++end;
        if (end-start>1) {
            std::array<std::size_t,16> representatives{};std::array<bool,16> marked{};std::size_t classes=0;
            // Publish one complete 8x8 diagnostic block.
            const auto mark=[&](Point p){for (int y=p.y;y<p.y+8;++y) result.map->fill_row(y,p.x,p.x+8,rgba(255,255,255));++result.stats.clone_blocks;};
            for (std::size_t i=start;i<end;++i) {
                if ((i&255U)==0) checkpoint(stop);
                std::size_t c=0;
                while (c<classes && !block_equal(source,blocks[i].origin,blocks[representatives[c]].origin)) ++c;
                if (c==classes) {
                    if (classes==representatives.size()) throw std::length_error("Duplicate-block hash collision budget exceeded");
                    representatives[classes++]=i;
                } else {
                    if (!marked[c]) {mark(blocks[representatives[c]].origin);marked[c]=true;++result.stats.clone_groups;}
                    mark(blocks[i].origin);
                }
            }
        }
        start=end;
        if (report && (start==blocks.size() || (start&255U)==0)) report(50U+static_cast<unsigned>(static_cast<std::uint64_t>(start)*50U/blocks.size()));
    }
    result.stats.nonzero=result.stats.flagged=result.stats.clone_blocks*64U;
    result.stats.histogram[255]=result.stats.nonzero;result.stats.histogram[0]=result.stats.examined-result.stats.nonzero;
    checkpoint(stop);if (report) report(100);return result;
}
// The shifted detector evaluates every valid origin in written tiles, including cross-tile blocks.
// A pair requires exact equality under the selected normalization and disjoint blocks.
using CloneSamples=std::array<Pixel,64>;
// Map each of the eight square symmetries to a source sample index.
[[nodiscard]] constexpr std::size_t clone_symmetry_index(unsigned symmetry,unsigned x,unsigned y) noexcept {
    if (symmetry&4U) std::swap(x,y);
    if (symmetry&1U) x=7U-x;
    if (symmetry&2U) y=7U-y;
    return static_cast<std::size_t>(y)*8U+x;
}
// Canonicalize by the lexicographically least full sample tuple over D4.
// Compare candidates lazily; only the chosen permutation is materialized.
[[nodiscard]] inline CloneSamples canonical_clone(const CloneSamples& samples) noexcept {
    unsigned best=0;
    for (unsigned candidate=1;candidate<8U;++candidate) {
        for (unsigned i=0;i<64U;++i) {
            const auto a=samples[clone_symmetry_index(candidate,i%8U,i/8U)];
            const auto b=samples[clone_symmetry_index(best,i%8U,i/8U)];
            if (a!=b) {if (a<b) best=candidate;break;}
        }
    }
    CloneSamples result{};
    for (unsigned i=0;i<64U;++i) result[i]=samples[clone_symmetry_index(best,i%8U,i/8U)];
    return result;
}
// Remove a constant integer offset per RGB channel, with no clipping tolerance.
// Equality of normalized tuples is equivalent to constant per-channel differences.
[[nodiscard]] inline CloneSamples offset_clone(CloneSamples samples) noexcept {
    std::array<unsigned,3> minimum{255U,255U,255U};
    for (const auto p:samples) for (unsigned c=0;c<3U;++c) minimum[c]=std::min(minimum[c],sample(p,c));
    for (auto& p:samples) p=rgba(sample(p,0)-minimum[0],sample(p,1)-minimum[1],sample(p,2)-minimum[2]);
    return samples;
}
// Use the same exact normalization for candidate hashing and full collision verification.
[[nodiscard]] inline CloneSamples clone_key(CloneSamples samples,Method method) noexcept {
    if (method==Method::OffsetCloneBlocks) samples=offset_clone(samples);
    return method==Method::ShiftedCloneBlocks?samples:canonical_clone(samples);
}
// Hash is only a candidate index; exact canonical tuple equality remains mandatory.
[[nodiscard]] inline std::uint64_t clone_hash(const CloneSamples& samples) noexcept {
    std::uint64_t hash=14695981039346656037ULL;
    for (const auto p:samples) {hash^=p;hash*=1099511628211ULL;}
    return hash;
}
// Copy a checked source rectangle by tile segments, retaining no cache references between reads.
inline void copy_clone_area(TiledImage& source,Rect area,std::span<Pixel> destination) {
    if (area.x<0||area.y<0||area.w<1||area.h<1||area.w>source.width()-area.x||area.h>source.height()-area.y||
        destination.size()!=static_cast<std::size_t>(area.w)*static_cast<unsigned>(area.h))
        throw std::invalid_argument("Invalid clone sample area");
    const int right=area.x+area.w,bottom=area.y+area.h;
    std::fill(destination.begin(),destination.end(),0U);
    for (int ty=area.y/tile_side;ty<=(bottom-1)/tile_side;++ty)
        for (int tx=area.x/tile_side;tx<=(right-1)/tile_side;++tx) {
            if (!source.has_written_tile(tx,ty)) continue;
            const auto& tile=source.tile(tx,ty);const int ox=tx*tile_side,oy=ty*tile_side;
            const int x0=std::max(area.x,ox),x1=std::min(right,ox+tile_side);
            for (int y=std::max(area.y,oy);y<std::min(bottom,oy+tile_side);++y)
                std::copy_n(tile.data()+static_cast<std::size_t>(y-oy)*tile_side+static_cast<unsigned>(x0-ox),x1-x0,
                    destination.data()+static_cast<std::size_t>(y-area.y)*static_cast<unsigned>(area.w)+static_cast<unsigned>(x0-area.x));
        }
}
// Track exact equal blocks and their coordinate extrema; no quadratic pair enumeration.
struct CloneClass {
    CloneSamples samples{};
    int xmin=0,xmax=0,ymin=0,ymax=0;
    // Initialize the extrema from the first observed origin.
    void start(Point p,const CloneSamples& value) noexcept {samples=value;xmin=xmax=p.x;ymin=ymax=p.y;}
    // Extend extrema for the next exactly equal block.
    void add(Point p) noexcept {xmin=std::min(xmin,p.x);xmax=std::max(xmax,p.x);ymin=std::min(ymin,p.y);ymax=std::max(ymax,p.y);}
    // Two axis-aligned 8x8 rectangles are disjoint iff at least one axis is separated by eight.
    [[nodiscard]] bool has_partner(Point p) const noexcept {
        return p.x-xmin>=8||xmax-p.x>=8||p.y-ymin>=8||ymax-p.y>=8;
    }
    // An equivalence class is a finding iff at least one disjoint pair exists.
    [[nodiscard]] bool matched() const noexcept {return xmax-xmin>=8||ymax-ymin>=8;}
};
// Compute the valid anchor extent owned by a tile (the right/bottom halo is not owned).
[[nodiscard]] inline Rect clone_origins(const TiledImage& source,Point t) noexcept {
    const int x=t.x*tile_side,y=t.y*tile_side;
    return {x,y,std::max(0,std::min(tile_side,source.width()-7-x)),std::max(0,std::min(tile_side,source.height()-7-y))};
}
// Find exact integer-offset copies, optionally modulo the eight square symmetries.
[[nodiscard]] inline Result shifted_clone_blocks(TiledImage& source,const Settings& s,std::stop_token stop={},const Progress& report={}) {
    validate(s);checkpoint(stop);
    if (!clone_origin_method(s.method)) throw std::invalid_argument("Invalid shifted duplicate-block mode");
    const bool orthogonal=s.method!=Method::ShiftedCloneBlocks;
    const auto keys=source.written_tiles();std::size_t positions=0;
    for (Point t:keys) {
        checkpoint(stop);const auto r=clone_origins(source,t);
        const auto count=static_cast<std::size_t>(r.w)*static_cast<unsigned>(r.h);
        if (count>shifted_clone_position_limit-positions) throw std::length_error("Shifted clone search exceeds 4194304 candidate origins; choose a smaller region");
        positions+=count;
    }
    Result result{output(source),{}};std::vector<Block> blocks;
    blocks.reserve(std::min<std::size_t>(positions,262144U));
    std::vector<Pixel> halo(static_cast<std::size_t>(tile_side+7)*(tile_side+7));std::size_t done=0;
    for (Point t:keys) {
        checkpoint(stop);const auto r=clone_origins(source,t);
        if (r.w&&r.h) {
            const int stride=r.w+7,rows=r.h+7;
            copy_clone_area(source,{r.x,r.y,stride,rows},std::span<Pixel>(halo).first(static_cast<std::size_t>(stride)*static_cast<unsigned>(rows)));
            for (int y=0;y<r.h;++y) {
                checkpoint(stop);
                for (int x=0;x<r.w;++x) {
                    const auto* start=halo.data()+static_cast<std::size_t>(y)*static_cast<unsigned>(stride)+static_cast<unsigned>(x);
                    const auto first=*start;if (sample(first,3)!=255U) continue;
                    std::uint64_t hash=14695981039346656037ULL;bool varying=false,opaque=true;
                    CloneSamples samples{};
                    for (int dy=0;dy<8&&opaque;++dy) for (int dx=0;dx<8;++dx) {
                        const auto p=start[static_cast<std::size_t>(dy)*static_cast<unsigned>(stride)+static_cast<unsigned>(dx)];
                        if (sample(p,3)!=255U) {opaque=false;break;}
                        varying|=p!=first;
                        if (orthogonal) samples[static_cast<std::size_t>(dy)*8U+static_cast<unsigned>(dx)]=p;
                        else {hash^=p;hash*=1099511628211ULL;}
                    }
                    if (opaque&&varying) {
                        if (orthogonal) hash=clone_hash(clone_key(samples,s.method));
                        blocks.push_back({hash,{r.x+x,r.y+y}});
                    }
                }
            }
        }
        if (report) report(static_cast<unsigned>(static_cast<std::uint64_t>(++done)*50U/std::max<std::size_t>(1,keys.size())));
    }
    // The hash is a candidate key only; equal hashes never suffice for a finding.
    std::sort(blocks.begin(),blocks.end(),[](const Block& a,const Block& b){return a.hash<b.hash;});
    checkpoint(stop);result.stats.examined=blocks.size();
    // Reuse the hash field for local class indices after finding the end of each sorted hash range.
    for (std::size_t begin=0;begin<blocks.size();) {
        checkpoint(stop);std::size_t end=begin+1;
        while (end<blocks.size()&&blocks[end].hash==blocks[begin].hash) ++end;
        if (end-begin==1U) blocks[begin].hash=0U;
        else {
            std::array<CloneClass,16> classes{};std::size_t count=0;
            for (std::size_t i=begin;i<end;++i) {
                if ((i&255U)==0U) checkpoint(stop);
                const auto p=blocks[i].origin;CloneSamples samples{};copy_clone_area(source,{p.x,p.y,8,8},samples);
                if (orthogonal) samples=clone_key(samples,s.method);
                std::size_t c=0;while (c<count&&classes[c].samples!=samples) ++c;
                if (c==count) {
                    if (count==classes.size()) throw std::length_error("Shifted clone hash collision budget exceeded");
                    classes[count++].start(p,samples);
                } else classes[c].add(p);
                blocks[i].hash=c;
            }
            for (std::size_t c=0;c<count;++c) result.stats.clone_groups+=classes[c].matched();
            for (std::size_t i=begin;i<end;++i) {
                if ((i&255U)==0U) checkpoint(stop);
                const bool found=classes[static_cast<std::size_t>(blocks[i].hash)].has_partner(blocks[i].origin);
                blocks[i].hash=found?1U:0U;result.stats.clone_blocks+=found;
            }
        }
        begin=end;
        if (report&&(begin==blocks.size()||(begin&255U)==0U)) report(50U+static_cast<unsigned>(static_cast<std::uint64_t>(begin)*40U/blocks.size()));
    }
    result.stats.nonzero=result.stats.flagged=result.stats.clone_blocks;
    result.stats.histogram[0]=result.stats.examined-result.stats.nonzero;result.stats.histogram[255]=result.stats.nonzero;
    // Keep only matched origins, then visit spatially adjacent origins to bound cache churn.
    std::erase_if(blocks,[](const Block& block){return block.hash==0U;});
    std::sort(blocks.begin(),blocks.end(),[](const Block& a,const Block& b) {
        if (a.origin.y/tile_side!=b.origin.y/tile_side) return a.origin.y/tile_side<b.origin.y/tile_side;
        if (a.origin.x/tile_side!=b.origin.x/tile_side) return a.origin.x/tile_side<b.origin.x/tile_side;
        return a.origin.y!=b.origin.y?a.origin.y<b.origin.y:a.origin.x<b.origin.x;
    });
    // Merge consecutive origins on each row into a single exact rectangular union.
    for (std::size_t i=0;i<blocks.size();) {
        checkpoint(stop);const auto p=blocks[i].origin;int right=p.x+8;std::size_t next=i+1;
        while (next<blocks.size()&&blocks[next].origin.y==p.y&&blocks[next].origin.x>=p.x&&blocks[next].origin.x<=right) {
            right=std::max(right,blocks[next].origin.x+8);++next;
        }
        for (int y=p.y;y<p.y+8;++y) result.map->fill_row(y,p.x,right,rgba(255,255,255));
        i=next;
        if (report&&(i==blocks.size()||(i&255U)==0U)) report(90U+static_cast<unsigned>(static_cast<std::uint64_t>(i)*10U/blocks.size()));
    }
    checkpoint(stop);if (report) report(100);return result;
}
// Generate a read-only diagnostic overlay from sparse ARGB8 tiles.
[[nodiscard]] inline Result analyze(TiledImage& source,const Settings& s,std::stop_token stop={},const Progress& report={}) {
    validate(s);checkpoint(stop);
    if (s.method==Method::CloneBlocks) return clone_blocks(source,s,stop,report);
    if (clone_origin_method(s.method)) return shifted_clone_blocks(source,s,stop,report);
    if (s.method==Method::Difference || s.method==Method::ErrorLevel) throw std::invalid_argument("Comparison reference required");
    Result result{output(source),{}};Window window;auto scratch=std::make_unique<Tile>();
    const auto keys=source.written_tiles();std::size_t done=0;
    for (Point t:keys) {
        checkpoint(stop);window.load(source,t);scratch->fill(0);const auto r=window.core();bool any=false;
        for (int y=0;y<r.h;++y) for (int x=0;x<r.w;++x) {
            unsigned score=0;
            if (!response(window,r.x+x,r.y+y,s,score)) continue;
            observe(result.stats,score,s.threshold);
            (*scratch)[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)]=display(score,s.gain);any|=score!=0;
        }
        if (any) result.map->write_tile(t.x,t.y,*scratch);
        progress(report,++done,keys.size());
    }
    // Bit planes examine raw zero-valued virtual samples too.
    if (s.method==Method::BitPlane) {
        const auto total=static_cast<std::uint64_t>(source.width())*static_cast<std::uint64_t>(source.height());
        result.stats.histogram[0]+=total-result.stats.examined;result.stats.examined=total;
    }
    checkpoint(stop);progress(report,keys.size(),keys.size());return result;
}
// Derive a binary selection only from an unscaled, validated grayscale response map.
// A positive threshold cannot select virtual zero tiles; reject over-budget masks.
[[nodiscard]] inline PixelSelection select_findings(TiledImage& map,const Settings& settings,std::stop_token stop={}) {
    validate(settings);checkpoint(stop);
    if (settings.gain!=1) throw std::invalid_argument("Finding selection requires an unscaled raw response map");
    CoverageTiles blocks;
    for (Point t:map.written_tiles()) {
        checkpoint(stop);const auto& data=map.tile(t.x,t.y);
        const int w=std::min(tile_side,map.width()-t.x*tile_side),h=std::min(tile_side,map.height()-t.y*tile_side);
        std::shared_ptr<PixelSelection::Block> coverage;
        for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
            const auto i=static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x);
            const auto p=data[i];if (!p) continue;
            const auto score=sample(p,0);
            if (sample(p,3)!=255 || sample(p,1)!=score || sample(p,2)!=score || !score)
                throw std::invalid_argument("Invalid raw forensic response map");
            if (score<settings.threshold) continue;
            if (!coverage) {
                coverage=std::make_shared<PixelSelection::Block>();
            }
            (*coverage)[i]=255;
        }
        if (coverage) blocks.add(PixelSelection::key(t.x,t.y),std::move(coverage),w,h);
    }
    checkpoint(stop);return std::move(blocks).finish(map.width(),map.height(),stop);
}
// Repair only the measured exact isolated deviations, using the immutable source.
// The caller can supply a binary or soft editor selection at commit.
[[nodiscard]] inline Repair repair_isolated(TiledImage& source,const Settings& s,std::stop_token stop={},const Progress& report={}) {
    validate(s);checkpoint(stop);
    if (s.method!=Method::Isolated || s.threshold>s.max_delta) throw std::invalid_argument("Invalid isolated-pixel repair range");
    Repair result{output(source),0};Window window;auto scratch=std::make_unique<Tile>();
    const auto keys=source.written_tiles();std::size_t done=0;
    for (Point t:keys) {
        checkpoint(stop);window.load(source,t);scratch->fill(0);const auto r=window.core();bool any=false;
        for (int y=0;y<r.h;++y) for (int x=0;x<r.w;++x) {
            const auto p=window.at(r.x+x,r.y+y),q=isolated_target(window,r.x+x,r.y+y,p);
            const auto d=distance(p,q,3);const auto next=d>=s.threshold && d<=s.max_delta?q:p;
            if (next!=p) ++result.changed;
            (*scratch)[static_cast<std::size_t>(y)*tile_side+static_cast<std::size_t>(x)]=next;any|=next!=0;
        }
        if (any) result.image->write_tile(t.x,t.y,*scratch);
        progress(report,++done,keys.size());
    }
    checkpoint(stop);progress(report,keys.size(),keys.size());return result;
}
// A deliberately simple own-image calibration marker, not a robust or authenticated watermark.
inline constexpr std::array<unsigned char,8> marker_magic{'P','S','T','E','S','T','1','!'};
inline constexpr std::size_t marker_max_text=64;
// Validate the explicitly chosen rectangle and its widened area.
[[nodiscard]] inline std::uint64_t marker_capacity(const TiledImage& image,Rect r) {
    if (r.x<0 || r.y<0 || r.w<=0 || r.h<=0 || r.w>image.width() || r.h>image.height() ||
        r.x>image.width()-r.w || r.y>image.height()-r.h) throw std::invalid_argument("Invalid marker rectangle");
    return static_cast<std::uint64_t>(r.w)*static_cast<std::uint64_t>(r.h)/8U;
}
// Check printable ASCII without locale-dependent character classification.
[[nodiscard]] inline bool valid_marker_text(std::string_view text) noexcept {
    return !text.empty() && text.size()<=marker_max_text && std::all_of(text.begin(),text.end(),
        // Permit ordinary printable characters only.
        [](char c){return c>=32 && c<=126;});
}
// Compute CRC-32/ISO-HDLC for accidental-damage detection, never authentication.
[[nodiscard]] inline std::uint32_t marker_crc(std::span<const unsigned char> bytes) noexcept {
    std::uint32_t crc=0xffffffffU;
    for (const auto b:bytes) {
        crc^=b;
        for (unsigned j=0;j<8;++j) crc=(crc>>1U)^((crc&1U)?0xedb88320U:0U);
    }
    return crc^0xffffffffU;
}
// Locate a bounded marker bit in row-major rectangle coordinates.
[[nodiscard]] inline Point marker_point(Rect r,std::size_t i) noexcept {
    const auto width=static_cast<std::size_t>(r.w);
    return {r.x+static_cast<int>(i%width),r.y+static_cast<int>(i/width)};
}
// Read one marker byte only from opaque samples and only inside the rectangle.
[[nodiscard]] inline unsigned char marker_byte(TiledImage& image,Rect r,std::size_t index) {
    if (index>=marker_capacity(image,r)) throw std::out_of_range("Marker byte outside rectangle");
    unsigned v=0;
    for (unsigned bit=0;bit<8;++bit) {
        const auto q=marker_point(r,index*8U+bit);const auto p=image.pixel(q.x,q.y);
        if (sample(p,3)!=255) throw std::invalid_argument("Marker carrier samples must be opaque");
        v|=(p&1U)<<bit;
    }
    return static_cast<unsigned char>(v);
}
// Identify only this documented marker format; arbitrary bit-plane patterns are not decoded as messages.
[[nodiscard]] inline std::optional<std::string> read_marker(TiledImage& image,Rect r) {
    const auto capacity=marker_capacity(image,r);
    if (capacity<marker_magic.size()+5U) return std::nullopt;
    for (std::size_t i=0;i<marker_magic.size();++i)
        if (marker_byte(image,r,i)!=marker_magic[i]) return std::nullopt;
    const unsigned size=marker_byte(image,r,marker_magic.size());
    if (!size || size>marker_max_text || capacity<marker_magic.size()+5U+size)
        throw std::runtime_error("Known marker has an invalid length");
    std::vector<unsigned char> bytes;bytes.reserve(size+1U);bytes.push_back(static_cast<unsigned char>(size));
    for (unsigned i=0;i<size;++i) bytes.push_back(marker_byte(image,r,marker_magic.size()+1U+i));
    std::uint32_t crc=0;
    for (unsigned i=0;i<4;++i) crc|=static_cast<std::uint32_t>(marker_byte(image,r,marker_magic.size()+1U+size+i))<<(i*8U);
    const std::string text(bytes.begin()+1,bytes.end());
    if (marker_crc(bytes)!=crc || !valid_marker_text(text)) throw std::runtime_error("Known marker is damaged or invalid");
    return text;
}
// Create a separate replacement with a known test label; only the selected blue LSB may change.
[[nodiscard]] inline Repair write_marker(TiledImage& source,Rect r,std::string_view text,std::stop_token stop={},const Progress& report={}) {
    checkpoint(stop);const auto capacity=marker_capacity(source,r);
    if (!valid_marker_text(text) || capacity<marker_magic.size()+5U+text.size())
        throw std::invalid_argument("Test marker needs a printable 1..64 byte label and sufficient selected pixels");
    std::vector<unsigned char> payload;payload.reserve(marker_magic.size()+5U+text.size());
    payload.insert(payload.end(),marker_magic.begin(),marker_magic.end());
    payload.push_back(static_cast<unsigned char>(text.size()));
    for (const char c:text) payload.push_back(static_cast<unsigned char>(c));
    const auto crc=marker_crc(std::span<const unsigned char>(payload).subspan(marker_magic.size()));
    for (unsigned i=0;i<4;++i) payload.push_back(static_cast<unsigned char>((crc>>(i*8U))&255U));
    // Reject invalid carriers before allocating or modifying the candidate.
    for (std::size_t i=0;i<payload.size()*8U;++i) {
        const auto q=marker_point(r,i);
        if (sample(source.pixel(q.x,q.y),3)!=255) throw std::invalid_argument("Marker carrier samples must be opaque");
    }
    Repair result{output(source),0};const auto keys=source.written_tiles();std::size_t done=0;
    for (Point t:keys) {checkpoint(stop);result.image->write_tile(t.x,t.y,source.tile(t.x,t.y));progress(report,++done,keys.size());}
    for (std::size_t i=0;i<payload.size()*8U;++i) {
        checkpoint(stop);const auto q=marker_point(r,i);const auto p=result.image->pixel(q.x,q.y);
        const auto next=(p&~Pixel{1})|((static_cast<Pixel>(payload[i/8U])>>(i%8U))&1U);
        if (next!=p) {result.image->set_pixel(q.x,q.y,next);++result.changed;}
    }
    checkpoint(stop);progress(report,keys.size(),keys.size());return result;
}
} // namespace cs::forensic
