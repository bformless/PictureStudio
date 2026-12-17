#pragma once

// Identify the classic/BigTIFF native reader and writer contract.
#define BPS_BIGTIFF_RGBA16_API_REVISION 2

#include "core.hpp"
#include <algorithm>
#include <array>
#include <climits>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>

namespace bps::bigtiff {
static_assert(CHAR_BIT==8 && sizeof(std::streamoff)>=8);
inline constexpr std::uint64_t file_limit=128ULL*1024U*1024U*1024U;
inline constexpr std::uint64_t classic_file_limit=0xffffffffULL;
// The two TIFF directory layouts share the same pixel and interval validation.
enum class Layout { Big, Classic };
inline constexpr std::size_t block_limit=1'000'000,profile_limit=16U*1024U*1024U;

// Own the native sample plane and opaque source ICC bytes, without color conversion.
struct Raster {
    std::unique_ptr<Image> image;
    std::vector<unsigned char> icc;
};
namespace detail {
// Reject cancelled work before further reads or publication.
inline void cancel(std::stop_token stop) {
    if (stop.stop_requested()) throw std::runtime_error("BigTIFF processing cancelled");
}
// Check offset/length arithmetic before any stream seek.
inline void range(std::uint64_t offset,std::uint64_t count,std::uint64_t size) {
    if (offset>size || count>size-offset) throw std::invalid_argument("BigTIFF range outside file");
}
// Decode an unsigned integer from a validated byte span in either file order.
[[nodiscard]] inline std::uint64_t number(std::span<const unsigned char> bytes,bool little) noexcept {
    std::uint64_t n=0;
    for (std::size_t i=0;i<bytes.size();++i) n=(n<<8U)|bytes[little?bytes.size()-1U-i:i];
    return n;
}
// Bind one seekable stream with an independently checked logical byte extent.
class Reader {
    std::ifstream in_;
    std::uint64_t size_{};
    bool little_{};
    Layout layout_=Layout::Big;
public:
    // Open the file once; byte order and first IFD are checked by the caller.
    explicit Reader(const std::filesystem::path& path):in_(path,std::ios::binary|std::ios::ate) {
        if (!in_) throw std::runtime_error("Cannot open BigTIFF input");
        const auto end=in_.tellg();
        if (end<8 || static_cast<std::uint64_t>(end)>file_limit) throw std::length_error("BigTIFF file extent outside budget");
        size_=static_cast<std::uint64_t>(end);
        std::array<unsigned char,2> order{};read(0,order);
        if (order==std::array<unsigned char,2>{'I','I'}) little_=true;
        else if (order!=std::array<unsigned char,2>{'M','M'}) throw std::invalid_argument("Invalid TIFF byte order");
        const auto magic=get(2,2);
        if (magic==42U) {
            layout_=Layout::Classic;
            if (size_>classic_file_limit) throw std::length_error("Classic TIFF exceeds 32-bit file budget");
        } else if (magic!=43U || size_<16U || get(4,2)!=8U || get(6,2)!=0U)
            throw std::invalid_argument("Unsupported TIFF header");
    }
    // Return the observed file extent, not a second path lookup.
    [[nodiscard]] std::uint64_t size() const noexcept {return size_;}
    // Return the encoded endian convention.
    [[nodiscard]] bool little() const noexcept {return little_;}
    // Return the size of the inline value or external offset field.
    [[nodiscard]] unsigned field_width() const noexcept {return layout_==Layout::Big?8U:4U;}
    // Read exactly a checked byte interval into caller-owned storage.
    void read(std::uint64_t at,std::span<unsigned char> bytes) {
        range(at,bytes.size(),size_);
        if (bytes.empty()) return;
        in_.seekg(static_cast<std::streamoff>(at));
        if (!in_.read(reinterpret_cast<char*>(bytes.data()),static_cast<std::streamsize>(bytes.size())))
            throw std::runtime_error("BigTIFF read failed");
    }
    // Read a fixed-width integer field.
    [[nodiscard]] std::uint64_t get(std::uint64_t at,unsigned length) {
        std::array<unsigned char,8> bytes{};auto field=std::span<unsigned char>(bytes).first(length);
        read(at,field);return number(field,little_);
    }
};
// Store a BigTIFF tag and the exact inline bytes or external offset field.
struct Entry {unsigned tag{},type{};std::uint64_t count{},at{},bytes{};std::array<unsigned char,8> value{};};
// Describe a checked metadata or image interval; exact image aliases are allowed.
struct Interval {std::uint64_t begin{},end{};bool image{};};
// Return the encoded width of a standard TIFF or BigTIFF field type.
[[nodiscard]] inline unsigned type_width(unsigned type) noexcept {
    switch (type) {
    case 1:case 2:case 6:case 7:return 1;
    case 3:case 8:return 2;
    case 4:case 9:case 11:case 13:return 4;
    case 5:case 10:case 12:case 16:case 17:case 18:return 8;
    default:return 0;
    }
}
// Parse one sorted IFD, excluding image pyramids, additional pages and sub-IFDs.
[[nodiscard]] inline std::vector<Entry> directory(Reader& reader,std::vector<Interval>& ranges) {
    const auto width=reader.field_width();const bool wide=width==8U;
    const unsigned header=wide?16U:8U,count_width=wide?8U:2U,entry_width=wide?20U:12U;
    const auto offset=reader.get(wide?8U:4U,width);
    if (offset<header) throw std::invalid_argument("Invalid TIFF directory offset");
    const auto count=reader.get(offset,count_width);
    if (!count || count>4096) throw std::length_error("TIFF directory count outside budget");
    const auto extent=count_width+entry_width*count+width;
    range(offset,extent,reader.size());ranges.push_back({0,header,false});ranges.push_back({offset,offset+extent,false});
    if (reader.get(offset+count_width+entry_width*count,width)!=0) throw std::invalid_argument("TIFF multipage input unsupported");
    std::vector<Entry> entries;entries.reserve(static_cast<std::size_t>(count));
    for (std::uint64_t i=0;i<count;++i) {
        std::array<unsigned char,20> data{};reader.read(offset+count_width+i*entry_width,std::span<unsigned char>(data).first(entry_width));
        const auto bytes=std::span<const unsigned char>(data);Entry e;
        e.tag=static_cast<unsigned>(number(bytes.first(2),reader.little()));e.type=static_cast<unsigned>(number(bytes.subspan(2,2),reader.little()));
        e.count=number(bytes.subspan(4,width),reader.little());std::copy_n(data.data()+4U+width,width,e.value.data());
        if (!e.tag || (!entries.empty() && e.tag<=entries.back().tag)) throw std::invalid_argument("Unsorted or duplicate TIFF tag");
        const auto unit=type_width(e.type);
        if (!unit || (!wide && e.type>=16U) || !e.count || e.count>reader.size()/unit) throw std::invalid_argument("Invalid TIFF tag type or count");
        e.bytes=e.count*unit;
        if (e.bytes>width) {
            e.at=number(std::span<const unsigned char>(e.value).first(width),reader.little());
            range(e.at,e.bytes,reader.size());ranges.push_back({e.at,e.at+e.bytes,false});
        }
        entries.push_back(e);
    }
    return entries;
}
// Find an optional tag in the strictly ordered directory.
[[nodiscard]] inline const Entry* find(const std::vector<Entry>& entries,unsigned tag) noexcept {
    // Compare the stored tag code with the requested identifier.
    const auto it=std::lower_bound(entries.begin(),entries.end(),tag,[](const Entry& e,unsigned value){return e.tag<value;});
    return it!=entries.end()&&it->tag==tag?&*it:nullptr;
}
// Copy the complete inline/external value after an explicit allocation bound.
[[nodiscard]] inline std::vector<unsigned char> payload(Reader& reader,const Entry& entry,std::size_t limit) {
    if (entry.bytes>limit) throw std::length_error("BigTIFF tag payload exceeds budget");
    std::vector<unsigned char> bytes(static_cast<std::size_t>(entry.bytes));
    if (entry.bytes<=reader.field_width()) std::copy_n(entry.value.data(),bytes.size(),bytes.data());
    else reader.read(entry.at,bytes);
    return bytes;
}
// Decode only unsigned integer fields with an expected, bounded cardinality.
[[nodiscard]] inline std::vector<std::uint64_t> integers(Reader& reader,const Entry* entry,std::size_t count,bool wide=false) {
    if (!entry || entry->count!=count || (entry->type!=3 && entry->type!=4 && (!wide || entry->type!=16)))
        throw std::invalid_argument("Missing or incompatible BigTIFF integer tag");
    if (count>block_limit) throw std::length_error("BigTIFF block table exceeds budget");
    const auto width=type_width(entry->type);const auto bytes=payload(reader,*entry,count*8U);
    std::vector<std::uint64_t> result(count);
    for (std::size_t i=0;i<count;++i) result[i]=number(std::span<const unsigned char>(bytes).subspan(i*width,width),reader.little());
    return result;
}
// Read a single unsigned tag, using a defined default only when absent.
[[nodiscard]] inline std::uint64_t scalar(Reader& reader,const std::vector<Entry>& entries,unsigned tag,std::uint64_t fallback=0) {
    const auto e=find(entries,tag);return e?integers(reader,e,1).front():fallback;
}
// Require the opaque ICC profile to have an RGB header and consistent byte length.
inline void validate_profile(std::span<const unsigned char> icc) {
    if (icc.empty()) return;
    if (icc.size()<132 || icc.size()>profile_limit || number(icc.first(4),false)!=icc.size() ||
        !std::equal(icc.begin()+16,icc.begin()+20,"RGB ") || !std::equal(icc.begin()+36,icc.begin()+40,"acsp"))
        throw std::invalid_argument("Unsupported or invalid RGB ICC header");
}
// Validate the exact sample layout; no implicit orientation, predictor or color conversion.
[[nodiscard]] inline unsigned validate_layout(Reader& reader,const std::vector<Entry>& entries) {
    const auto channels=scalar(reader,entries,277);
    if ((channels!=3 && channels!=4) || scalar(reader,entries,262)!=2 || scalar(reader,entries,259,1)!=1 ||
        scalar(reader,entries,284,1)!=1 || scalar(reader,entries,274,1)!=1 || scalar(reader,entries,266,1)!=1 ||
        scalar(reader,entries,317,1)!=1 || scalar(reader,entries,254,0)!=0 || scalar(reader,entries,255,1)!=1)
        throw std::invalid_argument("BigTIFF requires uncompressed top-left chunky RGB16/RGBA16");
    const auto bits=integers(reader,find(entries,258),static_cast<std::size_t>(channels));
    for (auto value:bits) if (value!=16) throw std::invalid_argument("BigTIFF requires sixteen-bit samples");
    if (const auto sample=find(entries,339)) for (auto value:integers(reader,sample,static_cast<std::size_t>(channels)))
        if (value!=1) throw std::invalid_argument("BigTIFF requires unsigned integer samples");
    const auto extra=find(entries,338);
    if ((channels==4 && integers(reader,extra,1).front()!=2) || (channels==3 && extra))
        throw std::invalid_argument("BigTIFF requires explicit unassociated alpha or RGB without extras");
    for (unsigned tag:{301U,318U,319U,320U,330U,32997U,32998U,532U}) if (find(entries,tag))
        throw std::invalid_argument("Unsupported BigTIFF color transform, sub-IFD or volume metadata");
    return static_cast<unsigned>(channels);
}
// Store one uncompressed block's file location and logical row-major identifier.
struct Block {std::uint64_t offset{},bytes{};std::size_t id{};};
// Check every interval for bounds and forbid partial aliasing or image/metadata overlap.
inline void validate_ranges(std::vector<Interval>& ranges) {
    // Sort equal starts by the complete extent and class before comparison.
    std::sort(ranges.begin(),ranges.end(),[](Interval a,Interval b){return a.begin!=b.begin?a.begin<b.begin:a.end!=b.end?a.end<b.end:a.image<b.image;});
    for (std::size_t i=1;i<ranges.size();++i) {
        const auto& a=ranges[i-1];const auto& b=ranges[i];
        if (b.begin<a.end && (a.begin!=b.begin || a.end!=b.end || a.image!=b.image))
            throw std::invalid_argument("Overlapping BigTIFF ranges");
    }
}
// Convert explicit uint16 file codes to straight RGBA without interpreting profiles.
[[nodiscard]] inline Pixel pixel(std::span<const unsigned char> bytes,unsigned channels,bool little) noexcept {
    // Decode one validated two-byte component.
    const auto code=[&](unsigned c){return static_cast<std::uint16_t>(number(bytes.subspan(c*2U,2U),little));};
    return {code(0),code(1),code(2),channels==4?code(3):std::uint16_t{65535}};
}
// Copy a decoded external tile into intersecting internal tiles; zero areas remain virtual.
inline void place(Image& image,std::span<const Pixel> source,int stride,Rect area,std::stop_token stop) {
    Tile tile(tile_count);
    for (int ty=area.y/tile_size;ty<=(area.y+area.h-1)/tile_size;++ty)
        for (int tx=area.x/tile_size;tx<=(area.x+area.w-1)/tile_size;++tx) {
            cancel(stop);const int x0=std::max(area.x,tx*tile_size),x1=std::min(area.x+area.w,(tx+1)*tile_size);
            const int y0=std::max(area.y,ty*tile_size),y1=std::min(area.y+area.h,(ty+1)*tile_size);bool occupied=false;
            for (int y=y0;y<y1&&!occupied;++y) for (int x=x0;x<x1;++x)
                if (source[static_cast<std::size_t>(y-area.y)*static_cast<unsigned>(stride)+static_cast<unsigned>(x-area.x)]!=Pixel{}) {occupied=true;break;}
            if (!occupied) continue;
            image.read_tile(tx,ty,tile);
            for (int y=y0;y<y1;++y) std::copy_n(source.data()+static_cast<std::size_t>(y-area.y)*static_cast<unsigned>(stride)+static_cast<unsigned>(x0-area.x),
                x1-x0,tile.data()+static_cast<std::size_t>(y-ty*tile_size)*tile_size+static_cast<unsigned>(x0-tx*tile_size));
            image.write_tile(tx,ty,tile);
        }
}
// Decode each distinct physical tiled block once, including a shared virtual-zero block.
inline void read_tiles(Reader& reader,Image& image,std::vector<Block>& blocks,int tw,int th,unsigned channels,std::stop_token stop) {
    // Sort references by physical location, allowing exact repeated offsets.
    std::sort(blocks.begin(),blocks.end(),[](Block a,Block b){return a.offset!=b.offset?a.offset<b.offset:a.id<b.id;});
    const auto stride=channels*2U;const auto pixels=static_cast<std::size_t>(tw)*static_cast<unsigned>(th);
    std::vector<unsigned char> raw(pixels*stride);std::vector<Pixel> decoded(pixels);
    const int columns=(image.width()+tw-1)/tw;
    for (std::size_t i=0;i<blocks.size();) {
        cancel(stop);const auto offset=blocks[i].offset;std::size_t last=i+1;
        while (last<blocks.size()&&blocks[last].offset==offset) ++last;
        reader.read(offset,raw);bool occupied=false;
        for (std::size_t p=0;p<pixels;++p) {
            decoded[p]=pixel(std::span<const unsigned char>(raw).subspan(p*stride,stride),channels,reader.little());
            occupied|=decoded[p]!=Pixel{};
        }
        if (occupied) for (std::size_t j=i;j<last;++j) {
            const auto id=blocks[j].id;const int x=static_cast<int>(id%static_cast<unsigned>(columns))*tw,y=static_cast<int>(id/static_cast<unsigned>(columns))*th;
            place(image,decoded,tw,{x,y,std::min(tw,image.width()-x),std::min(th,image.height()-y)},stop);
        }
        i=last;
    }
}
// Stream arbitrary uncompressed strip heights using one internal tile and one row segment.
inline void read_strips(Reader& reader,Image& image,const std::vector<Block>& blocks,std::uint64_t rows_per_strip,
    unsigned channels,std::stop_token stop) {
    const auto stride=channels*2U;Tile tile(tile_count);std::array<unsigned char,tile_size*8U> raw{};
    for (int ty=0;ty<image.rows();++ty) for (int tx=0;tx<image.columns();++tx) {
        cancel(stop);std::fill(tile.begin(),tile.end(),Pixel{});bool occupied=false;
        const int x0=tx*tile_size,y0=ty*tile_size,w=std::min(tile_size,image.width()-x0),h=std::min(tile_size,image.height()-y0);
        for (int y=0;y<h;++y) {
            cancel(stop);const auto row=static_cast<std::uint64_t>(y0+y),id=row/rows_per_strip,local=row%rows_per_strip;
            const auto at=blocks[static_cast<std::size_t>(id)].offset+(local*static_cast<unsigned>(image.width())+static_cast<unsigned>(x0))*stride;
            reader.read(at,std::span<unsigned char>(raw).first(static_cast<std::size_t>(w)*stride));
            for (int x=0;x<w;++x) {
                const auto p=pixel(std::span<const unsigned char>(raw).subspan(static_cast<std::size_t>(x)*stride,stride),channels,reader.little());
                tile[static_cast<std::size_t>(y)*tile_size+static_cast<unsigned>(x)]=p;occupied|=p!=Pixel{};
            }
        }
        if (occupied) image.write_tile(tx,ty,tile);
    }
}
// Write an explicitly sized little-endian unsigned integer.
inline void put(std::ostream& out,std::uint64_t value,unsigned width) {
    std::array<char,8> bytes{};for (unsigned i=0;i<width;++i) bytes[i]=static_cast<char>(value>>(i*8U)&255U);
    if (!out.write(bytes.data(),static_cast<std::streamsize>(width))) throw std::runtime_error("BigTIFF write failed");
}
// Write one sorted directory entry, using the supplied inline bytes or offset.
inline void entry(std::ostream& out,unsigned tag,unsigned type,std::uint64_t count,std::uint64_t value,unsigned width=8U) {
    if (width==4U && (count>classic_file_limit || value>classic_file_limit)) throw std::length_error("Classic TIFF field overflow");
    put(out,tag,2);put(out,type,2);put(out,count,width);put(out,value,width);
}
// Round an already bounded file offset to the next eight-byte boundary.
[[nodiscard]] inline std::uint64_t aligned(std::uint64_t n) noexcept {return (n+7U)&~std::uint64_t{7U};}
// Write one full padded RGBA16 tile in explicit little-endian channel order.
inline void write_tile(std::ostream& out,const Tile& tile,int w,int h,std::stop_token stop) {
    std::array<char,tile_size*8U> row{};
    for (int y=0;y<tile_size;++y) {
        cancel(stop);std::fill(row.begin(),row.end(),0);
        if (y<h) for (int x=0;x<w;++x) {
            const auto p=tile[static_cast<std::size_t>(y)*tile_size+static_cast<unsigned>(x)];
            const std::array<std::uint16_t,4> codes{p.r,p.g,p.b,p.a};
            for (unsigned c=0;c<4;++c) {
                const auto at=static_cast<std::size_t>(x)*8U+c*2U;
                row[at]=static_cast<char>(codes[c]&255U);row[at+1]=static_cast<char>(codes[c]>>8U);
            }
        }
        if (!out.write(row.data(),static_cast<std::streamsize>(row.size()))) throw std::runtime_error("BigTIFF tile write failed");
    }
}
// Reserve a unique staging directory, with automatic cleanup on every exit path.
class Staging {
    std::filesystem::path directory_;
public:
    // Reserve inside the destination parent, on the same filesystem.
    explicit Staging(const std::filesystem::path& target) {
        const auto parent=target.has_parent_path()?target.parent_path():std::filesystem::path(".");std::random_device random;
        for (unsigned i=0;i<64;++i) {
            auto path=parent/(".bps-bigtiff-"+std::to_string(random())+"-"+std::to_string(random())+"-"+std::to_string(i));
            std::error_code ec;if (std::filesystem::create_directory(path,ec)) {directory_=std::move(path);return;}
            if (ec && ec!=std::errc::file_exists) throw std::filesystem::filesystem_error("Cannot reserve BigTIFF staging",path,ec);
        }
        throw std::runtime_error("Cannot reserve BigTIFF staging directory");
    }
    // Remove only the reserved staging file and directory; never the destination.
    ~Staging() {std::error_code ec;std::filesystem::remove(directory_/"image.btf",ec);std::filesystem::remove(directory_,ec);}
    // The staging directory has one owner.
    Staging(const Staging&)=delete;
    // Ownership cannot be reassigned.
    Staging& operator=(const Staging&)=delete;
    // Return the private staging filename.
    [[nodiscard]] std::filesystem::path path() const {return directory_/"image.btf";}
};
} // namespace detail

// Decode a bounded single-page uncompressed RGB16/RGBA16 classic TIFF or BigTIFF (II or MM).
// Preserve an opaque RGB ICC profile; no orientation or color-space conversion.
[[nodiscard]] inline Raster read(const std::filesystem::path& path,std::stop_token stop={},std::size_t cache_mib=128) {
    using namespace detail;cancel(stop);Reader reader(path);std::vector<Interval> ranges;
    const auto entries=directory(reader,ranges);const auto channels=validate_layout(reader,entries);
    const auto w=scalar(reader,entries,256),h=scalar(reader,entries,257);
    if (!w || !h || w>max_dimension || h>max_dimension) throw std::invalid_argument("BigTIFF dimensions outside canvas limits");
    const bool tiled=find(entries,322)||find(entries,323)||find(entries,324)||find(entries,325);
    std::uint64_t tw=0,th=0,rows=0,count=0;
    if (tiled) {
        if (find(entries,273)||find(entries,278)||find(entries,279)) throw std::invalid_argument("Mixed tiled/strip BigTIFF unsupported");
        tw=scalar(reader,entries,322);th=scalar(reader,entries,323);
        if (!tw || !th || tw>1024 || th>1024 || tw%16U || th%16U) throw std::invalid_argument("BigTIFF tile dimensions outside supported 16..1024 multiples of 16");
        count=((w+tw-1U)/tw)*((h+th-1U)/th);
    } else {rows=scalar(reader,entries,278,0xffffffffU);if (!rows) throw std::invalid_argument("Invalid BigTIFF strip height");count=(h+rows-1U)/rows;}
    if (!count || count>block_limit) throw std::length_error("BigTIFF block count outside budget");
    const auto offsets=integers(reader,find(entries,tiled?324:273),static_cast<std::size_t>(count),true);
    const auto counts=integers(reader,find(entries,tiled?325:279),static_cast<std::size_t>(count),true);
    std::vector<Block> blocks;blocks.reserve(static_cast<std::size_t>(count));ranges.reserve(ranges.size()+static_cast<std::size_t>(count));
    for (std::size_t i=0;i<count;++i) {
        cancel(stop);const auto expected=tiled?tw*th*channels*2U:w*std::min(rows,h-static_cast<std::uint64_t>(i)*rows)*channels*2U;
        if (counts[i]!=expected) throw std::invalid_argument("Unexpected uncompressed BigTIFF block byte count");
        range(offsets[i],counts[i],reader.size());ranges.push_back({offsets[i],offsets[i]+counts[i],true});blocks.push_back({offsets[i],counts[i],i});
    }
    validate_ranges(ranges);Raster result;
    if (const auto icc=find(entries,34675)) {
        if (icc->type!=7) throw std::invalid_argument("Invalid BigTIFF ICC field type");
        result.icc=payload(reader,*icc,profile_limit);validate_profile(result.icc);
    }
    result.image=std::make_unique<Image>(static_cast<int>(w),static_cast<int>(h),cache_mib);
    if (tiled) read_tiles(reader,*result.image,blocks,static_cast<int>(tw),static_cast<int>(th),channels,stop);
    else read_strips(reader,*result.image,blocks,rows,channels,stop);
    cancel(stop);return result;
}
// Encode a lossless straight RGBA16, single-page tiled BigTIFF in little endian.
// A shared physical all-zero tile represents absent internal tiles. Caller
// quiesces source writes and cache changes. Publication never replaces a path.
inline void write(const Image& image,const std::filesystem::path& target,std::span<const unsigned char> icc={},std::stop_token stop={}) {
    using namespace detail;cancel(stop);validate_profile(icc);
    // Fail early for occupied paths; the final hard link also rejects races.
    if (std::filesystem::symlink_status(target).type()!=std::filesystem::file_type::not_found)
        throw std::filesystem::filesystem_error("BigTIFF destination exists",target,std::make_error_code(std::errc::file_exists));
    Staging stage(target);
    constexpr std::uint64_t tile_bytes=tile_count*8ULL;
    const auto total=static_cast<std::uint64_t>(image.columns())*static_cast<unsigned>(image.rows());
    const auto ids=image.stored_tiles();const bool sparse=ids.size()<total;
    const std::uint64_t tags=18U+(!icc.empty()?1U:0U),ifd_end=16U+16U+tags*20U;
    const auto offsets_at=aligned(ifd_end),counts_at=offsets_at+(total>1?total*8U:0U),profile_at=counts_at+(total>1?total*8U:0U);
    const auto first=aligned(profile_at+(icc.size()>8?icc.size():0U));
    std::vector<std::uint64_t> offsets(static_cast<std::size_t>(total),first);
    auto cursor=first+(sparse?tile_bytes:0U);
    for (auto id:ids) {cancel(stop);offsets[static_cast<std::size_t>(id)]=cursor;cursor+=tile_bytes;}
    if (cursor>file_limit) throw std::length_error("BigTIFF output exceeds file budget");
    std::ofstream out(stage.path(),std::ios::binary|std::ios::trunc);if (!out) throw std::runtime_error("Cannot create BigTIFF staging file");
    put(out,0x4949U,2);put(out,43,2);put(out,8,2);put(out,0,2);put(out,16,8);put(out,tags,8);
    entry(out,254,4,1,0);entry(out,256,4,1,static_cast<unsigned>(image.width()));entry(out,257,4,1,static_cast<unsigned>(image.height()));
    entry(out,258,3,4,0x0010001000100010ULL);entry(out,259,3,1,1);entry(out,262,3,1,2);entry(out,274,3,1,1);entry(out,277,3,1,4);
    entry(out,282,5,1,0x0000000100000001ULL);entry(out,283,5,1,0x0000000100000001ULL);entry(out,284,3,1,1);entry(out,296,3,1,1);
    entry(out,322,4,1,tile_size);entry(out,323,4,1,tile_size);entry(out,324,16,total,total==1?offsets.front():offsets_at);
    entry(out,325,16,total,total==1?tile_bytes:counts_at);entry(out,338,3,1,2);entry(out,339,3,4,0x0001000100010001ULL);
    if (!icc.empty()) entry(out,34675,7,icc.size(),profile_at);
    put(out,0,8);for (auto p=ifd_end;p<offsets_at;++p) put(out,0,1);
    if (total>1) {for (auto offset:offsets) put(out,offset,8);for (std::uint64_t i=0;i<total;++i) put(out,tile_bytes,8);}
    if (!icc.empty() && !out.write(reinterpret_cast<const char*>(icc.data()),static_cast<std::streamsize>(icc.size()))) throw std::runtime_error("BigTIFF ICC write failed");
    for (auto p=profile_at+icc.size();p<first;++p) put(out,0,1);
    Tile tile(tile_count);
    if (sparse) write_tile(out,tile,tile_size,tile_size,stop);
    for (auto id:ids) {
        cancel(stop);const int tx=static_cast<int>(id%static_cast<unsigned>(image.columns())),ty=static_cast<int>(id/static_cast<unsigned>(image.columns()));
        image.read_tile(tx,ty,tile);write_tile(out,tile,std::min(tile_size,image.width()-tx*tile_size),std::min(tile_size,image.height()-ty*tile_size),stop);
    }
    const auto size=out.tellp();if (size<0 || static_cast<std::uint64_t>(size)!=cursor) throw std::runtime_error("BigTIFF output extent mismatch");
    out.close();if (!out) throw std::runtime_error("BigTIFF flush failed");cancel(stop);
    std::filesystem::create_hard_link(stage.path(),target);
}
// Write a classic TIFF with checked 32-bit offsets and the same sparse tile representation.
// A file that needs larger offsets must use the existing BigTIFF writer instead.
inline void write_classic(const Image& image,const std::filesystem::path& target,std::span<const unsigned char> icc={},std::stop_token stop={}) {
    using namespace detail;cancel(stop);validate_profile(icc);
    if (std::filesystem::symlink_status(target).type()!=std::filesystem::file_type::not_found)
        throw std::filesystem::filesystem_error("TIFF destination exists",target,std::make_error_code(std::errc::file_exists));
    constexpr std::uint64_t tile_bytes=tile_count*8ULL;
    const auto total=static_cast<std::uint64_t>(image.columns())*static_cast<unsigned>(image.rows());
    const auto ids=image.stored_tiles();const bool sparse=ids.size()<total;
    const std::uint64_t tags=18U+(!icc.empty()?1U:0U),ifd_end=8U+2U+tags*12U+4U;
    const auto bits_at=aligned(ifd_end),sample_at=bits_at+8U,x_at=sample_at+8U,y_at=x_at+8U;
    const auto offsets_at=y_at+8U,counts_at=offsets_at+(total>1U?total*4U:0U);
    const auto profile_at=counts_at+(total>1U?total*4U:0U),first=aligned(profile_at+icc.size());
    const auto physical=static_cast<std::uint64_t>(ids.size())+(sparse?1U:0U);
    if (first>classic_file_limit || physical>(classic_file_limit-first)/tile_bytes)
        throw std::length_error("Classic TIFF output exceeds 32-bit offsets; choose BigTIFF");
    std::vector<std::uint64_t> offsets(static_cast<std::size_t>(total),first);
    auto cursor=first+(sparse?tile_bytes:0U);
    for (const auto id:ids) {cancel(stop);offsets[static_cast<std::size_t>(id)]=cursor;cursor+=tile_bytes;}
    Staging stage(target);
    std::ofstream out(stage.path(),std::ios::binary|std::ios::trunc);if (!out) throw std::runtime_error("Cannot create TIFF staging file");
    put(out,0x4949U,2);put(out,42,2);put(out,8,4);put(out,tags,2);
    // All external fields, including four SHORT values and RATIONALs, use explicit offsets.
    const auto field=[&](unsigned tag,unsigned type,std::uint64_t count,std::uint64_t value) {entry(out,tag,type,count,value,4U);};
    field(254,4,1,0);field(256,4,1,static_cast<unsigned>(image.width()));field(257,4,1,static_cast<unsigned>(image.height()));
    field(258,3,4,bits_at);field(259,3,1,1);field(262,3,1,2);field(274,3,1,1);field(277,3,1,4);
    field(282,5,1,x_at);field(283,5,1,y_at);field(284,3,1,1);field(296,3,1,1);
    field(322,4,1,tile_size);field(323,4,1,tile_size);field(324,4,total,total==1U?offsets.front():offsets_at);
    field(325,4,total,total==1U?tile_bytes:counts_at);field(338,3,1,2);field(339,3,4,sample_at);
    if (!icc.empty()) field(34675,7,icc.size(),profile_at);
    put(out,0,4);for (auto pos=ifd_end;pos<bits_at;++pos) put(out,0,1);
    for (unsigned c=0;c<4U;++c) put(out,16,2);
    for (unsigned c=0;c<4U;++c) put(out,1,2);
    for (unsigned c=0;c<4U;++c) put(out,1,4);
    if (total>1U) {for (const auto offset:offsets) put(out,offset,4);for (std::uint64_t i=0;i<total;++i) put(out,tile_bytes,4);}
    if (!icc.empty() && !out.write(reinterpret_cast<const char*>(icc.data()),static_cast<std::streamsize>(icc.size()))) throw std::runtime_error("TIFF ICC write failed");
    for (auto pos=profile_at+icc.size();pos<first;++pos) put(out,0,1);
    Tile tile(tile_count);
    if (sparse) write_tile(out,tile,tile_size,tile_size,stop);
    for (const auto id:ids) {
        cancel(stop);const int tx=static_cast<int>(id%static_cast<unsigned>(image.columns())),ty=static_cast<int>(id/static_cast<unsigned>(image.columns()));
        image.read_tile(tx,ty,tile);write_tile(out,tile,std::min(tile_size,image.width()-tx*tile_size),std::min(tile_size,image.height()-ty*tile_size),stop);
    }
    const auto size=out.tellp();if (size<0 || static_cast<std::uint64_t>(size)!=cursor) throw std::runtime_error("TIFF output extent mismatch");
    out.close();if (!out) throw std::runtime_error("TIFF flush failed");cancel(stop);
    std::filesystem::create_hard_link(stage.path(),target);
}
// Select the actual native source codec; never use an 8-bit conversion fallback.
enum class SourceFormat { BigTiff, Bpsr };
// Convert one native raster to a new BigTIFF, retaining supported opaque ICC data.
inline void convert(const std::filesystem::path& source,const std::filesystem::path& target,
                    SourceFormat format,std::stop_token stop={},std::size_t cache_mib=128) {
    detail::cancel(stop);
    if (std::filesystem::symlink_status(target).type()!=std::filesystem::file_type::not_found)
        throw std::filesystem::filesystem_error("BigTIFF destination exists",target,std::make_error_code(std::errc::file_exists));
    switch (format) {
    case SourceFormat::BigTiff: {
        const auto raster=read(source,stop,cache_mib);write(*raster.image,target,raster.icc,stop);break;
    }
    case SourceFormat::Bpsr: {
        const auto image=read_native(source,stop,cache_mib);write(*image,target,{},stop);break;
    }
    default:throw std::invalid_argument("Unsupported native BigTIFF source format");
    }
}
} // namespace bps::bigtiff
