#include "document.hpp"
#include "object_style_bank.hpp"
#include "symbol_bank.hpp"
#include "project_encoding.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <istream>
#include <limits>
#include <memory>
#include <map>
#include <ostream>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace cs {
namespace {

// Optional outer envelope; empty drafts retain the existing file grammar.
constexpr std::array<unsigned char,8> editorial_signature{'C','E','R','A','D','O','C','T'};
constexpr std::array<unsigned char,8> metadata_signature{'C','E','R','A','D','O','C','S'};
// Revision G retains an explicit, canonically validated generator identity.
constexpr std::array<unsigned char, 8> pipe_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'I'};
// Revision P admits mixed contour lineage and captured angular vertex ownership.
// Revision R wraps only projects requiring shared mask tile references.
constexpr std::array<unsigned char,8> shared_mask_signature{'C','E','R','A','D','O','C','R'};
// Envelope stores logical canvas independently of the original project grammar.
constexpr std::array<unsigned char,8> canvas_signature{'C','E','R','A','D','O','C','Q'};
constexpr std::array<unsigned char, 8> extended_path_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'P'};
// Revision N permits reversed owner arcs while retaining original paint order.
constexpr std::array<unsigned char, 8> hidden_phase_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'O'};
constexpr std::array<unsigned char, 8> reverse_phase_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'N'};
// Revision M retains multiple ordered source runs for closed Knife fragments.
constexpr std::array<unsigned char, 8> closed_phase_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'M'};
// Revision L retains original sampled stroke phase for open Knife fragments.
constexpr std::array<unsigned char, 8> phase_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'L'};
// Revision K retains captured bitmap device profiles.
constexpr std::array<unsigned char, 8> device_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'K'};
constexpr std::array<unsigned char, 8> rich_path_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'J'};
constexpr std::array<unsigned char, 8> layout_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'H'};
constexpr std::array<unsigned char, 8> parametric_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'G'};
// Revision E retains grapheme-aligned character style spans.
constexpr std::array<unsigned char, 8> rich_text_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'E'};
constexpr std::array<unsigned char, 8> text_studio_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'F'};
// Revision D adds object-level clip, isolation, opacity and point-effect records.
constexpr std::array<unsigned char, 8> object_appearance_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'D'};
// Revision C adds optional bounded spatial parameters to each live stage.
constexpr std::array<unsigned char, 8> spatial_effect_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'C'};
// Hexadecimal revision B extends the layer record with an ordered live effect list.
constexpr std::array<unsigned char, 8> live_effect_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'B'};
// Hexadecimal revision A extends the V9 grammar with layer presentation records.
constexpr std::array<unsigned char, 8> layer_appearance_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', 'A'};
constexpr std::array<unsigned char, 8> bitmap_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', '9'};
constexpr std::array<unsigned char, 8> detail_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', '8'};
constexpr std::array<unsigned char, 8> appearance_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', '7'};
constexpr std::array<unsigned char, 8> vector_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', '6'};
constexpr std::array<unsigned char, 8> selection_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', '5'};
constexpr std::array<unsigned char, 8> signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', '4'};
constexpr std::array<unsigned char, 8> previous_signature{'C', 'E', 'R', 'A', 'D', 'O', 'C', '3'};
constexpr std::array<unsigned char, 8> legacy_signature{'P', 'F', '2', '0', 'D', 'O', 'C', '2'};
static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559, "CERADOC6 requires IEEE binary64");
constexpr std::uint64_t hash_basis = 14695981039346656037ULL;
constexpr std::uint64_t hash_prime = 1099511628211ULL;

// Write explicit little-endian values and calculate an accidental-corruption checksum.
class Writer {
public:
    explicit Writer(std::ostream& out) : out_(out) {}
    void bytes(const unsigned char* ptr, std::size_t n) {
        for (std::size_t i = 0; i < n; ++i) {
            hash_ = (hash_ ^ ptr[i]) * hash_prime;
        }
        out_.write(reinterpret_cast<const char*>(ptr), static_cast<std::streamsize>(n));
        if (!out_) throw std::runtime_error("Project write failed");
    }
    void u8(unsigned value) { one(static_cast<unsigned char>(value)); }
    void u16(unsigned value) { u8(value); u8(value >> 8U); }
    void u32(std::uint32_t value) { u16(value & 65535U); u16(value >> 16U); }
    // Encode binary64 in explicit little-endian order (not native object bytes).
    void real(double value) {const auto bits=std::bit_cast<std::uint64_t>(value);u32(static_cast<std::uint32_t>(bits));u32(static_cast<std::uint32_t>(bits>>32U));}
    void i32(int value) { u32(std::bit_cast<std::uint32_t>(static_cast<std::int32_t>(value))); }
    void text(const std::string& value) {
        u16(static_cast<unsigned>(value.size()));
        bytes(reinterpret_cast<const unsigned char*>(value.data()), value.size());
    }
    void finish() {
        const std::uint64_t checksum = hash_;
        for (unsigned i = 0; i < 8; ++i) one(static_cast<unsigned char>(checksum >> (8U * i)));
        out_.flush();
        if (!out_) throw std::runtime_error("Project flush failed");
    }
private:
    std::ostream& out_;
    std::uint64_t hash_ = hash_basis;
    void one(unsigned char value) {
        out_.put(static_cast<char>(value));
        if (!out_) throw std::runtime_error("Project write failed");
        hash_ = (hash_ ^ value) * hash_prime;
    }
};

// Consume bounded little-endian values and reject truncated or modified input.
class Reader {
public:
    explicit Reader(std::istream& in) : in_(in) {}
    void bytes(unsigned char* ptr, std::size_t n) {
        in_.read(reinterpret_cast<char*>(ptr), static_cast<std::streamsize>(n));
        if (!in_) throw std::runtime_error("Truncated project input");
        for (std::size_t i = 0; i < n; ++i) hash_ = (hash_ ^ ptr[i]) * hash_prime;
    }
    [[nodiscard]] unsigned u8() {
        unsigned char value{};
        bytes(&value, 1);
        return value;
    }
    [[nodiscard]] unsigned u16() { const unsigned a = u8(), b = u8(); return a | (b << 8U); }
    [[nodiscard]] std::uint32_t u32() { const auto a = u16(), b = u16(); return a | (b << 16U); }
    // Decode the explicitly versioned IEEE binary64 representation.
    [[nodiscard]] double real() {const std::uint64_t low=u32(),high=u32();return std::bit_cast<double>(low|(high<<32U));}
    [[nodiscard]] int i32() { return static_cast<int>(std::bit_cast<std::int32_t>(u32())); }
    [[nodiscard]] std::string text(std::size_t limit) {
        const auto size = u16();
        if (size > limit) throw std::runtime_error("Oversized metadata in project");
        std::string value(size, '\0');
        bytes(reinterpret_cast<unsigned char*>(value.data()), size);
        if (!valid_utf8(value)) throw std::runtime_error("Malformed UTF-8 in project");
        return value;
    }
    void finish() {
        const std::uint64_t expected = hash_;
        std::uint64_t stored = 0;
        for (unsigned i = 0; i < 8; ++i) {
            const int byte = in_.get();
            if (byte == std::char_traits<char>::eof()) throw std::runtime_error("Missing project checksum");
            stored |= static_cast<std::uint64_t>(static_cast<unsigned char>(byte)) << (8U * i);
        }
        if (stored != expected) throw std::runtime_error("Project checksum mismatch");
        if (in_.peek() != std::char_traits<char>::eof()) throw std::runtime_error("Unexpected trailing project data");
        if (in_.bad()) throw std::runtime_error("Project input error");
    }
private:
    std::istream& in_;
    std::uint64_t hash_ = hash_basis;
};

// Append a portable 32-bit color sample to a tile packet.
void append_pixel(std::vector<unsigned char>& result, Pixel pixel) {
    for (unsigned shift = 0; shift < 32; shift += 8)
        result.push_back(static_cast<unsigned char>(pixel >> shift));
}

// Get one portable color sample from a checked byte buffer.
[[nodiscard]] Pixel unpack_pixel(const unsigned char* ptr) noexcept {
    return static_cast<Pixel>(ptr[0]) | (static_cast<Pixel>(ptr[1]) << 8U) |
           (static_cast<Pixel>(ptr[2]) << 16U) | (static_cast<Pixel>(ptr[3]) << 24U);
}

// Encode equal adjacent samples in six-byte runs only if cheaper than raw data.
[[nodiscard]] std::pair<unsigned, std::vector<unsigned char>> encode_tile(const Tile& tile) {
    std::vector<unsigned char> compressed;
    compressed.reserve(tile_pixels / 4);
    for (std::size_t i = 0; i < tile_pixels;) {
        std::size_t n = 1;
        while (i + n < tile_pixels && n < 65535 && tile[i + n] == tile[i]) ++n;
        compressed.push_back(static_cast<unsigned char>(n));
        compressed.push_back(static_cast<unsigned char>(n >> 8U));
        append_pixel(compressed, tile[i]);
        i += n;
        if (compressed.size() >= sizeof(Tile)) break;
    }
    if (compressed.size() < sizeof(Tile)) return {1, std::move(compressed)};
    std::vector<unsigned char> raw;
    raw.reserve(sizeof(Tile));
    for (const Pixel pixel : tile) append_pixel(raw, pixel);
    return {0, std::move(raw)};
}

// Decode a checked raw/RLE tile into reusable caller-owned storage.
void decode_tile(unsigned method, const std::vector<unsigned char>& bytes, Tile& output) {
    output.fill(0);
    if (method == 0U) {
        if (bytes.size() != sizeof(Tile)) throw std::runtime_error("Incorrect raw tile length");
        for (std::size_t i = 0; i < tile_pixels; ++i) output[i] = unpack_pixel(bytes.data() + i * 4U);
    } else if (method == 1U) {
        if (bytes.empty() || bytes.size() % 6U != 0U) throw std::runtime_error("Invalid RLE tile length");
        std::size_t pixel = 0;
        for (std::size_t i = 0; i < bytes.size(); i += 6U) {
            const unsigned run = static_cast<unsigned>(bytes[i]) | (static_cast<unsigned>(bytes[i + 1]) << 8U);
            if (run == 0 || run > tile_pixels - pixel) throw std::runtime_error("Invalid RLE pixel run");
            std::fill_n(output.begin() + static_cast<std::ptrdiff_t>(pixel), run, unpack_pixel(bytes.data() + i + 2U));
            pixel += run;
        }
        if (pixel != tile_pixels) throw std::runtime_error("RLE pixel count mismatch");
    } else {
        throw std::runtime_error("Unsupported project tile coding");
    }
}

// Persist the normalized affine mapping and raw RGBA texture pixels explicitly.
void save_texture(Writer& out,const std::optional<TexturePattern>& pattern) {
    out.u8(pattern?1U:0U);if (!pattern) return;
    const auto m=pattern->transform;for (double v:{m.a,m.b,m.c,m.d,m.e,m.f}) out.real(v);
    out.u16(pattern->image->width());out.u16(pattern->image->height());
    for (const auto p:pattern->image->pixels()) out.u32(p);
}
// Read one bounded texture; aggregate payload limits precede allocation.
[[nodiscard]] std::optional<TexturePattern> load_texture(Reader& in,std::size_t& total) {
    const auto present=in.u8();if (present>1U) throw std::runtime_error("Invalid texture presence flag");
    if (!present) return std::nullopt;
    VectorAffine m{in.real(),in.real(),in.real(),in.real(),in.real(),in.real()};validate_affine(m);
    const auto w=in.u16(),h=in.u16();
    if (!w || !h || w>texture_side_limit || h>texture_side_limit) throw std::runtime_error("Texture dimension limit exceeded");
    const auto n=static_cast<std::size_t>(w)*h;
    if (n>texture_layer_limit-total) throw std::runtime_error("Layer texture budget exceeded");
    total+=n;std::vector<Pixel> pixels;pixels.reserve(n);
    for (std::size_t i=0;i<n;++i) pixels.push_back(in.u32());
    return TexturePattern{std::make_shared<const VectorTexture>(w,h,std::move(pixels)),m};
}
// Save bounded device channels independently of the reusable bitmap payload.
void save_bitmap_device(Writer& out,const BitmapDeviceProfile& profile) {
    profile.validate();
    out.u8((profile.tilt_x?1U:0U)|(profile.tilt_y?2U:0U)|(profile.velocity?4U:0U)|(profile.rotation?8U:0U)|(profile.incoming_angle?16U:0U));
    out.real(profile.opacity.minimum);out.real(profile.opacity.midpoint);out.real(profile.opacity.maximum);
    out.u16(static_cast<unsigned>(profile.knots.size()));
    for (const auto& k:profile.knots) {
        out.real(k.position);out.real(k.pressure);
        if (profile.tilt_x) out.real(k.tilt_x);
        if (profile.tilt_y) out.real(k.tilt_y);
        if (profile.velocity) out.real(k.velocity);
        if (profile.rotation) out.real(k.rotation);
    }
}
// Check the shared knot budget before allocation and validate the complete profile.
[[nodiscard]] std::shared_ptr<const BitmapDeviceProfile> load_bitmap_device(Reader& in,std::size_t& samples,bool extended_path) {
    BitmapDeviceProfile profile;const auto flags=in.u8();
    if (flags>(extended_path?31U:15U)) throw std::runtime_error("Invalid bitmap device flags");
    profile.tilt_x=(flags&1U)!=0;profile.tilt_y=(flags&2U)!=0;profile.velocity=(flags&4U)!=0;profile.rotation=(flags&8U)!=0;profile.incoming_angle=(flags&16U)!=0;
    profile.opacity={in.real(),in.real(),in.real()};profile.opacity.validate();
    const auto n=in.u16();
    if (n<2U || n>bitmap_device_knot_limit || n>1'048'576U-samples) throw std::runtime_error("Bitmap device knot budget exceeded");
    samples+=n;profile.knots.reserve(n);
    for (unsigned i=0;i<n;++i) {
        BitmapDeviceKnot k;k.position=in.real();k.pressure=in.real();
        if (profile.tilt_x) k.tilt_x=in.real();
        if (profile.tilt_y) k.tilt_y=in.real();
        if (profile.velocity) k.velocity=in.real();
        if (profile.rotation) k.rotation=in.real();
        profile.knots.push_back(k);
    }
    profile.validate();return std::make_shared<const BitmapDeviceProfile>(std::move(profile));
}
// Save one immutable Knife run; omit snapshots superseded by a style edit.
void save_stroke_run(Writer& out,const Graphic& g,const StrokeLineage* p) {
    out.real(p->total);out.u32(static_cast<std::uint32_t>(p->points.size()));
    for (const auto& k:p->points) {out.real(k.point.x);out.real(k.point.y);out.real(k.arc);}
    out.u32(static_cast<std::uint32_t>(p->map.size()));
    for (const auto& k:p->map) {out.real(k.local);out.real(k.source);}
    out.u16(static_cast<unsigned>(p->prior.size()));
    for (const auto& c:p->prior) {out.real(c.length);out.u8(c.closed?1U:0U);}
    const bool width=p->original_width(g.width_profile),device=g.bitmap_brush && p->original_device(g.bitmap_brush->device);
    out.u8(width?1U:0U);
    if (width) {
        out.u8(static_cast<unsigned>(p->source_width->size()));
        for (const auto& k:*p->source_width) {out.u16(k.position);out.real(k.factor);}
    }
    out.u8(device?1U:0U);if (device) save_bitmap_device(out,*p->source_device);
}
// Encode the existing open grammar unchanged, or a revision-M run list.
void save_stroke_lineage(Writer& out,const Graphic& g,unsigned phase_grammar) {
    const auto* p=g.geometry?g.geometry->stroke_lineage().get():nullptr;
    if (!p) {out.u8(0U);return;}
    if (p->runs.empty()) {out.u8(1U);save_stroke_run(out,g,p);return;}
    if (phase_grammar<2U) throw std::invalid_argument("Closed Knife lineage requires revision M");
    if (!g.geometry->all_closed() && phase_grammar<5U) throw std::invalid_argument("Mixed lineage requires revision P");
    out.u8(2U);out.u16(static_cast<unsigned>(p->runs.size()));
    for (const auto& run:p->runs) {
        if (run.reversed_local() && phase_grammar<3U) throw std::invalid_argument("Reversed Knife lineage requires revision N");
        if (run.hidden && phase_grammar<4U) throw std::invalid_argument("Suppressed Knife bridge requires revision O");
        out.u16(static_cast<unsigned>(run.contour));
        if (phase_grammar>=4U) out.u8(run.hidden?1U:0U);
        save_stroke_run(out,g,&run);
    }
}
// Check both local and aggregate replay budgets before allocating wire payloads.
[[nodiscard]] StrokeLineage load_stroke_run(Reader& in,Graphic& g,std::size_t& samples,bool extended_path) {
    StrokeLineage p;p.total=in.real();
    // Charge every independently stored logical record to the layer sample budget.
    const auto charge=[&](std::size_t n,std::size_t limit) {
        if (n>limit || n>1'048'576U-samples) throw std::runtime_error("Knife lineage sample budget exceeded");
        samples+=n;
    };
    const auto points=in.u32();if (points<2U) throw std::runtime_error("Invalid Knife source point count");
    charge(points,vector_sample_limit);p.points.reserve(points);
    for (std::uint32_t i=0;i<points;++i) p.points.push_back({{in.real(),in.real()},in.real()});
    const auto knots=in.u32();if (knots<2U) throw std::runtime_error("Invalid Knife phase knot count");
    charge(knots,vector_sample_limit);p.map.reserve(knots);
    for (std::uint32_t i=0;i<knots;++i) p.map.push_back({in.real(),in.real()});
    const auto prior=in.u16();charge(prior,vector_contour_limit-1U);p.prior.reserve(prior);
    for (unsigned i=0;i<prior;++i) {
        const double length=in.real();const auto closed=in.u8();if (closed>1U) throw std::runtime_error("Invalid Knife source closure flag");
        p.prior.push_back({length,closed!=0});
    }
    const auto width=in.u8();if (width>1U) throw std::runtime_error("Invalid Knife width snapshot flag");
    if (width) {
        const auto count=in.u8();charge(count,width_stop_limit);charge(g.width_profile.size(),width_stop_limit);
        p.source_width.emplace();p.source_width->reserve(count);p.local_width=g.width_profile;
        for (unsigned i=0;i<count;++i) p.source_width->push_back({static_cast<std::uint16_t>(in.u16()),in.real()});
    }
    const auto device=in.u8();if (device>1U) throw std::runtime_error("Invalid Knife device snapshot flag");
    if (device) {
        if (!g.bitmap_brush || !g.bitmap_brush->device) throw std::runtime_error("Missing local Knife device profile");
        p.source_device=load_bitmap_device(in,samples,extended_path);p.local_device=g.bitmap_brush->device;
        charge(p.local_device->knots.size(),bitmap_device_knot_limit);
    }
    if (!extended_path && p.points[1].arc==p.first()) throw std::runtime_error("Extended angular chord requires revision P");
    return p;
}
// Decode a nonrecursive provenance record and validate its complete owner partition.
void load_stroke_lineage(Reader& in,Graphic& g,std::size_t& samples,unsigned phase_grammar) {
    const auto present=in.u8();if (present>2U || present>phase_grammar) throw std::runtime_error("Invalid Knife lineage presence flag");
    if (!present) return;
    if (!g.geometry || g.typography || (present==1U && (g.filled || g.geometry->all_closed()))) throw std::runtime_error("Invalid Knife lineage owner");
    StrokeLineage p;
    if (present==1U) p=load_stroke_run(in,g,samples,phase_grammar>=5U);
    else {
        if (!g.geometry->all_closed() && phase_grammar<5U) throw std::runtime_error("Mixed replay requires revision P");
        const auto count=in.u16();
        if (!count || count>vector_node_limit || count>1'048'576U-samples) throw std::runtime_error("Invalid closed Knife run count");
        samples+=count;p.runs.reserve(count);
        for (unsigned i=0;i<count;++i) {
            const auto contour=in.u16();
            if (contour>=g.geometry->contours().size()) throw std::runtime_error("Invalid closed Knife contour index");
            const auto hidden=phase_grammar>=4U?in.u8():0U;
            if (hidden>1U) throw std::runtime_error("Invalid Knife bridge flag");
            auto run=load_stroke_run(in,g,samples,phase_grammar>=5U);run.hidden=hidden!=0U;run.contour=contour;run.exclusive_end=g.geometry->contours()[contour].closed;run.local_total=run.exclusive_end?g.geometry->arc_lengths()[contour].back():1.0;
            if (run.reversed_local() && phase_grammar<3U) throw std::runtime_error("Reversed Knife lineage requires revision N");
            p.runs.push_back(std::move(run));
        }
    }
    g.geometry=with_stroke_lineage(*g.geometry,std::move(p));
}
// Save one document-owned bitmap tip, using the existing explicit RGBA encoding.
void save_bitmap_brush(Writer& out,const std::optional<BitmapBrush>& tip,bool pipe_grammar,bool device_grammar) {
    if (!tip) {out.u8(0U);return;}
    if (tip->device && !device_grammar) throw std::invalid_argument("Captured bitmap dynamics require current grammar");
    if (tip->pipe) {
        if (!pipe_grammar) throw std::invalid_argument("Vector pipe requires current grammar");
        const auto& pipe=tip->pipe->source()->pipe;
        out.u8(tip->device?4U:2U);out.real(tip->spacing);out.u32(tip->pipe->seed());out.text(pipe.name);out.text(pipe.parameters);
        out.u16(static_cast<unsigned>(pipe.cells.size()));
        for (const auto& cell:pipe.cells) {
            out.text(cell.name);out.u32(cell.spacing_percent);out.u8(cell.mask?1U:0U);out.u8(cell.source_version);
            out.u16(cell.image->width());out.u16(cell.image->height());
            for (const auto p:cell.image->pixels()) out.u32(p);
        }
        if (tip->device) save_bitmap_device(out,*tip->device);
        return;
    }
    out.u8(tip->device?3U:1U);
    out.real(tip->spacing);out.u8(tip->tint?1U:0U);
    out.u16(tip->image->width());out.u16(tip->image->height());
    for (const auto p:tip->image->pixels()) out.u32(p);
    if (tip->device) save_bitmap_device(out,*tip->device);
}
// Check the complete record and aggregate texture budget before allocating pixels.
[[nodiscard]] std::optional<BitmapBrush> load_bitmap_brush(Reader& in,std::size_t& total,std::size_t& samples,bool pipe_grammar,bool device_grammar,bool extended_path) {
    const auto present=in.u8();if (present>(device_grammar?4U:pipe_grammar?2U:1U)) throw std::runtime_error("Invalid bitmap brush flag");
    if (!present) return std::nullopt;
    const double spacing=in.real();
    if (present==2U || present==4U) {
        if (!std::isfinite(spacing) || spacing<.1 || spacing>4.) throw std::runtime_error("Invalid vector pipe spacing");
        const auto seed=in.u32();GihBrush pipe;pipe.name=in.text(gih_line_limit);pipe.parameters=in.text(gih_line_limit);
        const auto count=in.u16();
        if (!count || count>gih_cell_limit) throw std::runtime_error("Invalid vector pipe cell count");
        pipe.cells.reserve(count);
        for (unsigned i=0;i<count;++i) {
            auto name=in.text(gbr_detail::name_limit-1U);const auto percent=in.u32();const auto mask=in.u8(),version=in.u8();
            const auto w=in.u16(),h=in.u16();
            if (mask>1U || version<1U || version>3U || !w || !h || w>texture_side_limit || h>texture_side_limit)
                throw std::runtime_error("Invalid vector pipe cell record");
            const auto n=static_cast<std::size_t>(w)*h;
            if (n>texture_layer_limit-total) throw std::runtime_error("Layer vector pipe payload budget exceeded");
            total+=n;std::vector<Pixel> pixels;pixels.reserve(n);
            for (std::size_t j=0;j<n;++j) pixels.push_back(in.u32());
            pipe.cells.push_back({std::make_shared<const VectorTexture>(w,h,std::move(pixels)),std::move(name),percent,mask!=0U,version});
        }
        auto tip=bitmap_pipe_tip(std::make_shared<const RasterPipe>(std::move(pipe)),spacing,seed,present==4U);
        if (present==4U) tip.device=load_bitmap_device(in,samples,extended_path);
        return tip;
    }
    const auto tint=in.u8();const auto w=in.u16(),h=in.u16();
    if (!std::isfinite(spacing) || spacing<0.1 || spacing>4.0 || tint>1U || !w || !h || w>texture_side_limit || h>texture_side_limit)
        throw std::runtime_error("Invalid bitmap brush record");
    const auto n=static_cast<std::size_t>(w)*h;
    if (n>texture_layer_limit-total) throw std::runtime_error("Layer bitmap brush payload budget exceeded");
    total+=n;std::vector<Pixel> pixels;pixels.reserve(n);
    for (std::size_t i=0;i<n;++i) pixels.push_back(in.u32());
    BitmapBrush tip{std::make_shared<const VectorTexture>(w,h,std::move(pixels)),spacing,tint!=0U};
    if (present==3U) tip.device=load_bitmap_device(in,samples,extended_path);
    return tip;
}
// Persist legacy integer or explicitly tagged decimal spatial parameters.
void save_spatial_payload(Writer& out,const SpatialStage& stage) {
    if (fractional_spatial(stage)) {
        out.u16(static_cast<unsigned>(spatial_radius_ticks(stage)));
        out.i32(spatial_dx_ticks(stage));out.i32(spatial_dy_ticks(stage));
    } else {out.u8(stage.radius);out.i32(stage.dx);out.i32(stage.dy);}
    out.u32(stage.color);
}
// Read one checked spatial tag without changing the legacy byte grammar.
[[nodiscard]] SpatialStage load_spatial_payload(Reader& in,unsigned tag) {
    if (!valid_spatial_record_tag(tag)) throw std::runtime_error("Invalid spatial effect tag");
    const bool decimal=tag>=64U;
    const auto kind=static_cast<SpatialKind>(decimal?tag-64U:tag);
    const auto radius=decimal?in.u16():in.u8();const int dx=in.i32(),dy=in.i32();const auto color=in.u32();
    if (!decimal) return {kind,radius,dx,dy,color};
    auto stage=decimal_spatial_stage(kind,static_cast<int>(radius),dx,dy,color);
    if (!fractional_spatial(stage)) throw std::runtime_error("Noncanonical decimal spatial record");
    return stage;
}
// Persist one bounded appearance record in explicit little-endian fields.
void save_object_appearance(Writer& out,const std::shared_ptr<const ObjectAppearance>& a) {
    out.u8(a?1U:0U);if (!a) return;
    out.u16(a->style.opacity);out.u8(static_cast<unsigned>(a->style.blend));
    out.u8(static_cast<unsigned>(a->style.effects.size()));
    for (const auto& effect:a->style.effects) {
        // Reserved high tags encode spatial kinds; legacy point records are unchanged.
        out.u8(effect.spatial?128U+spatial_record_tag(*effect.spatial):static_cast<unsigned>(effect.kind));
        out.u16(effect.amount);out.u8(effect.enabled?1U:0U);
        if (effect.spatial) {
            save_spatial_payload(out,*effect.spatial);
        }
    }
    // Preserve the exact hard-mask grammar; older readers reject the new soft tags.
    out.u8(a->mask?((a->linked?1U:2U)+(a->mask_feather?2U:0U)):0U);
    if (!a->mask) return;
    if (a->mask_feather) out.u8(a->mask_feather);
    out.u8(a->mask->nonzero()?1U:0U);out.u16(static_cast<unsigned>(a->mask->contours().size()));
    for (const auto& c:a->mask->contours()) {
        out.u8(c.cubic?1U:0U);out.u16(static_cast<unsigned>(c.nodes.size()));
        for (const auto point:c.nodes) {out.real(point.x);out.real(point.y);}
    }
}
// Persist baseline-local shaped glyph outlines independently from installed fonts.
void save_shaped_glyphs(Writer& out,const BaselineGlyphs& glyphs,bool extended_path) {
    out.u16(glyphs?static_cast<unsigned>(glyphs->size()):0U);if (!glyphs) return;
    for (const auto& glyph:*glyphs) {
        out.real(glyph.advance);out.u16(glyph.outline?static_cast<unsigned>(glyph.outline->contours().size()):0U);
        if (glyph.outline) for (const auto& c:glyph.outline->contours()) {
            out.u8(c.cubic?1U:0U);out.u16(static_cast<unsigned>(c.nodes.size()));
            for (const auto p:c.nodes) {out.real(p.x);out.real(p.y);}
        }
        if (extended_path) {
            // Encode paint metadata and contour partitions without storing the same nodes twice.
            out.u16(glyph.paint_layers?static_cast<unsigned>(glyph.paint_layers->size()):0U);
            if (glyph.paint_layers) for (const auto& layer:*glyph.paint_layers) {
                out.u8(layer.intrinsic?2U:layer.color?1U:0U);if (layer.color) out.u32(*layer.color);
                out.u16(static_cast<unsigned>(layer.outline->contours().size()));
            }
        } else if (glyph.paint_layers) throw std::invalid_argument("Cached glyph ink requires revision P");
    }
}
// Save all scalar vector properties using fixed-width unambiguous encodings.
void save_graphic(Writer& out, const Graphic& g,bool extended,bool advanced,bool detail,bool bitmap,bool object_appearance=false,bool rich_text=false,bool text_studio=false,bool parametric=false,bool layout=false,bool pipe_grammar=false,bool device_grammar=false,unsigned phase_grammar=0) {
    validate_graphic(g);
    if (!phase_grammar && g.geometry && g.geometry->stroke_lineage()) throw std::invalid_argument("Knife lineage requires current grammar");
    out.u8(static_cast<unsigned>(g.kind));
    out.i32(g.bounds.x); out.i32(g.bounds.y); out.i32(g.bounds.w); out.i32(g.bounds.h);
    out.i32(g.start.x); out.i32(g.start.y); out.i32(g.end.x); out.i32(g.end.y);
    out.u32(g.stroke); out.u32(g.fill);
    out.u16(static_cast<unsigned>(g.stroke_width)); out.u16(static_cast<unsigned>(g.font_pixels));
    out.u8(g.filled ? 1U : 0U);
    for (const auto component : g.orientation) out.u8(static_cast<unsigned>(static_cast<std::uint8_t>(component)));
    out.text(g.text);
    out.u16(static_cast<unsigned>(g.path_nodes.size()));
    for (const auto p : g.path_nodes) { out.i32(p.x); out.i32(p.y); }
    out.u8(static_cast<unsigned>(g.fill_mode));
    out.u32(g.fill_end);
    if (!extended) return;
    out.u8(static_cast<unsigned>(g.boolean_op));
    out.u16(static_cast<unsigned>(g.gradient_stops.size()));
    for (const auto& stop:g.gradient_stops) {out.u16(stop.position);out.u32(stop.color);}
    out.u8(g.gradient_axis?1U:0U);
    if (g.gradient_axis) for (const auto p:*g.gradient_axis) {out.real(p.x);out.real(p.y);}
    out.u8(g.typography?1U:0U);
    if (g.typography) {
        const auto& t=*g.typography;out.text(t.family);out.real(t.height);out.u16(t.weight);
        out.u8((t.italic?1U:0U)|(t.underline?2U:0U)|(t.strikeout?4U:0U));
        out.real(t.tracking);out.real(t.line_spacing);out.u8(t.alignment);
        const auto m=t.placement;for (double v:{m.a,m.b,m.c,m.d,m.e,m.f}) out.real(v);
    }
    out.u8(g.geometry && g.geometry->nonzero()?1U:0U);
    out.u16(g.geometry?static_cast<unsigned>(g.geometry->contours().size()):0U);
    if (parametric) out.u8(g.geometry?static_cast<unsigned>(g.geometry->parametric_kind()):0U);
    if (g.geometry) for (const auto& c:g.geometry->contours()) {
        out.u8((c.cubic?1U:0U)|(c.closed?2U:0U));out.u16(static_cast<unsigned>(c.nodes.size()));
        for (const auto p:c.nodes) {out.real(p.x);out.real(p.y);}
    }
    out.u16(g.children?static_cast<unsigned>(g.children->size()):0U);
    if (g.children) for (const auto& child:*g.children) save_graphic(out,child,true,advanced,detail,bitmap,object_appearance,rich_text,text_studio,parametric,layout,pipe_grammar,device_grammar,phase_grammar);
    if (!advanced) return;
    out.u8((g.visible?1U:0U)|(g.locked?2U:0U));
    out.u8(static_cast<unsigned>(g.stroke_placement));out.u8(static_cast<unsigned>(g.stroke_pattern));
    out.u8(g.fill_transform?1U:0U);
    if (g.fill_transform) {const auto& m=*g.fill_transform;for (double v:{m.a,m.b,m.c,m.d,m.e,m.f}) out.real(v);}
    const bool guide=g.typography && g.typography->guide;
    out.u8(guide?1U:0U);
    if (guide) {
        const auto& t=*g.typography;const auto& c=t.guide->contours().front();
        out.real(t.guide_offset);out.real(t.baseline_offset);out.u8(c.cubic?1U:0U);out.u16(static_cast<unsigned>(c.nodes.size()));
        for (const auto p:c.nodes) {out.real(p.x);out.real(p.y);}
    }
    if (detail) {
        out.real(g.nib_aspect);out.real(g.nib_angle);out.real(g.fill_feather);
        out.u8(static_cast<unsigned>(g.width_profile.size()));
        for (const auto& stop:g.width_profile) {out.u16(stop.position);out.real(stop.factor);}
        save_texture(out,g.fill_texture);save_texture(out,g.stroke_texture);
        save_shaped_glyphs(out,g.typography?g.typography->shaped_glyphs:BaselineGlyphs{},phase_grammar>=5U);
        out.u8(g.live_text?1U:0U);
        if (g.live_text) {const auto& layout=*g.live_text;const auto m=layout.placement;for (double v:{m.a,m.b,m.c,m.d,m.e,m.f}) out.real(v);out.real(layout.offset);out.real(layout.normal);out.u8(layout.alignment);}
    }
    if (bitmap) save_bitmap_brush(out,g.bitmap_brush,pipe_grammar,device_grammar);
    if (object_appearance) save_object_appearance(out,g.object_appearance);
    if (rich_text) {
        out.u8(g.typography?static_cast<unsigned>(g.typography->spans.size()):0U);
        if (g.typography) for (const auto& span:g.typography->spans) {
            out.u16(span.first);out.u16(span.last);out.text(span.style.family);out.real(span.style.height);out.u16(span.style.weight);
            out.u8((span.style.italic?1U:0U)|(span.style.underline?2U:0U)|(span.style.strikeout?4U:0U));
            if (text_studio) {out.u8(span.style.color?1U:0U);if (span.style.color) out.u32(*span.style.color);}
        }
    }
    if (text_studio) {
        out.u8((g.typography && g.typography->antialias?1U:0U)|(layout && g.typography && g.typography->right_to_left?2U:0U));
        out.real(g.typography?g.typography->wrap_width:0.0);
        const auto layers=g.typography?g.typography->paint_layers:TextPaintLayers{};
        out.u16(layers?static_cast<unsigned>(layers->size()):0U);
        if (layers) for (const auto& layer:*layers) {
            out.u8(layer.intrinsic?2U:layer.color?1U:0U);
            if (layer.color) out.u32(*layer.color);
            out.u16(static_cast<unsigned>(layer.outline->contours().size()));
            for (const auto& contour:layer.outline->contours()) {
                out.u8(contour.cubic?1U:0U);out.u16(static_cast<unsigned>(contour.nodes.size()));
                for (const auto p:contour.nodes) {out.real(p.x);out.real(p.y);}
            }
        }
    }
    if (phase_grammar) save_stroke_lineage(out,g,phase_grammar);
}

// Read one bounded vector shape and validate all properties before insertion.
// Track recursive parse complexity before allocating each payload.
struct GraphicReadBudget {std::size_t objects=0,nodes=0,samples=0,textures=0;};
// Parse and bound every mask contour before constructing immutable geometry.
[[nodiscard]] std::shared_ptr<const ObjectAppearance> load_object_appearance(Reader& in,GraphicReadBudget& budget) {
    const auto present=in.u8();if (present>1U) throw std::runtime_error("Invalid object appearance flag");
    if (!present) return {};
    ObjectAppearance a;a.style.opacity=in.u16();a.style.blend=static_cast<BlendMode>(in.u8());
    const auto effects=in.u8();if (effects>live_effect_limit) throw std::runtime_error("Object effect limit exceeded");
    for (unsigned i=0;i<effects;++i) {
        const auto kind=in.u8(),amount=in.u16(),enabled=in.u8();
        if (enabled>1U) throw std::runtime_error("Invalid object effect flag");
        if (kind<=static_cast<unsigned>(Effect::Saturate)) a.style.effects.push_back({static_cast<Effect>(kind),amount,enabled!=0});
        else if (kind>=128U && valid_spatial_record_tag(kind-128U)) {
            a.style.effects.push_back({Effect::Grayscale,amount,enabled!=0,load_spatial_payload(in,kind-128U)});
        } else throw std::runtime_error("Invalid object effect kind");
    }
    validate_layer_style(a.style);
    const auto mask=in.u8();if (mask>4U) throw std::runtime_error("Invalid object mask flag");
    if (mask) {
        a.linked=mask==1U || mask==3U;
        if (mask>=3U) {
            a.mask_feather=in.u8();
            if (!a.mask_feather || a.mask_feather>128U) throw std::runtime_error("Invalid soft object mask radius");
        }
        const auto winding=in.u8(),count=in.u16();
        if (winding>1U || !count || count>vector_contour_limit) throw std::runtime_error("Invalid object mask contours");
        std::vector<VectorContour> contours;contours.reserve(count);std::size_t total=0;
        for (unsigned i=0;i<count;++i) {
            const auto cubic=in.u8(),n=in.u16();
            if (cubic>1U || n>vector_node_limit-total || n>1'048'576U-budget.nodes) throw std::runtime_error("Invalid object mask node budget");
            total+=n;budget.nodes+=n;VectorContour c;c.closed=true;c.cubic=cubic!=0;c.nodes.reserve(n);
            for (unsigned j=0;j<n;++j) c.nodes.push_back({in.real(),in.real()});
            contours.push_back(std::move(c));
        }
        a.mask=make_vector_geometry(std::move(contours),winding!=0U);
        if (a.mask->sample_count()>1'048'576U-budget.samples) throw std::runtime_error("Object mask sample budget exceeded");
        budget.samples+=a.mask->sample_count();
    }
    if (!a.mask && a.style==LayerStyle{}) throw std::runtime_error("Noncanonical object appearance record");
    return std::make_shared<const ObjectAppearance>(std::move(a));
}
// Read each shaped glyph under both run and layer budgets before allocation.
[[nodiscard]] BaselineGlyphs load_shaped_glyphs(Reader& in,GraphicReadBudget& budget,bool allowed,bool extended_path) {
    const auto count=in.u16();if (!count) return {};
    if (!allowed || count>4096U) throw std::runtime_error("Invalid cached glyph count");
    std::vector<BaselineGlyph> glyphs;glyphs.reserve(count);std::size_t nodes=0,samples=0,layers=0;
    for (unsigned i=0;i<count;++i) {
        const double advance=in.real();const auto contours=in.u16();if (!std::isfinite(advance) || advance<0.0 || advance>10000.0 || contours>vector_contour_limit) throw std::runtime_error("Invalid glyph metadata");
        VectorGeometryPtr outline;
        if (contours) {
            std::vector<VectorContour> paths;paths.reserve(contours);
            for (unsigned k=0;k<contours;++k) {
                const auto cubic=in.u8(),n=in.u16();if (cubic>1U || n>vector_node_limit-nodes || n>1'048'576U-budget.nodes) throw std::runtime_error("Cached glyph node budget exceeded");
                nodes+=n;budget.nodes+=n;VectorContour c;c.cubic=cubic!=0;c.closed=true;c.nodes.reserve(n);
                for (unsigned j=0;j<n;++j) c.nodes.push_back({in.real(),in.real()});
                paths.push_back(std::move(c));
            }
            outline=make_vector_geometry(std::move(paths),true);
            if (outline->sample_count()>vector_sample_limit-samples || outline->sample_count()>1'048'576U-budget.samples) throw std::runtime_error("Cached glyph sample budget exceeded");
            samples+=outline->sample_count();budget.samples+=outline->sample_count();
        }
        TextPaintLayers paint;
        if (extended_path) {
            const auto n=in.u16();if (n>text_paint_layer_limit-layers || (n && !outline)) throw std::runtime_error("Invalid cached glyph paint count");
            layers+=n;
            if (n) {
                std::vector<TextPaintLayer> next;next.reserve(n);std::size_t at=0;bool colored=false;
                for (unsigned j=0;j<n;++j) {
                    const auto type=in.u8();if (type>2U) throw std::runtime_error("Invalid cached glyph ink");
                    TextPaintLayer layer;layer.intrinsic=type==2U;if (type) {layer.color=in.u32();colored=true;}
                    const auto k=in.u16();if (!k || k>outline->contours().size()-at) throw std::runtime_error("Invalid cached glyph paint partition");
                    const auto end=at+k;
                    for (std::size_t ci=at;ci<end;++ci) {
                        const auto count=outline->contours()[ci].nodes.size();
                        if (count>vector_node_limit-nodes || count>1'048'576U-budget.nodes) throw std::runtime_error("Cached glyph paint node budget exceeded");
                        nodes+=count;budget.nodes+=count;
                    }
                    std::vector<VectorContour> paths(outline->contours().begin()+static_cast<std::ptrdiff_t>(at),outline->contours().begin()+static_cast<std::ptrdiff_t>(end));
                    layer.outline=make_vector_geometry(std::move(paths),true);at=end;
                    if (layer.outline->sample_count()>vector_sample_limit-samples || layer.outline->sample_count()>1'048'576U-budget.samples) throw std::runtime_error("Cached glyph paint sample budget exceeded");
                    samples+=layer.outline->sample_count();budget.samples+=layer.outline->sample_count();next.push_back(std::move(layer));
                }
                if (!colored || at!=outline->contours().size()) throw std::runtime_error("Incomplete or redundant cached glyph paint");
                paint=std::make_shared<const std::vector<TextPaintLayer>>(std::move(next));
            }
        }
        glyphs.push_back({std::move(outline),advance,std::move(paint)});
    }
    return std::make_shared<const std::vector<BaselineGlyph>>(std::move(glyphs));
}
[[nodiscard]] Graphic load_graphic(Reader& in,bool legacy,bool extended,bool advanced,bool detail,bool bitmap,GraphicReadBudget& budget,unsigned depth=0,bool object_appearance=false,bool rich_text=false,bool text_studio=false,bool parametric=false,bool layout=false,bool pipe_grammar=false,bool device_grammar=false,unsigned phase_grammar=0) {
    if (depth>8U || ++budget.objects>max_graphics_per_layer) throw std::runtime_error("Vector object tree budget exceeded");
    Graphic g;
    g.kind = static_cast<GraphicKind>(in.u8());
    g.bounds = {in.i32(), in.i32(), in.i32(), in.i32()};
    g.start = {in.i32(), in.i32()};
    g.end = {in.i32(), in.i32()};
    g.stroke = in.u32(); g.fill = in.u32();
    g.stroke_width = static_cast<int>(in.u16());
    g.font_pixels = static_cast<int>(in.u16());
    const auto fill = in.u8();
    if (fill > 1) throw std::runtime_error("Invalid filled flag");
    g.filled = fill != 0;
    for (auto& component : g.orientation) component = std::bit_cast<std::int8_t>(static_cast<std::uint8_t>(in.u8()));
    g.text = in.text(max_text_bytes);
    const auto count = in.u16();
    if (count > max_path_points || count>1'048'576U-budget.nodes) throw std::runtime_error("Path too long");
    budget.nodes+=count;
    g.path_nodes.reserve(count);
    for (unsigned j = 0; j < count; ++j) g.path_nodes.push_back({in.i32(), in.i32()});
    if (!legacy) { g.fill_mode = static_cast<FillMode>(in.u8()); g.fill_end = in.u32(); }
    if (extended) {
        g.boolean_op=static_cast<PathBoolean>(in.u8());
        const auto stops=in.u16();if (stops>64U) throw std::runtime_error("Too many gradient stops");
        for (unsigned i=0;i<stops;++i) g.gradient_stops.push_back({static_cast<std::uint16_t>(in.u16()),in.u32()});
        const auto axis=in.u8();if (axis>1U) throw std::runtime_error("Invalid gradient axis flag");
        if (axis) {std::array<VectorPoint,2> points{};for (auto& p:points) p={in.real(),in.real()};g.gradient_axis=points;}
        const auto typography=in.u8();if (typography>1U) throw std::runtime_error("Invalid typography presence flag");
        if (typography) {
            VectorTypography t;t.family=in.text(128);t.height=in.real();t.weight=in.u16();const auto flags=in.u8();
            if (flags>7U) throw std::runtime_error("Invalid typography flags");
            t.italic=(flags&1U)!=0U;t.underline=(flags&2U)!=0U;t.strikeout=(flags&4U)!=0U;
            t.tracking=in.real();t.line_spacing=in.real();t.alignment=in.u8();
            t.placement={in.real(),in.real(),in.real(),in.real(),in.real(),in.real()};validate_typography(t);g.typography=std::move(t);
        }
        const auto nonzero=in.u8();if (nonzero>1U) throw std::runtime_error("Invalid path winding flag");
        const auto contours=in.u16();if (contours>vector_contour_limit || (nonzero && !contours)) throw std::runtime_error("Too many vector contours");
        const auto tag=parametric?in.u8():0U;
        if (tag>static_cast<unsigned>(layout?ParametricKind::Chamfer:ParametricKind::Cross) || (tag && (!contours || g.typography || g.kind!=GraphicKind::VectorPath)))
            throw std::runtime_error("Invalid parametric geometry identity");
        if (contours) {
            std::vector<VectorContour> paths;paths.reserve(contours);std::size_t total=0;
            for (unsigned i=0;i<contours;++i) {
                const auto flags=in.u8(),n=in.u16();
                if (flags>3U || n>vector_node_limit-total || n>1'048'576U-budget.nodes) throw std::runtime_error("Invalid vector contour payload");
                total+=n;budget.nodes+=n;VectorContour c;c.cubic=(flags&1U)!=0U;c.closed=(flags&2U)!=0U;c.nodes.reserve(n);
                for (unsigned j=0;j<n;++j) c.nodes.push_back({in.real(),in.real()});
                paths.push_back(std::move(c));
            }
            g.geometry=tag?make_parametric_geometry(std::move(paths),nonzero!=0U,static_cast<ParametricKind>(tag)):make_vector_geometry(std::move(paths),nonzero!=0U);
            if (g.geometry->sample_count()>1'048'576U-budget.samples) throw std::runtime_error("Vector sample budget exceeded");
            budget.samples+=g.geometry->sample_count();
        }
        const auto children=in.u16();
        if (children>max_graphics_per_layer-budget.objects || (children && depth>=8U)) throw std::runtime_error("Vector hierarchy budget exceeded");
        if (children) {
            std::vector<Graphic> items;items.reserve(children);
            for (unsigned i=0;i<children;++i) items.push_back(load_graphic(in,false,true,advanced,detail,bitmap,budget,depth+1U,object_appearance,rich_text,text_studio,parametric,layout,pipe_grammar,device_grammar,phase_grammar));
            g.children=std::make_shared<const std::vector<Graphic>>(std::exchange(items,{}));
        }
    } else if (g.kind>GraphicKind::Bezier) throw std::runtime_error("Extended vector in legacy format");
    if (!advanced && g.fill_mode>FillMode::Vertical) throw std::runtime_error("New fill mode in legacy project");
    if (advanced) {
        const auto state=in.u8();if (state>3U) throw std::runtime_error("Invalid object state flags");
        g.visible=(state&1U)!=0;g.locked=(state&2U)!=0;
        g.stroke_placement=static_cast<StrokePlacement>(in.u8());g.stroke_pattern=static_cast<StrokePattern>(in.u8());
        const auto transform=in.u8();if (transform>1U) throw std::runtime_error("Invalid fill transform flag");
        if (transform) g.fill_transform=VectorAffine{in.real(),in.real(),in.real(),in.real(),in.real(),in.real()};
        const auto guide=in.u8();if (guide>1U || (guide && !g.typography)) throw std::runtime_error("Invalid text baseline flag");
        if (guide) {
            auto& t=*g.typography;t.guide_offset=in.real();t.baseline_offset=in.real();
            const auto cubic=in.u8(),n=in.u16();
            if (cubic>1U || n>vector_node_limit || n>1'048'576U-budget.nodes) throw std::runtime_error("Invalid baseline geometry");
            budget.nodes+=n;VectorContour c;c.cubic=cubic!=0;c.nodes.reserve(n);
            for (unsigned i=0;i<n;++i) c.nodes.push_back({in.real(),in.real()});
            t.guide=make_vector_geometry({std::move(c)});
            if (t.guide->sample_count()>1'048'576U-budget.samples) throw std::runtime_error("Baseline sample budget exceeded");
            budget.samples+=t.guide->sample_count();
        }
    }
    if (detail) {
        g.nib_aspect=in.real();g.nib_angle=in.real();g.fill_feather=in.real();
        const auto count=in.u8();if (count>width_stop_limit) throw std::runtime_error("Too many width profile knots");
        g.width_profile.reserve(count);
        for (unsigned i=0;i<count;++i) g.width_profile.push_back({static_cast<std::uint16_t>(in.u16()),in.real()});
        g.fill_texture=load_texture(in,budget.textures);g.stroke_texture=load_texture(in,budget.textures);
        auto glyphs=load_shaped_glyphs(in,budget,g.typography && g.typography->guide,phase_grammar>=5U);
        if (glyphs) g.typography->shaped_glyphs=std::move(glyphs);
        const auto linked=in.u8();if (linked>1U) throw std::runtime_error("Invalid linked text flag");
        if (linked) {LiveTextLayout linked_layout;linked_layout.placement={in.real(),in.real(),in.real(),in.real(),in.real(),in.real()};linked_layout.offset=in.real();linked_layout.normal=in.real();linked_layout.alignment=in.u8();g.live_text=linked_layout;}
    }
    if (bitmap) g.bitmap_brush=load_bitmap_brush(in,budget.textures,budget.samples,pipe_grammar,device_grammar,phase_grammar>=5U);
    if (object_appearance) g.object_appearance=load_object_appearance(in,budget);
    if (rich_text) {
        const auto count=in.u8();if (count>rich_text_span_limit || (count && !g.typography)) throw std::runtime_error("Invalid rich text span count");
        if (count) {
            auto& spans=g.typography->spans;spans.reserve(count);
            for (unsigned i=0;i<count;++i) {
                TextStyleSpan span;span.first=in.u16();span.last=in.u16();span.style.family=in.text(128);span.style.height=in.real();span.style.weight=in.u16();
                const auto flags=in.u8();if (flags>7U) throw std::runtime_error("Invalid rich text style flags");
                span.style.italic=(flags&1U)!=0;span.style.underline=(flags&2U)!=0;span.style.strikeout=(flags&4U)!=0;
                if (text_studio) {const auto color=in.u8();if (color>1U) throw std::runtime_error("Invalid range ink flag");if (color) span.style.color=in.u32();}
                spans.push_back(std::move(span));
            }
        }
    }
    if (text_studio) {
        const auto aa=in.u8();const double wrap=in.real();
        if (aa>(layout?3U:1U) || (!g.typography && (aa || wrap!=0.0))) throw std::runtime_error("Invalid text studio metadata");
        if (g.typography) {g.typography->antialias=(aa&1U)!=0;g.typography->right_to_left=(aa&2U)!=0;g.typography->wrap_width=wrap;}
        const auto count=in.u16();if (count>text_paint_layer_limit || (count && !g.typography)) throw std::runtime_error("Invalid text paint layer count");
        if (count) {
            std::vector<TextPaintLayer> layers;layers.reserve(count);std::size_t nodes=0,samples=0;
            for (unsigned i=0;i<count;++i) {
                const auto type=in.u8();if (type>2U) throw std::runtime_error("Invalid text paint layer ink");
                TextPaintLayer layer;layer.intrinsic=type==2U;if (type) layer.color=in.u32();
                const auto n=in.u16();if (!n || n>vector_contour_limit) throw std::runtime_error("Invalid text paint layer contours");
                std::vector<VectorContour> contours;contours.reserve(n);
                for (unsigned j=0;j<n;++j) {
                    const auto cubic=in.u8(),points=in.u16();
                    if (cubic>1U || points>vector_node_limit-nodes || points>1'048'576U-budget.nodes) throw std::runtime_error("Text paint layer node budget exceeded");
                    nodes+=points;budget.nodes+=points;VectorContour c;c.cubic=cubic!=0;c.closed=true;c.nodes.reserve(points);
                    for (unsigned k=0;k<points;++k) c.nodes.push_back({in.real(),in.real()});
                    contours.push_back(std::move(c));
                }
                layer.outline=make_vector_geometry(std::move(contours),true);
                if (layer.outline->sample_count()>vector_sample_limit-samples || layer.outline->sample_count()>1'048'576U-budget.samples) throw std::runtime_error("Text paint layer sample budget exceeded");
                samples+=layer.outline->sample_count();budget.samples+=layer.outline->sample_count();layers.push_back(std::move(layer));
            }
            g.typography->paint_layers=std::make_shared<const std::vector<TextPaintLayer>>(std::move(layers));
        }
    }
    if (phase_grammar<5U && g.typography && g.typography->guide) {
        if (g.typography->paint_layers) throw std::runtime_error("Colored path text requires revision P");
        for (const auto& span:g.typography->spans) if (span.style.color) throw std::runtime_error("Colored path ranges require revision P");
    }
    if (phase_grammar) load_stroke_lineage(in,g,budget.samples,phase_grammar);
    validate_graphic(g);
    return g;
}

// Encode the existing compact rectangle/sparse coverage grammar without a presence flag.
void save_mask(Writer& out,const PixelSelection& mask,bool shared) {
    out.u8(mask.rectangular()?0U:shared?2U:1U);
    if (mask.rectangular()) {
        const Rect b=mask.bounds();out.u32(static_cast<unsigned>(b.x));out.u32(static_cast<unsigned>(b.y));
        out.u32(static_cast<unsigned>(b.w));out.u32(static_cast<unsigned>(b.h));
    } else {
        out.u32(static_cast<std::uint32_t>(mask.blocks().size()));
        std::map<const PixelSelection::Block*,std::uint32_t> seen;
        for (const auto& [id,block]:mask.blocks()) {
            out.u32(id);
            if (shared) {
                // Zero introduces a payload. Other values reference an earlier tile ID plus one.
                const auto [it,fresh]=seen.try_emplace(block.get(),id);
                out.u32(fresh?0U:it->second+1U);
                if (!fresh) continue;
            }
            out.bytes(block->data(),block->size());
        }
    }
}
// Check the remaining aggregate budget before allocating any sparse mask block.
[[nodiscard]] SelectionPtr load_mask(Reader& in,unsigned width,unsigned height,std::size_t& remaining,bool shared) {
    const auto kind=in.u8();
    if (kind==0U) {
        const auto x=in.u32(),y=in.u32(),w=in.u32(),h=in.u32();
        if (x>width || y>height || w>width-x || h>height-y || ((w==0 || h==0) && (x||y||w||h)))
            throw std::runtime_error("Invalid selection rectangle");
        return std::make_shared<PixelSelection>(static_cast<int>(width),static_cast<int>(height),Rect{static_cast<int>(x),static_cast<int>(y),static_cast<int>(w),static_cast<int>(h)});
    }
    if (kind!=(shared?2U:1U)) throw std::runtime_error("Invalid selection encoding");
    const auto count=in.u32();
    const auto grid=((width+tile_side-1U)/tile_side)*((height+tile_side-1U)/tile_side);
    if (count>grid || (!shared && count>remaining) || (shared && (!count || PixelSelection::storage_cost(count,1U)>remaining)))
        throw std::runtime_error("Selection tile budget exceeded");
    std::size_t unique=0;
    PixelSelection::Blocks blocks;
    for (std::uint32_t i=0;i<count;++i) {
        const auto id=in.u32();
        if ((id&65535U)>=(width+tile_side-1U)/tile_side || (id>>16U)>=(height+tile_side-1U)/tile_side || blocks.contains(id))
            throw std::runtime_error("Invalid or repeated selection tile");
        if (shared) {
            const auto prior=in.u32();
            if (prior) {
                const auto found=blocks.find(prior-1U);
                if (found==blocks.end()) throw std::runtime_error("Unknown selection tile reference");
                blocks.emplace(id,found->second);continue;
            }
        }
        if (PixelSelection::storage_cost(count,++unique)>remaining) throw std::runtime_error("Selection payload budget exceeded");
        auto block=std::make_shared<PixelSelection::Block>();in.bytes(block->data(),block->size());blocks.emplace(id,std::move(block));
    }
    remaining-=PixelSelection::storage_cost(count,unique);
    return std::make_shared<PixelSelection>(PixelSelection::from_blocks(static_cast<int>(width),static_cast<int>(height),std::move(blocks)));
}

} // namespace

// Write only canonical carriers, using the existing bounded vector codec (V9 grammar).
void write_object_style_bank(std::ostream& stream,const ObjectStyleBank& bank) {
    std::vector<Graphic> carriers;carriers.reserve(bank.size());
    for (const auto& entry:bank) if (entry) carriers.push_back(object_style_carrier(*entry));
    // Bound the combined logical texture payload before writing any data.
    validate_graphics(carriers);
    const bool pipe_grammar=std::any_of(carriers.begin(),carriers.end(),
        // Select the extended grammar only for stored dynamic tips.
        [](const Graphic& g){return required_graphic_revision(g)>=GraphicRevision::Pipe;});
    const bool device_grammar=std::any_of(carriers.begin(),carriers.end(),
        // Captured bitmap profiles require at least the third style grammar.
        [](const Graphic& g){return required_graphic_revision(g)>=GraphicRevision::Device;});
    const bool extended_path=std::any_of(carriers.begin(),carriers.end(),
        // Persist the incoming angular convention without changing older style records.
        [](const Graphic& g){return required_graphic_revision(g)>=GraphicRevision::ExtendedPath;});
    Writer out(stream);const std::array<unsigned char,8> magic{'C','S','O','B','J','S','T',static_cast<unsigned char>(extended_path?'4':device_grammar?'3':pipe_grammar?'2':'1')};
    out.bytes(magic.data(),magic.size());std::size_t index=0;
    for (const auto& entry:bank) {
        out.u8(entry?1U:0U);if (!entry) continue;
        out.text(entry->name);const auto r=entry->reference;
        out.i32(r.x);out.i32(r.y);out.i32(r.w);out.i32(r.h);
        save_graphic(out,carriers[index++],true,true,true,true,false,false,false,false,false,pipe_grammar,device_grammar,extended_path?5U:0U);
    }
    out.finish();
}

// Decode the existing vector representation under one shared resource budget.
ObjectStyleBank read_object_style_bank(std::istream& stream) {
    Reader in(stream);constexpr std::array<unsigned char,8> magic{'C','S','O','B','J','S','T','1'},pipe_magic{'C','S','O','B','J','S','T','2'},device_magic{'C','S','O','B','J','S','T','3'},extended_magic{'C','S','O','B','J','S','T','4'};
    std::array<unsigned char,8> header{};in.bytes(header.data(),header.size());
    if (header!=magic && header!=pipe_magic && header!=device_magic && header!=extended_magic) throw std::invalid_argument("Invalid object style library signature");
    const bool extended_path=header==extended_magic;const bool device_grammar=extended_path || header==device_magic;const bool pipe_grammar=device_grammar || header==pipe_magic;
    ObjectStyleBank bank;GraphicReadBudget budget;
    for (auto& entry:bank) {
        const auto present=in.u8();if (present>1U) throw std::invalid_argument("Invalid object style slot flag");
        if (!present) continue;
        auto name=in.text(128);const Rect reference{in.i32(),in.i32(),in.i32(),in.i32()};
        const auto g=load_graphic(in,false,true,true,true,true,budget,0,false,false,false,false,false,pipe_grammar,device_grammar,extended_path?5U:0U);
        auto style=capture_object_style(g);style.name=std::move(name);style.reference=reference;
        const auto carrier=object_style_carrier(style);
        const auto& actual=g.geometry->contours();const auto& expected=carrier.geometry->contours().front();
        if (actual.size()!=1U || actual.front().cubic || actual.front().nodes.size()!=expected.nodes.size() ||
            g.geometry->nonzero() || !g.visible || !g.text.empty() || g.start.x || g.start.y || g.end.x || g.end.y ||
            g.font_pixels!=carrier.font_pixels || g.orientation!=carrier.orientation || g.boolean_op!=carrier.boolean_op || g.live_text)
            throw std::invalid_argument("Noncanonical object style carrier");
        for (std::size_t i=0;i<expected.nodes.size();++i)
            if (actual.front().nodes[i].x!=expected.nodes[i].x || actual.front().nodes[i].y!=expected.nodes[i].y)
                throw std::invalid_argument("Noncanonical object style geometry");
        entry=std::move(style);
    }
    in.finish();return bank;
}

// Persist named vector definitions under one shared logical object budget.
void write_symbol_bank(std::ostream& stream,const SymbolBank& bank) {
    validate_symbol_bank(bank);
    Writer out(stream);constexpr std::array<unsigned char,8> magic{'C','S','S','Y','M','B','0','1'},rich_magic{'C','S','S','Y','M','B','0','2'},studio_magic{'C','S','S','Y','M','B','0','3'},parametric_magic{'C','S','S','Y','M','B','0','4'},layout_magic{'C','S','S','Y','M','B','0','5'},pipe_magic{'C','S','S','Y','M','B','0','6'},rich_path_magic{'C','S','S','Y','M','B','0','7'},device_magic{'C','S','S','Y','M','B','0','8'},phase_magic{'C','S','S','Y','M','B','0','9'},closed_phase_magic{'C','S','S','Y','M','B','1','0'},reverse_phase_magic{'C','S','S','Y','M','B','1','1'},hidden_phase_magic{'C','S','S','Y','M','B','1','2'},extended_path_magic{'C','S','S','Y','M','B','1','3'};
    // Scan each definition once and retain the maximum required cumulative grammar.
    auto revision=GraphicRevision::Legacy;
    for (const auto& entry:bank) if (entry && revision!=GraphicRevision::ExtendedPath)
        revision=std::max(revision,required_graphic_revision(*entry->source));
    const unsigned phase_grammar=revision>=GraphicRevision::ExtendedPath?5U:revision>=GraphicRevision::HiddenPhase?4U:revision>=GraphicRevision::ReversePhase?3U:revision>=GraphicRevision::ClosedPhase?2U:revision>=GraphicRevision::Phase?1U:0U;
    const bool device_grammar=revision>=GraphicRevision::Device;
    const bool pipe_grammar=revision>=GraphicRevision::Pipe;
    const bool layout=revision>=GraphicRevision::Layout;
    const bool parametric=revision>=GraphicRevision::Parametric;
    const bool studio=revision>=GraphicRevision::Studio;
    const bool rich=revision>=GraphicRevision::Rich;
    const auto& header=phase_grammar==5U?extended_path_magic:phase_grammar==4U?hidden_phase_magic:phase_grammar==3U?reverse_phase_magic:phase_grammar==2U?closed_phase_magic:phase_grammar?phase_magic:device_grammar?device_magic:revision==GraphicRevision::RichPath?rich_path_magic:pipe_grammar?pipe_magic:layout?layout_magic:parametric?parametric_magic:studio?studio_magic:rich?rich_magic:magic;out.bytes(header.data(),header.size());
    for (const auto& entry:bank) {
        out.u8(entry?1U:0U);if (!entry) continue;
        out.text(entry->name);save_graphic(out,*entry->source,true,true,true,true,true,rich,studio,parametric,layout,pipe_grammar,device_grammar,phase_grammar);
    }
    out.finish();
}

// Read one immutable library using the same bounds and checks as project objects.
SymbolBank read_symbol_bank(std::istream& stream) {
    Reader in(stream);constexpr std::array<unsigned char,8> magic{'C','S','S','Y','M','B','0','1'},rich_magic{'C','S','S','Y','M','B','0','2'},studio_magic{'C','S','S','Y','M','B','0','3'},parametric_magic{'C','S','S','Y','M','B','0','4'},layout_magic{'C','S','S','Y','M','B','0','5'},pipe_magic{'C','S','S','Y','M','B','0','6'},rich_path_magic{'C','S','S','Y','M','B','0','7'},device_magic{'C','S','S','Y','M','B','0','8'},phase_magic{'C','S','S','Y','M','B','0','9'},closed_phase_magic{'C','S','S','Y','M','B','1','0'},reverse_phase_magic{'C','S','S','Y','M','B','1','1'},hidden_phase_magic{'C','S','S','Y','M','B','1','2'},extended_path_magic{'C','S','S','Y','M','B','1','3'};
    std::array<unsigned char,8> header{};in.bytes(header.data(),header.size());
    if (header!=magic && header!=rich_magic && header!=studio_magic && header!=parametric_magic && header!=layout_magic && header!=pipe_magic && header!=rich_path_magic && header!=device_magic && header!=phase_magic && header!=closed_phase_magic && header!=reverse_phase_magic && header!=hidden_phase_magic && header!=extended_path_magic) throw std::invalid_argument("Invalid symbol library signature");
    const unsigned phase_grammar=header==extended_path_magic?5U:header==hidden_phase_magic?4U:header==reverse_phase_magic?3U:header==closed_phase_magic?2U:header==phase_magic?1U:0U;const bool device_grammar=phase_grammar || header==device_magic;const bool pipe_grammar=device_grammar || header==pipe_magic || header==rich_path_magic;const bool layout=pipe_grammar || header==layout_magic;const bool parametric=layout || header==parametric_magic;const bool studio=parametric || header==studio_magic;const bool rich=studio || header==rich_magic;
    SymbolBank bank;GraphicReadBudget budget;
    for (auto& entry:bank) {
        const auto present=in.u8();if (present>1U) throw std::invalid_argument("Invalid symbol slot flag");
        if (!present) continue;
        auto name=in.text(128);auto source=load_graphic(in,false,true,true,true,true,budget,0,true,rich,studio,parametric,layout,pipe_grammar,device_grammar,phase_grammar);
        if (!device_grammar && header!=rich_path_magic && required_graphic_revision(source)==GraphicRevision::RichPath) throw std::invalid_argument("Rich path text requires current symbol revision");
        entry=SymbolDefinition{std::move(name),std::make_shared<const Graphic>(std::move(source))};
    }
    in.finish();validate_symbol_bank(bank);return bank;
}

// Preserve editable layers and sparse raster data, never exporting flattened pixels here.
void save_project(Document& document, std::ostream& stream) {
    Writer out(stream);
    // Emit the old format when every opacity is exactly representable in it.
    // Keep old projects byte-compatible unless the new object representation is needed.
    bool extended=false,layer_appearance=false,live_effects=false,spatial_effects=false;
    auto revision=GraphicRevision::Legacy;
    std::size_t mask_blocks=0,logical_masks=0;
    std::vector<LayerFolderPath> folders;
    for (const auto& layer:document.layers_) {
        folders.push_back(layer.folder_path_);if (!layer.folder_path_.empty()) extended=true;
        if (!valid_blend_mode(layer.blend_mode_)) throw std::invalid_argument("Invalid layer blend mode");
        validate_live_effects(layer.live_effects_);
        live_effects|=!layer.live_effects_.empty();
        spatial_effects|=contains_spatial_effects(layer.live_effects_);
        layer_appearance|=layer.blend_mode_!=BlendMode::Normal || static_cast<bool>(layer.coverage_mask_);
        if (layer.coverage_mask_) {
            if (layer.coverage_mask_->width()!=document.width_ || layer.coverage_mask_->height()!=document.height_)
                throw std::invalid_argument("Layer mask canvas mismatch");
            logical_masks+=layer.coverage_mask_->blocks().size();
            const auto count=layer.coverage_mask_->storage_blocks();
            if (count>layer_mask_block_limit-mask_blocks) throw std::length_error("Layer mask storage budget exceeded");
            mask_blocks+=count;
        }
        for (const auto& shape:layer.graphics_) if (revision!=GraphicRevision::ExtendedPath)
            revision=std::max(revision,required_graphic_revision(shape));
    }
    validate_layer_folders(folders);
    extended|=revision>=GraphicRevision::Extended;
    bool advanced=revision>=GraphicRevision::Advanced;
    bool detail=revision>=GraphicRevision::Detail;
    bool bitmap=revision>=GraphicRevision::Bitmap;
    const bool object_appearance=revision>=GraphicRevision::Object;
    const bool rich_text=revision>=GraphicRevision::Rich;
    const bool text_studio=revision>=GraphicRevision::Studio;
    const unsigned phase_grammar=revision>=GraphicRevision::ExtendedPath?5U:revision>=GraphicRevision::HiddenPhase?4U:revision>=GraphicRevision::ReversePhase?3U:revision>=GraphicRevision::ClosedPhase?2U:revision>=GraphicRevision::Phase?1U:0U;
    const bool device_grammar=revision>=GraphicRevision::Device;
    const bool pipe_grammar=revision>=GraphicRevision::Pipe;
    const bool layout=revision>=GraphicRevision::Layout;
    const bool parametric=revision>=GraphicRevision::Parametric;
    if (object_appearance) spatial_effects=live_effects=true;
    if (live_effects) layer_appearance=true;
    if (layer_appearance) extended=advanced=detail=bitmap=true;
    const bool precise=extended || document.pixel_selection_ || std::any_of(document.layers_.begin(),document.layers_.end(),
        [](const Layer& layer) { return layer.opacity_%200U!=0U; });
    const auto& magic=phase_grammar==5U?extended_path_signature:phase_grammar==4U?hidden_phase_signature:phase_grammar==3U?reverse_phase_signature:phase_grammar==2U?closed_phase_signature:phase_grammar?phase_signature:device_grammar?device_signature:revision==GraphicRevision::RichPath?rich_path_signature:pipe_grammar?pipe_signature:layout?layout_signature:parametric?parametric_signature:text_studio?text_studio_signature:rich_text?rich_text_signature:object_appearance?object_appearance_signature:spatial_effects?spatial_effect_signature:live_effects?live_effect_signature:layer_appearance?layer_appearance_signature:bitmap?bitmap_signature:detail?detail_signature:advanced?appearance_signature:extended?vector_signature:document.pixel_selection_?selection_signature:precise?signature:previous_signature;
    if (document.metadata_!=ExportMetadata{}) {
        document.metadata_.validate();
        const bool extended=document.metadata_.editorial();
        const auto& envelope=extended?editorial_signature:metadata_signature;
        out.bytes(envelope.data(),envelope.size());
        out.u8(document.metadata_.edit?1U:0U);
        for (std::size_t i=0;i<(extended?ExportMetadata::Count:ExportMetadata::Headline);++i) out.text(document.metadata_.text[i]);
    }
    const auto frame=document.canvas_bounds();
    if (frame.x || frame.y || frame.w!=document.width_ || frame.h!=document.height_ || document.canvas_color()) {
        out.bytes(canvas_signature.data(),canvas_signature.size());
        out.u32(static_cast<unsigned>(frame.x));out.u32(static_cast<unsigned>(frame.y));
        out.u32(static_cast<unsigned>(frame.w));out.u32(static_cast<unsigned>(frame.h));
        out.u32(document.canvas_color());
    }
    const bool shared_masks=logical_masks>layer_mask_block_limit ||
        (document.pixel_selection_ && document.pixel_selection_->blocks().size()>PixelSelection::block_limit);
    if (shared_masks) out.bytes(shared_mask_signature.data(),shared_mask_signature.size());
    out.bytes(magic.data(), magic.size());
    out.u32(static_cast<unsigned>(document.width_));
    out.u32(static_cast<unsigned>(document.height_));
    out.u16(static_cast<unsigned>(document.layers_.size()));
    out.u16(static_cast<unsigned>(document.selected_));
    for (auto& layer : document.layers_) {
        out.u8(static_cast<unsigned>(layer.kind_));
        out.u8(layer.visible_ ? 1U : 0U);
        if (precise) out.u16(layer.opacity_); else out.u8(layer.opacity_/200U);
        out.text(layer.name_);
        if (extended) {
            out.u8(static_cast<unsigned>(layer.folder_path_.size()));
            for (const auto& name:layer.folder_path_) out.text(name);
        }
        if (layer_appearance) {
            out.u8(static_cast<unsigned>(layer.blend_mode_));out.u8(layer.coverage_mask_?1U:0U);
            if (layer.coverage_mask_) save_mask(out,*layer.coverage_mask_,shared_masks);
        }
        if (live_effects) {
            out.u8(static_cast<unsigned>(layer.live_effects_.size()));
            for (const auto& effect:layer.live_effects_) {
                out.u8(static_cast<unsigned>(effect.kind));out.u16(effect.amount);out.u8(effect.enabled?1U:0U);
                if (spatial_effects) {
                    out.u8(effect.spatial?spatial_record_tag(*effect.spatial):0U);
                    if (effect.spatial) {
                        save_spatial_payload(out,*effect.spatial);
                    }
                }
            }
        }
        if (layer.kind_ == LayerKind::Vector) {
            out.u32(static_cast<std::uint32_t>(layer.graphics_.size()));
            if (magic!=rich_path_signature && magic!=device_signature && magic!=phase_signature) for (const auto& shape:layer.graphics_)
                if (required_graphic_revision(shape)==GraphicRevision::RichPath) throw std::invalid_argument("Rich path text requires current project revision");
            validate_graphics(layer.graphics_);
            for (const auto& graphic : layer.graphics_) save_graphic(out,graphic,extended,advanced,detail,bitmap,object_appearance,rich_text,text_studio,parametric,layout,pipe_grammar,device_grammar,phase_grammar);
        } else {
            auto tiles = layer.image().written_tiles();
            std::vector<Point> nonempty;
            nonempty.reserve(tiles.size());
            for (const auto coord : tiles) {
                const auto& pixels = layer.image().tile(coord.x, coord.y);
                if (std::any_of(pixels.begin(), pixels.end(), [](Pixel p) { return p != 0; }))
                    nonempty.push_back(coord);
            }
            out.u32(static_cast<std::uint32_t>(nonempty.size()));
            for (const auto coord : nonempty) {
                out.u16(static_cast<unsigned>(coord.x)); out.u16(static_cast<unsigned>(coord.y));
                const auto [method, packed] = encode_tile(layer.image().tile(coord.x, coord.y));
                out.u8(method);
                out.u32(static_cast<std::uint32_t>(packed.size()));
                out.bytes(packed.data(), packed.size());
            }
        }
    }
    if (extended) out.u8(document.pixel_selection_?1U:0U);
    if (document.pixel_selection_) save_mask(out,*document.pixel_selection_,shared_masks);
    out.finish();
}

// Load and validate the entire project into a new document before publication.
Document load_project(std::istream& stream) {
    Reader in(stream);
    std::array<unsigned char, 8> magic{};
    in.bytes(magic.data(), magic.size());
    ExportMetadata metadata;
    if (magic==metadata_signature || magic==editorial_signature) {
        const bool extended=magic==editorial_signature;
        const auto enabled=in.u8();
        if (enabled>1U) throw std::invalid_argument("Invalid project metadata policy");
        metadata.edit=enabled!=0U;
        for (std::size_t i=0;i<(extended?ExportMetadata::Count:ExportMetadata::Headline);++i) metadata.text[i]=in.text(ExportMetadata::field_limit);
        metadata.validate();
        in.bytes(magic.data(),magic.size());
    }
    std::optional<Rect> frame;Pixel canvas_color=0;
    if (magic==canvas_signature) {
        const auto x=in.u32(),y=in.u32(),w=in.u32(),h=in.u32();canvas_color=in.u32();
        if (x>static_cast<unsigned>(max_dimension) || y>static_cast<unsigned>(max_dimension) ||
            !w || !h || w>static_cast<unsigned>(max_dimension) || h>static_cast<unsigned>(max_dimension))
            throw std::invalid_argument("Invalid logical canvas envelope");
        frame=Rect{static_cast<int>(x),static_cast<int>(y),static_cast<int>(w),static_cast<int>(h)};
        in.bytes(magic.data(),magic.size());
    }
    const bool shared_masks=magic==shared_mask_signature;
    if (shared_masks) in.bytes(magic.data(),magic.size());
    if (magic != extended_path_signature && magic != hidden_phase_signature && magic != reverse_phase_signature && magic != closed_phase_signature && magic != phase_signature && magic != device_signature && magic != rich_path_signature && magic != pipe_signature && magic != layout_signature && magic != parametric_signature && magic != text_studio_signature && magic != rich_text_signature && magic != object_appearance_signature && magic != spatial_effect_signature && magic != live_effect_signature && magic != layer_appearance_signature && magic != bitmap_signature && magic != detail_signature && magic != appearance_signature && magic != vector_signature && magic != selection_signature && magic != signature && magic != previous_signature && magic != legacy_signature)
        throw std::runtime_error("Unsupported editable project signature");
    const bool legacy = magic == legacy_signature;
    const unsigned phase_grammar=magic==extended_path_signature?5U:magic==hidden_phase_signature?4U:magic==reverse_phase_signature?3U:magic==closed_phase_signature?2U:magic==phase_signature?1U:0U;
    const bool device_grammar=phase_grammar || magic==device_signature;
    const bool pipe_grammar=device_grammar || magic==pipe_signature || magic==rich_path_signature;
    const bool layout=pipe_grammar || magic==layout_signature;
    const bool parametric=layout || magic==parametric_signature;
    const bool text_studio=parametric || magic==text_studio_signature;
    const bool rich_text=text_studio || magic==rich_text_signature;
    const bool object_appearance=rich_text || magic==object_appearance_signature;
    const bool spatial_effects=object_appearance || magic==spatial_effect_signature;
    const bool live_effects=spatial_effects || magic==live_effect_signature;
    const bool layer_appearance=live_effects || magic==layer_appearance_signature;
    const bool bitmap=layer_appearance || magic==bitmap_signature;
    const bool detail=bitmap || magic==detail_signature;
    const bool advanced=detail || magic==appearance_signature;
    const bool extended=advanced || magic==vector_signature;
    const auto width = in.u32(), height = in.u32();
    const auto count = in.u16(), selected = in.u16();
    if (width == 0 || height == 0 || width > static_cast<unsigned>(max_dimension) ||
        height > static_cast<unsigned>(max_dimension) ||
        count == 0 || count > max_layers || selected >= count)
        throw std::runtime_error("Project dimensions or layer count invalid");
    Document document(static_cast<int>(width), static_cast<int>(height));
    document.metadata_=std::move(metadata);
    if (frame) document.set_canvas(*frame,canvas_color,false);
    document.layers_.clear();
    std::size_t remaining_masks=layer_mask_block_limit;
    for (unsigned l = 0; l < count; ++l) {
        const auto kind = static_cast<LayerKind>(in.u8());
        const auto visible = in.u8();
        const unsigned opacity = (extended || magic == signature || magic == selection_signature) ? in.u16() : in.u8() * 200U;
        if ((kind != LayerKind::Raster && kind != LayerKind::Vector) || visible > 1 || opacity > 51000U)
            throw std::runtime_error("Invalid project layer header");
        auto name = in.text(128);
        document.layers_.emplace_back(kind, static_cast<int>(width), static_cast<int>(height), std::move(name));
        Layer& layer = document.layers_.back();
        layer.visible_ = visible != 0;
        layer.opacity_ = opacity;
        if (extended) {
            const auto depth=in.u8();if (depth>8U) throw std::runtime_error("Layer folder depth exceeded");
            for (unsigned i=0;i<depth;++i) layer.folder_path_.push_back(in.text(64));
        }
        if (layer_appearance) {
            layer.set_blend_mode(static_cast<BlendMode>(in.u8()));
            const auto present=in.u8();if (present>1U) throw std::runtime_error("Invalid layer mask presence flag");
            if (present) layer.set_coverage_mask(load_mask(in,width,height,remaining_masks,shared_masks));
        }
        if (live_effects) {
            const auto count_effects=in.u8();
            if (count_effects>live_effect_limit) throw std::runtime_error("Live effect count exceeds limit");
            layer.live_effects_.reserve(count_effects);
            for (unsigned i=0;i<count_effects;++i) {
                const auto kind_effect=in.u8();const auto amount=in.u16();const auto enabled=in.u8();
                // Bound the enum before converting from untrusted bytes.
                if (kind_effect>static_cast<unsigned>(Effect::Saturate) || enabled>1U)
                    throw std::runtime_error("Invalid live effect record");
                LiveEffect effect{static_cast<Effect>(kind_effect),amount,enabled!=0U};
                if (spatial_effects) {
                    const auto spatial=in.u8();
                    if (spatial) effect.spatial=load_spatial_payload(in,spatial);
                }
                layer.live_effects_.push_back(effect);
            }
            validate_live_effects(layer.live_effects_);
        }
        const auto items = in.u32();
        if (kind == LayerKind::Vector) {
            if (items > max_graphics_per_layer) throw std::runtime_error("Too many graphic objects");
            GraphicReadBudget budget;
            for (std::uint32_t i = 0; i < items; ++i) layer.graphics_.push_back(load_graphic(in,legacy,extended,advanced,detail,bitmap,budget,0,object_appearance,rich_text,text_studio,parametric,layout,pipe_grammar,device_grammar,phase_grammar));
            if (magic!=rich_path_signature && magic!=device_signature && magic!=phase_signature) for (const auto& shape:layer.graphics_)
                if (required_graphic_revision(shape)==GraphicRevision::RichPath) throw std::invalid_argument("Rich path text requires current project revision");
            validate_graphics(layer.graphics_);
        } else {
            const unsigned tx = (width + tile_side - 1U) / tile_side;
            const unsigned ty = (height + tile_side - 1U) / tile_side;
            if (items > tx * ty) throw std::runtime_error("Too many raster tiles");
            std::set<std::uint32_t> occupied;
            // Reuse one heap-backed tile for the whole layer; no 256-KiB stack temporary.
            auto scratch = std::make_unique<Tile>();
            for (std::uint32_t i = 0; i < items; ++i) {
                const auto x = in.u16(), y = in.u16();
                const auto method = in.u8(), bytes = in.u32();
                if (x >= tx || y >= ty || !occupied.insert(y * tx + x).second ||
                    bytes == 0 || bytes > sizeof(Tile))
                    throw std::runtime_error("Invalid or repeated raster tile");
                std::vector<unsigned char> packed(bytes);
                in.bytes(packed.data(), packed.size());
                decode_tile(method, packed, *scratch);
                layer.image().write_tile(static_cast<int>(x), static_cast<int>(y), *scratch);
            }
        }
    }
    std::vector<LayerFolderPath> folders;
    for (const auto& layer:document.layers_) folders.push_back(layer.folder_path_);
    validate_layer_folders(folders);
    document.selected_ = selected;
    unsigned has_selection=magic==selection_signature?1U:0U;
    if (extended) has_selection=in.u8();
    if (has_selection>1U) throw std::runtime_error("Invalid selection presence flag");
    if (has_selection) {
        std::size_t remaining=PixelSelection::block_limit;
        document.pixel_selection_=load_mask(in,width,height,remaining,shared_masks);
    }
    in.finish();
    return document;
}

} // namespace cs
