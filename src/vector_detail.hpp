#pragma once

#include <utility>
#include "vector_edit.hpp"
#include "curve_width.hpp"
#include <charconv>
#include <string_view>
#include <system_error>

namespace cs {
// Address a leaf relative to the selected top-level object, through pass-through groups.
using ObjectAddress=std::vector<std::size_t>;

// Borrow a selected descendant; never enter a Boolean operand implicitly.
[[nodiscard]] inline const Graphic* object_at(const Graphic& root,std::span<const std::size_t> path) noexcept {
    const Graphic* p=&root;
    for (const auto i:path) {
        if (p->kind!=GraphicKind::Group || !p->children || i>=p->children->size()) return nullptr;
        p=&(*p->children)[i];
    }
    return p;
}
// Return the foremost painted leaf of a group, or the container itself if not a group.
[[nodiscard]] inline ObjectAddress hit_descendant(const Graphic& root,int x,int y) {
    ObjectAddress result;const Graphic* p=&root;
    while (p->kind==GraphicKind::Group && p->children) {
        bool found=false;
        for (std::size_t i=p->children->size();i>0;--i) {
            const auto& child=(*p->children)[i-1U];
            if (!child.locked && (graphic_pixel(child,x,y)>>24U)!=0U) {
                result.push_back(i-1U);p=&child;found=true;break;
            }
        }
        if (!found) break;
    }
    return result;
}
// Reflow a live baseline group after editing its guide or a styled run.
[[nodiscard]] inline Graphic reflow_live_text(std::vector<Graphic> children,LiveTextLayout layout);
// Replace one descendant transactionally, rebuilding immutable ancestor bounds.
[[nodiscard]] inline Graphic replace_descendant(const Graphic& root,std::span<const std::size_t> path,Graphic replacement) {
    if (path.empty()) {validate_graphic(replacement);return replacement;}
    if (!object_at(root,path)) throw std::out_of_range("Invalid group object address");
    auto children=*root.children;
    children[path.front()]=replace_descendant(children[path.front()],path.subspan(1),std::move(replacement));
    Graphic result;
    if (root.live_text) {
        const auto& before=(*root.children)[path.front()];const auto& after=children[path.front()];
        if (path.front()>0U) {
            if (!after.typography || !after.typography->shaped_glyphs || !after.typography->guide) throw std::invalid_argument("Ungroup the linked text before detaching or converting a run");
            const auto m=after.typography->placement,n=root.live_text->placement;
            if (m.a!=n.a || m.b!=n.b || m.c!=n.c || m.d!=n.d || m.e!=n.e || m.f!=n.f) throw std::invalid_argument("Transform the whole linked group instead of an individual text run");
            if (after.typography->guide!=before.typography->guide || after.typography->guide_offset!=before.typography->guide_offset || after.typography->baseline_offset!=before.typography->baseline_offset || after.typography->alignment!=0U) throw std::invalid_argument("Edit the linked group's shared baseline layout instead");
        }
        if (before.geometry!=after.geometry || (path.front()>0U && before.typography->shaped_glyphs!=after.typography->shaped_glyphs)) {
            for (std::size_t i=1;i<children.size();++i) if (children[i].locked) throw std::invalid_argument("Unlock linked runs before reflowing text");
            result=reflow_live_text(std::exchange(children,{}),*root.live_text);
        } else {result=group_graphic(std::exchange(children,{}));result.live_text=root.live_text;}
    } else result=group_graphic(std::exchange(children,{}));
    result.visible=root.visible;result.locked=root.locked;result.object_appearance=root.object_appearance;validate_graphic(result);return result;
}
// Protect a leaf or group from mutations if it or an ancestor is locked.
inline void require_object_editable(const Graphic& root,std::span<const std::size_t> address={}) {
    const Graphic* current=&root;
    for (const auto i:address) {
        if (current->locked || !current->visible) throw std::invalid_argument("Object ancestor is locked or hidden");
        if (current->kind!=GraphicKind::Group || !current->children || i>=current->children->size()) throw std::out_of_range("Invalid object address");
        current=&(*current->children)[i];
    }
    if (!current->visible || contains_locked_object(*current)) throw std::invalid_argument("Object is hidden, locked, or contains a locked descendant");
}
// Change presentation flags without changing geometry; require unlocked visible ancestors for child edits.
[[nodiscard]] inline Graphic set_object_state(const Graphic& root,std::span<const std::size_t> address,bool visible,bool locked) {
    const Graphic* current=&root;
    for (const auto i:address) {
        if (current->locked || !current->visible) throw std::invalid_argument("Show and unlock the containing group first");
        if (current->kind!=GraphicKind::Group || !current->children || i>=current->children->size()) throw std::out_of_range("Invalid object address");
        current=&(*current->children)[i];
    }
    auto next=*current;next.visible=visible;next.locked=locked;return replace_descendant(root,address,std::move(next));
}
// Cycle through all painted top-level objects under a point in front-to-back order.
[[nodiscard]] inline std::optional<std::size_t> hit_behind(std::span<const Graphic> objects,int x,int y,std::optional<std::size_t> previous={}) noexcept {
    std::optional<std::size_t> front;
    for (std::size_t i=objects.size();i>0;--i) {
        if (objects[i-1U].locked || (graphic_pixel(objects[i-1U],x,y)>>24U)==0U) continue;
        if (!front) front=i-1U;
        if (!previous || i-1U<*previous) return i-1U;
    }
    return front;
}
// Require a sorted, unique index set inside the borrowed layer.
inline void validate_object_set(std::span<const Graphic> objects,std::span<const std::size_t> ids,std::size_t minimum=1) {
    if (ids.size()<minimum || ids.size()>objects.size()) throw std::invalid_argument("Not enough selected objects");
    for (std::size_t i=0;i<ids.size();++i)
        if (ids[i]>=objects.size() || (i && ids[i]<=ids[i-1U])) throw std::invalid_argument("Invalid or repeated object index");
}
// Apply optional root flags atomically; descendants and unselected objects stay unchanged.
[[nodiscard]] inline bool set_object_states(std::vector<Graphic>& objects,std::span<const std::size_t> ids,
                                           std::optional<bool> visible,std::optional<bool> locked) {
    validate_object_set(objects,ids);
    bool changed=false;
    for (const auto i:ids) changed=changed || (visible && objects[i].visible!=*visible) || (locked && objects[i].locked!=*locked);
    if (!changed) return false;
    auto next=objects;
    for (const auto i:ids) {
        if (visible) next[i].visible=*visible;
        if (locked) next[i].locked=*locked;
    }
    validate_graphics(next);objects.swap(next);return true;
}
// Group arbitrary objects at the foremost selected stacking position; retain each relative order.
[[nodiscard]] inline std::pair<std::vector<Graphic>,std::size_t> group_set(std::vector<Graphic> objects,std::span<const std::size_t> ids) {
    validate_object_set(objects,ids,2);for (const auto i:ids) require_object_editable(objects[i]);std::vector<Graphic> children;children.reserve(ids.size());
    std::vector<Graphic> result;result.reserve(objects.size()-ids.size()+1U);
    std::size_t j=0,index=0;
    for (std::size_t i=0;i<objects.size();++i) {
        if (j<ids.size() && ids[j]==i) {
            children.push_back(std::move(objects[i]));++j;
            if (j==ids.size()) {index=result.size();result.push_back(group_graphic(std::exchange(children,{})));}
        } else result.push_back(std::move(objects[i]));
    }
    validate_graphics(result);return {std::exchange(result,{}),index};
}
// Align only selected objects, leaving the positions and order of all other objects intact.
[[nodiscard]] inline std::vector<Graphic> align_set(std::vector<Graphic> objects,std::span<const std::size_t> ids,VectorAlign operation) {
    validate_object_set(objects,ids,2);for (const auto i:ids) require_object_editable(objects[i]);std::vector<Graphic> selected;selected.reserve(ids.size());
    for (const auto i:ids) selected.push_back(objects[i]);
    selected=align_range(std::exchange(selected,{}),0,ids.size()-1U,operation);
    for (std::size_t j=0;j<ids.size();++j) objects[ids[j]]=std::move(selected[j]);
    validate_graphics(objects);return objects;
}
// Move a selected set as one edit, retaining all other geometry and stacking order.
[[nodiscard]] inline std::vector<Graphic> translate_set(std::vector<Graphic> objects,std::span<const std::size_t> ids,Point delta) {
    validate_object_set(objects,ids);
    for (const auto i:ids) require_object_editable(objects[i]);
    for (const auto i:ids) objects[i]=translate_graphic(std::move(objects[i]),delta);
    validate_graphics(objects);return objects;
}
// Interpret a cubic handle gesture as corner, smooth (preserve opposite length), or symmetric.
enum class HandleMode {Corner,Smooth,Symmetric};
// Move an anchor with its adjacent handles, or move a handle with optional tangent continuity.
[[nodiscard]] inline Graphic edit_tangent(Graphic g,std::size_t contour,std::size_t index,VectorPoint position,HandleMode mode) {
    if (g.typography) throw std::invalid_argument("Convert text to paths before node editing");
    g=as_vector_path(std::move(g));auto paths=g.geometry->contours();
    if (contour>=paths.size() || index>=paths[contour].nodes.size() || !valid_vector_point(position) || mode>HandleMode::Symmetric)
        throw std::invalid_argument("Invalid tangent edit");
    auto& c=paths[contour];auto& v=c.nodes;const auto old=v[index];
    if (old.x==position.x && old.y==position.y) return g;
    require_stroke_rebuild_allowed(*g.geometry);
    if (c.cubic) {
        // A duplicated final anchor represents the same closed-path endpoint.
        const bool shared=c.closed && v.front().x==v.back().x && v.front().y==v.back().y;
        const std::size_t last=v.size()-1U;
        if (index%3U==0U) {
            const VectorPoint delta{position.x-old.x,position.y-old.y};
            // Shift one adjacent control by the anchor displacement.
            const auto shift=[&](std::size_t i) {v[i].x+=delta.x;v[i].y+=delta.y;};
            if (index>0U) shift(index-1U);
            if (index<last) shift(index+1U);
            if (shared && index==0U) {v[last]=position;shift(last-1U);}
            if (shared && index==last) {v[0]=position;shift(1U);}
        } else if (mode!=HandleMode::Corner) {
            const std::size_t anchor=index%3U==1U?index-1U:index+1U;
            std::optional<std::size_t> opposite;
            if (index%3U==1U) {if (anchor>0U) opposite=anchor-1U;else if (shared) opposite=last-1U;}
            else {if (anchor<last) opposite=anchor+1U;else if (shared) opposite=1U;}
            if (opposite) {
                const auto a=v[anchor],b=v[*opposite];const double dx=position.x-a.x,dy=position.y-a.y;
                const double length=std::hypot(dx,dy);
                if (mode==HandleMode::Symmetric) v[*opposite]={a.x-dx,a.y-dy};
                else if (length>0.0) {const double ratio=std::hypot(b.x-a.x,b.y-a.y)/length;v[*opposite]={a.x-dx*ratio,a.y-dy*ratio};}
            }
        }
    }
    v[index]=position;g.geometry=make_vector_geometry(std::move(paths),g.geometry->nonzero());g.bounds=g.geometry->bounds();validate_graphic(g);return g;
}
// Reflect a bounded pixel-space tangent about its anchor without narrowing overflow.
[[nodiscard]] inline Point reflected_pen_handle(Point anchor,Point handle) {
    const auto x=2LL*anchor.x-handle.x,y=2LL*anchor.y-handle.y;
    if (x<-200000LL || x>200000LL || y<-200000LL || y>200000LL) throw std::invalid_argument("Pen handle exceeds coordinate budget");
    return {static_cast<int>(x),static_cast<int>(y)};
}
// Append an anchor and its symmetric tangent to a canonical cubic draft.
inline void append_pen_anchor(std::vector<Point>& points,Point& first_incoming,Point& outgoing,Point anchor,Point tangent) {
    if (!valid_vector_point({static_cast<double>(anchor.x)+0.5,static_cast<double>(anchor.y)+0.5}) ||
        !valid_vector_point({static_cast<double>(tangent.x)+0.5,static_cast<double>(tangent.y)+0.5})) throw std::invalid_argument("Invalid pen anchor");
    const auto incoming=reflected_pen_handle(anchor,tangent);
    if (points.empty()) {points.push_back(anchor);first_incoming=incoming;}
    else {
        if ((points.size()-1U)%3U!=0U || points.size()>vector_node_limit-3U) throw std::length_error("Pen draft exceeds control budget");
        points.insert(points.end(),{outgoing,incoming,anchor});
    }
    outgoing=tangent;
}
// Finish a tangent pen draft with an optional continuous cubic closing segment.
[[nodiscard]] inline VectorGeometryPtr finish_tangent_pen(std::span<const Point> points,Point first_incoming,Point outgoing,bool closed) {
    if (points.size()<4U || (points.size()-1U)%3U!=0U || points.size()>vector_node_limit-(closed?3U:0U)) throw std::invalid_argument("Incomplete tangent pen path");
    VectorContour path;path.cubic=true;path.closed=closed;path.nodes.reserve(points.size()+(closed?3U:0U));
    for (const auto p:points) path.nodes.push_back({p.x+0.5,p.y+0.5});
    if (closed) for (const auto p:{outgoing,first_incoming,points.front()}) path.nodes.push_back({p.x+0.5,p.y+0.5});
    return make_vector_geometry({std::move(path)});
}
// Split one open contour, retaining cubic controls, source stroke phase and style.
[[nodiscard]] inline std::pair<Graphic,Graphic> knife_split(Graphic g,std::size_t segment,double t) {
    validate_graphic(g);require_object_editable(g);
    if (g.typography || !std::isfinite(t) || !(t>0.0 && t<1.0)) throw std::invalid_argument("Invalid knife parameter or text object");
    g=as_vector_path(std::move(g));if (g.geometry->contours().size()!=1U || g.geometry->contours().front().closed)
        throw std::invalid_argument("Knife requires a single open contour");
    const auto& c=g.geometry->contours().front();const auto& v=c.nodes;
    VectorContour left{c.cubic,false,{}},right{c.cubic,false,{}};
    // Interpolate an exact De Casteljau level without integer quantization.
    const auto mix=[t](VectorPoint a,VectorPoint b) {return VectorPoint{std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t)};};
    if (c.cubic) {
        if (segment>=(v.size()-1U)/3U) throw std::out_of_range("Invalid knife segment");
        const auto i=3U*segment;const auto ab=mix(v[i],v[i+1U]),bc=mix(v[i+1U],v[i+2U]),cd=mix(v[i+2U],v[i+3U]);
        const auto abc=mix(ab,bc),bcd=mix(bc,cd),m=mix(abc,bcd);
        left.nodes.assign(v.begin(),v.begin()+static_cast<std::ptrdiff_t>(i+1U));left.nodes.insert(left.nodes.end(),{ab,abc,m});
        right.nodes={m,bcd,cd,v[i+3U]};right.nodes.insert(right.nodes.end(),v.begin()+static_cast<std::ptrdiff_t>(i+4U),v.end());
    } else {
        if (segment>=v.size()-1U) throw std::out_of_range("Invalid knife segment");
        const auto m=mix(v[segment],v[segment+1U]);left.nodes.assign(v.begin(),v.begin()+static_cast<std::ptrdiff_t>(segment+1U));left.nodes.push_back(m);
        right.nodes.push_back(m);right.nodes.insert(right.nodes.end(),v.begin()+static_cast<std::ptrdiff_t>(segment+1U),v.end());
    }
    std::vector<WidthStop> left_profile,right_profile;
    if (!g.width_profile.empty() && !c.cubic) {
        const auto& lengths=g.geometry->arc_lengths().front();
        if (!(lengths.back()>0) || !(lengths[segment+1U]>lengths[segment])) throw std::invalid_argument("Knife width interval has zero length");
        const double cut=std::lerp(lengths[segment],lengths[segment+1U],t)/lengths.back()*65535.0;
        left_profile=slice_width_profile(g.width_profile,0,cut);
        right_profile=slice_width_profile(g.width_profile,cut,65535);
    }
    const auto nonzero=g.geometry->nonzero();
    auto lg=make_vector_geometry({std::move(left)},nonzero),rg=make_vector_geometry({std::move(right)},nonzero);
    const bool device=g.bitmap_brush && g.bitmap_brush->device;
    const bool phase=g.bitmap_brush || g.stroke_pattern!=StrokePattern::Solid || g.geometry->stroke_lineage();
    const auto source_width=g.width_profile;
    const auto source_device=device?g.bitmap_brush->device:std::shared_ptr<const BitmapDeviceProfile>{};
    std::shared_ptr<const BitmapDeviceProfile> left_device,right_device;
    std::vector<curve_width::Range> l,r;
    if (c.cubic && (!g.width_profile.empty() || device || phase)) {
        for (std::size_t i=0;i<segment;++i) l.push_back({i,0,1});
        l.push_back({segment,0,t});r.push_back({segment,t,1});
        for (std::size_t i=segment+1U;i<(v.size()-1U)/3U;++i) r.push_back({i,0,1});
        if (!g.width_profile.empty()) {
            const auto source=curve_width::arc_map(*g.geometry,0);
            left_profile=curve_width::remap(g.width_profile,source,*lg,l);
            right_profile=curve_width::remap(g.width_profile,source,*rg,r);
        }
        if (device) {
            const auto source=curve_width::arc_map(*g.geometry,0,{},1.0);
            left_device=curve_width::remap_device(g.bitmap_brush->device,source,*lg,l);
            right_device=curve_width::remap_device(g.bitmap_brush->device,source,*rg,r);
        }
    }
    const auto original_geometry=g.geometry;
    Graphic a=g,b=std::move(g);a.geometry=std::move(lg);b.geometry=std::move(rg);
    a.width_profile=std::move(left_profile);b.width_profile=std::move(right_profile);
    if (device && left_device) {
        a.bitmap_brush->device=std::move(left_device);b.bitmap_brush->device=std::move(right_device);
    } else if (device) {
        const auto& lengths=original_geometry->arc_lengths().front();
        if (!(lengths.back()>0) || !(lengths[segment+1U]>lengths[segment])) throw std::invalid_argument("Knife device interval has zero length");
        const double cut=std::lerp(lengths[segment],lengths[segment+1U],t)/lengths.back();
        const auto profile=a.bitmap_brush->device;
        a.bitmap_brush->device=slice_bitmap_device(profile,0,cut);b.bitmap_brush->device=slice_bitmap_device(profile,cut,1);
    }
    if (phase) {
        double cut=0;
        if (!c.cubic) {
            const auto& lengths=original_geometry->arc_lengths().front();
            cut=std::lerp(lengths[segment],lengths[segment+1U],t);
        }
        a.geometry=curve_width::retain_stroke_phase(*original_geometry,0,a.geometry,l,0,cut,source_width,source_device,
            a.width_profile,device?a.bitmap_brush->device:std::shared_ptr<const BitmapDeviceProfile>{});
        b.geometry=curve_width::retain_stroke_phase(*original_geometry,0,b.geometry,r,cut,original_geometry->arc_lengths().front().back(),source_width,source_device,
            b.width_profile,device?b.bitmap_brush->device:std::shared_ptr<const BitmapDeviceProfile>{});
    }
    a.bounds=a.geometry->bounds();b.bounds=b.geometry->bounds();a.filled=b.filled=false;validate_graphic(a);validate_graphic(b);return {std::move(a),std::move(b)};
}
// Smoothly displace path controls within a circular freeform brush footprint.
[[nodiscard]] inline Graphic reshape_path(Graphic g,VectorPoint center,VectorPoint delta,double radius) {
    if (g.typography || !valid_vector_point(center) || !valid_vector_point(delta) || !std::isfinite(radius) || radius<1.0 || radius>100000.0)
        throw std::invalid_argument("Invalid reshape brush");
    g=as_vector_path(std::move(g));require_stroke_rebuild_allowed(*g.geometry);auto paths=g.geometry->contours();
    for (auto& c:paths) for (auto& p:c.nodes) {
        const double q=std::hypot(p.x-center.x,p.y-center.y)/radius;
        if (q<1.0) {const double f=(1-q)*(1-q)*(1+2*q);p.x+=delta.x*f;p.y+=delta.y*f;}
    }
    g.geometry=make_vector_geometry(std::move(paths),g.geometry->nonzero());g.bounds=g.geometry->bounds();validate_graphic(g);return g;
}
// A visible layer/folder row with an unambiguous original stack interval.
struct FolderRow {LayerFolderPath path;std::size_t first=0,last=0;bool folder=false,collapsed=false;};
// Derive a front-to-back expandable tree without changing the persistent layer stack.
[[nodiscard]] inline std::vector<FolderRow> folder_rows(std::span<const LayerFolderPath> paths,std::span<const LayerFolderPath> collapsed) {
    validate_layer_folders(paths);std::vector<FolderRow> rows;LayerFolderPath previous;
    for (std::size_t n=paths.size();n>0;) {
        const auto& path=paths[n-1U];std::size_t same=0;
        while (same<previous.size() && same<path.size() && previous[same]==path[same]) ++same;
        bool skip=false;
        for (std::size_t depth=same+1U;depth<=path.size();++depth) {
            LayerFolderPath prefix(path.begin(),path.begin()+static_cast<std::ptrdiff_t>(depth));std::size_t first=n-1U;
            while (first>0U && paths[first-1U].size()>=depth && std::equal(prefix.begin(),prefix.end(),paths[first-1U].begin())) --first;
            const bool closed=std::find(collapsed.begin(),collapsed.end(),prefix)!=collapsed.end();
            rows.push_back({prefix,first,n-1U,true,closed});
            if (closed) {n=first;previous=std::move(prefix);skip=true;break;}
        }
        if (!skip) {rows.push_back({path,n-1U,n-1U,false,false});previous=path;--n;}
    }
    return rows;
}
// Piecewise linear arc-length table over the existing bounded curve tessellation.
class BaselineGuide {
public:
    // Remove consecutive duplicate samples before accumulating segment lengths.
    explicit BaselineGuide(const VectorGeometry& guide) {
        if (guide.contours().size()!=1U || guide.contours().front().closed) throw std::invalid_argument("Text requires one open baseline");
        for (const auto p:guide.samples().front()) {
            if (points_.empty()) {points_.push_back(p);lengths_.push_back(0);continue;}
            const auto q=points_.back();const double d=std::hypot(p.x-q.x,p.y-q.y);
            if (d>0.0) {points_.push_back(p);lengths_.push_back(lengths_.back()+d);}
        }
        if (points_.size()<2U) throw std::invalid_argument("Text baseline has zero length");
    }
    // Return the sampled path length in image pixels.
    [[nodiscard]] double length() const noexcept {return lengths_.back();}
    // Find a local tangent frame; distance and normal offset are in image pixels.
    [[nodiscard]] VectorAffine frame(double distance,double normal) const {
        if (!std::isfinite(distance) || distance<0 || distance>length() || !std::isfinite(normal)) throw std::invalid_argument("Text does not fit baseline");
        const auto at=std::upper_bound(lengths_.begin(),lengths_.end(),distance);
        const std::size_t i=at==lengths_.end()?lengths_.size()-2U:static_cast<std::size_t>(at-lengths_.begin()-1);
        const double len=lengths_[i+1U]-lengths_[i];const auto a=points_[i],b=points_[i+1U];
        const double u=(b.x-a.x)/len,v=(b.y-a.y)/len,d=distance-lengths_[i];
        return {u,v,-v,u,a.x+d*u-normal*v,a.y+d*v+normal*u};
    }
private:
    std::vector<VectorPoint> points_;
    std::vector<double> lengths_;
};
// Place glyphs rigidly at advance midpoints, preserving all original cubic controls.
[[nodiscard]] inline VectorGeometryPtr layout_baseline(const VectorGeometry& guide,std::span<const BaselineGlyph> glyphs,double offset,double normal,unsigned alignment,TextPaintLayers* layers=nullptr) {
    if (glyphs.empty() || glyphs.size()>4096U || alignment>2U || !std::isfinite(offset) || offset<0.0 || !std::isfinite(normal)) throw std::invalid_argument("Invalid baseline glyph run");
    const BaselineGuide arc(guide);double width=0;bool colored=false;
    for (const auto& glyph:glyphs) {
        if (!std::isfinite(glyph.advance) || glyph.advance<0 || glyph.advance>10000.0) throw std::invalid_argument("Invalid glyph advance");
        width+=glyph.advance;colored=colored || static_cast<bool>(glyph.paint_layers);
        if (glyph.outline && (!glyph.outline->nonzero() || !glyph.outline->all_closed())) throw std::invalid_argument("Invalid glyph outlines");
        if (glyph.paint_layers && (!glyph.outline || glyph.paint_layers->empty())) throw std::invalid_argument("Invalid glyph paint payload");
    }
    if (colored && !layers) throw std::invalid_argument("Colored path text requires a paint destination");
    const double slack=arc.length()-offset-width;
    if (slack<0) throw std::invalid_argument("Text run exceeds baseline length");
    double cursor=offset+slack*0.5*alignment;std::size_t nodes=0;std::vector<VectorContour> contours;
    std::vector<TextPaintLayer> paint;
    for (const auto& glyph:glyphs) {
        if (glyph.outline) {
            if (glyph.outline->node_count()>vector_node_limit-nodes || glyph.outline->contours().size()>vector_contour_limit-contours.size()) throw std::length_error("Text baseline exceeds geometry budget");
            nodes+=glyph.outline->node_count();const double half=glyph.advance*0.5;
            const auto m=arc.frame(std::min(cursor+half,arc.length()),normal);
            // Transform aggregate contours once, in exactly the packet's paint order.
            const auto first=contours.size();
            for (auto c:glyph.outline->contours()) {
                for (auto& p:c.nodes) p=affine_point(m,{p.x-half,p.y});
                contours.push_back(std::move(c));
            }
            if (colored) {
                std::size_t at=first;
                // Reuse the aggregate's transformed contours to guarantee identical geometry.
                const auto add=[&](const TextPaintLayer& layer) {
                    if (!layer.outline || paint.size()>=text_paint_layer_limit || layer.outline->contours().size()>contours.size()-at)
                        throw std::invalid_argument("Invalid path text paint partition");
                    const auto end=at+layer.outline->contours().size();
                    for (std::size_t ci=at;ci<end;++ci) {
                        const auto& base=glyph.outline->contours()[ci-first];const auto& source=layer.outline->contours()[ci-at];
                        if (base.cubic!=source.cubic || base.closed!=source.closed || base.nodes.size()!=source.nodes.size())
                            throw std::invalid_argument("Path text paint topology mismatch");
                        for (std::size_t i=0;i<base.nodes.size();++i)
                            if (base.nodes[i].x!=source.nodes[i].x || base.nodes[i].y!=source.nodes[i].y)
                                throw std::invalid_argument("Path text paint geometry mismatch");
                    }
                    std::vector<VectorContour> part(contours.begin()+static_cast<std::ptrdiff_t>(at),contours.begin()+static_cast<std::ptrdiff_t>(end));
                    paint.push_back({make_vector_geometry(std::move(part),true),layer.color,layer.intrinsic});at=end;
                };
                if (glyph.paint_layers) for (const auto& layer:*glyph.paint_layers) add(layer);
                else add({glyph.outline,{}});
                if (at!=contours.size()) throw std::invalid_argument("Incomplete path text paint partition");
            }
        }
        cursor+=glyph.advance;
    }
    auto result=make_vector_geometry(std::move(contours),true);
    if (layers) *layers=colored?std::make_shared<const std::vector<TextPaintLayer>>(std::move(paint)):TextPaintLayers{};
    return result;
}
// Rebuild the live guide in group-local coordinates; the source guide itself remains editable.
[[nodiscard]] inline Graphic reflow_live_text(std::vector<Graphic> children,LiveTextLayout layout) {
    validate_affine(layout.placement);
    if (children.size()<2U || children.size()>65U || layout.alignment>2U || !std::isfinite(layout.offset) || layout.offset<0 || layout.offset>400000.0 || !std::isfinite(layout.normal) || std::abs(layout.normal)>10000.0) throw std::invalid_argument("Invalid live text layout");
    const auto& guide=children.front();
    if (!guide.geometry || guide.typography || guide.geometry->contours().size()!=1U || guide.geometry->contours().front().closed) throw std::invalid_argument("Choose one open guide contour");
    const auto m=layout.placement;const double det=m.a*m.d-m.b*m.c;
    auto paths=guide.geometry->contours();
    for (auto& p:paths.front().nodes) {const double x=p.x-m.e,y=p.y-m.f;p={(m.d*x-m.c*y)/det,(-m.b*x+m.a*y)/det};if (!valid_vector_point(p)) throw std::invalid_argument("Linked guide exceeds local coordinate budget");}
    const auto local=make_vector_geometry(std::move(paths));const BaselineGuide baseline(*local);
    std::vector<double> widths; widths.reserve(children.size()-1U);double total=0;
    for (std::size_t i=1;i<children.size();++i) {
        const auto& g=children[i];if (g.locked || !g.typography || !g.typography->shaped_glyphs) throw std::invalid_argument("All linked runs must be editable and have cached glyphs");
        validate_typography(*g.typography);
        if (children.size()>2U && g.typography->right_to_left)
            throw std::invalid_argument("RTL linked text requires one fully shaped paragraph; independent runs cannot preserve bidi order");
        double width=0;for (const auto& glyph:*g.typography->shaped_glyphs) width+=glyph.advance;
        widths.push_back(width);total+=width;
    }
    const double slack=baseline.length()-layout.offset-total;
    if (slack<0.0) throw std::invalid_argument("Linked styled runs exceed the guide length");
    double cursor=layout.offset+slack*0.5*layout.alignment;
    for (std::size_t i=1;i<children.size();++i) {
        auto& g=children[i];auto& style=*g.typography;style.guide=local;style.guide_offset=cursor;style.baseline_offset=layout.normal;style.alignment=0;style.placement=m;
        // Reflow using stored glyph geometry; no platform font call is needed.
        g.geometry=transform_geometry(*layout_baseline(*local,*style.shaped_glyphs,cursor,layout.normal,0,&style.paint_layers),m);g.bounds=g.geometry->bounds();
        cursor+=widths[i-1U];validate_graphic(g);
    }
    auto result=group_graphic(std::exchange(children,{}));result.live_text=layout;validate_graphic(result);return result;
}
// Reflow an existing linked group without discarding its visibility or lock state.
[[nodiscard]] inline Graphic reflow_existing_live_text(const Graphic& root,std::vector<Graphic> children,LiveTextLayout layout){
    if(!root.live_text||!root.children||root.kind!=GraphicKind::Group)throw std::invalid_argument("Expected existing linked text group");
    auto result=reflow_live_text(std::move(children),layout);
    result.visible=root.visible;result.locked=root.locked;
    validate_graphic(result);return result;
}
// Evaluate the unpainted closed geometry of a Boolean operand expression.
[[nodiscard]] inline bool boolean_membership(const Graphic& g,VectorPoint p) noexcept {
    if (g.geometry) return g.geometry->contains(p);
    if (g.kind!=GraphicKind::Boolean || !g.children || g.children->size()!=2U) return false;
    const bool a=boolean_membership(g.children->front(),p);
    switch (g.boolean_op) {
        case PathBoolean::Union:return a || boolean_membership(g.children->back(),p);
        case PathBoolean::Intersection:return a && boolean_membership(g.children->back(),p);
        case PathBoolean::Difference:return a && !boolean_membership(g.children->back(),p);
        case PathBoolean::Xor:return a!=boolean_membership(g.children->back(),p);
    }
    return false;
}
// Check every leaf before choosing the exact rectilinear partition route.
[[nodiscard]] inline bool rectilinear_expression(const Graphic& g) noexcept {
    if (g.kind==GraphicKind::Boolean) return g.children && g.children->size()==2U && rectilinear_expression(g.children->front()) && rectilinear_expression(g.children->back());
    if (!g.geometry || !g.geometry->all_closed()) return false;
    for (const auto& c:g.geometry->contours()) if (!rectilinear_contour(c)) return false;
    return true;
}
// Gather the exact coordinate partition from monotone straight cubic or polyline endpoints.
inline void orthogonal_partition(const Graphic& g,std::vector<double>& xs,std::vector<double>& ys) {
    if (g.kind==GraphicKind::Boolean) {for (const auto& child:*g.children) orthogonal_partition(child,xs,ys);return;}
    if (!g.geometry || !g.geometry->all_closed()) throw std::invalid_argument("Boundary reconstruction requires closed paths");
    for (const auto& c:g.geometry->contours()) {
        if (!rectilinear_contour(c)) throw std::invalid_argument("Exact reconstruction requires monotone axis-aligned segments");
        const std::size_t stride=c.cubic?3U:1U;
        for (std::size_t i=0;i<c.nodes.size();i+=stride) {
            xs.push_back(c.nodes[i].x);ys.push_back(c.nodes[i].y);
        }
    }
}
// Reconstruct exact rectilinear boundaries on a coordinate partition, never on a pixel grid.
// A null result denotes the empty set. Diagonal vertex contacts use separate right-turn loops.
[[nodiscard]] inline VectorGeometryPtr materialize_orthogonal(const Graphic& g) {
    validate_graphic(g);if (g.kind!=GraphicKind::Boolean) throw std::invalid_argument("Select a Boolean expression");
    std::vector<double> xs,ys;orthogonal_partition(g,xs,ys);
    const auto node_count=xs.size();
    std::sort(xs.begin(),xs.end());xs.erase(std::unique(xs.begin(),xs.end()),xs.end());
    std::sort(ys.begin(),ys.end());ys.erase(std::unique(ys.begin(),ys.end()),ys.end());
    const auto w=xs.size(),h=ys.size();
    if (w<2U || h<2U) return {};
    if (w>1'048'576U/h) throw std::length_error("Boolean partition exceeds work budget");
    // Bound the expression evaluation cost before starting the partition traversal.
    if ((w-1U)*(h-1U)>64'000'000U/std::max<std::size_t>(1,node_count)) throw std::length_error("Boolean expression exceeds work budget");
    std::vector<std::uint8_t> cells(w*h,0),edges(w*h,0);
    // Half-open coordinate cells have constant membership for rectilinear paths.
    // Reject intervals without a representable interior sample rather than guessing topology.
    std::vector<double> mx(w-1U),my(h-1U);
    for (std::size_t x=0;x+1U<w;++x) {
        mx[x]=std::midpoint(xs[x],xs[x+1U]);
        if (!(xs[x]<mx[x] && mx[x]<xs[x+1U])) throw std::invalid_argument("Boolean x interval is below floating-point resolution");
    }
    for (std::size_t y=0;y+1U<h;++y) {
        my[y]=std::midpoint(ys[y],ys[y+1U]);
        if (!(ys[y]<my[y] && my[y]<ys[y+1U])) throw std::invalid_argument("Boolean y interval is below floating-point resolution");
    }
    for (std::size_t y=0;y+1U<h;++y) for (std::size_t x=0;x+1U<w;++x)
        cells[y*w+x]=boolean_membership(g,{mx[x],my[y]})?1U:0U;
    // Set a directed boundary edge with the occupied cell on its right.
    for (std::size_t y=0;y+1U<h;++y) for (std::size_t x=0;x+1U<w;++x) if (cells[y*w+x]) {
        if (y==0U || !cells[(y-1U)*w+x]) edges[y*w+x]|=1U;
        if (!cells[y*w+x+1U]) edges[y*w+x+1U]|=2U;
        if (!cells[(y+1U)*w+x]) edges[(y+1U)*w+x+1U]|=4U;
        if (x==0U || !cells[y*w+x-1U]) edges[(y+1U)*w+x]|=8U;
    }
    std::vector<VectorContour> contours;std::size_t total=0;
    for (std::size_t start=0;start<edges.size();++start) while (edges[start]) {
        VectorContour c;c.closed=true;std::size_t at=start;unsigned direction=0;
        while (!(edges[at]&(1U<<direction))) ++direction;
        const unsigned initial=direction;unsigned previous=(direction+2U)%4U;std::size_t steps=0;
        do {
            if (++steps>4U*edges.size()) throw std::logic_error("Unclosed Boolean boundary");
            if (direction!=previous) c.nodes.push_back({xs[at%w],ys[at/w]});
            edges[at]=static_cast<std::uint8_t>(edges[at]&~(1U<<direction));previous=direction;
            switch (direction) {case 0:++at;break;case 1:at+=w;break;case 2:--at;break;default:at-=w;break;}
            if (at==start) break;
            bool found=false;
            for (unsigned turn:{1U,0U,3U,2U}) {const unsigned d=(previous+turn)%4U;if (edges[at]&(1U<<d)) {direction=d;found=true;break;}}
            if (!found) throw std::logic_error("Unclosed Boolean boundary");
            if (c.nodes.size()>vector_node_limit) throw std::length_error("Boolean contour exceeds point budget");
        } while (true);
        if (previous==initial && c.nodes.size()>1U) c.nodes.erase(c.nodes.begin());
        if (c.nodes.size()<3U || c.nodes.size()>vector_node_limit-total || contours.size()>=vector_contour_limit) throw std::length_error("Boolean boundary exceeds geometry budget");
        total+=c.nodes.size();contours.push_back(std::move(c));
    }
    return contours.empty()?VectorGeometryPtr{}:make_vector_geometry(std::move(contours));
}
} // namespace cs
