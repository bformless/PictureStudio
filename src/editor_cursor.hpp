#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include "raster.hpp"
#include "viewport_zoom.hpp"

namespace cs {

// Describe a cursor's semantic role independently of the native handle.
enum class CursorRole : unsigned { Arrow, Wait, Forbidden, Text, Move, Pan, ResizeNWSE, ResizeNESW,
    ResizeHorizontal, ResizeVertical, Cross, Brush, Eraser, Clone, Bitmap, Eyedropper,
    Bucket, Rectangle, Ellipse, Lasso, Polygon, Wand, Line, Pen, Node, Count };
// Classify the currently supported canvas interactions without Win32 state.
enum class CursorTool { Brush, Eraser, Pick, Select, Line, Rectangle, Ellipse, Pan, Object, Text, Path, Bezier, Bucket, Smudge };
enum class CursorSelection { Rectangle, Oval, Lasso, Polygon, Wand };
enum class CursorHandle { None, Move, NWSE, NESW, Horizontal, Vertical, Node };
// Carry only the input state needed to choose the cursor.
struct CursorContext {
    CursorTool tool=CursorTool::Object;
    CursorSelection selection=CursorSelection::Rectangle;
    CursorHandle handle=CursorHandle::None;
    bool canvas=false, image=false, captured=false, busy=false, raster=true, clone=false, bitmap=false;
    bool geometry_selection=false; // Permit mask-only geometry on a vector layer.
};
// Resolve busy/capture/invalid states before applying tool-specific feedback.
[[nodiscard]] constexpr CursorRole editor_cursor(CursorContext c) noexcept {
    if (!c.canvas && !c.captured) return CursorRole::Arrow;
    if (c.busy) return CursorRole::Wait;
    if (c.raster && c.tool==CursorTool::Object) return c.image || c.captured?CursorRole::Move:CursorRole::Forbidden;
    if (!c.raster && (c.tool==CursorTool::Brush || c.tool==CursorTool::Eraser || c.tool==CursorTool::Smudge || (c.tool==CursorTool::Select && (!c.geometry_selection || c.selection==CursorSelection::Wand)) || c.tool==CursorTool::Bucket)) return CursorRole::Forbidden;
    if (!c.image && !c.captured && (c.tool==CursorTool::Pick || c.tool==CursorTool::Bucket || (c.tool==CursorTool::Select && c.selection==CursorSelection::Wand))) return CursorRole::Forbidden;
    if (c.tool==CursorTool::Object || c.tool==CursorTool::Select) {
        switch (c.handle) {
            case CursorHandle::Move:return CursorRole::Move;
            case CursorHandle::NWSE:return CursorRole::ResizeNWSE;
            case CursorHandle::NESW:return CursorRole::ResizeNESW;
            case CursorHandle::Horizontal:return CursorRole::ResizeHorizontal;
            case CursorHandle::Vertical:return CursorRole::ResizeVertical;
            case CursorHandle::Node:return CursorRole::Node;
            case CursorHandle::None:break;
        }
    }
    switch (c.tool) {
        case CursorTool::Brush:return c.clone?CursorRole::Clone:c.bitmap?CursorRole::Bitmap:CursorRole::Brush;
        case CursorTool::Eraser:return CursorRole::Eraser;
        case CursorTool::Smudge:return CursorRole::Brush;
        case CursorTool::Pick:return CursorRole::Eyedropper;
        case CursorTool::Bucket:return CursorRole::Bucket;
        case CursorTool::Line:return CursorRole::Line;
        case CursorTool::Rectangle:return CursorRole::Rectangle;
        case CursorTool::Ellipse:return CursorRole::Ellipse;
        case CursorTool::Pan:return c.captured?CursorRole::Move:CursorRole::Pan;
        case CursorTool::Object:return CursorRole::Arrow;
        case CursorTool::Text:return CursorRole::Text;
        case CursorTool::Path:return c.raster?CursorRole::Brush:CursorRole::Pen;
        case CursorTool::Bezier:return CursorRole::Pen;
        case CursorTool::Select:
            switch(c.selection) {
                case CursorSelection::Rectangle:return CursorRole::Rectangle;
                case CursorSelection::Oval:return CursorRole::Ellipse;
                case CursorSelection::Lasso:return CursorRole::Lasso;
                case CursorSelection::Polygon:return CursorRole::Polygon;
                case CursorSelection::Wand:return CursorRole::Wand;
            }
            break;
    }
    return CursorRole::Arrow;
}
// Identify paint cursors whose extent is drawn separately from the native hotspot.
[[nodiscard]] constexpr bool brush_cursor(CursorRole role) noexcept {
    return role==CursorRole::Brush || role==CursorRole::Eraser || role==CursorRole::Clone || role==CursorRole::Bitmap;
}
// Describe the projected geometric support, not the mask-dependent painted coverage.
struct CursorFootprint { double x=0,y=0,width=0,height=0,cosine=1,sine=0; bool rectangle=false, diamond=false; };
// Match the legacy round brush center, or the bitmap tip's rotated rectangle.
[[nodiscard]] inline std::optional<CursorFootprint> cursor_footprint(Point pixel,int diameter,double zoom,
    double ox,double oy,int bitmap_width=0,int bitmap_height=0,double aspect=1,double angle=0) noexcept {
    if (diameter<1 || diameter>256 || !std::isfinite(zoom) || zoom<min_viewport_zoom || zoom>max_viewport_zoom ||
        !std::isfinite(ox) || !std::isfinite(oy) || std::abs(ox)>1e8 || std::abs(oy)>1e8) return {};
    const bool bitmap=bitmap_width>0 || bitmap_height>0;
    if (bitmap && (bitmap_width<1 || bitmap_width>256 || bitmap_height<1 || bitmap_height>256 ||
        !std::isfinite(aspect) || aspect<.1 || aspect>1 || !std::isfinite(angle) || std::abs(angle)>360)) return {};
    const double center=bitmap || diameter%2!=0?.5:1.0;
    CursorFootprint f{ox+(static_cast<double>(pixel.x)+center)*zoom,oy+(static_cast<double>(pixel.y)+center)*zoom,
        diameter*zoom,diameter*zoom,1,0,bitmap};
    if (bitmap) {
        const double scale=f.width/std::hypot(static_cast<double>(bitmap_width),static_cast<double>(bitmap_height));
        f.width=bitmap_width*scale;f.height=bitmap_height*scale*aspect;
        const double radians=angle*3.14159265358979323846/180.0;f.cosine=std::cos(radians);f.sine=std::sin(radians);
    }
    return f;
}
// Encode a 32x32 monochrome cursor with transparent, white and black pixels.
struct CursorGlyph {
    static constexpr int side=32,hot=9;
    std::array<std::uint8_t,128> and_bits{},xor_bits{};
};
// Create original tool pictograms around an invariant precise crosshair hotspot.
[[nodiscard]] inline CursorGlyph cursor_glyph(CursorRole role) noexcept {
    CursorGlyph out;out.and_bits.fill(255U);
    // Set one checked pixel using the documented AND/XOR truth table.
    const auto pixel=[&](int x,int y,bool white) noexcept {
        if(x<0 || y<0 || x>=32 || y>=32) return;
        const auto i=static_cast<std::size_t>(y*4+x/8);const auto mask=static_cast<std::uint8_t>(0x80U>>static_cast<unsigned>(x%8));
        out.and_bits[i]=static_cast<std::uint8_t>(out.and_bits[i]&static_cast<std::uint8_t>(~mask));
        if(white) out.xor_bits[i]=static_cast<std::uint8_t>(out.xor_bits[i]|mask);
        else out.xor_bits[i]=static_cast<std::uint8_t>(out.xor_bits[i]&static_cast<std::uint8_t>(~mask));
    };
    // Rasterize short integer lines twice, first with a one-pixel contrasting halo.
    const auto line=[&](int x,int y,int ex,int ey,bool halo) noexcept {
        const int dx=std::abs(ex-x),dy=-std::abs(ey-y),sx=x<ex?1:-1,sy=y<ey?1:-1;int e=dx+dy;
        for (;;) {
            if(halo) for(int j=-1;j<=1;++j) for(int i=-1;i<=1;++i) pixel(x+i,y+j,true);
            else pixel(x,y,false);
            if(x==ex && y==ey) break;
            const int v=2*e;if(v>=dy){e+=dy;x+=sx;}if(v<=dx){e+=dx;y+=sy;}
        }
    };
    // Draw the same geometry in both passes; no external artwork or resources.
    const auto shape=[&](bool halo) noexcept {
        const auto l=[&](int x,int y,int a,int b) noexcept {line(x,y,a,b,halo);}; // Draw one glyph segment.
        l(2,9,6,9);l(12,9,16,9);l(9,2,9,6);l(9,12,9,16);l(9,9,9,9);
        // Draw a closed box in the tool-icon area.
        const auto box=[&](int x,int y,int a,int b) noexcept {l(x,y,a,y);l(a,y,a,b);l(a,b,x,b);l(x,b,x,y);};
        switch(role) {
            case CursorRole::Brush:l(18,28,27,19);l(20,30,29,21);l(18,28,17,30);l(17,30,20,30);l(27,19,29,21);break;
            case CursorRole::Eraser:l(17,25,24,18);l(24,18,30,24);l(30,24,23,30);l(23,30,17,25);l(21,21,27,27);break;
            case CursorRole::Clone:box(20,18,27,24);l(23,24,23,27);l(19,27,28,27);box(18,28,29,30);break;
            case CursorRole::Bitmap:box(18,18,29,29);l(19,27,23,23);l(23,23,28,27);l(26,21,26,21);break;
            case CursorRole::Eyedropper:l(17,29,26,20);l(19,30,28,21);l(24,18,30,24);l(17,29,19,30);break;
            case CursorRole::Bucket:l(18,23,24,17);l(24,17,30,23);l(30,23,24,29);l(24,29,18,23);l(18,23,30,23);l(30,26,30,29);break;
            case CursorRole::Rectangle:box(18,19,29,29);break;
            case CursorRole::Ellipse:l(21,19,26,19);l(26,19,29,22);l(29,22,29,26);l(29,26,26,29);l(26,29,21,29);l(21,29,18,26);l(18,26,18,22);l(18,22,21,19);break;
            case CursorRole::Lasso:l(18,25,18,21);l(18,21,22,18);l(22,18,28,19);l(28,19,30,23);l(30,23,26,26);l(26,26,18,25);l(22,26,20,30);break;
            case CursorRole::Polygon:l(18,29,21,18);l(21,18,29,22);l(29,22,27,29);l(27,29,18,29);break;
            case CursorRole::Wand:l(18,29,27,20);l(27,17,27,23);l(24,20,30,20);l(19,18,19,20);break;
            case CursorRole::Line:l(18,29,29,18);box(17,28,19,30);box(28,17,30,19);break;
            case CursorRole::Pen:l(18,30,20,21);l(20,21,27,18);l(27,18,30,21);l(30,21,27,28);l(27,28,18,30);l(18,30,25,23);break;
            case CursorRole::Node:box(20,20,27,27);l(18,18,20,20);l(27,27,30,30);break;
            default:break;
        }
    };
    shape(true);shape(false);return out;
}
} // namespace cs
