#pragma once
#include <algorithm>
#include <array>

namespace cs::cleaner_layout {
// Describe the closed bounds of a child, excluding combo dropdown popups.
struct Box { int x{},y{},w{},h{}; bool visible{}; };
// Original logical identity; part 1=label, 2=edit, 3=combo.
struct Slot { int row{},column{},columns{},part{}; };
// Logical grid derived from window dimensions; all heights share one font unit.
struct Grid {
    int width{},height{},unit{20}; bool expert{},pixel{},pattern{};
    // Scale vertical dimensions to at least the GUI text height.
    [[nodiscard]] constexpr int scale(int n) const noexcept { return (n*unit+19)/20; }
    // Reserve room for the bottom status and action row.
    [[nodiscard]] constexpr int footer() const noexcept { return height-scale(78); }
    // Exact location of the image panes, after the last visible control row.
    [[nodiscard]] constexpr int pane_top() const noexcept {
        return scale(expert?534:pixel?244:196);
    }
    // Minimum client height retaining useful preview space.
    [[nodiscard]] constexpr int min_height() const noexcept { return pane_top()+scale(190); }
    // Map one original slot to its new visible logical row and closed rectangle.
    [[nodiscard]] constexpr Box place(Slot s) const noexcept {
        int row=s.row,col=s.column,cols=s.columns;
        // Row 18 is shared by the basic and expert layouts.
        if (!expert && row!=18) {
            if (row==0 && col==1) {row=14;col=0;cols=4;}
            else if (row==0 && col==3) {row=14;col=3;cols=4;}
            else if (row==11 && col==1 && pixel) {row=14;col=1;cols=4;}
            else if (row==13 && col==0 && pattern) {row=14;col=pixel?2:1;cols=4;}
            else if (row==14 && pixel) {row=15;col=2;cols=4;}
            else if (row==13 && col==2 && pixel) {row=15;col=0;cols=2;}
            else if (row==3 && (col==0 || col==4 || col==5 || col==6 || col==8 || col==13)) {
                row=16;cols=6;col=col==0?0:col==4?1:col==5?2:col==6?3:col==8?4:5;
            } else if (row==4) row=17;
            else if (row==8 || row==9 || row==10) {
                if (row==10 && col==1) return {};
                if (row==10) {if (col>=2) --col;cols=3;}
            } else return {};
        } else if (row==14) {row=13;col=3;cols=4;}
        const int margin=8,gap=8,usable=std::max(1,width-2*margin);
        int x=margin+usable*col/cols, right=margin+usable*(col+1)/cols-gap;
        int y=8,h=25;
        switch (row) {
            case 0:y=8;break;
            case 1:y=54;break;
            case 2:y=82;break;
            case 3:y=130+(col/7)*48; col%=7; cols=7;
                x=margin+usable*col/cols;right=margin+usable*(col+1)/cols-gap;h=42;break;
            case 4:y=226;break;
            case 5:y=322;break;
            case 6:y=368;break;
            case 7:y=396;break;
            case 13:y=424;break;
            case 11:y=274;break;
            case 14:y=8;break;
            case 15:y=56;break;
            case 16:y=pixel?104:56;h=36;break;
            case 17:y=pixel?146:98;break;
            case 18:y=expert?474:pixel?192:144;h=26;break;
            case 8:return {x,pane_top()-scale(20),std::max(1,right-x),scale(18),true};
            case 9:return {x,footer(),std::max(1,right-x),scale(20),true};
            case 10:return {x,footer()+scale(23),std::max(1,right-x),scale(48),true};
            default:return {};
        }
        if (s.part==1) h=18;
        else if (s.part==2 || s.part==3) {y+=19;h=24;}
        else if (row==0 || row==2 || row==14 || row==15 || row==13) y+=19;
        else if (row==4 || row==17) h=42;
        return {x,scale(y),std::max(1,right-x),scale(h),true};
    }
};
} // namespace cs::cleaner_layout
