#pragma once
#include "cmyk_cleaner.hpp"
#include "cmyk_forensic_report.hpp"
#include "cmyk_layers.hpp"
#include "cmyk_wcs.hpp"
#include "cmyk_wic.hpp"
#include "cmyk_tiff.hpp"
// Included once at the end of windows_app.cpp, after the existing native helpers.
namespace cs::ink {
namespace {
// Return a lowercase extension for explicit format dispatch.
std::wstring ink_extension(const std::filesystem::path& path) {
    auto e=path.extension().wstring();
    // Windows paths are case insensitive for these extensions.
    std::transform(e.begin(),e.end(),e.begin(),[](wchar_t c){return static_cast<wchar_t>(std::towlower(c));});return e;
}
// Pick an explicit input or new destination; do not silently overwrite an existing file.
std::optional<std::filesystem::path> ink_dialog(HWND owner,const wchar_t* filter,bool save=false,const wchar_t* ext=nullptr) {
    std::vector<wchar_t> text(32768);OPENFILENAMEW ofn{};ofn.lStructSize=sizeof(ofn);ofn.hwndOwner=owner;
    ofn.lpstrFilter=filter;ofn.lpstrFile=text.data();ofn.nMaxFile=static_cast<DWORD>(text.size());ofn.lpstrDefExt=ext;
    ofn.Flags=OFN_EXPLORER|OFN_PATHMUSTEXIST|(save?0U:OFN_FILEMUSTEXIST);
    if (!(save?GetSaveFileNameW(&ofn):GetOpenFileNameW(&ofn))) {
        if (CommDlgExtendedError()) throw std::runtime_error("CMYK file dialog failed");return std::nullopt;
    }
    return std::filesystem::path(text.data());
}
// Decode an exact native project, PAM sample raster or supported WIC frame.
LayerStack ink_load(const std::filesystem::path& p) {
    const auto kind=cs::probe_image_file(p);
    if (kind==ImageInputKind::InkProject) {std::ifstream in(p,std::ios::binary);if (!in) throw std::runtime_error("Cannot open ink project");return load_layers(in);}
    if (kind==ImageInputKind::Netpbm) {
        const auto loaded=pmc::read_image(p,pixel_limit);const auto& im=loaded.image;
        if (im.format()!=pmc::Format::cmyk && im.format()!=pmc::Format::cmyka) throw std::invalid_argument("PAM must contain native CMYK or CMYK_ALPHA samples");
        return LayerStack(State(static_cast<unsigned>(im.width()),static_cast<unsigned>(im.height()),im.format()==pmc::Format::cmyka,
            std::vector<Sample>(im.pixels().begin(),im.pixels().end())));
    }
    if (kind==ImageInputKind::Tiff) {
        std::ifstream in(p,std::ios::binary);if (!in) throw std::runtime_error("Cannot open native TIFF");
        return LayerStack(load_tiff(in)); // Do not silently drop unsupported TIFF orientation or alpha semantics.
    }
    if (kind==ImageInputKind::Jpeg) return LayerStack(load_wic(p));
    throw std::invalid_argument("Unsupported native CMYK file content");
}
// Read one bounded profile; the document validates it before assignment.
std::vector<unsigned char> ink_profile(const std::filesystem::path& path,unsigned kind=0) {
    std::ifstream in(path,std::ios::binary|std::ios::ate);if (!in) throw std::runtime_error("Cannot read ICC file");
    const auto end=in.tellg();if (end<132 || end>static_cast<std::streamoff>(profile_limit)) throw std::invalid_argument("ICC file size outside limits");
    std::vector<unsigned char> data(static_cast<std::size_t>(end));in.seekg(0);
    in.read(reinterpret_cast<char*>(data.data()),static_cast<std::streamsize>(data.size()));
    if (!in || in.peek()!=std::char_traits<char>::eof()) throw std::runtime_error("ICC input changed during read");
    if (kind==1U) validate_monitor_profile(data);else if (kind==2U) validate_proof_profile(data);else validate_profile(data);
    return data;
}
// Stage a new complete output beside the destination, never replacing an existing source.
void ink_publish(const LayerStack& stack,const std::filesystem::path& path,bool tiff,std::string_view xmp={}) {
    std::optional<State> flattened;if (tiff) flattened.emplace(stack.flatten());
    if (std::filesystem::exists(path)) throw std::invalid_argument("Choose a new filename; existing files are protected");
    std::array<wchar_t,MAX_PATH> temp{};
    if (!GetTempFileNameW(path.parent_path().c_str(),L"ink",0,temp.data())) throw std::runtime_error("Cannot stage CMYK output");
    try {
        std::ofstream out(std::filesystem::path(temp.data()),std::ios::binary|std::ios::trunc);
        if (!out) throw std::runtime_error("Cannot create staged CMYK output");
        if (flattened) save_tiff(*flattened,out,xmp);else save_layers(stack,out);
        out.close();if (!out) throw std::runtime_error("Cannot close CMYK output");
        {
            std::ifstream check(std::filesystem::path(temp.data()),std::ios::binary);
            if (flattened) {
                const auto r=load_tiff(check);const auto& s=*flattened;
                if (r.width()!=s.width() || r.height()!=s.height() || r.has_alpha()!=s.has_alpha() ||
                    !std::equal(r.pixels().begin(),r.pixels().end(),s.pixels().begin(),s.pixels().end()) ||
                    !std::equal(r.profile().begin(),r.profile().end(),s.profile().begin(),s.profile().end()))
                    throw std::runtime_error("Native TIFF failed exact roundtrip verification");
            } else if (!equal_layers(stack,load_layers(check))) throw std::runtime_error("Native project failed exact roundtrip verification");
        }
        if (!MoveFileExW(temp.data(),path.c_str(),MOVEFILE_WRITE_THROUGH)) throw std::runtime_error("Cannot publish CMYK file; destination unchanged");
    } catch (...) {DeleteFileW(temp.data());throw;}
}
// Dedicated native ink raster workspace. The ordinary ARGB document remains untouched.
class InkWorkspace {
public:
    // Take ownership of one native raster document.
    InkWorkspace(HWND owner,LayerStack s,bool dirty):owner_(owner),doc_(std::move(s)),dirty_(dirty),region_{0,0,doc_.state().width(),doc_.state().height()} {}
    // Join any running filter before releasing the immutable source document.
    ~InkWorkspace() {if (worker_.joinable()) {worker_.request_stop();worker_.join();}if (window_ && IsWindow(window_)) DestroyWindow(window_);}
    // Open a modal editor with independent native document ownership.
    void run() {
        WNDCLASSW wc{};wc.lpfnWndProc=proc;wc.hInstance=GetModuleHandleW(nullptr);wc.hCursor=LoadCursorW(nullptr,IDC_ARROW);
        wc.hbrBackground=reinterpret_cast<HBRUSH>(COLOR_BTNFACE+1);wc.lpszClassName=L"BformlessPictureStudio_InkDocument";
        if (!RegisterClassW(&wc) && GetLastError()!=ERROR_CLASS_ALREADY_EXISTS) throw std::runtime_error("Cannot register CMYK workspace");
        cs::cleaner::OwnerGuard guard(owner_);
        const HWND created=CreateWindowExW(WS_EX_CONTROLPARENT,wc.lpszClassName,L"bformless PictureStudio - Native CMYK layers",
            WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN,CW_USEDEFAULT,CW_USEDEFAULT,1100,760,owner_,nullptr,wc.hInstance,this);
        if (!created) {if (failure_) std::rethrow_exception(failure_);throw std::runtime_error("Cannot create CMYK workspace");}
        ShowWindow(created,SW_SHOWMAXIMIZED);MSG msg{};
        while (window_ && IsWindow(window_)) {
            const BOOL r=GetMessageW(&msg,nullptr,0,0);
            if (r<=0) {if (!r) PostQuitMessage(static_cast<int>(msg.wParam));else throw std::runtime_error("CMYK message loop failed");break;}
            if (!IsDialogMessageW(window_,&msg)) {TranslateMessage(&msg);DispatchMessageW(&msg);}
        }
    }
private:
    enum Id:unsigned {save=9100,export_tiff,profile,undo,redo,close,view,original,select_all,c,m,y,k,a,fill_target,fill,
        mode,radius,delta,strength,caps,alpha,preview,apply,discard,cancel,
        layer_choice,layer_add,layer_remove,layer_up,layer_down,layer_visible,layer_locked,layer_opacity,layer_props,
        intent,convert_icc,monitor_icc,proof_icc,reset_proof,forensic_measure,passes,pass_slider,stop_unchanged,status_id,last};
    // Store controls by ID; labels share the same position record as their field.
    struct Control {HWND hwnd{};int row{},col{},count{},part{};unsigned id{};};
    HWND owner_,window_=nullptr;LayerDocument doc_;bool dirty_,ready_=false,busy_=false;
    Region region_;std::optional<std::pair<unsigned,unsigned>> drag_;RECT pane_{},image_{};
    std::array<HWND,last-save> controls_{};std::vector<Control> layout_;
    CleanLog log_;
    std::vector<Sample> proposal_;std::vector<std::uint32_t> screen_;unsigned sw_=0,sh_=0;
    std::vector<unsigned char> monitor_profile_,proof_profile_;
    std::wstring color_status_;std::jthread worker_;std::atomic<bool> done_{false};
    std::exception_ptr failure_;std::vector<Sample> pending_;
    // Retrieve a required existing control.
    HWND get(unsigned id) const noexcept {return controls_[id-save];}
    // Register a standard native child with no visible intermediate layout.
    HWND child(unsigned id,const wchar_t* cls,const wchar_t* text,DWORD style,int row,int col,int count,int part=0) {
        const auto h=CreateWindowExW(0,cls,text,WS_CHILD|style,0,0,1,1,window_,id==last?nullptr:reinterpret_cast<HMENU>(static_cast<UINT_PTR>(id)),GetModuleHandleW(nullptr),nullptr);
        if (!h) throw std::runtime_error("Cannot create CMYK control");use_gui_font(h);
        if (id!=last) controls_[id-save]=h;layout_.push_back({h,row,col,count,part,id});return h;
    }
    // Create a labelled numeric field or optional channel-cap text input.
    void field(unsigned id,const wchar_t* label,const wchar_t* text,int row,int col,int count,int limit=3) {
        child(last,L"STATIC",label,SS_LEFT|SS_CENTERIMAGE,row,col,count,1);
        const auto h=child(id,L"EDIT",text,WS_TABSTOP|WS_BORDER|ES_AUTOHSCROLL,row,col,count,2);SendMessageW(h,EM_SETLIMITTEXT,limit,0);
    }
    // Create a labelled native dropdown.
    void combo(unsigned id,const wchar_t* label,std::initializer_list<const wchar_t*> items,int row,int col,int count) {
        child(last,L"STATIC",label,SS_LEFT|SS_CENTERIMAGE,row,col,count,1);
        const auto h=child(id,L"COMBOBOX",L"",WS_TABSTOP|CBS_DROPDOWNLIST|WS_VSCROLL,row,col,count,3);
        for (const auto* item:items) if (SendMessageW(h,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(item))<0) throw std::runtime_error("CMYK combo allocation failed");
        SendMessageW(h,CB_SETCURSEL,0,0);
    }
    // Create one ordinary action button.
    void button(unsigned id,const wchar_t* text,int row,int col,int count) {child(id,L"BUTTON",text,WS_TABSTOP|BS_PUSHBUTTON,row,col,count);}
    // Create one independent checkbox.
    void check(unsigned id,const wchar_t* text,int row,int col,int count) {child(id,L"BUTTON",text,WS_TABSTOP|BS_AUTOCHECKBOX,row,col,count);}
    // Build the native workspace without exposing RGB-only editing operations.
    void build() {
        button(save,L"Save ink project as...",0,0,6);button(export_tiff,L"Export CMYK TIFF...",0,1,6);button(profile,L"Assign ICC...",0,2,6);
        button(undo,L"Undo",0,3,6);button(redo,L"Redo",0,4,6);button(close,L"Close",0,5,6);
        if (doc_.state().has_alpha()) combo(view,L"Display",{L"Composite",L"Cyan",L"Magenta",L"Yellow",L"Black",L"Alpha"},1,0,4);
        else combo(view,L"Display",{L"Composite",L"Cyan",L"Magenta",L"Yellow",L"Black"},1,0,4);
        check(original,L"Show original (during preview)",1,1,4);button(select_all,L"Select all",1,2,4);button(fill,L"Fill selection",1,3,4);
        field(c,L"C (0-255)",L"0",2,0,6);field(m,L"M (0-255)",L"0",2,1,6);field(y,L"Y (0-255)",L"0",2,2,6);
        field(k,L"K (0-255)",L"0",2,3,6);field(a,L"A (0-255)",L"255",2,4,6);
        if (doc_.state().has_alpha()) combo(fill_target,L"Fill channel",{L"All channels",L"Cyan",L"Magenta",L"Yellow",L"Black",L"Alpha"},2,5,6);
        else combo(fill_target,L"Fill channel",{L"All channels",L"Cyan",L"Magenta",L"Yellow",L"Black"},2,5,6);
        combo(mode,L"Cleaner",{L"Pixel",L"Pattern",L"Combined"},3,0,5);field(radius,L"Radius (1-32)",L"16",3,1,5);
        field(delta,L"Delta (1-254)",L"2",3,2,5);field(strength,L"Pattern strength (%)",L"50",3,3,5);
        field(caps,L"C,M,Y,K[,A] caps",L"",3,4,5,19);
        check(alpha,L"Include alpha (Pixel)",4,0,5);button(preview,L"Preview",4,1,5);button(apply,L"Apply",4,2,5);
        button(discard,L"Discard preview",4,3,5);button(cancel,L"Cancel computation",4,4,5);
        combo(layer_choice,L"Active ink layer",{L"Layer 1"},5,0,5);button(layer_add,L"Add layer",5,1,5);
        button(layer_remove,L"Remove layer",5,2,5);button(layer_up,L"Move up",5,3,5);button(layer_down,L"Move down",5,4,5);
        check(layer_visible,L"Visible",6,0,5);check(layer_locked,L"Locked",6,1,5);
        field(layer_opacity,L"Opacity (0-255)",L"255",6,2,5);button(layer_props,L"Apply layer properties",6,3,5);
        button(forensic_measure,L"Measure ink codes...",6,4,5);
        combo(intent,L"Rendering intent",{L"Perceptual",L"Relative colorimetric",L"Saturation",L"Absolute colorimetric"},7,0,5);
        SendMessageW(get(intent),CB_SETCURSEL,1,0);
        button(convert_icc,L"Convert ICC...",7,1,5);button(monitor_icc,L"Monitor ICC...",7,2,5);
        button(proof_icc,L"Print proof ICC...",7,3,5);button(reset_proof,L"Reset display profiles",7,4,5);
        field(passes,L"Passes (1-100)",L"1",8,0,3);
        child(pass_slider,TRACKBAR_CLASSW,L"",WS_TABSTOP|TBS_HORZ|TBS_NOTICKS,8,1,3);
        check(stop_unchanged,L"Stop when unchanged",8,2,3);
        SendMessageW(get(stop_unchanged),BM_SETCHECK,BST_CHECKED,0);
        cs::cleaner::initialize_passes(get(passes),get(pass_slider),1);
        child(status_id,L"STATIC",L"",SS_LEFT|SS_CENTERIMAGE,9,0,1);
        ready_=true;arrange();refresh();
    }
    // Measure the current GUI font for all control rows.
    int layout_unit() const noexcept {
        const auto dc=GetDC(window_);if (!dc) return 20;
        const auto old=SelectObject(dc,application_font());TEXTMETRICW tm{};
        const bool ok=GetTextMetricsW(dc,&tm)!=FALSE;
        if (old && old!=HGDI_ERROR) SelectObject(dc,old);
        ReleaseDC(window_,dc);return ok?std::max(20,static_cast<int>(tm.tmHeight)+4):20;
    }
    // Place rows and a separate image pane; no control intersects the pane.
    void arrange() {
        RECT r{};GetClientRect(window_,&r);const int w=std::max(1,static_cast<int>(r.right)),h=std::max(1,static_cast<int>(r.bottom));
        const int unit=layout_unit();
        // Convert layout coordinates to active font-relative physical pixels.
        const auto scaled=[unit](int n){return (n*unit+19)/20;};
        for (const auto& p:layout_) {if (p.part==3) SendMessageW(p.hwnd,CB_SHOWDROPDOWN,FALSE,0);ShowWindow(p.hwnd,SW_HIDE);}
        for (const auto& p:layout_) {
            const bool visible=(p.id!=a && p.id!=alpha) || doc_.state().has_alpha();
            // Keep the alpha field label hidden in an opaque document as well.
            if (!visible || (!doc_.state().has_alpha() && p.row==2 && p.col==4)) {ShowWindow(p.hwnd,SW_HIDE);continue;}
            const int x=8+(w-16)*p.col/p.count,right=8+(w-16)*(p.col+1)/p.count-6;
            const int top=p.row==0?8:50+(p.row-1)*48;
            const int yy=p.row==9?h-scaled(30):scaled(top+((p.part==2 || p.part==3)?19:0));
            const int high=scaled(p.part==1?18:p.part==3?180:p.part==2?25:32);
            if (!SetWindowPos(p.hwnd,nullptr,x,yy,std::max(1,right-x),high,SWP_NOZORDER|SWP_NOACTIVATE|SWP_NOREDRAW))
                throw std::runtime_error("Cannot position native CMYK control");
            ShowWindow(p.hwnd,SW_SHOWNA);
        }
        pane_={8,scaled(434),w-8,std::max(scaled(435),h-scaled(38))};fit_rect();RedrawWindow(window_,nullptr,nullptr,RDW_INVALIDATE|RDW_ERASE|RDW_ALLCHILDREN);
    }
    // Fit a stable image rectangle inside the display pane.
    void fit_rect() noexcept {
        const auto& s=doc_.state();const int w=std::max(1,static_cast<int>(pane_.right-pane_.left)),h=std::max(1,static_cast<int>(pane_.bottom-pane_.top));
        const double scale=std::min(double(w)/s.width(),double(h)/s.height());
        const int dw=std::max(1,static_cast<int>(s.width()*scale)),dh=std::max(1,static_cast<int>(s.height()*scale));
        const int x=pane_.left+(w-dw)/2,y0=pane_.top+(h-dh)/2;image_={x,y0,x+dw,y0+dh};
    }
    // Read one bounded, complete numeric input.
    unsigned number(unsigned id,unsigned lo,unsigned hi) const {
        std::array<wchar_t,16> t{};const int n=GetWindowTextW(get(id),t.data(),static_cast<int>(t.size()));unsigned v=0;
        if (n<=0) throw std::invalid_argument("Enter a complete CMYK number");
        for (int i=0;i<n;++i) {const auto ch=t[static_cast<std::size_t>(i)];if (ch<L'0' || ch>L'9') throw std::invalid_argument("Use decimal CMYK numbers");v=v*10U+static_cast<unsigned>(ch-L'0');if (v>hi) throw std::invalid_argument("CMYK number outside range");}
        if (v<lo) throw std::invalid_argument("CMYK number outside range");return v;
    }
    // Read a selection index without permitting CB_ERR to become an unsigned value.
    unsigned selected(unsigned id,unsigned count) const {
        const auto v=SendMessageW(get(id),CB_GETCURSEL,0,0);if (v<0 || static_cast<unsigned long long>(v)>=count) throw std::invalid_argument("Invalid CMYK choice");return static_cast<unsigned>(v);
    }
    // Read a checkbox's current state.
    bool checked(unsigned id) const noexcept {return SendMessageW(get(id),BM_GETCHECK,0,0)==BST_CHECKED;}
    // Read native channel caps without locale conversion.
    std::string caps_text() const {
        std::array<wchar_t,24> t{};const int n=GetWindowTextW(get(caps),t.data(),static_cast<int>(t.size()));std::string r;
        for (int i=0;i<n;++i) {const auto ch=t[static_cast<std::size_t>(i)];if ((ch<L'0' || ch>L'9') && ch!=L',') throw std::invalid_argument("Use comma-separated native channel caps");r.push_back(static_cast<char>(ch));}return r;
    }
    // Refresh control enablement from document/worker state and pending preview.
    void update() const noexcept {
        for (unsigned id=save;id<status_id;++id) if (get(id)) EnableWindow(get(id),!busy_);
        EnableWindow(get(undo),!busy_ && doc_.can_undo());EnableWindow(get(redo),!busy_ && doc_.can_redo());
        EnableWindow(get(apply),!busy_ && !proposal_.empty());EnableWindow(get(discard),!busy_ && !proposal_.empty());
        EnableWindow(get(original),!busy_ && !proposal_.empty());EnableWindow(get(cancel),busy_);EnableWindow(get(close),TRUE);
        EnableWindow(get(save),!busy_ && proposal_.empty());EnableWindow(get(export_tiff),!busy_ && proposal_.empty());
        EnableWindow(get(forensic_measure),!busy_ && proposal_.empty());
        const auto method=SendMessageW(get(mode),CB_GETCURSEL,0,0);
        EnableWindow(get(delta),!busy_ && method!=1);EnableWindow(get(caps),!busy_ && method!=1);
        EnableWindow(get(alpha),!busy_ && method!=1 && doc_.state().has_alpha());EnableWindow(get(strength),!busy_ && method!=0);
        const auto count=doc_.stack().layers().size(),active=doc_.stack().active();const bool editable=doc_.editable();
        EnableWindow(get(fill),!busy_ && editable);EnableWindow(get(preview),!busy_ && editable);
        EnableWindow(get(apply),!busy_ && editable && !proposal_.empty());
        EnableWindow(get(layer_add),!busy_ && count<layer_limit);EnableWindow(get(layer_remove),!busy_ && editable && count>1);
        EnableWindow(get(layer_up),!busy_ && active+1U<count);EnableWindow(get(layer_down),!busy_ && active>0);
        EnableWindow(get(convert_icc),!busy_ && !doc_.state().profile().empty());
        EnableWindow(get(proof_icc),!busy_ && !doc_.state().profile().empty() && !monitor_profile_.empty());
    }
    // Synchronize the layer chooser and properties after structural edits or history moves.
    void refresh_layers() {
        const auto& stack=doc_.stack();const auto h=get(layer_choice);
        SendMessageW(h,CB_RESETCONTENT,0,0);
        for (std::size_t i=0;i<stack.layers().size();++i) {
            const auto& layer=stack.layers()[i];const auto label=L"Layer "+std::to_wstring(i+1U)+(layer.visible?L"":L" (hidden)")+(layer.locked?L" (locked)":L"");
            if (SendMessageW(h,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(label.c_str()))<0) throw std::runtime_error("Cannot populate native ink layers");
        }
        SendMessageW(h,CB_SETCURSEL,static_cast<WPARAM>(stack.active()),0);
        const auto& layer=stack.layers()[stack.active()];
        SendMessageW(get(layer_visible),BM_SETCHECK,layer.visible?BST_CHECKED:BST_UNCHECKED,0);
        SendMessageW(get(layer_locked),BM_SETCHECK,layer.locked?BST_CHECKED:BST_UNCHECKED,0);
        SetWindowTextW(get(layer_opacity),std::to_wstring(layer.opacity).c_str());
    }
    // Present the native sample count, selection and display-transform status.
    void status(std::wstring text={}) const {
        const auto& s=doc_.state();const auto title=std::wstring(s.has_alpha()?L"CMYKA8":L"CMYK8")+L" | L"+std::to_wstring(doc_.stack().active()+1U)+L"/"+std::to_wstring(doc_.stack().layers().size())+L" | "+std::to_wstring(s.width())+L" x "+std::to_wstring(s.height())+L" | Selection "+std::to_wstring(region_.w)+L" x "+std::to_wstring(region_.h)+L" | "+color_status_+L" | "+text;
        SetWindowTextW(get(status_id),title.c_str());
    }
    // Rebuild a bounded screen cache; only this derivative is converted to RGB.
    void refresh() {
        const auto& s=doc_.state();const auto override_pixels=checked(original)?std::span<const Sample>{}:std::span<const Sample>(proposal_);
        const auto pixels=override_pixels.empty()?s.pixels():override_pixels;
        const auto v=selected(view,s.has_alpha()?6U:5U);
        const double scale=std::min({1.0,1024.0/s.width(),1024.0/s.height()});
        const auto sw=std::max(1U,static_cast<unsigned>(s.width()*scale)),sh=std::max(1U,static_cast<unsigned>(s.height()*scale));
        std::vector<Sample> reduced(static_cast<std::size_t>(sw)*sh);
        for (unsigned yy=0;yy<sh;++yy) for (unsigned xx=0;xx<sw;++xx) {
            const auto i=static_cast<std::size_t>(std::uint64_t(yy)*s.height()/sh)*s.width()+static_cast<std::size_t>(std::uint64_t(xx)*s.width()/sw);
            reduced[static_cast<std::size_t>(yy)*sw+xx]=v?pixels[i]:doc_.stack().composite_at(i,override_pixels);
        }
        std::vector<std::uint32_t> next(reduced.size());
        bool managed=false;std::wstring color=s.profile().empty()?L"Unprofiled; approximate RGB":L"ICC assigned; approximate RGB";
        if (v==0 && !s.profile().empty()) {
            try {
                if (!monitor_profile_.empty()) {
                    next=wcs_monitor(reduced,s.has_alpha(),s.profile(),monitor_profile_,proof_profile_,selected(intent,4));
                    color=proof_profile_.empty()?L"Explicit monitor ICC preview":L"Print proof simulation (explicit monitor ICC)";
                } else {next=icc_preview(reduced,sw,sh,s.has_alpha(),s.profile());color=L"ICC -> sRGB preview (not monitor proof)";}
                managed=true;
            } catch (const std::exception& e) {color=L"ICC/proof failed; approximate: "+wide_error(e.what());}
        }
        for (std::size_t i=0;i<reduced.size();++i) {
            if (v) {const auto n=channel(reduced[i],v-1U);const unsigned g=v==5?n:255U-n;next[i]=cs::rgba(g,g,g);}
            else {
                const auto p=managed?next[i]:approximate_rgb(reduced[i],s.has_alpha());
                const unsigned a0=p>>24U,matte=((i%sw/8U+i/sw/8U)&1U)?185U:230U;
                // Composite a straight-alpha derivative onto an opaque checkerboard.
                const auto blend=[a0,matte](unsigned c0){return (c0*a0+matte*(255U-a0)+127U)/255U;};
                next[i]=cs::rgba(blend((p>>16U)&255U),blend((p>>8U)&255U),blend(p&255U));
            }
        }
        if (v) color=L"Active layer separation (0 ink = white; alpha 0 = black)";
        // Publish the cache and its dimensions only after all fallible work completed.
        screen_=std::move(next);sw_=sw;sh_=sh;color_status_=std::move(color);
        refresh_layers();update();status(proposal_.empty()?L"Drag to select; Fill or Preview":checked(original)?L"Original":L"Proposed samples; Apply to commit");InvalidateRect(window_,&pane_,FALSE);
    }
    // Map a mouse position into native source coordinates using the displayed rectangle.
    std::pair<unsigned,unsigned> hit(POINT p) const noexcept {
        const auto& s=doc_.state();const auto x=std::clamp(p.x,image_.left,image_.right-1)-image_.left,y0=std::clamp(p.y,image_.top,image_.bottom-1)-image_.top;
        return {static_cast<unsigned>(std::uint64_t(x)*s.width()/static_cast<unsigned>(image_.right-image_.left)),static_cast<unsigned>(std::uint64_t(y0)*s.height()/static_cast<unsigned>(image_.bottom-image_.top))};
    }
    // Render the cache and native selection border; no editing happens during paint.
    void paint() {
        cs::cleaner::PaintGuard guard(window_);if (!guard.dc()) return;
        BufferedPaint buffer(guard.dc(),guard.dirty(),paint_surface_);const auto dc=buffer.dc();
        RECT r{};GetClientRect(window_,&r);FillRect(dc,&r,GetSysColorBrush(COLOR_BTNFACE));FillRect(dc,&pane_,GetSysColorBrush(COLOR_3DSHADOW));
        if (screen_.empty()) {buffer.present();return;}
        BITMAPINFO info{};info.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);info.bmiHeader.biWidth=static_cast<LONG>(sw_);info.bmiHeader.biHeight=-static_cast<LONG>(sh_);
        info.bmiHeader.biPlanes=1;info.bmiHeader.biBitCount=32;info.bmiHeader.biCompression=BI_RGB;SetStretchBltMode(dc,COLORONCOLOR);
        SetICMMode(dc,ICM_OFF); // Device RGB is already transformed; avoid a second transform.
        StretchDIBits(dc,image_.left,image_.top,image_.right-image_.left,image_.bottom-image_.top,0,0,static_cast<int>(sw_),static_cast<int>(sh_),screen_.data(),&info,DIB_RGB_COLORS,SRCCOPY);
        const auto& s=doc_.state();const auto dx=image_.right-image_.left,dy=image_.bottom-image_.top;
        RECT box{image_.left+static_cast<LONG>(std::uint64_t(region_.x)*dx/s.width()),image_.top+static_cast<LONG>(std::uint64_t(region_.y)*dy/s.height()),
            image_.left+static_cast<LONG>(std::uint64_t(region_.x+region_.w)*dx/s.width()),image_.top+static_cast<LONG>(std::uint64_t(region_.y+region_.h)*dy/s.height())};
        FrameRect(dc,&box,GetSysColorBrush(COLOR_HIGHLIGHT));buffer.present();
    }
    PaintSurface paint_surface_;
    // Drop an uncommitted proposal and mark the visible controls current.
    void clear_preview() {proposal_.clear();SendMessageW(get(original),BM_SETCHECK,BST_UNCHECKED,0);}
    // Start a bounded asynchronous native Cleaner; source stays immutable until join.
    void start() {
        if (!doc_.editable()) throw std::invalid_argument("Active ink layer is locked");
        const auto& s=doc_.state();const auto method=selected(mode,3),r=number(radius,1,32),d=method==1?2U:number(delta,1,254),st=method==0?0U:number(strength,0,100);const auto text=method==1?std::string{}:caps_text();const bool ea=method!=1 && checked(alpha);
        const cleaner::Repetition repeat{cleaner::requested_passes(get(passes)),checked(stop_unchanged)};
        MEMORYSTATUSEX mem{};mem.dwLength=sizeof(mem);
        if (!GlobalMemoryStatusEx(&mem) || s.pixels().size()>pattern_cleaner::budget(mem.ullAvailPhys)) throw std::runtime_error("Insufficient memory for native Cleaner; use a smaller document");
        clear_preview();refresh();std::vector<std::uint8_t> selection(s.pixels().size(),0);
        for (unsigned yy=region_.y;yy<region_.y+region_.h;++yy) std::fill_n(selection.data()+static_cast<std::size_t>(yy)*s.width()+region_.x,region_.w,static_cast<std::uint8_t>(255));
        done_.store(false,std::memory_order_relaxed);failure_=nullptr;pending_.clear();
        if (!SetTimer(window_,1,50,nullptr)) throw std::runtime_error("Cannot start CMYK worker timer");
        busy_=true;
        try {
            // Borrow only immutable document samples and transfer a private selection to the worker.
            worker_=std::jthread([this,method,r,d,st,text,ea,repeat,sel=std::move(selection)](std::stop_token stop){
                try {pending_=clean(doc_.state(),method!=1,method!=0,r,d,ea,st,text,stop,sel,repeat,&log_);} catch (...) {failure_=std::current_exception();}
                done_.store(true,std::memory_order_release);
            });
        } catch (...) {busy_=false;KillTimer(window_,1);update();throw;}
        update();status(L"Computing native samples...");
    }
    // Join the completed worker before publishing a full immutable proposal.
    void finish() {
        if (!busy_ || !done_.load(std::memory_order_acquire)) return;
        const bool stopped=worker_.get_stop_token().stop_requested();worker_.join();KillTimer(window_,1);busy_=false;
        if (failure_) {auto e=std::exchange(failure_,nullptr);pending_.clear();refresh();if (!stopped) std::rethrow_exception(e);status(L"Cancelled; native document unchanged");return;}
        if (!stopped) proposal_=std::move(pending_);else pending_.clear();refresh();
        if (!proposal_.empty()) {std::size_t changed=0;for (std::size_t i=0;i<proposal_.size();++i) changed+=proposal_[i]!=doc_.state().pixels()[i];status(std::to_wstring(changed)+L" native samples proposed | Passes: "+std::to_wstring(log_.completed));}
    }
    // Close only after cancellation/confirmation of all unsaved work.
    void request_close() {
        if (busy_) {worker_.request_stop();status(L"Cancelling; close again after completion");return;}
        if ((dirty_ || !proposal_.empty()) && MessageBoxW(window_,L"Discard unsaved document changes or preview?",L"Native CMYK",MB_YESNO|MB_ICONWARNING)!=IDYES) return;
        DestroyWindow(window_);
    }
    // Dispatch a native editing command as one complete transaction.
    void command(unsigned id,unsigned notification) {
        if (!ready_) return;
        if (id==close && notification==BN_CLICKED) {request_close();return;}
        if (id==cancel && notification==BN_CLICKED && busy_) {worker_.request_stop();status(L"Cancelling...");return;}
        if (busy_) return;
        if (((id==view || id==intent) && notification==CBN_SELCHANGE) || (id==original && notification==BN_CLICKED)) {refresh();return;}
        if (id==layer_choice && notification==CBN_SELCHANGE) {
            const auto index=selected(layer_choice,static_cast<unsigned>(doc_.stack().layers().size()));clear_preview();doc_.select(index);refresh();return;
        }
        if (id==passes && notification==EN_CHANGE) cleaner::sync_passes(get(passes),get(pass_slider));
        if ((id==mode && notification==CBN_SELCHANGE) || ((id==radius || id==delta || id==strength || id==caps || id==passes) && notification==EN_CHANGE) || ((id==alpha || id==stop_unchanged) && notification==BN_CLICKED)) {
            if (!proposal_.empty()) {clear_preview();refresh();}else update();return;
        }
        if (notification!=BN_CLICKED) return;
        const auto& s=doc_.state();
        switch (id) {
            case save:case export_tiff: {
                const bool tif=id==export_tiff;
                const auto p=ink_dialog(window_,tif?L"CMYK TIFF (*.tif)\0*.tif\0\0":L"Native ink project (*.ceraink)\0*.ceraink\0\0",true,tif?L"tif":L"ceraink");
                if (!p) return;const auto ext=ink_extension(*p);
                if (tif?(ext!=L".tif" && ext!=L".tiff"):ext!=L".ceraink") throw std::invalid_argument("Incorrect output extension");
                if (tif && doc_.stack().layers().size()>1U && MessageBoxW(window_,L"Export visible layers as one device-sample composite? The editable layers remain in the project.",L"Flatten TIFF",MB_YESNO|MB_ICONQUESTION)!=IDYES) return;
                cs::ExportMetadata metadata;
                if (tif) {
                    const auto edited=ExportMetadataPrompt::run(window_,{},L"");
                    if (!edited) return;
                    metadata=*edited;
                }
                ink_publish(doc_.stack(),*p,tif,cs::jpeg_xmp_packet(metadata));if (!tif) dirty_=false;
                ExportMetadataPrompt::offer_companion(window_,p->wstring(),metadata);
                status(L"Saved new file; source unchanged");return;
            }
            case forensic_measure: {
                if (!proposal_.empty()) throw std::invalid_argument("Apply or discard the preview before measuring committed samples");
                const int choice=MessageBoxW(window_,L"Measure the selected region of the committed active ink layer. Compare with a separately opened reference? Yes: compare; No: measure only; Cancel: stop.",
                    L"Native CMYK measurement",MB_YESNOCANCEL|MB_ICONQUESTION|MB_DEFBUTTON2);
                if (choice!=IDYES && choice!=IDNO) return;
                std::optional<LayerStack> reference;
                if (choice==IDYES) {
                    const auto input=ink_dialog(window_,L"Native CMYK reference\0*.ceraink;*.pam;*.tif;*.tiff;*.jpg;*.jpeg\0All files\0*.*\0\0");
                    if (!input) return;
                    reference.emplace(ink_load(*input));
                    if (reference->layers().size()!=1U) throw std::invalid_argument("Use a single-layer reference to avoid ambiguous comparison scope");
                }
                const auto json=forensic::report(s,region_,reference?&reference->state():nullptr);
                offer_forensic_json(window_,json);
                if (!reference) return;
                const std::array<double,1> initial{1};
                const std::array fields{cs::ui_slider(L"Threshold (1-255)",1,255)};
                const auto result=ParameterPrompt::run(window_,L"Optional PBM mask. Black marks a difference at or above the threshold in any channel. Cancel skips export.",initial,fields);
                if (!result) return;
                const auto path=ink_dialog(window_,L"New ink comparison mask\0*.pbm\0\0",true,L"pbm");
                if (!path) return;
                if (ink_extension(*path)!=L".pbm" || std::filesystem::exists(*path))
                    throw std::invalid_argument("Choose a new PBM filename");
                bps::bigtiff::detail::Staging staged(*path);
                std::ofstream out(staged.path(),std::ios::binary);
                forensic::difference_mask(s,reference->state(),region_,static_cast<unsigned>((*result)[0]),out);
                out.close();if (!out) throw std::runtime_error("Cannot close ink mask");
                if (!MoveFileExW(staged.path().c_str(),path->c_str(),MOVEFILE_WRITE_THROUGH))
                    throw std::runtime_error("Cannot publish ink mask");
                status(L"Ink mask saved");return;
            }
            case profile: {
                const auto p=ink_dialog(window_,L"ICC profiles\0*.icc;*.icm\0\0");if (!p) return;
                if (MessageBoxW(window_,L"Assign this profile without converting any ink sample?",L"Assign ICC",MB_YESNO|MB_ICONQUESTION)!=IDYES) return;
                auto bytes=ink_profile(*p);clear_preview();dirty_=doc_.assign_profile(std::move(bytes))||dirty_;break;
            }
            case layer_add:clear_preview();doc_.add();dirty_=true;break;
            case layer_remove:
                if (MessageBoxW(window_,L"Remove active layer?",L"Native CMYK",MB_YESNO|MB_ICONQUESTION)!=IDYES) return;
                clear_preview();doc_.remove();dirty_=true;break;
            case layer_up:case layer_down:clear_preview();dirty_=doc_.move(id==layer_up)||dirty_;break;
            case layer_props: {
                const auto opacity=number(layer_opacity,0,255);const bool vis=checked(layer_visible),lock=checked(layer_locked);
                clear_preview();dirty_=doc_.properties(vis,lock,opacity)||dirty_;break;
            }
            case convert_icc: {
                const auto p=ink_dialog(window_,L"CMYK ICC profiles\0*.icc;*.icm\0\0");if (!p) return;
                auto bytes=ink_profile(*p);const auto render=selected(intent,4);
                if (MessageBoxW(window_,L"Convert every layer to the selected ICC, including locked layers? Ink values and appearance may change; alpha is preserved. Undo restores the previous document.",L"Convert ICC",MB_YESNO|MB_ICONWARNING)!=IDYES) return;
                clear_preview();
                // Transform all immutable planes before publishing a single undoable conversion.
                dirty_=doc_.convert_profile(std::move(bytes),[render](const State& old,std::span<const unsigned char> target){return wcs_convert(old.pixels(),old.profile(),target,render);})||dirty_;break;
            }
            case monitor_icc:case proof_icc: {
                const auto p=ink_dialog(window_,L"ICC profiles\0*.icc;*.icm\0\0");if (!p) return;
                auto bytes=ink_profile(*p,id==monitor_icc?1U:2U);
                if (id==monitor_icc) monitor_profile_=std::move(bytes);else proof_profile_=std::move(bytes);
                break;
            }
            case reset_proof:monitor_profile_.clear();proof_profile_.clear();break;
            case undo:clear_preview();dirty_=doc_.undo()||dirty_;break;
            case redo:clear_preview();dirty_=doc_.redo()||dirty_;break;
            case select_all:clear_preview();region_={0,0,s.width(),s.height()};break;
            case fill: {
                const auto p=pack(number(c,0,255),number(m,0,255),number(y,0,255),number(k,0,255),s.has_alpha()?number(a,0,255):0U);
                const auto target=selected(fill_target,s.has_alpha()?6U:5U);
                const auto mask=target?1U<<(target-1U):(s.has_alpha()?31U:15U);
                clear_preview();dirty_=doc_.fill(region_,p,mask)||dirty_;break;
            }
            case preview:start();return;
            case apply:if (!proposal_.empty()) {
                unsigned found=0;
                for (const auto tags:log_.stages) found|=tags;
                if (!found) {status(L"No corrections found");return;}
                std::vector<std::pair<unsigned,std::wstring>> choices{{3,L"All automatic findings"}};
                if (found&1U) choices.emplace_back(1,L"All pixel findings");
                if (found&2U) choices.emplace_back(2,L"All pattern findings");
                const auto pick=cleaner::choose_apply(window_,L"Use the final native samples inside the selected area.",choices);
                if (!pick) return;
                log_.restrict_to(s,proposal_,*pick);
                auto next=std::move(proposal_);clear_preview();dirty_=doc_.replace(std::move(next))||dirty_;
            }break;
            case discard:clear_preview();break;
            default:return;
        }
        refresh();
    }
    // Dispatch at the Win32 ABI boundary without letting exceptions escape.
    static LRESULT CALLBACK proc(HWND window,UINT msg,WPARAM wp,LPARAM lp) {
        auto* self=reinterpret_cast<InkWorkspace*>(GetWindowLongPtrW(window,GWLP_USERDATA));
        if (msg==WM_NCCREATE) {self=static_cast<InkWorkspace*>(reinterpret_cast<CREATESTRUCTW*>(lp)->lpCreateParams);self->window_=window;SetWindowLongPtrW(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(self));}
        if (!self) return DefWindowProcW(window,msg,wp,lp);
        try {
            switch (msg) {
                case WM_CREATE:self->build();return 0;
                case WM_SIZE:if (self->ready_ && wp!=SIZE_MINIMIZED) self->arrange();return 0;
                case WM_GETMINMAXINFO: {
                    const auto unit=self->layout_unit();RECT r{0,0,(1100*unit+19)/20,(680*unit+19)/20};
                    AdjustWindowRectEx(&r,WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN,FALSE,WS_EX_CONTROLPARENT);
                    reinterpret_cast<MINMAXINFO*>(lp)->ptMinTrackSize={r.right-r.left,r.bottom-r.top};return 0;
                }
                case WM_SETTINGCHANGE:if (self->ready_) self->arrange();return 0;
                case WM_PAINT:self->paint();return 0;
                case WM_DISPLAYCHANGE:
                    // Recreate display-dependent resources before arranging and repainting.
                    self->paint_surface_.reset();
                    if (self->ready_) self->arrange();
                    InvalidateRect(window,nullptr,FALSE);return 0;
                case WM_ERASEBKGND:return 1;
                case WM_HSCROLL:
                    if (reinterpret_cast<HWND>(lp)==self->get(pass_slider))
                        cleaner::slide_passes(self->get(passes),self->get(pass_slider));
                    return 0;
                case WM_COMMAND:self->command(LOWORD(wp),HIWORD(wp));return 0;
                case WM_TIMER:if (wp==1) self->finish();return 0;
                case WM_LBUTTONDOWN:if (!self->busy_ && PtInRect(&self->image_,POINT{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)})) {self->drag_=self->hit({GET_X_LPARAM(lp),GET_Y_LPARAM(lp)});SetCapture(window);}return 0;
                case WM_LBUTTONUP:if (self->drag_) {
                    const auto first=*self->drag_,lastp=self->hit({GET_X_LPARAM(lp),GET_Y_LPARAM(lp)});self->drag_.reset();ReleaseCapture();
                    self->clear_preview();self->region_={std::min(first.first,lastp.first),std::min(first.second,lastp.second),std::max(first.first,lastp.first)-std::min(first.first,lastp.first)+1U,std::max(first.second,lastp.second)-std::min(first.second,lastp.second)+1U};self->refresh();
                }return 0;
                case WM_CAPTURECHANGED:self->drag_.reset();return 0;
                case WM_CLOSE:self->request_close();return 0;
                case WM_DESTROY:KillTimer(window,1);return 0;
                case WM_NCDESTROY:SetWindowLongPtrW(window,GWLP_USERDATA,0);self->window_=nullptr;break;
                default:break;
            }
        } catch (const std::exception& e) {
            if (msg==WM_CREATE) {self->failure_=std::current_exception();return -1;}
            self->update();MessageBoxW(window,wide_error(e.what()).c_str(),L"Native CMYK",MB_OK|MB_ICONERROR);return 0;
        } catch (...) {if (msg==WM_CREATE) {self->failure_=std::current_exception();return -1;}MessageBoxW(window,L"Unknown CMYK workspace error",L"Native CMYK",MB_OK|MB_ICONERROR);return 0;}
        return DefWindowProcW(window,msg,wp,lp);
    }
};
} // namespace
// Open a dedicated native ink workspace from the main File menu.
void open_workspace(HWND owner,const std::optional<std::filesystem::path>& path) {
    auto p=path;
    if (!p) p=ink_dialog(owner,L"Native CMYK images\0*.ceraink;*.pam;*.tif;*.tiff;*.jpg;*.jpeg\0All files\0*.*\0\0");
    if (p) InkWorkspace(owner,ink_load(*p),false).run();
}
// Create a blank native CMYK or CMYKA document without touching the active RGB document.
void new_workspace(HWND owner) {
    const auto size=SizePrompt::run(owner,L"New native CMYK raster (max 8M pixels)",{1600,900});if (!size) return;
    const int alpha=MessageBoxW(owner,L"Include an independent straight-alpha channel?",L"Native CMYK",MB_YESNOCANCEL|MB_ICONQUESTION);
    if (alpha==IDCANCEL) return;
    if (alpha!=IDYES && alpha!=IDNO) throw std::runtime_error("CMYK alpha choice failed");
    InkWorkspace(owner,LayerStack(blank(static_cast<unsigned>(size->width),static_cast<unsigned>(size->height),alpha==IDYES)),true).run();
}
} // namespace cs::ink
