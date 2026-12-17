// Included inside the Windows application namespace, after the shared modal controls.
// Edit twelve bounded text fields independently of the source document.
class ExportMetadataPrompt {
public:
    // Return only an explicitly accepted metadata draft.
    static std::optional<cs::ExportMetadata> run(HWND owner,const cs::ExportMetadata& current,const std::wstring& source,unsigned frame=0,bool companion=false) {
        ExportMetadataPrompt dialog(current,source);dialog.frame_=frame;dialog.companion_=companion;
        // Win32 dialog template with empty menu, default class and empty title.
        struct alignas(DWORD) Template {DLGTEMPLATE header;WORD menu=0,window_class=0,title=0;};
        static_assert(offsetof(Template,menu)==sizeof(DLGTEMPLATE));
        Template layout{};layout.header.style=WS_POPUP|WS_CAPTION|WS_SYSMENU|DS_MODALFRAME|DS_CENTER;
        layout.header.cx=348;layout.header.cy=316;
        const auto result=DialogBoxIndirectParamW(GetModuleHandleW(nullptr),&layout.header,owner,&procedure,reinterpret_cast<LPARAM>(&dialog));
        if (dialog.failure_) std::rethrow_exception(dialog.failure_);
        if (result==-1) throw std::runtime_error("Cannot create export metadata editor");
        if (result!=IDOK) return std::nullopt;
        return std::move(dialog.draft_);
    }
    // A companion is optional and independent of a successfully published native file.
    static void offer_companion(HWND owner,const std::wstring& target,const cs::ExportMetadata& current={}) {
        if (MessageBoxW(owner,L"The output has been saved. Create a separate XMP metadata file alongside it?",
                        L"View/edit Metadata",MB_YESNO|MB_ICONQUESTION|MB_DEFBUTTON2)==IDYES)
            static_cast<void>(run(owner,current,target,0,true));
    }
private:
    bool companion_=false;
    enum : int { First=210, Label=230, Page=250, Edit, Load, Software, Clear, ImportXmp, SaveXmp, Inspect };
    bool editorial_=false;
    // Keep the dialog height constant on small screens.
    void page(HWND owner) const {
        for (int i=0;i<cs::ExportMetadata::Count;++i) {
            const int state=(i>=cs::ExportMetadata::Headline)==editorial_?SW_SHOW:SW_HIDE;
            ShowWindow(GetDlgItem(owner,First+i),state);
            ShowWindow(GetDlgItem(owner,Label+i),state);
        }
        SetDlgItemTextW(owner,Page,editorial_?L"Basic":L"Editorial");
    }
    cs::ExportMetadata draft_;
    unsigned frame_=0;
    std::wstring source_;
    std::exception_ptr failure_;
    // Retain a separate draft and a read-only source path.
    ExportMetadataPrompt(const cs::ExportMetadata& metadata,const std::wstring& source):draft_(metadata),source_(source) {}
    // Create a dialog-unit control using the shared GUI font.
    static HWND child(HWND owner,const wchar_t* type,const wchar_t* text,DWORD style,int id,int x,int y,int w,int h) {
        RECT r{x,y,x+w,y+h};if (!MapDialogRect(owner,&r)) throw std::runtime_error("Cannot map metadata dialog units");
        const HWND result=CreateWindowExW(0,type,text,WS_CHILD|WS_VISIBLE|style,r.left,r.top,r.right-r.left,r.bottom-r.top,owner,
            reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),GetModuleHandleW(nullptr),nullptr);
        if (!result) throw std::runtime_error("Cannot create metadata control");
        use_gui_font(result);return result;
    }
    // Read every field from the controls, checking the byte limit after Unicode conversion.
    void collect(HWND owner) {
        cs::ExportMetadata next;next.edit=IsDlgButtonChecked(owner,Edit)==BST_CHECKED;
        for (std::size_t i=0;i<next.text.size();++i) {
            const HWND edit=GetDlgItem(owner,First+static_cast<int>(i));
            const int size=GetWindowTextLengthW(edit);std::wstring value(static_cast<std::size_t>(size)+1U,L'\0');
            const int count=GetWindowTextW(edit,value.data(),size+1);value.resize(static_cast<std::size_t>(count));
            next.text[i]=to_utf8(value);
        }
        next.validate();draft_=std::move(next);
    }
    // Display the draft without changing any source metadata.
    void fill(HWND owner) const {
        CheckDlgButton(owner,Edit,draft_.edit?BST_CHECKED:BST_UNCHECKED);
        for (std::size_t i=0;i<draft_.text.size();++i) SetDlgItemTextW(owner,First+static_cast<int>(i),from_utf8(draft_.text[i]).c_str());
    }
    // Build the editor and make optional source-field import explicit.
    void build(HWND owner) {
        SetWindowTextW(owner,L"View/edit Metadata");
        child(owner,L"BUTTON",L"Embed edited fields on export (uncheck for sidecar only)",BS_AUTOCHECKBOX|WS_TABSTOP,Edit,8,7,328,14);
        for (std::size_t i=0;i<draft_.text.size();++i) {
            const int y=26+static_cast<int>(i%cs::ExportMetadata::Headline)*29;
            const auto title=from_utf8(std::string(cs::ExportMetadata::names[i]));
            child(owner,L"STATIC",title.c_str(),0,Label+static_cast<int>(i),8,y,66,13);
            HWND control=child(owner,L"EDIT",L"",WS_BORDER|WS_TABSTOP|ES_MULTILINE|ES_AUTOVSCROLL|WS_VSCROLL,First+static_cast<int>(i),78,y,260,25);
            SendMessageW(control,EM_SETLIMITTEXT,cs::ExportMetadata::field_limit,0);
        }
        child(owner,L"BUTTON",L"Editorial",WS_TABSTOP,Page,275,204,63,16);
        page(owner);
        child(owner,L"BUTTON",L"Read source fields",WS_TABSTOP,Load,8,204,95,16);
        EnableWindow(GetDlgItem(owner,Load),!source_.empty());
        child(owner,L"BUTTON",L"Use product name",WS_TABSTOP,Software,108,204,95,16);
        child(owner,L"BUTTON",L"Clear all",WS_TABSTOP,Clear,208,204,62,16);
        child(owner,L"STATIC",L"PNG/JPEG/TIFF: UTF-8. GIF/TGA: ASCII. TGA: Author, Software, Comment. PAT: Title only. Text is not a digital signature or proof of rights.",0,0,8,222,326,29);
        child(owner,L"BUTTON",L"OK",WS_TABSTOP|BS_DEFPUSHBUTTON,IDOK,220,297,56,15);
        child(owner,L"BUTTON",L"Cancel",WS_TABSTOP,IDCANCEL,282,297,56,15);
        child(owner,L"BUTTON",L"Read .xmp...",WS_TABSTOP,ImportXmp,8,253,95,16);
        child(owner,L"BUTTON",L"Save new .xmp...",WS_TABSTOP,SaveXmp,108,253,95,16);
        child(owner,L"BUTTON",L"Inspect source...",WS_TABSTOP,Inspect,208,253,110,16);
        EnableWindow(GetDlgItem(owner,Inspect),!source_.empty());
        child(owner,L"STATIC",L"Sidecars are saved immediately. Cancel does not remove a saved file. Projects retain both pages.",0,0,8,272,330,23);
        fill(owner);
        if (companion_) {
            ShowWindow(GetDlgItem(owner,Edit),SW_HIDE);
            child(owner,L"STATIC",L"Separate XMP only. The saved output remains unchanged.",0,0,8,7,328,14);
            SetDlgItemTextW(owner,IDOK,L"Save .xmp");
            ShowWindow(GetDlgItem(owner,SaveXmp),SW_HIDE);
        }
    }
    // Exchange explicit XMP files without modifying or replacing an original.
    bool exchange(HWND owner,bool save) {
        std::vector<wchar_t> filename(32768);
        if (save && !source_.empty()) {
            const auto suggested=source_+L".xmp";
            if (suggested.size()<filename.size()) std::copy(suggested.begin(),suggested.end(),filename.begin());
        }
        OPENFILENAMEW dialog{};dialog.lStructSize=sizeof(dialog);dialog.hwndOwner=owner;
        dialog.lpstrFilter=L"PictureStudio XMP (*.xmp)\0*.xmp\0\0";
        dialog.lpstrFile=filename.data();dialog.nMaxFile=static_cast<DWORD>(filename.size());
        dialog.lpstrDefExt=L"xmp";dialog.Flags=OFN_EXPLORER|OFN_PATHMUSTEXIST|OFN_NOCHANGEDIR|(save?0U:OFN_FILEMUSTEXIST);
        if (!(save?GetSaveFileNameW(&dialog):GetOpenFileNameW(&dialog))) {
            if (CommDlgExtendedError()) throw std::runtime_error("XMP file dialog failed");
            return false;
        }
        const std::filesystem::path path(filename.data());
        if (lstrcmpiW(path.extension().c_str(),L".xmp")) throw std::invalid_argument("Choose an .xmp filename");
        if (save) {
            collect(owner);
            auto copy=draft_;copy.edit=true;
            const auto packet=cs::jpeg_xmp_packet(copy);
            if (packet.empty()) throw std::invalid_argument("Enter at least one field before writing XMP");
            bps::bigtiff::detail::Staging stage(path);
            std::ofstream out(stage.path(),std::ios::binary);
            out<<packet;out.close();
            if (!out) throw std::runtime_error("Cannot write XMP file");
            std::filesystem::create_hard_link(stage.path(),path);
        } else {
            std::ifstream in(path,std::ios::binary);
            auto next=cs::read_studio_xmp(in);
            next.edit=IsDlgButtonChecked(owner,Edit)==BST_CHECKED;
            draft_=std::move(next);fill(owner);
        }
        return true;
    }
    // Dispatch dialog commands without allowing an exception across Win32.
    static INT_PTR CALLBACK procedure(HWND owner,UINT message,WPARAM wp,LPARAM lp) noexcept {
        auto* self=reinterpret_cast<ExportMetadataPrompt*>(GetWindowLongPtrW(owner,DWLP_USER));
        if (message==WM_INITDIALOG) {self=reinterpret_cast<ExportMetadataPrompt*>(lp);SetWindowLongPtrW(owner,DWLP_USER,reinterpret_cast<LONG_PTR>(self));}
        if (!self) return FALSE;
        try {
            if (message==WM_INITDIALOG) {self->build(owner);return TRUE;}
            if (message==WM_COMMAND) switch (LOWORD(wp)) {
                case IDOK:
                    if (self->companion_) {
                        if (!self->exchange(owner,true)) return TRUE;
                    } else self->collect(owner);
                    EndDialog(owner,IDOK);return TRUE;
                case IDCANCEL:EndDialog(owner,IDCANCEL);return TRUE;
                case Page:self->editorial_=!self->editorial_;self->page(owner);return TRUE;
                case ImportXmp:case SaveXmp:self->exchange(owner,LOWORD(wp)==SaveXmp);return TRUE;
                case Inspect:{
                    const auto report=cs::read_image_metadata_report(self->source_);
                    HelpViewer::show(owner,report.c_str(),L"Image source metadata",true);return TRUE;
                }
                case Load:
                    if (MessageBoxW(owner,L"Read managed PNG, TGA, PAT or JPEG/TIFF IFD text? Own JPEG XMP is supported. Other fields are omitted. This replaces the current draft.",L"Partial metadata import",MB_OKCANCEL|MB_ICONWARNING)==IDOK) {
                        self->draft_=cs::read_image_export_metadata(self->source_,self->frame_);self->draft_.edit=true;self->fill(owner);
                    }
                    return TRUE;
                case Software:SetDlgItemTextW(owner,First+static_cast<int>(cs::ExportMetadata::Software),L"bformless PictureStudio");CheckDlgButton(owner,Edit,BST_CHECKED);return TRUE;
                case Clear:self->draft_={};self->draft_.edit=true;self->fill(owner);return TRUE;
                default:break;
            }
            if (message==WM_CLOSE) {EndDialog(owner,IDCANCEL);return TRUE;}
        } catch (const std::exception& e) {
            if (message==WM_INITDIALOG) {self->failure_=std::current_exception();EndDialog(owner,IDCANCEL);}
            else MessageBoxW(owner,wide_error(e.what()).c_str(),L"Metadata error",MB_OK|MB_ICONERROR);
            return TRUE;
        } catch (...) {self->failure_=std::current_exception();EndDialog(owner,IDCANCEL);return TRUE;}
        return FALSE;
    }
};

// Own the selected output suffix and the exact options passed to the final encoder.
using ExportRequest=cs::ExportTrialRequest;

// Present a bounded original/actual-encoded preview and non-destructive export settings.
class ExportPrompt {
public:
    // Freeze the source on the UI thread, then run all trial encodes on a cancellable worker.
    static std::optional<ExportRequest> run(HWND owner,std::wstring extension,bool fixed,cs::Document& document,
        cs::Rect region,const cs::PixelSelection* mask,const std::wstring& metadata_source,bool source_png,bool include_draft,unsigned source_frame) {
        ExportPrompt prompt(std::move(extension),fixed,cs::plan_export_preview(region,document.width(),document.height()),metadata_source,source_png);
        if (include_draft) {prompt.metadata_=document.metadata();prompt.source_frame_=source_frame;}
        prompt.snapshot(document,region,mask);
        WNDCLASSW cls{};cls.lpfnWndProc=&procedure;cls.hInstance=GetModuleHandleW(nullptr);cls.hCursor=LoadCursorW(nullptr,IDC_ARROW);
        cls.hbrBackground=GetSysColorBrush(COLOR_BTNFACE);cls.lpszClassName=L"BformlessPictureStudio_ExportPreview56";
        if (!RegisterClassW(&cls) && GetLastError()!=ERROR_CLASS_ALREADY_EXISTS) throw std::runtime_error("Cannot register export preview");
        MONITORINFO monitor{};monitor.cbSize=sizeof(monitor);
        RECT area{0,0,1280,780};if (GetMonitorInfoW(MonitorFromWindow(owner,MONITOR_DEFAULTTONEAREST),&monitor)) area=monitor.rcWork;
        const int w=std::min(1450,static_cast<int>(area.right-area.left)),h=std::min(810,static_cast<int>(area.bottom-area.top));
        const auto window=CreateWindowExW(WS_EX_DLGMODALFRAME,cls.lpszClassName,L"Export preview",WS_POPUP|WS_CAPTION|WS_SYSMENU|WS_THICKFRAME|WS_MAXIMIZEBOX|WS_CLIPCHILDREN,
            area.left+(area.right-area.left-w)/2,area.top+(area.bottom-area.top-h)/2,w,h,owner,nullptr,cls.hInstance,&prompt);
        if (!window) {if (prompt.fatal_) std::rethrow_exception(prompt.fatal_);throw std::runtime_error("Cannot create export preview");}
        EnableWindow(owner,FALSE);ShowWindow(window,SW_SHOW);SetFocus(prompt.control(Format));
        MSG msg{};while (IsWindow(window)) {
            const BOOL code=GetMessageW(&msg,nullptr,0,0);
            if (code<=0) {if (code==0) PostQuitMessage(static_cast<int>(msg.wParam));break;}
            if (!IsDialogMessageW(window,&msg)) {TranslateMessage(&msg);DispatchMessageW(&msg);}
        }
        if (prompt.worker_.joinable()) {prompt.worker_.request_stop();prompt.worker_.join();}
        if (IsWindow(window)) DestroyWindow(window);
        EnableWindow(owner,TRUE);SetActiveWindow(owner);
        if (prompt.fatal_) std::rethrow_exception(prompt.fatal_);
        if (!prompt.accepted_) return std::nullopt;
        return ExportRequest{std::move(prompt.extension_),std::move(prompt.settings_)};
    }
private:
    enum : int { Format=300, PngColor, Quality, Subsampling, PngLevel, PngFilter, PaletteMode, Count, Threshold, Tiff,
        Transparency, Interlace, Alpha, PnmAscii, Optimize, Preserve, PaletteEdit, Matte, Metadata, Dither, KeyStatus, Manual, ClearKeys,
        Refresh, Stop, View, Tool, Fit, Status, PixelStatus, Slot, ExportTrial, Profiles };
    static constexpr int left_width=322,grid_x=10,grid_y=426,cell_w=18,cell_h=12;
    HWND window_{};bool building_=true,fixed_,source_png_,accepted_=false,closing_=false,dragging_=false;
    cs::PngTrialPlan plan_;
    unsigned source_frame_=0;
    int width_,height_;std::wstring extension_,metadata_source_;
    std::vector<std::wstring> formats_;
    cs::ImageExportOptions settings_{};cs::ExportMetadata metadata_{};cs::Pixel matte_=0xffffffffU;
    std::vector<cs::Pixel> original_,original_display_,custom_,source_keys_,palette_keys_;
    PaintSurface paint_surface_;
    cs::ExportTrials trials_;std::uint64_t draft_revision_=0,pending_revision_=0;unsigned pending_slot_=0;
    ExportRequest pending_request_;
    std::optional<cs::IndexedPalette> palette_;
    cs::PreviewViewport viewport_;cs::Point last_drag_{};cs::Rect drag_pane_{};UINT pan_release_=0;
    std::jthread worker_;std::atomic<bool> done_{false};std::atomic<unsigned> progress_{0};
    cs::EncodedExportPreview pending_;std::exception_ptr worker_error_,fatal_;
    // Keep source and settings local to this modal window.
    ExportPrompt(std::wstring ext,bool fixed,cs::PngTrialPlan plan,const std::wstring& source,bool png):fixed_(fixed),source_png_(png),plan_(plan),width_(plan.width),height_(plan.height),extension_(std::move(ext)),metadata_source_(source),trials_(width_,height_) {}
    // Render an exact snapshot or a bounded and explicitly labelled source sample.
    void snapshot(cs::Document& doc,cs::Rect region,const cs::PixelSelection* mask) {
        if (plan_.reduced()) {
            auto sample=cs::capture_png_trial(doc,region,mask);
            if (sample.plan.width!=width_||sample.plan.height!=height_) throw std::logic_error("Export sample plan mismatch");
            original_=std::move(sample.pixels);original_display_=display(original_);return;
        }
        original_.resize(static_cast<std::size_t>(width_)*static_cast<std::size_t>(height_));
        auto tile=std::make_unique<cs::Tile>(),scratch=std::make_unique<cs::Tile>();
        for (int ty=0;ty<(height_+cs::tile_side-1)/cs::tile_side;++ty) for (int tx=0;tx<(width_+cs::tile_side-1)/cs::tile_side;++tx) {
            cs::render_region_tile(doc,region,tx,ty,*tile,*scratch,mask);
            const int rows=std::min(cs::tile_side,height_-ty*cs::tile_side),cols=std::min(cs::tile_side,width_-tx*cs::tile_side);
            for (int y=0;y<rows;++y) std::copy_n(tile->data()+static_cast<std::size_t>(y)*cs::tile_side,cols,
                original_.data()+(static_cast<std::size_t>(ty)*cs::tile_side+static_cast<std::size_t>(y))*static_cast<std::size_t>(width_)+static_cast<std::size_t>(tx)*cs::tile_side);
        }
        original_display_=display(original_);
    }
    // Composite preview pixels on an encoded-RGB checkerboard without modifying their stored ARGB values.
    [[nodiscard]] std::vector<cs::Pixel> display(std::span<const cs::Pixel> pixels) const {
        if (pixels.size()!=static_cast<std::size_t>(width_)*static_cast<std::size_t>(height_)) throw std::invalid_argument("Preview pixel extent mismatch");
        std::vector<cs::Pixel> result(pixels.size());
        for (int y=0;y<height_;++y) for (int x=0;x<width_;++x) {
            const auto i=static_cast<std::size_t>(y)*static_cast<std::size_t>(width_)+static_cast<std::size_t>(x);
            const auto bg=((x/8+y/8)%2==0)?0xffeeeeeeU:0xffaaaaaaU;
            unsigned char rgb[3];cs::to_bgr_bytes(rgb,pixels[i],false,bg);result[i]=cs::rgba(rgb[2],rgb[1],rgb[0]);
        }
        return result;
    }
    // Access a control by its local identifier.
    [[nodiscard]] HWND control(int id) const noexcept {return GetDlgItem(window_,id);}
    // Create a physical-pixel child control.
    HWND child(const wchar_t* type,const wchar_t* title,DWORD style,int id,int x,int y,int w,int h) const {
        HWND result=CreateWindowExW(0,type,title,WS_CHILD|WS_VISIBLE|style,x,y,w,h,window_,reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),GetModuleHandleW(nullptr),nullptr);
        if (!result) throw std::runtime_error("Cannot create export preview control");
        use_gui_font(result);return result;
    }
    // Populate a dropdown with an explicit initial selection.
    void combo(int id,const wchar_t* title,int y,std::initializer_list<const wchar_t*> names,int initial) const {
        child(L"STATIC",title,0,0,10,y+3,126,22);
        auto box=child(L"COMBOBOX",L"",WS_TABSTOP|CBS_DROPDOWNLIST|WS_VSCROLL,id,140,y,170,260);
        for (auto name:names) if (SendMessageW(box,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(name))<0) throw std::runtime_error("Cannot populate export choice");
        SendMessageW(box,CB_SETCURSEL,initial,0);
    }
    // Create a bounded numeric edit.
    void number(int id,const wchar_t* title,int y,const wchar_t* initial) const {
        child(L"STATIC",title,0,0,10,y+3,128,22);auto edit=child(L"EDIT",initial,WS_BORDER|WS_TABSTOP|ES_AUTOHSCROLL,id,140,y,170,22);
        SendMessageW(edit,EM_SETLIMITTEXT,8U,0);
    }
    // Create a two-state option.
    void check(int id,const wchar_t* title,int x,int y,int w,bool value) const {
        child(L"BUTTON",title,WS_TABSTOP|BS_AUTOCHECKBOX,id,x,y,w,24);CheckDlgButton(window_,id,value?BST_CHECKED:BST_UNCHECKED);
    }
    // Get the current combo index; an unset choice is invalid.
    [[nodiscard]] int selected(int id) const {const auto n=SendMessageW(control(id),CB_GETCURSEL,0,0);if (n<0) throw std::invalid_argument("Select an export option");return static_cast<int>(n);}
    // Read a checkbox from the current staged settings.
    [[nodiscard]] bool checked(int id) const noexcept {return IsDlgButtonChecked(window_,id)==BST_CHECKED;}
    // Parse a bounded integer strictly.
    [[nodiscard]] unsigned integer(int id,unsigned lo,unsigned hi) const {
        wchar_t text[16]{};GetWindowTextW(control(id),text,16);unsigned n=0U;if (!text[0]) throw std::invalid_argument("Enter a numeric export option");
        for (const wchar_t* p=text;*p;++p) {if (*p<L'0' || *p>L'9' || n>hi) throw std::invalid_argument("Invalid numeric export option");n=n*10U+static_cast<unsigned>(*p-L'0');}
        if (n<lo || n>hi) throw std::invalid_argument("Numeric export option is outside its permitted range");return n;
    }
    // Identify native or format-specific option groups by the canonical extension.
    [[nodiscard]] bool png() const noexcept {return extension_==L".png";}
    [[nodiscard]] bool gif() const noexcept {return extension_==L".gif";}
    [[nodiscard]] bool jpeg() const noexcept {return extension_==L".jpg"||extension_==L".jpeg"||extension_==L".jpe"||extension_==L".jfif";}
    [[nodiscard]] bool tiff() const noexcept {return extension_==L".tif"||extension_==L".tiff";}
    [[nodiscard]] bool bmp() const noexcept {return extension_==L".bmp"||extension_==L".dib";}
    // Identify native TGA options independently of generic codec alpha.
    [[nodiscard]] bool tga() const noexcept {return extension_==L".tga";}
    [[nodiscard]] bool pnm() const noexcept {return extension_==L".pbm"||extension_==L".pgm"||extension_==L".ppm"||extension_==L".pnm"||extension_==L".pam";}
    [[nodiscard]] bool generic() const noexcept {return !png()&&!gif()&&!jpeg()&&!tiff()&&!bmp()&&!pnm()&&extension_!=L".ico";}
    [[nodiscard]] bool indexed() const {return gif()||(png()&&selected(PngColor)==3);}
    // Report status without presenting stale measurements as current.
    void status(const std::wstring& text) const {SetWindowTextW(control(Status),text.c_str());}
    // Build the options and tools once; resize only the preview area.
    void build() {
        formats_=cs::available_export_extensions();
        if (formats_.empty()) throw std::runtime_error("No export encoders available");
        child(L"STATIC",L"Format",0,0,10,11,126,22);
        auto list=child(L"COMBOBOX",L"",WS_TABSTOP|CBS_DROPDOWNLIST|WS_VSCROLL,Format,140,8,170,380);
        for (const auto& ext:formats_) if (SendMessageW(list,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(ext.c_str()))<0) throw std::runtime_error("Cannot populate export formats");
        auto found=std::find(formats_.begin(),formats_.end(),extension_);
        if (found==formats_.end()) {if (fixed_) throw std::invalid_argument("The opened file's suffix has no available export encoder");found=std::find(formats_.begin(),formats_.end(),L".png");if (found==formats_.end()) found=formats_.begin();extension_=*found;}
        SendMessageW(list,CB_SETCURSEL,std::distance(formats_.begin(),found),0);EnableWindow(list,!fixed_);
        combo(PngColor,L"PNG color",36,{L"Auto RGB / RGBA",L"RGBA32",L"RGB24 (opaque)",L"Indexed PNG8"},0);
        number(Quality,L"JPEG quality",64,L"90");
        combo(Subsampling,L"JPEG chroma",92,{L"Encoder default",L"4:2:0",L"4:2:2",L"4:4:4",L"4:4:0"},0);
        combo(PngLevel,L"PNG compression",120,{L"0",L"1",L"2",L"3",L"4",L"5",L"6",L"7",L"8",L"9"},6);
        combo(PngFilter,L"PNG filter",148,{L"Adaptive",L"None",L"Sub",L"Up",L"Average",L"Paeth"},0);
        combo(PaletteMode,L"Palette",176,{plan_.reduced()?L"Sample adaptive":L"Image adaptive",L"Uniform RGB",L"Custom"},plan_.reduced()?1:0);
        number(Count,L"Maximum colors",204,L"256");number(Threshold,L"Alpha / PBM limit",232,L"128");
        combo(Tiff,L"TIFF compression",260,{L"LZW",L"ZIP",L"Uncompressed"},0);
        check(Transparency,L"Binary transparency",10,288,180,true);check(Interlace,L"Interlaced",196,288,116,false);
        check(Alpha,L"BMP / codec alpha",10,312,180,true);check(PnmAscii,L"PNM ASCII",196,312,116,false);
        check(Optimize,L"PNG optimize",10,336,138,false);check(Preserve,L"Keep PNG text / DPI",150,336,160,false);
        child(L"BUTTON",L"Palette...",WS_TABSTOP,PaletteEdit,10,364,70,26);
        child(L"BUTTON",L"Matte...",WS_TABSTOP,Matte,84,364,66,26);
        child(L"BUTTON",L"View/edit Metadata",WS_TABSTOP,Metadata,154,364,156,26);
        number(Dither,L"Ordered dither %",398,L"0");
        child(L"STATIC",L"",0,KeyStatus,10,622,300,22);
        child(L"BUTTON",L"RGB key...",WS_TABSTOP,Manual,10,648,142,26);
        child(L"BUTTON",L"Clear keys",WS_TABSTOP,ClearKeys,162,648,148,26);
        child(L"BUTTON",L"Refresh preview",WS_TABSTOP,Refresh,left_width,8,126,26);
        child(L"BUTTON",L"Stop",WS_TABSTOP,Stop,left_width+131,8,58,26);
        auto view=child(L"COMBOBOX",L"",WS_TABSTOP|CBS_DROPDOWNLIST,View,left_width+194,8,136,135);
        for (const auto name:{L"Original",L"Encoded",L"2-up compare"}) SendMessageW(view,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(name));
        if (trials_.capacity()==3U) SendMessageW(view,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(L"4-up compare"));
        SendMessageW(view,CB_SETCURSEL,0,0);
        auto tool=child(L"COMBOBOX",L"",WS_TABSTOP|CBS_DROPDOWNLIST,Tool,left_width+335,8,155,135);
        for (const auto name:{L"Inspect pixel",L"Pan",L"Toggle source RGB",L"Toggle palette RGB"}) SendMessageW(tool,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(name));SendMessageW(tool,CB_SETCURSEL,0,0);
        child(L"BUTTON",L"Fit",WS_TABSTOP,Fit,left_width+495,8,52,26);
        auto slots=child(L"COMBOBOX",L"",WS_TABSTOP|CBS_DROPDOWNLIST,Slot,left_width,36,100,110);
        for (unsigned i=0;i<std::max(1U,trials_.capacity());++i) {
            const std::wstring name=L"Trial "+std::wstring(1,static_cast<wchar_t>(L'A'+i));
            if (SendMessageW(slots,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(name.c_str()))<0) throw std::runtime_error("Cannot create comparison slots");
        }
        SendMessageW(slots,CB_SETCURSEL,0,0);
        child(L"BUTTON",L"Profiles...",WS_TABSTOP,Profiles,left_width+106,36,100,24);
        child(L"STATIC",L"Click to inspect; mouse wheel zooms; choose Pan to drag.",SS_LEFT,PixelStatus,left_width+212,38,368,22);
        child(L"STATIC",L"",SS_LEFT,Status,left_width,0,580,46);
        child(L"BUTTON",L"Export current...",WS_TABSTOP|BS_DEFPUSHBUTTON,IDOK,0,0,124,28);
        child(L"BUTTON",L"Export trial...",WS_TABSTOP,ExportTrial,0,0,120,28);
        child(L"BUTTON",L"Cancel",WS_TABSTOP,IDCANCEL,0,0,100,28);
        building_=false;update_controls();layout();invalidate_trial();
        // Generate the palette on the first explicit refresh, not during window creation.
    }
    // Keep the preview and bottom status within the current client bounds.
    void layout() const {
        if (building_) return;RECT r{};GetClientRect(window_,&r);const int w=static_cast<int>(r.right),h=static_cast<int>(r.bottom);
        MoveWindow(control(PixelStatus),left_width+212,38,std::max(1,w-left_width-220),22,TRUE);
        MoveWindow(control(Status),left_width,h-84,std::max(1,w-left_width-12),46,TRUE);
        MoveWindow(control(ExportTrial),w-352,h-34,120,28,TRUE);MoveWindow(control(IDOK),w-226,h-34,118,28,TRUE);MoveWindow(control(IDCANCEL),w-102,h-34,92,28,TRUE);
    }
    // Enable only applicable settings and prevent concurrent edits during a trial.
    void update_controls() const {
        const bool idle=!worker_.joinable(),idx=indexed();
        EnableWindow(control(Format),idle&&!fixed_);EnableWindow(control(PngColor),idle&&png());
        for (int id:{Quality,Subsampling}) EnableWindow(control(id),idle&&jpeg());
        for (int id:{PngLevel,PngFilter}) EnableWindow(control(id),idle&&png()&&!checked(Optimize));
        EnableWindow(control(Optimize),idle&&png()&&!idx);EnableWindow(control(Preserve),idle&&png()&&source_png_);
        for (int id:{PaletteMode,Count,Transparency,PaletteEdit,Dither}) EnableWindow(control(id),idle&&idx);
        EnableWindow(control(Threshold),idle&&(idx||extension_==L".pbm"));EnableWindow(control(Tiff),idle&&tiff());
        EnableWindow(control(Interlace),idle&&(png()||gif()));EnableWindow(control(Alpha),idle&&(bmp()||generic()));
        SetWindowTextW(control(PnmAscii),tga()?L"TGA raw":L"PNM ASCII");
        EnableWindow(control(PnmAscii),idle&&(tga()||(pnm()&&extension_!=L".pam")));
        for (int id : std::array<int, 5>{Matte, Metadata, Manual, ClearKeys, IDOK}) EnableWindow(control(id), idle);
        EnableWindow(control(Profiles),idle);
        EnableWindow(control(Refresh),idle&&!original_.empty());EnableWindow(control(Stop),!idle);
        EnableWindow(control(Slot),idle&&trials_.capacity()>1U);
        EnableWindow(control(ExportTrial),idle&&trials_.get(static_cast<unsigned>(selected(Slot)))!=nullptr);
    }
    // Capture only applicable settings; freeze adaptive colors only when keyed palette entries need exact identity.
    [[nodiscard]] cs::ExportPreset capture_profile(std::string name,bool resolve_adaptive=false) {
        cs::ExportPreset p;p.name=std::move(name);p.extension=to_utf8(extension_);p.matte=matte_;p.source_keys=source_keys_;
        if (png()) {
            p.png_color=static_cast<unsigned>(selected(PngColor));p.png_level=static_cast<unsigned>(selected(PngLevel));p.png_filter=static_cast<unsigned>(selected(PngFilter));
            if (checked(Optimize)&&!indexed()) p.flags|=cs::ExportPreset::Optimize;
            if (source_png_&&checked(Preserve)) p.flags|=cs::ExportPreset::Preserve;
        }
        if (jpeg()) {
            const auto quality=read_percent(control(Quality),1.0);if (!quality) throw std::invalid_argument("JPEG quality must be in 1..100");
            p.quality_half=static_cast<unsigned>(std::lround(*quality*2.0));p.subsampling=static_cast<unsigned>(selected(Subsampling));
        }
        if (tiff()) p.tiff=static_cast<unsigned>(selected(Tiff));
        if ((png()||gif())&&checked(Interlace)) p.flags|=cs::ExportPreset::Interlace;
        if ((bmp()||generic())&&!checked(Alpha)) p.flags&=~static_cast<unsigned>(cs::ExportPreset::Alpha);
        if (pnm()&&extension_!=L".pam"&&checked(PnmAscii)) p.flags|=cs::ExportPreset::PnmAscii;
        if (tga()&&checked(PnmAscii)) p.flags|=cs::ExportPreset::TgaRaw;
        if (extension_==L".pbm") p.threshold=integer(Threshold,0,255);
        if (indexed()) {
            p.palette_mode=static_cast<unsigned>(selected(PaletteMode));p.count=integer(Count,2,256);p.threshold=integer(Threshold,0,255);p.dither=integer(Dither,0,100);
            if (!checked(Transparency)) p.flags&=~static_cast<unsigned>(cs::ExportPreset::Transparency);
            p.palette_keys=palette_keys_;
            if (p.palette_mode==2U) p.custom=custom_;
            else if (p.palette_mode==0U&&(resolve_adaptive||!p.palette_keys.empty())) {
                p.custom=indexed_options(true).custom_colors;p.palette_mode=2U;
            }
        }
        cs::validate_export_preset(p);return p;
    }
    // Restore a validated draft without changing existing trials or the metadata editor.
    void apply_profile(cs::ExportPreset p) {
        cs::validate_export_preset(p);
        auto suffix=from_utf8(p.extension);const auto found=std::find(formats_.begin(),formats_.end(),suffix);
        if (found==formats_.end()) throw std::invalid_argument("The saved profile's encoder is unavailable");
        if (fixed_&&suffix!=extension_) throw std::invalid_argument("The saved profile does not match the fixed output format");
        if (cs::export_preset_indexed(p)&&p.palette_mode==0U&&original_.empty())
            throw std::invalid_argument("This adaptive profile requires a bounded preview; choose a different profile");
        const auto quality=percent_caption(static_cast<double>(p.quality_half)/2.0),count=std::to_wstring(p.count),threshold=std::to_wstring(p.threshold),dither=std::to_wstring(p.dither);
        const bool preserve=(p.flags&cs::ExportPreset::Preserve)!=0U;
        // Synchronous control notifications must not reset the just-restored palette keys.
        building_=true;
        extension_=std::move(suffix);matte_=p.matte;custom_=std::move(p.custom);source_keys_=std::move(p.source_keys);palette_keys_=std::move(p.palette_keys);palette_.reset();
        SendMessageW(control(Format),CB_SETCURSEL,std::distance(formats_.begin(),found),0);
        SendMessageW(control(PngColor),CB_SETCURSEL,p.png_color,0);SendMessageW(control(Subsampling),CB_SETCURSEL,p.subsampling,0);
        SendMessageW(control(PngLevel),CB_SETCURSEL,p.png_level,0);SendMessageW(control(PngFilter),CB_SETCURSEL,p.png_filter,0);
        SendMessageW(control(PaletteMode),CB_SETCURSEL,p.palette_mode,0);SendMessageW(control(Tiff),CB_SETCURSEL,p.tiff,0);
        SetWindowTextW(control(Quality),quality.c_str());SetWindowTextW(control(Count),count.c_str());SetWindowTextW(control(Threshold),threshold.c_str());SetWindowTextW(control(Dither),dither.c_str());
        // Apply each persisted flag only to its corresponding checkbox.
        const auto flag=[&](int id,unsigned bit) {CheckDlgButton(window_,id,(p.flags&bit)!=0U?BST_CHECKED:BST_UNCHECKED);};
        flag(Transparency,cs::ExportPreset::Transparency);flag(Interlace,cs::ExportPreset::Interlace);flag(Alpha,cs::ExportPreset::Alpha);
        flag(PnmAscii,tga()?cs::ExportPreset::TgaRaw:cs::ExportPreset::PnmAscii);flag(Optimize,cs::ExportPreset::Optimize);
        CheckDlgButton(window_,Preserve,preserve&&source_png_?BST_CHECKED:BST_UNCHECKED);
        building_=false;update_controls();invalidate_trial();
        if (preserve&&!source_png_) MessageBoxW(window_,L"Profile loaded. PNG source metadata preservation is unavailable for this source; other settings were restored.",L"Export profile",MB_OK|MB_ICONINFORMATION);
    }
    // Resolve a separate per-user profile library; no source or output filename is persisted.
    [[nodiscard]] static std::filesystem::path profile_path() {return studio_preferences_path().parent_path()/L"ExportPresets.cep";}
    // Load the complete current bank or return an empty first-run bank.
    [[nodiscard]] static cs::ExportPresetBank read_profiles(const std::filesystem::path& path) {
        if (!std::filesystem::exists(path)) return {};
        std::ifstream input(path,std::ios::binary);if (!input) throw std::runtime_error("Cannot open export profile library");
        return cs::read_export_presets(input);
    }
    // Atomically publish the staged per-user bank through the existing preference-file helper.
    static void publish_profiles(const std::filesystem::path& path,const cs::ExportPresetBank& bank) {
        std::filesystem::create_directories(path.parent_path());
        // Write only a validated complete library before replacing its predecessor.
        publish_preference_file(path,[&](std::ostream& out) {cs::write_export_presets(out,bank);});
    }
    // Own a transient popup menu, including cleanup on construction or append failure.
    struct ProfileMenu {
        HMENU handle=CreatePopupMenu();
        // Reject failed allocation before appending any entries.
        ProfileMenu() {if (!handle) throw std::runtime_error("Cannot create export profile menu");}
        // Release the native menu on every return path.
        ~ProfileMenu() {DestroyMenu(handle);}
        // Native handles have exclusive ownership.
        ProfileMenu(const ProfileMenu&)=delete;
        // Prevent accidental duplicate ownership through assignment.
        ProfileMenu& operator=(const ProfileMenu&)=delete;
        // Add one literal menu label; double ampersands to suppress mnemonic interpretation.
        void add(UINT_PTR id,std::wstring_view label,bool enabled=true) const {
            std::wstring escaped;escaped.reserve(label.size());
            for (wchar_t c:label) {escaped+=c;if (c==L'&') escaped+=c;}
            if (!AppendMenuW(handle,MF_STRING|(enabled?MF_ENABLED:MF_GRAYED),id,escaped.c_str())) throw std::runtime_error("Cannot append export profile menu entry");
        }
    };
    // Return the chosen command ID, or zero when the popup was dismissed.
    [[nodiscard]] unsigned show_profile_menu(const ProfileMenu& menu) const {
        RECT r{};if (!GetWindowRect(control(Profiles),&r)) throw std::runtime_error("Cannot locate export profile menu");
        return static_cast<unsigned>(TrackPopupMenu(menu.handle,TPM_RETURNCMD|TPM_NONOTIFY|TPM_LEFTALIGN|TPM_TOPALIGN,r.left,r.bottom,0,window_,nullptr));
    }
    // Save, load or delete named settings with explicit replacement/deletion confirmation.
    void profile_command() {
        const auto path=profile_path();auto bank=read_profiles(path);
        ProfileMenu menu;menu.add(1U,L"Save current settings as...");menu.add(2U,L"Load saved settings...",!bank.empty());menu.add(3U,L"Delete saved settings...",!bank.empty());
        const auto action=show_profile_menu(menu);
        if (action==1U) {
            auto name=TextPrompt::run(window_,L"Export profile name (1..128 UTF-8 bytes; no metadata text is saved)",L"Export profile");if (!name) return;
            auto preset=capture_profile(to_utf8(*name));const bool replace=cs::export_preset_index(bank,preset.name)<bank.size();
            if (replace&&MessageBoxW(window_,L"Replace the existing named export profile?",L"Export profiles",MB_YESNO|MB_ICONQUESTION|MB_DEFBUTTON2)!=IDYES) return;
            if (indexed()&&selected(PaletteMode)==0&&!palette_keys_.empty()&&
                MessageBoxW(window_,L"Palette keys require a fixed palette. Save these adaptive colors as a custom palette in this profile?",L"Export profiles",MB_YESNO|MB_ICONQUESTION|MB_DEFBUTTON2)!=IDYES) return;
            cs::store_export_preset(bank,std::move(preset),replace);publish_profiles(path,bank);status(L"Export profile saved. Metadata text and source paths were not saved.");return;
        }
        if (action!=2U&&action!=3U) return;
        ProfileMenu choices;
        for (std::size_t i=0;i<bank.size();++i) choices.add(static_cast<UINT_PTR>(i+1U),from_utf8(bank[i].name)+L" ("+from_utf8(bank[i].extension)+L")");
        const auto choice=show_profile_menu(choices);if (choice==0U||choice>bank.size()) return;
        const auto at=static_cast<std::size_t>(choice-1U);
        if (action==2U) {apply_profile(std::move(bank[at]));return;}
        if (MessageBoxW(window_,(L"Delete export profile: "+from_utf8(bank[at].name)+L"?").c_str(),L"Export profiles",MB_YESNO|MB_ICONQUESTION|MB_DEFBUTTON2)!=IDYES) return;
        bank.erase(bank.begin()+static_cast<std::ptrdiff_t>(at));publish_profiles(path,bank);status(L"Export profile deleted. Current settings were not changed.");
    }
    // Derive the exact indexed options from the current controls; adaptive colors are frozen in the draft.
    [[nodiscard]] cs::IndexedOptions indexed_options(bool keys) {
        cs::IndexedOptions result;result.maximum_colors=integer(Count,2,256);result.transparency=checked(Transparency);
        result.alpha_threshold=integer(Threshold,0,255);result.matte=matte_;result.ordered_dither=integer(Dither,0,100);
        if (selected(PaletteMode)==0) {
            if (original_.empty()) throw std::invalid_argument("Adaptive palette requires a bounded preview; choose uniform or custom");
            // Supply snapshot tiles to the deterministic palette builder.
            result.custom_colors=cs::adaptive_export_palette(width_,height_,[this](int tx,int ty,cs::Tile& tile)->const cs::Tile& {cs::export_snapshot_tile(original_,width_,height_,tx,ty,tile);return tile;},result);
        } else if (selected(PaletteMode)==2) {if (custom_.empty()) throw std::invalid_argument("Define a custom palette first");result.custom_colors=custom_;}
        if (keys) result.transparent_colors=palette_keys_;
        return result;
    }
    // Build the same encoder draft used by profiles; never persist current metadata or source paths.
    [[nodiscard]] cs::ImageExportOptions collect() {
        const auto p=capture_profile("Current export",true);
        auto result=cs::export_options_from_preset(p,metadata_,metadata_source_);
        if (cs::export_preset_indexed(p)) palette_=cs::make_indexed_palette(cs::export_preset_indexed_options(p));
        return result;
    }
    // Describe a retained variant with its own format, exact trial bytes and revision.
    [[nodiscard]] std::wstring trial_label(unsigned slot) const {
        std::wstring label=L"Trial "+std::wstring(1,static_cast<wchar_t>(L'A'+slot));
        const auto* trial=trials_.get(slot);
        if (!trial) return label+L" (empty)";
        label+=L" "+trial->request.extension+L" | "+std::to_wstring(trial->encoded.bytes)+(plan_.reduced()?L" sample B":L" B");
        if (trial->revision==draft_revision_) label+=L" (current)";
        if (trial->encoded.pixels.empty()) label+=L" (no decode)";
        return label;
    }
    // Report the selected slot without implying it reflects subsequently edited options.
    void trial_status() const {
        const auto dims=cs::png_trial_scope(plan_)+L". ";
        const auto slot=static_cast<unsigned>(selected(Slot));const auto* trial=trials_.get(slot);
        std::wstring text=dims+trial_label(slot)+L" | "+std::to_wstring(trials_.capacity())+L" trial slots. ";
        if (trial) {
            if (trial->request.extension==L".png"||trial->request.extension==L".gif")
                text+=((trial->request.extension==L".png"?trial->request.options.png_interlaced:trial->request.options.gif.interlaced)?L"Interlaced. ":L"Non-interlaced. ");
            if (!trial->encoded.decode_warning.empty()) text+=L"Decoder: "+wide_error(trial->encoded.decode_warning.c_str())+L". ";
            if (trial->revision!=draft_revision_) text+=L"Frozen older settings. ";
        }
        text+=plan_.reduced()?L"Sample only; no full-size estimate. Export uses full region; palette/dither may differ.":L"Refresh replaces this slot; Export trial uses its captured settings.";status(text);
    }
    // Mark existing trials historical when settings change; keep them for comparison.
    void invalidate_trial() {
        if (draft_revision_==std::numeric_limits<std::uint64_t>::max()) {trials_.clear();draft_revision_=0;}
        ++draft_revision_;trial_status();
        const auto text=L"Source RGB: "+std::to_wstring(source_keys_.size())+L" / Palette: "+std::to_wstring(palette_keys_.size());
        SetWindowTextW(control(KeyStatus),text.c_str());InvalidateRect(window_,nullptr,FALSE);
    }
    // Rebuild a palette when its defining options change, dropping keys from the old palette.
    void reset_palette() {palette_keys_.clear();palette_.reset();}
    // Toggle one normalized RGB entry, respecting the bounded selection count.
    static void toggle(std::vector<cs::Pixel>& keys,cs::Pixel color) {
        color|=0xff000000U;const auto found=std::find(keys.begin(),keys.end(),color);
        if (found!=keys.end()) keys.erase(found);else {if (keys.size()>=cs::ExportColorKeys::limit) throw std::invalid_argument("At most 256 RGB keys per list");keys.push_back(color);}
    }
    // Open the existing palette editor with the actual current colors and capacity.
    void edit_palette() {
        auto options=indexed_options(false);auto palette=cs::make_indexed_palette(options);
        const auto first=static_cast<unsigned>(options.transparency);const auto colors=std::span<const cs::Pixel>(palette.colors).subspan(first,palette.color_count-first);
        auto draft=PalettePrompt::run(window_,colors,1U,options.maximum_colors-first,colors.front(),true,true);
        if (draft) {custom_=std::move(*draft);SendMessageW(control(PaletteMode),CB_SETCURSEL,2,0);reset_palette();palette_=cs::make_indexed_palette(indexed_options(false));invalidate_trial();}
    }
    // Select a new opaque matte color without changing document pixels.
    void choose_matte() {
        std::array<COLORREF,16> custom{};CHOOSECOLORW dlg{};dlg.lStructSize=sizeof(dlg);dlg.hwndOwner=window_;dlg.lpCustColors=custom.data();dlg.Flags=CC_RGBINIT|CC_FULLOPEN;
        dlg.rgbResult=RGB((matte_>>16U)&255U,(matte_>>8U)&255U,matte_&255U);
        if (ChooseColorW(&dlg)) {matte_=cs::rgba(GetRValue(dlg.rgbResult),GetGValue(dlg.rgbResult),GetBValue(dlg.rgbResult));reset_palette();invalidate_trial();}
    }
    // Start the actual export encoder in an independent COM apartment.
    void refresh() {
        if (worker_.joinable()||original_.empty()) return;
        cs::validate_export_trial_format(extension_,plan_);
        auto options=collect();const auto suffix=extension_;pending_={};worker_error_=nullptr;done_.store(false);progress_.store(0);
        pending_slot_=static_cast<unsigned>(selected(Slot));pending_revision_=draft_revision_;
        pending_request_={suffix,options};
        // Own all settings in the worker; original_ remains immutable until the join.
        worker_=std::jthread([this,options=std::move(options),suffix](std::stop_token stop) {
            try {
                ForensicApartment apartment;
                pending_=cs::preview_image_export(original_,width_,height_,suffix,options,stop,
                    // Report progress through a single atomic counter.
                    [this](unsigned value){progress_.store(value,std::memory_order_relaxed);});
            } catch (...) {worker_error_=std::current_exception();}
            done_.store(true,std::memory_order_release);
        });
        if (!SetTimer(window_,1,80,nullptr)) {worker_.request_stop();worker_.join();throw std::runtime_error("Cannot start export preview timer");}
        update_controls();status(L"Encoding preview...");
    }
    // Join the completed trial before accessing its buffers or error state.
    void poll() {
        if (!worker_.joinable()) return;
        if (!done_.load(std::memory_order_acquire)) {status(L"Encoding / decoding trial: "+std::to_wstring(progress_.load(std::memory_order_relaxed))+L"%");return;}
        KillTimer(window_,1);worker_.join();update_controls();if (closing_) {DestroyWindow(window_);return;}
        if (worker_error_) {std::rethrow_exception(worker_error_);}
        auto shown=pending_.pixels.empty()?std::vector<cs::Pixel>{}:display(pending_.pixels);
        trials_.replace(pending_slot_,{std::move(pending_request_),std::move(pending_),std::move(shown),pending_revision_});
        if (selected(View)==0) SendMessageW(control(View),CB_SETCURSEL,1,0);
        update_controls();trial_status();InvalidateRect(window_,nullptr,FALSE);
    }
    // Partition the preview area using a portable, independently tested layout.
    [[nodiscard]] std::array<cs::Rect,4> panes() const {
        RECT r{};GetClientRect(window_,&r);const int w=std::max(1,static_cast<int>(r.right)-left_width-8),h=std::max(1,static_cast<int>(r.bottom)-152);
        return cs::export_preview_panes({left_width,62,w,h},static_cast<unsigned>(selected(View)));
    }
    // Test a half-open preview rectangle.
    [[nodiscard]] static bool contains(cs::Rect r,cs::Point p) noexcept {return p.x>=r.x&&p.y>=r.y&&p.x-r.x<r.w&&p.y-r.y<r.h;}
    // Paint an original or decoded frame at the shared zoom with pane clipping.
    void paint_frame(HDC dc,cs::Rect pane,std::span<const cs::Pixel> pixels,const wchar_t* title) const {
        if (pane.w<=0||pane.h<=0) return;
        RECT r{pane.x,pane.y,pane.x+pane.w,pane.y+pane.h};FillRect(dc,&r,GetSysColorBrush(COLOR_APPWORKSPACE));
        if (!pixels.empty()) if (const auto dest=viewport_.destination(pane,width_,height_)) {
            const int state=SaveDC(dc);if (state) {
                IntersectClipRect(dc,r.left,r.top,r.right,r.bottom);SetStretchBltMode(dc,COLORONCOLOR);
                BITMAPINFO info{};info.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);info.bmiHeader.biWidth=width_;info.bmiHeader.biHeight=-height_;info.bmiHeader.biPlanes=1;info.bmiHeader.biBitCount=32;info.bmiHeader.biCompression=BI_RGB;
                StretchDIBits(dc,dest->x,dest->y,dest->w,dest->h,0,0,width_,height_,pixels.data(),&info,DIB_RGB_COLORS,SRCCOPY);RestoreDC(dc,state);
            }
        }
        RECT label{pane.x+4,pane.y+4,pane.x+pane.w-4,pane.y+28};SetBkMode(dc,OPAQUE);SetBkColor(dc,RGB(240,240,240));SetTextColor(dc,RGB(0,0,0));DrawTextW(dc,title,-1,&label,DT_SINGLELINE|DT_NOPREFIX|DT_LEFT|DT_END_ELLIPSIS);
    }
    // Paint the real palette, marking all entries mapped to the reserved transparent index.
    void paint_grid(HDC dc) const {
        RECT grid{grid_x,grid_y,grid_x+16*cell_w,grid_y+16*cell_h};FillRect(dc,&grid,GetSysColorBrush(COLOR_BTNFACE));
        if (!palette_) {DrawTextW(dc,L"Palette appears after Refresh or Edit palette.",-1,&grid,DT_WORDBREAK|DT_NOPREFIX);return;}
        for (unsigned i=0;i<palette_->color_count;++i) {
            const int x=grid_x+static_cast<int>(i%16U)*cell_w,y=grid_y+static_cast<int>(i/16U)*cell_h;RECT cell{x,y,x+cell_w,y+cell_h};
            const auto p=palette_->colors[i];const HBRUSH brush=CreateSolidBrush(RGB((p>>16U)&255U,(p>>8U)&255U,p&255U));if (brush) {FillRect(dc,&cell,brush);DeleteObject(brush);}
            FrameRect(dc,&cell,GetSysColorBrush(COLOR_BTNSHADOW));
            if ((palette_->transparency&&i==0U)||std::find(palette_keys_.begin(),palette_keys_.end(),p|0xff000000U)!=palette_keys_.end()) {
                const HGDIOBJ old=SelectObject(dc,GetStockObject(WHITE_PEN));MoveToEx(dc,x+2,y+2,nullptr);LineTo(dc,x+cell_w-2,y+cell_h-2);MoveToEx(dc,x+cell_w-2,y+2,nullptr);LineTo(dc,x+2,y+cell_h-2);SelectObject(dc,old);
            }
        }
    }
    // Paint a frozen trial using its own decoded data and measured size.
    void paint_trial(HDC dc,cs::Rect pane,unsigned slot) const {
        const auto* trial=trials_.get(slot);const auto label=trial_label(slot);
        const auto pixels=trial?std::span<const cs::Pixel>(trial->display_pixels):std::span<const cs::Pixel>{};
        paint_frame(dc,pane,pixels,label.c_str());
    }
    // Paint original, selected comparison or all three retained trial variants.
    void paint() {
        PAINTSTRUCT ps{};HDC dc=BeginPaint(window_,&ps);if (!dc) return;
        try {
            BufferedPaint buffer(dc,ps.rcPaint,paint_surface_);dc=buffer.dc();
            FillRect(dc,&ps.rcPaint,GetSysColorBrush(COLOR_BTNFACE));paint_grid(dc);
            const auto areas=panes();const int mode=selected(View);const auto slot=static_cast<unsigned>(selected(Slot));
            if (mode==1) paint_trial(dc,areas[0],slot);
            else {
                paint_frame(dc,areas[0],original_display_,plan_.reduced()?L"Original (sample)":L"Original");
                if (mode==2) paint_trial(dc,areas[1],slot);
                else if (mode==3) for (unsigned i=0;i<3U;++i) paint_trial(dc,areas[i+1U],i);
            }
            buffer.present();
        } catch (...) {EndPaint(window_,&ps);throw;}
        EndPaint(window_,&ps);
    }
    // Inspect an exact RGB/ARGB value and toggle either source RGB or encoded palette RGB.
    void click(cs::Point p) {
        if (worker_.joinable()) return;
        if (palette_&&contains({grid_x,grid_y,16*cell_w,16*cell_h},p)) {
            const unsigned i=static_cast<unsigned>(((p.y-grid_y)/cell_h)*16+(p.x-grid_x)/cell_w);
            if (i>=palette_->color_count) return;
            const auto color=palette_->colors[i];SetWindowTextW(control(PixelStatus),(L"Palette #"+std::to_wstring(i)+L" RGB #"+from_utf8(cs::mixer_hex(color).substr(3U))).c_str());
            if (palette_->transparency&&i!=0U) {toggle(palette_keys_,color);invalidate_trial();}return;
        }
        const auto areas=panes();const int mode=selected(View),tool=selected(Tool);
        for (unsigned i=0;i<areas.size();++i) if (contains(areas[i],p)) {
            if (tool==1) {dragging_=true;pan_release_=WM_LBUTTONUP;last_drag_=p;drag_pane_=areas[i];SetCapture(window_);SetCursor(LoadCursorW(nullptr,IDC_HAND));return;}
            if (original_.empty()) return;const auto dest=viewport_.destination(areas[i],width_,height_);if (!dest) return;
            const auto point=cs::export_pick(*dest,p,width_,height_);if (!point) return;
            const auto at=static_cast<std::size_t>(point->y)*static_cast<std::size_t>(width_)+static_cast<std::size_t>(point->x);
            const auto raw=original_[at];const bool encoded=mode==1||(mode>=2&&i!=0U);
            const auto slot=mode==3&&i!=0U?i-1U:static_cast<unsigned>(selected(Slot));
            const auto* trial=encoded?trials_.get(slot):nullptr;
            if (encoded&&(!trial||trial->encoded.pixels.empty())) return;
            const auto shown=trial?trial->encoded.pixels[at]:raw;
            const auto source=cs::export_preview_source_point(plan_,*point);
            std::wstring label=L"Source ("+std::to_wstring(source.x)+L", "+std::to_wstring(source.y)+L") ARGB "+from_utf8(cs::mixer_hex(shown))+L"  Source RGB #"+from_utf8(cs::mixer_hex(raw).substr(3U));
            if (tool==2) {toggle(source_keys_,raw);invalidate_trial();}
            if (tool==3) {
                if (!indexed()||!checked(Transparency)) throw std::invalid_argument("Select an indexed mode with binary transparency");
                if (trial&&trial->revision!=draft_revision_) throw std::invalid_argument("Use Original or refresh this trial before changing the current palette");
                if (!palette_) palette_=cs::make_indexed_palette(indexed_options(false));
                const auto index=palette_->unkeyed_index(cs::ExportColorKeys(source_keys_).apply(raw),point->x,point->y);label+=L"  Palette #"+std::to_wstring(index)+L" RGB #"+from_utf8(cs::mixer_hex(palette_->colors[index]).substr(3U));
                if (index!=0U) {toggle(palette_keys_,palette_->colors[index]);invalidate_trial();}
            }
            SetWindowTextW(control(PixelStatus),label.c_str());return;
        }
    }
    // Cancel a running worker before dismissing the modal window.
    void close() {if (worker_.joinable()) {closing_=true;worker_.request_stop();status(L"Cancelling preview...");}else DestroyWindow(window_);}
    // Apply commands and invalidate any affected preview.
    void command(int id,int notification) {
        if (building_) return;
        if (id==IDCANCEL) {close();return;}
        if (id==Stop&&worker_.joinable()) {worker_.request_stop();return;}
        if (worker_.joinable()) return;
        switch (id) {
            case IDOK:cs::validate_export_trial_format(extension_,plan_);settings_=collect();accepted_=true;DestroyWindow(window_);return;
            case ExportTrial:if (const auto* trial=trials_.get(static_cast<unsigned>(selected(Slot)))) {
                extension_=trial->request.extension;settings_=trial->request.options;accepted_=true;DestroyWindow(window_);
            }return;
            case Slot:if (notification==CBN_SELCHANGE) {update_controls();trial_status();InvalidateRect(window_,nullptr,FALSE);}return;
            case Refresh:refresh();return;
            case Profiles:profile_command();return;
            case PaletteEdit:edit_palette();return;
            case Matte:choose_matte();return;
            case Metadata:if (auto draft=ExportMetadataPrompt::run(window_,metadata_,metadata_source_,source_frame_)) {metadata_=std::move(*draft);invalidate_trial();}return;
            case Manual:if (auto value=TextPrompt::run(window_,L"Toggle exact source RGB (#RRGGBB)",L"#FFFFFF")) {
                const auto text=to_utf8(*value);if (text.size()!=6U&&(text.size()!=7U||text.front()!='#')) throw std::invalid_argument("Enter six RGB hex digits");
                toggle(source_keys_,cs::parse_mixer_hex(text));invalidate_trial();}return;
            case ClearKeys:source_keys_.clear();palette_keys_.clear();invalidate_trial();return;
            case Fit:viewport_.fit();InvalidateRect(window_,nullptr,FALSE);return;
            case View:InvalidateRect(window_,nullptr,FALSE);return;
            case Tool:return;
            default:break;
        }
        if (notification!=CBN_SELCHANGE&&notification!=EN_CHANGE&&notification!=BN_CLICKED) return;
        if (id==Format) {const bool was_tga=tga();extension_=formats_.at(static_cast<std::size_t>(selected(Format)));
            if (was_tga!=tga()) CheckDlgButton(window_,PnmAscii,BST_UNCHECKED);reset_palette();}
        if (id==PngColor||id==PaletteMode||id==Count||id==Threshold||id==Transparency||id==Dither) reset_palette();
        if (indexed()) CheckDlgButton(window_,Optimize,BST_UNCHECKED);
        update_controls();invalidate_trial();
    }
    // Dispatch modal input and never let C++ exceptions escape a Win32 callback.
    static LRESULT CALLBACK procedure(HWND window,UINT message,WPARAM wp,LPARAM lp) noexcept {
        auto* self=reinterpret_cast<ExportPrompt*>(GetWindowLongPtrW(window,GWLP_USERDATA));
        if (message==WM_NCCREATE) {self=static_cast<ExportPrompt*>(reinterpret_cast<CREATESTRUCTW*>(lp)->lpCreateParams);self->window_=window;SetWindowLongPtrW(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(self));}
        if (!self) return DefWindowProcW(window,message,wp,lp);
        try {
            switch (message) {
                case WM_CREATE:self->build();return 0;
                case WM_SIZE:if (self->dragging_) {self->dragging_=false;self->pan_release_=0;if (GetCapture()==window) ReleaseCapture();}self->layout();InvalidateRect(window,nullptr,FALSE);return 0;
                case WM_GETMINMAXINFO:{auto* info=reinterpret_cast<MINMAXINFO*>(lp);info->ptMinTrackSize={900,735};return 0;}
                case WM_COMMAND:self->command(LOWORD(wp),HIWORD(wp));return 0;
                case WM_TIMER:if (wp==1U) self->poll();return 0;
                case WM_PAINT:if (!self->building_) {self->paint();return 0;}break;
                case WM_DISPLAYCHANGE:self->paint_surface_.reset();InvalidateRect(window,nullptr,FALSE);return 0;
                case WM_ERASEBKGND:return 1;
                case WM_LBUTTONDOWN:if (!self->dragging_) self->click({GET_X_LPARAM(lp),GET_Y_LPARAM(lp)});return 0;
                case WM_RBUTTONDOWN:case WM_MBUTTONDOWN:if (!self->dragging_) {
                    const cs::Point p{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
                    for (const auto pane:self->panes()) if (contains(pane,p)) {
                        self->dragging_=true;self->pan_release_=message==WM_RBUTTONDOWN?WM_RBUTTONUP:WM_MBUTTONUP;
                        self->last_drag_=p;self->drag_pane_=pane;SetCapture(window);SetCursor(LoadCursorW(nullptr,IDC_HAND));break;}}return 0;
                case WM_LBUTTONUP:case WM_RBUTTONUP:case WM_MBUTTONUP:if (self->pan_release_==message) {self->dragging_=false;self->pan_release_=0;if (GetCapture()==window) ReleaseCapture();}return 0;
                case WM_CAPTURECHANGED:self->dragging_=false;self->pan_release_=0;return 0;
                case WM_SETCURSOR:if (LOWORD(lp)==HTCLIENT&&reinterpret_cast<HWND>(wp)==window&&self->dragging_) {SetCursor(LoadCursorW(nullptr,IDC_HAND));return TRUE;}break;
                case WM_MOUSEMOVE:if (self->dragging_) {const cs::Point p{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};self->viewport_.pan(self->drag_pane_,self->width_,self->height_,p.x-self->last_drag_.x,p.y-self->last_drag_.y);self->last_drag_=p;InvalidateRect(window,nullptr,FALSE);}return 0;
                case WM_MOUSEWHEEL:{POINT p{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};ScreenToClient(window,&p);const cs::Point q{static_cast<int>(p.x),static_cast<int>(p.y)};
                    for (const auto pane:self->panes()) if (contains(pane,q)) {self->viewport_.zoom_at(pane,self->width_,self->height_,q,std::pow(1.2,static_cast<double>(GET_WHEEL_DELTA_WPARAM(wp))/WHEEL_DELTA));InvalidateRect(window,nullptr,FALSE);break;}return 0;}
                case WM_CLOSE:self->close();return 0;
                default:break;
            }
        } catch (const std::exception& e) {
            if (message==WM_CREATE) {self->fatal_=std::current_exception();return -1;}
            self->status(wide_error(e.what()));MessageBoxW(window,wide_error(e.what()).c_str(),L"Export preview",MB_OK|MB_ICONERROR);return 0;
        } catch (...) {self->fatal_=std::current_exception();if (message==WM_CREATE) return -1;self->close();return 0;}
        return DefWindowProcW(window,message,wp,lp);
    }
};
