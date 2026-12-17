#pragma once

// Included by the Win32 controller after the shared dialog helpers.
// Own a modal native-detail comparison, with a private cancellable filter worker.
class EffectPreviewPrompt {
public:
    // Keep the editor disabled until the preview worker has released its snapshot.
    [[nodiscard]] static std::optional<cs::EffectAdjustment> run(HWND owner,cs::TiledImage& source,
        cs::SelectionPtr mask,const cs::EffectAdjustment& initial,const wchar_t* title) {
        cs::validate_adjustment(initial);
        EffectPreviewPrompt prompt(source,std::move(mask),initial);
        show_modal(owner,prompt,title);
        return prompt.accepted_?std::optional<cs::EffectAdjustment>{prompt.settings_}:std::nullopt;
    }
    // Use the same preview controls for a stored layer or object stage.
    [[nodiscard]] static std::optional<cs::LiveEffect> run_live(HWND owner,cs::Document& document,
        const cs::LiveEffectLocation& location,const cs::LiveEffect& initial,cs::Pixel editor_color,const wchar_t* title) {
        cs::validate_live_effects(std::span<const cs::LiveEffect>(&initial,1));
        EffectPreviewPrompt prompt(document,location,initial,editor_color);
        show_modal(owner,prompt,title);
        return prompt.accepted_?std::optional<cs::LiveEffect>{prompt.live_settings_}:std::nullopt;
    }
private:
    // Own the same modal lifetime and exception handling for both effect workflows.
    static void show_modal(HWND owner,EffectPreviewPrompt& prompt,const wchar_t* title) {
        WNDCLASSW cls{};cls.lpfnWndProc=procedure;cls.hInstance=GetModuleHandleW(nullptr);
        cls.hCursor=LoadCursorW(nullptr,IDC_ARROW);cls.hIcon=cs::application_icon(cls.hInstance);
        cls.hbrBackground=GetSysColorBrush(COLOR_BTNFACE);cls.lpszClassName=L"BformlessPictureStudio_EffectPreview";
        cls.style=CS_DBLCLKS;
        if (!RegisterClassW(&cls)&&GetLastError()!=ERROR_CLASS_ALREADY_EXISTS)
            throw std::runtime_error("Cannot register effect preview");
        const bool enabled=IsWindowEnabled(owner)!=FALSE;
        if (enabled) EnableWindow(owner,FALSE);
        try {
            const HWND window=CreateWindowExW(WS_EX_DLGMODALFRAME|WS_EX_CONTROLPARENT,cls.lpszClassName,title,
                WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN,CW_USEDEFAULT,CW_USEDEFAULT,1100,680,
                owner,nullptr,cls.hInstance,&prompt);
            if (!window) {
                if (prompt.failure_) std::rethrow_exception(prompt.failure_);
                throw std::runtime_error("Cannot create effect preview");
            }
            ShowWindow(window,SW_SHOW);SetActiveWindow(window);
            MSG message{};BOOL result=1;
            while (prompt.window_ && IsWindow(prompt.window_)) {
                result=GetMessageW(&message,nullptr,0,0);
                if (result<=0) break;
                if (!IsDialogMessageW(window,&message)) {TranslateMessage(&message);DispatchMessageW(&message);}
            }
            if (prompt.window_ && IsWindow(prompt.window_)) DestroyWindow(prompt.window_);
            prompt.stop_worker();
            if (result==0) PostQuitMessage(static_cast<int>(message.wParam));
            if (result==-1) throw std::runtime_error("Effect preview message loop failed");
            if (prompt.failure_) std::rethrow_exception(prompt.failure_);
        } catch (...) {
            if (prompt.window_ && IsWindow(prompt.window_)) DestroyWindow(prompt.window_);
            prompt.stop_worker();
            if (enabled&&IsWindow(owner)) {EnableWindow(owner,TRUE);SetActiveWindow(owner);}
            throw;
        }
        if (enabled&&IsWindow(owner)) {EnableWindow(owner,TRUE);SetActiveWindow(owner);}
    }
    // Identify independent parameters; the numeric trackbar domain is explicit.
    enum class Param { Amount,Sigma,Radius,Cyan,Magenta,Yellow,Black,HalftoneStrength,Softness,PixelSize,Colors,DitherStrength,LiveRadius,LiveX,LiveY };
    // Keep every row's labels and +/- buttons with its trackbar.
    struct Row {Param param{};int scale=10;HWND label{},slider{},value{},minus{},plus{};};
    // Publish one immutable generation after the worker finishes, using release/acquire ordering.
    struct Job {std::uint64_t revision=0;std::atomic<bool> done{false};cs::EffectDetail detail;std::exception_ptr error;};
    enum : int { ZoomPlus=200,ZoomMinus,ZoomActual,ZoomFit,Profile,Dither,LiveColor,LiveContext,RowBase=300 };
    static constexpr int panel_width=318;
    HWND window_{},status_{},apply_{},cancel_{},profile_label_{},profile_{},dither_label_{},dither_{},color_button_{},context_button_{};
    std::array<HWND,4> navigation_{};std::vector<Row> rows_;
    cs::TiledImage* source_=nullptr;cs::SelectionPtr mask_;cs::EffectAdjustment settings_;
    cs::Document* live_document_=nullptr;cs::LiveEffectLocation live_location_;cs::LiveEffect live_settings_;
    cs::Pixel saved_color_=0,editor_color_=0;bool use_editor_color_=false,full_document_=false;
    cs::EffectDetailView view_;
    PaintSurface paint_surface_;
    cs::Rect wanted_{};cs::EffectDetail frame_;std::uint64_t revision_=0,due_=0;
    bool built_=false,pending_=false,current_=false,accepted_=false;
    UINT drag_release_=0;cs::Rect drag_pane_{};POINT last_drag_{};
    std::shared_ptr<Job> job_;std::jthread worker_;std::exception_ptr failure_;
    // Borrow the source only on the GUI thread; each worker receives independent tiles.
    EffectPreviewPrompt(cs::TiledImage& source,cs::SelectionPtr mask,const cs::EffectAdjustment& settings)
        :source_(&source),mask_(std::move(mask)),settings_(settings),view_(source.width(),source.height()) {}
    // Retain a stable object address and the initial effect without mutating editor state.
    EffectPreviewPrompt(cs::Document& document,const cs::LiveEffectLocation& location,const cs::LiveEffect& initial,cs::Pixel editor_color)
        :live_document_(&document),live_location_(location),live_settings_(initial),
         saved_color_(initial.spatial&&initial.spatial->kind!=cs::SpatialKind::Blur?initial.spatial->color:editor_color),editor_color_(editor_color),
         view_(document.width(),document.height()) {}
    // Join before releasing any borrowed state, including failure paths.
    ~EffectPreviewPrompt() {stop_worker();}
    // Stop the previous generation before closing the modal owner.
    void stop_worker() noexcept {if (worker_.joinable()) {worker_.request_stop();worker_.join();}}
    // Create a themed child control with a stable numeric identifier.
    [[nodiscard]] HWND make(const wchar_t* type,const wchar_t* caption,DWORD style,int id=0) const {
        const HWND child=CreateWindowExW(0,type,caption,WS_CHILD|WS_VISIBLE|style,0,0,0,0,window_,
            reinterpret_cast<HMENU>(static_cast<INT_PTR>(id)),GetModuleHandleW(nullptr),nullptr);
        if (!child) throw std::runtime_error("Cannot create effect preview control");
        use_gui_font(child);return child;
    }
    // Format decimal ticks without locale-dependent floating-point conversion.
    [[nodiscard]] static std::wstring tick_text(int ticks,int scale) {
        if (scale==1) return std::to_wstring(ticks);
        const int magnitude=std::abs(ticks);
        return (ticks<0?std::wstring(L"-"):std::wstring{})+std::to_wstring(magnitude/10)+L"."+std::to_wstring(magnitude%10);
    }
    // Add a finite integer trackbar with exact single-step keyboard and button controls.
    void add_row(Param param,const wchar_t* label,int low,int high,int initial,int scale=10) {
        const int index=static_cast<int>(rows_.size());const int id=RowBase+index*3;
        Row r;r.param=param;r.scale=scale;
        r.label=make(L"STATIC",label,SS_LEFT);
        r.slider=make(TRACKBAR_CLASSW,L"",TBS_HORZ|TBS_NOTICKS|WS_TABSTOP,id);
        r.value=make(L"STATIC",L"",SS_CENTER|SS_CENTERIMAGE);
        r.minus=make(L"BUTTON",L"-",WS_TABSTOP|BS_PUSHBUTTON,id+1);
        r.plus=make(L"BUTTON",L"+",WS_TABSTOP|BS_PUSHBUTTON,id+2);
        SendMessageW(r.slider,TBM_SETRANGEMIN,FALSE,low);SendMessageW(r.slider,TBM_SETRANGEMAX,TRUE,high);
        SendMessageW(r.slider,TBM_SETLINESIZE,0,1);SendMessageW(r.slider,TBM_SETPAGESIZE,0,scale);
        SendMessageW(r.slider,TBM_SETPOS,TRUE,std::clamp(initial,low,high));
        SetWindowTextW(r.value,tick_text(std::clamp(initial,low,high),scale).c_str());rows_.push_back(r);
    }
    // Convert an already validated decimal setting into its exact UI tick representation.
    [[nodiscard]] static int ticks(double value) noexcept {return static_cast<int>(std::lround(value*10.0));}
    // Return the palette cardinality limit for each discrete retro profile.
    [[nodiscard]] static int palette_limit(cs::RetroComputerProfile p) noexcept {
        switch (p) {case cs::RetroComputerProfile::Arcade256:return 256;case cs::RetroComputerProfile::AmigaLike:return 32;default:return 16;}
    }
    // Report the dimensions of the borrowed direct or live source.
    [[nodiscard]] int source_width() const noexcept {return live_document_?live_document_->width():source_->width();}
    // Report the canvas height without dereferencing an inactive source pointer.
    [[nodiscard]] int source_height() const noexcept {return live_document_?live_document_->height():source_->height();}
    // Select the shadow-only offset controls for the current spatial kind.
    [[nodiscard]] bool live_shadow() const noexcept {
        return live_settings_.spatial&&(live_settings_.spatial->kind==cs::SpatialKind::Shadow||live_settings_.spatial->kind==cs::SpatialKind::InnerShadow);
    }
    // Retain legacy color until the user explicitly chooses the editor color.
    [[nodiscard]] cs::Pixel live_color() const noexcept {return use_editor_color_?editor_color_:saved_color_;}
    // Update offset availability and show the actual ARGB tint in the color control.
    void update_live_controls() {
        for (const auto& r:rows_) if (r.param==Param::LiveX||r.param==Param::LiveY) {
            const bool enabled=live_shadow();
            const int value=r.param==Param::LiveX?cs::spatial_dx_ticks(*live_settings_.spatial):cs::spatial_dy_ticks(*live_settings_.spatial);
            SendMessageW(r.slider,TBM_SETPOS,TRUE,value);SetWindowTextW(r.value,tick_text(value,10).c_str());
            EnableWindow(r.slider,enabled);EnableWindow(r.minus,enabled);EnableWindow(r.plus,enabled);
        }
        if (color_button_) {
            const bool tint=live_settings_.spatial->kind!=cs::SpatialKind::Blur;
            std::wstring caption=use_editor_color_?L"Current color #":L"Stored color #";
            constexpr wchar_t hex[]=L"0123456789ABCDEF";
            for (int shift=28;shift>=0;shift-=4) caption+=hex[(live_color()>>shift)&15U];
            SetWindowTextW(color_button_,caption.c_str());EnableWindow(color_button_,tint);
        }
    }
    // Build the point or spatial stage controls in integer tenths of their displayed units.
    void build_live() {
        context_button_=make(L"BUTTON",L"View: active layer",WS_TABSTOP|BS_PUSHBUTTON,LiveContext);
        profile_label_=make(L"STATIC",L"Effect kind",SS_LEFT);
        profile_=make(L"COMBOBOX",L"",CBS_DROPDOWNLIST|WS_TABSTOP|WS_VSCROLL,Profile);
        constexpr std::array<const wchar_t*,8> point{L"Grayscale",L"Invert",L"Sepia",L"Brighter",L"Darker",L"Contrast",L"Desaturate",L"Saturate"};
        constexpr std::array<const wchar_t*,5> spatial{L"Box blur",L"Glow",L"Shadow",L"Inner glow",L"Inner shadow"};
        const bool sp=live_settings_.spatial.has_value();
        const auto names=sp?std::span<const wchar_t* const>(spatial):std::span<const wchar_t* const>(point);
        for (const auto* name:names) SendMessageW(profile_,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(name));
        const auto selected=sp?static_cast<unsigned>(live_settings_.spatial->kind)-1U:static_cast<unsigned>(live_settings_.kind);
        SendMessageW(profile_,CB_SETCURSEL,selected,0);
        dither_label_=make(L"STATIC",L"Stage state",SS_LEFT);
        dither_=make(L"COMBOBOX",L"",CBS_DROPDOWNLIST|WS_TABSTOP,Dither);
        SendMessageW(dither_,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(L"Enabled"));SendMessageW(dither_,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(L"Disabled"));
        SendMessageW(dither_,CB_SETCURSEL,live_settings_.enabled?0U:1U,0);
        add_row(Param::Amount,L"Strength (%)",0,1000,static_cast<int>(live_settings_.amount));
        if (sp) {
            const auto& stage=*live_settings_.spatial;
            add_row(Param::LiveRadius,L"Radius (px)",1,320,cs::spatial_radius_ticks(stage));
            add_row(Param::LiveX,L"Shadow offset X (px)",-640,640,cs::spatial_dx_ticks(stage));
            add_row(Param::LiveY,L"Shadow offset Y (px)",-640,640,cs::spatial_dy_ticks(stage));
            color_button_=make(L"BUTTON",L"",WS_TABSTOP|BS_PUSHBUTTON,LiveColor);update_live_controls();
        }
    }
    // Build the controls corresponding to the selected filter, not an unrelated generic amount.
    void build() {
        constexpr std::array<const wchar_t*,4> captions{L"Zoom +",L"Zoom -",L"100%",L"Fit detail"};
        for (std::size_t i=0;i<captions.size();++i)
            navigation_[i]=make(L"BUTTON",captions[i],WS_TABSTOP|BS_PUSHBUTTON,ZoomPlus+static_cast<int>(i));
        using K=cs::AdjustmentKind;
        if (live_document_) build_live();
        else if (settings_.kind==K::Halftone) {
            const auto& h=settings_.halftone;
            add_row(Param::Radius,L"Dot radius (px)",40,1270,ticks(h.radius));
            add_row(Param::Cyan,L"Cyan angle (deg)",-3600,3600,ticks(h.angles[0]));
            add_row(Param::Magenta,L"Magenta angle (deg)",-3600,3600,ticks(h.angles[1]));
            add_row(Param::Yellow,L"Yellow angle (deg)",-3600,3600,ticks(h.angles[2]));
            add_row(Param::Black,L"Black angle (deg)",-3600,3600,ticks(h.angles[3]));
            add_row(Param::HalftoneStrength,L"Strength (%)",0,1000,ticks(h.strength));
            add_row(Param::Softness,L"Edge softness (px)",0,40,h.softness);
        } else if (settings_.kind==K::Retro) {
            profile_label_=make(L"STATIC",L"Computer profile",SS_LEFT);
            profile_=make(L"COMBOBOX",L"",CBS_DROPDOWNLIST|WS_TABSTOP|WS_VSCROLL,Profile);
            for (const wchar_t* text: {L"Arcade 256",L"C64-like",L"Atari ST-like",L"Amiga-like"})
                SendMessageW(profile_,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(text));
            SendMessageW(profile_,CB_SETCURSEL,static_cast<WPARAM>(settings_.retro.profile),0);
            dither_label_=make(L"STATIC",L"Dither mode",SS_LEFT);
            dither_=make(L"COMBOBOX",L"",CBS_DROPDOWNLIST|WS_TABSTOP|WS_VSCROLL,Dither);
            for (const wchar_t* text:{L"None",L"Ordered",L"Floyd-Steinberg"})
                SendMessageW(dither_,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(text));
            SendMessageW(dither_,CB_SETCURSEL,static_cast<WPARAM>(settings_.retro.dither),0);
            add_row(Param::PixelSize,L"Pixel block size (integer px)",1,16,static_cast<int>(settings_.retro.pixel_size),1);
            add_row(Param::Colors,L"Palette colors (integer)",2,palette_limit(settings_.retro.profile),static_cast<int>(settings_.retro.color_count),1);
            add_row(Param::DitherStrength,L"Dither strength (%)",0,1000,ticks(settings_.retro.dither_strength));
            add_row(Param::Amount,L"Effect strength (%)",0,1000,settings_.amount);
            update_palette_controls();
        } else {
            const wchar_t* label=settings_.kind==K::Box?L"Box radius (px)":settings_.kind==K::Gaussian?L"Gaussian sigma (px)":L"Effect strength (factor)";
            add_row(Param::Amount,label,0,cs::adjustment_limit(settings_),settings_.amount);
            if (settings_.kind==K::Sharpen) add_row(Param::Sigma,L"Unsharp sigma (px)",1,160,settings_.sigma);
        }
        status_=make(L"STATIC",L"Preparing preview...",SS_LEFT);
        apply_=make(L"BUTTON",L"Apply",WS_TABSTOP|BS_DEFPUSHBUTTON,IDOK);
        cancel_=make(L"BUTTON",L"Cancel",WS_TABSTOP|BS_PUSHBUTTON,IDCANCEL);
        built_=true;layout();view_.fit(panes()[0]);
        if (live_document_) {
            const auto& layer=live_document_->active_layer();
            // Start on the first explicitly selected target; panning reaches the others.
            if (const auto b=cs::live_preview_focus(layer,live_location_))
                view_.center_at(panes()[0],b->x+b->w*0.5,b->y+b->h*0.5);
        }
        schedule();
        if (!SetTimer(window_,1U,16U,nullptr)) throw std::runtime_error("Cannot start effect preview timer");
    }
    // Keep categorical palette limits coherent and disable fixed-palette cardinality.
    void update_palette_controls() {
        for (const auto& r:rows_) if (r.param==Param::Colors) {
            const int maximum=palette_limit(settings_.retro.profile);
            const bool fixed=settings_.retro.profile==cs::RetroComputerProfile::C64Like;
            const int value=fixed?16:std::clamp(static_cast<int>(settings_.retro.color_count),2,maximum);
            settings_.retro.color_count=static_cast<unsigned>(value);
            SendMessageW(r.slider,TBM_SETRANGEMAX,TRUE,maximum);SendMessageW(r.slider,TBM_SETPOS,TRUE,value);
            SetWindowTextW(r.value,tick_text(value,1).c_str());
            EnableWindow(r.slider,!fixed);EnableWindow(r.minus,!fixed);EnableWindow(r.plus,!fixed);
        }
    }
    // Reflow the controls and both panes on native window resize.
    void layout() const noexcept {
        if (!built_) return;
        RECT client{};GetClientRect(window_,&client);const int w=static_cast<int>(client.right),h=static_cast<int>(client.bottom);
        for (std::size_t i=0;i<navigation_.size();++i) MoveWindow(navigation_[i],panel_width+8+static_cast<int>(i)*88,8,84,28,TRUE);
        if (context_button_) MoveWindow(context_button_,panel_width+8+4*88,8,198,28,TRUE);
        int y=12;
        if (profile_) {
            MoveWindow(profile_label_,12,y,280,18,TRUE);MoveWindow(profile_,12,y+20,292,200,TRUE);y+=52;
            MoveWindow(dither_label_,12,y,280,18,TRUE);MoveWindow(dither_,12,y+20,292,160,TRUE);y+=52;
        }
        for (const auto& r:rows_) {
            MoveWindow(r.label,12,y,292,18,TRUE);MoveWindow(r.minus,12,y+20,26,26,TRUE);
            MoveWindow(r.slider,40,y+18,190,30,TRUE);MoveWindow(r.plus,232,y+20,26,26,TRUE);
            MoveWindow(r.value,260,y+20,50,26,TRUE);y+=49;
        }
        if (color_button_) MoveWindow(color_button_,12,y+4,292,28,TRUE);
        MoveWindow(status_,12,h-48,std::max(1,w-206),43,TRUE);
        MoveWindow(apply_,w-184,h-39,84,29,TRUE);MoveWindow(cancel_,w-94,h-39,84,29,TRUE);
    }
    // Return two equal-size comparison cells, using the same physical zoom.
    [[nodiscard]] std::array<cs::Rect,2> panes() const noexcept {
        RECT c{};GetClientRect(window_,&c);const int w=std::max(0,(static_cast<int>(c.right)-panel_width-24)/2);
        const int h=std::max(0,static_cast<int>(c.bottom)-112);
        return {{{panel_width+8,58,w,h},{panel_width+16+w,58,w,h}}};
    }
    // Restrict navigation to the image panes, not numeric controls.
    [[nodiscard]] std::optional<cs::Rect> pane_at(POINT p) const noexcept {
        for (const auto r:panes()) if (p.x>=r.x&&p.x<r.x+r.w&&p.y>=r.y&&p.y<r.y+r.h) return r;
        return std::nullopt;
    }
    // Update the frozen parameter record directly from the integer slider position.
    void set_row(std::size_t i,int value) {
        auto& r=rows_.at(i);
        const int low=static_cast<int>(SendMessageW(r.slider,TBM_GETRANGEMIN,0,0));
        const int high=static_cast<int>(SendMessageW(r.slider,TBM_GETRANGEMAX,0,0));
        value=std::clamp(value,low,high);SendMessageW(r.slider,TBM_SETPOS,TRUE,value);
        if (live_document_) {
            if (r.param==Param::Amount) live_settings_.amount=static_cast<unsigned>(value);
            else {
                const auto stage=*live_settings_.spatial;
                const int radius=r.param==Param::LiveRadius?value:cs::spatial_radius_ticks(stage);
                const int dx=live_shadow()?(r.param==Param::LiveX?value:cs::spatial_dx_ticks(stage)):0;
                const int dy=live_shadow()?(r.param==Param::LiveY?value:cs::spatial_dy_ticks(stage)):0;
                live_settings_.spatial=cs::decimal_spatial_stage(stage.kind,radius,dx,dy,stage.color);
                if (r.param==Param::LiveX) value=dx;
                if (r.param==Param::LiveY) value=dy;
                SendMessageW(r.slider,TBM_SETPOS,TRUE,value);
            }
            SetWindowTextW(r.value,tick_text(value,r.scale).c_str());schedule();return;
        }
        const double real=static_cast<double>(value)/r.scale;
        switch (r.param) {
            case Param::Amount:settings_.amount=value;break;
            case Param::Sigma:settings_.sigma=value;break;
            case Param::Radius:settings_.halftone.radius=real;break;
            case Param::Cyan:settings_.halftone.angles[0]=real;break;
            case Param::Magenta:settings_.halftone.angles[1]=real;break;
            case Param::Yellow:settings_.halftone.angles[2]=real;break;
            case Param::Black:settings_.halftone.angles[3]=real;break;
            case Param::HalftoneStrength:settings_.halftone.strength=real;break;
            case Param::Softness:settings_.halftone.softness=value;break;
            case Param::PixelSize:settings_.retro.pixel_size=static_cast<unsigned>(value);break;
            case Param::Colors:settings_.retro.color_count=static_cast<unsigned>(value);break;
            case Param::DitherStrength:settings_.retro.dither_strength=real;break;
            case Param::LiveRadius:case Param::LiveX:case Param::LiveY:throw std::logic_error("Invalid direct effect parameter");
        }
        SetWindowTextW(r.value,tick_text(value,r.scale).c_str());schedule();
    }
    // Describe the true source crop and distinguish stale or approximate results.
    void update_status(const wchar_t* state) const {
        const auto text=L"Detail x="+std::to_wstring(wanted_.x)+L", y="+std::to_wstring(wanted_.y)+L", "+
            std::to_wstring(wanted_.w)+L" x "+std::to_wstring(wanted_.h)+L" of "+std::to_wstring(source_width())+L" x "+
            std::to_wstring(source_height())+L" px | "+percent_caption(view_.zoom()*100.0)+L"%\n"+state+(live_document_?(full_document_?L" | Visible document composite.":L" | Isolated active layer; other layers excluded."):L"");
        SetWindowTextW(status_,text.c_str());
    }
    // Invalidate the preview panes and their labels, not the independent child controls.
    void invalidate_panes() const noexcept {
        for (const auto r:panes()) {const RECT dirty{r.x,r.y-24,r.x+r.w,r.y+r.h};InvalidateRect(window_,&dirty,FALSE);}
    }
    // Coalesce rapid changes without postponing the next launch indefinitely.
    // The running immutable job may complete; its result is visibly stale until the current revision arrives.
    void schedule() {
        const auto r=view_.plan(panes()[0]).region;if (!r.w) return;
        if (revision_==std::numeric_limits<std::uint64_t>::max()) throw std::overflow_error("Preview revision exhausted");
        wanted_=r;++revision_;
        if (!pending_) due_=GetTickCount64()+16U;
        const bool changed=current_ || !pending_;
        pending_=true;current_=false;
        EnableWindow(apply_,FALSE);update_status(L"Updating preview; last completed image retained. Right/middle drag pans; wheel zooms.");
        if (changed) invalidate_panes();
    }
    // Reuse a computed native crop when only its presentation scale changes.
    void view_changed() {
        const auto r=view_.plan(panes()[0]).region;
        if (r.x!=wanted_.x||r.y!=wanted_.y||r.w!=wanted_.w||r.h!=wanted_.h) schedule();
        else update_status(current_?(frame_.approximate?L"Approximate retro preview; final palette/diffusion use the full image.":L"Native detail ready; right-drag to pan, wheel to zoom."):L"Updating preview...");
        invalidate_panes();
    }
    // Publish either private render task through the same revision and cancellation protocol.
    template<class Render> void launch_job(Render render) {
        auto next=std::make_shared<Job>();next->revision=revision_;
        const auto region=wanted_;
        // Compute and checkerboard both planes before publishing the completed generation.
        worker_=std::jthread([next,region,render=std::move(render)](std::stop_token stop) mutable {
            try {
                next->detail=render(stop);
                cs::png_preview_checker(next->detail.original,region.w,region.h);
                cs::png_preview_checker(next->detail.result,region.w,region.h);
            } catch (...) {next->error=std::current_exception();}
            next->done.store(true,std::memory_order_release);
        });
        job_=std::move(next);pending_=false;
    }
    // Snapshot the source on the GUI thread; workers never access editor tile caches.
    void launch() {
        if (live_document_) {
            auto snapshot=cs::capture_live_effect_detail(*live_document_,live_location_,live_settings_,wanted_,full_document_);
            // Evaluate the identical document compositor on the detached live layer.
            launch_job([snapshot=std::move(snapshot)](std::stop_token stop) mutable {return cs::render_live_effect_detail(snapshot,stop);});
        } else {
            cs::validate_adjustment(settings_);auto snapshot=cs::capture_effect_source(*source_,wanted_,settings_);
            const auto settings=settings_;const auto region=wanted_;const auto mask=mask_;
            // Evaluate the direct filter against immutable captured tiles.
            launch_job([snapshot=std::move(snapshot),settings,region,mask](std::stop_token stop) mutable {
                return cs::render_effect_detail(snapshot,region,settings,mask.get(),stop);
            });
        }
    }
    // Show completed frames continuously, but never enable Apply for obsolete settings.
    void poll() {
        if (job_&&job_->done.load(std::memory_order_acquire)) {
            worker_.join();auto finished=std::exchange(job_,{});
            const bool latest=finished->revision==revision_;
            if (finished->error) {
                if (latest) {
                    current_=false;EnableWindow(apply_,FALSE);
                    try {std::rethrow_exception(finished->error);} catch (const std::exception& e) {update_status(wide_error(e.what()).c_str());}
                    catch (...) {update_status(L"Effect preview failed");}
                    invalidate_panes();
                }
            } else {
                frame_=std::move(finished->detail);current_=latest;EnableWindow(apply_,latest?TRUE:FALSE);
                update_status(latest?(frame_.approximate?L"Approximate retro preview; final palette/diffusion use the full image.":L"Native detail ready; right-drag to pan, wheel to zoom."):L"Updating preview; showing last completed result.");
                invalidate_panes();
            }
        }
        if (!job_&&pending_&&GetTickCount64()>=due_) {
            pending_=false;
            try {launch();} catch (const std::exception& e) {update_status(wide_error(e.what()).c_str());}
        }
    }
    // Draw only a bounded native plane, clipped to its pane, even while zoomed far in.
    void paint() {
        PAINTSTRUCT ps{};HDC dc=BeginPaint(window_,&ps);
        if (!dc) return;
        try {
            BufferedPaint buffer(dc,ps.rcPaint,paint_surface_);dc=buffer.dc();
            RECT client{};GetClientRect(window_,&client);FillRect(dc,&client,GetSysColorBrush(COLOR_BTNFACE));
            SetBkMode(dc,TRANSPARENT);SetStretchBltMode(dc,COLORONCOLOR);
            const auto areas=panes();
            for (std::size_t i=0;i<areas.size();++i) {
                const auto r=areas[i];RECT bounds{r.x,r.y,r.x+r.w,r.y+r.h};FillRect(dc,&bounds,GetSysColorBrush(COLOR_WINDOW));
                RECT label{r.x,r.y-24,r.x+r.w,r.y};
                DrawTextW(dc,i==0?(!current_&&frame_.region.w?L"Last completed original":live_document_?(full_document_?L"Current document":L"Current active layer"):L"Original (active raster)"):(current_?L"Effect result":L"Last completed result (updating)"),-1,&label,DT_SINGLELINE|DT_END_ELLIPSIS|DT_NOPREFIX);
                if (!frame_.region.w) continue;
                const auto plan=view_.plan(r);if (!plan.region.w) continue;
                const double z=view_.zoom();const auto f=frame_.region;
                const int dx=plan.destination.x+static_cast<int>(std::lround((static_cast<double>(f.x)-plan.region.x)*z));
                const int dy=plan.destination.y+static_cast<int>(std::lround((static_cast<double>(f.y)-plan.region.y)*z));
                const int dw=std::max(1,static_cast<int>(std::lround(f.w*z))),dh=std::max(1,static_cast<int>(std::lround(f.h*z)));
                BITMAPINFO info{};info.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);info.bmiHeader.biWidth=f.w;info.bmiHeader.biHeight=-f.h;
                info.bmiHeader.biPlanes=1;info.bmiHeader.biBitCount=32;info.bmiHeader.biCompression=BI_RGB;
                const int saved=SaveDC(dc);if (!saved) continue;
                IntersectClipRect(dc,r.x,r.y,r.x+r.w,r.y+r.h);
                const auto& pixels=i==0?frame_.original:frame_.result;
                StretchDIBits(dc,dx,dy,dw,dh,0,0,f.w,f.h,pixels.data(),&info,DIB_RGB_COLORS,SRCCOPY);
                RestoreDC(dc,saved);
            }
            buffer.present();
        } catch (...) {EndPaint(window_,&ps);throw;}
        EndPaint(window_,&ps);
    }
    // Route discrete actions without changing the source or committing a stale preview.
    void command(int id,int event) {
        if (id==IDCANCEL) {DestroyWindow(window_);return;}
        if (!built_) return;
        if (id==IDOK) {if (current_&&!pending_&&frame_.region.w) {
            if (live_document_) cs::validate_live_effects(std::span<const cs::LiveEffect>(&live_settings_,1));else cs::validate_adjustment(settings_);
            accepted_=true;DestroyWindow(window_);}return;}
        if (live_document_) {
            if (id==LiveContext) {
                full_document_=!full_document_;SetWindowTextW(context_button_,full_document_?L"View: all layers":L"View: active layer");schedule();return;
            }
            if (id==Profile&&event==CBN_SELCHANGE) {
                const auto choice=SendMessageW(profile_,CB_GETCURSEL,0,0);
                if (live_settings_.spatial&&choice>=0&&choice<5) {
                    const auto previous=*live_settings_.spatial;const auto kind=static_cast<cs::SpatialKind>(choice+1);
                    const bool shadow=kind==cs::SpatialKind::Shadow||kind==cs::SpatialKind::InnerShadow;
                    live_settings_.spatial=cs::decimal_spatial_stage(kind,cs::spatial_radius_ticks(previous),shadow?cs::spatial_dx_ticks(previous):0,
                        shadow?cs::spatial_dy_ticks(previous):0,kind==cs::SpatialKind::Blur?0U:live_color());
                    update_live_controls();schedule();
                } else if (!live_settings_.spatial&&choice>=0&&choice<8) {live_settings_.kind=static_cast<cs::Effect>(choice);schedule();}
                return;
            }
            if (id==Dither&&event==CBN_SELCHANGE) {
                const auto choice=SendMessageW(dither_,CB_GETCURSEL,0,0);
                if (choice==0||choice==1) {live_settings_.enabled=choice==0;schedule();}return;
            }
            if (id==LiveColor) {
                if (live_settings_.spatial&&live_settings_.spatial->kind!=cs::SpatialKind::Blur) {
                    use_editor_color_=!use_editor_color_;live_settings_.spatial->color=live_color();update_live_controls();schedule();
                }return;
            }
        }
        if (id==Profile&&event==CBN_SELCHANGE) {
            const auto choice=SendMessageW(profile_,CB_GETCURSEL,0,0);
            if (choice>=0&&choice<=3) {settings_.retro.profile=static_cast<cs::RetroComputerProfile>(choice);update_palette_controls();schedule();}return;
        }
        if (id==Dither&&event==CBN_SELCHANGE) {
            const auto choice=SendMessageW(dither_,CB_GETCURSEL,0,0);
            if (choice>=0&&choice<=2) {settings_.retro.dither=static_cast<cs::RetroDitherMode>(choice);schedule();}return;
        }
        if (id>=ZoomPlus&&id<=ZoomFit) {
            const auto r=panes()[0];const cs::Point center{r.x+r.w/2,r.y+r.h/2};
            if (id==ZoomFit) view_.fit(r);else if (id==ZoomActual) view_.actual(r);else view_.zoom_at(r,center,id==ZoomPlus?1.25:0.8);
            view_changed();return;
        }
        if (id>=RowBase&&id<RowBase+static_cast<int>(rows_.size())*3) {
            const int offset=id-RowBase;const auto index=static_cast<std::size_t>(offset/3);const int action=offset%3;
            if (action) set_row(index,static_cast<int>(SendMessageW(rows_[index].slider,TBM_GETPOS,0,0))+(action==1?-1:1));
        }
    }
    // Capture one mouse button for temporary hand navigation without consuming other gestures.
    void start_pan(UINT message,POINT p) noexcept {
        if (drag_release_) return;
        if (const auto pane=pane_at(p)) {
            drag_pane_=*pane;last_drag_=p;drag_release_=message==WM_RBUTTONDOWN?WM_RBUTTONUP:message==WM_MBUTTONDOWN?WM_MBUTTONUP:WM_LBUTTONUP;
            SetCapture(window_);SetCursor(LoadCursorW(nullptr,IDC_HAND));
        }
    }
    // End the capture before any capture-change notification can reenter this window.
    void end_pan() noexcept {drag_release_=0;if (GetCapture()==window_) ReleaseCapture();}
    // Catch all exceptions before returning through a native callback.
    static LRESULT CALLBACK procedure(HWND window,UINT message,WPARAM wp,LPARAM lp) noexcept {
        auto* self=reinterpret_cast<EffectPreviewPrompt*>(GetWindowLongPtrW(window,GWLP_USERDATA));
        if (message==WM_NCCREATE) {
            self=static_cast<EffectPreviewPrompt*>(reinterpret_cast<CREATESTRUCTW*>(lp)->lpCreateParams);
            self->window_=window;SetWindowLongPtrW(window,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(self));
        }
        if (!self) return DefWindowProcW(window,message,wp,lp);
        try {
            switch (message) {
                case WM_CREATE:self->build();return 0;
                case WM_GETMINMAXINFO:reinterpret_cast<MINMAXINFO*>(lp)->ptMinTrackSize={900,540};return 0;
                case WM_SIZE:if (self->built_&&wp!=SIZE_MINIMIZED) {self->end_pan();self->layout();self->view_changed();}return 0;
                case WM_HSCROLL:
                    for (std::size_t i=0;i<self->rows_.size();++i) {
                        if (reinterpret_cast<HWND>(lp)!=self->rows_[i].slider) continue;
                        self->set_row(i,static_cast<int>(SendMessageW(self->rows_[i].slider,TBM_GETPOS,0,0)));return 0;
                    }
                    break;
                case WM_COMMAND:self->command(LOWORD(wp),HIWORD(wp));return 0;
                case WM_TIMER:if (wp==1U) self->poll();return 0;
                case WM_PAINT:self->paint();return 0;
                case WM_DISPLAYCHANGE:self->paint_surface_.reset();InvalidateRect(window,nullptr,FALSE);return 0;
                case WM_ERASEBKGND:return 1;
                case WM_LBUTTONDOWN:case WM_RBUTTONDOWN:case WM_MBUTTONDOWN:self->start_pan(message,{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)});return 0;
                case WM_LBUTTONUP:case WM_RBUTTONUP:case WM_MBUTTONUP:if (self->drag_release_==message) self->end_pan();return 0;
                case WM_CAPTURECHANGED:self->drag_release_=0;return 0;
                case WM_CANCELMODE:self->end_pan();return 0;
                case WM_CONTEXTMENU:if (reinterpret_cast<HWND>(wp)==window) return 0;break;
                case WM_MOUSEMOVE:if (self->drag_release_) {
                    const POINT p{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
                    self->view_.pan(self->drag_pane_,static_cast<double>(p.x)-self->last_drag_.x,static_cast<double>(p.y)-self->last_drag_.y);
                    self->last_drag_=p;self->view_changed();return 0;}break;
                case WM_MOUSEWHEEL: {
                    POINT p{GET_X_LPARAM(lp),GET_Y_LPARAM(lp)};
                    if (ScreenToClient(window,&p)) {
                        if (const auto r=self->pane_at(p)) {
                            self->view_.zoom_at(*r,{static_cast<int>(p.x),static_cast<int>(p.y)},std::pow(1.25,static_cast<double>(GET_WHEEL_DELTA_WPARAM(wp))/WHEEL_DELTA));
                            self->view_changed();return 0;
                        }
                    }
                    break;
                }
                case WM_SETCURSOR:if (LOWORD(lp)==HTCLIENT&&reinterpret_cast<HWND>(wp)==window) {
                    POINT p{};if (self->drag_release_||(GetCursorPos(&p)&&ScreenToClient(window,&p)&&self->pane_at(p))) {
                        SetCursor(LoadCursorW(nullptr,IDC_HAND));return TRUE;}}break;
                case WM_CLOSE:DestroyWindow(window);return 0;
                case WM_DESTROY:KillTimer(window,1U);if (self->worker_.joinable()) self->worker_.request_stop();return 0;
                case WM_NCDESTROY:self->window_=nullptr;break;
                default:break;
            }
        } catch (...) {
            self->failure_=std::current_exception();if (message==WM_CREATE) return -1;
            DestroyWindow(window);return 0;
        }
        return DefWindowProcW(window,message,wp,lp);
    }
};
