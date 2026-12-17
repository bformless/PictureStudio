# bformless PictureStudio 0.9.99

PictureStudio is a native Windows x64 raster and vector graphics editor written in C++20. It supports layered image editing, drawing and painting, vector paths and shapes, text, selections and masks, image transformations, filters, pixel and pattern cleaning, image comparison and forensic analysis, metadata editing, and image import and export. Dedicated workflows support selected high-precision RGBA16, CMYK and scientific image formats.
The user interface is in English.

The software isn't fully developed and may have bugs or inconsistencies. You can extend it to your needs and preferences. Have fun!

<p align="center">
  <img src="SCREENSHOT_bformless_PICTURESTUDIO.png"
       alt="bformless PictureStudio 0.9.99"
       width="100%">
</p>


## Features

- **Raster editing:** layered painting, erasing, cloning, smudging, color picking, selections, masks, cropping, resampling, numeric transforms, filters and undo/redo.
- **Vector editing:** editable shapes and cubic Bezier paths, node editing, grouping, alignment, Boolean operations, Knife, variable-width strokes, gradients, patterned fills and vector-only SVG export. Some path operations approximate curves or reject unsupported geometry.
- **Typography:** DirectWrite outline text, range formatting, text on paths and linked text runs; advanced shaping and editing have limitations.
- **Brushes and appearance:** configurable pressure response, supported PNG/GBR/VBR/GIH brush tips, palettes, presets, layer blending, live point effects, blur, glow and shadows. Pen features depend on reported device signals.
- **Image cleanup:** PixelCleaner, PatternCleaner and Combined Cleaner with previews, manual selection, protection masks, expert controls and 1–100 passes with optional early stopping. Repeated passes may remove legitimate detail.
- **Image forensics:** high-pass and median residuals, grid and channel analysis, bit planes, duplicate-block searches, JPEG recompression and reference comparisons. Native RGBA16 and CMYK code comparisons can produce diagnostic reports and difference masks. Findings alone do not establish manipulation or authorship.
- **Precision and scientific workflows:** the main editor uses straight ARGB8; separate native workflows support selected RGBA16, float32 RGB(A), CMYK(A), TIFF/BigTIFF and scientific monochrome inputs (including supported FITS, NumPy, PFM, RAW and single-channel EXR). Native CMYK layered editing is limited to 8-bit channels and 8 million pixels. Scientific display stretches are for inspection, not physical calibration.
- **Color and file handling:** ICC assignment/conversion in the native CMYK workspace, proof previews, editable project files, composite export, PNG optimization comparisons, managed text metadata and XMP companions. Additional codecs depend on the installed Windows components. Metadata editing is not comprehensive privacy sanitization.
- **Workspace:** up to eight document tabs per window, independent editor processes, guides, grid snapping, zoom and dockable editing panels.


## Supported Image and Graphics Formats

| Category | Formats |
| --- | --- |
| Standard raster graphics | PNG, APNG (limited), JPEG, BMP, TIFF, GIF, ICO |
| Additional raster graphics | QOI, TGA, PBM, PGM, PPM, PNM, PAM, GIMP PAT |
| Extended and high-precision imaging | TIFF, BigTIFF, RGBA16, float32 RGB(A), CMYK(A), BPSR |
| Scientific imaging | FITS, compressed FITS, NumPy NPY/NPZ, PFM, headerless RAW, single-channel OpenEXR, BPSM |
| Vector graphics | SVG 1.1 (vector-only export) |
| Additional codec-dependent formats | WebP, AVIF, HEIF, HEIC, JPEG XR, HD Photo, DDS |
| Camera RAW formats (codec-dependent) | DNG, ARW, NEF, CR2, CR3, RAF, ORF, RW2 |
| Editable project formats | CERA, CERAINK, BPSL, legacy PF20 |
| Brush and pattern formats | GBR, VBR, GIH, PAT |
| Resource libraries | CSY, COS, CSP |

### Standard raster export

PNG, JPEG, BMP, TIFF, static GIF, ICO, PBM, PGM, PPM, PNM, PAM, QOI, TGA and PAT.

Additional export formats are discovered dynamically through installed Windows Imaging Component (WIC) encoders.

Dedicated workflows support selected high-precision, CMYK and scientific image formats. The main editor uses straight ARGB8, while specialized workflows preserve supported native sample representations.

Format support is subject to codec availability, supported format variants, channel layouts, compression methods, dimensions and memory limits. Not all listed formats support both import and export. Full animation editing and arbitrary metadata preservation are not supported.


## Quick help

1. Open an image with **Ctrl+O** and save a separate editable `.cera` project with **Ctrl+Shift+S** before editing. Ctrl+S can replace a writable single-frame source after confirmation.
2. Select the appropriate raster or vector layer, choose a tool and check the layer lock, visibility, mask and selection if editing has no effect.
3. For cleanup, open the desired Cleaner, analyze the preview and inspect the findings before applying. Apply commits an undoable edit; cancel discards pending changes.
4. Save the editable project and use **Ctrl+Shift+R** to preview and export a flattened image. Press **F1** for the searchable built-in guide and menu index.


### Keyboard shortcuts

| Shortcut | Action |
| --- | --- |
| Ctrl+N / Ctrl+O | New document / Open |
| Ctrl+S / Ctrl+Shift+S | Save / Save editable project as |
| Ctrl+R / Ctrl+Shift+R | Import image / Export image |
| Ctrl+Z / Ctrl+Y | Undo / Redo |
| Ctrl+C / Ctrl+X / Ctrl+V | Copy / Cut / Paste |
| Ctrl+A / Ctrl+Shift+A | Select all / Select visible pixels of active layer |
| Esc | Clear selection or cancel the current operation, depending on context |
| B / E / I | Brush / Eraser / Color picker |
| M / L | Rectangular selection / Line |
| V / H / T | Move / Pan / Text |
| R / O | Rectangle / Ellipse |
| Delete | Remove selected vector object |
| Ctrl+T / Ctrl+Shift+T | Free transform / Numeric transform |
| Ctrl+Shift+X | Crop canvas to selection, retaining backing data |
| Ctrl+Alt+T / Ctrl+Alt+F | Trim canvas / Fit canvas to visible content |
| Ctrl+G / Ctrl+Shift+G | Group object range / Ungroup or release operands |
| Ctrl+Alt+D | Duplicate object |
| Ctrl+Alt+O | Fit selection in view |
| Ctrl+Alt+G / Ctrl+Alt+Shift+G | Toggle grid / Toggle grid snapping |
| Ctrl+Plus / Ctrl+Minus | Zoom in / Zoom out |
| Ctrl+Shift+P | PixelCleaner |
| Ctrl+Shift+K | PatternCleaner |
| Ctrl+Shift+J | Combined Cleaner |
| F1 / F4 | Help / Toggle side panels |

While transforming, Shift locks the aspect ratio and Alt bypasses snapping. In selection tools, Shift adds, Ctrl subtracts and Ctrl+Shift intersects. Shortcuts depend on the active workspace and keyboard focus.


## Compilation

Use a Windows x64 C++20 toolchain with the appropriate Windows SDK or MinGW-w64 headers, libraries and resource compiler. Run the following commands from the `src` directory. Compile all 17 C++ translation units and link the Windows resource containing the application icon and version information.

### MSVC (x64 Native Tools Command Prompt)

```bat
rc /nologo /fo icon.res PictureStudioIcon.rc
cl /nologo /std:c++20 /EHsc /O2 /utf-8 /DUNICODE /D_UNICODE *.cpp icon.res /Fe:PictureStudio.exe /link /SUBSYSTEM:WINDOWS comdlg32.lib comctl32.lib ole32.lib oleaut32.lib windowscodecs.lib uuid.lib gdi32.lib user32.lib shell32.lib mscms.lib dwrite.lib psapi.lib advapi32.lib
```
### Clang (clang-cl, x64 Native Tools Command Prompt)

```bat
rc /nologo /fo icon.res PictureStudioIcon.rc
clang-cl /std:c++20 /EHsc /O2 /utf-8 /DUNICODE /D_UNICODE *.cpp icon.res /Fe:PictureStudio.exe /link /SUBSYSTEM:WINDOWS comdlg32.lib comctl32.lib ole32.lib oleaut32.lib windowscodecs.lib uuid.lib gdi32.lib user32.lib shell32.lib mscms.lib dwrite.lib psapi.lib advapi32.lib
```
### GCC (MinGW-w64 x64, Bash)

```bash
x86_64-w64-mingw32-windres PictureStudioIcon.rc -O coff -o icon.o
x86_64-w64-mingw32-g++ -std=c++20 -O2 -DUNICODE -D_UNICODE -municode -mwindows *.cpp icon.o -o PictureStudio.exe -lcomdlg32 -lcomctl32 -lole32 -loleaut32 -lwindowscodecs -luuid -lgdi32 -luser32 -lshell32 -lmscms -ldwrite -lpsapi -ladvapi32
```

The commands are derived from the original Windows build configuration. Builds with these three standalone toolchains have not been verified.

You can use the precompiled EXE in Releases. Compiled and linked with Visual Studio 2026.


##
## Support the Developer and Future Projects

If you find this software useful, appreciate its performance, or benefit from its scientific or commercial use, please consider supporting the developer through a voluntary financial contribution.

Your support helps sustain not only the continued development and maintenance of this project, but also the developer's ongoing research, software development, and future projects.

Every contribution, no matter how small, is appreciated — even a cup of coffee. ---> https://paypal.me/Einzoggn

Financial support is entirely voluntary and does not affect or restrict any rights granted under the AGPL-3.0-only license.

Thank you!
