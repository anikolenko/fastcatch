# FastCatch (2026.12.1)

High-speed Linux live viewer and asynchronous RAW recorder for SVBONY cameras built with SDL2 and `SVBCameraSDK`.

## Features

- **Live preview modes**: `Linear` (`L`), `Stretch` (`S`), and `AutoSTF` (`A`) with 2x2 half-resolution debayering/binning.
- **Navigation & overlays**:
  - Wheel zoom (up to `4x` full frame, `8x` in ROI) and left-drag panning (`R` resets pan).
  - Toggleable center crosshair (`Crosshair` button); when ROI is active, a subtle 1 px dark-yellow reticle also marks the full sensor center.
  - Right-drag to select ROI, double-click to reset to full sensor, `Ctrl+LMB` drag to temporarily view the full sensor and shift the ROI (`Esc` cancels).
- **Camera controls**: Gain and exposure sliders, range presets (`1-100us`, `1-1000us`, `1-1000ms`, `1-60s`, `1-60m`), numeric inputs, keyboard shortcuts, and `RAW Hi / Lo` switching.
- **Asynchronous recording**: `FITS`, `FIT.FZ` (via `fpack` with `Loss`, `q16`, `q8`, `q4`), and `SER` with a RAM-aware writer queue, free-space indicator, and frame/time stop limits.
- **Per-camera config**: Automatically persists settings to `camera-<suffix>.cfg` on exit and recording start.

## Build

```bash
g++ -O3 -march=native -ffast-math -std=c++17 fastcatch.cpp \
    ./SVBCameraSDK/lib/x64/libSVBCameraSDK.so \
    /lib/x86_64-linux-gnu/libusb-1.0.so \
    -o FastCatch \
    -I./SVBCameraSDK/include \
    $(sdl2-config --cflags --libs) -lpthread \
    -Wl,-rpath,'$ORIGIN/SVBCameraSDK/lib/x64'