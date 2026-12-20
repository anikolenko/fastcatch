# FastCatch

Fast live-view viewer and video/frame sequence recorder for astrophotography and meteor monitoring on Linux (C++17, SDL2).

Current version: **2026.12.1**

## Features

- Real-time capture with an asynchronous disk-writer queue (no live-view stalls).
- Recording formats: **FITS** (`.fits`), compressed **FIT.FZ** (`.fit.fz` via `fpack` with `Loss`, `q16`, `q8`, `q4` modes), and **SER** (`.ser`).
- Stop recording by frame count or elapsed time.
- RAW preview modes: `L` (Linear), `S` (Stretch), `A` (AutoSTF).
- Flexible ROI controls: drag selection, full-sensor preview while shifting ROI, double-click reset.
- Per-camera configuration files (`camera-<suffix>.cfg`).
- Modular backend architecture (`ICameraBackend`) for adding new camera SDKs.

## Project Structure

```text
.
├── fastcatch.cpp          # main(), SDL2 UI, capture_loop, writer_loop, config handling
├── font10x16.h            # embedded 10x16 bitmap font
├── camera_backend.h       # shared types (Caps, RoiRect, CameraDeviceInfo) and ICameraBackend interface
├── svbony_backend.h       # SvbonyCameraBackend declaration and create_svbony_backend()
├── svbony_backend.cpp     # SVBCameraSDK implementation
├── Makefile               # build rules
└── SVBCameraSDK/          # headers and libSVBCameraSDK.so
```

## Dependencies

- `g++` with C++17 support and `make`
- SDL2 (`libsdl2-dev`)
- `libusb-1.0` (`libusb-1.0-0`)
- SVBONY Camera SDK in `./SVBCameraSDK`
- *(optional)* `fpack` from `libcfitsio-bin` — required only for **FIT.FZ** recording

Install system packages on Debian/Ubuntu:

```bash
sudo apt install build-essential libsdl2-dev libusb-1.0-0 libcfitsio-bin
```

## Build and Run

```bash
make -j$(nproc)
./FastCatch
```

Clean build artifacts:

```bash
make clean
```

## Controls

### Viewing and Navigation
- **Mouse wheel** — zoom (up to 4x full frame, up to 8x in ROI)
- **Left drag** — pan view
- **R** — reset pan (zoom stays unchanged)
- **L / S / A** (buttons) — preview modes: Linear / Stretch / AutoSTF
- **Crosshair** — toggle reticle (also shows sensor center when ROI is active)

### ROI
- **Right drag** — select a new ROI
- **Double left click** — reset ROI to full sensor frame
- **Ctrl + left drag** — temporarily show full sensor frame and shift ROI (release LMB or Ctrl to apply, **Esc** to cancel)

### Camera and Hotkeys
- **Up / Down** — adjust Gain (**Shift**: step ±50)
- **Left / Right** — step Exposure by the current range unit
- **H** or **Help** button — toggle on-screen help overlay
- **Q / Esc / Exit button** — save config and quit

## Camera Configuration

On first run and exit, settings are saved to `camera-<suffix>.cfg` (derived from the serial number tail or model name): exposure, gain, RAW bit depth, recording format, `fpack q`, output directory and filename prefix, focal length, pixel size, preview mode, zoom/pan, and active ROI.

## Adding Support for Another Camera

SDK-specific code is isolated from `fastcatch.cpp`:

1. Create `<vendor>_backend.h` and `<vendor>_backend.cpp`.
2. Implement `ICameraBackend` from `camera_backend.h`:
   - `enumerate()`
   - `open_camera(int index, CameraDeviceInfo& out_info)`
   - `set_format_and_start(int img_type, const RoiRect& roi)`
   - `stop_capture()`
   - `set_exposure(long exp_us, int& err_code)`
   - `set_gain(long gain, int& err_code)`
   - `get_frame(uint8_t* dst, long buf_bytes, int wait_ms, int& err_code)`
   - `close_camera()`
3. Add `<vendor>_backend.cpp` to `SRCS` and any SDK include/library flags to `Makefile`.
4. Wire the new backend factory into `main()` in `fastcatch.cpp`.