# FastCatch

Live view and video/frame-sequence recorder for Svbony and ZWO astro cameras on Linux and Windows (C++17, SDL2), with automatic meteor detection. Target systems: Ubuntu 22.04 x86_64 and Windows 10/11 x64.

Version: **2026.12.31**

![FastCatch main window](docs/screenshot.png)

## Features

- Svbony (SVBCameraSDK) and ZWO (ASICamera2) cameras, chosen in the terminal if several are connected.
- RAW high/low bit depth (normally RAW16 / RAW8), exposure, gain, offset (black level).
- White balance using the **camera's hardware gains**, with manual sliders and a software Auto WB.
- Preview: `L` linear, `S` stretch, `A` AutoSTF; clipping highlight; crosshair; zoom, pan, ROI.
- Recording to FITS, FIT.FZ (Linux only, via `fpack`), SER or AVI through an asynchronous writer queue.
- Meteor detection with pre-roll / post-roll auto recording.

## Requirements and build

```bash
sudo apt install build-essential libsdl2-dev libusb-1.0-0-dev libcfitsio-bin libjpeg-dev
```

`libcfitsio-bin` provides `fpack` and is only needed for FIT.FZ.

SDKs:

The camera SDKs are not included in this repository. Download them from the vendors (ZWO, Svbony).

- Svbony: headers in `./SVBCameraSDK/include`, library `./SVBCameraSDK/lib/x64/libSVBCameraSDK.so`.
- ZWO: `ASICamera2.h` in `/usr/include/libasi` (or on the default include path) and `libASICamera2` installed system-wide.

USB access needs the udev rules shipped with each SDK.

```bash
make
./FastCatch
make clean
make MJPEG=0   # without MJPEG and libjpeg
make SVB=0     # without the Svbony SDK
make ZWO=0     # without the ZWO SDK
```

Both camera SDKs are built in by default. A disabled SDK needs neither its headers nor its library. Options can be combined, but at least one SDK must stay enabled. Run `make clean` before changing options.

Paths can be overridden: `make SVB_LIB=... ZWO_LIB=... USB_LIB=...`. The build uses `-march=native`, so the binary may not run on an older CPU.

## Windows 10/11

1. Install [MSYS2](https://www.msys2.org), open the **MSYS2 UCRT64** shell and run:

   ```bash
   pacman -S --needed make mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-SDL2 \
             mingw-w64-ucrt-x86_64-libjpeg-turbo
   ```

2. Put the headers of the vendors' Windows SDKs into the project: `ASI_SDK/include` and `SVBCameraSDK/include`. To have `make dist` copy the camera DLLs, put them into `ASI_SDK/lib/x64` and `SVBCameraSDK/lib/win64`. No `.lib` files are needed.
3. Install the camera drivers from the vendors.
4. Put the official `SDL2.dll` into the project folder, next to `Makefile.win`. Take it from the `SDL2-2.x.x-win32-x64.zip` of an [SDL 2.x release](https://github.com/libsdl-org/SDL/releases) (not 3.x). `make dist` copies it into `dist/` instead of the MSYS2 version, which is a wrapper that needs `SDL3.dll` and may fail with *Failed loading SDL3 library*.
5. Build:

   ```bash
   make -f Makefile.win          # options: SVB=0, ZWO=0, MJPEG=0
   make -f Makefile.win dist     # dist/ with the program and all DLLs
   ```

6. Run `dist/FastCatch.exe`. A console window stays open for camera selection and messages.

FIT.FZ is not available on Windows. Exposures are limited to about 35 minutes by the 32-bit SDK interface.

On Windows `ASICamera2.dll` and `SVBCameraSDK.dll` are optional at run time: copy next to `FastCatch.exe` the one for your camera (or both).

## Controls

| Action | Control |
|---|---|
| Zoom (0.25x to 4x, up to 8x in ROI) | Mouse wheel |
| Pan | Left drag |
| Reset pan | `R` |
| Select ROI | Right drag |
| Full frame | Double left click |
| Move ROI | `Ctrl` + left drag (`Esc` cancels) |
| Gain ±5 (±50) | `Up` / `Down` (with `Shift`) |
| Exposure ±1 unit of the current range | `Left` / `Right` |
| Help | `H` or **Help** button |
| Save config and quit | `Q`, `Esc`, Exit button, window close |

For exposures of 1 s and longer the exposure slider doubles as a progress bar: green fills it as the exposure runs; orange means the frame is overdue (slow download, lost frame or a stalled camera). The timing is approximate.

Exposure ranges: 1-100 us, 1-1000 us, 1-1000 ms, 1-60 s, 1-60 min (limited by the camera).

The window title shows: camera model, current resolution, zoom, FPS (camera / screen / maximum for the current exposure, 1/exposure), sampled mean and max of the RAW frame (always 5 digits), and, with the mouse over the image, the sensor coordinates, the RAW pixel value and its average over all camera frames since the mouse stopped there. The average restarts when the mouse moves or capture settings change. On color cameras a pixel belongs to one Bayer channel.

## Moving the ROI

`Ctrl` + left drag switches the camera to full frame, so the whole sensor is visible live while the ROI outline is dragged. Releasing returns to ROI capture at the new position. While the camera restarts, the last full frame is shown (or the matching part of it). Moving the ROI stops a recording.

## FLI cameras

MicroLine / ProLine cameras are supported through the open-source `libfli`, which the Makefile builds from source.

**Linux.** In the project folder:

```bash
sudo apt install libusb-1.0-0-dev pkg-config git
git clone --depth 1 https://github.com/indilib/indi-3rdparty
cp -r indi-3rdparty/libfli ./libfli
sudo cp libfli/99-fli.rules /etc/udev/rules.d/ && sudo udevadm control --reload
make clean && make FLI=1      # add SVB=0 / ZWO=0 to leave out other SDKs
```

Reconnect the camera after installing the udev rule.

**Windows 10/11.** Install FLI's 64-bit USB driver (it comes with the FLI software; check that the camera works in FLI Grab). In the MSYS2 UCRT64 shell, in the project folder:

```bash
pacman -S --needed git
git clone --depth 1 https://github.com/indilib/indi-3rdparty
cp -r indi-3rdparty/libfli ./libfli
make -f Makefile.win clean
make -f Makefile.win FLI=1          # add SVB=0 / ZWO=0 to leave out other SDKs
make -f Makefile.win dist FLI=1
```

`libfli` is linked into `FastCatch.exe`, so no FLI DLL is needed. Close other FLI programs before starting. Environment variables are set like this: `FASTCATCH_FLI_BAYER=RGGB ./FastCatch.exe`. `libfli` is BSD-licensed (`libfli/LICENSE.BSD`).

- These are CCD cameras: frames are taken one at a time, exposure has 1 ms steps, there is no gain, offset or hardware WB. RAW8 is converted in software.
- **Spd** selects the camera's readout mode (names are printed in the terminal).
- **Cool** off means a set point of +45 C; there is no separate cooler switch.
- Color sensor: set `FASTCATCH_FLI_BAYER=RGGB` (or `BGGR`, `GRBG`, `GBRG`). The default is mono.
- On cameras with a mechanical shutter, it operates for every frame. Avoid running short exposures longer than needed, or try the experimental mode below.

### Experimental: open shutter

```bash
FASTCATCH_FLI_SHUTTER_OPEN=1 ./FastCatch
```

The shutter is opened once and frames are taken as "dark" type, so that the camera should not cycle it. It is closed when capture stops normally. **Not tested on real hardware.** If you hear the shutter clicking on every frame or the images are black, quit and run without the variable. Full-frame CCD sensors will show vertical smear on bright objects; interline sensors are much less affected.

## Not tested yet

- FLI cameras with a mechanical shutter, including the open-shutter mode. Testers are welcome, please open an issue.
- Color FLI cameras (`FASTCATCH_FLI_BAYER`).

## IDS uEye cameras

`UI-` models are supported through the uEye API. Install **IDS Software Suite** 4.96 or newer, check that the camera works in IDS Camera Manager / uEye Demo.

**Linux:**

```bash
make clean && make IDS=1      # add SVB=0 / ZWO=0 to leave out other SDKs
```

If the library is in an unusual place: `make IDS=1 IDS_LIB=/path/libueye_api.so`.

**Windows 10/11** (MSYS2 UCRT64 shell):

```bash
make -f Makefile.win clean
make -f Makefile.win IDS=1        # plus FLI=1, SVB=0, ZWO=0 as needed
make -f Makefile.win dist IDS=1
```

The header is taken from `C:/Program Files/IDS/uEye/Develop/include`; otherwise pass `IDS_INC=...`. `ueye_api_64.dll` is installed by the Software Suite and is loaded at run time, so it is not copied to `dist`.

- Linux: the uEye USB daemon must be running (`sudo systemctl start ueyeusbdrc`). Close other IDS programs.
- RAW16 is the 12-bit sensor data shifted left by 4.
- **Gain** is the camera's master gain (0-100). WB sliders show gain in percent (100 = 1x, 400 = 4x).
- **USB** is the pixel clock in MHz; raise it for more FPS, lower it if the terminal reports USB transfer errors or `Skip` grows.
- Exposure is limited by the camera (about 30 s on the UI-3000SE).
- No cooling; the sensor board temperature goes to `CCD-TEMP` if the camera reports it.

## Cooling

The row appears for cameras with a cooler or heater. Cameras that only have a temperature sensor show the sensor temperature in its place.

- **Cool** switches the cooler on and off. The field next to it is the target temperature in deg C, limited by the camera. It is followed by the current sensor temperature and the cooler power.
- **Dew** switches the anti-dew window heater (ZWO models that have it).
- Cooler and heater are off at start and are switched off on normal exit. If the program is killed (or its console window is closed), they may stay on until the camera loses power.
- The target is saved as `cool_target`. FITS files get `SET-TEMP` while the cooler is on.

Cooled cameras need their separate power supply for the cooler to work.

## USB speed

- **USB** (ZWO only): share of the USB bandwidth the camera may use. Higher values give more FPS at short exposures; if frames get dropped (`Skip`) or the image breaks up, lower it.
- **Spd**: ZWO High Speed Mode (0/1; faster readout at reduced ADC depth, relevant mainly for RAW8). Svbony frame speed mode (0 low, 1 medium, 2 high).

Saved as `usb_bw` and `usb_speed`.

## White balance

White balance is applied **inside the camera**, so it changes the RAW data: both the preview and the recorded files.

- **R / G / B sliders** show raw SDK register values with the camera's own limits. ZWO has no G gain. Mono cameras have no WB.
- **Def** restores the camera's default values.
- **Auto WB** is computed by the program (gray world on RAW data, saturated pixels excluded) and adjusts the R and B gains in small steps until their means match green. The camera's built-in auto WB is not used.
- Auto WB holds the current gains while recording or while **Auto Det** is on (button shows `AWB hold`), and when the frame is too dark (green mean below 2% of full scale).
- Moving a slider or pressing **Def** turns Auto WB off.

For calibration frames use the same WB values as for lights. On ZWO cameras R = 50 and B = 50 mean unity gain.

## Recording

- **Format:** FITS, FIT.FZ, SER or AVI.
- **Stop by:** number of frames or seconds. Recording also stops if free space drops below 0.5 GiB, or if ROI or bit depth changes.
- **Save Dir** (default `./camera-images`), **Prefix**, **Focal (mm)**, **Pixel (um)**.
- File names: `[prefix-]MODEL-SN-YYYYMMDD-HHMMSSmmm[-n].ext`, local time of the frame.
- FITS headers: `DATE-OBS` (UTC) and `DATE-LOC` (local) of the exposure start, estimated as frame arrival time minus exposure; exposure, gain, focal length, pixel size, Bayer pattern, camera model, `OFFSET`, `CCD-TEMP` (if reported), `XBINNING`/`YBINNING`, `XORGSUBF`/`YORGSUBF` (ROI origin), `WB_R`/`WB_B` (color cameras, SDK units), `SWCREATE`.
- SER contains per-frame timestamps. Set `FASTCATCH_SER_MONO=1` to mark color data as mono.
- FIT.FZ is lossless. After 3 `fpack` failures in a row the program writes plain FITS until **Reset BG** is pressed.
- AVI is 8-bit (color cameras: debayered, mono: gray). **Loss** stores uncompressed frames (the 16 to 8 bit conversion still discards data), **MJPG min** is JPEG quality 95 without chroma subsampling, **MJPG max** is quality 70 (smallest files).
- AVI takes the preview mode (`L` / `S` / `A`) and its stretch levels at the moment recording starts. FITS and SER are always unmodified RAW. It is meant for viewing clips; use SER or FITS for processing. A new part (`_p2`, `_p3`, ...) starts before 2 GB. The playback rate is the average capture rate.

Status line: `S` saved, `D` dropped, `Q` writer queue length/capacity, `El` elapsed time, `Skip` frames dropped by the camera SDK during the recording.

## Meteor detection

The frame is split into a grid of cells; each cell is compared with a slowly adapting background and noise estimate. A trigger needs enough active cells, including a connected cluster, in at least 2 consecutive analysed frames. Frame-wide changes (clouds, lights) are rejected.

| Control | Meaning |
|---|---|
| Auto Det | Enable detection and auto recording |
| DryRun | Count events without recording |
| Reset BG | Rebuild the background |
| Pre | Frames kept in RAM before the trigger (limit 256 MB) |
| Post | Seconds recorded after the signal ends |
| Sig | Threshold in noise sigmas |
| Cell | Minimum number of active cells |

Status: `M:OFF/IDLE/DET/DRY/POST`, `c` active cells, `s` score, `ev` events, `wd` frames skipped by the detector.

## Configuration

Settings are saved on exit to `camera-<suffix>.cfg` **in the current working directory** (suffix: last 6 characters of the serial number, or the model name).

Keys available only in the file:

| Key | Default |
|---|---|
| `meteor_grid_step` | 8 |
| `meteor_min_cluster_cells` | 2 |
| `meteor_min_diff_norm` | 0.02 |
| `meteor_min_bg_norm` | 0.003 |
| `meteor_hold_frames` | 6 |
| `meteor_max_duration_s` | 25 |
| `meteor_cooldown_s` | 1 |

WB is stored as `auto_wb`, `wb_hw_r`, `wb_hw_g`, `wb_hw_b`.

## Project structure

| File | Contents |
|---|---|
| `fastcatch.cpp` | UI, capture and writer threads, FITS/SER writers, config |
| `camera_backend.h` | `ICameraBackend` interface and shared types |
| `svbony_backend.*`, `zwo_backend.*` | SDK implementations |
| `meteor_detector.*` | Detection algorithm |
| `meteor_worker.h` | Detector thread |
| `meteor_pre_roll.h` | Pre-roll ring buffer |
| `avi_writer.h` | AVI writer |
| `platform.*` | Linux / Windows differences |
| `Makefile.win`, `*.def`, `fastcatch.rc`, `fastcatch.manifest` | Windows build |
| `fli_backend.*`, `fli_compat/` | FLI cameras (optional) |
| `ids_backend.*` | IDS uEye cameras (optional) |
| `font10x16.h` | Bitmap font |
| `docs/` | Screenshot |
| `LICENSE` | MIT License |

To add a camera vendor: implement `ICameraBackend`, add the source and libraries to the `Makefile`, and add its cameras to the list in `main()`.

## License

FastCatch is released under the MIT License, see [LICENSE](LICENSE).
The camera SDKs (ZWO, Svbony) are not covered by it and remain under their vendors' terms.
