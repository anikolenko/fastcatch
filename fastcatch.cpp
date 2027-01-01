// FastCatch — fast live view and video stream recorder (Linux, SDL2 + modular backends)
// Foundation for meteor detection and clip/sequence capture.
//
// Build (or use `make`):
//   g++ -O3 -march=native -ffast-math -std=c++17
//       fastcatch.cpp svbony_backend.cpp zwo_backend.cpp meteor_detector.cpp
//       ./SVBCameraSDK/lib/x64/libSVBCameraSDK.so
//       -lASICamera2
//       /lib/x86_64-linux-gnu/libusb-1.0.so
//       -o FastCatch
//       -I. -I./SVBCameraSDK/include -I/usr/include/libasi
//       $(sdl2-config --cflags --libs) -lpthread
//       -Wl,-rpath,'$ORIGIN/SVBCameraSDK/lib/x64'

#define FASTCATCH_VERSION "2026.12.31"

#include <limits>
#define SDL_MAIN_HANDLED  // plain main() on Windows too
#include <SDL2/SDL.h>
#include "camera_backend.h"
#ifndef FASTCATCH_NO_SVB
#include "svbony_backend.h"
#endif
#ifndef FASTCATCH_NO_ZWO
#include "zwo_backend.h"
#endif
#ifdef FASTCATCH_FLI
#include "fli_backend.h"
#endif
#ifdef FASTCATCH_IDS
#include "ids_backend.h"
#endif
#include "font10x16.h"
#include "meteor_detector.h"
#include "meteor_pre_roll.h"
#include "meteor_worker.h"
#include "platform.h"
#include "avi_writer.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

// ============================================================================
// 10x16 bitmap font rendering (no horizontal flip)
// ============================================================================

static int measure_text_width(const char* s, int scale = 1) {
    if (!s || scale < 1) return 0;
    size_t len = std::strlen(s);
    if (len == 0) return 0;
    const int adv_x = (FONT10X16_W + 1) * scale;
    return (int)len * adv_x - scale;
}

static void draw_text(SDL_Renderer* ren, int x, int y, const char* s,
                      SDL_Color col = {225, 230, 236, 255}, int scale = 1) {
    if (!ren || !s || scale < 1) return;
    SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, col.a);

    const int adv_x = (FONT10X16_W + 1) * scale;
    const int adv_y = (FONT10X16_H + 2) * scale;
    int cx = x;
    int cy = y;

    std::vector<SDL_Rect> rects;
    rects.reserve(256);

    for (; *s; ++s) {
        unsigned char ch = (unsigned char)*s;
        if (ch == '\n') {
            cy += adv_y;
            cx = x;
            continue;
        }
        if (ch < 32 || ch > 126) ch = '?';
        const uint16_t* glyph = FONT10X16[ch - 32];

        for (int row = 0; row < FONT10X16_H; ++row) {
            uint16_t bits = glyph[row];
            int col_i = 0;
            while (col_i < FONT10X16_W) {
                uint16_t mask = (uint16_t)(1u << (FONT10X16_W - 1 - col_i));
                if (bits & mask) {
                    int start = col_i;
                    while (col_i < FONT10X16_W &&
                           (bits & (uint16_t)(1u << (FONT10X16_W - 1 - col_i)))) {
                        ++col_i;
                    }
                    rects.push_back(SDL_Rect{
                        cx + start * scale,
                        cy + row * scale,
                        (col_i - start) * scale,
                        scale
                    });
                } else {
                    ++col_i;
                }
            }
        }
        cx += adv_x;
    }

    if (!rects.empty()) {
        SDL_RenderFillRects(ren, rects.data(), (int)rects.size());
    }
}

static SDL_Texture* create_scaled_text_texture(SDL_Renderer* ren, const char* s, double scale_factor) {
    if (!ren || !s || !*s) return nullptr;
    int base_w = measure_text_width(s, 1);
    int base_h = FONT10X16_H;
    if (base_w <= 0 || base_h <= 0) return nullptr;

    SDL_Texture* target = SDL_CreateTexture(ren, SDL_PIXELFORMAT_RGBA8888,
                                            SDL_TEXTUREACCESS_TARGET, base_w, base_h);
    if (!target) return nullptr;

    SDL_Texture* prev_target = SDL_GetRenderTarget(ren);
    SDL_BlendMode prev_blend = SDL_BLENDMODE_NONE;
    SDL_GetRenderDrawBlendMode(ren, &prev_blend);

    SDL_SetTextureBlendMode(target, SDL_BLENDMODE_BLEND);
    SDL_SetRenderTarget(ren, target);
    SDL_SetRenderDrawColor(ren, 0, 0, 0, 0);
    SDL_RenderClear(ren);
    draw_text(ren, 0, 0, s, {255, 255, 255, 255}, 1);

    SDL_SetRenderTarget(ren, prev_target);
    SDL_SetRenderDrawBlendMode(ren, prev_blend);

    int dw = std::max(1, (int)std::llround(base_w * scale_factor));
    int dh = std::max(1, (int)std::llround(base_h * scale_factor));
    SDL_Texture* scaled = SDL_CreateTexture(ren, SDL_PIXELFORMAT_RGBA8888,
                                            SDL_TEXTUREACCESS_TARGET, dw, dh);
    if (!scaled) {
        SDL_DestroyTexture(target);
        return nullptr;
    }

    prev_target = SDL_GetRenderTarget(ren);
    SDL_GetRenderDrawBlendMode(ren, &prev_blend);
    SDL_SetTextureBlendMode(scaled, SDL_BLENDMODE_BLEND);
    SDL_SetRenderTarget(ren, scaled);
    SDL_SetRenderDrawColor(ren, 0, 0, 0, 0);
    SDL_RenderClear(ren);
    SDL_SetTextureColorMod(target, 255, 255, 255);
    SDL_SetTextureAlphaMod(target, 255);
    SDL_RenderCopy(ren, target, nullptr, nullptr);
    SDL_SetRenderTarget(ren, prev_target);
    SDL_SetRenderDrawBlendMode(ren, prev_blend);
    SDL_DestroyTexture(target);
    return scaled;
}

// Top of a text line that puts capitals and digits in the middle of a box.
// In the 16 px font cell they occupy rows 1..10 (descenders reach row 12).
static int centered_text_y(const SDL_Rect& box) {
    constexpr int CAP_TOP = 1, CAP_HEIGHT = 10;
    return box.y + (box.h - CAP_HEIGHT) / 2 - CAP_TOP;
}

static void draw_cached_text_rect(SDL_Renderer* ren, SDL_Texture* tex, const SDL_Rect& box, SDL_Color col) {
    if (!ren || !tex) return;
    int tw = 0, th = 0;
    SDL_QueryTexture(tex, nullptr, nullptr, &tw, &th);
    SDL_Rect dst{
        box.x + (box.w - tw) / 2,
        centered_text_y(box),
        tw,
        th
    };
    SDL_SetTextureColorMod(tex, col.r, col.g, col.b);
    SDL_SetTextureAlphaMod(tex, col.a);
    SDL_RenderCopy(ren, tex, nullptr, &dst);
}

// ============================================================================
// Common format helpers and ROI utilities
// ============================================================================

static long clampl(long v, const Caps& c) {
    if (!c.ok) return v;
    return std::max(c.min, std::min(c.max, v));
}

static int type_bits(int t) {
    switch (t) {
        case CAM_FMT_RAW8:  return 8;
        case CAM_FMT_RAW10: return 10;
        case CAM_FMT_RAW12: return 12;
        case CAM_FMT_RAW14: return 14;
        case CAM_FMT_RAW16: return 16;
        default:            return 8;
    }
}

static size_t type_bytes_per_pixel(int t) {
    return (t == CAM_FMT_RAW8) ? 1 : 2;
}

static const char* type_name(int t) {
    switch (t) {
        case CAM_FMT_RAW8:  return "RAW8";
        case CAM_FMT_RAW10: return "RAW10";
        case CAM_FMT_RAW12: return "RAW12";
        case CAM_FMT_RAW14: return "RAW14";
        case CAM_FMT_RAW16: return "RAW16";
        default:            return "RAW";
    }
}

static const char* bayer_pattern_str(CameraBayerPattern p) {
    switch (p) {
        case CAM_BAYER_RG: return "RGGB";
        case CAM_BAYER_BG: return "BGGR";
        case CAM_BAYER_GR: return "GRBG";
        case CAM_BAYER_GB: return "GBRG";
        default:           return "RGGB";
    }
}

static RoiRect normalize_roi(int x0, int y0, int x1, int y1, int max_w, int max_h,
                             int step_xy = 2, int step_w = 8, int step_h = 2) {
    RoiRect r;
    const int align_xy = std::max(1, step_xy);
    const int align_w  = std::max(1, step_w);
    const int align_h  = std::max(1, step_h);
    const int min_sz   = 64;

    int lx = std::min(x0, x1);
    int rx = std::max(x0, x1);
    int ty = std::min(y0, y1);
    int by = std::max(y0, y1);

    lx = std::clamp(lx, 0, std::max(0, max_w - min_sz));
    ty = std::clamp(ty, 0, std::max(0, max_h - min_sz));
    rx = std::clamp(rx, lx + min_sz, max_w);
    by = std::clamp(by, ty + min_sz, max_h);

    lx = (lx / align_xy) * align_xy;
    ty = (ty / align_xy) * align_xy;

    int max_avail_w = ((max_w - lx) / align_w) * align_w;
    int max_avail_h = ((max_h - ty) / align_h) * align_h;
    if (max_avail_w < min_sz || max_avail_h < min_sz) {
        lx = 0;
        ty = 0;
        max_avail_w = (max_w / align_w) * align_w;
        max_avail_h = (max_h / align_h) * align_h;
    }

    int raw_w = std::max(min_sz, rx - lx);
    int raw_h = std::max(min_sz, by - ty);

    int w = ((raw_w + align_w / 2) / align_w) * align_w;
    int h = ((raw_h + align_h / 2) / align_h) * align_h;

    w = std::clamp(w, std::min(min_sz, max_avail_w), max_avail_w);
    h = std::clamp(h, std::min(min_sz, max_avail_h), max_avail_h);

    if (w < min_sz || h < min_sz) {
        r.active = false;
        return r;
    }

    r.x = lx;
    r.y = ty;
    r.w = w;
    r.h = h;
    r.active = (r.x > 0 || r.y > 0 || r.w < max_w || r.h < max_h);
    return r;
}

static RoiRect shift_roi_within_sensor(const RoiRect& cur, int dx_sensor, int dy_sensor,
                                       int max_w, int max_h, int step_x = 2, int step_y = 2) {
    RoiRect out = cur;
    if (!out.active || out.w <= 0 || out.h <= 0 || (out.w >= max_w && out.h >= max_h)) {
        return out;
    }
    const int sx = std::max(1, step_x);
    const int sy = std::max(1, step_y);

    int max_x = std::max(0, max_w - out.w);
    int max_y = std::max(0, max_h - out.h);
    int nx = std::clamp(out.x + dx_sensor, 0, max_x);
    int ny = std::clamp(out.y + dy_sensor, 0, max_y);

    nx = std::min(max_x, ((nx + sx / 2) / sx) * sx);
    ny = std::min(max_y, ((ny + sy / 2) / sy) * sy);

    out.x = nx;
    out.y = ny;
    out.active = (out.x > 0 || out.y > 0 || out.w < max_w || out.h < max_h);
    return out;
}

static double query_free_space_gb(const std::string& dir_str) {
    fs::path p(dir_str.empty() ? "." : dir_str);
    std::error_code ec;
    while (!p.empty() && !fs::exists(p, ec)) {
        fs::path parent = p.parent_path();
        if (parent == p) break;
        p = parent;
    }
    if (p.empty()) p = ".";
    fs::space_info si = fs::space(p, ec);
    if (ec) return -1.0;
    constexpr double GIB = 1024.0 * 1024.0 * 1024.0;
    return (double)si.available / GIB;
}

static size_t compute_queue_capacity(size_t frame_bytes) {
    uint64_t avail = platform::available_ram_bytes();
    uint64_t budget = (uint64_t)((double)avail * 0.70);
    size_t denom = std::max<size_t>(1, frame_bytes + 4096);
    size_t cap = (size_t)(budget / denom);
    return std::clamp<size_t>(cap, 4, 512);
}

static int64_t unix_to_filetime_100ns(std::chrono::system_clock::time_point tp) {
    using namespace std::chrono;
    auto ns = duration_cast<nanoseconds>(tp.time_since_epoch()).count();
    constexpr int64_t EPOCH_DIFF_100NS = 11644473600LL * 10000000LL;
    return (ns / 100) + EPOCH_DIFF_100NS;
}

static std::chrono::system_clock::time_point filetime_100ns_to_unix(int64_t ft) {
    using namespace std::chrono;
    constexpr int64_t EPOCH_DIFF_100NS = 11644473600LL * 10000000LL;
    return system_clock::time_point(duration_cast<system_clock::duration>(
        nanoseconds((ft - EPOCH_DIFF_100NS) * 100)));
}

enum RecFormat { REC_FITS = 0, REC_FIT_FZ = 1, REC_SER = 2, REC_AVI = 3 };

// SER and AVI keep one file open for the whole recording.
static bool is_stream_format(int f) { return f == REC_SER || f == REC_AVI; }
enum StopMode  { STOP_FRAMES = 0, STOP_SECONDS = 1 };
enum PreviewMode { PREV_LINEAR = 0, PREV_STRETCH = 1, PREV_AUTO_STF = 2, PREV_COUNT };
enum ClipColor { CLIP_GREEN = 0, CLIP_RED = 1, CLIP_BLUE = 2, CLIP_COLOR_COUNT };

enum ExpRangeId {
    EXP_RANGE_US_100 = 0,
    EXP_RANGE_US_1000,
    EXP_RANGE_MS_1000,
    EXP_RANGE_SEC_60,
    EXP_RANGE_MIN_60,
    EXP_RANGE_COUNT
};

struct ExpRangeSpec {
    ExpRangeId id;
    const char* btn_label;
    const char* unit_suffix;
    long unit_us;
    long min_units;
    long max_units;
};

static constexpr ExpRangeSpec EXP_RANGES[EXP_RANGE_COUNT] = {
    { EXP_RANGE_US_100,  "1-100us",  "us", 1L,        1L, 100L  },
    { EXP_RANGE_US_1000, "1-1000us", "us", 1L,        1L, 1000L },
    { EXP_RANGE_MS_1000, "1-1000ms", "ms", 1000L,     1L, 1000L },
    { EXP_RANGE_SEC_60,  "1-60s",    "s",  1000000L,  1L, 60L   },
    { EXP_RANGE_MIN_60,  "1-60m",    "m",  60000000L, 1L, 60L   },
};

// long is 32-bit on Windows, so exposure arithmetic is done in 64 bits.
static long to_long_sat(int64_t v) {
    return (long)std::clamp<int64_t>(v, std::numeric_limits<long>::min(), std::numeric_limits<long>::max());
}

static long range_min_us(ExpRangeId r, const Caps& exp_caps) {
    const auto& spec = EXP_RANGES[(int)r];
    long v = spec.min_units * spec.unit_us;
    if (exp_caps.ok) v = std::max(v, exp_caps.min);
    return std::max(1L, v);
}

static long range_max_us(ExpRangeId r, const Caps& exp_caps) {
    const auto& spec = EXP_RANGES[(int)r];
    long v = to_long_sat((int64_t)spec.max_units * spec.unit_us);
    if (exp_caps.ok) v = std::min(v, exp_caps.max);
    long min_u = range_min_us(r, exp_caps);
    return std::max(min_u, v);
}

static ExpRangeId pick_range_for_exposure(long exp_us) {
    if (exp_us <= 100L)      return EXP_RANGE_US_100;
    if (exp_us <= 1000L)     return EXP_RANGE_US_1000;
    if (exp_us <= 1000000L)  return EXP_RANGE_MS_1000;
    if (exp_us <= 60000000L) return EXP_RANGE_SEC_60;
    return EXP_RANGE_MIN_60;
}

static long exp_us_to_range_units(long exp_us, ExpRangeId r, const Caps& exp_caps) {
    const auto& spec = EXP_RANGES[(int)r];
    long rmin = range_min_us(r, exp_caps);
    long rmax = range_max_us(r, exp_caps);
    long clamped = std::max(rmin, std::min(rmax, exp_us));
    long step = std::max(1L, spec.unit_us);
    long u = (long)(((int64_t)clamped + step / 2) / step);
    long min_u = std::max(1L, (long)(((int64_t)rmin + step - 1) / step));
    long max_u = std::max(min_u, rmax / step);
    return std::max(min_u, std::min(max_u, u));
}

static long range_units_to_exp_us(long units, ExpRangeId r, const Caps& exp_caps) {
    const auto& spec = EXP_RANGES[(int)r];
    long u = std::max(spec.min_units, std::min(spec.max_units, units));
    return clampl(to_long_sat((int64_t)u * spec.unit_us), exp_caps);
}

static std::string sanitize_token(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (unsigned char c : s) {
        if (std::isalnum(c) || c == '_' || c == '-') out.push_back((char)c);
    }
    return out.empty() ? "CAM" : out;
}

static std::string sanitize_prefix(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (unsigned char c : s) {
        if (std::isalnum(c) || c == '_' || c == '-') out.push_back((char)c);
    }
    while (!out.empty() && out.back() == '-') out.pop_back();
    return out;
}

static std::string make_base_filename(const std::string& model_raw, const std::string& sn_raw,
                                      const std::string& prefix_raw,
                                      std::chrono::system_clock::time_point now) {
    std::string model = sanitize_token(model_raw);
    std::string sn_clean = sanitize_token(sn_raw);
    std::string sn_tail = sn_clean.size() > 6 ? sn_clean.substr(sn_clean.size() - 6) : sn_clean;
    if (sn_tail.empty()) sn_tail = "000000";

    using namespace std::chrono;
    auto tt = system_clock::to_time_t(now);
    int msec = (int)std::clamp<long long>(
        duration_cast<milliseconds>(now.time_since_epoch()).count() % 1000, 0, 999);

    const std::tm tm_local = platform::local_time(tt);

    char ts[64];
    std::snprintf(ts, sizeof(ts), "%04d%02d%02d-%02d%02d%02d%03d",
                  std::clamp(tm_local.tm_year + 1900, 0, 9999),
                  std::clamp(tm_local.tm_mon + 1, 0, 99),
                  std::clamp(tm_local.tm_mday, 0, 99),
                  std::clamp(tm_local.tm_hour, 0, 99),
                  std::clamp(tm_local.tm_min, 0, 99),
                  std::clamp(tm_local.tm_sec, 0, 99),
                  msec);

    std::string base = model + "-" + sn_tail + "-" + ts;
    std::string prefix = sanitize_prefix(prefix_raw);
    if (!prefix.empty()) {
        return prefix + "-" + base;
    }
    return base;
}

// ============================================================================
// External camera config: camera-<suffix>.cfg
// ============================================================================

static std::string make_camera_suffix(const std::string& model_raw, const std::string& sn_raw) {
    std::string sn_clean = sanitize_token(sn_raw);
    bool sn_meaningful = !sn_raw.empty() &&
        std::any_of(sn_clean.begin(), sn_clean.end(), [](unsigned char c) { return c != '0'; });
    if (sn_meaningful) {
        return sn_clean.size() > 6 ? sn_clean.substr(sn_clean.size() - 6) : sn_clean;
    }
    std::string model = sanitize_token(model_raw);
    return model.empty() ? "CAM" : model;
}

static fs::path make_camera_cfg_path(const std::string& model_raw, const std::string& sn_raw) {
    return fs::path("camera-" + make_camera_suffix(model_raw, sn_raw) + ".cfg");
}

struct CameraConfig {
    bool loaded = false;
    long gain = 100;
    long offset = 0;
    bool has_offset = false;
    long exposure_us = 30000;
    int want_type = CAM_FMT_RAW16;
    int rec_format = REC_FITS;
    int avi_codec = AVI_RAW;
    int stop_mode = STOP_FRAMES;
    long target_frames = 100;
    double target_seconds = 10.0;
    std::string out_dir = "./camera-images";
    std::string file_prefix;
    double focal_mm = 1200.0;
    double pixel_size_um = 2.9;
    bool show_crosshair = false;
    bool show_clip = false;
    int clip_color = CLIP_GREEN;
    int preview_mode = PREV_LINEAR;
    bool auto_wb = false;
    long cool_target = -1000;  // deg C, -1000 = not set yet
    long usb_bw = -1;     // -1 = camera default
    long usb_speed = -1;
    long wb_r = -1;   // hardware units, -1 = camera default
    long wb_g = -1;
    long wb_b = -1;
    double zoom = 1.0;
    double pan_x = 0.0;
    double pan_y = 0.0;
    int exp_range = -1;
    int roi_x = 0;
    int roi_y = 0;
    int roi_w = 0;
    int roi_h = 0;
    bool roi_active = false;

    bool meteor_auto_enabled = false;
    bool meteor_dry_run = false;
    int meteor_grid_step = 8;
    int meteor_min_cells = 3;
    int meteor_min_cluster_cells = 2;
    double meteor_diff_sigma = 6.0;
    double meteor_min_diff_norm = 0.02;
    double meteor_min_bg_norm = 0.003;
    int meteor_hold_frames = 6;
    int meteor_pre_roll_frames = 12;
    double meteor_post_roll_s = 2.0;
    double meteor_max_duration_s = 25.0;
    double meteor_cooldown_s = 1.0;
};

static CameraConfig load_camera_config(const fs::path& cfg_path) {
    CameraConfig cfg;
    std::ifstream in(cfg_path);
    if (!in.is_open()) return cfg;

    std::string line;
    while (std::getline(in, line)) {
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq);
        std::string v = line.substr(eq + 1);
        try {
            if (k == "gain")                cfg.gain = std::stol(v);
            else if (k == "offset")         { cfg.offset = std::stol(v); cfg.has_offset = true; }
            else if (k == "exposure_us")    cfg.exposure_us = std::stol(v);
            else if (k == "want_type")      cfg.want_type = std::stoi(v);
            else if (k == "rec_format")     cfg.rec_format = std::stoi(v);
            else if (k == "avi_codec")      cfg.avi_codec = std::clamp(std::stoi(v), (int)AVI_RAW, (int)AVI_MJPG_MAX);
            else if (k == "stop_mode")      cfg.stop_mode = std::stoi(v);
            else if (k == "target_frames")  cfg.target_frames = std::max<long>(1, std::stol(v));
            else if (k == "target_seconds") cfg.target_seconds = std::max(0.1, std::stod(v));
            else if (k == "out_dir")        { if (!v.empty()) cfg.out_dir = v; }
            else if (k == "file_prefix")    cfg.file_prefix = v;
            else if (k == "focal_mm")       cfg.focal_mm = std::max(0.0, std::stod(v));
            else if (k == "pixel_size_um")  cfg.pixel_size_um = std::max(0.0, std::stod(v));
            else if (k == "show_crosshair") cfg.show_crosshair = (v == "1" || v == "true");
            else if (k == "show_clip")      cfg.show_clip = (v == "1" || v == "true");
            else if (k == "clip_color")     cfg.clip_color = std::clamp(std::stoi(v), 0, (int)CLIP_COLOR_COUNT - 1);
            else if (k == "preview_mode")   cfg.preview_mode = std::clamp(std::stoi(v), 0, (int)PREV_COUNT - 1);
            else if (k == "auto_stretch")   cfg.preview_mode = (v == "1" || v == "true") ? PREV_AUTO_STF : PREV_LINEAR;
            else if (k == "auto_wb")        cfg.auto_wb = (v == "1" || v == "true");
            else if (k == "cool_target")    cfg.cool_target = std::stol(v);
            else if (k == "usb_bw")         cfg.usb_bw = std::stol(v);
            else if (k == "usb_speed")      cfg.usb_speed = std::stol(v);
            else if (k == "wb_hw_r")        cfg.wb_r = std::stol(v);
            else if (k == "wb_hw_g")        cfg.wb_g = std::stol(v);
            else if (k == "wb_hw_b")        cfg.wb_b = std::stol(v);
            else if (k == "zoom")           cfg.zoom = std::clamp(std::stod(v), 0.25, 8.0);
            else if (k == "pan_x")          cfg.pan_x = std::stod(v);
            else if (k == "pan_y")          cfg.pan_y = std::stod(v);
            else if (k == "exp_range")      cfg.exp_range = std::stoi(v);
            else if (k == "roi_x")          cfg.roi_x = std::max(0, std::stoi(v));
            else if (k == "roi_y")          cfg.roi_y = std::max(0, std::stoi(v));
            else if (k == "roi_w")          cfg.roi_w = std::max(0, std::stoi(v));
            else if (k == "roi_h")          cfg.roi_h = std::max(0, std::stoi(v));
            else if (k == "roi_active")     cfg.roi_active = (v == "1" || v == "true");
            else if (k == "meteor_auto_enabled")     cfg.meteor_auto_enabled = (v == "1" || v == "true");
            else if (k == "meteor_dry_run")          cfg.meteor_dry_run = (v == "1" || v == "true");
            else if (k == "meteor_grid_step")        cfg.meteor_grid_step = std::clamp(std::stoi(v), 2, 32);
            else if (k == "meteor_min_cells")        cfg.meteor_min_cells = std::clamp(std::stoi(v), 1, 64);
            else if (k == "meteor_min_cluster_cells") cfg.meteor_min_cluster_cells = std::clamp(std::stoi(v), 1, 32);
            else if (k == "meteor_diff_sigma")       cfg.meteor_diff_sigma = std::clamp(std::stod(v), 1.0, 20.0);
            else if (k == "meteor_min_diff_norm")    cfg.meteor_min_diff_norm = std::clamp(std::stod(v), 0.0, 0.5);
            else if (k == "meteor_min_bg_norm")      cfg.meteor_min_bg_norm = std::clamp(std::stod(v), 0.0, 0.2);
            else if (k == "meteor_hold_frames")      cfg.meteor_hold_frames = std::clamp(std::stoi(v), 0, 60);
            else if (k == "meteor_pre_roll_frames")  cfg.meteor_pre_roll_frames = std::clamp(std::stoi(v), 0, 60);
            else if (k == "meteor_post_roll_s")      cfg.meteor_post_roll_s = std::clamp(std::stod(v), 0.2, 30.0);
            else if (k == "meteor_max_duration_s")   cfg.meteor_max_duration_s = std::clamp(std::stod(v), 2.0, 300.0);
            else if (k == "meteor_cooldown_s")       cfg.meteor_cooldown_s = std::clamp(std::stod(v), 0.0, 60.0);
        } catch (...) {}
    }
    cfg.loaded = true;
    return cfg;
}

static bool save_camera_config(const fs::path& cfg_path, const CameraConfig& cfg) {
    fs::path tmp_path = cfg_path;
    tmp_path += ".tmp";
    {
        std::ofstream out(tmp_path, std::ios::trunc);
        if (!out.is_open()) return false;
        out << "gain=" << cfg.gain << "\n"
            << "offset=" << cfg.offset << "\n"
            << "exposure_us=" << cfg.exposure_us << "\n"
            << "want_type=" << cfg.want_type << "\n"
            << "rec_format=" << cfg.rec_format << "\n"
            << "avi_codec=" << cfg.avi_codec << "\n"
            << "stop_mode=" << cfg.stop_mode << "\n"
            << "target_frames=" << cfg.target_frames << "\n"
            << "target_seconds=" << cfg.target_seconds << "\n"
            << "out_dir=" << cfg.out_dir << "\n"
            << "file_prefix=" << cfg.file_prefix << "\n"
            << "focal_mm=" << cfg.focal_mm << "\n"
            << "pixel_size_um=" << cfg.pixel_size_um << "\n"
            << "show_crosshair=" << (cfg.show_crosshair ? 1 : 0) << "\n"
            << "show_clip=" << (cfg.show_clip ? 1 : 0) << "\n"
            << "clip_color=" << cfg.clip_color << "\n"
            << "preview_mode=" << cfg.preview_mode << "\n"
            << "auto_wb=" << (cfg.auto_wb ? 1 : 0) << "\n"
            << "cool_target=" << cfg.cool_target << "\n"
            << "usb_bw=" << cfg.usb_bw << "\n"
            << "usb_speed=" << cfg.usb_speed << "\n"
            << "wb_hw_r=" << cfg.wb_r << "\n"
            << "wb_hw_g=" << cfg.wb_g << "\n"
            << "wb_hw_b=" << cfg.wb_b << "\n"
            << "zoom=" << cfg.zoom << "\n"
            << "pan_x=" << cfg.pan_x << "\n"
            << "pan_y=" << cfg.pan_y << "\n"
            << "exp_range=" << cfg.exp_range << "\n"
            << "roi_x=" << cfg.roi_x << "\n"
            << "roi_y=" << cfg.roi_y << "\n"
            << "roi_w=" << cfg.roi_w << "\n"
            << "roi_h=" << cfg.roi_h << "\n"
            << "roi_active=" << (cfg.roi_active ? 1 : 0) << "\n"
            << "meteor_auto_enabled=" << (cfg.meteor_auto_enabled ? 1 : 0) << "\n"
            << "meteor_dry_run=" << (cfg.meteor_dry_run ? 1 : 0) << "\n"
            << "meteor_grid_step=" << cfg.meteor_grid_step << "\n"
            << "meteor_min_cells=" << cfg.meteor_min_cells << "\n"
            << "meteor_min_cluster_cells=" << cfg.meteor_min_cluster_cells << "\n"
            << "meteor_diff_sigma=" << cfg.meteor_diff_sigma << "\n"
            << "meteor_min_diff_norm=" << cfg.meteor_min_diff_norm << "\n"
            << "meteor_min_bg_norm=" << cfg.meteor_min_bg_norm << "\n"
            << "meteor_hold_frames=" << cfg.meteor_hold_frames << "\n"
            << "meteor_pre_roll_frames=" << cfg.meteor_pre_roll_frames << "\n"
            << "meteor_post_roll_s=" << cfg.meteor_post_roll_s << "\n"
            << "meteor_max_duration_s=" << cfg.meteor_max_duration_s << "\n"
            << "meteor_cooldown_s=" << cfg.meteor_cooldown_s << "\n";
    }
    std::error_code ec;
    platform::replace_file(tmp_path, cfg_path, ec);
    if (ec) {
        fs::remove(tmp_path, ec);
        return false;
    }
    return true;
}

// ============================================================================
// FITS and SER writers
// ============================================================================

struct FitsMeta {
    double focal_mm = 0.0;
    double pixel_size_um = 0.0;
    bool is_color = false;
    CameraBayerPattern bayer = CAM_BAYER_RG;
    bool has_set_temp = false;
    bool has_gain = false;
    long set_temp = 0;
    bool has_offset = false, has_temp = false, has_wb_r = false, has_wb_b = false;
    long offset = 0, wb_r = 0, wb_b = 0;
    double temp_c = 0.0;
    int roi_x = 0, roi_y = 0;  // ROI origin on the sensor
};

static void fits_write_card(std::vector<char>& hdr, const char* key, const std::string& val_str,
                            bool is_str, const char* comment) {
    char card[81];
    std::memset(card, ' ', 80);
    card[80] = '\0';

    size_t klen = std::min<size_t>(8, std::strlen(key));
    std::memcpy(card, key, klen);
    if (std::strlen(key) > 0 && std::strcmp(key, "END") != 0) {
        card[8] = '=';
        card[9] = ' ';
        size_t comment_pos = 31;
        if (is_str) {
            card[10] = '\'';
            size_t vlen = std::min<size_t>(68, val_str.size());
            std::memcpy(card + 11, val_str.data(), vlen);
            card[11 + vlen] = '\'';
            comment_pos = std::max<size_t>(31, 13 + vlen);
        } else {
            size_t start = (val_str.size() < 20) ? (30 - val_str.size()) : 10;
            size_t vlen = std::min<size_t>(20, val_str.size());
            std::memcpy(card + start, val_str.data(), vlen);
        }
        if (comment && *comment && comment_pos + 2 < 80) {
            card[comment_pos] = '/';
            size_t clen = std::min<size_t>(78 - comment_pos, std::strlen(comment));
            std::memcpy(card + comment_pos + 2, comment, clen);
        }
    }
    hdr.insert(hdr.end(), card, card + 80);
}

// "YYYY-MM-DDTHH:MM:SS.mmm", UTC or local time.
static std::string fits_date(int64_t filetime_100ns, bool utc) {
    using namespace std::chrono;
    const auto tp = filetime_100ns_to_unix(filetime_100ns);
    const std::time_t tt = system_clock::to_time_t(floor<seconds>(tp));
    const int ms = (int)(duration_cast<milliseconds>(tp.time_since_epoch()).count() % 1000);
    const std::tm tm = utc ? platform::utc_time(tt) : platform::local_time(tt);
    char date[32], out[48];
    std::strftime(date, sizeof(date), "%Y-%m-%dT%H:%M:%S", &tm);
    std::snprintf(out, sizeof(out), "%s.%03d", date, ms);
    return out;
}

static bool write_fits_file(const fs::path& path, const uint8_t* raw, int W, int H,
                            int img_type, long exposure_us, long gain,
                            const std::string& camera_name, const FitsMeta& meta,
                            int64_t frame_ts) {
    const int bits = type_bits(img_type);
    const int bitpix = (bits <= 8) ? 8 : 16;

    std::vector<char> hdr;
    hdr.reserve(2880);
    fits_write_card(hdr, "SIMPLE", "T", false, "standard FITS");
    fits_write_card(hdr, "BITPIX", std::to_string(bitpix), false, "bits per pixel");
    fits_write_card(hdr, "NAXIS", "2", false, "number of axes");
    fits_write_card(hdr, "NAXIS1", std::to_string(W), false, "width");
    fits_write_card(hdr, "NAXIS2", std::to_string(H), false, "height");
    fits_write_card(hdr, "BZERO", (bitpix == 16) ? "32768" : "0", false, "unsigned offset");
    fits_write_card(hdr, "BSCALE", "1", false, "scale");
    if (frame_ts > 0) {
        // The frame is timestamped on arrival; the exposure began about EXPTIME earlier.
        const int64_t start = frame_ts - (int64_t)exposure_us * 10;
        fits_write_card(hdr, "DATE-OBS", fits_date(start, true), true, "UTC, exposure start");
        fits_write_card(hdr, "DATE-LOC", fits_date(start, false), true, "local, exposure start");
    }
    fits_write_card(hdr, "EXPTIME", std::to_string(exposure_us / 1e6), false, "exposure in seconds");
    if (meta.has_gain) fits_write_card(hdr, "GAIN", std::to_string(gain), false, "camera gain");
    if (meta.focal_mm > 0.0) {
        char fbuf[32];
        std::snprintf(fbuf, sizeof(fbuf), "%.3f", meta.focal_mm);
        fits_write_card(hdr, "FOCALLEN", fbuf, false, "focal length in mm");
    }
    if (meta.pixel_size_um > 0.0) {
        char pbuf[32];
        std::snprintf(pbuf, sizeof(pbuf), "%.3f", meta.pixel_size_um);
        fits_write_card(hdr, "XPIXSZ", pbuf, false, "pixel size X in um");
        fits_write_card(hdr, "YPIXSZ", pbuf, false, "pixel size Y in um");
    }
    if (meta.is_color) {
        fits_write_card(hdr, "BAYERPAT", bayer_pattern_str(meta.bayer), true, "Bayer sensor pattern");
    }
    if (meta.has_offset) {
        fits_write_card(hdr, "OFFSET", std::to_string(meta.offset), false, "camera black level");
    }
    if (meta.has_temp) {
        char tbuf[32];
        std::snprintf(tbuf, sizeof(tbuf), "%.1f", meta.temp_c);
        fits_write_card(hdr, "CCD-TEMP", tbuf, false, "sensor temperature, C");
    }
    if (meta.has_set_temp) {
        fits_write_card(hdr, "SET-TEMP", std::to_string(meta.set_temp), false, "cooler target, C");
    }
    fits_write_card(hdr, "XBINNING", "1", false, "binning X");
    fits_write_card(hdr, "YBINNING", "1", false, "binning Y");
    fits_write_card(hdr, "XORGSUBF", std::to_string(meta.roi_x), false, "ROI origin X on sensor");
    fits_write_card(hdr, "YORGSUBF", std::to_string(meta.roi_y), false, "ROI origin Y on sensor");
    if (meta.has_wb_r) {
        fits_write_card(hdr, "WB_R", std::to_string(meta.wb_r), false, "camera WB red, SDK units");
    }
    if (meta.has_wb_b) {
        fits_write_card(hdr, "WB_B", std::to_string(meta.wb_b), false, "camera WB blue, SDK units");
    }
    fits_write_card(hdr, "SWCREATE", "FastCatch " FASTCATCH_VERSION, true, "software");
    fits_write_card(hdr, "INSTRUME", camera_name.substr(0, 68), true, "camera model");
    fits_write_card(hdr, "END", "", false, "");

    while (hdr.size() % 2880 != 0) {
        hdr.insert(hdr.end(), 80, ' ');
    }

    std::ofstream out(path, std::ios::binary);
    if (!out) return false;
    out.write(hdr.data(), (std::streamsize)hdr.size());

    const size_t npix = (size_t)W * H;
    if (bitpix == 8) {
        out.write((const char*)raw, (std::streamsize)npix);
    } else {
        std::vector<uint8_t> be(npix * 2);
        const uint16_t* src = (const uint16_t*)raw;
        for (size_t i = 0; i < npix; ++i) {
            uint16_t us = (uint16_t)((int16_t)((int32_t)src[i] - 32768));
            be[2 * i]     = (uint8_t)((us >> 8) & 0xFF);
            be[2 * i + 1] = (uint8_t)(us & 0xFF);
        }
        out.write((const char*)be.data(), (std::streamsize)be.size());
    }

    size_t total_data_bytes = (bitpix == 8) ? npix : (npix * 2);
    size_t pad = (2880 - (total_data_bytes % 2880)) % 2880;
    if (pad > 0) {
        std::vector<char> zeros(pad, 0);
        out.write(zeros.data(), (std::streamsize)pad);
    }
    return (bool)out;
}

class SerWriter {
public:
    bool open(const fs::path& path, int W, int H, int bits, bool color,
              CameraBayerPattern bayer, const std::string& instrument) {
        close();
        out_.open(path, std::ios::binary | std::ios::trunc);
        if (!out_) return false;
        path_ = path;
        frames_ = 0;
        timestamps_.clear();
        W_ = W; H_ = H; bits_ = bits; color_ = color;

        const bool force_mono = (std::getenv("FASTCATCH_SER_MONO") != nullptr);
        int32_t color_id = 0;
        if (color && !force_mono) {
            switch (bayer) {
                case CAM_BAYER_RG: color_id = 8;  break;
                case CAM_BAYER_GR: color_id = 9;  break;
                case CAM_BAYER_GB: color_id = 10; break;
                case CAM_BAYER_BG: color_id = 11; break;
                default:           color_id = 8;  break;
            }
        }

        char hdr[178];
        std::memset(hdr, 0, sizeof(hdr));
        std::memcpy(hdr + 0, "LUCAM-RECORDER", 14);
        auto write_i32_le = [&](int off, int32_t v) {
            uint32_t u = (uint32_t)v;
            hdr[off + 0] = (char)(u & 0xFF);
            hdr[off + 1] = (char)((u >> 8) & 0xFF);
            hdr[off + 2] = (char)((u >> 16) & 0xFF);
            hdr[off + 3] = (char)((u >> 24) & 0xFF);
        };
        write_i32_le(14, 0);
        write_i32_le(18, color_id);
        write_i32_le(22, 0);  // 0 = little-endian data, as capture programs actually read it
        write_i32_le(26, W);
        write_i32_le(30, H);
        write_i32_le(34, bits);
        write_i32_le(38, 0);

        const auto now = std::chrono::system_clock::now();
        const std::time_t tt = std::chrono::system_clock::to_time_t(now);
        const int64_t utc = unix_to_filetime_100ns(now) + SER_EPOCH_SHIFT_100NS;
        const int64_t local = utc + (int64_t)platform::utc_offset_seconds(tt) * 10000000LL;
        for (int i = 0; i < 8; ++i) {
            hdr[162 + i] = (char)(((uint64_t)local >> (i * 8)) & 0xFF);
            hdr[170 + i] = (char)(((uint64_t)utc >> (i * 8)) & 0xFF);
        }

        std::string inst = instrument.substr(0, 40);
        std::memcpy(hdr + 82, inst.data(), inst.size());
        out_.write(hdr, sizeof(hdr));
        return (bool)out_;
    }

    bool write_frame(const uint8_t* raw, int cur_type, int64_t ts_filetime_100ns = 0) {
        if (!out_ || !out_.is_open()) return false;
        const size_t npix = (size_t)W_ * H_;

        if (bits_ <= 8) {
            if (cur_type == CAM_FMT_RAW8) {
                out_.write((const char*)raw, (std::streamsize)npix);
            } else {
                const uint16_t* s = (const uint16_t*)raw;
                int shift = std::max(0, type_bits(cur_type) - 8);
                tmp8_.resize(npix);
                for (size_t i = 0; i < npix; ++i) {
                    tmp8_[i] = (uint8_t)std::min<int>(255, s[i] >> shift);
                }
                out_.write((const char*)tmp8_.data(), (std::streamsize)npix);
            }
        } else {
            if (cur_type == CAM_FMT_RAW8) {
                tmp16_.resize(npix);
                for (size_t i = 0; i < npix; ++i) tmp16_[i] = (uint16_t)raw[i];
                out_.write((const char*)tmp16_.data(), (std::streamsize)(npix * 2));
            } else {
                out_.write((const char*)raw, (std::streamsize)(npix * 2));
            }
        }
        if (!out_) return false;

        int64_t ts = (ts_filetime_100ns > 0)
            ? ts_filetime_100ns
            : unix_to_filetime_100ns(std::chrono::system_clock::now());
        ts += SER_EPOCH_SHIFT_100NS;
        if (!timestamps_.empty() && ts < timestamps_.back()) {
            ts = timestamps_.back();
        }
        timestamps_.push_back(ts);
        frames_++;
        return true;
    }

    bool is_open() const { return out_.is_open(); }

    void close() {
        if (out_.is_open()) {
            out_.clear();

            if (frames_ > 0 && !timestamps_.empty()) {
                out_.seekp(0, std::ios::end);
                int64_t prev = 0;
                for (int i = 0; i < frames_ && i < (int)timestamps_.size(); ++i) {
                    int64_t ts = timestamps_[i];
                    if (ts < prev) ts = prev;
                    prev = ts;
                    uint64_t u = (uint64_t)ts;
                    char tb[8];
                    for (int b = 0; b < 8; ++b) tb[b] = (char)((u >> (b * 8)) & 0xFF);
                    out_.write(tb, 8);
                }
            }

            out_.clear();
            out_.seekp(38, std::ios::beg);
            uint32_t fc = (uint32_t)std::max(0, frames_);
            char b[4] = {
                (char)(fc & 0xFF),
                (char)((fc >> 8) & 0xFF),
                (char)((fc >> 16) & 0xFF),
                (char)((fc >> 24) & 0xFF)
            };
            out_.write(b, 4);
            out_.flush();
            out_.close();
        }
    }

    ~SerWriter() { close(); }

private:
    // Distance between 0001-01-01 (SER) and 1601-01-01 (FILETIME).
    static constexpr int64_t SER_EPOCH_SHIFT_100NS = 504911232000000000LL;

    std::ofstream out_;
    fs::path path_;
    std::vector<uint8_t> tmp8_;
    std::vector<uint16_t> tmp16_;
    std::vector<int64_t> timestamps_;
    int W_ = 0, H_ = 0, bits_ = 8, frames_ = 0;
    bool color_ = false;
};

// ============================================================================
// Shared state, Meteor auto-recording helpers, and async writer
// ============================================================================

struct AutoRecState {
    bool is_auto = false;
    bool had_active = false;
    std::chrono::steady_clock::time_point started_tp{};
    std::chrono::steady_clock::time_point last_active_tp{};
    std::chrono::steady_clock::time_point cooldown_until_tp{};
    double post_roll_s = 2.0;
    double max_duration_s = 25.0;
    double cooldown_s = 1.0;

    void arm(std::chrono::steady_clock::time_point now) {
        is_auto = true;
        had_active = true;
        started_tp = now;
        last_active_tp = now;
    }

    void reset() {
        is_auto = false;
        had_active = false;
    }
};

struct WriteJob {
    int kind = 0;
    uint64_t rec_gen = 0;
    int fmt = REC_FITS;
    int img_type = CAM_FMT_RAW16;
    int W = 0, H = 0;
    long exp_us = 0;
    long gain = 0;
    int64_t ts_filetime_100ns = 0;
    bool is_color = false;
    CameraBayerPattern bayer = CAM_BAYER_RG;
    FitsMeta meta{};
    std::string model_name;
    int avi_codec = AVI_RAW;
    std::vector<uint8_t> tone_lut;
    fs::path dir_path;
    std::string base_name;
    std::vector<uint8_t> data;
};

struct RawStretchParams {
    bool valid = false;
    double lo = 0.0;
    double hi = 255.0;
    double m  = 0.5;
    bool use_mtf = false;
};

static uint8_t eval_raw_stretch_u8(double v, const RawStretchParams& p) {
    if (p.hi <= p.lo) return 0;
    double t = (v - p.lo) / (p.hi - p.lo);
    if (t <= 0.0) return 0;
    if (t >= 1.0) return 255;
    if (!p.use_mtf) {
        return (uint8_t)std::clamp(t * 255.0, 0.0, 255.0);
    }
    double denom = (p.m + 2.0 * t - 1.0);
    if (std::abs(denom) < 1e-12) return 0;
    double y = ((p.m - 1.0) * t) / denom;
    return (uint8_t)std::clamp(y * 255.0, 0.0, 255.0);
}

// 8-bit tone curve equal to the preview: stretch if given, plain shift otherwise.
static std::vector<uint8_t> make_tone_lut(int img_type, const RawStretchParams& p, int params_type) {
    const int bits = type_bits(img_type);
    const bool stretch = p.valid && params_type == img_type;
    std::vector<uint8_t> lut(bits > 8 ? 65536 : 256);
    for (size_t v = 0; v < lut.size(); ++v) {
        lut[v] = stretch ? eval_raw_stretch_u8((double)v, p)
                         : (uint8_t)std::min<size_t>(255, v >> (bits - 8));
    }
    return lut;
}

static int64_t steady_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

// Running average of the pixel under the mouse (sensor coordinates).
struct PixelProbe {
    std::mutex m;
    int x = -1, y = -1;
    uint64_t sum = 0;
    uint64_t count = 0;

    void push_locked(uint32_t value) {
        sum += value;
        ++count;
    }
    void clear_locked() { sum = 0; count = 0; }
};

struct Shared {
    PixelProbe probe;
    std::atomic<int> avi_codec{AVI_RAW};
    std::mutex tone_m;                 // preview stretch, used for AVI
    RawStretchParams tone_params{};    // valid == false -> linear
    int tone_type = -1;

    std::atomic<long> gain{100};
    std::atomic<long> offset{0};
    std::atomic<long> exposure_us{30000};
    std::atomic<int64_t> exp_start_ms{0};  // start of the running exposure (approx.), 0 = none
    std::atomic<int>  want_type{CAM_FMT_RAW16};
    std::atomic<bool> quit{false};
    std::atomic<uint64_t> captured{0};
    std::atomic<uint64_t> timeouts{0};
    std::atomic<int>      last_err{0};

    std::atomic<bool> auto_wb{false};
    std::atomic<bool> cooler_on{false};     // always off at start
    std::atomic<bool> dew_on{false};
    std::atomic<long> target_temp{0};
    std::atomic<double> sensor_temp{0.0};
    std::atomic<bool> sensor_temp_ok{false};
    std::atomic<long> cooler_power{-1};     // percent, -1 = unknown
    std::atomic<long> usb_bw{0};
    std::atomic<long> usb_speed{0};
    std::atomic<long> wb_r{0};              // hardware units
    std::atomic<long> wb_g{0};
    std::atomic<long> wb_b{0};
    std::atomic<uint64_t> wb_ver{0};
    std::atomic<uint64_t> wb_applied_ver{0};
    std::atomic<uint64_t> wb_applied_seq{0};  // frame counter at the moment of apply

    std::atomic<uint64_t> roi_ver{0};
    std::atomic<int> roi_drop_frames{0};

    std::atomic<bool> rec_active{false};
    std::atomic<bool> rec_stop_req{false};
    std::atomic<uint64_t> rec_gen{0};
    std::atomic<int>  rec_format{REC_FITS};
    std::atomic<int>  stop_mode{STOP_FRAMES};
    std::atomic<long> target_frames{100};
    std::atomic<double> target_seconds{10.0};
    std::atomic<long> rec_saved{0};
    std::atomic<long> rec_dropped{0};
    std::atomic<long> rec_est_dropped{0};
    std::atomic<size_t> writer_queue_len{0};
    std::atomic<size_t> writer_queue_cap{16};
    std::atomic<double> rec_elapsed_s{0.0};
    std::atomic<double> free_space_gb{-1.0};

    std::atomic<bool> meteor_auto_enabled{false};
    std::atomic<bool> meteor_dry_run{false};
    std::atomic<bool> meteor_active_detect{false};
    std::atomic<bool> meteor_auto_rec_active{false};
    std::atomic<int>  meteor_active_cells{0};
    std::atomic<uint64_t> meteor_worker_dropped{0};
    std::atomic<uint64_t> meteor_events{0};
    std::atomic<double> meteor_last_score{0.0};
    std::atomic<double> meteor_post_roll_left_s{0.0};
    std::atomic<uint64_t> meteor_cfg_ver{0};
    std::atomic<uint64_t> meteor_reset_ver{0};
    std::atomic<bool> meteor_fpack_fallback_fits{false};

    std::mutex cfg_m;
    std::string out_dir = "./camera-images";
    std::string file_prefix;
    std::string status_msg = "Ready";
    double focal_mm = 1200.0;
    double pixel_size_um = 2.9;
    RoiRect active_roi{};

    MeteorDetectorConfig meteor_det_cfg{};
    size_t meteor_pre_roll_frames = 12;
    double meteor_post_roll_s = 2.0;
    double meteor_max_duration_s = 25.0;
    double meteor_cooldown_s = 1.0;

    std::mutex m;
    std::vector<uint8_t> frame;
    int      frame_type = CAM_FMT_RAW16;
    int      frame_w = 0;
    int      frame_h = 0;
    RoiRect  frame_roi{};
    uint64_t seq = 0;

    std::mutex wq_m;
    std::condition_variable wq_cv;
    std::deque<WriteJob> wq;
    bool writer_stop = false;
};

static bool ensure_dir_ready(const fs::path& dir_path, Shared& S) {
    std::error_code ec;
    if (fs::exists(dir_path, ec)) {
        if (fs::is_directory(dir_path, ec)) return true;
        std::lock_guard<std::mutex> lk(S.cfg_m);
        S.status_msg = "Save Dir is not a directory";
        return false;
    }
    fs::create_directories(dir_path, ec);
    if (ec) {
        std::fprintf(stderr, "mkdir failed for %s: %s\n", dir_path.string().c_str(), ec.message().c_str());
        std::lock_guard<std::mutex> lk(S.cfg_m);
        S.status_msg = "mkdir err: " + ec.message().substr(0, 20);
        return false;
    }
    return true;
}

static void writer_loop(Shared& S) {
    SerWriter ser;
    AviWriter avi;
    bool ser_ok = false;
    uint64_t ser_gen = 0;
    int fpack_consecutive_fails = 0;

    while (true) {
        WriteJob job;
        {
            std::unique_lock<std::mutex> lk(S.wq_m);
            S.wq_cv.wait(lk, [&] { return S.writer_stop || !S.wq.empty(); });
            if (S.writer_stop && S.wq.empty()) break;
            job = std::move(S.wq.front());
            S.wq.pop_front();
            S.writer_queue_len.store(S.wq.size());
        }

        if (job.kind == 0) {
            if (ser.is_open()) ser.close();
            avi.close();
            ser_ok = false;
            ser_gen = job.rec_gen;

            if (!ensure_dir_ready(job.dir_path, S)) {
                if (job.rec_gen == S.rec_gen.load()) S.rec_dropped.fetch_add(1);
                continue;
            }
            const bool is_avi = (job.fmt == REC_AVI);
            const std::string name = job.base_name + (is_avi ? ".avi" : ".ser");
            if (is_avi) {
                ser_ok = avi.open(job.dir_path, job.base_name, job.W, job.H, job.is_color, job.bayer,
                                  job.avi_codec, std::move(job.tone_lut));
            } else {
                int bits = (job.img_type == CAM_FMT_RAW8) ? 8 : 16;
                ser_ok = ser.open(job.dir_path / name, job.W, job.H, bits, job.is_color, job.bayer, job.model_name);
            }
            std::lock_guard<std::mutex> lk(S.cfg_m);
            S.status_msg = ser_ok ? ("Rec: " + name) : "Video open error!";
            if (!ser_ok && job.rec_gen == S.rec_gen.load()) {
                S.rec_dropped.fetch_add(1);
            }
            continue;
        }

        if (job.kind == 2) {
            if (job.rec_gen == ser_gen) {
                if (ser.is_open()) ser.close();
                avi.close();
                ser_ok = false;
            }
            continue;
        }

        bool ok = false;
        if (job.fmt == REC_SER) {
            ok = ser_ok && (job.rec_gen == ser_gen) &&
                 ser.write_frame(job.data.data(), job.img_type, job.ts_filetime_100ns);
        } else if (job.fmt == REC_AVI) {
            ok = ser_ok && (job.rec_gen == ser_gen) &&
                 avi.write_frame(job.data.data(), type_bits(job.img_type),
                                 job.ts_filetime_100ns, job.exp_us);
        } else if (ensure_dir_ready(job.dir_path, S)) {
            int eff_fmt = job.fmt;
            if (eff_fmt == REC_FIT_FZ && S.meteor_fpack_fallback_fits.load(std::memory_order_acquire)) {
                eff_fmt = REC_FITS;
            }
            if (eff_fmt == REC_FITS) {
                fs::path full = job.dir_path / (job.base_name + ".fits");
                ok = write_fits_file(full, job.data.data(), job.W, job.H,
                                     job.img_type, job.exp_us, job.gain, job.model_name, job.meta, job.ts_filetime_100ns);
            } else if (eff_fmt == REC_FIT_FZ) {
                fs::path tmp_fits = job.dir_path / (job.base_name + ".fits");
                fs::path tmp_fz   = job.dir_path / (job.base_name + ".fits.fz");
                fs::path out_fz   = job.dir_path / (job.base_name + ".fit.fz");
                if (write_fits_file(tmp_fits, job.data.data(), job.W, job.H,
                                    job.img_type, job.exp_us, job.gain, job.model_name, job.meta, job.ts_filetime_100ns)) {
                    int rc = platform::run_fpack(tmp_fits);
                    std::error_code ec;
                    if (rc == 0 && fs::exists(tmp_fz, ec)) {
                        fs::remove(out_fz, ec);
                        platform::replace_file(tmp_fz, out_fz, ec);
                        ok = !ec;
                        if (ok) fpack_consecutive_fails = 0;
                    } else {
                        ++fpack_consecutive_fails;
                        std::fprintf(stderr, "fpack failed rc=%d (streak=%d) for %s\n",
                                     rc, fpack_consecutive_fails, tmp_fits.string().c_str());
                        fs::remove(tmp_fz, ec);
                        ok = fs::exists(tmp_fits, ec);
                        std::lock_guard<std::mutex> lk(S.cfg_m);
                        if (fpack_consecutive_fails >= 3) {
                            S.meteor_fpack_fallback_fits.store(true, std::memory_order_release);
                            S.status_msg = "fpack guard -> FITS";
                        } else {
                            S.status_msg = "fpack fallback FITS (rc=" + std::to_string(rc) + ")";
                        }
                    }
                }
            }
        }

        if (job.rec_gen == S.rec_gen.load()) {
            if (ok) {
                S.rec_saved.fetch_add(1);
            } else {
                S.rec_dropped.fetch_add(1);
            }
        }
    }

    if (ser.is_open()) ser.close();
    avi.close();
}

static uint32_t read_pixel_raw(const std::vector<uint8_t>& raw, int type, int W, int H, int sx, int sy);

static void capture_loop(ICameraBackend* cam, const CameraDeviceInfo& dev, Shared& S) {
    const int MAX_W = dev.width, MAX_H = dev.height;
    const size_t max_bytes = (size_t)MAX_W * MAX_H * 2;
    std::vector<uint8_t> buf(max_bytes);

    long cur_gain = -1, cur_offset = -1, cur_exp = -1;
    long cur_usb_bw = -1, cur_usb_speed = -1;
    int cur_cooler = -1, cur_dew = -1;  // -1: not yet sent to the camera
    long cur_target = std::numeric_limits<long>::min();
    int  cur_type = -1;
    uint64_t cur_roi_ver = 0;
    uint64_t cur_wb_ver = 0;
    RoiRect cur_roi{};
    int cur_w = MAX_W, cur_h = MAX_H;
    bool running = false;
    bool gain_err_logged = false;
    bool offset_err_logged = false;

    bool rec_was_active = false;
    bool ser_session_open = false;
    uint64_t cur_rec_gen = 0;
    long rec_enqueued = 0;

    auto rec_start_tp = std::chrono::steady_clock::now();
    long drop_base = -1;  // SDK drop counter at recording start
    auto last_drop_tp = std::chrono::steady_clock::now();
    auto update_skip = [&]() {
        const long n = cam->get_dropped_frames();
        if (n < 0) return;
        if (drop_base < 0 || n < drop_base) drop_base = n;
        S.rec_est_dropped.store(n - drop_base);
    };
    auto last_space_tp = std::chrono::steady_clock::now();
    bool space_checked_on_start = false;
    bool space_checked_on_cam_start = false;

    MeteorDetectorConfig cur_det_cfg{};
    size_t cur_pre_roll_frames = 12;
    {
        std::lock_guard<std::mutex> lk(S.cfg_m);
        cur_det_cfg = S.meteor_det_cfg;
        cur_pre_roll_frames = S.meteor_pre_roll_frames;
    }
    MeteorWorker meteor_worker(cur_det_cfg);
    PreRollRing pre_roll(PreRollConfig{cur_pre_roll_frames, 256ULL * 1024ULL * 1024ULL});
    AutoRecState auto_rec{};
    {
        std::lock_guard<std::mutex> lk(S.cfg_m);
        auto_rec.post_roll_s = S.meteor_post_roll_s;
        auto_rec.max_duration_s = S.meteor_max_duration_s;
        auto_rec.cooldown_s = S.meteor_cooldown_s;
    }
    uint64_t cur_meteor_cfg_ver = S.meteor_cfg_ver.load(std::memory_order_acquire);
    uint64_t cur_meteor_reset_ver = S.meteor_reset_ver.load(std::memory_order_acquire);
    bool meteor_worker_started = false;
    bool meteor_active_state = false;
    bool meteor_triggered_edge = false;
    int meteor_warmup_left = 15;

    FitsMeta meta;
    meta.is_color = dev.is_color;
    meta.bayer = dev.bayer;

    double temp_c = 0.0;
    bool temp_ok = false;
    auto last_temp_tp = std::chrono::steady_clock::time_point{};  // read on first pass

    // Camera state written to FITS headers; called right before a job is filled.
    auto fill_camera_meta = [&]() {
        meta.has_offset = dev.offset_caps.ok;
        meta.offset = cur_offset;
        meta.has_gain = dev.gain_caps.ok;
        meta.has_temp = temp_ok;
        meta.has_set_temp = dev.has_cooler && S.cooler_on.load();
        meta.set_temp = S.target_temp.load();
        meta.temp_c = temp_c;
        meta.has_wb_r = dev.is_color && dev.wb_r_caps.ok;
        meta.has_wb_b = dev.is_color && dev.wb_b_caps.ok;
        meta.wb_r = S.wb_r.load();
        meta.wb_b = S.wb_b.load();
        meta.roi_x = cur_roi.active ? cur_roi.x : 0;
        meta.roi_y = cur_roi.active ? cur_roi.y : 0;
    };

    auto refresh_free_space = [&](const std::chrono::steady_clock::time_point& tp) {
        std::string dir_str;
        {
            std::lock_guard<std::mutex> lk(S.cfg_m);
            dir_str = S.out_dir;
        }
        S.free_space_gb.store(query_free_space_gb(dir_str));
        last_space_tp = tp;
    };

    auto push_writer_job = [&](WriteJob&& job, bool allow_evict_old = false) -> bool {
        size_t cap = std::max<size_t>(1, S.writer_queue_cap.load());
        std::lock_guard<std::mutex> lk(S.wq_m);
        if (job.kind == 1 && S.wq.size() >= cap) {
            if (allow_evict_old && job.kind == 1 && !is_stream_format(job.fmt)) {
                for (auto it = S.wq.begin(); it != S.wq.end(); ++it) {
                    if (it->kind == 1 && it->rec_gen == job.rec_gen) {
                        S.wq.erase(it);
                        S.rec_dropped.fetch_add(1);
                        break;
                    }
                }
            }
            if (S.wq.size() >= cap) {
                return false;
            }
        }
        S.wq.push_back(std::move(job));
        S.writer_queue_len.store(S.wq.size());
        S.wq_cv.notify_one();
        return true;
    };

    // File name from the frame's own timestamp; a suffix keeps names unique
    // when several frames fall into the same millisecond.
    std::string last_base;
    int same_base_n = 0;
    auto frame_name = [&](const std::string& prefix, int64_t ts) {
        std::string base = make_base_filename(dev.model_name, dev.serial_number, prefix,
                                              filetime_100ns_to_unix(ts));
        if (base == last_base) return base + "-" + std::to_string(++same_base_n);
        last_base = base;
        same_base_n = 0;
        return base;
    };

    // The AVI tone curve is taken once, at the start, to keep brightness steady.
    auto fill_avi_job = [&](WriteJob& j) {
        if (j.fmt != REC_AVI) return;
        j.avi_codec = S.avi_codec.load();
        RawStretchParams p;
        int type = -1;
        {
            std::lock_guard<std::mutex> lk(S.tone_m);
            p = S.tone_params;
            type = S.tone_type;
        }
        j.tone_lut = make_tone_lut(j.img_type, p, type);
    };

    auto stop_recording = [&](const char* reason) {
        long queued_snap = rec_enqueued;
        if (rec_was_active) update_skip();
        if (ser_session_open) {
            WriteJob j;
            j.kind = 2;
            j.rec_gen = cur_rec_gen;
            std::lock_guard<std::mutex> lk(S.wq_m);
            S.wq.push_back(std::move(j));
            S.writer_queue_len.store(S.wq.size());
            S.wq_cv.notify_one();
            ser_session_open = false;
        }
        S.rec_active.store(false);
        S.rec_stop_req.store(false);
        S.meteor_auto_rec_active.store(false);
        S.meteor_post_roll_left_s.store(0.0);
        auto_rec.reset();
        rec_was_active = false;
        rec_enqueued = 0;
        space_checked_on_start = false;
        last_space_tp = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lk(S.cfg_m);
        S.status_msg = std::string("Rec stopped (") + reason + "): Q=" + std::to_string(queued_snap)
                       + " D=" + std::to_string(S.rec_dropped.load());
    };

    while (!S.quit.load(std::memory_order_relaxed)) {
        if (S.rec_stop_req.load()) {
            stop_recording("manual");
        }

        uint64_t m_ver = S.meteor_cfg_ver.load(std::memory_order_acquire);
        if (m_ver != cur_meteor_cfg_ver) {
            MeteorDetectorConfig next_cfg{};
            size_t next_pre = 12;
            {
                std::lock_guard<std::mutex> lk(S.cfg_m);
                next_cfg = S.meteor_det_cfg;
                next_pre = S.meteor_pre_roll_frames;
                auto_rec.post_roll_s = S.meteor_post_roll_s;
                auto_rec.max_duration_s = S.meteor_max_duration_s;
                auto_rec.cooldown_s = S.meteor_cooldown_s;
            }
            meteor_worker.set_config(next_cfg);
            pre_roll.set_config(PreRollConfig{next_pre, 256ULL * 1024ULL * 1024ULL});
            cur_meteor_cfg_ver = m_ver;
        }

        uint64_t m_rst = S.meteor_reset_ver.load(std::memory_order_acquire);
        if (m_rst != cur_meteor_reset_ver) {
            meteor_worker.request_reset();
            pre_roll.clear();
            auto_rec.reset();
            meteor_active_state = false;
            meteor_triggered_edge = false;
            meteor_warmup_left = 15;
            S.meteor_active_detect.store(false);
            S.meteor_post_roll_left_s.store(0.0);
            S.meteor_fpack_fallback_fits.store(false, std::memory_order_release);
            cur_meteor_reset_ver = m_rst;
        }

        bool want_meteor = S.meteor_auto_enabled.load(std::memory_order_acquire);
        if (want_meteor && !meteor_worker_started) {
            meteor_worker.start();
            meteor_worker_started = true;
            meteor_warmup_left = 15;
        } else if (!want_meteor && meteor_worker_started) {
            if (auto_rec.is_auto && S.rec_active.load()) {
                stop_recording("meteor off");
                pre_roll.clear();
            }
            meteor_worker.stop();
            meteor_worker_started = false;
            meteor_active_state = false;
            meteor_triggered_edge = false;
            pre_roll.clear();
            S.meteor_active_detect.store(false);
            S.meteor_auto_rec_active.store(false);
            S.meteor_post_roll_left_s.store(0.0);
        }

        if (S.meteor_dry_run.load(std::memory_order_acquire) && auto_rec.is_auto && S.rec_active.load()) {
            stop_recording("dry run");
            pre_roll.clear();
        }

        int wt = S.want_type.load(std::memory_order_relaxed);
        uint64_t rv = S.roi_ver.load(std::memory_order_relaxed);
        if (wt != cur_type || rv != cur_roi_ver) {
            if (rec_was_active) stop_recording(wt != cur_type ? "format changed" : "ROI changed");
            pre_roll.clear();
            auto_rec.reset();
            meteor_worker.request_reset();
            meteor_active_state = false;
            meteor_triggered_edge = false;
            meteor_warmup_left = 15;

            RoiRect next_roi{};
            {
                std::lock_guard<std::mutex> lk(S.cfg_m);
                next_roi = S.active_roi;
            }
            if (!cam->set_format_and_start(wt, next_roi)) {
                S.last_err.store(-2);
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }
            cur_type = wt;
            cur_wb_ver = 0;  // re-apply hardware WB after a stream restart
            cur_roi_ver = rv;
            S.exp_start_ms.store(steady_ms());
            cur_roi = next_roi;
            cur_w = (cur_roi.active && cur_roi.w > 0) ? cur_roi.w : MAX_W;
            cur_h = (cur_roi.active && cur_roi.h > 0) ? cur_roi.h : MAX_H;
            running = true;
            std::fill(buf.begin(), buf.end(), 0);
            { std::lock_guard<std::mutex> lk(S.probe.m); S.probe.clear_locked(); }
            {
                std::lock_guard<std::mutex> lk(S.m);
                std::fill(S.frame.begin(), S.frame.end(), 0);
                S.frame_w = cur_w;
                S.frame_h = cur_h;
                S.frame_type = cur_type;
                S.frame_roi = cur_roi;
            }
            size_t cap = compute_queue_capacity((size_t)cur_w * cur_h * type_bytes_per_pixel(cur_type));
            S.writer_queue_cap.store(cap);
            if (!space_checked_on_cam_start) {
                refresh_free_space(std::chrono::steady_clock::now());
                space_checked_on_cam_start = true;
            }
        }

        {
            const auto t = std::chrono::steady_clock::now();
            if (t - last_temp_tp >= std::chrono::seconds(2)) {
                last_temp_tp = t;
                temp_ok = cam->get_temperature(temp_c);
                S.sensor_temp.store(temp_c);
                S.sensor_temp_ok.store(temp_ok);
                long power = -1;
                if (!cam->get_cooler_power(power)) power = -1;
                S.cooler_power.store(power);
            }
        }

        long g = S.gain.load(), off = S.offset.load(), ex = S.exposure_us.load();
        if (ex != cur_exp || (dev.gain_caps.ok && g != cur_gain) || (dev.offset_caps.ok && off != cur_offset)) {
            std::lock_guard<std::mutex> lk(S.probe.m);
            S.probe.clear_locked();
        }
        if (ex != cur_exp) {
            int ec = 0;
            cam->set_exposure(ex, ec);
            S.exp_start_ms.store(steady_ms());
            cur_exp = ex;
            meteor_warmup_left = 15;
            meteor_triggered_edge = false;
        }
        if (dev.gain_caps.ok && g != cur_gain) {
            int ec = 0;
            if (cam->set_gain(g, ec)) {
                cur_gain = g;
                gain_err_logged = false;
                meteor_warmup_left = 15;
                meteor_triggered_edge = false;
            } else if (!gain_err_logged) {
                std::fprintf(stderr, "Set GAIN(%ld) error %d\n", g, ec);
                gain_err_logged = true;
            }
        }
        if (dev.offset_caps.ok && off != cur_offset) {
            int ec = 0;
            if (cam->set_offset(off, ec)) {
                cur_offset = off;
                offset_err_logged = false;
                meteor_warmup_left = 15;
                meteor_triggered_edge = false;
            } else if (!offset_err_logged) {
                std::fprintf(stderr, "Set OFFSET(%ld) error %d\n", off, ec);
                offset_err_logged = true;
            }
        }

        // Cooling and anti-dew heater. The target is sent before the cooler starts.
        if (dev.target_temp_caps.ok) {
            const long target = S.target_temp.load();
            if (target != cur_target) {
                if (!cam->set_target_temp(target)) std::fprintf(stderr, "Set target temperature failed\n");
                cur_target = target;
            }
        }
        if (dev.has_cooler) {
            const int on = S.cooler_on.load() ? 1 : 0;
            if (on != cur_cooler) {
                if (!cam->set_cooler(on != 0)) std::fprintf(stderr, "Set cooler failed\n");
                cur_cooler = on;
            }
        }
        if (dev.has_dew_heater) {
            const int on = S.dew_on.load() ? 1 : 0;
            if (on != cur_dew) {
                if (!cam->set_dew_heater(on != 0)) std::fprintf(stderr, "Set dew heater failed\n");
                cur_dew = on;
            }
        }

        // USB transfer settings. A rejected value is logged once per change.
        const long bw = S.usb_bw.load();
        if (dev.usb_bw_caps.ok && bw != cur_usb_bw) {
            if (!cam->set_usb_bandwidth(bw)) std::fprintf(stderr, "Set USB bandwidth %ld failed\n", bw);
            cur_usb_bw = bw;
        }
        const long spd = S.usb_speed.load();
        if (dev.usb_speed_caps.ok && spd != cur_usb_speed) {
            if (!cam->set_usb_speed(spd)) std::fprintf(stderr, "Set USB speed %ld failed\n", spd);
            cur_usb_speed = spd;
            meteor_warmup_left = 15;  // the speed mode may change pixel levels
            meteor_triggered_edge = false;
        }

        uint64_t wbv = S.wb_ver.load();
        if (wbv != cur_wb_ver) {
            if (dev.is_color && (dev.wb_r_caps.ok || dev.wb_g_caps.ok || dev.wb_b_caps.ok)) {
                int ec = 0;
                if (!cam->set_wb_channels(S.wb_r.load(), S.wb_g.load(), S.wb_b.load(), ec)) {
                    std::fprintf(stderr, "Set WB error %d\n", ec);
                }
                meteor_warmup_left = 15;
                meteor_triggered_edge = false;
            }
            cur_wb_ver = wbv;
            {
                std::lock_guard<std::mutex> lk(S.probe.m);
                S.probe.clear_locked();  // new gains, new average
            }
            S.wb_applied_seq.store(S.seq);
            S.wb_applied_ver.store(wbv);
        }

        bool want_rec = S.rec_active.load();
        if (want_rec && !rec_was_active) {
            std::string dir_str;
            std::string prefix_str;
            {
                std::lock_guard<std::mutex> lk(S.cfg_m);
                dir_str = S.out_dir;
                prefix_str = S.file_prefix;
                meta.focal_mm = S.focal_mm;
                meta.pixel_size_um = S.pixel_size_um;
                fill_camera_meta();
            }
            fs::path dir_path(dir_str.empty() ? "./camera-images" : dir_str);
            std::error_code ec;
            fs::create_directories(dir_path, ec);
            if (ec) {
                std::fprintf(stderr, "Failed to create dir %s: %s\n", dir_path.string().c_str(), ec.message().c_str());
            }

            size_t cap = compute_queue_capacity((size_t)cur_w * cur_h * type_bytes_per_pixel(cur_type));
            S.writer_queue_cap.store(cap);

            cur_rec_gen = S.rec_gen.load();
            if (cur_rec_gen == 0) {
                cur_rec_gen = S.rec_gen.fetch_add(1) + 1;
            }
            rec_enqueued = 0;

            S.rec_saved.store(0);
            S.rec_dropped.store(0);
            S.rec_est_dropped.store(0);
            S.rec_elapsed_s.store(0.0);
            rec_start_tp = std::chrono::steady_clock::now();
            drop_base = cam->get_dropped_frames();
            refresh_free_space(rec_start_tp);
            space_checked_on_start = true;
            rec_was_active = true;

            int fmt = S.rec_format.load();
            if (fmt == REC_FIT_FZ && !platform::has_fpack_tool()) {
                std::lock_guard<std::mutex> lk(S.cfg_m);
                S.status_msg = "fpack not found (libcfitsio-bin)";
                S.rec_active.store(false);
                rec_was_active = false;
                space_checked_on_start = false;
            } else if (is_stream_format(fmt)) {
                WriteJob j;
                j.kind = 0;
                j.rec_gen = cur_rec_gen;
                j.fmt = fmt;
                j.img_type = cur_type;
                j.W = cur_w; j.H = cur_h;
                j.is_color = dev.is_color;
                j.bayer = dev.bayer;
                j.model_name = dev.model_name;
                j.dir_path = dir_path;
                j.base_name = frame_name(prefix_str, unix_to_filetime_100ns(std::chrono::system_clock::now()));
                fill_avi_job(j);
                push_writer_job(std::move(j));
                ser_session_open = true;
            } else {
                std::lock_guard<std::mutex> lk(S.cfg_m);
                S.status_msg = (fmt == REC_FIT_FZ) ? "Async Rec FIT.FZ..." : "Async Rec FITS...";
            }
        }

        auto now_tp = std::chrono::steady_clock::now();
        if (rec_was_active && S.rec_active.load()) {
            if (!space_checked_on_start ||
                std::chrono::duration<double>(now_tp - last_space_tp).count() >= 1.0) {
                refresh_free_space(now_tp);
                space_checked_on_start = true;
            }
            if (S.free_space_gb.load() >= 0.0 && S.free_space_gb.load() < 0.5) {
                stop_recording("disk full");
            } else if (!auto_rec.is_auto && S.stop_mode.load() == STOP_SECONDS) {
                double el = std::chrono::duration<double>(now_tp - rec_start_tp).count();
                S.rec_elapsed_s.store(el);
                if (el >= S.target_seconds.load()) {
                    stop_recording("time");
                }
            }
        } else if (running) {
            if (std::chrono::duration<double>(now_tp - last_space_tp).count() >= 60.0) {
                refresh_free_space(now_tp);
            }
        }

        if (S.want_type.load(std::memory_order_relaxed) != cur_type ||
            S.roi_ver.load(std::memory_order_relaxed) != cur_roi_ver) {
            continue;
        }

        if (buf.size() < max_bytes) buf.resize(max_bytes);
        size_t sz = (size_t)cur_w * cur_h * type_bytes_per_pixel(cur_type);
        int exp_ms = (int)std::clamp<long>(cur_exp / 1000L, 1L, 60000L);
        // Short waits so that an ROI switch starts at once; a long exposure
        // simply takes several calls.
        int waitms = std::clamp(exp_ms * 2 + 20, 30, 50);
        int sdk_err = 0;

        int gr = cam->get_frame(buf.data(), (long)sz, waitms, sdk_err);
        if (gr == 1) {
            S.exp_start_ms.store(steady_ms());  // the next exposure is running now
            int skip = S.roi_drop_frames.load();
            if (skip > 0) {
                S.roi_drop_frames.store(skip - 1);
                continue;
            }

            auto frame_tp = std::chrono::steady_clock::now();
            int64_t frame_ts = unix_to_filetime_100ns(std::chrono::system_clock::now());
            uint64_t cur_seq_snap = S.seq + 1;

            bool queue_pressure = false;
            {
                size_t qlen = S.writer_queue_len.load(std::memory_order_relaxed);
                size_t qcap = std::max<size_t>(1, S.writer_queue_cap.load(std::memory_order_relaxed));
                queue_pressure = (qlen * 100 >= qcap * 95);
            }

            bool frame_in_preroll_queue = false;  // current frame already queued from pre-roll

            if (want_meteor && meteor_worker_started) {
                const bool dry_run = S.meteor_dry_run.load(std::memory_order_acquire);
                const bool is_16 = (cur_type != CAM_FMT_RAW8);
                const int bits = type_bits(cur_type);
                meteor_worker.submit(buf.data(), sz, cur_w, cur_h, bits, is_16,
                                     cur_seq_snap, cur_roi_ver, frame_ts);

                MeteorDecision dec{};
                if (meteor_worker.poll_decision(dec)) {
                    meteor_active_state = dec.active;
                    meteor_triggered_edge = dec.triggered;
                    S.meteor_active_detect.store(dec.active);
                    S.meteor_active_cells.store(dec.active_cells);
                    S.meteor_last_score.store(dec.score);
                }
                uint64_t wd = meteor_worker.take_dropped();
                if (wd > 0) S.meteor_worker_dropped.fetch_add(wd, std::memory_order_relaxed);

                if (meteor_warmup_left > 0) {
                    --meteor_warmup_left;
                    meteor_triggered_edge = false;
                }

                if (!S.rec_active.load() && !dry_run) {
                    pre_roll.push(buf.data(), sz, cur_type, cur_w, cur_h, cur_exp, cur_gain, frame_ts);
                }

                const bool in_cooldown = (frame_tp < auto_rec.cooldown_until_tp);
                const bool manual_rec = S.rec_active.load() && !auto_rec.is_auto;

                if (dry_run) {
                    if (meteor_triggered_edge) {
                        S.meteor_events.fetch_add(1);
                        meteor_triggered_edge = false;
                    }
                    S.meteor_auto_rec_active.store(false);
                    S.meteor_post_roll_left_s.store(0.0);
                } else if (!manual_rec && !in_cooldown && meteor_triggered_edge && !rec_was_active && !queue_pressure) {
                    std::string dir_str, prefix_str;
                    {
                        std::lock_guard<std::mutex> lk(S.cfg_m);
                        dir_str = S.out_dir;
                        prefix_str = S.file_prefix;
                        meta.focal_mm = S.focal_mm;
                        meta.pixel_size_um = S.pixel_size_um;
                        fill_camera_meta();
                    }
                    fs::path dir_path(dir_str.empty() ? "./camera-images" : dir_str);
                    std::error_code ec;
                    fs::create_directories(dir_path, ec);

                    size_t cap = compute_queue_capacity((size_t)cur_w * cur_h * type_bytes_per_pixel(cur_type));
                    S.writer_queue_cap.store(cap);

                    cur_rec_gen = S.rec_gen.fetch_add(1) + 1;
                    rec_enqueued = 0;
                    S.rec_saved.store(0);
                    S.rec_dropped.store(0);
                    S.rec_est_dropped.store(0);
                    S.rec_elapsed_s.store(0.0);
                    rec_start_tp = frame_tp;
                    drop_base = cam->get_dropped_frames();
                    rec_was_active = true;
                    auto_rec.arm(frame_tp);
                    S.meteor_auto_rec_active.store(true);
                    S.meteor_events.fetch_add(1);
                    S.rec_active.store(true);

                    auto drained = pre_roll.drain();
                    frame_in_preroll_queue = !drained.empty();
                    std::string base_name = frame_name(prefix_str, frame_ts);
                    int fmt = S.rec_format.load();

                    if (is_stream_format(fmt)) {
                        WriteJob open_j;
                        open_j.kind = 0;
                        open_j.rec_gen = cur_rec_gen;
                        open_j.fmt = fmt;
                        open_j.img_type = cur_type;
                        open_j.W = cur_w; open_j.H = cur_h;
                        open_j.is_color = dev.is_color;
                        open_j.bayer = dev.bayer;
                        open_j.model_name = dev.model_name;
                        open_j.dir_path = dir_path;
                        open_j.base_name = base_name;
                        fill_avi_job(open_j);
                        push_writer_job(std::move(open_j));
                        ser_session_open = true;
                    }

                    for (auto& pf : drained) {
                        WriteJob pj;
                        pj.kind = 1;
                        pj.rec_gen = cur_rec_gen;
                        pj.fmt = fmt;
                        pj.img_type = pf.img_type;
                        pj.W = pf.width; pj.H = pf.height;
                        pj.exp_us = pf.exp_us;
                        pj.gain = pf.gain;
                        pj.ts_filetime_100ns = pf.ts_filetime_100ns;
                        pj.is_color = dev.is_color;
                        pj.bayer = dev.bayer;
                        pj.meta = meta;
                        pj.model_name = dev.model_name;
                        pj.dir_path = dir_path;
                        pj.base_name = is_stream_format(fmt)
                            ? base_name
                            : frame_name(prefix_str, pf.ts_filetime_100ns);
                        pj.data = std::move(pf.data);
                        if (push_writer_job(std::move(pj), !is_stream_format(fmt))) ++rec_enqueued;
                        else S.rec_dropped.fetch_add(1);
                    }
                    meteor_triggered_edge = false;
                }
            }

            if (S.rec_active.load()) {
                if (std::chrono::duration<double>(frame_tp - last_drop_tp).count() >= 0.5) {
                    update_skip();
                    last_drop_tp = frame_tp;
                }

                int fmt = S.rec_format.load();
                std::string dir_str;
                std::string prefix_str;
                {
                    std::lock_guard<std::mutex> lk(S.cfg_m);
                    dir_str = S.out_dir;
                    prefix_str = S.file_prefix;
                    meta.focal_mm = S.focal_mm;
                    meta.pixel_size_um = S.pixel_size_um;
                    fill_camera_meta();
                }

                if (!frame_in_preroll_queue) {
                    WriteJob j;
                    j.kind = 1;
                    j.rec_gen = cur_rec_gen;
                    j.fmt = fmt;
                    j.img_type = cur_type;
                    j.W = cur_w; j.H = cur_h;
                    j.exp_us = cur_exp;
                    j.gain = cur_gain;
                    j.ts_filetime_100ns = frame_ts;
                    j.is_color = dev.is_color;
                    j.bayer = dev.bayer;
                    j.meta = meta;
                    j.model_name = dev.model_name;
                    j.dir_path = fs::path(dir_str.empty() ? "./camera-images" : dir_str);
                    j.base_name = frame_name(prefix_str, frame_ts);
                    j.data.assign(buf.begin(), buf.begin() + (ptrdiff_t)sz);

                    if (push_writer_job(std::move(j), !is_stream_format(fmt))) {
                        ++rec_enqueued;
                    } else {
                        S.rec_dropped.fetch_add(1);
                        std::lock_guard<std::mutex> lk(S.cfg_m);
                        S.status_msg = "Write queue full! Frame dropped";
                    }
                }

                double el = std::chrono::duration<double>(frame_tp - rec_start_tp).count();
                S.rec_elapsed_s.store(el);

                if (auto_rec.is_auto) {
                    if (meteor_active_state) auto_rec.last_active_tp = frame_tp;
                    double quiet_s = std::chrono::duration<double>(frame_tp - auto_rec.last_active_tp).count();
                    double left_s = std::max(0.0, auto_rec.post_roll_s - quiet_s);
                    S.meteor_post_roll_left_s.store(meteor_active_state ? auto_rec.post_roll_s : left_s);

                    const char* stop_reason = nullptr;
                    if (queue_pressure) stop_reason = "queue pressure";
                    else if (!meteor_active_state && quiet_s >= auto_rec.post_roll_s) stop_reason = "post-roll";
                    else if (el >= auto_rec.max_duration_s) stop_reason = "max duration";

                    if (stop_reason) {
                        stop_recording(stop_reason);
                        auto_rec.cooldown_until_tp = frame_tp +
                            std::chrono::milliseconds((int64_t)(auto_rec.cooldown_s * 1000.0));
                        pre_roll.clear();
                    }
                } else {
                    if (S.stop_mode.load() == STOP_FRAMES && rec_enqueued >= S.target_frames.load()) {
                        stop_recording("frames");
                    } else if (S.stop_mode.load() == STOP_SECONDS && el >= S.target_seconds.load()) {
                        stop_recording("time");
                    }
                }
            }

            {
                std::lock_guard<std::mutex> lk(S.m);
                if (S.frame.size() < max_bytes) S.frame.resize(max_bytes);
                std::memcpy(S.frame.data(), buf.data(), sz);
                S.frame_type = cur_type;
                S.frame_w = cur_w;
                S.frame_h = cur_h;
                S.frame_roi = cur_roi;
                S.seq++;
            }
            S.captured.fetch_add(1, std::memory_order_relaxed);
            {
                std::lock_guard<std::mutex> lk(S.probe.m);
                const int px = S.probe.x - (cur_roi.active ? cur_roi.x : 0);
                const int py = S.probe.y - (cur_roi.active ? cur_roi.y : 0);
                if (S.probe.x >= 0 && px >= 0 && py >= 0 && px < cur_w && py < cur_h) {
                    S.probe.push_locked(read_pixel_raw(buf, cur_type, cur_w, cur_h, px, py));
                }
            }
        } else if (gr == 0) {
            S.timeouts.fetch_add(1, std::memory_order_relaxed);
        } else {
            S.last_err.store(sdk_err);
            std::fprintf(stderr, "GetVideoData error %d\n", sdk_err);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    if (ser_session_open) {
        WriteJob j;
        j.kind = 2;
        j.rec_gen = cur_rec_gen;
        std::lock_guard<std::mutex> lk(S.wq_m);
        S.wq.push_back(std::move(j));
        S.writer_queue_len.store(S.wq.size());
        S.wq_cv.notify_one();
    }
    if (meteor_worker_started) meteor_worker.stop();
    // Never leave the cooler or heater running after the program.
    if (dev.has_cooler) cam->set_cooler(false);
    if (dev.has_dew_heater) cam->set_dew_heater(false);

    if (running) cam->stop_capture();
}

// ============================================================================
// Fast 2x2 debayer/mono -> RGB24, Auto WB measurement, RAW Stretch/STF, clipping, and stats
// ============================================================================

// Gray-world channel ratios measured on RAW data (which already includes the
// camera's hardware WB). 1.0 means the channel matches green.
struct WbRatios {
    double r = 1.0;
    double b = 1.0;
    bool valid = false;
};

template <typename T>
static WbRatios compute_wb_ratios(const T* src, int W, int H, int rx, int ry, int bx, int by, double max_val) {
    WbRatios out;
    if (!src || W < 4 || H < 4) return out;

    double sum_r = 0.0, sum_g = 0.0, sum_b = 0.0;
    uint64_t cnt_r = 0, cnt_g = 0, cnt_b = 0;
    const double sat = max_val * 0.98;
    const int ri = (ry << 1) + rx;
    const int bi = (by << 1) + bx;

    for (int y = 0; y + 1 < H; y += 2) {
        const T* r0 = src + (size_t)y * W;
        const T* r1 = r0 + W;
        for (int x = 0; x + 1 < W; x += 2) {
            double p[4] = {(double)r0[x], (double)r0[x + 1], (double)r1[x], (double)r1[x + 1]};
            double R = p[ri], B = p[bi];
            double G = (p[0] + p[1] + p[2] + p[3] - R - B) * 0.5;
            if (std::max({R, G, B}) >= sat) continue;
            sum_r += R; ++cnt_r;
            sum_g += G; ++cnt_g;
            sum_b += B; ++cnt_b;
        }
    }
    if (!cnt_r || !cnt_g || !cnt_b) return out;

    double mean_r = sum_r / (double)cnt_r;
    double mean_g = sum_g / (double)cnt_g;
    double mean_b = sum_b / (double)cnt_b;
    // Too dark to judge colour: hold the current gains.
    if (mean_r < 1.0 || mean_b < 1.0 || mean_g < max_val * 0.02) return out;

    out.r = std::clamp(mean_g / mean_r, 0.25, 4.0);
    out.b = std::clamp(mean_g / mean_b, 0.25, 4.0);
    out.valid = true;
    return out;
}

// One damped step of the hardware gain towards a neutral ratio.
static long next_wb_value(long cur, double ratio, const Caps& c) {
    if (!c.ok || std::abs(ratio - 1.0) < 0.02) return cur;
    const double base = (double)std::max(1L, cur);
    long next = std::llround(base * std::pow(ratio, 0.7));
    if (next == cur && std::abs(base * (ratio - 1.0)) > 0.6) next += (ratio > 1.0) ? 1 : -1;
    return std::clamp(next, c.min, c.max);
}

template <typename T>
static RawStretchParams compute_raw_stretch_params(const T* src, int W, int H, int bits,
                                                   PreviewMode mode,
                                                   std::vector<double>& sample_buf,
                                                   std::vector<double>& work_buf) {
    RawStretchParams p;
    p.use_mtf = (mode == PREV_AUTO_STF);
    const size_t npix = (size_t)W * H;
    if (!src || npix == 0) { p.lo = 0.0; p.hi = 1.0; return p; }

    const double max_adu = (double)((1u << std::clamp(bits, 1, 16)) - 1u);
    const size_t step = std::max<size_t>(1, npix / 65536);

    sample_buf.clear();
    sample_buf.reserve(npix / step + 1);
    for (size_t i = 0; i < npix; i += step) {
        sample_buf.push_back((double)src[i]);
    }
    if (sample_buf.size() < 8) { p.lo = 0.0; p.hi = max_adu; p.valid = true; return p; }

    auto at_pct = [&](double pct) -> double {
        work_buf = sample_buf;
        size_t idx = (size_t)std::clamp(pct * (double)(work_buf.size() - 1), 0.0, (double)(work_buf.size() - 1));
        std::nth_element(work_buf.begin(), work_buf.begin() + idx, work_buf.end());
        return work_buf[idx];
    };

    if (mode == PREV_STRETCH) {
        p.lo = at_pct(0.002);
        p.hi = at_pct(0.998);
        if (p.hi <= p.lo + 1.0) p.hi = p.lo + 1.0;
        p.valid = true;
        return p;
    }

    double med = at_pct(0.50);
    work_buf.resize(sample_buf.size());
    for (size_t i = 0; i < sample_buf.size(); ++i) work_buf[i] = std::abs(sample_buf[i] - med);
    size_t mid = work_buf.size() / 2;
    std::nth_element(work_buf.begin(), work_buf.begin() + mid, work_buf.end());
    double sigma = std::max(1.0, work_buf[mid] * 1.4826);

    p.lo = std::max(0.0, med - 2.8 * sigma);
    double p_hi = at_pct(0.998);
    p.hi = std::min(max_adu, std::max(p.lo + 1.0, std::max(p_hi, med + 8.0 * sigma)));

    double bg = std::clamp((med - p.lo) / std::max(1.0, p.hi - p.lo), 1e-4, 0.999);
    constexpr double target_bg = 0.25;
    double m = (bg * (target_bg - 1.0)) / ((2.0 * target_bg - 1.0) * bg - target_bg);
    p.m = std::clamp(m, 1e-4, 0.9999);
    p.valid = true;
    return p;
}

template <typename T>
static void process_half_frame(const T* __restrict__ src, int W, int H, int bits, int shift,
                               int rx, int ry, int bx, int by, bool is_color,
                               PreviewMode mode, const RawStretchParams& sp,
                               uint8_t* __restrict__ dst, int pitch,
                               bool want_clip,
                               std::vector<uint8_t>& clip_mask_out,
                               int& clip_w_out, int& clip_h_out) {
    if (!src || !dst || W < 2 || H < 2 || pitch <= 0) {
        clip_mask_out.clear();
        clip_w_out = 0;
        clip_h_out = 0;
        return;
    }
    const int w2 = W >> 1;
    const int h2 = H >> 1;
    const int ri = (ry << 1) + rx;
    const int bi = (by << 1) + bx;
    const bool stretch = (mode != PREV_LINEAR);
    const uint32_t raw_max = (1u << std::clamp(bits, 1, 16)) - 1u;
    const uint32_t sat_thr = std::max<uint32_t>(1u, (uint32_t)std::llround((double)raw_max * 0.995));

    clip_w_out = w2;
    clip_h_out = h2;
    if (want_clip) {
        size_t need = (size_t)w2 * h2;
        if (clip_mask_out.size() != need) clip_mask_out.resize(need);
    }

    if (!is_color) {
        for (int y = 0; y < h2; ++y) {
            const T* r0 = src + (size_t)(y << 1) * W;
            const T* r1 = r0 + W;
            uint8_t* o = dst + (size_t)y * pitch;
            uint8_t* cm = want_clip ? (clip_mask_out.data() + (size_t)y * w2) : nullptr;
            for (int x = 0; x < w2; ++x) {
                const int x2 = x << 1;
                uint32_t p0 = r0[x2], p1 = r0[x2 + 1], p2 = r1[x2], p3 = r1[x2 + 1];
                if (cm) cm[x] = (p0 >= sat_thr || p1 >= sat_thr || p2 >= sat_thr || p3 >= sat_thr) ? 1u : 0u;
                uint32_t sum4 = p0 + p1 + p2 + p3;
                uint8_t v;
                if (stretch) {
                    v = eval_raw_stretch_u8((double)sum4 * 0.25, sp);
                } else {
                    uint32_t avg = sum4 >> (2 + shift);
                    v = (uint8_t)std::min<uint32_t>(avg, 255u);
                }
                o[0] = v;
                o[1] = v;
                o[2] = v;
                o += 3;
            }
        }
        return;
    }

    for (int y = 0; y < h2; ++y) {
        const T* r0 = src + (size_t)(y << 1) * W;
        const T* r1 = r0 + W;
        uint8_t* o = dst + (size_t)y * pitch;
        uint8_t* cm = want_clip ? (clip_mask_out.data() + (size_t)y * w2) : nullptr;
        for (int x = 0; x < w2; ++x) {
            const int x2 = x << 1;
            uint32_t b[4] = {r0[x2], r0[x2 + 1], r1[x2], r1[x2 + 1]};
            if (cm) cm[x] = (b[0] >= sat_thr || b[1] >= sat_thr || b[2] >= sat_thr || b[3] >= sat_thr) ? 1u : 0u;
            uint32_t R = b[ri];
            uint32_t B = b[bi];
            uint32_t G = (b[0] + b[1] + b[2] + b[3] - R - B) >> 1;

            if (stretch) {
                o[0] = eval_raw_stretch_u8((double)R, sp);
                o[1] = eval_raw_stretch_u8((double)G, sp);
                o[2] = eval_raw_stretch_u8((double)B, sp);
            } else {
                o[0] = (uint8_t)std::min<uint32_t>(R >> shift, 255u);
                o[1] = (uint8_t)std::min<uint32_t>(G >> shift, 255u);
                o[2] = (uint8_t)std::min<uint32_t>(B >> shift, 255u);
            }
            o += 3;
        }
    }
}

static SDL_Color clip_color_rgba(ClipColor cc) {
    switch (cc) {
        case CLIP_RED:   return SDL_Color{255, 32, 32, 255};
        case CLIP_BLUE:  return SDL_Color{32, 130, 255, 255};
        case CLIP_GREEN:
        default:         return SDL_Color{25, 255, 70, 255};
    }
}

static void draw_clip_overlay(SDL_Renderer* ren, const std::vector<uint8_t>& mask,
                              int mw, int mh, const SDL_Rect& dst_rect,
                              const SDL_Rect& clip_rect, ClipColor cc,
                              const SDL_Rect* mask_sub = nullptr) {
    if (!ren || mask.empty() || mw <= 0 || mh <= 0 || dst_rect.w <= 0 || dst_rect.h <= 0) return;

    SDL_Rect draw_clip{};
    if (!SDL_IntersectRect(&dst_rect, &clip_rect, &draw_clip) || draw_clip.w <= 0 || draw_clip.h <= 0) {
        return;
    }

    int mx0 = 0, my0 = 0, mw_use = mw, mh_use = mh;
    if (mask_sub) {
        mx0 = std::clamp(mask_sub->x, 0, mw - 1);
        my0 = std::clamp(mask_sub->y, 0, mh - 1);
        mw_use = std::clamp(mask_sub->w, 1, mw - mx0);
        mh_use = std::clamp(mask_sub->h, 1, mh - my0);
    }

    SDL_Rect prev_clip{};
    SDL_bool had_clip = SDL_RenderIsClipEnabled(ren);
    if (had_clip) SDL_RenderGetClipRect(ren, &prev_clip);
    SDL_BlendMode prev_blend = SDL_BLENDMODE_NONE;
    SDL_GetRenderDrawBlendMode(ren, &prev_blend);

    SDL_RenderSetClipRect(ren, &draw_clip);
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_NONE);

    SDL_Color col = clip_color_rgba(cc);
    SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);

    const double sx = (double)dst_rect.w / (double)mw_use;
    const double sy = (double)dst_rect.h / (double)mh_use;
    const int step_x = std::max(1, (int)std::floor(1.0 / std::max(1e-6, sx)));
    const int step_y = std::max(1, (int)std::floor(1.0 / std::max(1e-6, sy)));
    const int mark_w = std::clamp((int)std::ceil(sx), 4, 8);
    const int mark_h = std::clamp((int)std::ceil(sy), 4, 8);

    std::vector<SDL_Rect> rects;
    rects.reserve(1024);

    for (int y = 0; y < mh_use; y += step_y) {
        const uint8_t* row = mask.data() + (size_t)(my0 + y) * mw;
        int py = dst_rect.y + (int)std::floor(y * sy);
        if (py + mark_h < draw_clip.y) continue;
        if (py > draw_clip.y + draw_clip.h) break;
        for (int x = 0; x < mw_use; x += step_x) {
            if (!row[mx0 + x]) continue;
            int px = dst_rect.x + (int)std::floor(x * sx);
            if (px + mark_w < draw_clip.x || px > draw_clip.x + draw_clip.w) continue;
            rects.push_back(SDL_Rect{px, py, mark_w, mark_h});
            if (rects.size() >= 2048) {
                SDL_RenderFillRects(ren, rects.data(), (int)rects.size());
                rects.clear();
            }
        }
    }
    if (!rects.empty()) {
        SDL_RenderFillRects(ren, rects.data(), (int)rects.size());
    }

    SDL_SetRenderDrawBlendMode(ren, prev_blend);
    if (had_clip) SDL_RenderSetClipRect(ren, &prev_clip);
    else SDL_RenderSetClipRect(ren, nullptr);
}

static void bayer_offsets(CameraBayerPattern p, int& rx, int& ry, int& bx, int& by) {
    switch (p) {
        case CAM_BAYER_RG: rx = 0; ry = 0; bx = 1; by = 1; break;
        case CAM_BAYER_BG: rx = 1; ry = 1; bx = 0; by = 0; break;
        case CAM_BAYER_GR: rx = 1; ry = 0; bx = 0; by = 1; break;
        case CAM_BAYER_GB: rx = 0; ry = 1; bx = 1; by = 0; break;
        default:           rx = 0; ry = 0; bx = 1; by = 1; break;
    }
}

static void sample_stats(const std::vector<uint8_t>& raw, int type, size_t npix,
                         uint32_t& mean, uint32_t& mx) {
    uint64_t sum = 0;
    uint32_t m = 0, cnt = 0;
    const size_t step = 1009;
    if (raw.empty() || npix == 0) { mean = 0; mx = 0; return; }
    if (type == CAM_FMT_RAW8) {
        if (raw.size() < npix) return;
        for (size_t i = 0; i < npix; i += step) {
            uint32_t v = raw[i];
            sum += v;
            m = std::max(m, v);
            ++cnt;
        }
    } else {
        if (raw.size() < npix * 2) return;
        const uint16_t* p = (const uint16_t*)raw.data();
        for (size_t i = 0; i < npix; i += step) {
            uint32_t v = p[i];
            sum += v;
            m = std::max(m, v);
            ++cnt;
        }
    }
    mean = cnt ? (uint32_t)(sum / cnt) : 0;
    mx = m;
}

static uint32_t read_pixel_raw(const std::vector<uint8_t>& raw, int type, int W, int H, int sx, int sy) {
    if (sx < 0 || sx >= W || sy < 0 || sy >= H || raw.empty()) return 0;
    size_t idx = (size_t)sy * W + sx;
    if (type == CAM_FMT_RAW8) {
        if (raw.size() <= idx) return 0;
        return raw[idx];
    } else {
        if (raw.size() < (idx + 1) * 2) return 0;
        const uint16_t* p = (const uint16_t*)raw.data();
        return p[idx];
    }
}

// ============================================================================
// Frame overlays: 1px border + dimensions, crosshairs, ROI selection, hatch
// ============================================================================

static void draw_frame_border_and_dims(SDL_Renderer* ren, const SDL_Rect& dst_rect,
                                       int frame_w_px, int frame_h_px, const SDL_Rect& clip_rect) {
    if (!ren || dst_rect.w <= 0 || dst_rect.h <= 0) return;

    SDL_RenderSetClipRect(ren, &clip_rect);
    SDL_SetRenderDrawColor(ren, 64, 64, 64, 255);
    SDL_Rect outer{ dst_rect.x - 1, dst_rect.y - 1, dst_rect.w + 2, dst_rect.h + 2 };
    SDL_RenderDrawRect(ren, &outer);

    const SDL_Color col{110, 215, 130, 255};
    const int scale = 1;
    const int char_adv = (FONT10X16_W + 1) * scale;
    const int text_h = FONT10X16_H * scale;
    const int pad = 10;

    char w_lbl[32];
    std::snprintf(w_lbl, sizeof(w_lbl), "%dpx", frame_w_px);
    int w_text_w = (int)std::strlen(w_lbl) * char_adv;
    int wx = outer.x + (outer.w - w_text_w) / 2;
    int wy = outer.y - text_h - pad;
    if (wy < clip_rect.y + 2) wy = outer.y + pad;
    wx = std::clamp(wx, clip_rect.x + 2, std::max(clip_rect.x + 2, clip_rect.x + clip_rect.w - w_text_w - 2));
    draw_text(ren, wx, wy, w_lbl, col, scale);

    char h_lbl[32];
    std::snprintf(h_lbl, sizeof(h_lbl), "%dpx", frame_h_px);
    int h_text_w = (int)std::strlen(h_lbl) * char_adv;
    int hx = outer.x - h_text_w - pad;
    int hy = outer.y + (outer.h - text_h) / 2;
    if (hx < clip_rect.x + 2) hx = outer.x + pad;
    hy = std::clamp(hy, clip_rect.y + 2, std::max(clip_rect.y + 2, clip_rect.y + clip_rect.h - text_h - 2));
    draw_text(ren, hx, hy, h_lbl, col, scale);

    SDL_RenderSetClipRect(ren, nullptr);
}

static void draw_full_sensor_hatch_overlay(SDL_Renderer* ren, const SDL_Rect& full_rect,
                                           const SDL_Rect& roi_rect, int max_w, int max_h,
                                           const SDL_Rect& clip_rect) {
    if (!ren || full_rect.w <= 0 || full_rect.h <= 0) return;

    SDL_Rect hatch_clip{};
    if (!SDL_IntersectRect(&full_rect, &clip_rect, &hatch_clip) ||
        hatch_clip.w <= 0 || hatch_clip.h <= 0) {
        return;
    }

    SDL_BlendMode prev_blend = SDL_BLENDMODE_NONE;
    SDL_GetRenderDrawBlendMode(ren, &prev_blend);
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);

    SDL_Rect roi_clamped{};
    bool has_roi = SDL_IntersectRect(&roi_rect, &hatch_clip, &roi_clamped) &&
                   roi_clamped.w > 0 && roi_clamped.h > 0;

    SDL_Rect bands[4]{};
    int band_count = 0;
    if (!has_roi) {
        bands[band_count++] = hatch_clip;
    } else {
        int hc_x1 = hatch_clip.x + hatch_clip.w;
        int hc_y1 = hatch_clip.y + hatch_clip.h;
        int r_x1  = roi_clamped.x + roi_clamped.w;
        int r_y1  = roi_clamped.y + roi_clamped.h;

        if (roi_clamped.y > hatch_clip.y) {
            bands[band_count++] = SDL_Rect{hatch_clip.x, hatch_clip.y, hatch_clip.w, roi_clamped.y - hatch_clip.y};
        }
        if (hc_y1 > r_y1) {
            bands[band_count++] = SDL_Rect{hatch_clip.x, r_y1, hatch_clip.w, hc_y1 - r_y1};
        }
        if (roi_clamped.x > hatch_clip.x) {
            bands[band_count++] = SDL_Rect{hatch_clip.x, roi_clamped.y, roi_clamped.x - hatch_clip.x, roi_clamped.h};
        }
        if (hc_x1 > r_x1) {
            bands[band_count++] = SDL_Rect{r_x1, roi_clamped.y, hc_x1 - r_x1, roi_clamped.h};
        }
    }

    SDL_SetRenderDrawColor(ren, 28, 34, 44, 55);
    for (int i = 0; i < band_count; ++i) {
        SDL_RenderSetClipRect(ren, &bands[i]);
        SDL_RenderFillRect(ren, &bands[i]);
    }

    SDL_SetRenderDrawColor(ren, 90, 110, 135, 36);
    const int step = 14;
    const int fx0 = full_rect.x;
    const int fy0 = full_rect.y;
    const int fx1 = full_rect.x + full_rect.w;
    const int fy1 = full_rect.y + full_rect.h;
    const int span = full_rect.w + full_rect.h;

    for (int i = 0; i < band_count; ++i) {
        SDL_RenderSetClipRect(ren, &bands[i]);
        for (int d = -full_rect.h; d <= span; d += step) {
            double sum_c = (double)fx0 + (double)fy0 + (double)d;
            double x0 = fx0;
            double y0 = sum_c - x0;
            double x1 = fx1;
            double y1 = sum_c - x1;

            if (y0 < fy0) { y0 = fy0; x0 = sum_c - y0; }
            if (y0 > fy1) { y0 = fy1; x0 = sum_c - y0; }
            if (y1 < fy0) { y1 = fy0; x1 = sum_c - y1; }
            if (y1 > fy1) { y1 = fy1; x1 = sum_c - y1; }

            if (x0 < fx0 || x0 > fx1 || x1 < fx0 || x1 > fx1) continue;

            SDL_RenderDrawLine(ren,
                               (int)std::llround(x0), (int)std::llround(y0),
                               (int)std::llround(x1), (int)std::llround(y1));
        }
    }

    SDL_RenderSetClipRect(ren, &clip_rect);
    SDL_SetRenderDrawColor(ren, 72, 92, 118, 170);
    SDL_Rect full_outer{ full_rect.x - 1, full_rect.y - 1, full_rect.w + 2, full_rect.h + 2 };
    SDL_RenderDrawRect(ren, &full_outer);

    char full_lbl[48];
    std::snprintf(full_lbl, sizeof(full_lbl), "Sensor %dx%d", max_w, max_h);
    int lbl_x = std::clamp(full_rect.x + 6, clip_rect.x + 4,
                           std::max(clip_rect.x + 4, clip_rect.x + clip_rect.w - 180));
    int lbl_y = std::clamp(full_rect.y - FONT10X16_H - 4, clip_rect.y + 4,
                           std::max(clip_rect.y + 4, clip_rect.y + clip_rect.h - FONT10X16_H - 4));
    draw_text(ren, lbl_x, lbl_y, full_lbl, {95, 130, 165, 255}, 1);

    SDL_RenderSetClipRect(ren, nullptr);
}

static void draw_center_crosshair(SDL_Renderer* ren, const SDL_Rect& img_rect, const SDL_Rect& clip_rect) {
    if (!ren || img_rect.w <= 0 || img_rect.h <= 0) return;

    SDL_RenderSetClipRect(ren, &clip_rect);
    SDL_SetRenderDrawColor(ren, 255, 225, 40, 255);

    const int cx = img_rect.x + img_rect.w / 2;
    const int cy = img_rect.y + img_rect.h / 2;
    const int gap = 10;

    if (cx - gap > img_rect.x) {
        SDL_Rect left_arm{ img_rect.x, cy - 1, (cx - gap) - img_rect.x, 2 };
        SDL_RenderFillRect(ren, &left_arm);
    }
    if (img_rect.x + img_rect.w > cx + gap) {
        SDL_Rect right_arm{ cx + gap, cy - 1, (img_rect.x + img_rect.w) - (cx + gap), 2 };
        SDL_RenderFillRect(ren, &right_arm);
    }

    if (cy - gap > img_rect.y) {
        SDL_Rect top_arm{ cx - 1, img_rect.y, 2, (cy - gap) - img_rect.y };
        SDL_RenderFillRect(ren, &top_arm);
    }
    if (img_rect.y + img_rect.h > cy + gap) {
        SDL_Rect bot_arm{ cx - 1, cy + gap, 2, (img_rect.y + img_rect.h) - (cy + gap) };
        SDL_RenderFillRect(ren, &bot_arm);
    }

    SDL_RenderSetClipRect(ren, nullptr);
}

static void draw_sensor_center_crosshair(SDL_Renderer* ren, const SDL_Rect& full_rect,
                                           const SDL_Rect& clip_rect) {
    if (!ren || full_rect.w <= 0 || full_rect.h <= 0) return;

    SDL_RenderSetClipRect(ren, &clip_rect);
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(ren, 140, 120, 18, 170);

    const int cx = full_rect.x + full_rect.w / 2;
    const int cy = full_rect.y + full_rect.h / 2;
    const int gap = 10;

    if (cx - gap > full_rect.x) {
        SDL_RenderDrawLine(ren, full_rect.x, cy, cx - gap, cy);
    }
    if (full_rect.x + full_rect.w > cx + gap) {
        SDL_RenderDrawLine(ren, cx + gap, cy, full_rect.x + full_rect.w, cy);
    }
    if (cy - gap > full_rect.y) {
        SDL_RenderDrawLine(ren, cx, full_rect.y, cx, cy - gap);
    }
    if (full_rect.y + full_rect.h > cy + gap) {
        SDL_RenderDrawLine(ren, cx, cy + gap, cx, full_rect.y + full_rect.h);
    }

    SDL_RenderSetClipRect(ren, nullptr);
}

static void draw_roi_selection_overlay(SDL_Renderer* ren, const SDL_Rect& sel_rect,
                                       int roi_w_px, int roi_h_px, const SDL_Rect& clip_rect) {
    if (!ren || sel_rect.w <= 0 || sel_rect.h <= 0) return;

    SDL_RenderSetClipRect(ren, &clip_rect);
    const SDL_Color green{40, 240, 95, 255};
    SDL_SetRenderDrawColor(ren, green.r, green.g, green.b, green.a);
    SDL_Rect r = sel_rect;
    SDL_RenderDrawRect(ren, &r);
    SDL_Rect r2{r.x + 1, r.y + 1, std::max(0, r.w - 2), std::max(0, r.h - 2)};
    if (r2.w > 0 && r2.h > 0) SDL_RenderDrawRect(ren, &r2);

    const int scale = 2;
    const int char_adv = (FONT10X16_W + 1) * scale;
    const int text_h = FONT10X16_H * scale;

    char w_lbl[32];
    std::snprintf(w_lbl, sizeof(w_lbl), "%dpx", roi_w_px);
    int w_text_w = (int)std::strlen(w_lbl) * char_adv;
    int wx = r.x + (r.w - w_text_w) / 2;
    int wy = r.y - text_h - 6;
    if (wy < clip_rect.y + 4) wy = r.y + 6;
    wx = std::clamp(wx, clip_rect.x + 4, std::max(clip_rect.x + 4, clip_rect.x + clip_rect.w - w_text_w - 4));
    draw_text(ren, wx, wy, w_lbl, green, scale);

    char h_lbl[32];
    std::snprintf(h_lbl, sizeof(h_lbl), "%dpx", roi_h_px);
    int h_text_w = (int)std::strlen(h_lbl) * char_adv;
    int hx = r.x - h_text_w - 8;
    int hy = r.y + (r.h - text_h) / 2;
    if (hx < clip_rect.x + 4) hx = r.x + 6;
    hy = std::clamp(hy, clip_rect.y + 4, std::max(clip_rect.y + 4, clip_rect.y + clip_rect.h - text_h - 4));
    draw_text(ren, hx, hy, h_lbl, green, scale);

    SDL_RenderSetClipRect(ren, nullptr);
}

static void draw_help_overlay(SDL_Renderer* ren, const SDL_Rect& clip_rect, const std::string& cfg_name) {
    if (!ren || clip_rect.w <= 0 || clip_rect.h <= 0) return;

    SDL_RenderSetClipRect(ren, &clip_rect);
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(ren, 8, 12, 18, 224);
    SDL_RenderFillRect(ren, &clip_rect);

    const SDL_Color soft_blue{115, 175, 225, 255};
    const SDL_Color accent_blue{140, 200, 245, 255};
    const SDL_Color param_amber{226, 186, 110, 255};
    const SDL_Color param_header{245, 205, 125, 255};

    const int margin_x = 24;
    const int col_gap = 28;
    int left_x = clip_rect.x + margin_x;
    int col_w = (clip_rect.w - margin_x * 2 - col_gap) / 2;
    int right_x = left_x + col_w + col_gap;
    int y0 = clip_rect.y + 28;
    const int lh = FONT10X16_H + 5;

    if (col_w > 220) {
        SDL_SetRenderDrawColor(ren, 55, 75, 100, 180);
        SDL_RenderDrawLine(ren, right_x - col_gap / 2, clip_rect.y + 24,
                           right_x - col_gap / 2, clip_rect.y + clip_rect.h - 42);
    }

    int y = y0;
    draw_text(ren, left_x, y, "FastCatch " FASTCATCH_VERSION " - Help", accent_blue, 1);
    y += lh + 6;

    const char* left_lines[] = {
        "Live View & Navigation:",
        "  Wheel          Zoom (max 4x, ROI 8x)",
        "  Left Drag      Pan full-frame view",
        "  R              Reset pan (zoom kept)",
        "  Crosshair      Center reticle (+ sensor)",
        "  Clip / G R B   Highlight clipped px",
        "  L / S / A      Linear/Stretch/AutoSTF",
        "  Auto WB / RGB  Camera WB gains, Def",
        "  USB / Spd      Bandwidth, speed mode",
        "  Cool / Dew     Cooler, window heater",
        "",
        "ROI Controls (zoom & pan kept):",
        "  Right Drag     Select new ROI",
        "  Double Click   Reset to full sensor",
        "  Ctrl+LMB Drag  Temp full frame, shift",
        "  Esc (drag)     Cancel ROI shift",
        "",
        "Camera, Recording & Meteors:",
        "  Exposure/Gain  Range, slider, box",
        "  offset         Camera offset (black lvl)",
        "  Up / Down      Gain (Shift: +-50)",
        "  Left / Right   Step exposure",
        "  RAW Hi / Lo    Bit depth",
#ifdef _WIN32
        "  FITS/SER/AVI   Output format",
#else
        "  FITS/FZ/SER/AVI  Output format",
#endif
        "  Loss / MJPG    AVI compression",
        "  Auto Meteor    Pre/post-roll auto-rec",
        "  DryRun         Detect only (no rec)",
        "  Start / Stop   Async recording",
        "",
        "Keys & Config:",
        "  H / Help btn   Toggle help",
        "  Q / Esc / X    Save config & exit",
    };

    for (const char* ln : left_lines) {
        if (y + FONT10X16_H > clip_rect.y + clip_rect.h - 38) break;
        draw_text(ren, left_x, y, ln, soft_blue, 1);
        y += lh;
    }

    if (col_w > 220) {
        int ry = y0;
        draw_text(ren, right_x, ry, "Meteors & Logs Reference", param_header, 1);
        ry += lh + 6;

        const char* right_lines[] = {
            "Meteors Controls:",
            "  Pre     Pre-roll frames kept in RAM",
            "  Post    Tail rec after signal ends",
            "  Sig     Diff threshold (sigma)",
            "  Cell    Min active grid cells",
            "  Reset BG Clear background model",
            "",
            "Meteors Status Line:",
            "  M:OFF/IDLE/DET/DRY/POST",
            "  (Xs)    Post-roll time left",
            "  c:N     Active detection cells",
            "  s:X.X   Last detection score",
            "  ev:N    Triggered events count",
            "  wd:N    Worker frames dropped",
            "  FITS!   fpack guard fallback",
            "",
            "Recording & Title Logs:",
            "  S:N     Files/frames saved",
            "  D:N     Queue/write drops",
            "  Q:N/M   Writer queue len/cap",
            "  El:Xs   Elapsed recording time",
            "  Skip:N  Frames dropped by camera",
            "  fps cam/view/max in title",
            "  mean/max Sampled RAW stats",
            "  px(x,y) value and average",
        };

        for (const char* ln : right_lines) {
            if (ry + FONT10X16_H > clip_rect.y + clip_rect.h - 38) break;
            draw_text(ren, right_x, ry, ln, param_amber, 1);
            ry += lh;
        }
    }

    std::string cfg_line = "Config: " + cfg_name;
    draw_text(ren, left_x, clip_rect.y + clip_rect.h - 30, cfg_line.c_str(), soft_blue, 1);

    SDL_RenderSetClipRect(ren, nullptr);
}

// ============================================================================
// UI widgets for 10x16 font
// ============================================================================

struct TextBox {
    SDL_Rect rect{0, 0, 100, 24};
    std::string text;
    bool active = false;
    bool enabled = true;

    void draw(SDL_Renderer* ren) const {
        if (!enabled) {
            SDL_SetRenderDrawColor(ren, 22, 25, 29, 255);
            SDL_RenderFillRect(ren, &rect);
            SDL_SetRenderDrawColor(ren, 48, 54, 62, 255);
            SDL_RenderDrawRect(ren, &rect);
            int ty = centered_text_y(rect);
            draw_text(ren, rect.x + 5, ty, "n/a", {105, 114, 126, 255}, 1);
            return;
        }
        SDL_SetRenderDrawColor(ren, active ? 32 : 24, active ? 52 : 28, active ? 78 : 34, 255);
        SDL_RenderFillRect(ren, &rect);
        SDL_SetRenderDrawColor(ren, active ? 90 : 75, active ? 170 : 85, active ? 255 : 100, 255);
        SDL_RenderDrawRect(ren, &rect);
        int max_chars = std::max(1, (rect.w - 10) / (FONT10X16_W + 1));
        std::string shown = (int)text.size() > max_chars ? text.substr(text.size() - max_chars) : text;
        int ty = centered_text_y(rect);
        draw_text(ren, rect.x + 5, ty, shown.c_str(), {240, 244, 248, 255}, 1);
    }
};

struct Slider {
    SDL_Rect track{0, 0, 185, 24};
    double min_v = 0.0;
    double max_v = 1.0;
    double val = 0.0;
    bool log_scale = false;
    bool dragging = false;

    double to_norm(double v) const {
        v = std::max(min_v, std::min(max_v, v));
        if (max_v <= min_v) return 0.0;
        if (log_scale && min_v > 0.0) {
            return (std::log(v) - std::log(min_v)) / (std::log(max_v) - std::log(min_v));
        }
        return (v - min_v) / (max_v - min_v);
    }

    double from_norm(double t) const {
        t = std::max(0.0, std::min(1.0, t));
        if (log_scale && min_v > 0.0) {
            return std::exp(std::log(min_v) + t * (std::log(max_v) - std::log(min_v)));
        }
        return min_v + t * (max_v - min_v);
    }

    void set_from_mouse_x(int mx) {
        double t = (double)(mx - track.x) / std::max(1, track.w);
        val = from_norm(t);
    }

    void draw(SDL_Renderer* ren, SDL_Color fill_col = {65, 145, 235, 255}, bool enabled = true) const {
        int cy = track.y + track.h / 2;
        SDL_Rect bar{track.x, cy - 3, track.w, 6};
        SDL_SetRenderDrawColor(ren, enabled ? 55 : 40, enabled ? 62 : 44, enabled ? 72 : 50, 255);
        SDL_RenderFillRect(ren, &bar);

        double t = to_norm(val);
        int kx = track.x + (int)std::round(t * track.w);
        SDL_Rect fill{track.x, cy - 3, std::max(0, kx - track.x), 6};
        SDL_SetRenderDrawColor(ren, fill_col.r, fill_col.g, fill_col.b, fill_col.a);
        SDL_RenderFillRect(ren, &fill);

        SDL_Rect knob{kx - 6, track.y + 3, 12, track.h - 6};
        if (enabled) {
            SDL_SetRenderDrawColor(ren, 225, 235, 245, 255);
        } else {
            SDL_SetRenderDrawColor(ren, 105, 112, 122, 255);
        }
        SDL_RenderFillRect(ren, &knob);
    }

    // Elapsed part of the running exposure, drawn over the track; knob stays on top.
    void draw_progress(SDL_Renderer* ren, double frac, SDL_Color col) const {
        const int cy = track.y + track.h / 2;
        SDL_Rect done{track.x, cy - 3, (int)std::round(std::clamp(frac, 0.0, 1.0) * track.w), 6};
        SDL_SetRenderDrawColor(ren, col.r, col.g, col.b, 255);
        SDL_RenderFillRect(ren, &done);
        SDL_Rect knob{track.x + (int)std::round(to_norm(val) * track.w) - 6, track.y + 3, 12, track.h - 6};
        SDL_SetRenderDrawColor(ren, 225, 235, 245, 255);
        SDL_RenderFillRect(ren, &knob);
    }
};

static bool point_in(int x, int y, const SDL_Rect& r) {
    return x >= r.x && x < r.x + r.w && y >= r.y && y < r.y + r.h;
}

static void draw_button(SDL_Renderer* ren, const SDL_Rect& r, const char* label,
                        bool active_state = false, SDL_Color accent = {45, 95, 155, 255},
                        SDL_Color idle = {36, 42, 50, 255}, SDL_Color border_idle = {85, 95, 110, 255},
                        bool enabled = true, SDL_Texture* cached_label_tex = nullptr) {
    SDL_Color bg = !enabled ? SDL_Color{24, 27, 32, 255} : (active_state ? accent : idle);
    SDL_Color bd = !enabled ? SDL_Color{45, 50, 58, 255} : (active_state ? SDL_Color{130, 195, 255, 255} : border_idle);
    SDL_Color fg = enabled ? SDL_Color{245, 248, 252, 255} : SDL_Color{105, 114, 126, 255};
    SDL_SetRenderDrawColor(ren, bg.r, bg.g, bg.b, bg.a);
    SDL_RenderFillRect(ren, &r);
    SDL_SetRenderDrawColor(ren, bd.r, bd.g, bd.b, bd.a);
    SDL_RenderDrawRect(ren, &r);

    if (cached_label_tex) {
        draw_cached_text_rect(ren, cached_label_tex, r, fg);
    } else {
        int text_w = measure_text_width(label, 1);
        int tx = r.x + (r.w - text_w) / 2;
        int ty = centered_text_y(r);
        draw_text(ren, tx, ty, label, fg, 1);
    }
}

static void draw_exit_button(SDL_Renderer* ren, const SDL_Rect& r, bool hover = false) {
    SDL_Rect top_half{r.x + 2, r.y + 2, r.w - 4, r.h / 2 - 1};
    SDL_Rect bot_half{r.x + 2, r.y + r.h / 2, r.w - 4, r.h - r.h / 2 - 2};
    SDL_SetRenderDrawColor(ren, hover ? 150 : 122, hover ? 34 : 24, hover ? 52 : 38, 255);
    SDL_RenderFillRect(ren, &top_half);
    SDL_SetRenderDrawColor(ren, hover ? 115 : 88, hover ? 22 : 16, hover ? 36 : 26, 255);
    SDL_RenderFillRect(ren, &bot_half);

    SDL_SetRenderDrawColor(ren, hover ? 245 : 205, hover ? 120 : 88, hover ? 140 : 108, 255);
    SDL_RenderDrawRect(ren, &r);
    SDL_Rect inner{r.x + 2, r.y + 2, r.w - 4, r.h - 4};
    SDL_SetRenderDrawColor(ren, hover ? 190 : 145, hover ? 65 : 48, hover ? 85 : 64, 255);
    SDL_RenderDrawRect(ren, &inner);

    const int pad = std::max(7, std::min(r.w, r.h) / 4);
    const int x0 = r.x + pad;
    const int y0 = r.y + pad;
    const int x1 = r.x + r.w - 1 - pad;
    const int y1 = r.y + r.h - 1 - pad;
    const int steps = std::max(1, std::max(std::abs(x1 - x0), std::abs(y1 - y0)));

    SDL_SetRenderDrawColor(ren, 252, 238, 240, 255);
    for (int i = 0; i <= steps; ++i) {
        double t = (double)i / (double)steps;
        int px1 = (int)std::llround(x0 + t * (x1 - x0));
        int py1 = (int)std::llround(y0 + t * (y1 - y0));
        int px2 = (int)std::llround(x1 + t * (x0 - x1));
        int py2 = (int)std::llround(y0 + t * (y1 - y0));

        SDL_Rect s1{px1 - 1, py1 - 1, 3, 3};
        SDL_Rect s2{px2 - 1, py2 - 1, 3, 3};
        SDL_RenderFillRect(ren, &s1);
        SDL_RenderFillRect(ren, &s2);
    }
}

// ============================================================================
// Camera selection at startup (Svbony + ZWO)
// ============================================================================

struct CameraEntry {
    ICameraBackend* backend = nullptr;
    CameraDescriptor desc{};
};

static size_t select_camera_entry(const std::vector<CameraEntry>& entries) {
    if (entries.size() <= 1) return 0;

    std::fprintf(stdout, "Found multiple cameras (%zu):\n", entries.size());
    for (size_t i = 0; i < entries.size(); ++i) {
        std::fprintf(stdout, "  [%zu] %s - %s (SN: %s)\n",
                     i, entries[i].desc.backend_name.c_str(),
                     entries[i].desc.model_name.c_str(),
                     entries[i].desc.serial_number.c_str());
    }
    std::fprintf(stdout, "Select camera index [0..%zu] (default 0): ", entries.size() - 1);
    std::fflush(stdout);

    std::string line;
    if (!std::getline(std::cin, line) || line.empty()) {
        return 0;
    }
    try {
        size_t sel = std::stoul(line);
        if (sel < entries.size()) return sel;
    } catch (...) {}
    std::fprintf(stderr, "Invalid selection, using camera [0].\n");
    return 0;
}

// ============================================================================
// main
// ============================================================================

int main() {
    // Camera SDKs selected at build time (Makefile: SVB=0 / ZWO=0).
    std::vector<std::unique_ptr<ICameraBackend>> backends;
#ifdef FASTCATCH_FLI
    backends.push_back(create_fli_backend());
#endif
#ifdef FASTCATCH_IDS
    if (platform::camera_library_available("ueye_api_64.dll")) {
        backends.push_back(create_ids_backend());
    } else {
        std::fprintf(stderr, "ueye_api_64.dll could not be loaded: IDS cameras are disabled.\n");
    }
#endif
#ifndef FASTCATCH_NO_SVB
    if (platform::camera_library_available("SVBCameraSDK.dll")) {
        backends.push_back(create_svbony_backend());
    } else {
        std::fprintf(stderr, "SVBCameraSDK.dll could not be loaded: these cameras are disabled.\n");
    }
#endif
#ifndef FASTCATCH_NO_ZWO
    if (platform::camera_library_available("ASICamera2.dll")) {
        backends.push_back(create_zwo_backend());
    } else {
        std::fprintf(stderr, "ASICamera2.dll could not be loaded: these cameras are disabled.\n");
    }
#endif

    std::vector<CameraEntry> entries;
    for (int i = 0; i < 20; ++i) {
        entries.clear();
        for (const auto& b : backends) {
            for (const auto& d : b->enumerate()) entries.push_back({b.get(), d});
        }
        if (!entries.empty()) break;
        if (i == 0) std::fprintf(stderr, "No camera found, waiting up to 10s...\n");
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    if (entries.empty()) {
        std::fprintf(stderr, "No camera found (Svbony/ZWO). Check USB / udev rules.\n");
        return 1;
    }

    size_t chosen_pos = select_camera_entry(entries);
    ICameraBackend* active_backend = entries[chosen_pos].backend;
    int chosen_idx = entries[chosen_pos].desc.index;

    CameraDeviceInfo dev{};
    bool opened = false;
    for (int attempt = 0; attempt < 5; ++attempt) {
        if (active_backend->open_camera(chosen_idx, dev)) {
            opened = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    if (!opened) {
        std::fprintf(stderr, "Failed to open camera [%s] id=%d\n",
                     entries[chosen_pos].desc.backend_name.c_str(), chosen_idx);
        return 1;
    }

    const int MAX_W = dev.width;
    const int MAX_H = dev.height;
    const bool wb_r_ok = dev.is_color && dev.wb_r_caps.ok;
    const bool wb_g_ok = dev.is_color && dev.wb_g_caps.ok;  // ZWO has no green gain
    const bool wb_b_ok = dev.is_color && dev.wb_b_caps.ok;
    const bool any_wb_ch_ok = wb_r_ok || wb_g_ok || wb_b_ok;
    const bool auto_wb_enabled = wb_r_ok || wb_b_ok;
    const bool offset_ok = dev.offset_caps.ok;
    const bool gain_ok = dev.gain_caps.ok;  // CCD cameras have none

    fs::path cfg_path = make_camera_cfg_path(dev.model_name, dev.serial_number);
    CameraConfig cfg = load_camera_config(cfg_path);

    double init_pixel_um = (cfg.loaded && cfg.pixel_size_um > 0.0)
        ? cfg.pixel_size_um
        : (dev.pixel_size_um > 0.0 ? dev.pixel_size_um : 2.9);

    RoiRect init_roi{};
    if (cfg.loaded && cfg.roi_active) {
        init_roi = normalize_roi(cfg.roi_x, cfg.roi_y,
                                 cfg.roi_x + cfg.roi_w, cfg.roi_y + cfg.roi_h,
                                 MAX_W, MAX_H, dev.roi_step_x, dev.roi_step_w, dev.roi_step_h);
    }

    int cur_w = init_roi.active ? init_roi.w : MAX_W;
    int cur_h = init_roi.active ? init_roi.h : MAX_H;

    std::fprintf(stdout, "FastCatch %s | Camera: %s [%s] (SN %s), sensor %dx%d (px %.2fum), type: %s (%s), config: %s%s\n",
                 FASTCATCH_VERSION, dev.model_name.c_str(), dev.backend_name.c_str(),
                 dev.serial_number.c_str(), MAX_W, MAX_H, init_pixel_um,
                 dev.is_color ? "COLOR" : "MONO",
                 dev.is_color ? bayer_pattern_str(dev.bayer) : "N/A",
                 cfg_path.string().c_str(), cfg.loaded ? " (loaded)" : " (defaults)");

    Shared S;
    S.frame.resize((size_t)MAX_W * MAX_H * 2);
    long init_gain = clampl(cfg.loaded ? cfg.gain : (dev.gain_caps.def ? dev.gain_caps.def : (dev.backend_name == "IDS" ? 0 : 100)), dev.gain_caps);
    long init_offset = offset_ok
        ? clampl((cfg.loaded && cfg.has_offset) ? cfg.offset : dev.offset_caps.def, dev.offset_caps)
        : 0L;
    long init_exp  = clampl(cfg.loaded ? cfg.exposure_us : 30000, dev.exp_caps);
    int init_type  = (cfg.loaded && (cfg.want_type == dev.high_raw_type ||
                                     cfg.want_type == dev.low_raw_type ||
                                     cfg.want_type == dev.default_raw_type))
                         ? cfg.want_type : dev.default_raw_type;

    S.gain.store(init_gain);
    S.offset.store(init_offset);

    const bool cooler_ok = dev.has_cooler;
    const bool target_ok = cooler_ok && dev.target_temp_caps.ok;
    const bool dew_ok = dev.has_dew_heater;
    const bool cool_row = cooler_ok || dew_ok;
    // Cameras without a cooler but with a sensor get a temperature-only row.
    double first_temp = 0.0;
    const bool temp_row = !cool_row && active_backend->get_temperature(first_temp);
    if (temp_row) {
        S.sensor_temp.store(first_temp);
        S.sensor_temp_ok.store(true);
    }
    const bool extra_row = cool_row || temp_row;
    const long init_target = target_ok
        ? clampl(cfg.cool_target > -1000 ? cfg.cool_target : 0L, dev.target_temp_caps) : 0L;
    S.target_temp.store(init_target);

    const bool usb_bw_ok = dev.usb_bw_caps.ok;
    const bool usb_speed_ok = dev.usb_speed_caps.ok;
    auto init_usb = [](long saved, const Caps& c) {
        return c.ok ? clampl(saved >= 0 ? saved : c.def, c) : 0L;
    };
    const long init_usb_bw = init_usb(cfg.usb_bw, dev.usb_bw_caps);
    const long init_usb_speed = init_usb(cfg.usb_speed, dev.usb_speed_caps);
    S.usb_bw.store(init_usb_bw);
    S.usb_speed.store(init_usb_speed);
    S.exposure_us.store(init_exp);
    S.want_type.store(init_type);
    auto init_wb = [](long saved, const Caps& c) {
        return c.ok ? clampl(saved >= 0 ? saved : c.def, c) : 0L;
    };
    const long init_wb_r = init_wb(cfg.wb_r, dev.wb_r_caps);
    const long init_wb_g = init_wb(cfg.wb_g, dev.wb_g_caps);
    const long init_wb_b = init_wb(cfg.wb_b, dev.wb_b_caps);
    S.auto_wb.store(auto_wb_enabled && cfg.auto_wb);
    S.wb_r.store(init_wb_r);
    S.wb_g.store(init_wb_g);
    S.wb_b.store(init_wb_b);
    S.wb_ver.store(1);
    S.frame_type = init_type;
    S.frame_w = cur_w;
    S.frame_h = cur_h;
    S.frame_roi = init_roi;
    S.active_roi = init_roi;
    S.roi_ver.store(1);
    S.rec_format.store(std::clamp(cfg.rec_format, (int)REC_FITS, (int)REC_AVI));
#ifdef _WIN32
    if (S.rec_format.load() == REC_FIT_FZ) S.rec_format.store(REC_FITS);
#endif
#ifdef FASTCATCH_MJPEG
    constexpr bool mjpeg_ok = true;
#else
    constexpr bool mjpeg_ok = false;
#endif
    S.avi_codec.store(mjpeg_ok ? cfg.avi_codec : (int)AVI_RAW);
    S.stop_mode.store(std::clamp(cfg.stop_mode, (int)STOP_FRAMES, (int)STOP_SECONDS));
    S.target_frames.store(cfg.target_frames);
    S.target_seconds.store(cfg.target_seconds);
    S.out_dir = cfg.out_dir;
    S.file_prefix = cfg.file_prefix;
    S.focal_mm = cfg.focal_mm;
    S.pixel_size_um = init_pixel_um;
    S.writer_queue_cap.store(compute_queue_capacity((size_t)cur_w * cur_h * type_bytes_per_pixel(init_type)));
    S.free_space_gb.store(query_free_space_gb(S.out_dir));

    MeteorDetectorConfig init_det{};
    init_det.grid_step = cfg.meteor_grid_step;
    init_det.min_active_cells = cfg.meteor_min_cells;
    init_det.min_cluster_cells = cfg.meteor_min_cluster_cells;
    init_det.diff_sigma = cfg.meteor_diff_sigma;
    init_det.min_diff_norm = cfg.meteor_min_diff_norm;
    init_det.min_bg_norm = cfg.meteor_min_bg_norm;
    init_det.hold_frames = cfg.meteor_hold_frames;
    {
        std::lock_guard<std::mutex> lk(S.cfg_m);
        S.meteor_det_cfg = init_det;
        S.meteor_pre_roll_frames = (size_t)std::max(0, cfg.meteor_pre_roll_frames);
        S.meteor_post_roll_s = cfg.meteor_post_roll_s;
        S.meteor_max_duration_s = cfg.meteor_max_duration_s;
        S.meteor_cooldown_s = cfg.meteor_cooldown_s;
    }
    S.meteor_auto_enabled.store(cfg.meteor_auto_enabled);
    S.meteor_dry_run.store(cfg.meteor_dry_run);
    S.meteor_cfg_ver.fetch_add(1);

    std::thread writer_thr(writer_loop, std::ref(S));
    std::thread cap(capture_loop, active_backend, std::cref(dev), std::ref(S));

    SDL_SetMainReady();
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        std::fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        S.quit.store(true);
        cap.join();
        { std::lock_guard<std::mutex> lk(S.wq_m); S.writer_stop = true; S.wq_cv.notify_all(); }
        writer_thr.join();
        active_backend->close_camera();
        return 1;
    }

    int tex_w = std::max(1, cur_w / 2);
    int tex_h = std::max(1, cur_h / 2);
    const int PANEL_W = 320;
    SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "linear");
    SDL_Window* win = SDL_CreateWindow("FastCatch", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                       1280 + PANEL_W, 920, SDL_WINDOW_RESIZABLE);
    SDL_Renderer* ren = win ? SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED) : nullptr;
    if (!ren && win) ren = SDL_CreateRenderer(win, -1, 0);
    std::vector<uint8_t> clip_mask;
    int clip_w = 0, clip_h = 0;
    bool tex_is_full_frame = false;   // what tex holds, not the current ROI mode
    SDL_Texture* bg_tex = nullptr;    // last full frame, shown while switching
    std::vector<uint8_t> bg_clip;
    int bg_clip_w = 0, bg_clip_h = 0;
    SDL_Texture* tex = ren ? SDL_CreateTexture(ren, SDL_PIXELFORMAT_RGB24, SDL_TEXTUREACCESS_STREAMING, tex_w, tex_h) : nullptr;
    if (!win || !ren || !tex) {
        std::fprintf(stderr, "SDL init window/renderer/texture failed: %s\n", SDL_GetError());
        S.quit.store(true);
        cap.join();
        { std::lock_guard<std::mutex> lk(S.wq_m); S.writer_stop = true; S.wq_cv.notify_all(); }
        writer_thr.join();
        active_backend->close_camera();
        if (tex) SDL_DestroyTexture(tex);
        if (ren) SDL_DestroyRenderer(ren);
        if (win) SDL_DestroyWindow(win);
        SDL_Quit();
        return 1;
    }

    SDL_Texture* help_label_tex = create_scaled_text_texture(ren, "Help", 1.35);
    SDL_Texture* panel_cache_tex = nullptr;
    int panel_cache_h = 0;

    auto recreate_texture = [&](int fw, int fh) {
        int nw = std::max(1, fw / 2);
        int nh = std::max(1, fh / 2);
        if (nw == tex_w && nh == tex_h && tex) return;
        if (tex && tex_is_full_frame) {
            if (bg_tex) SDL_DestroyTexture(bg_tex);
            bg_tex = tex;
            bg_clip = clip_mask;
            bg_clip_w = clip_w;
            bg_clip_h = clip_h;
        } else if (tex) {
            SDL_DestroyTexture(tex);
        }
        tex_is_full_frame = false;
        tex_w = nw;
        tex_h = nh;
        tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_RGB24, SDL_TEXTUREACCESS_STREAMING, tex_w, tex_h);
    };

    int rx, ry, bx, by;
    bayer_offsets(dev.bayer, rx, ry, bx, by);

    std::vector<uint8_t> disp((size_t)MAX_W * MAX_H * 2);
    std::vector<double> stretch_sample_buf;
    std::vector<double> stretch_work_buf;

    uint64_t last_seq = 0, last_cap = 0;
    int disp_type = init_type;
    RoiRect disp_roi = init_roi;
    bool have_frame = false;
    auto t_title = std::chrono::steady_clock::now();
    auto reset_bg_flash_until = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    uint64_t shown = 0, last_shown = 0;
    double cam_fps = 0.0, view_fps = 0.0;
    uint32_t title_mean = 0, title_max = 0;
    std::string title_shown;

    double zoom = std::clamp(cfg.zoom, 0.25, 8.0);
    double pan_x = cfg.pan_x, pan_y = cfg.pan_y;
    bool panning = false;
    bool shifting_roi = false;
    RoiRect roi_drag_start{};
    RoiRect roi_drag_pending{};
    int roi_anchor_sx = 0;
    int roi_anchor_sy = 0;
    SDL_Rect shift_full_rect{0, 0, 1, 1};
    bool show_crosshair = cfg.show_crosshair;
    bool show_clip = cfg.show_clip;
    ClipColor clip_color = (ClipColor)std::clamp(cfg.clip_color, 0, (int)CLIP_COLOR_COUNT - 1);
    bool show_help = false;
    PreviewMode preview_mode = (PreviewMode)std::clamp(cfg.preview_mode, 0, (int)PREV_COUNT - 1);

    RawStretchParams full_stretch_params{};
    PreviewMode full_stretch_mode = PREV_LINEAR;
    int full_stretch_type = -1;

    auto last_awb_tp = std::chrono::steady_clock::now();

    bool selecting_roi = false;
    int roi_drag_start_x = 0, roi_drag_start_y = 0;
    int roi_drag_cur_x = 0, roi_drag_cur_y = 0;
    SDL_Rect last_full_rect{0, 0, 1, 1};
    SDL_Rect last_dst_rect{0, 0, 1, 1};

    ExpRangeId cur_exp_range = (cfg.exp_range >= 0 && cfg.exp_range < EXP_RANGE_COUNT)
                                   ? (ExpRangeId)cfg.exp_range
                                   : pick_range_for_exposure(init_exp);
    long r0_min = range_min_us(cur_exp_range, dev.exp_caps);
    long r0_max = range_max_us(cur_exp_range, dev.exp_caps);

    Slider sl_exp{ {0, 0, 185, 24}, (double)r0_min, (double)std::max(r0_min + 1L, r0_max),
                   (double)std::max(r0_min, std::min(r0_max, init_exp)), false, false };
    TextBox tb_exp{ {0, 0, 105, 24}, std::to_string(exp_us_to_range_units(init_exp, cur_exp_range, dev.exp_caps)), false, true };

    Slider sl_gain{ {0, 0, 128, 20}, (double)dev.gain_caps.min,
                    (double)std::max<long>(dev.gain_caps.min + 1, dev.gain_caps.max),
                    gain_ok ? (double)init_gain : 0.0, false, false };
    TextBox tb_gain{ {0, 0, 56, 20}, gain_ok ? std::to_string(init_gain) : "n/a", false, gain_ok };
    int offset_label_x = 0, offset_label_y = 0;
    TextBox tb_offset{ {0, 0, 52, 20}, offset_ok ? std::to_string(init_offset) : "n/a", false, offset_ok };
    TextBox tb_cool{ {0, 0, 44, 20}, target_ok ? std::to_string(init_target) : "-", false, target_ok };
    SDL_Rect btn_cool{}, btn_dew{};
    int temp_row_y = 0;

    Slider sl_wb_r{ {0, 0, 215, 20}, (double)dev.wb_r_caps.min,
                    (double)std::max(dev.wb_r_caps.min + 1, dev.wb_r_caps.max), (double)init_wb_r, false, false };
    Slider sl_usb_bw{ {0, 0, 100, 17}, (double)dev.usb_bw_caps.min,
                      (double)std::max(dev.usb_bw_caps.min + 1, dev.usb_bw_caps.max), (double)init_usb_bw, false, false };
    Slider sl_usb_speed{ {0, 0, 46, 17}, (double)dev.usb_speed_caps.min,
                         (double)std::max(dev.usb_speed_caps.min + 1, dev.usb_speed_caps.max), (double)init_usb_speed, false, false };
    auto apply_usb = [&]() {
        if (usb_bw_ok) {
            S.usb_bw.store(std::llround(sl_usb_bw.val));
            sl_usb_bw.val = (double)S.usb_bw.load();
        }
        if (usb_speed_ok) {
            S.usb_speed.store(std::llround(sl_usb_speed.val));
            sl_usb_speed.val = (double)S.usb_speed.load();  // snap to whole steps
        }
    };
    Slider sl_wb_g{ {0, 0, 215, 20}, (double)dev.wb_g_caps.min,
                    (double)std::max(dev.wb_g_caps.min + 1, dev.wb_g_caps.max), (double)init_wb_g, false, false };
    Slider sl_wb_b{ {0, 0, 215, 20}, (double)dev.wb_b_caps.min,
                    (double)std::max(dev.wb_b_caps.min + 1, dev.wb_b_caps.max), (double)init_wb_b, false, false };

    TextBox tb_dir{ {0, 0, 276, 22}, S.out_dir, false, true };
    TextBox tb_prefix{ {0, 0, 196, 22}, S.file_prefix, false, true };
    char focal_init[32], pixel_init[32], limit_init[32];
    std::snprintf(focal_init, sizeof(focal_init), "%.1f", S.focal_mm);
    std::snprintf(pixel_init, sizeof(pixel_init), "%.2f", S.pixel_size_um);
    if (S.stop_mode.load() == STOP_FRAMES) {
        std::snprintf(limit_init, sizeof(limit_init), "%ld", S.target_frames.load());
    } else {
        std::snprintf(limit_init, sizeof(limit_init), "%.1f", S.target_seconds.load());
    }
    TextBox tb_focal{ {0, 0, 134, 22}, focal_init, false, true };
    TextBox tb_pixel{ {0, 0, 134, 22}, pixel_init, false, true };
    TextBox tb_limit{ {0, 0, 114, 24}, limit_init, false, true };

    Slider sl_m_preroll{ {0, 0, 205, 18}, 0.0, 30.0, (double)cfg.meteor_pre_roll_frames, false, false };
    Slider sl_m_postroll{ {0, 0, 205, 18}, 0.5, 10.0, cfg.meteor_post_roll_s, false, false };
    Slider sl_m_sigma{ {0, 0, 205, 18}, 2.0, 12.0, cfg.meteor_diff_sigma, false, false };
    Slider sl_m_cells{ {0, 0, 205, 18}, 1.0, 16.0, (double)cfg.meteor_min_cells, false, false };

    SDL_Rect btn_exp_range[EXP_RANGE_COUNT]{};
    SDL_Rect btn_hi{}, btn_lo{};
    SDL_Rect btn_auto_wb{}, btn_wb_reset{};
    int wb_header_y = 0;
    SDL_Rect rec_box{};
    SDL_Rect btn_fits{}, btn_fz{}, btn_ser{}, btn_avi{};
    SDL_Rect btn_avi_raw{}, btn_avi_min{}, btn_avi_max{};
    int prefix_label_x = 0, prefix_label_y = 0;
    SDL_Rect btn_stop_frames{}, btn_stop_sec{};
    SDL_Rect btn_start{}, btn_stop{};
    SDL_Rect meteor_box{};
    SDL_Rect btn_meteor_auto{}, btn_meteor_dry{}, btn_meteor_reset{};
    SDL_Rect btn_crosshair{};
    SDL_Rect btn_clip{}, btn_clip_g{}, btn_clip_r{}, btn_clip_b{};
    SDL_Rect btn_prev_l{}, btn_prev_s{}, btn_prev_a{};
    int prev_label_x = 0;
    int prev_label_y = 0;
    SDL_Rect btn_help{};
    SDL_Rect btn_exit{};

    auto push_meteor_config_from_ui = [&]() {
        int pre_f = (int)std::llround(sl_m_preroll.val);
        double post_s = std::round(sl_m_postroll.val * 10.0) / 10.0;
        double sig = std::round(sl_m_sigma.val * 10.0) / 10.0;
        int cells = (int)std::llround(sl_m_cells.val);
        {
            std::lock_guard<std::mutex> lk(S.cfg_m);
            S.meteor_det_cfg.min_active_cells = cells;
            S.meteor_det_cfg.min_cluster_cells = std::clamp(std::min(cells, S.meteor_det_cfg.min_cluster_cells), 1, cells);
            S.meteor_det_cfg.diff_sigma = sig;
            S.meteor_pre_roll_frames = (size_t)std::max(0, pre_f);
            S.meteor_post_roll_s = post_s;
        }
        S.meteor_cfg_ver.fetch_add(1);
    };

    auto save_current_config = [&]() {
        CameraConfig out_cfg;
        out_cfg.gain = S.gain.load();
        out_cfg.cool_target = target_ok ? S.target_temp.load() : cfg.cool_target;
        out_cfg.usb_bw = usb_bw_ok ? S.usb_bw.load() : -1;
        out_cfg.usb_speed = usb_speed_ok ? S.usb_speed.load() : -1;
        out_cfg.offset = S.offset.load();
        out_cfg.has_offset = offset_ok;
        out_cfg.exposure_us = S.exposure_us.load();
        out_cfg.want_type = S.want_type.load();
        out_cfg.rec_format = S.rec_format.load();
        out_cfg.avi_codec = S.avi_codec.load();
        out_cfg.stop_mode = S.stop_mode.load();
        out_cfg.target_frames = S.target_frames.load();
        out_cfg.target_seconds = S.target_seconds.load();
        {
            std::lock_guard<std::mutex> lk(S.cfg_m);
            out_cfg.out_dir = S.out_dir;
            out_cfg.file_prefix = S.file_prefix;
            out_cfg.focal_mm = S.focal_mm;
            out_cfg.pixel_size_um = S.pixel_size_um;
            out_cfg.roi_x = S.active_roi.x;
            out_cfg.roi_y = S.active_roi.y;
            out_cfg.roi_w = S.active_roi.w;
            out_cfg.roi_h = S.active_roi.h;
            out_cfg.roi_active = S.active_roi.active;
            out_cfg.meteor_grid_step = S.meteor_det_cfg.grid_step;
            out_cfg.meteor_min_cells = S.meteor_det_cfg.min_active_cells;
            out_cfg.meteor_min_cluster_cells = S.meteor_det_cfg.min_cluster_cells;
            out_cfg.meteor_diff_sigma = S.meteor_det_cfg.diff_sigma;
            out_cfg.meteor_min_diff_norm = S.meteor_det_cfg.min_diff_norm;
            out_cfg.meteor_min_bg_norm = S.meteor_det_cfg.min_bg_norm;
            out_cfg.meteor_hold_frames = S.meteor_det_cfg.hold_frames;
            out_cfg.meteor_pre_roll_frames = (int)S.meteor_pre_roll_frames;
            out_cfg.meteor_post_roll_s = S.meteor_post_roll_s;
            out_cfg.meteor_max_duration_s = S.meteor_max_duration_s;
            out_cfg.meteor_cooldown_s = S.meteor_cooldown_s;
        }
        out_cfg.meteor_auto_enabled = S.meteor_auto_enabled.load();
        out_cfg.meteor_dry_run = S.meteor_dry_run.load();
        out_cfg.show_crosshair = show_crosshair;
        out_cfg.show_clip = show_clip;
        out_cfg.clip_color = (int)clip_color;
        out_cfg.preview_mode = (int)preview_mode;
        out_cfg.auto_wb = S.auto_wb.load();
        out_cfg.wb_r = S.wb_r.load();
        out_cfg.wb_g = S.wb_g.load();
        out_cfg.wb_b = S.wb_b.load();
        out_cfg.zoom = zoom;
        out_cfg.pan_x = pan_x;
        out_cfg.pan_y = pan_y;
        out_cfg.exp_range = (int)cur_exp_range;
        save_camera_config(cfg_path, out_cfg);
    };

    auto max_zoom_for_roi = [&](bool is_roi_active) -> double {
        return is_roi_active ? 8.0 : 4.0;
    };

    auto compute_full_rect = [&](int view_w, int view_h) -> SDL_Rect {
        int full_pw = std::max(1, MAX_W / 2);
        int full_ph = std::max(1, MAX_H / 2);
        double full_base = std::min((double)view_w / full_pw, (double)view_h / full_ph);
        double full_scale = full_base * zoom;
        int fw = std::max(1, (int)std::llround(full_pw * full_scale));
        int fh = std::max(1, (int)std::llround(full_ph * full_scale));
        int fx = (int)std::llround(view_w * 0.5 + pan_x - fw * 0.5);
        int fy = (int)std::llround(view_h * 0.5 + pan_y - fh * 0.5);
        return SDL_Rect{ fx, fy, fw, fh };
    };

    auto roi_subrect_in_full = [&](const RoiRect& r, const SDL_Rect& full_rect) -> SDL_Rect {
        if (!r.active || r.w <= 0 || r.h <= 0 || MAX_W <= 0 || MAX_H <= 0) {
            return full_rect;
        }
        int x0 = full_rect.x + (int)std::llround(((double)r.x / (double)MAX_W) * full_rect.w);
        int y0 = full_rect.y + (int)std::llround(((double)r.y / (double)MAX_H) * full_rect.h);
        int x1 = full_rect.x + (int)std::llround(((double)(r.x + r.w) / (double)MAX_W) * full_rect.w);
        int y1 = full_rect.y + (int)std::llround(((double)(r.y + r.h) / (double)MAX_H) * full_rect.h);
        return SDL_Rect{ x0, y0, std::max(1, x1 - x0), std::max(1, y1 - y0) };
    };

    auto apply_roi = [&](const RoiRect& next_roi) {
        {
            std::lock_guard<std::mutex> lk(S.cfg_m);
            S.active_roi = next_roi;
            if (next_roi.active) {
                S.status_msg = "ROI " + std::to_string(next_roi.w) + "x" + std::to_string(next_roi.h) +
                               " @" + std::to_string(next_roi.x) + "," + std::to_string(next_roi.y);
            } else {
                S.status_msg = "Full frame ROI";
            }
        }
        double cap_z = max_zoom_for_roi(next_roi.active);
        if (zoom > cap_z) zoom = cap_z;
        S.roi_drop_frames.store(0);
        S.roi_ver.fetch_add(1);
    };

    auto refresh_exp_textbox = [&](long exp_us) {
        if (!tb_exp.active) {
            tb_exp.text = std::to_string(exp_us_to_range_units(exp_us, cur_exp_range, dev.exp_caps));
        }
    };

    auto sync_exp_slider_to_range = [&](ExpRangeId r) {
        cur_exp_range = r;
        long rmin = range_min_us(r, dev.exp_caps);
        long rmax = range_max_us(r, dev.exp_caps);
        sl_exp.min_v = (double)rmin;
        sl_exp.max_v = (double)std::max(rmin + 1L, rmax);
        sl_exp.log_scale = false;
        long cur_ex = S.exposure_us.load();
        sl_exp.val = (double)std::max(rmin, std::min(rmax, cur_ex));
        refresh_exp_textbox(cur_ex);
    };

    auto quantize_to_range = [&](long raw_us, ExpRangeId r) -> long {
        const auto& spec = EXP_RANGES[(int)r];
        long rmin = range_min_us(r, dev.exp_caps);
        long rmax = range_max_us(r, dev.exp_caps);
        long step = std::max(1L, spec.unit_us);
        long q = to_long_sat((((int64_t)raw_us + step / 2) / step) * step);
        return std::max(rmin, std::min(rmax, q));
    };

    auto apply_exposure = [&](long v, bool follow_range = true) {
        v = clampl(v, dev.exp_caps);
        S.exposure_us.store(v);
        if (follow_range) cur_exp_range = pick_range_for_exposure(v);
        long rmin = range_min_us(cur_exp_range, dev.exp_caps);
        long rmax = range_max_us(cur_exp_range, dev.exp_caps);
        sl_exp.min_v = (double)rmin;
        sl_exp.max_v = (double)std::max(rmin + 1L, rmax);
        sl_exp.log_scale = false;
        sl_exp.val = (double)std::max(rmin, std::min(rmax, v));
        refresh_exp_textbox(v);
    };

    auto apply_gain = [&](long v) {
        if (!gain_ok) return;
        v = clampl(v, dev.gain_caps);
        S.gain.store(v);
        sl_gain.val = (double)v;
        if (!tb_gain.active) tb_gain.text = std::to_string(v);
    };

    auto apply_offset = [&](long v) {
        if (!offset_ok) return;
        v = clampl(v, dev.offset_caps);
        S.offset.store(v);
        if (!tb_offset.active) tb_offset.text = std::to_string(v);
    };

    auto apply_target = [&](long v) {
        if (!target_ok) return;
        S.target_temp.store(clampl(v, dev.target_temp_caps));
    };

    auto apply_manual_wb = [&](double r, double g, double b) {
        const long lr = wb_r_ok ? clampl(std::lround(r), dev.wb_r_caps) : 0L;
        const long lg = wb_g_ok ? clampl(std::lround(g), dev.wb_g_caps) : 0L;
        const long lb = wb_b_ok ? clampl(std::lround(b), dev.wb_b_caps) : 0L;
        S.auto_wb.store(false);
        S.wb_r.store(lr);
        S.wb_g.store(lg);
        S.wb_b.store(lb);
        sl_wb_r.val = (double)lr;
        sl_wb_g.val = (double)lg;
        sl_wb_b.val = (double)lb;
        S.wb_ver.fetch_add(1);
    };

    auto commit_textbox = [&](TextBox& tb) {
        if (&tb == &tb_exp) {
            if (!tb.text.empty()) {
                try {
                    long units = std::stol(tb.text);
                    apply_exposure(range_units_to_exp_us(units, cur_exp_range, dev.exp_caps), false);
                } catch (...) {}
            }
            tb.text = std::to_string(exp_us_to_range_units(S.exposure_us.load(), cur_exp_range, dev.exp_caps));
        } else if (&tb == &tb_gain) {
            if (!tb.text.empty()) {
                try { apply_gain(std::stol(tb.text)); } catch (...) {}
            }
            tb.text = gain_ok ? std::to_string(S.gain.load()) : "n/a";
        } else if (&tb == &tb_offset) {
            if (offset_ok && !tb.text.empty()) {
                try { apply_offset(std::stol(tb.text)); } catch (...) {}
            }
            tb.text = offset_ok ? std::to_string(S.offset.load()) : "n/a";
        } else if (&tb == &tb_cool) {
            if (target_ok && !tb.text.empty()) {
                try { apply_target(std::stol(tb.text)); } catch (...) {}
            }
            tb.text = target_ok ? std::to_string(S.target_temp.load()) : "-";
        } else if (&tb == &tb_dir) {
            std::lock_guard<std::mutex> lk(S.cfg_m);
            S.out_dir = tb.text;
            S.free_space_gb.store(query_free_space_gb(S.out_dir));
        } else if (&tb == &tb_prefix) {
            std::string clean = sanitize_prefix(tb.text);
            tb.text = clean;
            std::lock_guard<std::mutex> lk(S.cfg_m);
            S.file_prefix = clean;
        } else if (&tb == &tb_focal) {
            if (!tb.text.empty()) {
                try {
                    double f = std::max(0.0, std::stod(tb.text));
                    std::lock_guard<std::mutex> lk(S.cfg_m);
                    S.focal_mm = f;
                } catch (...) {}
            }
        } else if (&tb == &tb_pixel) {
            if (!tb.text.empty()) {
                try {
                    double p = std::max(0.0, std::stod(tb.text));
                    std::lock_guard<std::mutex> lk(S.cfg_m);
                    S.pixel_size_um = p;
                } catch (...) {}
            }
        } else if (&tb == &tb_limit) {
            if (S.stop_mode.load() == STOP_FRAMES) {
                if (!tb.text.empty()) {
                    try {
                        long f = std::max<long>(1, std::stol(tb.text));
                        S.target_frames.store(f);
                        tb.text = std::to_string(f);
                    } catch (...) {}
                }
            } else {
                if (!tb.text.empty()) {
                    try {
                        double sec = std::max(0.1, std::stod(tb.text));
                        S.target_seconds.store(sec);
                    } catch (...) {}
                }
            }
        }
    };

    auto clear_focus = [&]() {
        if (tb_exp.active)    { tb_exp.active = false; commit_textbox(tb_exp); }
        if (tb_gain.active)   { tb_gain.active = false; commit_textbox(tb_gain); }
        if (tb_offset.active) { tb_offset.active = false; commit_textbox(tb_offset); }
        if (tb_cool.active)   { tb_cool.active = false; commit_textbox(tb_cool); }
        if (tb_dir.active)    { tb_dir.active = false; commit_textbox(tb_dir); }
        if (tb_prefix.active) { tb_prefix.active = false; commit_textbox(tb_prefix); }
        if (tb_focal.active)  { tb_focal.active = false; commit_textbox(tb_focal); }
        if (tb_pixel.active)  { tb_pixel.active = false; commit_textbox(tb_pixel); }
        if (tb_limit.active)  { tb_limit.active = false; commit_textbox(tb_limit); }
        SDL_StopTextInput();
    };

    auto focus_textbox = [&](TextBox& tb) {
        if (!tb.enabled) return;
        clear_focus();
        tb.active = true;
        SDL_StartTextInput();
    };

    auto any_textbox_active = [&]() {
        return tb_exp.active || tb_gain.active || tb_offset.active || tb_cool.active || tb_dir.active ||
               tb_prefix.active || tb_focal.active || tb_pixel.active || tb_limit.active;
    };

    auto layout_panel = [&](int win_w, int win_h) {
        int px = win_w - PANEL_W + 12;
        int y = 24;

        const int sq = 24;
        const int sq_gap = 4;
        const int prev_block_w = sq * 3 + sq_gap * 2;
        const int top_gap = 8;
        int avail_ch_w = std::max(80, 296 - prev_block_w - top_gap);
        int ch_w = std::max(72, (avail_ch_w * 5) / 6);
        btn_crosshair = { px, y, ch_w, sq };
        prev_label_y = 6;
        int prev_y = y;
        btn_prev_l = { px + 296 - prev_block_w,                    prev_y, sq, sq };
        btn_prev_s = { px + 296 - prev_block_w + sq + sq_gap,        prev_y, sq, sq };
        btn_prev_a = { px + 296 - prev_block_w + (sq + sq_gap) * 2,  prev_y, sq, sq };
        const char* prev_lbl = "Preview type";
        int prev_lbl_w = measure_text_width(prev_lbl, 1);
        prev_label_x = std::max(px + 2, btn_prev_a.x + sq - prev_lbl_w);
        const int tight = extra_row ? 1 : 0;  // make room for the cooling/temperature row
        y += 30 - 2 * tight;

        const int clip_sq = 24;
        const int clip_gap = 4;
        btn_clip   = { px, y, 86, clip_sq };
        btn_clip_g = { px + 296 - (clip_sq * 3 + clip_gap * 2),                   y, clip_sq, clip_sq };
        btn_clip_r = { px + 296 - (clip_sq * 3 + clip_gap * 2) + clip_sq + clip_gap, y, clip_sq, clip_sq };
        btn_clip_b = { px + 296 - (clip_sq * 3 + clip_gap * 2) + (clip_sq + clip_gap) * 2, y, clip_sq, clip_sq };
        y += 32 - 3 * tight;

        y += 15;
        const int gap = 4;
        const int w3 = (296 - gap * 2) / 3;
        btn_exp_range[0] = { px,                  y, w3, 20 };
        btn_exp_range[1] = { px + w3 + gap,       y, w3, 20 };
        btn_exp_range[2] = { px + (w3 + gap) * 2, y, 296 - (w3 + gap) * 2, 20 };
        y += 22;
        const int w2 = (296 - gap) / 2;
        btn_exp_range[3] = { px,            y, w2, 20 };
        btn_exp_range[4] = { px + w2 + gap, y, 296 - (w2 + gap), 20 };
        y += 22;

        sl_exp.track = { px,       y, 185, 20 };
        tb_exp.rect  = { px + 191, y, 105, 20 };
        y += 26;

        y += 15;
        const int off_box_w = 50;
        const int off_lbl_w = measure_text_width("offset", 1);
        const int gain_box_w = 54;
        tb_offset.rect = { px + 296 - off_box_w, y, off_box_w, 20 };
        offset_label_x = tb_offset.rect.x - off_lbl_w - 5;
        offset_label_y = y + 2;
        tb_gain.rect = { offset_label_x - gain_box_w - 6, y, gain_box_w, 20 };
        sl_gain.track = { px, y, std::max(60, tb_gain.rect.x - px - 6), 20 };
        y += 26;

        y += 15;
        btn_hi = { px,       y, 144, 23 };
        btn_lo = { px + 152, y, 144, 23 };
        y += 30 - 3 * tight;

        wb_header_y = y;
        btn_auto_wb  = { px + 132, y - 2, 92, 20 };
        btn_wb_reset = { px + 228, y - 2, 68, 20 };
        y += 21;
        sl_wb_r.track = { px + 22, y, 215, 17 }; y += 19;
        sl_wb_g.track = { px + 22, y, 215, 17 }; y += 19;
        sl_wb_b.track = { px + 22, y, 215, 17 }; y += 21;
        sl_usb_bw.track    = { px + 38,  y, 100, 17 };
        sl_usb_speed.track = { px + 228, y, 46, 17 }; y += 23;
        if (cool_row) {
            btn_cool     = { px,       y, 46, 20 };
            tb_cool.rect = { px + 50,  y, 44, 20 };
            btn_dew      = { px + 252, y, 44, 20 };
            y += 23;
        } else if (temp_row) {
            temp_row_y = y;
            y += 23;
        }

        int box_x = px;
        int box_w = 296;
        int box_top = y;
        int iy = box_top + 38;

#ifdef _WIN32  // no FIT.FZ on Windows
        btn_fits = { box_x + 10,  iy, 89, 22 };
        btn_fz   = { 0, 0, 0, 0 };
        btn_ser  = { box_x + 103, iy, 89, 22 };
        btn_avi  = { box_x + 196, iy, 90, 22 };
#else
        btn_fits = { box_x + 10,  iy, 66, 22 };
        btn_fz   = { box_x + 80,  iy, 66, 22 };
        btn_ser  = { box_x + 150, iy, 66, 22 };
        btn_avi  = { box_x + 220, iy, 66, 22 };
#endif
        iy += 26;
        btn_avi_raw = { box_x + 10,  iy, 89, 20 };
        btn_avi_min = { box_x + 103, iy, 89, 20 };
        btn_avi_max = { box_x + 196, iy, 90, 20 };
        iy += 40;

        tb_dir.rect = { box_x + 10, iy, box_w - 20, 20 };
        iy += 27;

        prefix_label_x = box_x + 10;
        prefix_label_y = iy + 2;
        int pfx_lbl_w = measure_text_width("Prefix:", 1);
        int pfx_x = prefix_label_x + pfx_lbl_w + 8;
        tb_prefix.rect = { pfx_x, iy, std::max(80, (box_x + box_w - 10) - pfx_x), 20 };
        iy += 42;

        tb_focal.rect = { box_x + 10,  iy, 134, 20 };
        tb_pixel.rect = { box_x + 152, iy, 134, 20 };
        iy += 43;

        btn_stop_frames = { box_x + 10,  iy, 72,  22 };
        btn_stop_sec    = { box_x + 86,  iy, 68,  22 };
        tb_limit.rect   = { box_x + 160, iy, 126, 22 };
        iy += 28;

        btn_start = { box_x + 10,  iy, 134, 26 };
        btn_stop  = { box_x + 152, iy, 134, 26 };
        iy += 32;

        rec_box = { box_x, box_top, box_w, iy - box_top };

        int m_top = rec_box.y + rec_box.h + 6;
        int my = m_top + 26;
        const int m_gap = 4;
        const int m_auto_w = 96;
        const int m_dry_w  = 76;
        const int m_rst_w  = (box_w - 20) - m_auto_w - m_dry_w - m_gap * 2;
        btn_meteor_auto  = { box_x + 10,                               my, m_auto_w, 21 };
        btn_meteor_dry   = { box_x + 10 + m_auto_w + m_gap,            my, m_dry_w,  21 };
        btn_meteor_reset = { box_x + 10 + m_auto_w + m_dry_w + m_gap * 2, my, m_rst_w, 21 };
        my += 26;

        sl_m_preroll.track  = { box_x + 76, my, 172, 16 }; my += 19;
        sl_m_postroll.track = { box_x + 76, my, 172, 16 }; my += 19;
        sl_m_sigma.track    = { box_x + 76, my, 172, 16 }; my += 19;
        sl_m_cells.track    = { box_x + 76, my, 172, 16 }; my += 22;
        my += 34;

        meteor_box = { box_x, m_top, box_w, my - m_top };

        int info_end_y = meteor_box.y + meteor_box.h + 56;
        const int bottom_h = extra_row ? 28 : 36;
        const int help_w = 112;
        int bottom_y = std::max(info_end_y + 8, win_h - bottom_h - (extra_row ? 8 : 12));
        btn_help = { px, bottom_y, help_w, bottom_h };
        btn_exit = { px + box_w - bottom_h, bottom_y, bottom_h, bottom_h };
    };

    auto rebuild_panel_cache = [&](int win_w, int win_h) {
        if (panel_cache_tex && panel_cache_h == win_h) return;
        if (panel_cache_tex) SDL_DestroyTexture(panel_cache_tex);
        panel_cache_tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_RGBA8888,
                                            SDL_TEXTUREACCESS_TARGET, PANEL_W, win_h);
        panel_cache_h = win_h;
        if (!panel_cache_tex) return;

        SDL_Texture* prev_t = SDL_GetRenderTarget(ren);
        SDL_SetRenderTarget(ren, panel_cache_tex);
        SDL_SetRenderDrawColor(ren, 22, 26, 32, 255);
        SDL_RenderClear(ren);
        SDL_SetRenderDrawColor(ren, 48, 55, 66, 255);
        SDL_RenderDrawLine(ren, 0, 0, 0, win_h);

        const int ox = -(win_w - PANEL_W);
        auto shift_rect = [&](SDL_Rect r) { r.x += ox; return r; };

        draw_text(ren, prev_label_x + ox, prev_label_y, "Preview type", {190, 205, 220, 255});
        draw_text(ren, 12, sl_gain.track.y - 17, "Gain:");
        draw_text(ren, offset_label_x + ox, offset_label_y, "offset",
                  offset_ok ? SDL_Color{205, 215, 225, 255} : SDL_Color{105, 114, 126, 255});
        draw_text(ren, 12, btn_hi.y - 17, "RAW Bit Depth:");
        draw_text(ren, 12, wb_header_y, "White Bal:", dev.is_color ? SDL_Color{215, 225, 235, 255} : SDL_Color{105, 114, 126, 255});

        SDL_Rect rb = shift_rect(rec_box);
        SDL_SetRenderDrawColor(ren, 27, 32, 40, 255);
        SDL_RenderFillRect(ren, &rb);
        SDL_SetRenderDrawColor(ren, 74, 88, 108, 255);
        SDL_RenderDrawRect(ren, &rb);
        draw_text(ren, rb.x + 10, rb.y + 6, "Recording", {185, 210, 235, 255});
        draw_text(ren, btn_fits.x + ox, btn_fits.y - 17, "Format:");
        draw_text(ren, tb_dir.rect.x + ox, tb_dir.rect.y - 18, "Save Dir:");
        draw_text(ren, prefix_label_x + ox, prefix_label_y, "Prefix:");
        draw_text(ren, tb_focal.rect.x + ox, tb_focal.rect.y - 18, "Focal (mm):");
        draw_text(ren, tb_pixel.rect.x + ox, tb_pixel.rect.y - 18, "Pixel (um):");
        draw_text(ren, btn_stop_frames.x + ox, btn_stop_frames.y - 18, "Stop By:");

        SDL_Rect mb = shift_rect(meteor_box);
        SDL_SetRenderDrawColor(ren, 26, 33, 42, 255);
        SDL_RenderFillRect(ren, &mb);
        SDL_SetRenderDrawColor(ren, 74, 98, 118, 255);
        SDL_RenderDrawRect(ren, &mb);
        draw_text(ren, mb.x + 10, mb.y + 6, "Meteors", {195, 220, 240, 255});
        draw_text(ren, mb.x + 10, sl_m_preroll.track.y, "Pre", {195, 205, 215, 255});
        draw_text(ren, mb.x + 10, sl_m_postroll.track.y, "Post", {195, 205, 215, 255});
        draw_text(ren, mb.x + 10, sl_m_sigma.track.y, "Sig", {195, 205, 215, 255});
        draw_text(ren, mb.x + 10, sl_m_cells.track.y, "Cell", {195, 205, 215, 255});

        SDL_SetRenderTarget(ren, prev_t);
    };

    auto screen_to_sensor_coord = [&](int mx, int my, int view_w, int view_h, int& sx, int& sy) {
        SDL_Rect fr = compute_full_rect(view_w, view_h);
        double fx = ((double)(mx - fr.x) / (double)std::max(1, fr.w)) * (double)MAX_W;
        double fy = ((double)(my - fr.y) / (double)std::max(1, fr.h)) * (double)MAX_H;
        sx = std::clamp((int)std::floor(fx), 0, MAX_W);
        sy = std::clamp((int)std::floor(fy), 0, MAX_H);
    };

    auto commit_roi_shift = [&]() {
        shifting_roi = false;
        RoiRect final_roi = roi_drag_pending;
        final_roi.active = (final_roi.x > 0 || final_roi.y > 0 ||
                            final_roi.w < MAX_W || final_roi.h < MAX_H);
        apply_roi(final_roi);
    };

    auto cancel_roi_shift = [&]() {
        shifting_roi = false;
        apply_roi(roi_drag_start);
    };

    char hi_label[32], lo_label[32];
    std::snprintf(hi_label, sizeof(hi_label), "%s (Hi)", type_name(dev.high_raw_type));
    std::snprintf(lo_label, sizeof(lo_label), "%s (Lo)", type_name(dev.low_raw_type));

    bool run = true;
    while (run) {
        int win_w = 1280 + PANEL_W, win_h = 920;
        SDL_GetWindowSize(win, &win_w, &win_h);
        int view_w = std::max(200, win_w - PANEL_W);
        int view_h = std::max(200, win_h);
        layout_panel(win_w, win_h);
        rebuild_panel_cache(win_w, win_h);

        if (shifting_roi && (SDL_GetModState() & KMOD_CTRL) == 0) {
            commit_roi_shift();
        }

        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) {
                clear_focus();
                save_current_config();
                run = false;
            }

            if (e.type == SDL_TEXTINPUT && any_textbox_active()) {
                TextBox* act = tb_exp.active    ? &tb_exp
                             : tb_gain.active   ? &tb_gain
                             : tb_offset.active ? &tb_offset
                             : tb_cool.active   ? &tb_cool
                             : tb_dir.active    ? &tb_dir
                             : tb_prefix.active ? &tb_prefix
                             : tb_focal.active  ? &tb_focal
                             : tb_pixel.active  ? &tb_pixel
                                                : &tb_limit;
                for (const char* p = e.text.text; *p; ++p) {
                    unsigned char ch = (unsigned char)*p;
                    if (act == &tb_exp || act == &tb_gain) {
                        if (std::isdigit(ch)) act->text.push_back((char)ch);
                    } else if (act == &tb_offset || act == &tb_cool) {
                        if (std::isdigit(ch) || (ch == '-' && act->text.empty())) act->text.push_back((char)ch);
                    } else if (act == &tb_prefix) {
                        if (std::isalnum(ch) || ch == '_' || ch == '-') act->text.push_back((char)ch);
                    } else if (act == &tb_focal || act == &tb_pixel) {
                        if (std::isdigit(ch) || ch == '.') act->text.push_back((char)ch);
                    } else if (act == &tb_limit) {
                        if (std::isdigit(ch) || (S.stop_mode.load() == STOP_SECONDS && ch == '.')) act->text.push_back((char)ch);
                    } else {
                        if (ch >= 32 && ch < 127) act->text.push_back((char)ch);
                    }
                }
            }

            if (e.type == SDL_MOUSEWHEEL) {
                int mx = 0, my = 0;
                SDL_GetMouseState(&mx, &my);
                if (mx < view_w && !show_help) {
                    RoiRect cur_roi{};
                    {
                        std::lock_guard<std::mutex> lk(S.cfg_m);
                        cur_roi = S.active_roi;
                    }
                    int full_pw = std::max(1, MAX_W / 2);
                    int full_ph = std::max(1, MAX_H / 2);
                    double full_base = std::min((double)view_w / full_pw, (double)view_h / full_ph);
                    double old_scale = full_base * zoom;

                    double full_cx = view_w * 0.5 + pan_x;
                    double full_cy = view_h * 0.5 + pan_y;
                    double sensor_x = (mx - full_cx) / std::max(1e-6, old_scale) + full_pw * 0.5;
                    double sensor_y = (my - full_cy) / std::max(1e-6, old_scale) + full_ph * 0.5;

                    int steps = e.wheel.y;
                    if (e.wheel.direction == SDL_MOUSEWHEEL_FLIPPED) steps = -steps;
                    double z_max = max_zoom_for_roi(cur_roi.active && !shifting_roi);
                    zoom = std::clamp(zoom * std::pow(1.15, (double)steps), 0.25, z_max);

                    double new_scale = full_base * zoom;
                    pan_x = mx - view_w * 0.5 - (sensor_x - full_pw * 0.5) * new_scale;
                    pan_y = my - view_h * 0.5 - (sensor_y - full_ph * 0.5) * new_scale;
                }
            }

            if (e.type == SDL_MOUSEBUTTONDOWN) {
                int mx = e.button.x, my = e.button.y;
                if (e.button.button == SDL_BUTTON_RIGHT && mx < view_w && !show_help) {
                    clear_focus();
                    selecting_roi = true;
                    roi_drag_start_x = mx;
                    roi_drag_start_y = my;
                    roi_drag_cur_x = mx;
                    roi_drag_cur_y = my;
                    continue;
                }

                if (e.button.button == SDL_BUTTON_LEFT) {
                    if (point_in(mx, my, tb_exp.rect))    { focus_textbox(tb_exp); continue; }
                    if (point_in(mx, my, tb_gain.rect))   { focus_textbox(tb_gain); continue; }
                    if (point_in(mx, my, tb_offset.rect)) { focus_textbox(tb_offset); continue; }
                    if (cool_row && point_in(mx, my, tb_cool.rect)) { focus_textbox(tb_cool); continue; }
                    if (point_in(mx, my, tb_dir.rect))    { focus_textbox(tb_dir); continue; }
                    if (point_in(mx, my, tb_prefix.rect)) { focus_textbox(tb_prefix); continue; }
                    if (point_in(mx, my, tb_focal.rect))  { focus_textbox(tb_focal); continue; }
                    if (point_in(mx, my, tb_pixel.rect))  { focus_textbox(tb_pixel); continue; }
                    if (point_in(mx, my, tb_limit.rect))  { focus_textbox(tb_limit); continue; }
                    clear_focus();

                    if (point_in(mx, my, btn_help)) {
                        show_help = !show_help;
                        continue;
                    }
                    if (point_in(mx, my, btn_crosshair)) { show_crosshair = !show_crosshair; continue; }
                    if (point_in(mx, my, btn_clip)) {
                        show_clip = !show_clip;
                        continue;
                    }
                    if (point_in(mx, my, btn_clip_g)) {
                        clip_color = CLIP_GREEN;
                        show_clip = true;
                        continue;
                    }
                    if (point_in(mx, my, btn_clip_r)) {
                        clip_color = CLIP_RED;
                        show_clip = true;
                        continue;
                    }
                    if (point_in(mx, my, btn_clip_b)) {
                        clip_color = CLIP_BLUE;
                        show_clip = true;
                        continue;
                    }
                    if (point_in(mx, my, btn_prev_l)) {
                        preview_mode = PREV_LINEAR;
                        continue;
                    }
                    if (point_in(mx, my, btn_prev_s)) {
                        preview_mode = PREV_STRETCH;
                        continue;
                    }
                    if (point_in(mx, my, btn_prev_a)) {
                        preview_mode = PREV_AUTO_STF;
                        continue;
                    }
                    if (point_in(mx, my, btn_exit)) {
                        save_current_config();
                        S.rec_stop_req.store(true);
                        S.quit.store(true);
                        run = false;
                        continue;
                    }

                    bool handled_range = false;
                    for (int i = 0; i < EXP_RANGE_COUNT; ++i) {
                        if (point_in(mx, my, btn_exp_range[i])) {
                            ExpRangeId r = (ExpRangeId)i;
                            sync_exp_slider_to_range(r);
                            long rmin = range_min_us(r, dev.exp_caps);
                            long rmax = range_max_us(r, dev.exp_caps);
                            long cur_ex = S.exposure_us.load();
                            long clamped_ex = std::max(rmin, std::min(rmax, cur_ex));
                            if (clamped_ex != cur_ex) {
                                S.exposure_us.store(clamped_ex);
                                sl_exp.val = (double)clamped_ex;
                                refresh_exp_textbox(clamped_ex);
                            }
                            handled_range = true;
                            break;
                        }
                    }
                    if (handled_range) continue;

                    if (point_in(mx, my, sl_exp.track)) {
                        sl_exp.dragging = true;
                        sl_exp.set_from_mouse_x(mx);
                        apply_exposure(quantize_to_range((long)std::llround(sl_exp.val), cur_exp_range), false);
                    } else if (gain_ok && point_in(mx, my, sl_gain.track)) {
                        sl_gain.dragging = true;
                        sl_gain.set_from_mouse_x(mx);
                        apply_gain((long)std::llround(sl_gain.val));
                    } else if (auto_wb_enabled && point_in(mx, my, btn_auto_wb)) {
                        S.auto_wb.store(!S.auto_wb.load());
                    } else if (any_wb_ch_ok && point_in(mx, my, btn_wb_reset)) {
                        apply_manual_wb((double)dev.wb_r_caps.def, (double)dev.wb_g_caps.def,
                                        (double)dev.wb_b_caps.def);
                    } else if (wb_r_ok && point_in(mx, my, sl_wb_r.track)) {
                        sl_wb_r.dragging = true;
                        sl_wb_r.set_from_mouse_x(mx);
                        apply_manual_wb(sl_wb_r.val, sl_wb_g.val, sl_wb_b.val);
                    } else if (wb_g_ok && point_in(mx, my, sl_wb_g.track)) {
                        sl_wb_g.dragging = true;
                        sl_wb_g.set_from_mouse_x(mx);
                        apply_manual_wb(sl_wb_r.val, sl_wb_g.val, sl_wb_b.val);
                    } else if (wb_b_ok && point_in(mx, my, sl_wb_b.track)) {
                        sl_wb_b.dragging = true;
                        sl_wb_b.set_from_mouse_x(mx);
                        apply_manual_wb(sl_wb_r.val, sl_wb_g.val, sl_wb_b.val);
                    } else if (cooler_ok && point_in(mx, my, btn_cool)) {
                        S.cooler_on.store(!S.cooler_on.load());
                    } else if (dew_ok && point_in(mx, my, btn_dew)) {
                        S.dew_on.store(!S.dew_on.load());
                    } else if (usb_bw_ok && point_in(mx, my, sl_usb_bw.track)) {
                        sl_usb_bw.dragging = true;
                        sl_usb_bw.set_from_mouse_x(mx);
                        apply_usb();
                    } else if (usb_speed_ok && point_in(mx, my, sl_usb_speed.track)) {
                        sl_usb_speed.dragging = true;
                        sl_usb_speed.set_from_mouse_x(mx);
                        apply_usb();
                    } else if (point_in(mx, my, btn_hi)) {
                        S.want_type.store(dev.high_raw_type);
                    } else if (point_in(mx, my, btn_lo)) {
                        S.want_type.store(dev.low_raw_type);
                    } else if (point_in(mx, my, btn_fits)) {
                        S.rec_format.store(REC_FITS);
                    } else if (point_in(mx, my, btn_fz)) {
                        S.rec_format.store(REC_FIT_FZ);
                    } else if (point_in(mx, my, btn_ser)) {
                        S.rec_format.store(REC_SER);
                    } else if (point_in(mx, my, btn_avi)) {
                        S.rec_format.store(REC_AVI);
                    } else if (S.rec_format.load() == REC_AVI && point_in(mx, my, btn_avi_raw)) {
                        S.avi_codec.store(AVI_RAW);
                    } else if (mjpeg_ok && S.rec_format.load() == REC_AVI && point_in(mx, my, btn_avi_min)) {
                        S.avi_codec.store(AVI_MJPG_MIN);
                    } else if (mjpeg_ok && S.rec_format.load() == REC_AVI && point_in(mx, my, btn_avi_max)) {
                        S.avi_codec.store(AVI_MJPG_MAX);
                    } else if (point_in(mx, my, btn_stop_frames)) {
                        S.stop_mode.store(STOP_FRAMES);
                        tb_limit.text = std::to_string(S.target_frames.load());
                    } else if (point_in(mx, my, btn_stop_sec)) {
                        S.stop_mode.store(STOP_SECONDS);
                        char buf_s[32];
                        std::snprintf(buf_s, sizeof(buf_s), "%.1f", S.target_seconds.load());
                        tb_limit.text = buf_s;
                    } else if (point_in(mx, my, btn_start) && !S.rec_active.load()) {
                        std::string clean_prefix = sanitize_prefix(tb_prefix.text);
                        tb_prefix.text = clean_prefix;
                        {
                            std::lock_guard<std::mutex> lk(S.cfg_m);
                            if (!tb_dir.text.empty()) S.out_dir = tb_dir.text;
                            S.file_prefix = clean_prefix;
                            if (!tb_focal.text.empty()) {
                                try { S.focal_mm = std::max(0.0, std::stod(tb_focal.text)); } catch (...) {}
                            }
                            if (!tb_pixel.text.empty()) {
                                try { S.pixel_size_um = std::max(0.0, std::stod(tb_pixel.text)); } catch (...) {}
                            }
                        }
                        if (S.stop_mode.load() == STOP_FRAMES) {
                            try { S.target_frames.store(std::max<long>(1, std::stol(tb_limit.text))); } catch (...) {}
                        } else {
                            try { S.target_seconds.store(std::max(0.1, std::stod(tb_limit.text))); } catch (...) {}
                        }
                        S.rec_stop_req.store(false);
                        S.rec_saved.store(0);
                        S.rec_dropped.store(0);
                        S.rec_est_dropped.store(0);
                        S.rec_elapsed_s.store(0.0);
                        S.rec_gen.fetch_add(1);
                        S.rec_active.store(true);
                    } else if (point_in(mx, my, btn_stop)) {
                        S.rec_stop_req.store(true);
                    } else if (point_in(mx, my, btn_meteor_auto)) {
                        bool next_m = !S.meteor_auto_enabled.load();
                        S.meteor_auto_enabled.store(next_m);
                    } else if (point_in(mx, my, btn_meteor_dry)) {
                        bool next_d = !S.meteor_dry_run.load();
                        S.meteor_dry_run.store(next_d);
                        std::lock_guard<std::mutex> lk(S.cfg_m);
                        S.status_msg = next_d ? "Meteor DryRun (no rec)" : "Meteor auto-rec armed";
                    } else if (point_in(mx, my, btn_meteor_reset)) {
                        S.meteor_reset_ver.fetch_add(1);
                        reset_bg_flash_until = std::chrono::steady_clock::now() + std::chrono::milliseconds(220);
                    } else if (point_in(mx, my, sl_m_preroll.track)) {
                        sl_m_preroll.dragging = true;
                        sl_m_preroll.set_from_mouse_x(mx);
                        push_meteor_config_from_ui();
                    } else if (point_in(mx, my, sl_m_postroll.track)) {
                        sl_m_postroll.dragging = true;
                        sl_m_postroll.set_from_mouse_x(mx);
                        push_meteor_config_from_ui();
                    } else if (point_in(mx, my, sl_m_sigma.track)) {
                        sl_m_sigma.dragging = true;
                        sl_m_sigma.set_from_mouse_x(mx);
                        push_meteor_config_from_ui();
                    } else if (point_in(mx, my, sl_m_cells.track)) {
                        sl_m_cells.dragging = true;
                        sl_m_cells.set_from_mouse_x(mx);
                        push_meteor_config_from_ui();
                    } else if (mx < view_w) {
                        if (show_help) {
                            show_help = false;
                            continue;
                        }
                        if (e.button.clicks >= 2) {
                            selecting_roi = false;
                            shifting_roi = false;
                            panning = false;
                            apply_roi(RoiRect{0, 0, MAX_W, MAX_H, false});
                        } else if ((SDL_GetModState() & KMOD_CTRL) != 0) {
                            RoiRect cur_roi{};
                            {
                                std::lock_guard<std::mutex> lk(S.cfg_m);
                                cur_roi = S.active_roi;
                            }
                            if (cur_roi.active) {
                                int sx = 0, sy = 0;
                                screen_to_sensor_coord(mx, my, view_w, view_h, sx, sy);
                                roi_drag_start = cur_roi;
                                roi_drag_pending = cur_roi;
                                roi_anchor_sx = sx;
                                roi_anchor_sy = sy;
                                shift_full_rect = compute_full_rect(view_w, view_h);
                                shifting_roi = true;
                                apply_roi(RoiRect{0, 0, MAX_W, MAX_H, false});
                                {
                                    std::lock_guard<std::mutex> lk(S.cfg_m);
                                    S.status_msg = "Move ROI @" + std::to_string(cur_roi.x) + "," + std::to_string(cur_roi.y);
                                }
                            }
                        } else {
                            panning = true;
                        }
                    }
                }
            }

            if (e.type == SDL_MOUSEBUTTONUP) {
                if (e.button.button == SDL_BUTTON_LEFT) {
                    sl_exp.dragging = false; sl_gain.dragging = false; panning = false;
                    sl_wb_r.dragging = false; sl_wb_g.dragging = false; sl_wb_b.dragging = false;
                    sl_usb_bw.dragging = false; sl_usb_speed.dragging = false;
                    sl_m_preroll.dragging = false; sl_m_postroll.dragging = false;
                    sl_m_sigma.dragging = false; sl_m_cells.dragging = false;
                    if (shifting_roi) {
                        commit_roi_shift();
                    }
                } else if (e.button.button == SDL_BUTTON_RIGHT && selecting_roi) {
                    selecting_roi = false;
                    int x0 = std::clamp(roi_drag_start_x, 0, view_w - 1);
                    int y0 = std::clamp(roi_drag_start_y, 0, view_h - 1);
                    int x1 = std::clamp(roi_drag_cur_x,   0, view_w - 1);
                    int y1 = std::clamp(roi_drag_cur_y,   0, view_h - 1);
                    if (std::abs(x1 - x0) >= 8 && std::abs(y1 - y0) >= 8) {
                        int sx0 = 0, sy0 = 0, sx1 = 0, sy1 = 0;
                        screen_to_sensor_coord(x0, y0, view_w, view_h, sx0, sy0);
                        screen_to_sensor_coord(x1, y1, view_w, view_h, sx1, sy1);
                        RoiRect next_roi = normalize_roi(sx0, sy0, sx1, sy1, MAX_W, MAX_H,
                                                         dev.roi_step_x, dev.roi_step_w, dev.roi_step_h);
                        if (next_roi.active) {
                            apply_roi(next_roi);
                        }
                    }
                }
            }

            if (e.type == SDL_MOUSEMOTION) {
                int mx = e.motion.x, my = e.motion.y;
                if (selecting_roi) {
                    roi_drag_cur_x = std::clamp(mx, 0, view_w - 1);
                    roi_drag_cur_y = std::clamp(my, 0, view_h - 1);
                } else if (sl_exp.dragging) {
                    sl_exp.set_from_mouse_x(mx);
                    apply_exposure(quantize_to_range((long)std::llround(sl_exp.val), cur_exp_range), false);
                } else if (sl_gain.dragging) {
                    sl_gain.set_from_mouse_x(mx);
                    apply_gain((long)std::llround(sl_gain.val));
                } else if (sl_usb_bw.dragging || sl_usb_speed.dragging) {
                    if (sl_usb_bw.dragging) sl_usb_bw.set_from_mouse_x(mx);
                    if (sl_usb_speed.dragging) sl_usb_speed.set_from_mouse_x(mx);
                    apply_usb();
                } else if ((sl_wb_r.dragging && wb_r_ok) ||
                           (sl_wb_g.dragging && wb_g_ok) ||
                           (sl_wb_b.dragging && wb_b_ok)) {
                    if (sl_wb_r.dragging && wb_r_ok) sl_wb_r.set_from_mouse_x(mx);
                    if (sl_wb_g.dragging && wb_g_ok) sl_wb_g.set_from_mouse_x(mx);
                    if (sl_wb_b.dragging && wb_b_ok) sl_wb_b.set_from_mouse_x(mx);
                    apply_manual_wb(sl_wb_r.val, sl_wb_g.val, sl_wb_b.val);
                } else if (sl_m_preroll.dragging || sl_m_postroll.dragging ||
                           sl_m_sigma.dragging || sl_m_cells.dragging) {
                    if (sl_m_preroll.dragging)  sl_m_preroll.set_from_mouse_x(mx);
                    if (sl_m_postroll.dragging) sl_m_postroll.set_from_mouse_x(mx);
                    if (sl_m_sigma.dragging)    sl_m_sigma.set_from_mouse_x(mx);
                    if (sl_m_cells.dragging)    sl_m_cells.set_from_mouse_x(mx);
                    push_meteor_config_from_ui();
                } else if (shifting_roi) {
                    int dw = std::max(1, shift_full_rect.w);
                    int dh = std::max(1, shift_full_rect.h);
                    int sx = std::clamp((int)std::llround(((double)(mx - shift_full_rect.x) / (double)dw) * MAX_W), 0, MAX_W);
                    int sy = std::clamp((int)std::llround(((double)(my - shift_full_rect.y) / (double)dh) * MAX_H), 0, MAX_H);
                    int dx = sx - roi_anchor_sx;
                    int dy = sy - roi_anchor_sy;

                    RoiRect moved = shift_roi_within_sensor(roi_drag_start, dx, dy,
                                                            MAX_W, MAX_H, dev.roi_step_x, dev.roi_step_y);
                    roi_drag_pending = moved;
                    std::lock_guard<std::mutex> lk(S.cfg_m);
                    S.status_msg = "Move ROI @" + std::to_string(moved.x) + "," + std::to_string(moved.y);
                } else if (panning) {
                    pan_x += e.motion.xrel;
                    pan_y += e.motion.yrel;
                }
            }

            if (e.type == SDL_KEYDOWN) {
                if (any_textbox_active()) {
                    TextBox* act = tb_exp.active    ? &tb_exp
                                 : tb_gain.active   ? &tb_gain
                                 : tb_offset.active ? &tb_offset
                                 : tb_cool.active   ? &tb_cool
                                 : tb_dir.active    ? &tb_dir
                                 : tb_prefix.active ? &tb_prefix
                                 : tb_focal.active  ? &tb_focal
                                 : tb_pixel.active  ? &tb_pixel
                                                    : &tb_limit;
                    if (e.key.keysym.sym == SDLK_RETURN || e.key.keysym.sym == SDLK_KP_ENTER) clear_focus();
                    else if (e.key.keysym.sym == SDLK_ESCAPE) {
                        act->active = false; SDL_StopTextInput();
                        if (act == &tb_exp) refresh_exp_textbox(S.exposure_us.load());
                        if (act == &tb_gain) tb_gain.text = gain_ok ? std::to_string(S.gain.load()) : "n/a";
                        if (act == &tb_offset) tb_offset.text = offset_ok ? std::to_string(S.offset.load()) : "n/a";
                        if (act == &tb_cool) tb_cool.text = target_ok ? std::to_string(S.target_temp.load()) : "-";
                        if (act == &tb_prefix) {
                            std::lock_guard<std::mutex> lk(S.cfg_m);
                            tb_prefix.text = S.file_prefix;
                        }
                    } else if (e.key.keysym.sym == SDLK_BACKSPACE && !act->text.empty()) act->text.pop_back();
                } else {
                    bool shift = (SDL_GetModState() & KMOD_SHIFT) != 0;
                    switch (e.key.keysym.sym) {
                        case SDLK_ESCAPE:
                            if (shifting_roi) {
                                cancel_roi_shift();
                                break;
                            }
                            if (show_help) {
                                show_help = false;
                                break;
                            }
                            save_current_config();
                            run = false;
                            break;
                        case SDLK_h:
                            show_help = !show_help;
                            break;
                        case SDLK_q:
                            save_current_config();
                            run = false;
                            break;
                        case SDLK_UP:    apply_gain(S.gain.load() + (shift ? 50 : 5)); break;
                        case SDLK_DOWN:  apply_gain(S.gain.load() - (shift ? 50 : 5)); break;
                        case SDLK_RIGHT: apply_exposure(to_long_sat((int64_t)S.exposure_us.load() + EXP_RANGES[(int)cur_exp_range].unit_us), false); break;
                        case SDLK_LEFT:  apply_exposure(S.exposure_us.load() - EXP_RANGES[(int)cur_exp_range].unit_us, false); break;
                        case SDLK_r:     pan_x = 0.0; pan_y = 0.0; break;
                        default: break;
                    }
                }
            }
        }

        bool got = false;
        int fw = cur_w, fh = cur_h;
        {
            std::lock_guard<std::mutex> lk(S.m);
            if (S.seq != last_seq) {
                S.frame.swap(disp); disp_type = S.frame_type;
                fw = S.frame_w; fh = S.frame_h;
                disp_roi = S.frame_roi;
                last_seq = S.seq;
                got = true; have_frame = true;
            }
        }

        if (got) {
            if (fw > 0 && fh > 0 && (fw != cur_w || fh != cur_h)) {
                cur_w = fw;
                cur_h = fh;
                recreate_texture(cur_w, cur_h);
            }
            size_t sz = (size_t)cur_w * cur_h * type_bytes_per_pixel(disp_type);
            if (disp.size() >= sz && tex) {
                // Software Auto WB: measure RAW, correct the camera gains. Paused while
                // recording or detecting so that a sequence keeps one colour scale.
                const bool awb_hold = S.rec_active.load() || S.meteor_auto_enabled.load();
                const auto awb_tp = std::chrono::steady_clock::now();
                if (auto_wb_enabled && S.auto_wb.load() && !awb_hold &&
                    S.wb_applied_ver.load() == S.wb_ver.load() &&
                    last_seq >= S.wb_applied_seq.load() + 4 &&  // skip frames made with old gains
                    awb_tp - last_awb_tp >= std::chrono::milliseconds(200)) {
                    last_awb_tp = awb_tp;
                    WbRatios m;
                    if (disp_type == CAM_FMT_RAW8) {
                        m = compute_wb_ratios<uint8_t>(disp.data(), cur_w, cur_h, rx, ry, bx, by, 255.0);
                    } else {
                        const double max_adu = (double)((1u << std::clamp(type_bits(disp_type), 1, 16)) - 1u);
                        m = compute_wb_ratios<uint16_t>((const uint16_t*)disp.data(),
                                                        cur_w, cur_h, rx, ry, bx, by, max_adu);
                    }
                    if (m.valid) {
                        const long old_r = S.wb_r.load(), old_b = S.wb_b.load();
                        const long new_r = next_wb_value(old_r, m.r, dev.wb_r_caps);
                        const long new_b = next_wb_value(old_b, m.b, dev.wb_b_caps);
                        if (new_r != old_r || new_b != old_b) {
                            S.wb_r.store(new_r);
                            S.wb_b.store(new_b);
                            sl_wb_r.val = (double)new_r;
                            sl_wb_b.val = (double)new_b;
                            S.wb_ver.fetch_add(1);
                        }
                    }
                }

                void* pixels = nullptr; int pitch = 0;
                if (SDL_LockTexture(tex, nullptr, &pixels, &pitch) == 0 && pixels) {
                    RawStretchParams sp{};
                    if (preview_mode != PREV_LINEAR) {
                        if (disp_type == CAM_FMT_RAW8) {
                            RawStretchParams computed = compute_raw_stretch_params<uint8_t>(
                                disp.data(), cur_w, cur_h, 8, preview_mode, stretch_sample_buf, stretch_work_buf);
                            if (!disp_roi.active) {
                                full_stretch_params = computed;
                                full_stretch_mode = preview_mode;
                                full_stretch_type = disp_type;
                                sp = computed;
                            } else if (full_stretch_params.valid && full_stretch_mode == preview_mode && full_stretch_type == disp_type) {
                                sp = full_stretch_params;
                            } else {
                                sp = computed;
                            }
                            process_half_frame<uint8_t>(disp.data(), cur_w, cur_h, 8, 0, rx, ry, bx, by,
                                                      dev.is_color, preview_mode, sp, (uint8_t*)pixels, pitch,
                                                      show_clip, clip_mask, clip_w, clip_h);
                        } else {
                            int bits = type_bits(disp_type);
                            int shift = std::max(0, bits - 8);
                            const uint16_t* src16 = (const uint16_t*)disp.data();
                            RawStretchParams computed = compute_raw_stretch_params<uint16_t>(
                                src16, cur_w, cur_h, bits, preview_mode, stretch_sample_buf, stretch_work_buf);
                            if (!disp_roi.active) {
                                full_stretch_params = computed;
                                full_stretch_mode = preview_mode;
                                full_stretch_type = disp_type;
                                sp = computed;
                            } else if (full_stretch_params.valid && full_stretch_mode == preview_mode && full_stretch_type == disp_type) {
                                sp = full_stretch_params;
                            } else {
                                sp = computed;
                            }
                            process_half_frame<uint16_t>(src16, cur_w, cur_h, bits, shift, rx, ry, bx, by,
                                                       dev.is_color, preview_mode, sp, (uint8_t*)pixels, pitch,
                                                       show_clip, clip_mask, clip_w, clip_h);
                        }
                    } else {
                        if (disp_type == CAM_FMT_RAW8) {
                            process_half_frame<uint8_t>(disp.data(), cur_w, cur_h, 8, 0, rx, ry, bx, by,
                                                      dev.is_color, preview_mode, sp, (uint8_t*)pixels, pitch,
                                                      show_clip, clip_mask, clip_w, clip_h);
                        } else {
                            int bits = type_bits(disp_type);
                            int shift = std::max(0, bits - 8);
                            const uint16_t* src16 = (const uint16_t*)disp.data();
                            process_half_frame<uint16_t>(src16, cur_w, cur_h, bits, shift, rx, ry, bx, by,
                                                       dev.is_color, preview_mode, sp, (uint8_t*)pixels, pitch,
                                                       show_clip, clip_mask, clip_w, clip_h);
                        }
                    }
                    SDL_UnlockTexture(tex);
                    {
                        std::lock_guard<std::mutex> lk(S.tone_m);
                        S.tone_params = sp;
                        if (preview_mode == PREV_LINEAR) S.tone_params.valid = false;
                        S.tone_type = disp_type;
                    }
                    const int expected_full_w = std::max(1, MAX_W / 2);
                    const int expected_full_h = std::max(1, MAX_H / 2);
                    tex_is_full_frame = (!disp_roi.active &&
                                         tex_w == expected_full_w &&
                                         tex_h == expected_full_h);
                }
            }
            ++shown;
        } else {
            SDL_Delay(1);
        }

        SDL_SetRenderDrawColor(ren, 12, 14, 18, 255);
        SDL_RenderClear(ren);

        RoiRect active_roi_snap{};
        {
            std::lock_guard<std::mutex> lk(S.cfg_m);
            active_roi_snap = S.active_roi;
        }

        SDL_Rect full_rect = shifting_roi ? shift_full_rect : compute_full_rect(view_w, view_h);
        last_full_rect = full_rect;

        SDL_Rect clip{0, 0, view_w, view_h};
        SDL_RenderSetClipRect(ren, &clip);

        // Image with its clip overlay.
        auto draw_live = [&](const SDL_Rect& r) {
            if (!tex) return;
            SDL_RenderCopy(ren, tex, nullptr, &r);
            if (show_clip) draw_clip_overlay(ren, clip_mask, clip_w, clip_h, r, clip, clip_color);
        };
        auto draw_cached_full = [&]() {
            if (!bg_tex) return;
            SDL_RenderCopy(ren, bg_tex, nullptr, &full_rect);
            if (show_clip) draw_clip_overlay(ren, bg_clip, bg_clip_w, bg_clip_h, full_rect, clip, clip_color);
        };
        // The part of a full-frame texture that corresponds to an ROI.
        auto draw_crop = [&](SDL_Texture* t, const std::vector<uint8_t>& mask, int mw, int mh,
                             const RoiRect& roi, const SDL_Rect& dst) {
            const SDL_Rect src{roi.x / 2, roi.y / 2, roi.w / 2, roi.h / 2};
            SDL_RenderCopy(ren, t, &src, &dst);
            if (show_clip) draw_clip_overlay(ren, mask, mw, mh, dst, clip, clip_color, &src);
        };

        SDL_Rect dst_rect = full_rect;
        if (shifting_roi) {
            if (tex_is_full_frame) {
                draw_live(full_rect);      // live full frame
            } else if (bg_tex) {
                draw_cached_full();        // until the first live full frame arrives
            } else {
                draw_live(roi_subrect_in_full(roi_drag_start, full_rect));
            }
            SDL_Rect roi_scr = roi_subrect_in_full(roi_drag_pending, full_rect);
            draw_full_sensor_hatch_overlay(ren, full_rect, roi_scr, MAX_W, MAX_H, clip);
            draw_frame_border_and_dims(ren, full_rect, MAX_W, MAX_H, clip);
            if (show_crosshair) {
                draw_center_crosshair(ren, full_rect, clip);
                draw_sensor_center_crosshair(ren, full_rect, clip);
            }
            draw_roi_selection_overlay(ren, roi_scr, roi_drag_pending.w, roi_drag_pending.h, clip);
            dst_rect = roi_scr;
        } else if (active_roi_snap.active) {
            SDL_Rect roi_scr = roi_subrect_in_full(active_roi_snap, full_rect);
            bool roi_matched = (disp_roi.active &&
                                disp_roi.w == active_roi_snap.w &&
                                disp_roi.h == active_roi_snap.h);
            if (roi_matched) {
                draw_live(roi_scr);
            } else if (tex && tex_is_full_frame) {
                draw_crop(tex, clip_mask, clip_w, clip_h, active_roi_snap, roi_scr);
            } else if (bg_tex) {
                draw_crop(bg_tex, bg_clip, bg_clip_w, bg_clip_h, active_roi_snap, roi_scr);
            } else if (disp_roi.active) {
                draw_live(roi_subrect_in_full(disp_roi, full_rect));
            }
            draw_full_sensor_hatch_overlay(ren, full_rect, roi_scr, MAX_W, MAX_H, clip);
            draw_frame_border_and_dims(ren, roi_scr, active_roi_snap.w, active_roi_snap.h, clip);
            if (show_crosshair) {
                draw_center_crosshair(ren, roi_scr, clip);
                draw_sensor_center_crosshair(ren, full_rect, clip);
            }
            dst_rect = roi_scr;
        } else {
            if (disp_roi.active) {  // live full frame not here yet
                draw_cached_full();
                draw_live(roi_subrect_in_full(disp_roi, full_rect));
            } else {
                draw_live(full_rect);
            }
            draw_frame_border_and_dims(ren, full_rect, MAX_W, MAX_H, clip);
            if (show_crosshair) draw_center_crosshair(ren, full_rect, clip);
            dst_rect = full_rect;
        }
        last_dst_rect = dst_rect;

        if (!shifting_roi && selecting_roi) {
            int x0 = std::clamp(roi_drag_start_x, 0, view_w - 1);
            int y0 = std::clamp(roi_drag_start_y, 0, view_h - 1);
            int x1 = std::clamp(roi_drag_cur_x,   0, view_w - 1);
            int y1 = std::clamp(roi_drag_cur_y,   0, view_h - 1);
            SDL_Rect sel{ std::min(x0, x1), std::min(y0, y1), std::abs(x1 - x0), std::abs(y1 - y0) };
            int sx0 = 0, sy0 = 0, sx1 = 0, sy1 = 0;
            screen_to_sensor_coord(sel.x, sel.y, view_w, view_h, sx0, sy0);
            screen_to_sensor_coord(sel.x + sel.w, sel.y + sel.h, view_w, view_h, sx1, sy1);
            RoiRect preview_roi = normalize_roi(sx0, sy0, sx1, sy1, MAX_W, MAX_H,
                                                dev.roi_step_x, dev.roi_step_w, dev.roi_step_h);
            draw_roi_selection_overlay(ren, sel, preview_roi.w, preview_roi.h, clip);
        }

        SDL_RenderSetClipRect(ren, nullptr);

        if (show_help) {
            draw_help_overlay(ren, clip, cfg_path.filename().string());
        }

        SDL_Rect panel_dst{view_w, 0, PANEL_W, win_h};
        if (panel_cache_tex) {
            SDL_RenderCopy(ren, panel_cache_tex, nullptr, &panel_dst);
        } else {
            SDL_SetRenderDrawColor(ren, 22, 26, 32, 255);
            SDL_RenderFillRect(ren, &panel_dst);
        }

        int px = view_w + 12;

        draw_button(ren, btn_crosshair, "Crosshair", show_crosshair, {175, 135, 20, 255});
        draw_button(ren, btn_prev_l, "L", preview_mode == PREV_LINEAR,   {65, 115, 185, 255});
        draw_button(ren, btn_prev_s, "S", preview_mode == PREV_STRETCH,  {135, 95, 195, 255});
        draw_button(ren, btn_prev_a, "A", preview_mode == PREV_AUTO_STF, {55, 145, 110, 255});

        draw_button(ren, btn_clip, "Clip", show_clip, {165, 95, 35, 255});
        draw_button(ren, btn_clip_g, "G", clip_color == CLIP_GREEN, {25, 155, 65, 255});
        draw_button(ren, btn_clip_r, "R", clip_color == CLIP_RED,   {185, 40, 45, 255});
        draw_button(ren, btn_clip_b, "B", clip_color == CLIP_BLUE,  {35, 105, 205, 255});

        char exp_hdr[48];
        std::snprintf(exp_hdr, sizeof(exp_hdr), "Exposure (%s):", EXP_RANGES[(int)cur_exp_range].unit_suffix);
        SDL_Rect exp_hdr_rect{px, btn_exp_range[0].y - 17, 160, FONT10X16_H};
        SDL_SetRenderDrawColor(ren, 22, 26, 32, 255);
        SDL_RenderFillRect(ren, &exp_hdr_rect);
        draw_text(ren, px, btn_exp_range[0].y - 17, exp_hdr);
        for (int i = 0; i < EXP_RANGE_COUNT; ++i) {
            draw_button(ren, btn_exp_range[i], EXP_RANGES[i].btn_label, (int)cur_exp_range == i, {50, 130, 220, 255});
        }
        sl_exp.draw(ren); tb_exp.draw(ren);
        {
            // Long exposures: show that the camera is busy. Green while within the
            // expected time, orange if the frame is overdue.
            const double exp_ms = (double)S.exposure_us.load() / 1000.0;
            const int64_t t0 = S.exp_start_ms.load();
            if (exp_ms >= 1000.0 && t0 > 0) {
                const double elapsed = (double)(steady_ms() - t0);
                const bool late = elapsed > exp_ms * 1.3 + 5000.0;  // allows for readout
                sl_exp.draw_progress(ren, elapsed / exp_ms,
                                     late ? SDL_Color{225, 140, 40, 255} : SDL_Color{40, 185, 85, 255});
            }
        }

        sl_gain.draw(ren, gain_ok ? SDL_Color{65, 145, 235, 255} : SDL_Color{60, 66, 74, 255}, gain_ok); tb_gain.draw(ren); tb_offset.draw(ren);

        int wt_now = S.want_type.load();
        draw_button(ren, btn_hi, hi_label, wt_now == dev.high_raw_type);
        draw_button(ren, btn_lo, lo_label, wt_now == dev.low_raw_type);

        bool awb_now = S.auto_wb.load();
        const bool awb_paused = awb_now && (S.rec_active.load() || S.meteor_auto_enabled.load());
        draw_button(ren, btn_auto_wb, awb_paused ? "AWB hold" : "Auto WB", awb_now, {55, 145, 110, 255}, {36, 42, 50, 255}, {85, 95, 110, 255}, auto_wb_enabled);
        draw_button(ren, btn_wb_reset, "Def", false, {45, 95, 155, 255}, {36, 42, 50, 255}, {85, 95, 110, 255}, any_wb_ch_ok);

        char wb_lbl[32];
        draw_text(ren, px, sl_wb_r.track.y + 1, "R", wb_r_ok ? SDL_Color{235, 95, 95, 255} : SDL_Color{105, 114, 126, 255});
        sl_wb_r.draw(ren, wb_r_ok ? SDL_Color{195, 65, 65, 255} : SDL_Color{60, 66, 74, 255}, wb_r_ok);
        std::snprintf(wb_lbl, sizeof(wb_lbl), wb_r_ok ? "%.0f" : "n/a", sl_wb_r.val);
        draw_text(ren, sl_wb_r.track.x + sl_wb_r.track.w + 6, sl_wb_r.track.y + 1, wb_lbl,
                  wb_r_ok ? SDL_Color{220, 225, 230, 255} : SDL_Color{105, 114, 126, 255});

        draw_text(ren, px, sl_wb_g.track.y + 1, "G", wb_g_ok ? SDL_Color{95, 225, 115, 255} : SDL_Color{105, 114, 126, 255});
        sl_wb_g.draw(ren, wb_g_ok ? SDL_Color{65, 175, 85, 255} : SDL_Color{60, 66, 74, 255}, wb_g_ok);
        std::snprintf(wb_lbl, sizeof(wb_lbl), wb_g_ok ? "%.0f" : "n/a", sl_wb_g.val);
        draw_text(ren, sl_wb_g.track.x + sl_wb_g.track.w + 6, sl_wb_g.track.y + 1, wb_lbl,
                  wb_g_ok ? SDL_Color{220, 225, 230, 255} : SDL_Color{105, 114, 126, 255});

        draw_text(ren, px, sl_wb_b.track.y + 1, "B", wb_b_ok ? SDL_Color{95, 155, 245, 255} : SDL_Color{105, 114, 126, 255});
        sl_wb_b.draw(ren, wb_b_ok ? SDL_Color{65, 125, 215, 255} : SDL_Color{60, 66, 74, 255}, wb_b_ok);
        std::snprintf(wb_lbl, sizeof(wb_lbl), wb_b_ok ? "%.0f" : "n/a", sl_wb_b.val);
        draw_text(ren, sl_wb_b.track.x + sl_wb_b.track.w + 6, sl_wb_b.track.y + 1, wb_lbl,
                  wb_b_ok ? SDL_Color{220, 225, 230, 255} : SDL_Color{105, 114, 126, 255});

        {
            const SDL_Color on{220, 225, 230, 255}, off{105, 114, 126, 255}, grey{60, 66, 74, 255};
            char lbl[16];
            draw_text(ren, px, sl_usb_bw.track.y + 1, "USB", usb_bw_ok ? on : off);
            sl_usb_bw.draw(ren, usb_bw_ok ? SDL_Color{65, 145, 235, 255} : grey, usb_bw_ok);
            std::snprintf(lbl, sizeof(lbl), usb_bw_ok ? "%.0f" : "n/a", sl_usb_bw.val);
            draw_text(ren, sl_usb_bw.track.x + sl_usb_bw.track.w + 8, sl_usb_bw.track.y + 1, lbl,
                      usb_bw_ok ? on : off);
            draw_text(ren, px + 188, sl_usb_speed.track.y + 1, "Spd", usb_speed_ok ? on : off);
            sl_usb_speed.draw(ren, usb_speed_ok ? SDL_Color{65, 145, 235, 255} : grey, usb_speed_ok);
            std::snprintf(lbl, sizeof(lbl), usb_speed_ok ? "%.0f" : "-", sl_usb_speed.val);
            draw_text(ren, sl_usb_speed.track.x + sl_usb_speed.track.w + 9, sl_usb_speed.track.y + 1, lbl,
                      usb_speed_ok ? on : off);
        }

        if (cool_row) {
            const SDL_Color on{220, 225, 230, 255}, off{105, 114, 126, 255};
            draw_button(ren, btn_cool, "Cool", S.cooler_on.load(), {45, 95, 155, 255},
                        {36, 42, 50, 255}, {85, 95, 110, 255}, cooler_ok);
            tb_cool.draw(ren);
            char txt[24];
            const bool t_ok = S.sensor_temp_ok.load();
            if (t_ok) std::snprintf(txt, sizeof(txt), "%.1fC", S.sensor_temp.load());
            else std::snprintf(txt, sizeof(txt), "--C");
            const int ty = centered_text_y(btn_cool);
            draw_text(ren, btn_cool.x + 100, ty, txt, t_ok ? on : off);
            const long power = S.cooler_power.load();
            if (power >= 0) std::snprintf(txt, sizeof(txt), "%ld%%", power);
            else std::snprintf(txt, sizeof(txt), "--%%");
            draw_text(ren, btn_cool.x + 178, ty, txt, S.cooler_on.load() ? on : off);
            draw_button(ren, btn_dew, "Dew", S.dew_on.load(), {45, 95, 155, 255},
                        {36, 42, 50, 255}, {85, 95, 110, 255}, dew_ok);
        }

        if (temp_row) {
            char txt[40];
            if (S.sensor_temp_ok.load()) std::snprintf(txt, sizeof(txt), "Sensor temp: %.1fC", S.sensor_temp.load());
            else std::snprintf(txt, sizeof(txt), "Sensor temp: --C");
            const SDL_Rect row{px, temp_row_y, 296, 20};
            draw_text(ren, px, centered_text_y(row), txt, SDL_Color{220, 225, 230, 255});
        }

        int fmt_now = S.rec_format.load();
        draw_button(ren, btn_fits, "FITS",   fmt_now == REC_FITS);
#ifndef _WIN32
        draw_button(ren, btn_fz,   "FIT.FZ", fmt_now == REC_FIT_FZ);
#endif
        draw_button(ren, btn_ser,  "SER",    fmt_now == REC_SER);

        draw_button(ren, btn_avi,  "AVI",    fmt_now == REC_AVI);

        const int codec_now = S.avi_codec.load();
        const bool is_avi_now = (fmt_now == REC_AVI);
        auto codec_button = [&](const SDL_Rect& r, const char* label, int codec, bool enabled) {
            draw_button(ren, r, label, codec_now == codec, {45, 95, 155, 255},
                        {36, 42, 50, 255}, {85, 95, 110, 255}, enabled);
        };
        codec_button(btn_avi_raw, "Loss",     AVI_RAW,      is_avi_now);
        codec_button(btn_avi_min, "MJPG min", AVI_MJPG_MIN, is_avi_now && mjpeg_ok);
        codec_button(btn_avi_max, "MJPG max", AVI_MJPG_MAX, is_avi_now && mjpeg_ok);

        double free_gb = S.free_space_gb.load();
        char free_lbl[32];
        SDL_Color free_col{165, 205, 235, 255};
        if (free_gb >= 0.0) {
            std::snprintf(free_lbl, sizeof(free_lbl), "%.1fGb", free_gb);
            if (free_gb < 1.0) free_col = {245, 195, 70, 255};
            if (free_gb < 0.5) free_col = {245, 95, 95, 255};
        } else {
            std::snprintf(free_lbl, sizeof(free_lbl), "n/a");
        }
        int free_x = tb_dir.rect.x + tb_dir.rect.w - measure_text_width(free_lbl, 1);
        draw_text(ren, free_x, tb_dir.rect.y - 18, free_lbl, free_col);
        tb_dir.draw(ren);
        tb_prefix.draw(ren);
        tb_focal.draw(ren); tb_pixel.draw(ren);

        int sm_now = S.stop_mode.load();
        draw_button(ren, btn_stop_frames, "Frames", sm_now == STOP_FRAMES);
        draw_button(ren, btn_stop_sec,    "Sec",    sm_now == STOP_SECONDS);
        tb_limit.draw(ren);

        bool rec_on = S.rec_active.load();
        draw_button(ren, btn_start, "Start Rec", rec_on, {35, 135, 70, 255});
        draw_button(ren, btn_stop,  "Stop Rec",  false,  {155, 45, 45, 255});

        bool m_auto = S.meteor_auto_enabled.load();
        bool m_dry  = S.meteor_dry_run.load();
        bool m_det  = S.meteor_active_detect.load();
        bool m_rec  = S.meteor_auto_rec_active.load();
        bool reset_flash = (std::chrono::steady_clock::now() < reset_bg_flash_until);
        SDL_SetRenderDrawColor(ren, m_det ? 235 : (m_dry ? 150 : 74),
                               m_det ? 175 : (m_dry ? 110 : 98),
                               m_det ? 45  : (m_dry ? 195 : 118), 255);
        SDL_RenderDrawRect(ren, &meteor_box);

        draw_button(ren, btn_meteor_auto,  "Auto Det", m_auto,      {45, 135, 165, 255});
        draw_button(ren, btn_meteor_dry,   "DryRun",   m_dry,       {125, 85, 165, 255});
        draw_button(ren, btn_meteor_reset, "Reset BG", reset_flash, {225, 165, 55, 255});

        char m_val[32];
        sl_m_preroll.draw(ren, {75, 155, 195, 255});
        std::snprintf(m_val, sizeof(m_val), "%d", (int)std::llround(sl_m_preroll.val));
        draw_text(ren, sl_m_preroll.track.x + sl_m_preroll.track.w + 6, sl_m_preroll.track.y, m_val);

        sl_m_postroll.draw(ren, {75, 155, 195, 255});
        std::snprintf(m_val, sizeof(m_val), "%.1fs", sl_m_postroll.val);
        draw_text(ren, sl_m_postroll.track.x + sl_m_postroll.track.w + 6, sl_m_postroll.track.y, m_val);

        sl_m_sigma.draw(ren, {75, 155, 195, 255});
        std::snprintf(m_val, sizeof(m_val), "%.1f", sl_m_sigma.val);
        draw_text(ren, sl_m_sigma.track.x + sl_m_sigma.track.w + 6, sl_m_sigma.track.y, m_val);

        sl_m_cells.draw(ren, {75, 155, 195, 255});
        std::snprintf(m_val, sizeof(m_val), "%d", (int)std::llround(sl_m_cells.val));
        draw_text(ren, sl_m_cells.track.x + sl_m_cells.track.w + 6, sl_m_cells.track.y, m_val);

        int my_txt = sl_m_cells.track.y + 21;
        const char* m_state = !m_auto ? "OFF" : (m_det ? "DET" : (m_dry ? "DRY" : (m_rec ? "POST" : "IDLE")));
        char m_line1[96];
        std::snprintf(m_line1, sizeof(m_line1), "M:%s(%.1fs) c:%d s:%.1f",
                      m_state, S.meteor_post_roll_left_s.load(),
                      S.meteor_active_cells.load(), S.meteor_last_score.load());
        draw_text(ren, meteor_box.x + 10, my_txt, m_line1,
                  m_det ? SDL_Color{250, 200, 70, 255}
                        : (m_dry ? SDL_Color{205, 165, 245, 255} : SDL_Color{185, 210, 225, 255}));

        my_txt += 17;
        char m_line2[96];
        std::snprintf(m_line2, sizeof(m_line2), "ev:%llu wd:%llu%s",
                      (unsigned long long)S.meteor_events.load(),
                      (unsigned long long)S.meteor_worker_dropped.load(),
                      S.meteor_fpack_fallback_fits.load() ? " FITS!" : "");
        draw_text(ren, meteor_box.x + 10, my_txt, m_line2, {160, 185, 205, 255});

        int iy = meteor_box.y + meteor_box.h + 6;
        char st[128];
        std::snprintf(st, sizeof(st), "S:%ld D:%ld Q:%zu/%zu El:%.1fs",
                      S.rec_saved.load(), S.rec_dropped.load(),
                      S.writer_queue_len.load(), S.writer_queue_cap.load(),
                      S.rec_elapsed_s.load());
        draw_text(ren, px, iy, st, rec_on ? SDL_Color{120, 240, 150, 255} : SDL_Color{210, 220, 230, 255});
        iy += 19;

        std::string smsg;
        { std::lock_guard<std::mutex> lk(S.cfg_m); smsg = S.status_msg; }
        draw_text(ren, px, iy, smsg.substr(0, 27).c_str(), {170, 200, 230, 255});
        iy += 19;

        long est_d = S.rec_est_dropped.load();
        if (est_d > 0) {
            char dmsg[64];
            std::snprintf(dmsg, sizeof(dmsg), "Skip:%ld", est_d);
            draw_text(ren, px, iy, dmsg, {245, 195, 70, 255});
        }

        draw_button(ren, btn_help, "Help", show_help, {55, 110, 175, 255},
                    {36, 42, 50, 255}, {85, 95, 110, 255}, true, help_label_tex);

        int exit_mx = 0, exit_my = 0;
        SDL_GetMouseState(&exit_mx, &exit_my);
        draw_exit_button(ren, btn_exit, point_in(exit_mx, exit_my, btn_exit));

        SDL_RenderPresent(ren);

        // Window title: statistics every 0.5 s, mouse pixel on every change.
        auto now = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(now - t_title).count();
        const double exp_s = std::max(1.0, (double)S.exposure_us.load()) / 1e6;
        if (dt >= 0.5) {
            const uint64_t cap_now = S.captured.load();
            // With long exposures wait for a frame instead of reporting 0 fps.
            if (cap_now != last_cap || dt > exp_s * 2.0 + 1.0) {
                cam_fps = (cap_now - last_cap) / dt;
                view_fps = (shown - last_shown) / dt;
                last_cap = cap_now;
                last_shown = shown;
                t_title = now;
                if (have_frame) {
                    sample_stats(disp, disp_type, (size_t)cur_w * cur_h, title_mean, title_max);
                }
            }
        }

        char px_info[96] = "";
        {
            int mx = 0, my = 0;
            SDL_GetMouseState(&mx, &my);
            const bool frame_matches = disp_roi.active == active_roi_snap.active &&
                (!disp_roi.active || (disp_roi.x == active_roi_snap.x && disp_roi.y == active_roi_snap.y &&
                                      disp_roi.w == active_roi_snap.w && disp_roi.h == active_roi_snap.h));
            const bool over_image = have_frame && !show_help && !shifting_roi && frame_matches &&
                                    mx < view_w && point_in(mx, my, last_dst_rect);
            int sx = -1, sy = -1, fx = 0, fy = 0;
            if (over_image) {
                fx = std::clamp((int)(((double)(mx - last_dst_rect.x) / last_dst_rect.w) * cur_w), 0, cur_w - 1);
                fy = std::clamp((int)(((double)(my - last_dst_rect.y) / last_dst_rect.h) * cur_h), 0, cur_h - 1);
                sx = fx + (disp_roi.active ? disp_roi.x : 0);
                sy = fy + (disp_roi.active ? disp_roi.y : 0);
            }
            const uint32_t value = over_image
                ? read_pixel_raw(disp, disp_type, cur_w, cur_h, fx, fy) : 0u;

            double avg = 0.0;
            bool have_avg = false;
            {
                std::lock_guard<std::mutex> lk(S.probe.m);
                if (sx != S.probe.x || sy != S.probe.y) {
                    S.probe.x = sx;
                    S.probe.y = sy;
                    S.probe.clear_locked();
                }
                // Right after a move the displayed frame is the first sample.
                if (over_image && S.probe.count == 0) S.probe.push_locked(value);
                if (S.probe.count > 0) {
                    avg = (double)S.probe.sum / (double)S.probe.count;
                    have_avg = true;
                }
            }
            if (over_image && have_avg) {
                std::snprintf(px_info, sizeof(px_info), " | px(%d,%d)=%u avg=%.1f",
                              sx, sy, value, avg);
            }
        }

        const double max_fps = 1.0 / exp_s;
        char title[384];
        std::snprintf(title, sizeof(title),
                      "FastCatch | %s | %dx%d | zoom:%.1fx | fps cam %.1f / view %.1f / max %.*f | mean:%05u max:%05u%s",
                      dev.model_name.c_str(), cur_w, cur_h, zoom, cam_fps, view_fps,
                      max_fps < 1.0 ? 3 : 1, max_fps, title_mean, title_max, px_info);
        if (title_shown != title) {
            title_shown = title;
            SDL_SetWindowTitle(win, title);
        }
    }

    S.quit.store(true);
    cap.join();
    {
        std::lock_guard<std::mutex> lk(S.wq_m);
        S.writer_stop = true;
        S.wq_cv.notify_all();
    }
    writer_thr.join();

    active_backend->close_camera();
    if (panel_cache_tex) SDL_DestroyTexture(panel_cache_tex);
    if (help_label_tex) SDL_DestroyTexture(help_label_tex);
    if (tex) SDL_DestroyTexture(tex);
    if (bg_tex) SDL_DestroyTexture(bg_tex);
    if (ren) SDL_DestroyRenderer(ren);
    if (win) SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}