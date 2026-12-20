// FastCatch — fast live view and video stream recorder (Linux, SDL2 + SVBCameraSDK)
// Foundation for meteor detection and clip/sequence capture.
//
// Build:
//   g++ -O3 -march=native -ffast-math -std=c++17 fastcatch.cpp \
//       ./SVBCameraSDK/lib/x64/libSVBCameraSDK.so \
//       /lib/x86_64-linux-gnu/libusb-1.0.so \
//       -o FastCatch \
//       -I./SVBCameraSDK/include \
//       $(sdl2-config --cflags --libs) -lpthread \
//       -Wl,-rpath,'$ORIGIN/SVBCameraSDK/lib/x64'

#define FASTCATCH_VERSION "2026.12.1"

#include <SDL2/SDL.h>
#include "./SVBCameraSDK/include/SVBCameraSDK.h"
#include "font10x16.h"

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

// ============================================================================
// Common camera, format, and memory types
// ============================================================================

struct Caps {
    long min = 0, max = 0, def = 0;
    bool ok = false;
};

struct RoiRect {
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
    bool active = false;
};

struct CameraDescriptor {
    int index = -1;
    std::string backend_name;
    std::string model_name;
    std::string serial_number;
};

struct CameraDeviceInfo {
    std::string backend_name;
    std::string model_name;
    std::string serial_number;
    int width = 0;
    int height = 0;
    bool is_color = false;
    SVB_BAYER_PATTERN bayer = SVB_BAYER_RG;
    int default_raw_type = SVB_IMG_RAW8;
    int high_raw_type    = SVB_IMG_RAW12;
    int low_raw_type     = SVB_IMG_RAW8;
    int roi_step_x = 2;
    int roi_step_y = 2;
    int roi_step_w = 8;
    int roi_step_h = 2;
    Caps gain_caps;
    Caps exp_caps;
};

class ICameraBackend {
public:
    virtual ~ICameraBackend() = default;
    virtual std::vector<CameraDescriptor> enumerate() = 0;
    virtual bool open_camera(int index, CameraDeviceInfo& out_info) = 0;
    virtual bool set_format_and_start(int img_type, const RoiRect& roi) = 0;
    virtual void stop_capture() = 0;
    virtual bool set_exposure(long exp_us, int& err_code) = 0;
    virtual bool set_gain(long gain, int& err_code) = 0;
    virtual int  get_frame(uint8_t* dst, long buf_bytes, int wait_ms, int& err_code) = 0;
    virtual void close_camera() = 0;
};

static long clampl(long v, const Caps& c) {
    if (!c.ok) return v;
    return std::max(c.min, std::min(c.max, v));
}

static int type_bits(int t) {
    switch (t) {
        case SVB_IMG_RAW8:  return 8;
        case SVB_IMG_RAW10: return 10;
        case SVB_IMG_RAW12: return 12;
        case SVB_IMG_RAW14: return 14;
        case SVB_IMG_RAW16: return 16;
        default:            return 8;
    }
}

static size_t type_bytes_per_pixel(int t) {
    return (t == SVB_IMG_RAW8) ? 1 : 2;
}

static const char* type_name(int t) {
    switch (t) {
        case SVB_IMG_RAW8:  return "RAW8";
        case SVB_IMG_RAW10: return "RAW10";
        case SVB_IMG_RAW12: return "RAW12";
        case SVB_IMG_RAW14: return "RAW14";
        case SVB_IMG_RAW16: return "RAW16";
        default:            return "RAW";
    }
}

static const char* bayer_pattern_str(SVB_BAYER_PATTERN p) {
    switch (p) {
        case SVB_BAYER_RG: return "RGGB";
        case SVB_BAYER_BG: return "BGGR";
        case SVB_BAYER_GR: return "GRBG";
        case SVB_BAYER_GB: return "GBRG";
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

static uint64_t query_available_ram_bytes() {
    std::ifstream in("/proc/meminfo");
    std::string key;
    uint64_t kb = 0;
    while (in >> key >> kb) {
        if (key == "MemAvailable:") {
            return kb * 1024ULL;
        }
        in.ignore(1024, '\n');
    }
    return 1024ULL * 1024ULL * 1024ULL;
}

static size_t compute_queue_capacity(size_t frame_bytes) {
    uint64_t avail = query_available_ram_bytes();
    uint64_t budget = (uint64_t)((double)avail * 0.70);
    size_t denom = std::max<size_t>(1, frame_bytes + 4096);
    size_t cap = (size_t)(budget / denom);
    return std::clamp<size_t>(cap, 4, 512);
}

static bool has_fpack_tool() {
    if (std::system("command -v fpack >/dev/null 2>&1") == 0) return true;
    return std::system("fpack -V >/dev/null 2>&1") == 0;
}

enum RecFormat { REC_FITS = 0, REC_FIT_FZ = 1, REC_SER = 2 };
enum StopMode  { STOP_FRAMES = 0, STOP_SECONDS = 1 };
enum PreviewMode { PREV_LINEAR = 0, PREV_STRETCH = 1, PREV_AUTO_STF = 2, PREV_COUNT };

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

static long range_min_us(ExpRangeId r, const Caps& exp_caps) {
    const auto& spec = EXP_RANGES[(int)r];
    long v = spec.min_units * spec.unit_us;
    if (exp_caps.ok) v = std::max(v, exp_caps.min);
    return std::max(1L, v);
}

static long range_max_us(ExpRangeId r, const Caps& exp_caps) {
    const auto& spec = EXP_RANGES[(int)r];
    long v = spec.max_units * spec.unit_us;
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
    long u = (clamped + step / 2) / step;
    long min_u = std::max(1L, (rmin + step - 1) / step);
    long max_u = std::max(min_u, rmax / step);
    return std::max(min_u, std::min(max_u, u));
}

static long range_units_to_exp_us(long units, ExpRangeId r, const Caps& exp_caps) {
    const auto& spec = EXP_RANGES[(int)r];
    long u = std::max(spec.min_units, std::min(spec.max_units, units));
    return clampl(u * spec.unit_us, exp_caps);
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
                                      const std::string& prefix_raw) {
    std::string model = sanitize_token(model_raw);
    std::string sn_clean = sanitize_token(sn_raw);
    std::string sn_tail = sn_clean.size() > 6 ? sn_clean.substr(sn_clean.size() - 6) : sn_clean;
    if (sn_tail.empty()) sn_tail = "000000";

    using namespace std::chrono;
    auto now = system_clock::now();
    auto tt = system_clock::to_time_t(now);
    int msec = (int)std::clamp<long long>(
        duration_cast<milliseconds>(now.time_since_epoch()).count() % 1000, 0, 999);

    std::tm tm_local{};
    localtime_r(&tt, &tm_local);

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
    bool sn_meaningful = !sn_clean.empty() &&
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
    long exposure_us = 30000;
    int want_type = SVB_IMG_RAW16;
    int rec_format = REC_FITS;
    int fpack_q = 0;
    int stop_mode = STOP_FRAMES;
    long target_frames = 100;
    double target_seconds = 10.0;
    std::string out_dir = "./camera-images";
    std::string file_prefix;
    double focal_mm = 1200.0;
    double pixel_size_um = 2.9;
    bool show_crosshair = false;
    int preview_mode = PREV_LINEAR;
    double zoom = 1.0;
    double pan_x = 0.0;
    double pan_y = 0.0;
    int exp_range = -1;
    int roi_x = 0;
    int roi_y = 0;
    int roi_w = 0;
    int roi_h = 0;
    bool roi_active = false;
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
            else if (k == "exposure_us")    cfg.exposure_us = std::stol(v);
            else if (k == "want_type")      cfg.want_type = std::stoi(v);
            else if (k == "rec_format")     cfg.rec_format = std::stoi(v);
            else if (k == "fpack_q")        cfg.fpack_q = std::stoi(v);
            else if (k == "stop_mode")      cfg.stop_mode = std::stoi(v);
            else if (k == "target_frames")  cfg.target_frames = std::max<long>(1, std::stol(v));
            else if (k == "target_seconds") cfg.target_seconds = std::max(0.1, std::stod(v));
            else if (k == "out_dir")        { if (!v.empty()) cfg.out_dir = v; }
            else if (k == "file_prefix")    cfg.file_prefix = v;
            else if (k == "focal_mm")       cfg.focal_mm = std::max(0.0, std::stod(v));
            else if (k == "pixel_size_um")  cfg.pixel_size_um = std::max(0.0, std::stod(v));
            else if (k == "show_crosshair") cfg.show_crosshair = (v == "1" || v == "true");
            else if (k == "preview_mode")   cfg.preview_mode = std::clamp(std::stoi(v), 0, (int)PREV_COUNT - 1);
            else if (k == "auto_stretch")   cfg.preview_mode = (v == "1" || v == "true") ? PREV_AUTO_STF : PREV_LINEAR;
            else if (k == "zoom")           cfg.zoom = std::clamp(std::stod(v), 0.25, 8.0);
            else if (k == "pan_x")          cfg.pan_x = std::stod(v);
            else if (k == "pan_y")          cfg.pan_y = std::stod(v);
            else if (k == "exp_range")      cfg.exp_range = std::stoi(v);
            else if (k == "roi_x")          cfg.roi_x = std::max(0, std::stoi(v));
            else if (k == "roi_y")          cfg.roi_y = std::max(0, std::stoi(v));
            else if (k == "roi_w")          cfg.roi_w = std::max(0, std::stoi(v));
            else if (k == "roi_h")          cfg.roi_h = std::max(0, std::stoi(v));
            else if (k == "roi_active")     cfg.roi_active = (v == "1" || v == "true");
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
            << "exposure_us=" << cfg.exposure_us << "\n"
            << "want_type=" << cfg.want_type << "\n"
            << "rec_format=" << cfg.rec_format << "\n"
            << "fpack_q=" << cfg.fpack_q << "\n"
            << "stop_mode=" << cfg.stop_mode << "\n"
            << "target_frames=" << cfg.target_frames << "\n"
            << "target_seconds=" << cfg.target_seconds << "\n"
            << "out_dir=" << cfg.out_dir << "\n"
            << "file_prefix=" << cfg.file_prefix << "\n"
            << "focal_mm=" << cfg.focal_mm << "\n"
            << "pixel_size_um=" << cfg.pixel_size_um << "\n"
            << "show_crosshair=" << (cfg.show_crosshair ? 1 : 0) << "\n"
            << "preview_mode=" << cfg.preview_mode << "\n"
            << "zoom=" << cfg.zoom << "\n"
            << "pan_x=" << cfg.pan_x << "\n"
            << "pan_y=" << cfg.pan_y << "\n"
            << "exp_range=" << cfg.exp_range << "\n"
            << "roi_x=" << cfg.roi_x << "\n"
            << "roi_y=" << cfg.roi_y << "\n"
            << "roi_w=" << cfg.roi_w << "\n"
            << "roi_h=" << cfg.roi_h << "\n"
            << "roi_active=" << (cfg.roi_active ? 1 : 0) << "\n";
    }
    std::error_code ec;
    fs::rename(tmp_path, cfg_path, ec);
    if (ec) {
        fs::remove(tmp_path, ec);
        return false;
    }
    return true;
}

// ============================================================================
// SVBONY camera backend
// ============================================================================

class SvbonyCameraBackend final : public ICameraBackend {
public:
    ~SvbonyCameraBackend() override { close_camera(); }

    std::vector<CameraDescriptor> enumerate() override {
        std::vector<CameraDescriptor> list;
        int n = SVBGetNumOfConnectedCameras();
        for (int i = 0; i < n; ++i) {
            SVB_CAMERA_INFO info{};
            if (SVBGetCameraInfo(&info, i) == SVB_SUCCESS) {
                CameraDescriptor d;
                d.index = i;
                d.backend_name = "SVBCameraSDK";
                d.model_name = info.FriendlyName;
                d.serial_number = info.CameraSN;
                list.push_back(std::move(d));
            }
        }
        return list;
    }

    bool open_camera(int index, CameraDeviceInfo& out_info) override {
        close_camera();
        SVB_CAMERA_INFO info{};
        if (SVBGetCameraInfo(&info, index) != SVB_SUCCESS) return false;
        id_ = info.CameraID;
        if (SVBOpenCamera(id_) != SVB_SUCCESS) {
            id_ = -1;
            return false;
        }

        SVB_CAMERA_PROPERTY prop{};
        if (SVBGetCameraProperty(id_, &prop) != SVB_SUCCESS) {
            close_camera();
            return false;
        }

        W_ = prop.MaxWidth;
        H_ = prop.MaxHeight;
        color_ = (prop.IsColorCam == SVB_TRUE);

        bool has_raw8 = false, has_raw12 = false, has_raw16 = false;
        for (int i = 0; i < 8 && prop.SupportedVideoFormat[i] != SVB_IMG_END; ++i) {
            int t = prop.SupportedVideoFormat[i];
            if (t == SVB_IMG_RAW8)  has_raw8 = true;
            if (t == SVB_IMG_RAW12) has_raw12 = true;
            if (t == SVB_IMG_RAW16) has_raw16 = true;
        }

        int def_raw = SVB_IMG_RAW8;
        if (has_raw16)      def_raw = SVB_IMG_RAW16;
        else if (has_raw12) def_raw = SVB_IMG_RAW12;
        else if (has_raw8)  def_raw = SVB_IMG_RAW8;
        else if (prop.SupportedVideoFormat[0] != SVB_IMG_END) def_raw = prop.SupportedVideoFormat[0];

        int hi_raw = has_raw16 ? SVB_IMG_RAW16 : (has_raw12 ? SVB_IMG_RAW12 : def_raw);
        int lo_raw = has_raw8  ? SVB_IMG_RAW8  : def_raw;

        SVBSetROIFormat(id_, 0, 0, W_, H_, 1);

        Caps c_speed = query_caps(SVB_FRAME_SPEED_MODE);
        if (c_speed.ok) {
            SVBSetControlValue(id_, SVB_FRAME_SPEED_MODE, c_speed.max, SVB_FALSE);
        }

        Caps c_gain = query_caps(SVB_GAIN);
        Caps c_exp  = query_caps(SVB_EXPOSURE);
        if (!c_gain.ok) { c_gain.min = 0;  c_gain.max = 500;      c_gain.def = 100;   c_gain.ok = true; }
        if (!c_exp.ok)  { c_exp.min  = 10; c_exp.max  = 10000000; c_exp.def  = 30000; c_exp.ok  = true; }

        out_info.backend_name     = "SVBCameraSDK";
        out_info.model_name       = info.FriendlyName;
        out_info.serial_number    = info.CameraSN;
        out_info.width            = W_;
        out_info.height           = H_;
        out_info.is_color         = color_;
        out_info.bayer            = prop.BayerPattern;
        out_info.default_raw_type = def_raw;
        out_info.high_raw_type    = hi_raw;
        out_info.low_raw_type     = lo_raw;
        out_info.roi_step_x       = 2;
        out_info.roi_step_y       = 2;
        out_info.roi_step_w       = 8;
        out_info.roi_step_h       = 2;
        out_info.gain_caps        = c_gain;
        out_info.exp_caps         = c_exp;
        return true;
    }

    bool set_format_and_start(int img_type, const RoiRect& roi) override {
        if (id_ < 0) return false;
        if (capturing_) {
            SVBStopVideoCapture(id_);
            capturing_ = false;
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
        }

        SVB_ERROR_CODE e = SVBSetOutputImageType(id_, (SVB_IMG_TYPE)img_type);
        if (e != SVB_SUCCESS) {
            std::fprintf(stderr, "SVBSetOutputImageType(%d) error %d\n", img_type, (int)e);
            return false;
        }

        int rx = 0, ry = 0, rw = W_, rh = H_;
        if (roi.active && roi.w >= 64 && roi.h >= 64 &&
            roi.x + roi.w <= W_ && roi.y + roi.h <= H_) {
            rx = (roi.x / 2) * 2;
            ry = (roi.y / 2) * 2;
            rw = (roi.w / 8) * 8;
            rh = (roi.h / 2) * 2;
        }

        e = SVBSetROIFormat(id_, rx, ry, rw, rh, 1);
        if (e != SVB_SUCCESS) {
            std::fprintf(stderr, "SVBSetROIFormat(%d,%d,%dx%d) error %d, fallback full\n",
                         rx, ry, rw, rh, (int)e);
            SVBSetROIFormat(id_, 0, 0, W_, H_, 1);
        }

        e = SVBStartVideoCapture(id_);
        if (e != SVB_SUCCESS) {
            std::fprintf(stderr, "SVBStartVideoCapture error %d\n", (int)e);
            return false;
        }
        capturing_ = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        return true;
    }

    void stop_capture() override {
        if (id_ >= 0 && capturing_) {
            SVBStopVideoCapture(id_);
            capturing_ = false;
        }
    }

    bool set_exposure(long exp_us, int& err_code) override {
        if (id_ < 0) { err_code = -1; return false; }
        SVB_ERROR_CODE e = SVBSetControlValue(id_, SVB_EXPOSURE, exp_us, SVB_FALSE);
        err_code = (int)e;
        return e == SVB_SUCCESS;
    }

    bool set_gain(long gain, int& err_code) override {
        if (id_ < 0) { err_code = -1; return false; }
        SVB_ERROR_CODE e = SVBSetControlValue(id_, SVB_GAIN, gain, SVB_FALSE);
        err_code = (int)e;
        return e == SVB_SUCCESS;
    }

    int get_frame(uint8_t* dst, long buf_bytes, int wait_ms, int& err_code) override {
        if (id_ < 0 || !capturing_ || !dst || buf_bytes <= 0) {
            err_code = -1;
            return -1;
        }
        SVB_ERROR_CODE r = SVBGetVideoData(id_, dst, buf_bytes, wait_ms);
        err_code = (int)r;
        if (r == SVB_SUCCESS) return 1;
        if (r == SVB_ERROR_TIMEOUT) return 0;
        return -1;
    }

    void close_camera() override {
        stop_capture();
        if (id_ >= 0) {
            SVBCloseCamera(id_);
            id_ = -1;
        }
    }

private:
    Caps query_caps(SVB_CONTROL_TYPE t) const {
        Caps c;
        int n = 0;
        if (id_ < 0 || SVBGetNumOfControls(id_, &n) != SVB_SUCCESS) return c;
        for (int i = 0; i < n; ++i) {
            SVB_CONTROL_CAPS cc{};
            if (SVBGetControlCaps(id_, i, &cc) == SVB_SUCCESS && cc.ControlType == t) {
                c.min = cc.MinValue;
                c.max = cc.MaxValue;
                c.def = cc.DefaultValue;
                c.ok = true;
                break;
            }
        }
        return c;
    }

    int id_ = -1;
    int W_ = 0, H_ = 0;
    bool color_ = false;
    bool capturing_ = false;
};

static std::unique_ptr<ICameraBackend> create_svbony_backend() {
    return std::make_unique<SvbonyCameraBackend>();
}

// ============================================================================
// FITS and SER writers
// ============================================================================

struct FitsMeta {
    double focal_mm = 0.0;
    double pixel_size_um = 0.0;
    bool is_color = false;
    SVB_BAYER_PATTERN bayer = SVB_BAYER_RG;
};

static void fits_write_card(std::vector<char>& hdr, const char* key, const std::string& val_str,
                            bool is_str, const char* comment) {
    char card[81];
    std::memset(card, ' ', 80);
    card[80] = '\0';

    size_t klen = std::min<size_t>(8, std::strlen(key));
    std::memcpy(card, key, klen);
    if (std::strlen(key) > 0) {
        card[8] = '=';
        card[9] = ' ';
        if (is_str) {
            card[10] = '\'';
            size_t vlen = std::min<size_t>(18, val_str.size());
            std::memcpy(card + 11, val_str.data(), vlen);
            card[11 + vlen] = '\'';
        } else {
            size_t start = (val_str.size() < 20) ? (30 - val_str.size()) : 10;
            size_t vlen = std::min<size_t>(20, val_str.size());
            std::memcpy(card + start, val_str.data(), vlen);
        }
        if (comment && *comment) {
            card[31] = '/';
            card[32] = ' ';
            size_t clen = std::min<size_t>(47, std::strlen(comment));
            std::memcpy(card + 33, comment, clen);
        }
    }
    hdr.insert(hdr.end(), card, card + 80);
}

static bool write_fits_file(const fs::path& path, const uint8_t* raw, int W, int H,
                            int img_type, long exposure_us, long gain,
                            const std::string& camera_name, const FitsMeta& meta) {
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
    fits_write_card(hdr, "EXPTIME", std::to_string(exposure_us / 1e6), false, "exposure in seconds");
    fits_write_card(hdr, "GAIN", std::to_string(gain), false, "camera gain");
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
    fits_write_card(hdr, "INSTRUME", camera_name.substr(0, 18), true, "camera model");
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
              SVB_BAYER_PATTERN bayer, const std::string& instrument) {
        close();
        out_.open(path, std::ios::binary);
        if (!out_) return false;
        path_ = path;
        frames_ = 0;
        W_ = W; H_ = H; bits_ = bits; color_ = color;

        int32_t color_id = 0;
        if (color) {
            switch (bayer) {
                case SVB_BAYER_RG: color_id = 8; break;
                case SVB_BAYER_GR: color_id = 9; break;
                case SVB_BAYER_GB: color_id = 10; break;
                case SVB_BAYER_BG: color_id = 11; break;
                default:           color_id = 8; break;
            }
        }

        char hdr[178];
        std::memset(hdr, 0, sizeof(hdr));
        std::memcpy(hdr + 0, "LUCAM-RECORDER", 14);
        auto write_i32_le = [&](int off, int32_t v) {
            hdr[off + 0] = (char)(v & 0xFF);
            hdr[off + 1] = (char)((v >> 8) & 0xFF);
            hdr[off + 2] = (char)((v >> 16) & 0xFF);
            hdr[off + 3] = (char)((v >> 24) & 0xFF);
        };
        write_i32_le(14, 0);
        write_i32_le(18, color_id);
        write_i32_le(22, 1);
        write_i32_le(26, W);
        write_i32_le(30, H);
        write_i32_le(34, bits);
        write_i32_le(38, 0);

        std::string inst = instrument.substr(0, 40);
        std::memcpy(hdr + 42, inst.data(), inst.size());
        out_.write(hdr, sizeof(hdr));
        return (bool)out_;
    }

    bool write_frame(const uint8_t* raw, int cur_type) {
        if (!out_ || !out_.is_open()) return false;
        const size_t npix = (size_t)W_ * H_;
        if (bits_ <= 8) {
            if (cur_type == SVB_IMG_RAW8) {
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
            if (cur_type == SVB_IMG_RAW8) {
                tmp16_.resize(npix);
                for (size_t i = 0; i < npix; ++i) tmp16_[i] = (uint16_t)raw[i];
                out_.write((const char*)tmp16_.data(), (std::streamsize)(npix * 2));
            } else {
                out_.write((const char*)raw, (std::streamsize)(npix * 2));
            }
        }
        frames_++;
        return (bool)out_;
    }

    bool is_open() const { return out_.is_open(); }

    void close() {
        if (out_.is_open()) {
            out_.seekp(38, std::ios::beg);
            int32_t fc = frames_;
            char b[4] = {(char)(fc & 0xFF), (char)((fc >> 8) & 0xFF),
                         (char)((fc >> 16) & 0xFF), (char)((fc >> 24) & 0xFF)};
            out_.write(b, 4);
            out_.close();
        }
    }

    ~SerWriter() { close(); }

private:
    std::ofstream out_;
    fs::path path_;
    std::vector<uint8_t> tmp8_;
    std::vector<uint16_t> tmp16_;
    int W_ = 0, H_ = 0, bits_ = 8, frames_ = 0;
    bool color_ = false;
};

// ============================================================================
// Shared state and async writer
// ============================================================================

struct WriteJob {
    int kind = 0; // 0 = open_ser, 1 = frame, 2 = close_ser
    uint64_t rec_gen = 0;
    int fmt = REC_FITS;
    int fpack_q = 0;
    int img_type = SVB_IMG_RAW16;
    int W = 0, H = 0;
    long exp_us = 0;
    long gain = 0;
    bool is_color = false;
    SVB_BAYER_PATTERN bayer = SVB_BAYER_RG;
    FitsMeta meta{};
    std::string model_name;
    fs::path dir_path;
    std::string base_name;
    std::vector<uint8_t> data;
};

struct Shared {
    std::atomic<long> gain{100};
    std::atomic<long> exposure_us{30000};
    std::atomic<int>  want_type{SVB_IMG_RAW16};
    std::atomic<bool> quit{false};
    std::atomic<uint64_t> captured{0};
    std::atomic<uint64_t> timeouts{0};
    std::atomic<int>      last_err{0};

    std::atomic<uint64_t> roi_ver{0};

    std::atomic<bool> rec_active{false};
    std::atomic<bool> rec_stop_req{false};
    std::atomic<uint64_t> rec_gen{0};
    std::atomic<int>  rec_format{REC_FITS};
    std::atomic<int>  fpack_q{0};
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

    std::mutex cfg_m;
    std::string out_dir = "./camera-images";
    std::string file_prefix;
    std::string status_msg = "Ready";
    double focal_mm = 1200.0;
    double pixel_size_um = 2.9;
    RoiRect active_roi{};

    std::mutex m;
    std::vector<uint8_t> frame;
    int      frame_type = SVB_IMG_RAW16;
    int      frame_w = 0;
    int      frame_h = 0;
    RoiRect  frame_roi{};
    uint64_t seq = 0;

    std::mutex wq_m;
    std::condition_variable wq_cv;
    std::deque<WriteJob> wq;
    bool writer_stop = false;
};

static void writer_loop(Shared& S) {
    SerWriter ser;
    bool ser_ok = false;
    uint64_t ser_gen = 0;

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
            ser_ok = false;
            ser_gen = job.rec_gen;

            fs::path full = job.dir_path / (job.base_name + ".ser");
            int bits = (job.img_type == SVB_IMG_RAW8) ? 8 : 16;
            ser_ok = ser.open(full, job.W, job.H, bits, job.is_color, job.bayer, job.model_name);
            std::lock_guard<std::mutex> lk(S.cfg_m);
            S.status_msg = ser_ok ? ("Rec SER: " + job.base_name + ".ser")
                                  : "SER open error!";
            if (!ser_ok && job.rec_gen == S.rec_gen.load()) {
                S.rec_dropped.fetch_add(1);
            }
            continue;
        }

        if (job.kind == 2) {
            if (ser.is_open() && job.rec_gen == ser_gen) {
                ser.close();
                ser_ok = false;
            }
            continue;
        }

        bool ok = false;
        if (job.fmt == REC_SER) {
            ok = ser_ok && (job.rec_gen == ser_gen) && ser.write_frame(job.data.data(), job.img_type);
        } else if (job.fmt == REC_FITS) {
            fs::path full = job.dir_path / (job.base_name + ".fits");
            ok = write_fits_file(full, job.data.data(), job.W, job.H,
                                 job.img_type, job.exp_us, job.gain, job.model_name, job.meta);
        } else if (job.fmt == REC_FIT_FZ) {
            fs::path tmp_fits = job.dir_path / (job.base_name + ".fits");
            fs::path tmp_fz   = job.dir_path / (job.base_name + ".fits.fz");
            fs::path out_fz   = job.dir_path / (job.base_name + ".fit.fz");
            if (write_fits_file(tmp_fits, job.data.data(), job.W, job.H,
                                job.img_type, job.exp_us, job.gain, job.model_name, job.meta)) {
                std::string q_arg = (job.fpack_q > 0) ? (" -q " + std::to_string(job.fpack_q)) : "";
                std::string cmd = "fpack -D" + q_arg + " \"" + tmp_fits.string() + "\" >/dev/null 2>&1";
                int rc = std::system(cmd.c_str());
                std::error_code ec;
                bool fallback_used = false;
                if ((rc != 0 || !fs::exists(tmp_fz, ec)) && job.fpack_q > 0 && fs::exists(tmp_fits, ec)) {
                    std::string cmd_lossless = "fpack -D \"" + tmp_fits.string() + "\" >/dev/null 2>&1";
                    rc = std::system(cmd_lossless.c_str());
                    fallback_used = (rc == 0 && fs::exists(tmp_fz, ec));
                }
                if (rc == 0 && fs::exists(tmp_fz, ec)) {
                    fs::remove(out_fz, ec);
                    fs::rename(tmp_fz, out_fz, ec);
                    ok = !ec;
                    if (ok && fallback_used) {
                        std::lock_guard<std::mutex> lk(S.cfg_m);
                        S.status_msg = "fpack fallback lossless";
                    }
                } else {
                    std::fprintf(stderr, "fpack failed rc=%d for %s\n", rc, tmp_fits.c_str());
                    fs::remove(tmp_fits, ec);
                    fs::remove(tmp_fz, ec);
                    ok = false;
                    std::lock_guard<std::mutex> lk(S.cfg_m);
                    S.status_msg = "fpack failed (rc=" + std::to_string(rc) + ")";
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
}

static void capture_loop(ICameraBackend* cam, const CameraDeviceInfo& dev, Shared& S) {
    const int MAX_W = dev.width, MAX_H = dev.height;
    const size_t max_bytes = (size_t)MAX_W * MAX_H * 2;
    std::vector<uint8_t> buf(max_bytes);

    long cur_gain = -1, cur_exp = -1;
    int  cur_type = -1;
    uint64_t cur_roi_ver = 0;
    RoiRect cur_roi{};
    int cur_w = MAX_W, cur_h = MAX_H;
    bool running = false;
    bool gain_err_logged = false;

    bool rec_was_active = false;
    bool ser_session_open = false;
    uint64_t cur_rec_gen = 0;
    long rec_enqueued = 0;

    auto rec_start_tp = std::chrono::steady_clock::now();
    auto last_frame_tp = std::chrono::steady_clock::now();
    bool have_last_frame_tp = false;
    auto last_space_tp = std::chrono::steady_clock::now();
    bool space_checked_on_start = false;
    bool space_checked_on_cam_start = false;

    FitsMeta meta;
    meta.is_color = dev.is_color;
    meta.bayer = dev.bayer;

    auto refresh_free_space = [&](const std::chrono::steady_clock::time_point& tp) {
        std::string dir_str;
        {
            std::lock_guard<std::mutex> lk(S.cfg_m);
            dir_str = S.out_dir;
        }
        S.free_space_gb.store(query_free_space_gb(dir_str));
        last_space_tp = tp;
    };

    auto push_writer_job = [&](WriteJob&& job) -> bool {
        size_t cap = S.writer_queue_cap.load();
        std::lock_guard<std::mutex> lk(S.wq_m);
        if (S.wq.size() >= cap) {
            return false;
        }
        S.wq.push_back(std::move(job));
        S.writer_queue_len.store(S.wq.size());
        S.wq_cv.notify_one();
        return true;
    };

    auto stop_recording = [&](const char* reason) {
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
        rec_was_active = false;
        rec_enqueued = 0;
        have_last_frame_tp = false;
        space_checked_on_start = false;
        last_space_tp = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lk(S.cfg_m);
        S.status_msg = std::string("Rec stopped (") + reason + "): S=" + std::to_string(S.rec_saved.load())
                       + " D=" + std::to_string(S.rec_dropped.load());
    };

    while (!S.quit.load(std::memory_order_relaxed)) {
        if (S.rec_stop_req.load()) {
            stop_recording("manual");
        }

        int wt = S.want_type.load();
        uint64_t rv = S.roi_ver.load();
        if (wt != cur_type || rv != cur_roi_ver) {
            if (rec_was_active) stop_recording(wt != cur_type ? "format changed" : "ROI changed");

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
            cur_roi_ver = rv;
            cur_roi = next_roi;
            cur_w = (cur_roi.active && cur_roi.w > 0) ? cur_roi.w : MAX_W;
            cur_h = (cur_roi.active && cur_roi.h > 0) ? cur_roi.h : MAX_H;
            running = true;
            cur_gain = -1;
            cur_exp  = -1;
            std::fill(buf.begin(), buf.end(), 0);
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

        long g = S.gain.load(), ex = S.exposure_us.load();
        if (ex != cur_exp) {
            int ec = 0;
            cam->set_exposure(ex, ec);
            cur_exp = ex;
            have_last_frame_tp = false;
        }
        if (g != cur_gain) {
            int ec = 0;
            if (cam->set_gain(g, ec)) {
                cur_gain = g;
                gain_err_logged = false;
            } else if (!gain_err_logged) {
                std::fprintf(stderr, "Set GAIN(%ld) error %d\n", g, ec);
                gain_err_logged = true;
            }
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
            }
            fs::path dir_path(dir_str.empty() ? "./camera-images" : dir_str);
            std::error_code ec;
            fs::create_directories(dir_path, ec);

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
            have_last_frame_tp = false;
            refresh_free_space(rec_start_tp);
            space_checked_on_start = true;
            rec_was_active = true;

            int fmt = S.rec_format.load();
            if (fmt == REC_FIT_FZ && !has_fpack_tool()) {
                std::lock_guard<std::mutex> lk(S.cfg_m);
                S.status_msg = "fpack not found (libcfitsio-bin)";
                S.rec_active.store(false);
                rec_was_active = false;
                space_checked_on_start = false;
            } else if (fmt == REC_SER) {
                WriteJob j;
                j.kind = 0;
                j.rec_gen = cur_rec_gen;
                j.fmt = REC_SER;
                j.img_type = cur_type;
                j.W = cur_w; j.H = cur_h;
                j.is_color = dev.is_color;
                j.bayer = dev.bayer;
                j.model_name = dev.model_name;
                j.dir_path = dir_path;
                j.base_name = make_base_filename(dev.model_name, dev.serial_number, prefix_str);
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
            if (S.stop_mode.load() == STOP_SECONDS) {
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

        if (buf.size() < max_bytes) buf.resize(max_bytes);
        size_t sz = (size_t)cur_w * cur_h * type_bytes_per_pixel(cur_type);
        int waitms = std::max<int>(1000, (int)std::min<long>(60000L, cur_exp / 1000) * 2 + 1000);
        int sdk_err = 0;

        int gr = cam->get_frame(buf.data(), (long)sz, waitms, sdk_err);
        if (gr == 1) {
            auto frame_tp = std::chrono::steady_clock::now();
            if (S.rec_active.load()) {
                if (have_last_frame_tp) {
                    double dt_f = std::chrono::duration<double>(frame_tp - last_frame_tp).count();
                    double exp_s = std::max(0.002, (double)cur_exp / 1e6);
                    if (dt_f > exp_s * 1.9 + 0.02) {
                        long est = (long)std::llround(dt_f / exp_s) - 1;
                        if (est > 0) S.rec_est_dropped.fetch_add(est);
                    }
                }
                last_frame_tp = frame_tp;
                have_last_frame_tp = true;

                int fmt = S.rec_format.load();
                int fq = S.fpack_q.load();
                std::string dir_str;
                std::string prefix_str;
                {
                    std::lock_guard<std::mutex> lk(S.cfg_m);
                    dir_str = S.out_dir;
                    prefix_str = S.file_prefix;
                    meta.focal_mm = S.focal_mm;
                    meta.pixel_size_um = S.pixel_size_um;
                }

                WriteJob j;
                j.kind = 1;
                j.rec_gen = cur_rec_gen;
                j.fmt = fmt;
                j.fpack_q = fq;
                j.img_type = cur_type;
                j.W = cur_w; j.H = cur_h;
                j.exp_us = cur_exp;
                j.gain = cur_gain;
                j.is_color = dev.is_color;
                j.bayer = dev.bayer;
                j.meta = meta;
                j.model_name = dev.model_name;
                j.dir_path = fs::path(dir_str.empty() ? "./camera-images" : dir_str);
                j.base_name = make_base_filename(dev.model_name, dev.serial_number, prefix_str);
                j.data.assign(buf.begin(), buf.begin() + (ptrdiff_t)sz);

                if (push_writer_job(std::move(j))) {
                    ++rec_enqueued;
                } else {
                    S.rec_dropped.fetch_add(1);
                    std::lock_guard<std::mutex> lk(S.cfg_m);
                    S.status_msg = "Write queue full! Frame dropped";
                }

                double el = std::chrono::duration<double>(frame_tp - rec_start_tp).count();
                S.rec_elapsed_s.store(el);
                if (S.stop_mode.load() == STOP_FRAMES && rec_enqueued >= S.target_frames.load()) {
                    stop_recording("frames");
                } else if (S.stop_mode.load() == STOP_SECONDS && el >= S.target_seconds.load()) {
                    stop_recording("time");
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
    if (running) cam->stop_capture();
}

// ============================================================================
// Fast 2x2 debayer/mono -> RGB24, RAW Stretch/STF, and statistics
// ============================================================================

struct RawStretchParams {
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

template <typename T>
static RawStretchParams compute_raw_stretch_params(const T* src, int W, int H, int bits,
                                                   PreviewMode mode) {
    RawStretchParams p;
    p.use_mtf = (mode == PREV_AUTO_STF);
    const size_t npix = (size_t)W * H;
    if (!src || npix == 0) { p.lo = 0.0; p.hi = 1.0; return p; }

    const double max_adu = (double)((1u << std::clamp(bits, 1, 16)) - 1u);
    const size_t step = std::max<size_t>(1, npix / 65536);

    std::vector<double> s;
    s.reserve(npix / step + 1);
    for (size_t i = 0; i < npix; i += step) {
        s.push_back((double)src[i]);
    }
    if (s.size() < 8) { p.lo = 0.0; p.hi = max_adu; return p; }

    auto at_pct = [&](double pct) -> double {
        std::vector<double> tmp = s;
        size_t idx = (size_t)std::clamp(pct * (double)(tmp.size() - 1), 0.0, (double)(tmp.size() - 1));
        std::nth_element(tmp.begin(), tmp.begin() + idx, tmp.end());
        return tmp[idx];
    };

    if (mode == PREV_STRETCH) {
        p.lo = at_pct(0.002);
        p.hi = at_pct(0.998);
        if (p.hi <= p.lo + 1.0) p.hi = p.lo + 1.0;
        return p;
    }

    double med = at_pct(0.50);
    std::vector<double> devs(s.size());
    for (size_t i = 0; i < s.size(); ++i) devs[i] = std::abs(s[i] - med);
    size_t mid = devs.size() / 2;
    std::nth_element(devs.begin(), devs.begin() + mid, devs.end());
    double sigma = std::max(1.0, devs[mid] * 1.4826);

    p.lo = std::max(0.0, med - 2.8 * sigma);
    double p_hi = at_pct(0.998);
    p.hi = std::min(max_adu, std::max(p.lo + 1.0, std::max(p_hi, med + 8.0 * sigma)));

    double bg = std::clamp((med - p.lo) / std::max(1.0, p.hi - p.lo), 1e-4, 0.999);
    constexpr double target_bg = 0.25;
    double m = (bg * (target_bg - 1.0)) / ((2.0 * target_bg - 1.0) * bg - target_bg);
    p.m = std::clamp(m, 1e-4, 0.9999);
    return p;
}

template <typename T>
static void process_half_frame(const T* __restrict__ src, int W, int H, int shift,
                               int rx, int ry, int bx, int by, bool is_color,
                               PreviewMode mode, const RawStretchParams& sp,
                               uint8_t* __restrict__ dst, int pitch) {
    if (!src || !dst || W < 2 || H < 2 || pitch <= 0) return;
    const int w2 = W >> 1;
    const int h2 = H >> 1;
    const int ri = (ry << 1) + rx;
    const int bi = (by << 1) + bx;
    const bool stretch = (mode != PREV_LINEAR);

    if (!is_color) {
        for (int y = 0; y < h2; ++y) {
            const T* r0 = src + (size_t)(y << 1) * W;
            const T* r1 = r0 + W;
            uint8_t* o = dst + (size_t)y * pitch;
            for (int x = 0; x < w2; ++x) {
                const int x2 = x << 1;
                uint32_t sum4 = (uint32_t)r0[x2] + (uint32_t)r0[x2 + 1] +
                                (uint32_t)r1[x2] + (uint32_t)r1[x2 + 1];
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
        for (int x = 0; x < w2; ++x) {
            const int x2 = x << 1;
            uint32_t b[4] = {r0[x2], r0[x2 + 1], r1[x2], r1[x2 + 1]};
            uint32_t R = b[ri];
            uint32_t B = b[bi];
            uint32_t G = (b[0] + b[1] + b[2] + b[3] - R - B) >> 1;

            if (stretch) {
                o[0] = eval_raw_stretch_u8((double)R, sp);
                o[1] = eval_raw_stretch_u8((double)G, sp);
                o[2] = eval_raw_stretch_u8((double)B, sp);
            } else {
                R >>= shift; G >>= shift; B >>= shift;
                o[0] = (uint8_t)std::min<uint32_t>(R, 255u);
                o[1] = (uint8_t)std::min<uint32_t>(G, 255u);
                o[2] = (uint8_t)std::min<uint32_t>(B, 255u);
            }
            o += 3;
        }
    }
}

static void bayer_offsets(SVB_BAYER_PATTERN p, int& rx, int& ry, int& bx, int& by) {
    switch (p) {
        case SVB_BAYER_RG: rx = 0; ry = 0; bx = 1; by = 1; break;
        case SVB_BAYER_BG: rx = 1; ry = 1; bx = 0; by = 0; break;
        case SVB_BAYER_GR: rx = 1; ry = 0; bx = 0; by = 1; break;
        case SVB_BAYER_GB: rx = 0; ry = 1; bx = 1; by = 0; break;
        default:           rx = 0; ry = 0; bx = 1; by = 1; break;
    }
}

static void sample_stats(const std::vector<uint8_t>& raw, int type, size_t npix,
                         uint32_t& mean, uint32_t& mx) {
    uint64_t sum = 0;
    uint32_t m = 0, cnt = 0;
    const size_t step = 1009;
    if (raw.empty() || npix == 0) { mean = 0; mx = 0; return; }
    if (type == SVB_IMG_RAW8) {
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

struct FrameRingSample {
    int type = SVB_IMG_RAW8;
    int W = 0, H = 0;
    std::vector<uint8_t> data;
};

static uint32_t read_pixel_raw(const FrameRingSample& f, int sx, int sy) {
    if (sx < 0 || sx >= f.W || sy < 0 || sy >= f.H || f.data.empty()) return 0;
    size_t idx = (size_t)sy * f.W + sx;
    if (f.type == SVB_IMG_RAW8) {
        if (f.data.size() <= idx) return 0;
        return f.data[idx];
    } else {
        if (f.data.size() < (idx + 1) * 2) return 0;
        const uint16_t* p = (const uint16_t*)f.data.data();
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

    SDL_RenderSetClipRect(ren, &hatch_clip);
    SDL_SetRenderDrawBlendMode(ren, SDL_BLENDMODE_BLEND);

    SDL_SetRenderDrawColor(ren, 28, 34, 44, 55);
    SDL_Rect top_band{ full_rect.x, full_rect.y, full_rect.w, std::max(0, roi_rect.y - full_rect.y) };
    SDL_Rect bot_band{ full_rect.x, roi_rect.y + roi_rect.h, full_rect.w,
                       std::max(0, (full_rect.y + full_rect.h) - (roi_rect.y + roi_rect.h)) };
    SDL_Rect left_band{ full_rect.x, roi_rect.y, std::max(0, roi_rect.x - full_rect.x), roi_rect.h };
    SDL_Rect right_band{ roi_rect.x + roi_rect.w, roi_rect.y,
                         std::max(0, (full_rect.x + full_rect.w) - (roi_rect.x + roi_rect.w)), roi_rect.h };
    if (top_band.h > 0)   SDL_RenderFillRect(ren, &top_band);
    if (bot_band.h > 0)   SDL_RenderFillRect(ren, &bot_band);
    if (left_band.w > 0)  SDL_RenderFillRect(ren, &left_band);
    if (right_band.w > 0) SDL_RenderFillRect(ren, &right_band);

    SDL_SetRenderDrawColor(ren, 90, 110, 135, 36);
    const int step = 14;
    const int fx0 = full_rect.x;
    const int fy0 = full_rect.y;
    const int fx1 = full_rect.x + full_rect.w;
    const int fy1 = full_rect.y + full_rect.h;
    const int span = full_rect.w + full_rect.h;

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

        int sx0 = (int)std::llround(x0);
        int sy0 = (int)std::llround(y0);
        int sx1 = (int)std::llround(x1);
        int sy1 = (int)std::llround(y1);

        int cx = (sx0 + sx1) / 2;
        int cy = (sy0 + sy1) / 2;
        if (cx >= roi_rect.x && cx < roi_rect.x + roi_rect.w &&
            cy >= roi_rect.y && cy < roi_rect.y + roi_rect.h) {
            continue;
        }
        SDL_RenderDrawLine(ren, sx0, sy0, sx1, sy1);
    }

    SDL_SetRenderDrawColor(ren, 72, 92, 118, 170);
    SDL_Rect full_outer{ full_rect.x - 1, full_rect.y - 1, full_rect.w + 2, full_rect.h + 2 };
    SDL_RenderSetClipRect(ren, &clip_rect);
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
    SDL_SetRenderDrawColor(ren, 8, 12, 18, 212);
    SDL_RenderFillRect(ren, &clip_rect);

    const SDL_Color soft_blue{115, 175, 225, 255};
    const SDL_Color accent_blue{140, 200, 245, 255};

    int x = clip_rect.x + 36;
    int y = clip_rect.y + 32;
    const int lh = FONT10X16_H + 5;

    draw_text(ren, x, y, "FastCatch " FASTCATCH_VERSION " - Help", accent_blue, 1);
    y += lh + 8;

    const char* lines[] = {
        "Live View & Navigation:",
        "  Wheel          Zoom full frame (max 4x, ROI 8x)",
        "  Left Drag      Pan full-frame view",
        "  R              Reset pan (zoom stays unchanged)",
        "  Crosshair      Toggle center reticle (+ sensor center in ROI)",
        "  L / S / A      Linear / Stretch / AutoSTF preview",
        "",
        "ROI Controls (zoom & pan never change):",
        "  Right Drag     Select new ROI (replaces old ROI)",
        "  Double Click   Reset to full sensor frame",
        "  Ctrl+LMB Drag  Temp full frame, shift ROI,",
        "                 release LMB or Ctrl to apply",
        "  Esc (drag)     Cancel ROI shift and restore ROI",
        "",
        "Camera & Recording:",
        "  Exposure / Gain  Range buttons, slider, text box",
        "  Up / Down        Adjust Gain (Shift: +-50)",
        "  Left / Right     Step Exposure by current unit",
        "  RAW Hi / Lo      Switch bit depth",
        "  FITS/FIT.FZ/SER  Format and fpack q (Loss/q16/q8/q4)",
        "  Prefix           Optional filename prefix (e.g. part1)",
        "  Start / Stop     Async recording with queue monitor",
        "",
        "Keys & Config:",
        "  H / Help btn     Toggle this help overlay",
        "  Q / Esc / X      Save config and exit",
    };

    for (const char* ln : lines) {
        if (y + FONT10X16_H > clip_rect.y + clip_rect.h - 36) break;
        draw_text(ren, x, y, ln, soft_blue, 1);
        y += lh;
    }

    std::string cfg_line = "Config: " + cfg_name;
    draw_text(ren, x, clip_rect.y + clip_rect.h - 30, cfg_line.c_str(), soft_blue, 1);

    SDL_RenderSetClipRect(ren, nullptr);
}

// ============================================================================
// UI widgets for 10x16 font
// ============================================================================

struct TextBox {
    SDL_Rect rect{0, 0, 100, 24};
    std::string text;
    bool active = false;

    void draw(SDL_Renderer* ren) const {
        SDL_SetRenderDrawColor(ren, active ? 32 : 24, active ? 52 : 28, active ? 78 : 34, 255);
        SDL_RenderFillRect(ren, &rect);
        SDL_SetRenderDrawColor(ren, active ? 90 : 75, active ? 170 : 85, active ? 255 : 100, 255);
        SDL_RenderDrawRect(ren, &rect);
        int max_chars = std::max(1, (rect.w - 10) / (FONT10X16_W + 1));
        std::string shown = (int)text.size() > max_chars ? text.substr(text.size() - max_chars) : text;
        int ty = rect.y + std::max(1, (rect.h - FONT10X16_H) / 2);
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

    void draw(SDL_Renderer* ren) const {
        int cy = track.y + track.h / 2;
        SDL_Rect bar{track.x, cy - 3, track.w, 6};
        SDL_SetRenderDrawColor(ren, 55, 62, 72, 255);
        SDL_RenderFillRect(ren, &bar);

        double t = to_norm(val);
        int kx = track.x + (int)std::round(t * track.w);
        SDL_Rect fill{track.x, cy - 3, std::max(0, kx - track.x), 6};
        SDL_SetRenderDrawColor(ren, 65, 145, 235, 255);
        SDL_RenderFillRect(ren, &fill);

        SDL_Rect knob{kx - 6, track.y + 3, 12, track.h - 6};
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
                        bool enabled = true) {
    SDL_Color bg = !enabled ? SDL_Color{24, 27, 32, 255} : (active_state ? accent : idle);
    SDL_Color bd = !enabled ? SDL_Color{45, 50, 58, 255} : (active_state ? SDL_Color{130, 195, 255, 255} : border_idle);
    SDL_Color fg = enabled ? SDL_Color{245, 248, 252, 255} : SDL_Color{105, 114, 126, 255};
    SDL_SetRenderDrawColor(ren, bg.r, bg.g, bg.b, bg.a);
    SDL_RenderFillRect(ren, &r);
    SDL_SetRenderDrawColor(ren, bd.r, bd.g, bd.b, bd.a);
    SDL_RenderDrawRect(ren, &r);
    int text_w = (int)std::strlen(label) * (FONT10X16_W + 1);
    int tx = r.x + std::max(4, (r.w - text_w) / 2);
    int ty = r.y + std::max(1, (r.h - FONT10X16_H) / 2);
    draw_text(ren, tx, ty, label, fg, 1);
}

static void draw_exit_button(SDL_Renderer* ren, const SDL_Rect& r, bool hover = false) {
    SDL_Rect top_half{r.x + 3, r.y + 3, r.w - 6, r.h / 2 - 2};
    SDL_Rect bot_half{r.x + 3, r.y + r.h / 2, r.w - 6, r.h - r.h / 2 - 3};
    SDL_SetRenderDrawColor(ren, hover ? 150 : 122, hover ? 34 : 24, hover ? 52 : 38, 255);
    SDL_RenderFillRect(ren, &top_half);
    SDL_SetRenderDrawColor(ren, hover ? 115 : 88, hover ? 22 : 16, hover ? 36 : 26, 255);
    SDL_RenderFillRect(ren, &bot_half);

    SDL_SetRenderDrawColor(ren, hover ? 245 : 205, hover ? 120 : 88, hover ? 140 : 108, 255);
    SDL_RenderDrawRect(ren, &r);
    SDL_Rect inner{r.x + 3, r.y + 3, r.w - 6, r.h - 6};
    SDL_SetRenderDrawColor(ren, hover ? 190 : 145, hover ? 65 : 48, hover ? 85 : 64, 255);
    SDL_RenderDrawRect(ren, &inner);

    const int pad = std::max(10, r.w / 4);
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
// Camera selection at startup
// ============================================================================

static int select_camera_index(const std::vector<CameraDescriptor>& cams) {
    if (cams.size() <= 1) return cams.empty() ? -1 : cams[0].index;

    std::fprintf(stdout, "Found multiple cameras (%zu):\n", cams.size());
    for (size_t i = 0; i < cams.size(); ++i) {
        std::fprintf(stdout, "  [%zu] %s - %s (SN: %s)\n",
                     i, cams[i].backend_name.c_str(),
                     cams[i].model_name.c_str(), cams[i].serial_number.c_str());
    }
    std::fprintf(stdout, "Select camera index [0..%zu] (default 0): ", cams.size() - 1);
    std::fflush(stdout);

    std::string line;
    if (!std::getline(std::cin, line) || line.empty()) {
        return cams[0].index;
    }
    try {
        size_t sel = std::stoul(line);
        if (sel < cams.size()) return cams[sel].index;
    } catch (...) {}
    std::fprintf(stderr, "Invalid selection, using camera [0].\n");
    return cams[0].index;
}

// ============================================================================
// main
// ============================================================================

int main() {
    std::unique_ptr<ICameraBackend> cam = create_svbony_backend();
    std::vector<CameraDescriptor> cams;

    for (int i = 0; i < 20; ++i) {
        cams = cam->enumerate();
        if (!cams.empty()) break;
        if (i == 0) std::fprintf(stderr, "No camera found, waiting up to 10s...\n");
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    if (cams.empty()) {
        std::fprintf(stderr, "No camera found. Check USB / udev rules.\n");
        return 1;
    }

    int chosen_idx = select_camera_index(cams);
    if (chosen_idx < 0) return 1;

    CameraDeviceInfo dev{};
    bool opened = false;
    for (int attempt = 0; attempt < 5; ++attempt) {
        if (cam->open_camera(chosen_idx, dev)) {
            opened = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    if (!opened) {
        std::fprintf(stderr, "Failed to open camera at index %d\n", chosen_idx);
        return 1;
    }

    const int MAX_W = dev.width;
    const int MAX_H = dev.height;
    fs::path cfg_path = make_camera_cfg_path(dev.model_name, dev.serial_number);
    CameraConfig cfg = load_camera_config(cfg_path);

    RoiRect init_roi{};
    if (cfg.loaded && cfg.roi_active) {
        init_roi = normalize_roi(cfg.roi_x, cfg.roi_y,
                                 cfg.roi_x + cfg.roi_w, cfg.roi_y + cfg.roi_h,
                                 MAX_W, MAX_H, dev.roi_step_x, dev.roi_step_w, dev.roi_step_h);
    }

    int cur_w = init_roi.active ? init_roi.w : MAX_W;
    int cur_h = init_roi.active ? init_roi.h : MAX_H;

    std::fprintf(stdout, "FastCatch %s | Camera: %s (SN %s), sensor %dx%d, type: %s (%s), config: %s%s\n",
                 FASTCATCH_VERSION, dev.model_name.c_str(), dev.serial_number.c_str(), MAX_W, MAX_H,
                 dev.is_color ? "COLOR" : "MONO",
                 dev.is_color ? bayer_pattern_str(dev.bayer) : "N/A",
                 cfg_path.c_str(), cfg.loaded ? " (loaded)" : " (defaults)");

    Shared S;
    S.frame.resize((size_t)MAX_W * MAX_H * 2);
    long init_gain = clampl(cfg.loaded ? cfg.gain : (dev.gain_caps.def ? dev.gain_caps.def : 100), dev.gain_caps);
    long init_exp  = clampl(cfg.loaded ? cfg.exposure_us : 30000, dev.exp_caps);
    int init_type  = (cfg.loaded && (cfg.want_type == dev.high_raw_type ||
                                     cfg.want_type == dev.low_raw_type ||
                                     cfg.want_type == dev.default_raw_type))
                         ? cfg.want_type : dev.default_raw_type;

    S.gain.store(init_gain);
    S.exposure_us.store(init_exp);
    S.want_type.store(init_type);
    S.frame_type = init_type;
    S.frame_w = cur_w;
    S.frame_h = cur_h;
    S.frame_roi = init_roi;
    S.active_roi = init_roi;
    S.roi_ver.store(1);
    S.rec_format.store(std::clamp(cfg.rec_format, (int)REC_FITS, (int)REC_SER));
    S.fpack_q.store(cfg.fpack_q);
    S.stop_mode.store(std::clamp(cfg.stop_mode, (int)STOP_FRAMES, (int)STOP_SECONDS));
    S.target_frames.store(cfg.target_frames);
    S.target_seconds.store(cfg.target_seconds);
    S.out_dir = cfg.out_dir;
    S.file_prefix = cfg.file_prefix;
    S.focal_mm = cfg.focal_mm;
    S.pixel_size_um = cfg.pixel_size_um;
    S.writer_queue_cap.store(compute_queue_capacity((size_t)cur_w * cur_h * type_bytes_per_pixel(init_type)));
    S.free_space_gb.store(query_free_space_gb(S.out_dir));

    std::thread writer_thr(writer_loop, std::ref(S));
    std::thread cap(capture_loop, cam.get(), std::cref(dev), std::ref(S));

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        std::fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
        S.quit.store(true);
        cap.join();
        { std::lock_guard<std::mutex> lk(S.wq_m); S.writer_stop = true; S.wq_cv.notify_all(); }
        writer_thr.join();
        cam->close_camera();
        return 1;
    }

    int tex_w = std::max(1, cur_w / 2);
    int tex_h = std::max(1, cur_h / 2);
    const int PANEL_W = 320;
    SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "linear");
    SDL_Window* win = SDL_CreateWindow("FastCatch " FASTCATCH_VERSION, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                       1280 + PANEL_W, 800, SDL_WINDOW_RESIZABLE);
    SDL_Renderer* ren = win ? SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED) : nullptr;
    if (!ren && win) ren = SDL_CreateRenderer(win, -1, 0);
    SDL_Texture* tex = ren ? SDL_CreateTexture(ren, SDL_PIXELFORMAT_RGB24, SDL_TEXTUREACCESS_STREAMING, tex_w, tex_h) : nullptr;
    if (!win || !ren || !tex) {
        std::fprintf(stderr, "SDL init window/renderer/texture failed: %s\n", SDL_GetError());
        S.quit.store(true);
        cap.join();
        { std::lock_guard<std::mutex> lk(S.wq_m); S.writer_stop = true; S.wq_cv.notify_all(); }
        writer_thr.join();
        cam->close_camera();
        if (tex) SDL_DestroyTexture(tex);
        if (ren) SDL_DestroyRenderer(ren);
        if (win) SDL_DestroyWindow(win);
        SDL_Quit();
        return 1;
    }

    auto recreate_texture = [&](int fw, int fh) {
        int nw = std::max(1, fw / 2);
        int nh = std::max(1, fh / 2);
        if (nw == tex_w && nh == tex_h && tex) return;
        if (tex) SDL_DestroyTexture(tex);
        tex_w = nw;
        tex_h = nh;
        tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_RGB24, SDL_TEXTUREACCESS_STREAMING, tex_w, tex_h);
    };

    int rx, ry, bx, by;
    bayer_offsets(dev.bayer, rx, ry, bx, by);

    std::vector<uint8_t> disp((size_t)MAX_W * MAX_H * 2);
    std::deque<FrameRingSample> recent_frames;
    const size_t AVG_FRAMES_N = 10;

    uint64_t last_seq = 0, last_cap = 0;
    int disp_type = init_type;
    RoiRect disp_roi = init_roi;
    bool have_frame = false;
    auto t_title = std::chrono::steady_clock::now();
    uint64_t shown = 0, last_shown = 0;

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
    bool show_help = false;
    PreviewMode preview_mode = (PreviewMode)std::clamp(cfg.preview_mode, 0, (int)PREV_COUNT - 1);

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
    TextBox tb_exp{ {0, 0, 105, 24}, std::to_string(exp_us_to_range_units(init_exp, cur_exp_range, dev.exp_caps)), false };

    Slider sl_gain{ {0, 0, 185, 24}, (double)dev.gain_caps.min,
                    (double)std::max<long>(dev.gain_caps.min + 1, dev.gain_caps.max),
                    (double)init_gain, false, false };
    TextBox tb_gain{ {0, 0, 105, 24}, std::to_string(init_gain), false };

    TextBox tb_dir{ {0, 0, 276, 22}, S.out_dir, false };
    TextBox tb_prefix{ {0, 0, 276, 22}, S.file_prefix, false };
    char focal_init[32], pixel_init[32], limit_init[32];
    std::snprintf(focal_init, sizeof(focal_init), "%.1f", S.focal_mm);
    std::snprintf(pixel_init, sizeof(pixel_init), "%.2f", S.pixel_size_um);
    if (S.stop_mode.load() == STOP_FRAMES) {
        std::snprintf(limit_init, sizeof(limit_init), "%ld", S.target_frames.load());
    } else {
        std::snprintf(limit_init, sizeof(limit_init), "%.1f", S.target_seconds.load());
    }
    TextBox tb_focal{ {0, 0, 134, 22}, focal_init, false };
    TextBox tb_pixel{ {0, 0, 134, 22}, pixel_init, false };
    TextBox tb_limit{ {0, 0, 114, 24}, limit_init, false };

    SDL_Rect btn_exp_range[EXP_RANGE_COUNT]{};
    SDL_Rect btn_hi{}, btn_lo{};
    SDL_Rect rec_box{};
    SDL_Rect btn_fits{}, btn_fz{}, btn_ser{};
    SDL_Rect btn_q_loss{}, btn_q_16{}, btn_q_8{}, btn_q_4{};
    SDL_Rect btn_stop_frames{}, btn_stop_sec{};
    SDL_Rect btn_start{}, btn_stop{};
    SDL_Rect btn_crosshair{};
    SDL_Rect btn_prev_l{}, btn_prev_s{}, btn_prev_a{};
    int prev_label_x = 0;
    int prev_label_y = 0;
    SDL_Rect btn_help{};
    SDL_Rect btn_exit{};

    auto save_current_config = [&]() {
        CameraConfig out_cfg;
        out_cfg.gain = S.gain.load();
        out_cfg.exposure_us = S.exposure_us.load();
        out_cfg.want_type = S.want_type.load();
        out_cfg.rec_format = S.rec_format.load();
        out_cfg.fpack_q = S.fpack_q.load();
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
        }
        out_cfg.show_crosshair = show_crosshair;
        out_cfg.preview_mode = (int)preview_mode;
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

    auto apply_roi = [&](const RoiRect& next_roi, bool persist = true) {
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
        recent_frames.clear();
        S.roi_ver.fetch_add(1);
        if (persist) save_current_config();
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
        long q = ((raw_us + step / 2) / step) * step;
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
        v = clampl(v, dev.gain_caps);
        S.gain.store(v);
        sl_gain.val = (double)v;
        if (!tb_gain.active) tb_gain.text = std::to_string(v);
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
            tb.text = std::to_string(S.gain.load());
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
        if (tb_dir.active)    { tb_dir.active = false; commit_textbox(tb_dir); }
        if (tb_prefix.active) { tb_prefix.active = false; commit_textbox(tb_prefix); }
        if (tb_focal.active)  { tb_focal.active = false; commit_textbox(tb_focal); }
        if (tb_pixel.active)  { tb_pixel.active = false; commit_textbox(tb_pixel); }
        if (tb_limit.active)  { tb_limit.active = false; commit_textbox(tb_limit); }
        SDL_StopTextInput();
    };

    auto focus_textbox = [&](TextBox& tb) {
        clear_focus();
        tb.active = true;
        SDL_StartTextInput();
    };

    auto any_textbox_active = [&]() {
        return tb_exp.active || tb_gain.active || tb_dir.active || tb_prefix.active ||
               tb_focal.active || tb_pixel.active || tb_limit.active;
    };

    auto layout_panel = [&](int win_w, int win_h) {
        int px = win_w - PANEL_W + 12;
        int y = 26;

        const int sq = 26;
        const int sq_gap = 4;
        const int prev_block_w = sq * 3 + sq_gap * 2;
        const int top_gap = 8;
        int avail_ch_w = std::max(80, 296 - prev_block_w - top_gap);
        int ch_w = std::max(72, (avail_ch_w * 5) / 6);
        btn_crosshair = { px, y, ch_w, sq };
        prev_label_y = 8;
        int prev_y = y;
        btn_prev_l = { px + 296 - prev_block_w,                    prev_y, sq, sq };
        btn_prev_s = { px + 296 - prev_block_w + sq + sq_gap,        prev_y, sq, sq };
        btn_prev_a = { px + 296 - prev_block_w + (sq + sq_gap) * 2,  prev_y, sq, sq };
        const char* prev_lbl = "Preview type";
        int prev_lbl_w = (int)std::strlen(prev_lbl) * (FONT10X16_W + 1);
        prev_label_x = std::max(px + 2, btn_prev_a.x + sq - prev_lbl_w);
        y += 42;

        y += 18;
        const int gap = 4;
        const int w3 = (296 - gap * 2) / 3;
        btn_exp_range[0] = { px,                  y, w3, 22 };
        btn_exp_range[1] = { px + w3 + gap,       y, w3, 22 };
        btn_exp_range[2] = { px + (w3 + gap) * 2, y, 296 - (w3 + gap) * 2, 22 };
        y += 25;
        const int w2 = (296 - gap) / 2;
        btn_exp_range[3] = { px,            y, w2, 22 };
        btn_exp_range[4] = { px + w2 + gap, y, 296 - (w2 + gap), 22 };
        y += 25;

        sl_exp.track = { px,       y, 185, 22 };
        tb_exp.rect  = { px + 191, y, 105, 22 };
        y += 30;

        y += 18;
        sl_gain.track = { px,       y, 185, 22 };
        tb_gain.rect  = { px + 191, y, 105, 22 };
        y += 32;

        y += 18;
        btn_hi = { px,       y, 144, 26 };
        btn_lo = { px + 152, y, 144, 26 };
        y += 36;

        int box_x = px;
        int box_w = 296;
        int box_top = y;
        int iy = box_top + 36;

        btn_fits = { box_x + 10,  iy, 88, 25 };
        btn_fz   = { box_x + 104, iy, 88, 25 };
        btn_ser  = { box_x + 198, iy, 88, 25 };
        iy += 30;

        const int q_gap = 4;
        const int q_w = (276 - q_gap * 3) / 4;
        btn_q_loss = { box_x + 10,                     iy, q_w, 22 };
        btn_q_16   = { box_x + 10 + (q_w + q_gap),     iy, q_w, 22 };
        btn_q_8    = { box_x + 10 + (q_w + q_gap) * 2, iy, q_w, 22 };
        btn_q_4    = { box_x + 10 + (q_w + q_gap) * 3, iy, 276 - (q_w + q_gap) * 3, 22 };
        iy += 40;

        tb_dir.rect = { box_x + 10, iy, box_w - 20, 22 };
        iy += 42;

        tb_prefix.rect = { box_x + 10, iy, box_w - 20, 22 };
        iy += 42;

        tb_focal.rect = { box_x + 10,        iy, 134, 22 };
        tb_pixel.rect = { box_x + 152,       iy, 134, 22 };
        iy += 44;

        btn_stop_frames = { box_x + 10,  iy, 72,  24 };
        btn_stop_sec    = { box_x + 86,  iy, 68,  24 };
        tb_limit.rect   = { box_x + 160, iy, 126, 24 };
        iy += 32;

        btn_start = { box_x + 10,  iy, 134, 29 };
        btn_stop  = { box_x + 152, iy, 134, 29 };
        iy += 37;

        rec_box = { box_x, box_top, box_w, iy - box_top };

        const int exit_sz = 52;
        int exit_y = std::max(rec_box.y + rec_box.h + 106, win_h - exit_sz - 24);
        btn_exit = { win_w - PANEL_W / 2 - exit_sz / 2, exit_y, exit_sz, exit_sz };

        const int help_h = 28;
        int info_end_y = rec_box.y + rec_box.h + 66;
        int help_y = std::max(info_end_y, (info_end_y + btn_exit.y - help_h) / 2);
        btn_help = { px, help_y, 296, help_h };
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
        apply_roi(final_roi, true);
    };

    auto cancel_roi_shift = [&]() {
        shifting_roi = false;
        apply_roi(roi_drag_start, true);
    };

    char hi_label[32], lo_label[32];
    std::snprintf(hi_label, sizeof(hi_label), "%s (Hi)", type_name(dev.high_raw_type));
    std::snprintf(lo_label, sizeof(lo_label), "%s (Lo)", type_name(dev.low_raw_type));

    bool run = true;
    while (run) {
        int win_w = 1280 + PANEL_W, win_h = 800;
        SDL_GetWindowSize(win, &win_w, &win_h);
        int view_w = std::max(200, win_w - PANEL_W);
        int view_h = std::max(200, win_h);
        layout_panel(win_w, win_h);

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
                             : tb_dir.active    ? &tb_dir
                             : tb_prefix.active ? &tb_prefix
                             : tb_focal.active  ? &tb_focal
                             : tb_pixel.active  ? &tb_pixel
                                                : &tb_limit;
                for (const char* p = e.text.text; *p; ++p) {
                    unsigned char ch = (unsigned char)*p;
                    if (act == &tb_exp || act == &tb_gain) {
                        if (std::isdigit(ch)) act->text.push_back((char)ch);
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
                    if (point_in(mx, my, btn_prev_l)) {
                        preview_mode = PREV_LINEAR;
                        save_current_config();
                        continue;
                    }
                    if (point_in(mx, my, btn_prev_s)) {
                        preview_mode = PREV_STRETCH;
                        save_current_config();
                        continue;
                    }
                    if (point_in(mx, my, btn_prev_a)) {
                        preview_mode = PREV_AUTO_STF;
                        save_current_config();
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

                    bool is_fz = (S.rec_format.load() == REC_FIT_FZ);

                    if (point_in(mx, my, sl_exp.track)) {
                        sl_exp.dragging = true;
                        sl_exp.set_from_mouse_x(mx);
                        apply_exposure(quantize_to_range((long)std::llround(sl_exp.val), cur_exp_range), false);
                    } else if (point_in(mx, my, sl_gain.track)) {
                        sl_gain.dragging = true;
                        sl_gain.set_from_mouse_x(mx);
                        apply_gain((long)std::llround(sl_gain.val));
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
                    } else if (is_fz && point_in(mx, my, btn_q_loss)) {
                        S.fpack_q.store(0);
                    } else if (is_fz && point_in(mx, my, btn_q_16)) {
                        S.fpack_q.store(16);
                    } else if (is_fz && point_in(mx, my, btn_q_8)) {
                        S.fpack_q.store(8);
                    } else if (is_fz && point_in(mx, my, btn_q_4)) {
                        S.fpack_q.store(4);
                    } else if (point_in(mx, my, btn_stop_frames)) {
                        S.stop_mode.store(STOP_FRAMES);
                        tb_limit.text = std::to_string(S.target_frames.load());
                    } else if (point_in(mx, my, btn_stop_sec)) {
                        S.stop_mode.store(STOP_SECONDS);
                        char buf_s[32];
                        std::snprintf(buf_s, sizeof(buf_s), "%.1f", S.target_seconds.load());
                        tb_limit.text = buf_s;
                    } else if (point_in(mx, my, btn_start)) {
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
                        save_current_config();
                        S.rec_stop_req.store(false);
                        S.rec_saved.store(0);
                        S.rec_dropped.store(0);
                        S.rec_est_dropped.store(0);
                        S.rec_elapsed_s.store(0.0);
                        S.rec_gen.fetch_add(1);
                        S.rec_active.store(true);
                    } else if (point_in(mx, my, btn_stop)) {
                        S.rec_stop_req.store(true);
                        save_current_config();
                    } else if (mx < view_w) {
                        if (show_help) {
                            show_help = false;
                            continue;
                        }
                        if (e.button.clicks >= 2) {
                            selecting_roi = false;
                            shifting_roi = false;
                            panning = false;
                            apply_roi(RoiRect{0, 0, MAX_W, MAX_H, false}, true);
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
                                apply_roi(RoiRect{0, 0, MAX_W, MAX_H, false}, false);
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
                            apply_roi(next_roi, true);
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
                                 : tb_dir.active    ? &tb_dir
                                 : tb_prefix.active ? &tb_prefix
                                 : tb_focal.active  ? &tb_focal
                                 : tb_pixel.active  ? &tb_pixel
                                                    : &tb_limit;
                    if (e.key.keysym.sym == SDLK_RETURN || e.key.keysym.sym == SDLK_KP_ENTER) clear_focus();
                    else if (e.key.keysym.sym == SDLK_ESCAPE) {
                        act->active = false; SDL_StopTextInput();
                        if (act == &tb_exp) refresh_exp_textbox(S.exposure_us.load());
                        if (act == &tb_gain) tb_gain.text = std::to_string(S.gain.load());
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
                        case SDLK_RIGHT: apply_exposure(S.exposure_us.load() + EXP_RANGES[(int)cur_exp_range].unit_us, false); break;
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
                FrameRingSample smp; smp.type = disp_type; smp.W = cur_w; smp.H = cur_h;
                smp.data.assign(disp.begin(), disp.begin() + (ptrdiff_t)sz);
                recent_frames.push_back(std::move(smp));
                while (recent_frames.size() > AVG_FRAMES_N) recent_frames.pop_front();

                void* pixels = nullptr; int pitch = 0;
                if (SDL_LockTexture(tex, nullptr, &pixels, &pitch) == 0 && pixels) {
                    if (disp_type == SVB_IMG_RAW8) {
                        RawStretchParams sp = (preview_mode == PREV_LINEAR)
                            ? RawStretchParams{}
                            : compute_raw_stretch_params<uint8_t>(disp.data(), cur_w, cur_h, 8, preview_mode);
                        process_half_frame<uint8_t>(disp.data(), cur_w, cur_h, 0, rx, ry, bx, by,
                                                  dev.is_color, preview_mode, sp, (uint8_t*)pixels, pitch);
                    } else {
                        int bits = type_bits(disp_type);
                        int shift = std::max(0, bits - 8);
                        const uint16_t* src16 = (const uint16_t*)disp.data();
                        RawStretchParams sp = (preview_mode == PREV_LINEAR)
                            ? RawStretchParams{}
                            : compute_raw_stretch_params<uint16_t>(src16, cur_w, cur_h, bits, preview_mode);
                        process_half_frame<uint16_t>(src16, cur_w, cur_h, shift, rx, ry, bx, by,
                                                   dev.is_color, preview_mode, sp, (uint8_t*)pixels, pitch);
                    }
                    SDL_UnlockTexture(tex);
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

        SDL_Rect dst_rect = full_rect;
        if (shifting_roi) {
            if (tex) SDL_RenderCopy(ren, tex, nullptr, &full_rect);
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
            if (tex) {
                if (disp_roi.active && disp_roi.w == active_roi_snap.w && disp_roi.h == active_roi_snap.h) {
                    SDL_RenderCopy(ren, tex, nullptr, &roi_scr);
                } else {
                    SDL_Rect src_sub{
                        (int)std::llround(((double)active_roi_snap.x / MAX_W) * tex_w),
                        (int)std::llround(((double)active_roi_snap.y / MAX_H) * tex_h),
                        std::max(1, (int)std::llround(((double)active_roi_snap.w / MAX_W) * tex_w)),
                        std::max(1, (int)std::llround(((double)active_roi_snap.h / MAX_H) * tex_h))
                    };
                    SDL_RenderCopy(ren, tex, &src_sub, &roi_scr);
                }
            }
            draw_full_sensor_hatch_overlay(ren, full_rect, roi_scr, MAX_W, MAX_H, clip);
            draw_frame_border_and_dims(ren, roi_scr, active_roi_snap.w, active_roi_snap.h, clip);
            if (show_crosshair) {
                draw_center_crosshair(ren, roi_scr, clip);
                draw_sensor_center_crosshair(ren, full_rect, clip);
            }
            dst_rect = roi_scr;
        } else {
            if (tex) SDL_RenderCopy(ren, tex, nullptr, &full_rect);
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

        SDL_Rect panel_rect{view_w, 0, PANEL_W, win_h};
        SDL_SetRenderDrawColor(ren, 22, 26, 32, 255);
        SDL_RenderFillRect(ren, &panel_rect);
        SDL_SetRenderDrawColor(ren, 48, 55, 66, 255);
        SDL_RenderDrawLine(ren, view_w, 0, view_w, win_h);

        int px = view_w + 12;

        draw_button(ren, btn_crosshair, "Crosshair", show_crosshair, {175, 135, 20, 255});
        draw_text(ren, prev_label_x, prev_label_y, "Preview type", {190, 205, 220, 255});
        draw_button(ren, btn_prev_l, "L", preview_mode == PREV_LINEAR,   {65, 115, 185, 255});
        draw_button(ren, btn_prev_s, "S", preview_mode == PREV_STRETCH,  {135, 95, 195, 255});
        draw_button(ren, btn_prev_a, "A", preview_mode == PREV_AUTO_STF, {55, 145, 110, 255});

        char exp_hdr[48];
        std::snprintf(exp_hdr, sizeof(exp_hdr), "Exposure (%s):", EXP_RANGES[(int)cur_exp_range].unit_suffix);
        draw_text(ren, px, btn_exp_range[0].y - 17, exp_hdr);
        for (int i = 0; i < EXP_RANGE_COUNT; ++i) {
            draw_button(ren, btn_exp_range[i], EXP_RANGES[i].btn_label, (int)cur_exp_range == i, {50, 130, 220, 255});
        }
        sl_exp.draw(ren); tb_exp.draw(ren);

        draw_text(ren, px, sl_gain.track.y - 17, "Gain:");
        sl_gain.draw(ren); tb_gain.draw(ren);

        draw_text(ren, px, btn_hi.y - 17, "RAW Bit Depth:");
        int wt_now = S.want_type.load();
        draw_button(ren, btn_hi, hi_label, wt_now == dev.high_raw_type);
        draw_button(ren, btn_lo, lo_label, wt_now == dev.low_raw_type);

        SDL_SetRenderDrawColor(ren, 27, 32, 40, 255);
        SDL_RenderFillRect(ren, &rec_box);
        SDL_SetRenderDrawColor(ren, 74, 88, 108, 255);
        SDL_RenderDrawRect(ren, &rec_box);
        draw_text(ren, rec_box.x + 10, rec_box.y + 6, "Recording", {185, 210, 235, 255});

        draw_text(ren, btn_fits.x, btn_fits.y - 17, "Format:");
        int fmt_now = S.rec_format.load();
        bool is_fz_now = (fmt_now == REC_FIT_FZ);
        draw_button(ren, btn_fits, "FITS",   fmt_now == REC_FITS);
        draw_button(ren, btn_fz,   "FIT.FZ", fmt_now == REC_FIT_FZ);
        draw_button(ren, btn_ser,  "SER",    fmt_now == REC_SER);

        int fq_now = S.fpack_q.load();
        draw_button(ren, btn_q_loss, "Loss", fq_now == 0,  {45, 95, 155, 255}, {36, 42, 50, 255}, {85, 95, 110, 255}, is_fz_now);
        draw_button(ren, btn_q_16,   "q16",  fq_now == 16, {45, 95, 155, 255}, {36, 42, 50, 255}, {85, 95, 110, 255}, is_fz_now);
        draw_button(ren, btn_q_8,    "q8",   fq_now == 8,  {45, 95, 155, 255}, {36, 42, 50, 255}, {85, 95, 110, 255}, is_fz_now);
        draw_button(ren, btn_q_4,    "q4",   fq_now == 4,  {45, 95, 155, 255}, {36, 42, 50, 255}, {85, 95, 110, 255}, is_fz_now);

        draw_text(ren, tb_dir.rect.x, tb_dir.rect.y - 17, "Save Dir:");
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
        int free_x = tb_dir.rect.x + tb_dir.rect.w - (int)std::strlen(free_lbl) * (FONT10X16_W + 1);
        draw_text(ren, free_x, tb_dir.rect.y - 17, free_lbl, free_col);
        tb_dir.draw(ren);

        draw_text(ren, tb_prefix.rect.x, tb_prefix.rect.y - 17, "Prefix:");
        tb_prefix.draw(ren);

        draw_text(ren, tb_focal.rect.x, tb_focal.rect.y - 17, "Focal (mm):");
        draw_text(ren, tb_pixel.rect.x, tb_pixel.rect.y - 17, "Pixel (um):");
        tb_focal.draw(ren); tb_pixel.draw(ren);

        draw_text(ren, btn_stop_frames.x, btn_stop_frames.y - 17, "Stop By:");
        int sm_now = S.stop_mode.load();
        draw_button(ren, btn_stop_frames, "Frames", sm_now == STOP_FRAMES);
        draw_button(ren, btn_stop_sec,    "Sec",    sm_now == STOP_SECONDS);
        tb_limit.draw(ren);

        bool rec_on = S.rec_active.load();
        draw_button(ren, btn_start, "Start Rec", rec_on, {35, 135, 70, 255});
        draw_button(ren, btn_stop,  "Stop Rec",  false,  {155, 45, 45, 255});

        int info_y = rec_box.y + rec_box.h + 12;
        long dropped = S.rec_dropped.load();
        char rec_line[96];
        std::snprintf(rec_line, sizeof(rec_line), "%s S:%ld D:%ld Q:%zu/%zu",
                      rec_on ? "REC" : "IDLE", S.rec_saved.load(), dropped,
                      S.writer_queue_len.load(), S.writer_queue_cap.load());
        draw_text(ren, px, info_y, rec_line,
                  dropped > 0 ? SDL_Color{245, 110, 110, 255}
                              : (rec_on ? SDL_Color{90, 240, 130, 255} : SDL_Color{195, 205, 215, 255}));

        info_y += 19;
        char time_line[96];
        std::snprintf(time_line, sizeof(time_line), "El:%.1fs Skip:%ld Z:%.2fx",
                      S.rec_elapsed_s.load(), S.rec_est_dropped.load(), zoom);
        draw_text(ren, px, info_y, time_line);

        info_y += 22;
        std::string st;
        { std::lock_guard<std::mutex> lk(S.cfg_m); st = S.status_msg; }
        draw_text(ren, px, info_y, st.substr(0, 28).c_str(), {170, 195, 220, 255});

        draw_button(ren, btn_help, "Help", show_help, {55, 105, 155, 255});

        int cur_mx = 0, cur_my = 0;
        SDL_GetMouseState(&cur_mx, &cur_my);
        draw_exit_button(ren, btn_exit, point_in(cur_mx, cur_my, btn_exit));

        SDL_RenderPresent(ren);

        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - t_title).count();
        if (dt >= 1.0) {
            uint64_t cap_now = S.captured.load();
            uint32_t mean = 0, mx = 0;
            if (have_frame) sample_stats(disp, disp_type, (size_t)cur_w * cur_h, mean, mx);

            int m_x = 0, m_y = 0;
            SDL_GetMouseState(&m_x, &m_y);
            char px_info[64];
            if (m_x >= dst_rect.x && m_x < dst_rect.x + dst_rect.w &&
                m_y >= dst_rect.y && m_y < dst_rect.y + dst_rect.h &&
                dst_rect.w > 0 && dst_rect.h > 0 && !recent_frames.empty()) {
                double fx = ((double)(m_x - dst_rect.x) / (double)dst_rect.w) * (double)cur_w;
                double fy = ((double)(m_y - dst_rect.y) / (double)dst_rect.h) * (double)cur_h;
                int sx = std::max(0, std::min(cur_w - 1, (int)std::floor(fx)));
                int sy = std::max(0, std::min(cur_h - 1, (int)std::floor(fy)));

                uint64_t sum_v = 0; size_t cnt_v = 0;
                for (const auto& rf : recent_frames) {
                    if (rf.type == disp_type && rf.W == cur_w && rf.H == cur_h) {
                        sum_v += read_pixel_raw(rf, sx, sy); ++cnt_v;
                    }
                }
                if (cnt_v > 0) std::snprintf(px_info, sizeof(px_info), "px(%d,%d)=%.1f(avg%zu)", sx, sy, (double)sum_v / cnt_v, cnt_v);
                else           std::snprintf(px_info, sizeof(px_info), "px(%d,%d)=n/a", sx, sy);
            } else {
                std::snprintf(px_info, sizeof(px_info), "px=n/a");
            }

            long exp_now = S.exposure_us.load();
            double max_fps = (exp_now > 0) ? (1e6 / (double)exp_now) : 0.0;
            double cam_fps = (cap_now - last_cap) / dt;

            char title[420];
            std::snprintf(title, sizeof title,
                          "FastCatch %s | %s | %dx%d | gain %ld | exp %.1f ms | cam %.1f fps (max %.1f fps) | disp %.1f fps | "
                          "zoom %.2fx | mean %u max %u | %s",
                          FASTCATCH_VERSION, dev.model_name.c_str(),
                          cur_w, cur_h, S.gain.load(), exp_now / 1000.0,
                          cam_fps, max_fps, (shown - last_shown) / dt, zoom, mean, mx, px_info);
            SDL_SetWindowTitle(win, title);
            last_cap = cap_now; last_shown = shown; t_title = now;
        }
    }

    save_current_config();
    S.rec_stop_req.store(true);
    S.quit.store(true);
    cap.join();
    { std::lock_guard<std::mutex> lk(S.wq_m); S.writer_stop = true; S.wq_cv.notify_all(); }
    writer_thr.join();
    cam->close_camera();
    if (tex) SDL_DestroyTexture(tex);
    if (ren) SDL_DestroyRenderer(ren);
    if (win) SDL_DestroyWindow(win);
    SDL_Quit();
    return 0;
}