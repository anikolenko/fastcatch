#pragma once

#include <memory>
#include <string>
#include <vector>
#include <cstdint>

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

enum CameraPixelFormat {
    CAM_FMT_RAW8  = 0,
    CAM_FMT_RAW10 = 1,
    CAM_FMT_RAW12 = 2,
    CAM_FMT_RAW14 = 3,
    CAM_FMT_RAW16 = 4,
};

enum CameraBayerPattern {
    CAM_BAYER_RG = 0,
    CAM_BAYER_BG = 1,
    CAM_BAYER_GR = 2,
    CAM_BAYER_GB = 3,
};

struct CameraDeviceInfo {
    std::string backend_name;
    std::string model_name;
    std::string serial_number;
    int width = 0;
    int height = 0;
    bool is_color = false;
    CameraBayerPattern bayer = CAM_BAYER_RG;
    int default_raw_type = CAM_FMT_RAW8;
    int high_raw_type    = CAM_FMT_RAW12;
    int low_raw_type     = CAM_FMT_RAW8;
    int roi_step_x = 2;
    int roi_step_y = 2;
    int roi_step_w = 8;
    int roi_step_h = 2;
    Caps gain_caps;
    Caps exp_caps;
    Caps wb_r_caps;
    Caps wb_g_caps;
    Caps wb_b_caps;
    bool supports_auto_wb = false;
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
    virtual bool set_wb_channels(long r, long g, long b, int& err_code) {
        (void)r; (void)g; (void)b;
        err_code = 0;
        return false;
    }
    virtual bool set_auto_wb(bool enabled, int& err_code) {
        (void)enabled;
        err_code = 0;
        return false;
    }
    virtual int  get_frame(uint8_t* dst, long buf_bytes, int wait_ms, int& err_code) = 0;
    virtual void close_camera() = 0;
};