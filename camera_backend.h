#pragma once

#include <memory>
#include <string>
#include <vector>
#include <cstdint>

enum CameraBayerPattern {
    CAM_BAYER_RG = 0,
    CAM_BAYER_BG = 1,
    CAM_BAYER_GR = 2,
    CAM_BAYER_GB = 3
};

enum CameraRawFormat {
    CAM_FMT_RAW8  = 0,
    CAM_FMT_RAW10 = 1,
    CAM_FMT_RAW12 = 2,
    CAM_FMT_RAW14 = 3,
    CAM_FMT_RAW16 = 4
};

struct Caps {
    bool ok = false;
    long min = 0;
    long max = 0;
    long def = 0;
};

struct RoiRect {
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
    bool active = false;
};

struct CameraDescriptor {
    std::string backend_name;
    int index = 0;
    std::string model_name;
    std::string serial_number;
};

struct CameraDeviceInfo {
    std::string backend_name;
    std::string model_name;
    std::string serial_number;
    int width = 0;
    int height = 0;
    double pixel_size_um = 0.0;
    bool is_color = false;
    CameraBayerPattern bayer = CAM_BAYER_RG;
    int high_raw_type = CAM_FMT_RAW16;
    int low_raw_type = CAM_FMT_RAW8;
    int default_raw_type = CAM_FMT_RAW16;
    int roi_step_x = 2;
    int roi_step_y = 2;
    int roi_step_w = 8;
    int roi_step_h = 2;
    Caps exp_caps{};
    Caps gain_caps{};
    Caps offset_caps{};
    Caps usb_bw_caps{};     // USB bandwidth, percent (ZWO only)
    Caps usb_speed_caps{};  // transfer speed mode
    bool has_cooler = false;
    bool has_cooler_power = false;
    bool has_dew_heater = false;
    Caps target_temp_caps{};  // deg C
    Caps wb_r_caps{};
    Caps wb_g_caps{};
    Caps wb_b_caps{};
};

class ICameraBackend {
public:
    virtual ~ICameraBackend() = default;
    virtual std::vector<CameraDescriptor> enumerate() = 0;
    virtual bool open_camera(int index, CameraDeviceInfo& out_info) = 0;
    virtual void close_camera() = 0;
    virtual bool set_format_and_start(int raw_fmt, const RoiRect& roi) = 0;
    virtual void stop_capture() = 0;
    virtual bool set_exposure(long exp_us, int& err_code) = 0;
    virtual bool set_gain(long gain, int& err_code) = 0;
    virtual bool set_cooler(bool) { return false; }
    virtual bool set_target_temp(long /*deg C*/) { return false; }
    virtual bool get_cooler_power(long& /*percent*/) { return false; }
    virtual bool set_dew_heater(bool) { return false; }
    virtual bool set_usb_bandwidth(long) { return false; }
    virtual bool set_usb_speed(long) { return false; }
    virtual bool set_offset(long offset, int& err_code) {
        (void)offset;
        err_code = -1;
        return false;
    }
    // Writes hardware white-balance gains in SDK units (see wb_*_caps) and keeps
    // the camera's own auto WB switched off. Auto WB is computed by the program.
    virtual bool set_wb_channels(long r, long g, long b, int& err_code) = 0;
    // Frames dropped by the SDK since capture start, -1 if unknown.
    virtual long get_dropped_frames() { return -1; }
    // Sensor temperature in deg C, false if the camera does not report it.
    virtual bool get_temperature(double&) { return false; }
    virtual int get_frame(uint8_t* dst, long dst_bytes, int wait_ms, int& err_code) = 0;
};