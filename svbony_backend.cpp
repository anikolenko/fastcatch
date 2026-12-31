#include "svbony_backend.h"

#include <SVBCameraSDK.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace {

static CameraBayerPattern map_svb_bayer(SVB_BAYER_PATTERN p) {
    switch (p) {
        case SVB_BAYER_RG: return CAM_BAYER_RG;
        case SVB_BAYER_BG: return CAM_BAYER_BG;
        case SVB_BAYER_GR: return CAM_BAYER_GR;
        case SVB_BAYER_GB: return CAM_BAYER_GB;
        default:           return CAM_BAYER_RG;
    }
}

static SVB_IMG_TYPE map_fmt_to_svb(int fmt) {
    switch (fmt) {
        case CAM_FMT_RAW8:  return SVB_IMG_RAW8;
        case CAM_FMT_RAW16: return SVB_IMG_RAW16;
        default:            return SVB_IMG_RAW16;
    }
}

static int map_svb_to_fmt(SVB_IMG_TYPE t) {
    switch (t) {
        case SVB_IMG_RAW8:  return CAM_FMT_RAW8;
        case SVB_IMG_RAW16: return CAM_FMT_RAW16;
        default:            return CAM_FMT_RAW16;
    }
}

class SvbonyBackend final : public ICameraBackend {
public:
    ~SvbonyBackend() override { close_camera(); }

    std::vector<CameraDescriptor> enumerate() override {
        std::vector<CameraDescriptor> out;
        int n = SVBGetNumOfConnectedCameras();
        if (n <= 0) return out;

        out.reserve((size_t)n);
        for (int i = 0; i < n; ++i) {
            SVB_CAMERA_INFO info{};
            if (SVBGetCameraInfo(&info, i) != SVB_SUCCESS) continue;

            CameraDescriptor d{};
            d.backend_name = "SVB";
            d.index = i;
            d.model_name = info.FriendlyName;
            d.serial_number = info.CameraSN;
            out.push_back(std::move(d));
        }
        return out;
    }

    bool open_camera(int index, CameraDeviceInfo& out_info) override {
        close_camera();

        SVB_CAMERA_INFO info{};
        if (SVBGetCameraInfo(&info, index) != SVB_SUCCESS) return false;
        if (SVBOpenCamera(info.CameraID) != SVB_SUCCESS) return false;

        SVB_CAMERA_PROPERTY prop{};
        if (SVBGetCameraProperty(info.CameraID, &prop) != SVB_SUCCESS) {
            SVBCloseCamera(info.CameraID);
            return false;
        }

        cam_id_ = info.CameraID;
        cam_index_ = index;
        dev_info_ = CameraDeviceInfo{};
        dev_info_.backend_name = "SVB";
        dev_info_.model_name = info.FriendlyName;
        dev_info_.serial_number = info.CameraSN;
        dev_info_.width = (int)prop.MaxWidth;
        dev_info_.height = (int)prop.MaxHeight;
        dev_info_.is_color = (prop.IsColorCam != SVB_FALSE);
        dev_info_.bayer = map_svb_bayer(prop.BayerPattern);

        float px_um = 0.0f;
        if (SVBGetSensorPixelSize(cam_id_, &px_um) == SVB_SUCCESS && px_um > 0.0f) {
            dev_info_.pixel_size_um = (double)px_um;
        }

        SVB_SN sn{};
        if (SVBGetSerialNumber(cam_id_, &sn) == SVB_SUCCESS) {
            std::string sn_hex;
            sn_hex.reserve(16);
            for (int k = 0; k < 8; ++k) {
                char b[4];
                std::snprintf(b, sizeof(b), "%02x", (unsigned)sn.id[k]);
                sn_hex += b;
            }
            if (!sn_hex.empty() && sn_hex != "0000000000000000") {
                dev_info_.serial_number = sn_hex;
            }
        }

        bool has_raw8 = false;
        bool has_raw16 = false;
        for (int t = 0; t < 8; ++t) {
            SVB_IMG_TYPE it = prop.SupportedVideoFormat[t];
            if (it == SVB_IMG_END) break;
            if (it == SVB_IMG_RAW8)  has_raw8 = true;
            if (it == SVB_IMG_RAW16) has_raw16 = true;
        }

        dev_info_.high_raw_type = has_raw16 ? CAM_FMT_RAW16 : CAM_FMT_RAW8;
        dev_info_.low_raw_type  = has_raw8  ? CAM_FMT_RAW8  : dev_info_.high_raw_type;
        dev_info_.default_raw_type = has_raw16 ? CAM_FMT_RAW16 : CAM_FMT_RAW8;

        dev_info_.roi_step_x = 2;
        dev_info_.roi_step_y = 2;
        dev_info_.roi_step_w = 8;
        dev_info_.roi_step_h = 2;

        query_controls();

        out_info = dev_info_;
        opened_ = true;
        return true;
    }

    void close_camera() override {
        stop_capture();
        if (opened_ && cam_id_ >= 0) {
            SVBCloseCamera(cam_id_);
        }
        cam_id_ = -1;
        cam_index_ = -1;
        opened_ = false;
        streaming_ = false;
    }

    bool set_format_and_start(int raw_fmt, const RoiRect& roi) override {
        if (!opened_) return false;
        stop_capture();

        SVB_IMG_TYPE svb_fmt = map_fmt_to_svb(raw_fmt);
        if (SVBSetOutputImageType(cam_id_, svb_fmt) != SVB_SUCCESS) {
            return false;
        }

        int w = dev_info_.width;
        int h = dev_info_.height;
        int x = 0;
        int y = 0;
        int bin = 1;

        if (roi.active && roi.w > 0 && roi.h > 0) {
            w = std::clamp(roi.w, 64, dev_info_.width);
            h = std::clamp(roi.h, 64, dev_info_.height);
            x = std::clamp(roi.x, 0, std::max(0, dev_info_.width - w));
            y = std::clamp(roi.y, 0, std::max(0, dev_info_.height - h));
        }

        if (SVBSetROIFormat(cam_id_, x, y, w, h, bin) != SVB_SUCCESS) {
            return false;
        }

        cur_fmt_ = map_svb_to_fmt(svb_fmt);
        cur_w_ = w;
        cur_h_ = h;

        if (SVBStartVideoCapture(cam_id_) != SVB_SUCCESS) {
            return false;
        }
        streaming_ = true;
        return true;
    }

    void stop_capture() override {
        if (opened_ && streaming_ && cam_id_ >= 0) {
            SVBStopVideoCapture(cam_id_);
        }
        streaming_ = false;
    }

    bool set_exposure(long exp_us, int& err_code) override {
        if (!opened_) { err_code = -1; return false; }
        SVB_ERROR_CODE ec = SVBSetControlValue(cam_id_, SVB_EXPOSURE, exp_us, SVB_FALSE);
        err_code = (int)ec;
        return ec == SVB_SUCCESS;
    }

    bool set_gain(long gain, int& err_code) override {
        if (!opened_) { err_code = -1; return false; }
        SVB_ERROR_CODE ec = SVBSetControlValue(cam_id_, SVB_GAIN, gain, SVB_FALSE);
        err_code = (int)ec;
        return ec == SVB_SUCCESS;
    }

    bool set_cooler(bool on) override {
        if (!opened_ || !dev_info_.has_cooler) return false;
        return SVBSetControlValue(cam_id_, SVB_COOLER_ENABLE, on ? 1 : 0, SVB_FALSE) == SVB_SUCCESS;
    }

    bool set_target_temp(long celsius) override {
        if (!opened_ || !dev_info_.target_temp_caps.ok) return false;
        return SVBSetControlValue(cam_id_, SVB_TARGET_TEMPERATURE, celsius * 10, SVB_FALSE) == SVB_SUCCESS;
    }

    bool get_cooler_power(long& percent) override {
        if (!opened_ || !dev_info_.has_cooler_power) return false;
        SVB_BOOL is_auto = SVB_FALSE;
        return SVBGetControlValue(cam_id_, SVB_COOLER_POWER, &percent, &is_auto) == SVB_SUCCESS;
    }

    bool set_usb_speed(long value) override {
        const Caps& c = dev_info_.usb_speed_caps;
        if (!opened_ || !c.ok) return false;
        return SVBSetControlValue(cam_id_, SVB_FRAME_SPEED_MODE, std::clamp(value, c.min, c.max), SVB_FALSE) == SVB_SUCCESS;
    }

    bool set_offset(long offset, int& err_code) override {
        if (!opened_ || !dev_info_.offset_caps.ok) {
            err_code = -1;
            return false;
        }
        long v = std::clamp(offset, dev_info_.offset_caps.min, dev_info_.offset_caps.max);
        SVB_ERROR_CODE ec = SVBSetControlValue(cam_id_, SVB_BLACK_LEVEL, v, SVB_FALSE);
        err_code = (int)ec;
        return ec == SVB_SUCCESS;
    }

    bool set_wb_channels(long r, long g, long b, int& err_code) override {
        if (!opened_) { err_code = -1; return false; }
        SVB_ERROR_CODE er = dev_info_.wb_r_caps.ok
            ? SVBSetControlValue(cam_id_, SVB_WB_R, std::clamp(r, dev_info_.wb_r_caps.min, dev_info_.wb_r_caps.max), SVB_FALSE)
            : SVB_SUCCESS;
        SVB_ERROR_CODE eg = dev_info_.wb_g_caps.ok
            ? SVBSetControlValue(cam_id_, SVB_WB_G, std::clamp(g, dev_info_.wb_g_caps.min, dev_info_.wb_g_caps.max), SVB_FALSE)
            : SVB_SUCCESS;
        SVB_ERROR_CODE eb = dev_info_.wb_b_caps.ok
            ? SVBSetControlValue(cam_id_, SVB_WB_B, std::clamp(b, dev_info_.wb_b_caps.min, dev_info_.wb_b_caps.max), SVB_FALSE)
            : SVB_SUCCESS;
        if (er != SVB_SUCCESS) err_code = (int)er;
        else if (eg != SVB_SUCCESS) err_code = (int)eg;
        else err_code = (int)eb;
        return (er == SVB_SUCCESS && eg == SVB_SUCCESS && eb == SVB_SUCCESS);
    }

    long get_dropped_frames() override {
        if (!opened_ || !streaming_) return -1;
        int n = 0;
        return SVBGetDroppedFrames(cam_id_, &n) == SVB_SUCCESS ? (long)n : -1L;
    }

    bool get_temperature(double& celsius) override {
        if (!opened_) return false;
        long v = 0;
        SVB_BOOL is_auto = SVB_FALSE;
        if (SVBGetControlValue(cam_id_, SVB_CURRENT_TEMPERATURE, &v, &is_auto) != SVB_SUCCESS) return false;
        celsius = v / 10.0;  // SDK unit is 0.1 C
        return true;
    }

    int get_frame(uint8_t* dst, long dst_bytes, int wait_ms, int& err_code) override {
        if (!opened_ || !streaming_ || !dst || dst_bytes <= 0) {
            err_code = -1;
            return -1;
        }
        SVB_ERROR_CODE ec = SVBGetVideoData(cam_id_, dst, dst_bytes, wait_ms);
        err_code = (int)ec;
        if (ec == SVB_SUCCESS) return 1;
        if (ec == SVB_ERROR_TIMEOUT) return 0;
        return -1;
    }

private:
    void query_controls() {
        int num_ctrl = 0;
        if (SVBGetNumOfControls(cam_id_, &num_ctrl) != SVB_SUCCESS) return;

        dev_info_.offset_caps.ok = false;
        for (int i = 0; i < num_ctrl; ++i) {
            SVB_CONTROL_CAPS caps{};
            if (SVBGetControlCaps(cam_id_, i, &caps) != SVB_SUCCESS) continue;

            Caps c{};
            c.ok = (caps.IsWritable != SVB_FALSE);
            c.min = caps.MinValue;
            c.max = caps.MaxValue;
            c.def = caps.DefaultValue;

            switch (caps.ControlType) {
                case SVB_EXPOSURE:    dev_info_.exp_caps = c; break;
                case SVB_GAIN:        dev_info_.gain_caps = c; break;
                case SVB_BLACK_LEVEL: dev_info_.offset_caps = c; break;
                case SVB_COOLER_ENABLE: dev_info_.has_cooler = c.ok; break;
                case SVB_COOLER_POWER:  dev_info_.has_cooler_power = true; break;
                case SVB_TARGET_TEMPERATURE:  // SDK unit is 0.1 C
                    c.min /= 10; c.max /= 10; c.def /= 10;
                    dev_info_.target_temp_caps = c;
                    break;
                case SVB_FRAME_SPEED_MODE: dev_info_.usb_speed_caps = c; break;
                case SVB_WB_R:        dev_info_.wb_r_caps = c; break;
                case SVB_WB_G:        dev_info_.wb_g_caps = c; break;
                case SVB_WB_B:        dev_info_.wb_b_caps = c; break;
                default: break;
            }
        }
    }

    int cam_id_ = -1;
    int cam_index_ = -1;
    bool opened_ = false;
    bool streaming_ = false;
    int cur_fmt_ = CAM_FMT_RAW16;
    int cur_w_ = 0;
    int cur_h_ = 0;
    CameraDeviceInfo dev_info_{};
};

} // namespace

std::unique_ptr<ICameraBackend> create_svbony_backend() {
    return std::make_unique<SvbonyBackend>();
}