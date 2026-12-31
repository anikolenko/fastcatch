#include "zwo_backend.h"

#include <ASICamera2.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace {

static CameraBayerPattern map_asi_bayer(ASI_BAYER_PATTERN p) {
    switch (p) {
        case ASI_BAYER_RG: return CAM_BAYER_RG;
        case ASI_BAYER_BG: return CAM_BAYER_BG;
        case ASI_BAYER_GR: return CAM_BAYER_GR;
        case ASI_BAYER_GB: return CAM_BAYER_GB;
        default:           return CAM_BAYER_RG;
    }
}

static ASI_IMG_TYPE map_fmt_to_asi(int fmt) {
    switch (fmt) {
        case CAM_FMT_RAW8:  return ASI_IMG_RAW8;
        case CAM_FMT_RAW16: return ASI_IMG_RAW16;
        default:            return ASI_IMG_RAW16;
    }
}

static int map_asi_to_fmt(ASI_IMG_TYPE t) {
    switch (t) {
        case ASI_IMG_RAW8:  return CAM_FMT_RAW8;
        case ASI_IMG_RAW16: return CAM_FMT_RAW16;
        default:            return CAM_FMT_RAW16;
    }
}

class ZwoBackend final : public ICameraBackend {
public:
    ~ZwoBackend() override { close_camera(); }

    std::vector<CameraDescriptor> enumerate() override {
        std::vector<CameraDescriptor> out;
        int n = ASIGetNumOfConnectedCameras();
        if (n <= 0) return out;

        out.reserve((size_t)n);
        for (int i = 0; i < n; ++i) {
            ASI_CAMERA_INFO info{};
            if (ASIGetCameraProperty(&info, i) != ASI_SUCCESS) continue;

            CameraDescriptor d{};
            d.backend_name = "ZWO";
            d.index = i;
            d.model_name = info.Name;

            ASI_ID id{};
            if (ASIGetID(i, &id) == ASI_SUCCESS) {
                char sn[32]{};
                for (int k = 0; k < 8; ++k) {
                    std::snprintf(sn + k * 2, sizeof(sn) - (size_t)k * 2, "%02x", (unsigned)id.id[k]);
                }
                d.serial_number = sn;
            }
            out.push_back(std::move(d));
        }
        return out;
    }

    bool open_camera(int index, CameraDeviceInfo& out_info) override {
        close_camera();

        ASI_CAMERA_INFO info{};
        if (ASIGetCameraProperty(&info, index) != ASI_SUCCESS) return false;
        if (ASIOpenCamera(info.CameraID) != ASI_SUCCESS) return false;
        if (ASIInitCamera(info.CameraID) != ASI_SUCCESS) {
            ASICloseCamera(info.CameraID);
            return false;
        }

        cam_id_ = info.CameraID;
        cam_index_ = index;
        dev_info_ = CameraDeviceInfo{};
        dev_info_.backend_name = "ZWO";
        dev_info_.model_name = info.Name;
        dev_info_.width = (int)info.MaxWidth;
        dev_info_.height = (int)info.MaxHeight;
        dev_info_.pixel_size_um = (info.PixelSize > 0.0) ? info.PixelSize : 0.0;
        dev_info_.is_color = (info.IsColorCam != ASI_FALSE);
        dev_info_.bayer = map_asi_bayer(info.BayerPattern);

        ASI_ID id{};
        if (ASIGetID(cam_id_, &id) == ASI_SUCCESS) {
            char sn[32]{};
            for (int k = 0; k < 8; ++k) {
                std::snprintf(sn + k * 2, sizeof(sn) - (size_t)k * 2, "%02x", (unsigned)id.id[k]);
            }
            dev_info_.serial_number = sn;
        }

        bool has_raw8 = false;
        bool has_raw16 = false;
        for (int t = 0; t < 8; ++t) {
            ASI_IMG_TYPE it = info.SupportedVideoFormat[t];
            if (it == ASI_IMG_END) break;
            if (it == ASI_IMG_RAW8)  has_raw8 = true;
            if (it == ASI_IMG_RAW16) has_raw16 = true;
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
            ASICloseCamera(cam_id_);
        }
        cam_id_ = -1;
        cam_index_ = -1;
        opened_ = false;
        streaming_ = false;
    }

    bool set_format_and_start(int raw_fmt, const RoiRect& roi) override {
        if (!opened_) return false;
        stop_capture();

        ASI_IMG_TYPE asi_fmt = map_fmt_to_asi(raw_fmt);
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

        if (ASISetROIFormat(cam_id_, w, h, bin, asi_fmt) != ASI_SUCCESS) {
            return false;
        }
        if (ASISetStartPos(cam_id_, x, y) != ASI_SUCCESS) {
            return false;
        }

        cur_fmt_ = map_asi_to_fmt(asi_fmt);
        cur_w_ = w;
        cur_h_ = h;

        if (ASIStartVideoCapture(cam_id_) != ASI_SUCCESS) {
            return false;
        }
        streaming_ = true;
        return true;
    }

    void stop_capture() override {
        if (opened_ && streaming_ && cam_id_ >= 0) {
            ASIStopVideoCapture(cam_id_);
        }
        streaming_ = false;
    }

    bool set_exposure(long exp_us, int& err_code) override {
        if (!opened_) { err_code = -1; return false; }
        ASI_ERROR_CODE ec = ASISetControlValue(cam_id_, ASI_EXPOSURE, exp_us, ASI_FALSE);
        err_code = (int)ec;
        return ec == ASI_SUCCESS;
    }

    bool set_gain(long gain, int& err_code) override {
        if (!opened_) { err_code = -1; return false; }
        ASI_ERROR_CODE ec = ASISetControlValue(cam_id_, ASI_GAIN, gain, ASI_FALSE);
        err_code = (int)ec;
        return ec == ASI_SUCCESS;
    }

    bool set_cooler(bool on) override {
        if (!opened_ || !dev_info_.has_cooler) return false;
        if (on && has_fan_) ASISetControlValue(cam_id_, ASI_FAN_ON, 1, ASI_FALSE);
        return ASISetControlValue(cam_id_, ASI_COOLER_ON, on ? 1 : 0, ASI_FALSE) == ASI_SUCCESS;
    }

    bool set_target_temp(long celsius) override {
        if (!opened_ || !dev_info_.target_temp_caps.ok) return false;
        return ASISetControlValue(cam_id_, ASI_TARGET_TEMP, celsius, ASI_FALSE) == ASI_SUCCESS;
    }

    bool get_cooler_power(long& percent) override {
        if (!opened_ || !dev_info_.has_cooler_power) return false;
        ASI_BOOL is_auto = ASI_FALSE;
        return ASIGetControlValue(cam_id_, ASI_COOLER_POWER_PERC, &percent, &is_auto) == ASI_SUCCESS;
    }

    bool set_dew_heater(bool on) override {
        if (!opened_ || !dev_info_.has_dew_heater) return false;
        return ASISetControlValue(cam_id_, ASI_ANTI_DEW_HEATER, on ? 1 : 0, ASI_FALSE) == ASI_SUCCESS;
    }

    bool set_usb_bandwidth(long value) override {
        const Caps& c = dev_info_.usb_bw_caps;
        if (!opened_ || !c.ok) return false;
        return ASISetControlValue(cam_id_, ASI_BANDWIDTHOVERLOAD, std::clamp(value, c.min, c.max), ASI_FALSE) == ASI_SUCCESS;
    }

    bool set_usb_speed(long value) override {
        const Caps& c = dev_info_.usb_speed_caps;
        if (!opened_ || !c.ok) return false;
        return ASISetControlValue(cam_id_, ASI_HIGH_SPEED_MODE, std::clamp(value, c.min, c.max), ASI_FALSE) == ASI_SUCCESS;
    }

    bool set_offset(long offset, int& err_code) override {
        if (!opened_ || !dev_info_.offset_caps.ok) {
            err_code = -1;
            return false;
        }
        long v = std::clamp(offset, dev_info_.offset_caps.min, dev_info_.offset_caps.max);
        ASI_ERROR_CODE ec = ASISetControlValue(cam_id_, ASI_OFFSET, v, ASI_FALSE);
        err_code = (int)ec;
        return ec == ASI_SUCCESS;
    }

    bool set_wb_channels(long r, long g, long b, int& err_code) override {
        (void)g;
        if (!opened_) { err_code = -1; return false; }
        ASI_ERROR_CODE er = dev_info_.wb_r_caps.ok
            ? ASISetControlValue(cam_id_, ASI_WB_R, r, ASI_FALSE)
            : ASI_SUCCESS;
        ASI_ERROR_CODE eb = dev_info_.wb_b_caps.ok
            ? ASISetControlValue(cam_id_, ASI_WB_B, b, ASI_FALSE)
            : ASI_SUCCESS;
        err_code = (er != ASI_SUCCESS) ? (int)er : (int)eb;
        return (er == ASI_SUCCESS && eb == ASI_SUCCESS);
    }

    long get_dropped_frames() override {
        if (!opened_ || !streaming_) return -1;
        int n = 0;
        return ASIGetDroppedFrames(cam_id_, &n) == ASI_SUCCESS ? (long)n : -1L;
    }

    bool get_temperature(double& celsius) override {
        if (!opened_) return false;
        long v = 0;
        ASI_BOOL is_auto = ASI_FALSE;
        if (ASIGetControlValue(cam_id_, ASI_TEMPERATURE, &v, &is_auto) != ASI_SUCCESS) return false;
        celsius = v / 10.0;  // SDK unit is 0.1 C
        return true;
    }

    int get_frame(uint8_t* dst, long dst_bytes, int wait_ms, int& err_code) override {
        if (!opened_ || !streaming_ || !dst || dst_bytes <= 0) {
            err_code = -1;
            return -1;
        }
        ASI_ERROR_CODE ec = ASIGetVideoData(cam_id_, dst, dst_bytes, wait_ms);
        err_code = (int)ec;
        if (ec == ASI_SUCCESS) return 1;
        if (ec == ASI_ERROR_TIMEOUT) return 0;
        return -1;
    }

private:
    void query_controls() {
        int num_ctrl = 0;
        if (ASIGetNumOfControls(cam_id_, &num_ctrl) != ASI_SUCCESS) return;

        dev_info_.offset_caps.ok = false;
        dev_info_.wb_g_caps.ok = false;

        for (int i = 0; i < num_ctrl; ++i) {
            ASI_CONTROL_CAPS caps{};
            if (ASIGetControlCaps(cam_id_, i, &caps) != ASI_SUCCESS) continue;

            Caps c{};
            c.ok = (caps.IsWritable != ASI_FALSE);
            c.min = caps.MinValue;
            c.max = caps.MaxValue;
            c.def = caps.DefaultValue;

            switch (caps.ControlType) {
                case ASI_EXPOSURE: dev_info_.exp_caps = c; break;
                case ASI_GAIN:     dev_info_.gain_caps = c; break;
                case ASI_OFFSET:   dev_info_.offset_caps = c; break;
                case ASI_COOLER_ON:         dev_info_.has_cooler = c.ok; break;
                case ASI_TARGET_TEMP:       dev_info_.target_temp_caps = c; break;  // whole deg C
                case ASI_COOLER_POWER_PERC: dev_info_.has_cooler_power = true; break;
                case ASI_ANTI_DEW_HEATER:   dev_info_.has_dew_heater = c.ok; break;
                case ASI_FAN_ON:            has_fan_ = c.ok; break;
                case ASI_BANDWIDTHOVERLOAD: dev_info_.usb_bw_caps = c; break;
                case ASI_HIGH_SPEED_MODE:   dev_info_.usb_speed_caps = c; break;
                case ASI_WB_R:     dev_info_.wb_r_caps = c; break;
                case ASI_WB_B:     dev_info_.wb_b_caps = c; break;
                default: break;
            }
        }
    }

    bool has_fan_ = false;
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

std::unique_ptr<ICameraBackend> create_zwo_backend() {
    return std::make_unique<ZwoBackend>();
}