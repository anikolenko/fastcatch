#include "svbony_backend.h"
#include "./SVBCameraSDK/include/SVBCameraSDK.h"

#include <algorithm>
#include <cstdio>
#include <thread>

namespace {

CameraBayerPattern map_bayer(SVB_BAYER_PATTERN p) {
    switch (p) {
        case SVB_BAYER_RG: return CAM_BAYER_RG;
        case SVB_BAYER_BG: return CAM_BAYER_BG;
        case SVB_BAYER_GR: return CAM_BAYER_GR;
        case SVB_BAYER_GB: return CAM_BAYER_GB;
        default:           return CAM_BAYER_RG;
    }
}

int map_img_type(int t) {
    switch (t) {
        case SVB_IMG_RAW8:  return CAM_FMT_RAW8;
        case SVB_IMG_RAW10: return CAM_FMT_RAW10;
        case SVB_IMG_RAW12: return CAM_FMT_RAW12;
        case SVB_IMG_RAW14: return CAM_FMT_RAW14;
        case SVB_IMG_RAW16: return CAM_FMT_RAW16;
        default:            return CAM_FMT_RAW8;
    }
}

SVB_IMG_TYPE unmap_img_type(int t) {
    switch (t) {
        case CAM_FMT_RAW8:  return SVB_IMG_RAW8;
        case CAM_FMT_RAW10: return SVB_IMG_RAW10;
        case CAM_FMT_RAW12: return SVB_IMG_RAW12;
        case CAM_FMT_RAW14: return SVB_IMG_RAW14;
        case CAM_FMT_RAW16: return SVB_IMG_RAW16;
        default:            return SVB_IMG_RAW8;
    }
}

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

        int def_raw = CAM_FMT_RAW8;
        if (has_raw16)      def_raw = CAM_FMT_RAW16;
        else if (has_raw12) def_raw = CAM_FMT_RAW12;
        else if (has_raw8)  def_raw = CAM_FMT_RAW8;
        else if (prop.SupportedVideoFormat[0] != SVB_IMG_END) {
            def_raw = map_img_type(prop.SupportedVideoFormat[0]);
        }

        int hi_raw = has_raw16 ? CAM_FMT_RAW16 : (has_raw12 ? CAM_FMT_RAW12 : def_raw);
        int lo_raw = has_raw8  ? CAM_FMT_RAW8  : def_raw;

        SVBSetROIFormat(id_, 0, 0, W_, H_, 1);

        Caps c_speed = query_caps(SVB_FRAME_SPEED_MODE);
        if (c_speed.ok) {
            SVBSetControlValue(id_, SVB_FRAME_SPEED_MODE, c_speed.max, SVB_FALSE);
        }

        Caps c_gain = query_caps(SVB_GAIN);
        Caps c_exp  = query_caps(SVB_EXPOSURE);
        if (!c_gain.ok) { c_gain.min = 0;  c_gain.max = 500;      c_gain.def = 100;   c_gain.ok = true; }
        if (!c_exp.ok)  { c_exp.min  = 10; c_exp.max  = 10000000; c_exp.def  = 30000; c_exp.ok  = true; }

#ifdef SVB_WB_R
        Caps c_wb_r = query_caps(SVB_WB_R);
#else
        Caps c_wb_r{};
#endif
#ifdef SVB_WB_G
        Caps c_wb_g = query_caps(SVB_WB_G);
#else
        Caps c_wb_g{};
#endif
#ifdef SVB_WB_B
        Caps c_wb_b = query_caps(SVB_WB_B);
#else
        Caps c_wb_b{};
#endif
        bool auto_wb_ok = false;
#ifdef SVB_AUTO_WB
        Caps c_awb = query_caps(SVB_AUTO_WB);
        auto_wb_ok = c_awb.ok;
#endif

        out_info.backend_name     = "SVBCameraSDK";
        out_info.model_name       = info.FriendlyName;
        out_info.serial_number    = info.CameraSN;
        out_info.width            = W_;
        out_info.height           = H_;
        out_info.is_color         = color_;
        out_info.bayer            = map_bayer(prop.BayerPattern);
        out_info.default_raw_type = def_raw;
        out_info.high_raw_type    = hi_raw;
        out_info.low_raw_type     = lo_raw;
        out_info.roi_step_x       = 2;
        out_info.roi_step_y       = 2;
        out_info.roi_step_w       = 8;
        out_info.roi_step_h       = 2;
        out_info.gain_caps        = c_gain;
        out_info.exp_caps         = c_exp;
        out_info.wb_r_caps        = c_wb_r;
        out_info.wb_g_caps        = c_wb_g;
        out_info.wb_b_caps        = c_wb_b;
        out_info.supports_auto_wb = auto_wb_ok;
        return true;
    }

    bool set_format_and_start(int img_type, const RoiRect& roi) override {
        if (id_ < 0) return false;
        if (capturing_) {
            SVBStopVideoCapture(id_);
            capturing_ = false;
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
        }

        SVB_IMG_TYPE svb_type = unmap_img_type(img_type);
        SVB_ERROR_CODE e = SVBSetOutputImageType(id_, svb_type);
        if (e != SVB_SUCCESS) {
            std::fprintf(stderr, "SVBSetOutputImageType(%d) error %d\n", (int)svb_type, (int)e);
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

    bool set_wb_channels(long r, long g, long b, int& err_code) override {
        (void)r; (void)g; (void)b;
        err_code = 0;
        if (id_ < 0) { err_code = -1; return false; }
        bool any_ok = false;
#ifdef SVB_WB_R
        if (SVBSetControlValue(id_, SVB_WB_R, r, SVB_FALSE) == SVB_SUCCESS) any_ok = true;
#endif
#ifdef SVB_WB_G
        if (SVBSetControlValue(id_, SVB_WB_G, g, SVB_FALSE) == SVB_SUCCESS) any_ok = true;
#endif
#ifdef SVB_WB_B
        if (SVBSetControlValue(id_, SVB_WB_B, b, SVB_FALSE) == SVB_SUCCESS) any_ok = true;
#endif
        return any_ok;
    }

    bool set_auto_wb(bool enabled, int& err_code) override {
        err_code = 0;
        if (id_ < 0) { err_code = -1; return false; }
#ifdef SVB_AUTO_WB
        SVB_ERROR_CODE e = SVBSetControlValue(id_, SVB_AUTO_WB, enabled ? 1 : 0, SVB_FALSE);
        err_code = (int)e;
        return e == SVB_SUCCESS;
#else
        (void)enabled;
        return false;
#endif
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

} // namespace

std::unique_ptr<ICameraBackend> create_svbony_backend() {
    return std::make_unique<SvbonyCameraBackend>();
}