// IDS uEye cameras ("UI-" models) through the uEye API (IDS Software Suite).
// RAW12 is delivered as RAW16 (shifted left by 4). The camera's AOI limits are
// hidden here: a larger AOI is read and cropped in software when needed.

#include "ids_backend.h"

#if defined(_WIN32) && !defined(NOMINMAX)
#define NOMINMAX  // ueye.h includes windows.h
#endif
#include <ueye.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

constexpr int BUFFERS = 6;
constexpr double LONG_EXPOSURE_FROM_MS = 900.0;
constexpr int GAIN_PCT_MIN = 100, GAIN_PCT_MAX = 400;  // WB gains, 1x..4x

// SDK gain steps 0..100 <-> gain in percent 100..400, used by Auto WB.
static int step_to_pct(int step) { return GAIN_PCT_MIN + step * 3; }
static int pct_to_step(long pct) {
    return (int)std::clamp<long>((pct - GAIN_PCT_MIN + 1) / 3, 0, 100);
}

class IdsBackend final : public ICameraBackend {
public:
    ~IdsBackend() override { close_camera(); }

    std::vector<CameraDescriptor> enumerate() override {
        std::vector<CameraDescriptor> out;
        ids_.clear();
        descs_.clear();
        INT n = 0;
        if (is_GetNumberOfCameras(&n) != IS_SUCCESS || n <= 0) return out;
        std::vector<uint8_t> mem(sizeof(UEYE_CAMERA_LIST) + (size_t)(n - 1) * sizeof(UEYE_CAMERA_INFO), 0);
        auto* list = reinterpret_cast<UEYE_CAMERA_LIST*>(mem.data());
        list->dwCount = n;
        if (is_GetCameraList(list) != IS_SUCCESS) return out;
        for (unsigned i = 0; i < (unsigned)list->dwCount && i < (unsigned)n; ++i) {
            const UEYE_CAMERA_INFO& c = list->uci[i];
            CameraDescriptor d;
            d.backend_name = "IDS";
            d.index = (int)ids_.size();
            d.model_name = "IDS " + text(c.Model, sizeof(c.Model));
            d.serial_number = text(c.SerNo, sizeof(c.SerNo));
            ids_.push_back(c.dwDeviceID);
            descs_.push_back(d);
            out.push_back(d);
        }
        return out;
    }

    bool open_camera(int index, CameraDeviceInfo& info) override {
        if (index < 0 || index >= (int)ids_.size()) return false;
        cam_ = (HIDS)(ids_[index] | IS_USE_DEVICE_ID);
        const INT rc = is_InitCamera(&cam_, nullptr);
        if (rc != IS_SUCCESS) {
            std::fprintf(stderr, "is_InitCamera failed: %d\n", rc);
            return false;
        }
        opened_ = true;

        SENSORINFO s{};
        if (is_GetSensorInfo(cam_, &s) != IS_SUCCESS) {
            close_camera();
            return false;
        }
        is_ResetToDefault(cam_);
        is_SetDisplayMode(cam_, IS_SET_DM_DIB);
        is_SetExternalTrigger(cam_, IS_SET_TRIGGER_OFF);
        double off = 0.0;
        for (INT p : {IS_SET_ENABLE_AUTO_GAIN, IS_SET_ENABLE_AUTO_SHUTTER,
                      IS_SET_ENABLE_AUTO_WHITEBALANCE, IS_SET_ENABLE_AUTO_FRAMERATE}) {
            is_SetAutoParameter(cam_, p, &off, nullptr);
        }

        width_ = (int)s.nMaxWidth;
        height_ = (int)s.nMaxHeight;

        info = CameraDeviceInfo{};
        info.backend_name = "IDS";
        info.model_name = descs_[index].model_name;
        info.serial_number = descs_[index].serial_number;
        info.width = width_;
        info.height = height_;
        info.pixel_size_um = s.wPixelSize / 100.0;
        info.is_color = (s.nColorMode == IS_COLORMODE_BAYER);
        info.bayer = (s.nUpperLeftBayerPixel == BAYER_PIXEL_BLUE)    ? CAM_BAYER_BG
                     : (s.nUpperLeftBayerPixel == BAYER_PIXEL_GREEN) ? CAM_BAYER_GR
                                                                     : CAM_BAYER_RG;
        color_ = info.is_color;
        info.high_raw_type = CAM_FMT_RAW16;
        info.low_raw_type = CAM_FMT_RAW8;
        info.default_raw_type = CAM_FMT_RAW16;

        // AOI limits of the camera.
        IS_SIZE_2D mn{8, 2}, inc{8, 2};
        IS_POINT_2D pinc{8, 2};
        is_AOI(cam_, IS_AOI_IMAGE_GET_SIZE_MIN, &mn, sizeof(mn));
        is_AOI(cam_, IS_AOI_IMAGE_GET_SIZE_INC, &inc, sizeof(inc));
        is_AOI(cam_, IS_AOI_IMAGE_GET_POS_INC, &pinc, sizeof(pinc));
        min_w_ = mn.s32Width;
        min_h_ = mn.s32Height;
        inc_w_ = std::max(1, (int)inc.s32Width);
        inc_h_ = std::max(1, (int)inc.s32Height);
        inc_x_ = std::max(1, (int)pinc.s32X);
        inc_y_ = std::max(1, (int)pinc.s32Y);

        // Exposure limits, in microseconds.
        double mn_ms = 0.05, mx_ms = 30000.0, v = 0.0;
        if (is_Exposure(cam_, IS_EXPOSURE_CMD_GET_EXPOSURE_RANGE_MIN, &v, sizeof(v)) == IS_SUCCESS) mn_ms = v;
        set_long_mode(true);
        if (is_Exposure(cam_, IS_EXPOSURE_CMD_GET_LONG_EXPOSURE_RANGE_MAX, &v, sizeof(v)) == IS_SUCCESS && v > 0) mx_ms = v;
        set_long_mode(false);
        info.exp_caps = {true, std::max(1L, (long)(mn_ms * 1000.0 + 0.5)), (long)(mx_ms * 1000.0), 10000};

        if (s.bMasterGain) info.gain_caps = {true, 0, 100, 0};

        if (info.is_color) {
            auto wb = [&](INT query) {
                const long def = step_to_pct(std::clamp((int)is_SetHardwareGain(
                    cam_, query, IS_IGNORE_PARAMETER, IS_IGNORE_PARAMETER, IS_IGNORE_PARAMETER), 0, 100));
                return Caps{true, GAIN_PCT_MIN, GAIN_PCT_MAX, def};
            };
            if (s.bRGain) info.wb_r_caps = wb(IS_GET_DEFAULT_RED);
            if (s.bGGain) info.wb_g_caps = wb(IS_GET_DEFAULT_GREEN);
            if (s.bBGain) info.wb_b_caps = wb(IS_GET_DEFAULT_BLUE);
        }

        IS_RANGE_S32 bl{};
        INT bl_def = 0;
        if (is_Blacklevel(cam_, IS_BLACKLEVEL_CMD_GET_OFFSET_RANGE, &bl, sizeof(bl)) == IS_SUCCESS && bl.s32Max > bl.s32Min) {
            is_Blacklevel(cam_, IS_BLACKLEVEL_CMD_GET_OFFSET_DEFAULT, &bl_def, sizeof(bl_def));
            info.offset_caps = {true, bl.s32Min, bl.s32Max, bl_def};
        }

        // The pixel clock (MHz) takes the place of the USB bandwidth slider.
        // Cameras offer either a list of values or a range.
        clocks_.clear();
        UINT count = 0;
        if (is_PixelClock(cam_, IS_PIXELCLOCK_CMD_GET_NUMBER, &count, sizeof(count)) == IS_SUCCESS &&
            count > 0 && count <= 1024) {
            clocks_.resize(count);
            if (is_PixelClock(cam_, IS_PIXELCLOCK_CMD_GET_LIST, clocks_.data(), count * sizeof(UINT)) != IS_SUCCESS) {
                clocks_.clear();
            }
        }
        long lo = 0, hi = 0;
        if (!clocks_.empty()) {
            std::sort(clocks_.begin(), clocks_.end());
            lo = clocks_.front();
            hi = clocks_.back();
        } else {
            UINT range[3] = {0, 0, 0};
            if (is_PixelClock(cam_, IS_PIXELCLOCK_CMD_GET_RANGE, range, sizeof(range)) == IS_SUCCESS) {
                lo = range[0];
                hi = range[1];
            }
        }
        UINT clk_def = 0;
        is_PixelClock(cam_, IS_PIXELCLOCK_CMD_GET_DEFAULT, &clk_def, sizeof(clk_def));
        std::fprintf(stdout, "IDS pixel clock: %ld..%ld MHz (%zu listed), default %u\n",
                     lo, hi, clocks_.size(), clk_def);
        if (hi > lo) info.usb_bw_caps = {true, lo, hi, (long)clk_def};
        return true;
    }

    void close_camera() override {
        if (!opened_) return;
        stop_capture();
        is_ExitCamera(cam_);
        opened_ = false;
    }

    bool set_format_and_start(int raw_fmt, const RoiRect& roi) override {
        if (!opened_) return false;
        stop_capture();

        const int x = roi.active ? roi.x : 0, y = roi.active ? roi.y : 0;
        out_w_ = roi.active ? roi.w : width_;
        out_h_ = roi.active ? roi.h : height_;
        raw8_ = (raw_fmt == CAM_FMT_RAW8);

        // Camera AOI that covers the requested rectangle.
        auto fit = [](int pos, int size, int full, int pinc, int sinc, int smin, int& a_pos, int& a_size) {
            a_pos = pos / pinc * pinc;
            a_size = std::max(smin, (pos - a_pos + size + sinc - 1) / sinc * sinc);
            a_size = std::min(a_size, full);
            if (a_pos + a_size > full) a_pos = (full - a_size) / pinc * pinc;
        };
        IS_RECT r{};
        fit(x, out_w_, width_, inc_x_, inc_w_, min_w_, r.s32X, r.s32Width);
        fit(y, out_h_, height_, inc_y_, inc_h_, min_h_, r.s32Y, r.s32Height);
        crop_x_ = x - r.s32X;
        crop_y_ = y - r.s32Y;

        const INT mode = raw8_ ? IS_CM_SENSOR_RAW8 : IS_CM_SENSOR_RAW12;
        if (is_SetColorMode(cam_, mode) != IS_SUCCESS) return false;
        if (is_AOI(cam_, IS_AOI_IMAGE_SET_AOI, &r, sizeof(r)) != IS_SUCCESS) return false;

        for (int i = 0; i < BUFFERS; ++i) {
            char* mem = nullptr;
            int id = 0;
            if (is_AllocImageMem(cam_, r.s32Width, r.s32Height, raw8_ ? 8 : 16, &mem, &id) != IS_SUCCESS) {
                free_buffers();
                return false;
            }
            is_AddToSequence(cam_, mem, id);
            buffers_.push_back({mem, id});
        }
        is_GetImageMemPitch(cam_, &pitch_);
        if (is_ImageQueue(cam_, IS_IMAGE_QUEUE_CMD_INIT, nullptr, 0) != IS_SUCCESS) {
            free_buffers();
            return false;
        }
        queue_ = true;
        apply_exposure();
        is_CaptureStatus(cam_, IS_CAPTURE_STATUS_INFO_CMD_RESET, nullptr, 0);
        if (is_CaptureVideo(cam_, IS_DONT_WAIT) != IS_SUCCESS) {
            stop_capture();
            return false;
        }
        streaming_ = true;
        return true;
    }

    void stop_capture() override {
        if (!opened_) return;
        if (streaming_) is_StopLiveVideo(cam_, IS_FORCE_VIDEO_STOP);
        streaming_ = false;
        if (queue_) is_ImageQueue(cam_, IS_IMAGE_QUEUE_CMD_EXIT, nullptr, 0);
        queue_ = false;
        free_buffers();
    }

    bool set_exposure(long exp_us, int& err_code) override {
        err_code = 0;
        if (!opened_) return false;
        const double ms = exp_us / 1000.0;
        // A long frame in progress would delay the change: restart the stream.
        const bool restart = streaming_ && (exp_ms_ > LONG_EXPOSURE_FROM_MS || ms > LONG_EXPOSURE_FROM_MS);
        exp_ms_ = ms;
        if (restart) is_StopLiveVideo(cam_, IS_FORCE_VIDEO_STOP);
        err_code = apply_exposure();
        if (restart) {
            is_ImageQueue(cam_, IS_IMAGE_QUEUE_CMD_FLUSH, nullptr, 0);
            is_CaptureVideo(cam_, IS_DONT_WAIT);
        }
        return err_code == IS_SUCCESS;
    }

    bool set_gain(long gain, int& err_code) override {
        err_code = opened_ ? is_SetHardwareGain(cam_, (INT)std::clamp<long>(gain, 0, 100), IS_IGNORE_PARAMETER,
                                                IS_IGNORE_PARAMETER, IS_IGNORE_PARAMETER)
                           : IS_NO_SUCCESS;
        return err_code == IS_SUCCESS;
    }

    bool set_offset(long offset, int& err_code) override {
        INT v = (INT)offset;
        err_code = opened_ ? is_Blacklevel(cam_, IS_BLACKLEVEL_CMD_SET_OFFSET, &v, sizeof(v)) : IS_NO_SUCCESS;
        return err_code == IS_SUCCESS;
    }

    bool set_wb_channels(long r, long g, long b, int& err_code) override {
        if (!opened_ || !color_) {
            err_code = IS_NO_SUCCESS;
            return false;
        }
        err_code = is_SetHardwareGain(cam_, IS_IGNORE_PARAMETER, pct_to_step(r), pct_to_step(g), pct_to_step(b));
        return err_code == IS_SUCCESS;
    }

    bool set_usb_bandwidth(long mhz) override {
        if (!opened_) return false;
        UINT v = (UINT)mhz;
        if (!clocks_.empty()) {  // nearest listed value
            v = *std::min_element(clocks_.begin(), clocks_.end(), [mhz](UINT p, UINT q) {
                return std::labs((long)p - mhz) < std::labs((long)q - mhz);
            });
        }
        const bool ok = is_PixelClock(cam_, IS_PIXELCLOCK_CMD_SET, &v, sizeof(v)) == IS_SUCCESS;
        apply_exposure();  // frame rate and exposure limits depend on the clock
        return ok;
    }

    long get_dropped_frames() override {
        UEYE_CAPTURE_STATUS_INFO st{};
        if (!opened_ || !streaming_ ||
            is_CaptureStatus(cam_, IS_CAPTURE_STATUS_INFO_CMD_GET, &st, sizeof(st)) != IS_SUCCESS) return -1;
        return (long)st.dwCapStatusCnt_Total;
    }

    bool get_temperature(double& celsius) override {
        IS_DEVICE_INFO di{};
        if (!opened_ || is_DeviceInfo(cam_, IS_DEVICE_INFO_CMD_GET_DEVICE_INFO, &di, sizeof(di)) != IS_SUCCESS) return false;
        const unsigned w = di.infoDevHeartbeat.wTemperature;
        if (w == 0) return false;
        // Bit 15 sign, bits 4..10 degrees, bits 0..3 tenths.
        celsius = ((w >> 4) & 0x7F) + (w & 0xF) / 10.0;
        if (w & 0x8000) celsius = -celsius;
        return true;
    }

    int get_frame(uint8_t* dst, long dst_bytes, int wait_ms, int& err_code) override {
        err_code = 0;
        const long bpp = raw8_ ? 1 : 2;
        if (!opened_ || !streaming_ || !dst || dst_bytes < (long)out_w_ * out_h_ * bpp) {
            err_code = IS_NO_SUCCESS;
            return -1;
        }
        char* mem = nullptr;
        INT id = 0;
        IMAGEQUEUEWAITBUFFER w{};
        w.timeout = (UINT)std::max(1, wait_ms);
        w.ppcMem = &mem;
        w.pnMemId = &id;
        const INT rc = is_ImageQueue(cam_, IS_IMAGE_QUEUE_CMD_WAIT, &w, sizeof(w));
        if (rc == IS_TIMED_OUT) return 0;
        if (rc == IS_CAPTURE_STATUS) {
            // Frame lost or damaged in transfer. Release its buffer; the SDK
            // counter (shown as "Skip") records the loss.
            if (mem) is_UnlockSeqBuf(cam_, IS_IGNORE_PARAMETER, mem);
            if (!transfer_warned_) {
                std::fprintf(stderr, "IDS: USB transfer errors, lower the pixel clock (USB slider).\n");
                transfer_warned_ = true;
            }
            return 0;
        }
        if (rc != IS_SUCCESS || !mem) {
            err_code = rc;
            return -1;
        }
        for (int y = 0; y < out_h_; ++y) {
            const char* src = mem + (size_t)(y + crop_y_) * pitch_ + (size_t)crop_x_ * bpp;
            if (raw8_) {
                std::memcpy(dst + (size_t)y * out_w_, src, (size_t)out_w_);
            } else {
                const uint16_t* in = reinterpret_cast<const uint16_t*>(src);
                uint16_t* out = reinterpret_cast<uint16_t*>(dst) + (size_t)y * out_w_;
                for (int x = 0; x < out_w_; ++x) out[x] = (uint16_t)(in[x] << 4);
            }
        }
        is_UnlockSeqBuf(cam_, IS_IGNORE_PARAMETER, mem);
        return 1;
    }

private:
    struct Buffer {
        char* mem;
        int id;
    };

    template <typename T>
    static std::string text(const T* p, size_t n) {
        const char* c = reinterpret_cast<const char*>(p);
        return std::string(c, strnlen(c, n));
    }

    void set_long_mode(bool on) {
        UINT v = on ? 1u : 0u;
        is_Exposure(cam_, IS_EXPOSURE_CMD_SET_LONG_EXPOSURE_ENABLE, &v, sizeof(v));
    }

    // In freerun the frame rate limits the exposure, so set the rate first.
    INT apply_exposure() {
        const bool long_mode = exp_ms_ > LONG_EXPOSURE_FROM_MS;
        set_long_mode(long_mode);
        if (!long_mode) {
            double actual = 0.0;
            is_SetFrameRate(cam_, std::min(1000.0, 1000.0 / std::max(0.001, exp_ms_)), &actual);
        }
        double v = exp_ms_;
        return is_Exposure(cam_, IS_EXPOSURE_CMD_SET_EXPOSURE, &v, sizeof(v));
    }

    void free_buffers() {
        if (buffers_.empty()) return;
        is_ClearSequence(cam_);
        for (const Buffer& b : buffers_) is_FreeImageMem(cam_, b.mem, b.id);
        buffers_.clear();
    }

    std::vector<DWORD> ids_;
    std::vector<CameraDescriptor> descs_;
    std::vector<Buffer> buffers_;
    std::vector<UINT> clocks_;
    bool transfer_warned_ = false;
    HIDS cam_ = 0;
    bool opened_ = false, streaming_ = false, queue_ = false, raw8_ = false, color_ = false;
    int width_ = 0, height_ = 0, out_w_ = 0, out_h_ = 0, crop_x_ = 0, crop_y_ = 0;
    int min_w_ = 8, min_h_ = 2, inc_w_ = 8, inc_h_ = 2, inc_x_ = 8, inc_y_ = 2;
    INT pitch_ = 0;
    double exp_ms_ = 10.0;
};

}  // namespace

std::unique_ptr<ICameraBackend> create_ids_backend() {
    return std::make_unique<IdsBackend>();
}
