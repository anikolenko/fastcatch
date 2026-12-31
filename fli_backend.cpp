// Finger Lakes Instrumentation cameras (MicroLine, ProLine) through libfli.
// These are CCD cameras: one exposure at a time, exposure in ms, 16-bit data,
// no gain, and a cooler that is controlled only by its set point.

#include "fli_backend.h"

#include <libfli.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

namespace {

constexpr double COOLER_OFF_SETPOINT = 45.0;  // warmest set point = cooler idle
constexpr long MAX_EXPOSURE_US = 2000L * 1000L * 1000L;

class FliBackend final : public ICameraBackend {
public:
    ~FliBackend() override { close_camera(); }

    std::vector<CameraDescriptor> enumerate() override {
        std::vector<CameraDescriptor> out;
        files_.clear();
        if (FLICreateList(FLIDOMAIN_USB | FLIDEVICE_CAMERA) != 0) return out;
        flidomain_t domain = 0;
        char file[256] = {0}, name[256] = {0};
        long rc = FLIListFirst(&domain, file, sizeof(file) - 1, name, sizeof(name) - 1);
        while (rc == 0) {
            CameraDescriptor d;
            d.backend_name = "FLI";
            d.index = (int)files_.size();
            d.model_name = std::string("FLI ") + name;
            files_.push_back(file);
            out.push_back(d);
            rc = FLIListNext(&domain, file, sizeof(file) - 1, name, sizeof(name) - 1);
        }
        FLIDeleteList();
        return out;
    }

    bool open_camera(int index, CameraDeviceInfo& info) override {
        if (index < 0 || index >= (int)files_.size()) return false;
        std::vector<char> file(files_[index].begin(), files_[index].end());
        file.push_back('\0');
        if (FLIOpen(&dev_, file.data(), FLIDOMAIN_USB | FLIDEVICE_CAMERA) != 0) return false;
        opened_ = true;

        long ulx = 0, uly = 0, lrx = 0, lry = 0;
        if (FLIGetVisibleArea(dev_, &ulx, &uly, &lrx, &lry) != 0 || lrx <= ulx || lry <= uly) {
            close_camera();
            return false;
        }
        vis_x_ = ulx;
        vis_y_ = uly;

        info = CameraDeviceInfo{};
        info.backend_name = "FLI";
        char text[128] = {0};
        info.model_name = "FLI camera";
        if (FLIGetModel(dev_, text, sizeof(text) - 1) == 0) info.model_name = std::string("FLI ") + text;
        std::memset(text, 0, sizeof(text));
        if (FLIGetSerialString(dev_, text, sizeof(text) - 1) == 0) info.serial_number = text;

        info.width = (int)(lrx - ulx);
        info.height = (int)(lry - uly);
        width_ = info.width;
        height_ = info.height;
        double px = 0.0, py = 0.0;
        if (FLIGetPixelSize(dev_, &px, &py) == 0) info.pixel_size_um = px * 1e6;

        // libfli does not tell the colour filter layout; mono unless overridden.
        if (const char* b = std::getenv("FASTCATCH_FLI_BAYER")) {
            const std::string s = b;
            info.is_color = true;
            if (s == "RGGB") info.bayer = CAM_BAYER_RG;
            else if (s == "BGGR") info.bayer = CAM_BAYER_BG;
            else if (s == "GRBG") info.bayer = CAM_BAYER_GR;
            else if (s == "GBRG") info.bayer = CAM_BAYER_GB;
            else info.is_color = false;
        }

        info.high_raw_type = CAM_FMT_RAW16;
        info.low_raw_type = CAM_FMT_RAW8;  // made in software
        info.default_raw_type = CAM_FMT_RAW16;
        info.exp_caps = {true, 1000, MAX_EXPOSURE_US, 100000};

        info.has_cooler = true;
        info.has_cooler_power = true;
        info.target_temp_caps = {true, -55, 45, 0};

        // Readout modes (speeds) take the place of the speed slider.
        long modes = 0;
        for (; modes < 16; ++modes) {
            char mode[64] = {0};
            if (FLIGetCameraModeString(dev_, modes, mode, sizeof(mode) - 1) != 0 || !mode[0]) break;
            std::fprintf(stdout, "FLI readout mode %ld: %s\n", modes, mode);
        }
        long cur = 0;
        if (modes > 1 && FLIGetCameraMode(dev_, &cur) == 0) {
            info.usb_speed_caps = {true, 0, modes - 1, std::clamp(cur, 0L, modes - 1)};
        }

        FLISetHBin(dev_, 1);
        FLISetVBin(dev_, 1);
        FLISetNFlushes(dev_, 1);
        // EXPERIMENTAL: hold a mechanical shutter open instead of cycling it for
        // every frame. A "dark" frame is one for which the camera does not open
        // the shutter itself. Not verified on a camera with a shutter.
        const char* hold = std::getenv("FASTCATCH_FLI_SHUTTER_OPEN");
        hold_shutter_ = hold && std::strcmp(hold, "1") == 0;
        FLISetFrameType(dev_, hold_shutter_ ? FLI_FRAME_TYPE_DARK : FLI_FRAME_TYPE_NORMAL);
        if (hold_shutter_) std::fprintf(stdout, "FLI: EXPERIMENTAL open-shutter mode is on.\n");
        return true;
    }

    void close_camera() override {
        if (!opened_) return;
        stop_capture();
        FLIClose(dev_);
        opened_ = false;
    }

    bool set_format_and_start(int raw_fmt, const RoiRect& roi) override {
        if (!opened_) return false;
        cancel();
        const long x = roi.active ? roi.x : 0, y = roi.active ? roi.y : 0;
        const long w = roi.active ? roi.w : width_, h = roi.active ? roi.h : height_;
        if (FLISetImageArea(dev_, vis_x_ + x, vis_y_ + y, vis_x_ + x + w, vis_y_ + y + h) != 0) return false;
        out_w_ = (int)w;
        out_h_ = (int)h;
        raw8_ = (raw_fmt == CAM_FMT_RAW8);
        row_.resize((size_t)w);
        streaming_ = true;
        return true;
    }

    void stop_capture() override {
        cancel();
        if (opened_ && hold_shutter_) {
            FLIControlShutter(dev_, FLI_SHUTTER_CLOSE);
            shutter_open_ = false;
        }
        streaming_ = false;
    }

    bool set_exposure(long exp_us, int& err_code) override {
        err_code = 0;
        if (!opened_) return false;
        const long ms = std::max(1L, exp_us / 1000 + (exp_us % 1000 >= 500 ? 1 : 0));
        if (ms != exp_ms_) cancel();  // do not wait for the old exposure to end
        const long rc = FLISetExposureTime(dev_, ms);
        err_code = (int)rc;
        if (rc != 0) return false;
        exp_ms_ = ms;
        return true;
    }

    bool set_gain(long, int& err_code) override {
        err_code = -1;
        return false;
    }

    bool set_wb_channels(long, long, long, int& err_code) override {
        err_code = -1;
        return false;
    }

    bool set_cooler(bool on) override {
        cooler_on_ = on;
        return opened_ && FLISetTemperature(dev_, on ? (double)target_ : COOLER_OFF_SETPOINT) == 0;
    }

    bool set_target_temp(long celsius) override {
        target_ = celsius;
        if (!cooler_on_) return true;  // sent when the cooler is switched on
        return opened_ && FLISetTemperature(dev_, (double)celsius) == 0;
    }

    bool get_cooler_power(long& percent) override {
        double p = 0.0;
        if (!opened_ || FLIGetCoolerPower(dev_, &p) != 0) return false;
        percent = (long)(p + 0.5);
        return true;
    }

    bool get_temperature(double& celsius) override {
        return opened_ && FLIGetTemperature(dev_, &celsius) == 0;
    }

    bool set_usb_speed(long mode) override {
        if (!opened_) return false;
        cancel();
        return FLISetCameraMode(dev_, mode) == 0;
    }

    int get_frame(uint8_t* dst, long dst_bytes, int wait_ms, int& err_code) override {
        err_code = 0;
        const long need = (long)out_w_ * out_h_ * (raw8_ ? 1 : 2);
        if (!opened_ || !streaming_ || !dst || dst_bytes < need) return fail(-1, err_code);

        const auto now = std::chrono::steady_clock::now();
        if (!exposing_) {
            if (hold_shutter_ && !shutter_open_) {
                const long src = FLIControlShutter(dev_, FLI_SHUTTER_OPEN);
                if (src != 0) return fail((int)src, err_code);
                shutter_open_ = true;
            }
            const long rc = FLIExposeFrame(dev_);
            if (rc != 0) return fail((int)rc, err_code);
            exposing_ = true;
            started_ = now;
        }

        long status = 0, left = 0;
        long rc = FLIGetDeviceStatus(dev_, &status);
        if (rc == 0) rc = FLIGetExposureStatus(dev_, &left);
        if (rc != 0) return fail((int)rc, err_code);

        const unsigned long st = (unsigned long)status & 0xffffffffUL;
        const bool ready = (st == FLI_CAMERA_STATUS_UNKNOWN) ? (left == 0)
                                                             : (st & FLI_CAMERA_DATA_READY) != 0;
        if (!ready) {
            if (now - started_ > std::chrono::milliseconds(exp_ms_ + 30000)) return fail(-2, err_code);
            const long nap = std::clamp<long>(left, 1, std::max(1, wait_ms));
            std::this_thread::sleep_for(std::chrono::milliseconds(nap));
            return 0;
        }

        exposing_ = false;
        for (int y = 0; y < out_h_; ++y) {
            rc = FLIGrabRow(dev_, row_.data(), (size_t)out_w_);
            if (rc != 0) return fail((int)rc, err_code);
            if (raw8_) {
                uint8_t* o = dst + (size_t)y * out_w_;
                for (int x = 0; x < out_w_; ++x) o[x] = (uint8_t)(row_[x] >> 8);
            } else {
                std::memcpy(dst + (size_t)y * out_w_ * 2, row_.data(), (size_t)out_w_ * 2);
            }
        }
        return 1;
    }

private:
    void cancel() {
        if (opened_ && exposing_) {
            FLICancelExposure(dev_);
            shutter_open_ = false;  // may close the shutter; open it again
        }
        exposing_ = false;
    }

    int fail(int code, int& err_code) {
        cancel();
        err_code = code;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        return -1;
    }

    std::vector<std::string> files_;
    std::vector<uint16_t> row_;
    flidev_t dev_ = 0;
    bool hold_shutter_ = false, shutter_open_ = false;
    bool opened_ = false, streaming_ = false, exposing_ = false, raw8_ = false, cooler_on_ = false;
    long vis_x_ = 0, vis_y_ = 0, exp_ms_ = 100, target_ = 0;
    int width_ = 0, height_ = 0, out_w_ = 0, out_h_ = 0;
    std::chrono::steady_clock::time_point started_{};
};

}  // namespace

std::unique_ptr<ICameraBackend> create_fli_backend() {
    return std::make_unique<FliBackend>();
}
