#pragma once

// 8-bit AVI: color cameras -> debayered BGR24, mono -> gray. Frames are stored
// uncompressed or as MJPEG (built only with FASTCATCH_MJPEG, needs libjpeg).
// The tone curve is a lookup table supplied by the caller (preview stretch).
// A new part (_p2, _p3, ...) is started before the 2 GB RIFF limit is reached.

#include "camera_backend.h"

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#ifdef FASTCATCH_MJPEG
#include <cstdio>
#include <cstdlib>
#include <jpeglib.h>
#endif

enum AviCodec { AVI_RAW = 0, AVI_MJPG_MIN = 1, AVI_MJPG_MAX = 2 };  // min/max compression

class AviWriter {
public:
    ~AviWriter() { close(); }

    bool open(const std::filesystem::path& dir, const std::string& base, int w, int h,
              bool color, CameraBayerPattern bayer, int codec,
              std::vector<uint8_t> lut) {
        close();
#ifndef FASTCATCH_MJPEG
        codec = AVI_RAW;
#endif
        codec_ = codec;
        lut_ = std::move(lut);
        if (w < 2 || h < 2) return false;
        dir_ = dir;
        base_ = base;
        w_ = w;
        h_ = h;
        color_ = color;
        rx_ = (bayer == CAM_BAYER_BG || bayer == CAM_BAYER_GR) ? 1 : 0;
        ry_ = (bayer == CAM_BAYER_BG || bayer == CAM_BAYER_GB) ? 1 : 0;
        stride_ = ((size_t)w * (color ? 3 : 1) + 3) & ~(size_t)3;
        part_ = 1;
        return open_part();
    }

    bool is_open() const { return out_.is_open(); }

    // bits: 8 for RAW8, otherwise the data is uint16_t.
    bool write_frame(const uint8_t* raw, int bits, int64_t ts_100ns, long exposure_us) {
        if (!out_.is_open()) return false;
        convert(raw, bits);
        const uint8_t* data = frame_.data();
        size_t size = frame_.size();
#ifdef FASTCATCH_MJPEG
        if (codec_ != AVI_RAW) {
            if (!encode_jpeg()) return false;
            data = jpeg_.data();
            size = jpeg_.size();
        }
#endif
        const size_t padded = size + (size & 1);
        if (frames_ > 0 &&
            (uint64_t)out_.tellp() + padded + 16ull * (frames_ + 2) > kMaxPartBytes) {
            close();
            ++part_;
            if (!open_part()) return false;
        }
        index_.push_back({(uint32_t)out_.tellp() - pos_movi_size_ - 4u, (uint32_t)size});
        put_tag(chunk_tag());
        put32((uint32_t)size);
        out_.write((const char*)data, (std::streamsize)size);
        if (size & 1) out_.put('\0');
        if (!out_) return false;
        max_chunk_ = std::max(max_chunk_, (uint32_t)size);
        if (frames_ == 0) first_ts_ = ts_100ns;
        last_ts_ = ts_100ns;
        exposure_us_ = exposure_us;
        ++frames_;
        return true;
    }

    void close() {
        if (!out_.is_open()) return;
        out_.clear();
        const uint32_t movi_end = (uint32_t)out_.tellp();

        put_tag("idx1");
        put32(frames_ * 16u);
        for (const auto& e : index_) {
            put_tag(chunk_tag());
            put32(0x10);  // key frame
            put32(e.offset);
            put32(e.size);
        }
        const uint32_t file_end = (uint32_t)out_.tellp();

        // Playback rate = average measured frame interval.
        double us = (double)std::max(1L, exposure_us_);
        if (frames_ > 1 && last_ts_ > first_ts_) {
            us = (double)(last_ts_ - first_ts_) / 10.0 / (double)(frames_ - 1);
        }
        const uint32_t us_per_frame = (uint32_t)std::clamp(us, 1.0, 4.0e9);

        patch(4, file_end - 8);
        patch(pos_us_per_frame_, us_per_frame);
        patch(pos_total_frames_, frames_);
        patch(pos_scale_, us_per_frame);
        patch(pos_length_, frames_);
        patch(pos_buf_avih_, max_chunk_);
        patch(pos_buf_strh_, max_chunk_);
        patch(pos_movi_size_, movi_end - pos_movi_size_ - 4);
        out_.close();
    }

private:
    static constexpr uint64_t kMaxPartBytes = 1900ull * 1024ull * 1024ull;

    struct IndexEntry { uint32_t offset, size; };

    const char* chunk_tag() const { return codec_ == AVI_RAW ? "00db" : "00dc"; }

    void put_tag(const char* t) { out_.write(t, 4); }
    void put32(uint32_t v) {
        const char b[4] = {(char)(v & 0xFF), (char)((v >> 8) & 0xFF),
                           (char)((v >> 16) & 0xFF), (char)((v >> 24) & 0xFF)};
        out_.write(b, 4);
    }
    void put16(uint16_t v) {
        const char b[2] = {(char)(v & 0xFF), (char)(v >> 8)};
        out_.write(b, 2);
    }
    uint32_t here() { return (uint32_t)out_.tellp(); }
    void patch(uint32_t pos, uint32_t v) {
        out_.seekp(pos);
        put32(v);
    }

    bool open_part() {
        const std::string name = base_ + (part_ > 1 ? "_p" + std::to_string(part_) : "") + ".avi";
        out_.clear();
        out_.open(dir_ / name, std::ios::binary | std::ios::trunc);
        if (!out_) return false;
        frames_ = 0;
        max_chunk_ = 0;
        index_.clear();

        const bool jpg = (codec_ != AVI_RAW);
        const uint32_t pal = (color_ || jpg) ? 0u : 1024u;
        const uint32_t frame_bytes = (uint32_t)(stride_ * (size_t)h_);
        const uint32_t strf_size = 40u + pal;
        const uint32_t strl_size = 4u + (8u + 56u) + (8u + strf_size);
        const uint32_t hdrl_size = 4u + (8u + 56u) + (8u + strl_size);

        put_tag("RIFF"); put32(0); put_tag("AVI ");
        put_tag("LIST"); put32(hdrl_size); put_tag("hdrl");

        put_tag("avih"); put32(56);
        pos_us_per_frame_ = here(); put32(0);
        put32(0); put32(0);
        put32(0x10);  // has index
        pos_total_frames_ = here(); put32(0);
        put32(0); put32(1);
        pos_buf_avih_ = here(); put32(frame_bytes);
        put32((uint32_t)w_); put32((uint32_t)h_);
        for (int i = 0; i < 4; ++i) put32(0);

        put_tag("LIST"); put32(strl_size); put_tag("strl");
        put_tag("strh"); put32(56);
        put_tag("vids");
        if (jpg) put_tag("MJPG"); else put32(0);
        put32(0); put32(0); put32(0);
        pos_scale_ = here(); put32(1);
        put32(1000000);  // rate
        put32(0);
        pos_length_ = here(); put32(0);
        pos_buf_strh_ = here(); put32(frame_bytes);
        put32(0xFFFFFFFFu); put32(0);
        put16(0); put16(0); put16((uint16_t)w_); put16((uint16_t)h_);

        put_tag("strf"); put32(strf_size);
        put32(40); put32((uint32_t)w_); put32((uint32_t)h_);  // bottom-up DIB
        put16(1); put16((color_ || jpg) ? 24 : 8);
        if (jpg) put_tag("MJPG"); else put32(0);
        put32(frame_bytes);
        put32(0); put32(0);
        put32(pal / 4); put32(0);
        if (pal) {
            for (uint32_t i = 0; i < 256; ++i) put32(i * 0x010101u);
        }

        put_tag("LIST");
        pos_movi_size_ = here(); put32(0);
        put_tag("movi");
        return (bool)out_;
    }

    void convert(const uint8_t* raw, int bits) {
        frame_.assign(stride_ * (size_t)h_, 0);
        const uint16_t* raw16 = (const uint16_t*)raw;
        const int shift = std::max(0, bits - 8);
        const bool use_lut = bits > 8 ? lut_.size() == 65536 : lut_.size() == 256;
        auto px = [&](int x, int y) -> int {
            // Mirror at the borders so that the Bayer phase is preserved.
            if (x < 0) x = 1; else if (x >= w_) x = w_ - 2;
            if (y < 0) y = 1; else if (y >= h_) y = h_ - 2;
            const size_t i = (size_t)y * w_ + x;
            const int v = (bits <= 8) ? raw[i] : raw16[i];
            return use_lut ? lut_[v] : std::min(255, v >> shift);
        };

        for (int y = 0; y < h_; ++y) {
            uint8_t* o = frame_.data() + (size_t)(h_ - 1 - y) * stride_;
            for (int x = 0; x < w_; ++x) {
                const int c = px(x, y);
                if (!color_) {
                    *o++ = (uint8_t)c;
                    continue;
                }
                // Bilinear demosaic.
                const bool red_row = ((y & 1) == ry_);
                const bool red_col = ((x & 1) == rx_);
                int r, g, b;
                if (red_row == red_col) {  // red or blue pixel
                    g = (px(x - 1, y) + px(x + 1, y) + px(x, y - 1) + px(x, y + 1) + 2) >> 2;
                    const int d = (px(x - 1, y - 1) + px(x + 1, y - 1) +
                                   px(x - 1, y + 1) + px(x + 1, y + 1) + 2) >> 2;
                    r = red_row ? c : d;
                    b = red_row ? d : c;
                } else {  // green pixel
                    const int hor = (px(x - 1, y) + px(x + 1, y) + 1) >> 1;
                    const int ver = (px(x, y - 1) + px(x, y + 1) + 1) >> 1;
                    g = c;
                    r = red_row ? hor : ver;
                    b = red_row ? ver : hor;
                }
                *o++ = (uint8_t)b;
                *o++ = (uint8_t)g;
                *o++ = (uint8_t)r;
            }
        }
    }

#ifdef FASTCATCH_MJPEG
    bool encode_jpeg() {
        jpeg_compress_struct c{};
        jpeg_error_mgr err{};
        c.err = jpeg_std_error(&err);
        jpeg_create_compress(&c);
        unsigned char* mem = nullptr;
        unsigned long len = 0;
        jpeg_mem_dest(&c, &mem, &len);
        c.image_width = (JDIMENSION)w_;
        c.image_height = (JDIMENSION)h_;
        c.input_components = color_ ? 3 : 1;
        c.in_color_space = color_ ? JCS_EXT_BGR : JCS_GRAYSCALE;
        jpeg_set_defaults(&c);
        jpeg_set_quality(&c, codec_ == AVI_MJPG_MIN ? 95 : 70, TRUE);
        if (color_ && codec_ == AVI_MJPG_MIN) {  // keep full chroma resolution
            c.comp_info[0].h_samp_factor = 1;
            c.comp_info[0].v_samp_factor = 1;
        }
        jpeg_start_compress(&c, TRUE);
        while (c.next_scanline < c.image_height) {
            // frame_ is bottom-up, JPEG is top-down.
            JSAMPROW row = frame_.data() + (size_t)(h_ - 1 - (int)c.next_scanline) * stride_;
            jpeg_write_scanlines(&c, &row, 1);
        }
        jpeg_finish_compress(&c);
        jpeg_destroy_compress(&c);
        if (!mem) return false;
        jpeg_.assign(mem, mem + len);
        std::free(mem);
        return !jpeg_.empty();
    }
    std::vector<uint8_t> jpeg_;
#endif

    std::vector<IndexEntry> index_;
    std::vector<uint8_t> lut_;
    int codec_ = AVI_RAW;
    uint32_t max_chunk_ = 0, pos_buf_avih_ = 0, pos_buf_strh_ = 0;
    std::ofstream out_;
    std::filesystem::path dir_;
    std::string base_;
    std::vector<uint8_t> frame_;
    size_t stride_ = 0;
    int w_ = 0, h_ = 0, rx_ = 0, ry_ = 0, part_ = 1;
    bool color_ = false;
    uint32_t frames_ = 0;
    uint32_t pos_us_per_frame_ = 0, pos_total_frames_ = 0, pos_scale_ = 0;
    uint32_t pos_length_ = 0, pos_movi_size_ = 0;
    int64_t first_ts_ = 0, last_ts_ = 0;
    long exposure_us_ = 0;
};
