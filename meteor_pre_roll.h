#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

struct PreRollConfig {
    size_t max_frames = 12;
    size_t max_bytes = 256ULL * 1024ULL * 1024ULL;
};

struct PreRollFrame {
    int img_type = 0;
    int width = 0;
    int height = 0;
    long exp_us = 0;
    long gain = 0;
    int64_t ts_filetime_100ns = 0;
    std::vector<uint8_t> data;
};

class PreRollRing {
public:
    explicit PreRollRing(const PreRollConfig& cfg = {}) : cfg_(cfg) {}

    void set_config(const PreRollConfig& cfg) {
        cfg_ = cfg;
        trim();
    }

    size_t size() const { return ring_.size(); }
    bool empty() const { return ring_.empty(); }

    void clear() {
        for (auto& f : ring_) {
            if (pool_.size() < 64) pool_.push_back(std::move(f));
        }
        ring_.clear();
        total_bytes_ = 0;
    }

    void push(const uint8_t* data, size_t nbytes, int img_type, int w, int h,
              long exp_us, long gain, int64_t ts_filetime_100ns) {
        if (!data || nbytes == 0 || cfg_.max_frames == 0) return;

        PreRollFrame item;
        if (!pool_.empty()) {
            item = std::move(pool_.back());
            pool_.pop_back();
        }
        if (item.data.capacity() < nbytes) item.data.reserve(nbytes);
        item.data.resize(nbytes);
        std::memcpy(item.data.data(), data, nbytes);
        item.img_type = img_type;
        item.width = w;
        item.height = h;
        item.exp_us = exp_us;
        item.gain = gain;
        item.ts_filetime_100ns = ts_filetime_100ns;

        total_bytes_ += nbytes;
        ring_.push_back(std::move(item));
        trim();
    }

    std::deque<PreRollFrame> drain() {
        std::deque<PreRollFrame> out = std::move(ring_);
        ring_.clear();
        total_bytes_ = 0;
        return out;
    }

private:
    void trim() {
        while (!ring_.empty() &&
               (ring_.size() > cfg_.max_frames || total_bytes_ > cfg_.max_bytes)) {
            total_bytes_ -= ring_.front().data.size();
            if (pool_.size() < 64) pool_.push_back(std::move(ring_.front()));
            ring_.pop_front();
        }
    }

    PreRollConfig cfg_;
    std::deque<PreRollFrame> ring_;
    std::vector<PreRollFrame> pool_;
    size_t total_bytes_ = 0;
};