#pragma once

#include "meteor_detector.h"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

class MeteorWorker {
public:
    explicit MeteorWorker(const MeteorDetectorConfig& cfg = {}) : detector_(cfg) {}
    ~MeteorWorker() { stop(); }

    MeteorWorker(const MeteorWorker&) = delete;
    MeteorWorker& operator=(const MeteorWorker&) = delete;

    void start() {
        bool expected = false;
        if (!running_.compare_exchange_strong(expected, true)) return;
        stop_req_.store(false, std::memory_order_release);
        thread_ = std::thread(&MeteorWorker::loop, this);
    }

    void stop() {
        if (!running_.exchange(false)) return;
        stop_req_.store(true, std::memory_order_release);
        cv_.notify_all();
        if (thread_.joinable()) thread_.join();
    }

    void set_config(const MeteorDetectorConfig& cfg) {
        {
            std::lock_guard<std::mutex> lk(cfg_m_);
            pending_cfg_ = cfg;
        }
        cfg_dirty_.store(true, std::memory_order_release);
        cv_.notify_one();
    }

    void request_reset() {
        reset_req_.store(true, std::memory_order_release);
        cv_.notify_one();
    }

    bool submit(const uint8_t* data, size_t bytes, int width, int height,
                int bits, bool is_16bit, uint64_t seq, uint64_t roi_ver,
                int64_t ts_filetime_100ns) {
        if (!running_.load(std::memory_order_acquire) || !data || bytes == 0) return false;
        std::lock_guard<std::mutex> lk(m_);
        const bool had_unread = mailbox_.has_frame;
        if (mailbox_.data.capacity() < bytes) mailbox_.data.reserve(bytes);
        mailbox_.data.resize(bytes);
        std::memcpy(mailbox_.data.data(), data, bytes);
        mailbox_.width = width;
        mailbox_.height = height;
        mailbox_.bits = bits;
        mailbox_.is_16bit = is_16bit;
        mailbox_.seq = seq;
        mailbox_.roi_ver = roi_ver;
        mailbox_.ts_filetime_100ns = ts_filetime_100ns;
        mailbox_.has_frame = true;
        if (had_unread) dropped_.fetch_add(1, std::memory_order_relaxed);
        cv_.notify_one();
        return true;
    }

    bool poll_decision(MeteorDecision& out, uint64_t* out_seq = nullptr) {
        std::lock_guard<std::mutex> lk(res_m_);
        if (!res_ready_) return false;
        out = last_decision_;
        if (out_seq) *out_seq = last_seq_;
        res_ready_ = false;
        return true;
    }

    uint64_t take_dropped() {
        return dropped_.exchange(0, std::memory_order_acq_rel);
    }

private:
    struct Slot {
        bool has_frame = false;
        int width = 0, height = 0, bits = 8;
        bool is_16bit = false;
        uint64_t seq = 0, roi_ver = 0;
        int64_t ts_filetime_100ns = 0;
        std::vector<uint8_t> data;
    };

    void loop() {
        Slot local;
        while (true) {
            {
                std::unique_lock<std::mutex> lk(m_);
                cv_.wait(lk, [&] {
                    return stop_req_.load(std::memory_order_acquire) ||
                           mailbox_.has_frame ||
                           reset_req_.load(std::memory_order_acquire) ||
                           cfg_dirty_.load(std::memory_order_acquire);
                });
                if (stop_req_.load(std::memory_order_acquire)) break;

                if (cfg_dirty_.exchange(false, std::memory_order_acq_rel)) {
                    MeteorDetectorConfig cfg;
                    { std::lock_guard<std::mutex> clk(cfg_m_); cfg = pending_cfg_; }
                    detector_.set_config(cfg);
                }
                if (reset_req_.exchange(false, std::memory_order_acq_rel)) {
                    detector_.reset();
                }
                if (!mailbox_.has_frame) continue;

                local.data.swap(mailbox_.data);
                local.width = mailbox_.width;
                local.height = mailbox_.height;
                local.bits = mailbox_.bits;
                local.is_16bit = mailbox_.is_16bit;
                local.seq = mailbox_.seq;
                local.roi_ver = mailbox_.roi_ver;
                local.ts_filetime_100ns = mailbox_.ts_filetime_100ns;
                local.has_frame = true;
                mailbox_.has_frame = false;
            }

            MeteorFrameView view{
                local.data.data(), local.width, local.height, local.bits,
                local.is_16bit, local.seq, local.roi_ver, local.ts_filetime_100ns
            };
            MeteorDecision dec = detector_.process(view);
            {
                std::lock_guard<std::mutex> rlk(res_m_);
                const bool keep_trig = res_ready_ && last_decision_.triggered;
                last_decision_ = dec;
                if (keep_trig) last_decision_.triggered = true;
                last_seq_ = local.seq;
                res_ready_ = true;
            }
        }
    }

    MeteorDetector detector_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stop_req_{false};
    std::atomic<bool> reset_req_{false};
    std::atomic<bool> cfg_dirty_{false};
    std::atomic<uint64_t> dropped_{0};
    std::mutex cfg_m_;
    MeteorDetectorConfig pending_cfg_;
    std::mutex m_;
    std::condition_variable cv_;
    Slot mailbox_;
    std::mutex res_m_;
    MeteorDecision last_decision_{};
    uint64_t last_seq_ = 0;
    bool res_ready_ = false;
    std::thread thread_;
};