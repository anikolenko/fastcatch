#include "meteor_detector.h"

#include <algorithm>
#include <cmath>
#include <queue>

namespace {

inline float sample_cell_norm(const MeteorFrameView& f, int x0, int y0, int step, float inv_max) {
    const int x1 = std::min(f.width, x0 + step);
    const int y1 = std::min(f.height, y0 + step);
    if (x1 <= x0 || y1 <= y0) return 0.0f;

    const int xm = (x0 + x1 - 1) / 2;
    const int ym = (y0 + y1 - 1) / 2;
    const int coords[4][2] = {
        {x0, y0},
        {std::max(x0, x1 - 1), y0},
        {x0, std::max(y0, y1 - 1)},
        {xm, ym}
    };

    float vals[4];
    if (!f.is_16bit) {
        for (int i = 0; i < 4; ++i) {
            vals[i] = (float)f.data[(size_t)coords[i][1] * f.width + coords[i][0]] * inv_max;
        }
    } else {
        const auto* p = reinterpret_cast<const uint16_t*>(f.data);
        for (int i = 0; i < 4; ++i) {
            vals[i] = (float)p[(size_t)coords[i][1] * f.width + coords[i][0]] * inv_max;
        }
    }

    std::sort(vals, vals + 4);
    return 0.5f * (vals[1] + vals[2]);
}

int max_connected_cluster_4(const std::vector<uint8_t>& mask, int gw, int gh) {
    const int n = gw * gh;
    std::vector<uint8_t> vis((size_t)n, 0);
    int best = 0;
    std::queue<int> q;

    for (int i = 0; i < n; ++i) {
        if (!mask[(size_t)i] || vis[(size_t)i]) continue;
        vis[(size_t)i] = 1;
        q.push(i);
        int sz = 0;
        while (!q.empty()) {
            int u = q.front();
            q.pop();
            ++sz;
            int x = u % gw;
            int y = u / gw;
            int nb[4] = {
                (x > 0)      ? u - 1  : -1,
                (x + 1 < gw) ? u + 1  : -1,
                (y > 0)      ? u - gw : -1,
                (y + 1 < gh) ? u + gw : -1
            };
            for (int v : nb) {
                if (v >= 0 && mask[(size_t)v] && !vis[(size_t)v]) {
                    vis[(size_t)v] = 1;
                    q.push(v);
                }
            }
        }
        best = std::max(best, sz);
    }
    return best;
}

} // namespace

MeteorDetector::MeteorDetector(const MeteorDetectorConfig& cfg) : cfg_(cfg) {}

void MeteorDetector::set_config(const MeteorDetectorConfig& cfg) {
    cfg_ = cfg;
    cfg_.grid_step = std::max(2, cfg_.grid_step);
    cfg_.min_active_cells = std::max(1, cfg_.min_active_cells);
    cfg_.min_cluster_cells = std::max(1, cfg_.min_cluster_cells);
    cfg_.max_active_ratio_pct = std::clamp(cfg_.max_active_ratio_pct, 1, 100);
    cfg_.bg_alpha = std::clamp(cfg_.bg_alpha, 0.001, 1.0);
    cfg_.diff_sigma = std::max(0.5, cfg_.diff_sigma);
    cfg_.min_diff_norm = std::max(0.0, cfg_.min_diff_norm);
    cfg_.min_bg_norm = std::max(0.0, cfg_.min_bg_norm);
    cfg_.min_streak_frames = std::max(1, cfg_.min_streak_frames);
    cfg_.hold_frames = std::max(0, cfg_.hold_frames);
}

void MeteorDetector::reset() {
    has_bg_ = false;
    streak_ = 0;
    hold_left_ = 0;
    prev_active_ = false;
    cur_grid_.clear();
    bg_grid_.clear();
    noise_grid_.clear();
    cell_mask_.clear();
}

MeteorDecision MeteorDetector::process(const MeteorFrameView& frame) {
    MeteorDecision out{};
    if (!frame.data || frame.width < 8 || frame.height < 8) {
        return out;
    }

    const int step = std::max(2, cfg_.grid_step);
    const int gw = frame.width / step;
    const int gh = frame.height / step;
    if (gw < 2 || gh < 2) return out;

    const bool layout_changed =
        (frame.width != w_ || frame.height != h_ ||
         frame.is_16bit != is_16bit_ || frame.bits != bits_ ||
         frame.roi_ver != roi_ver_ || gw != gw_ || gh != gh_);

    if (layout_changed) {
        w_ = frame.width;
        h_ = frame.height;
        gw_ = gw;
        gh_ = gh;
        is_16bit_ = frame.is_16bit;
        bits_ = frame.bits;
        roi_ver_ = frame.roi_ver;
        reset();
        const size_t ncells = (size_t)gw_ * gh_;
        cur_grid_.assign(ncells, 0.0f);
        bg_grid_.assign(ncells, 0.0f);
        noise_grid_.assign(ncells, 0.008f);
        cell_mask_.assign(ncells, 0);
    }

    const int clamped_bits = std::clamp(frame.bits, 1, 16);
    const float inv_max = 1.0f / (float)((1u << clamped_bits) - 1u);
    const size_t ncells = (size_t)gw_ * gh_;
    if (cur_grid_.size() != ncells) cur_grid_.assign(ncells, 0.0f);

    for (int gy = 0; gy < gh_; ++gy) {
        for (int gx = 0; gx < gw_; ++gx) {
            cur_grid_[(size_t)gy * gw_ + gx] =
                sample_cell_norm(frame, gx * step, gy * step, step, inv_max);
        }
    }

    if (!has_bg_) {
        bg_grid_ = cur_grid_;
        noise_grid_.assign(ncells, 0.008f);
        has_bg_ = true;
        return out;
    }

    double sum_bg = 0.0;
    double sum_diff = 0.0;
    std::vector<float> diffs(ncells, 0.0f);

    for (size_t i = 0; i < ncells; ++i) {
        sum_bg += bg_grid_[i];
        const float d = std::abs(cur_grid_[i] - bg_grid_[i]);
        diffs[i] = d;
        sum_diff += d;
    }

    const double mean_bg = sum_bg / (double)ncells;
    const double global_shift = sum_diff / (double)ncells;
    out.bg_shift_norm = global_shift;

    int active_cells = 0;
    double max_ratio = 0.0;
    std::fill(cell_mask_.begin(), cell_mask_.end(), 0);

    const double min_abs_thr = std::max(0.004, cfg_.min_diff_norm);
    const double global_guard = std::max(0.025, min_abs_thr * 2.5);

    for (size_t i = 0; i < ncells; ++i) {
        const double local_d = std::max(0.0, (double)diffs[i] - global_shift * 0.90);
        const double noise_floor = 0.004;
        const double thr = std::max(min_abs_thr, (double)noise_grid_[i] * cfg_.diff_sigma + noise_floor);
        if (local_d >= thr) {
            cell_mask_[i] = 1;
            ++active_cells;
            max_ratio = std::max(max_ratio, local_d / thr);
        }
    }

    const int max_cluster = max_connected_cluster_4(cell_mask_, gw_, gh_);
    out.active_cells = active_cells;
    out.max_cluster_cells = max_cluster;
    out.total_cells = (int)ncells;
    out.score = max_ratio;

    const double active_ratio_pct = (100.0 * (double)active_cells) / (double)ncells;
    const bool too_global = (active_ratio_pct > (double)cfg_.max_active_ratio_pct) ||
                            (global_shift > global_guard);
    const bool dark_dead = (mean_bg < cfg_.min_bg_norm);

    bool raw_hit = false;
    if (too_global || dark_dead) {
        out.rejected_global = true;
        streak_ = 0;
    } else if (active_cells >= cfg_.min_active_cells && max_cluster >= cfg_.min_cluster_cells) {
        ++streak_;
        raw_hit = (streak_ >= cfg_.min_streak_frames);
    } else {
        streak_ = 0;
    }

    if (raw_hit) {
        hold_left_ = cfg_.hold_frames;
    } else if (hold_left_ > 0) {
        --hold_left_;
    }

    out.active = raw_hit || (hold_left_ > 0);
    out.triggered = out.active && !prev_active_;
    prev_active_ = out.active;

    const double alpha = out.active ? (cfg_.bg_alpha * 0.15) : cfg_.bg_alpha;
    const float f_alpha = (float)alpha;
    const float f_noise_alpha = (float)(alpha * 0.5);

    for (size_t i = 0; i < ncells; ++i) {
        if (!out.active || !cell_mask_[i]) {
            bg_grid_[i] += f_alpha * (cur_grid_[i] - bg_grid_[i]);
            const float err = std::abs(cur_grid_[i] - bg_grid_[i]);
            noise_grid_[i] += f_noise_alpha * (err - noise_grid_[i]);
        }
    }

    return out;
}