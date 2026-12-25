#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>

struct MeteorDetectorConfig {
    int grid_step = 8;              // Шаг анализа в пикселях (4, 8, 16)
    int min_active_cells = 3;       // Минимум "живых" ячеек с динамикой
    int min_cluster_cells = 2;      // Минимум ячеек в связном кластере (4-связность)
    int max_active_ratio_pct = 25;  // Защита от облаков/засветки (% ячеек кадра)
    double bg_alpha = 0.08;         // Скорость адаптации фона (0..1)
    double diff_sigma = 6.0;        // Порог в сигмах над шумом фона
    double min_diff_norm = 0.02;    // Минимальный порог в долях полного диапазона (0..1)
    double min_bg_norm = 0.003;     // Защита от "мёртвого"/нулевого темнового кадра
    int min_streak_frames = 2;      // Сколько подряд кадров с динамикой нужно для триггера
    int hold_frames = 6;            // Сколько кадров удерживать активное состояние
};

struct MeteorFrameView {
    const uint8_t* data = nullptr;
    int width = 0;
    int height = 0;
    int bits = 8;                   // 8, 10, 12, 14, 16
    bool is_16bit = false;          // false -> RAW8, true -> uint16_t
    uint64_t seq = 0;
    uint64_t roi_ver = 0;
    int64_t ts_filetime_100ns = 0;
};

struct MeteorDecision {
    bool triggered = false;         // Фронт срабатывания (начало события)
    bool active = false;            // Событие продолжается (с учётом hold_frames)
    int active_cells = 0;           // Число ячеек с динамикой
    int max_cluster_cells = 0;      // Максимальный связный кластер ячеек
    int total_cells = 0;
    double score = 0.0;             // Относительная сила отклика (diff / порог)
    double bg_shift_norm = 0.0;     // Оценка глобального сдвига фона
    bool rejected_global = false;   // Отброшено из-за засветки/облаков/dark-гейта
};

class MeteorDetector {
public:
    explicit MeteorDetector(const MeteorDetectorConfig& cfg = {});

    void set_config(const MeteorDetectorConfig& cfg);
    const MeteorDetectorConfig& config() const { return cfg_; }

    void reset();
    MeteorDecision process(const MeteorFrameView& frame);

private:
    MeteorDetectorConfig cfg_;

    int w_ = 0;
    int h_ = 0;
    int gw_ = 0;
    int gh_ = 0;
    bool is_16bit_ = false;
    int bits_ = 8;
    uint64_t roi_ver_ = 0;
    bool has_bg_ = false;

    int streak_ = 0;
    int hold_left_ = 0;
    bool prev_active_ = false;

    std::vector<float> cur_grid_;
    std::vector<float> bg_grid_;      // Средний уровень фона по ячейкам (0..1)
    std::vector<float> noise_grid_;   // Оценка шума/вариации по ячейкам
    std::vector<uint8_t> cell_mask_;  // Временная маска активных ячеек
};