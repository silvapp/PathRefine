#pragma once

#include "compute/filters.hpp"
#include <QJsonArray>
#include <QJsonObject>
#include <QString>
#include <variant>

namespace pathrefine {

enum class FilterType { noise_smoothing, adaptive_resampling, corner_detection, corner_rounding, collinear_filter };

struct FilterStage {
    bool enabled = true;
    std::variant<NoiseOptions,AdaptiveOptions,CornerDetectionOptions,CornerRoundingOptions,CollinearOptions> options = NoiseOptions{};
    bool is_noise() const { return std::holds_alternative<NoiseOptions>(options); }
    bool is_detector() const { return std::holds_alternative<CornerDetectionOptions>(options); }
    bool is_rounding() const { return std::holds_alternative<CornerRoundingOptions>(options); }
    QString type() const;
    QString label() const;
    double path_allowance() const;
    bool bypassed() const { return !enabled || (!is_detector() && path_allowance()==0); }
};

struct UiConfig {
    static constexpr double min_selection_length = .01, max_selection_length = 1e6;
    double double_click_selection_length = 100;
    static constexpr double max_deviation_scale = 1e6;
    double deviation_red_at = .025;
    int antialiasing = 8;
    QString toolpath_min_color = "#FFFFFF",toolpath_max_color = "#FFFFFF";
    double toolpath_min_intensity = 1,toolpath_max_intensity = 1;
    QString sprite_color = "#00B4E6";
    double sprite_size_px = 4;
    QString material_block_color = "#263238";
    QString origin_position = "Left Bottom";
};

struct AppConfig {
    std::vector<FilterStage> stages;
    QString import_dir,export_dir;
    UiConfig ui;
    AppConfig();
};

FilterStage make_stage(FilterType type);
QString filter_label(QString type);
QJsonObject stage_to_json(const FilterStage& stage);
QJsonArray stages_to_json(const std::vector<FilterStage>& stages);
std::vector<FilterStage> stages_from_json(const QJsonArray& stages);
void validate_stage(const FilterStage& stage);
QJsonObject config_to_json(const AppConfig& config);
AppConfig config_from_json(const QJsonObject& object);
AppConfig load_config(const QString& filename);
void save_config(const QString& filename,const AppConfig& config);
QString default_config_path();
QString normalized_origin(const QString& origin);

} // namespace pathrefine
