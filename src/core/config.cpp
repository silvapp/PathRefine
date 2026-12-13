#include "config.hpp"
#include "path_deviation.hpp"
#include "io/file.hpp"
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QRegularExpression>
#include <QSet>
#include <QStandardPaths>
#include <limits>

namespace pathrefine {
namespace {
double finite_number(const QJsonValue& raw,double fallback,double minimum=0,bool positive=false) {
    bool valid=false;
    const double value=raw.isDouble() ? raw.toDouble() : raw.toString().toDouble(&valid);
    valid=valid || raw.isDouble();
    return valid && std::isfinite(value) && (positive ? value>minimum : value>=minimum) ? value : fallback;
}

QString color(const QJsonValue& value,const QString& fallback) {
    QString text=value.toString().trimmed().toUpper();
    if (!text.startsWith('#')) { text.prepend('#'); }
    return QRegularExpression("^#[0-9A-F]{6}$").match(text).hasMatch() ? text : fallback;
}
} // namespace

AppConfig::AppConfig() : stages{
    {true,CornerDetectionOptions{.025,30}},
    {false,CornerRoundingOptions{.01,.001}},
    {true,NoiseOptions{.025}},
    {true,AdaptiveOptions{.001}},
    {true,CollinearOptions{.001}}
} {}

QString FilterStage::type() const {
    if (is_rounding()) { return "corner_rounding"; }
    if (is_detector()) { return "corner_detection"; }
    if (std::holds_alternative<CollinearOptions>(options)) { return "collinear_filter"; }
    return is_noise() ? "noise_smoothing" : "adaptive_resampling";
}

QString filter_label(QString type) {
    if (type == "spline_adaptive") { return "Cubic B-spline fitting + Adaptive resampling"; }
    if (type == "noise_smoothing") { return "Cubic B-spline fitting"; }
    type.replace('_', ' ');
    if (!type.isEmpty()) { type[0] = type[0].toUpper(); }
    return type;
}

QString FilterStage::label() const {
    return filter_label(type());
}

double FilterStage::path_allowance() const {
    if (const auto* rounding=std::get_if<CornerRoundingOptions>(&options)) { return rounding->maximum_deviation; }
    if (const auto* noise=std::get_if<NoiseOptions>(&options)) { return noise->tolerance; }
    if (const auto* adaptive=std::get_if<AdaptiveOptions>(&options)) { return adaptive->tolerance; }
    if (const auto* collinear=std::get_if<CollinearOptions>(&options)) { return collinear->tolerance; }
    return 0; // Detection measures the current path without changing it.
}

FilterStage make_stage(FilterType type) {
    FilterStage result;
    if (type==FilterType::adaptive_resampling) { result.options=AdaptiveOptions{}; }
    if (type==FilterType::collinear_filter) { result.options=CollinearOptions{}; }
    if (type==FilterType::corner_rounding) { result.options=CornerRoundingOptions{}; }
    if (type==FilterType::corner_detection) { result.options=CornerDetectionOptions{}; }
    return result;
}

QJsonObject stage_to_json(const FilterStage& stage) {
    QJsonObject options;
    if (stage.is_detector()) {
        const auto& o=std::get<CornerDetectionOptions>(stage.options);
        options={{"outline_tolerance",o.outline_tolerance},{"corner_angle",o.corner_angle}};
    } else if (stage.is_rounding()) {
        const auto& o=std::get<CornerRoundingOptions>(stage.options);
        options={{"maximum_deviation",o.maximum_deviation},{"chord_tolerance",o.chord_tolerance}};
    } else { options.insert("tolerance",stage.path_allowance()); }
    return {{"type",stage.type()},{"enabled",stage.enabled},{"options",options}};
}

QJsonArray stages_to_json(const std::vector<FilterStage>& stages) {
    QJsonArray array;
    for (const auto& stage : stages) { array.append(stage_to_json(stage)); }
    return array;
}

std::vector<FilterStage> stages_from_json(const QJsonArray& array) {
    auto stages=AppConfig{}.stages;
    for (auto& stage : stages) {
        stage.enabled=false;
        for (const auto& value : array) {
            const auto object=value.toObject();
            if (object["type"].toString()!=stage.type()) { continue; }
            stage.enabled=object["enabled"].toBool(true);
            const auto o=object["options"].toObject();
            if (stage.is_detector()) {
                auto& options=std::get<CornerDetectionOptions>(stage.options);
                options.outline_tolerance=finite_number(o["outline_tolerance"],options.outline_tolerance);
                options.corner_angle=std::min(179.,finite_number(o["corner_angle"],options.corner_angle,0,true));
            } else if (stage.is_rounding()) {
                auto& options=std::get<CornerRoundingOptions>(stage.options);
                options.chord_tolerance=finite_number(o["chord_tolerance"],options.chord_tolerance);
                options.maximum_deviation=finite_number(o["maximum_deviation"],options.maximum_deviation);
            } else if (stage.is_noise()) {
                auto& options=std::get<NoiseOptions>(stage.options);
                options.tolerance=finite_number(o["tolerance"],options.tolerance);
            } else if (auto* collinear=std::get_if<CollinearOptions>(&stage.options)) {
                collinear->tolerance=finite_number(o["tolerance"],collinear->tolerance);
            } else {
                auto& options=std::get<AdaptiveOptions>(stage.options);
                options.tolerance=finite_number(o["tolerance"],options.tolerance);
            }
            break;
        }
    }
    return stages;
}

void validate_stage(const FilterStage& stage) {
    std::visit([](const auto& options) { validate_options(options); },stage.options);
}

QString normalized_origin(const QString& origin) {
    const QStringList allowed{"Left Bottom","Right Bottom","Left Top","Right Top"};
    return allowed.contains(origin) ? origin : QString("Left Bottom");
}

QJsonObject config_to_json(const AppConfig& c) {
    const auto& u=c.ui;
    return {
        {"filtering",QJsonObject{{"pipeline",stages_to_json(c.stages)}}},
        {"dialogs",QJsonObject{{"gcode_import_dir",c.import_dir},{"gcode_export_dir",c.export_dir}}},
        {"ui",QJsonObject{{"antialiasing",u.antialiasing},
            {"toolpath_min_color",u.toolpath_min_color},{"toolpath_max_color",u.toolpath_max_color},
            {"deviation_red_at",u.deviation_red_at},
            {"double_click_selection_length",u.double_click_selection_length},
            {"toolpath_min_intensity",u.toolpath_min_intensity},{"toolpath_max_intensity",u.toolpath_max_intensity},
            {"sprite_color",u.sprite_color},{"sprite_size_px",u.sprite_size_px},
            {"material_block_color",u.material_block_color},{"origin_position",u.origin_position}}}
    };
}

AppConfig config_from_json(const QJsonObject& object) {
    AppConfig c;
    const auto filtering=object["filtering"].toObject();
    const auto dialogs=object["dialogs"].toObject(),ui=object["ui"].toObject();
    if (filtering.contains("pipeline")) { c.stages=stages_from_json(filtering["pipeline"].toArray()); }
    c.import_dir=dialogs["gcode_import_dir"].toString();
    c.export_dir=dialogs["gcode_export_dir"].toString();
    auto& u=c.ui;
    const int aa=ui["antialiasing"].toInt(8);
    const double length=std::clamp(finite_number(ui["double_click_selection_length"],u.double_click_selection_length,0,true),
                                   UiConfig::min_selection_length,UiConfig::max_selection_length);
    u.double_click_selection_length=std::round(length*100.)/100.;
    if (QSet<int>{0,2,4,8,16,32}.contains(aa)) { u.antialiasing=aa; }
    u.toolpath_min_color=color(ui["toolpath_min_color"],u.toolpath_min_color);
    const double red_at=std::clamp(finite_number(ui["deviation_red_at"],u.deviation_red_at,0,true),
        min_deviation_scale_mm,UiConfig::max_deviation_scale);
    u.deviation_red_at=std::round(red_at*10000.)/10000.;
    u.toolpath_max_color=color(ui["toolpath_max_color"],u.toolpath_max_color);
    u.sprite_color=color(ui["sprite_color"],u.sprite_color);
    u.material_block_color=color(ui["material_block_color"],u.material_block_color);
    u.toolpath_min_intensity=std::clamp(finite_number(ui["toolpath_min_intensity"],1,-std::numeric_limits<double>::infinity()),0.,1.);
    u.toolpath_max_intensity=std::clamp(finite_number(ui["toolpath_max_intensity"],1,-std::numeric_limits<double>::infinity()),0.,1.);
    u.sprite_size_px=std::clamp(finite_number(ui["sprite_size_px"],4,-std::numeric_limits<double>::infinity()),1.,32.);
    u.origin_position=normalized_origin(ui["origin_position"].toString());
    return c;
}

AppConfig load_config(const QString& filename) {
    QFile file(filename);
    if (!file.open(QIODevice::ReadOnly)) { return {}; }
    const auto json=QJsonDocument::fromJson(file.readAll());
    return json.isObject() ? config_from_json(json.object()) : AppConfig{};
}

void save_config(const QString& filename,const AppConfig& config) {
    if (!QDir().mkpath(QFileInfo(filename).absolutePath())) { throw std::runtime_error("Cannot create the settings directory."); }
    // Keep an untouched copy before the first rewrite of settings that
    // contain user-defined inline profiles. Only .prp files are interpreted.
    QFile previous(filename);
    if (previous.exists()) {
        if (!previous.open(QIODevice::ReadOnly)) { throw std::runtime_error("Cannot read existing settings."); }
        const auto bytes=previous.readAll();
        previous.close();
        if (!QJsonDocument::fromJson(bytes).object()["gcode_profiles"].toArray().isEmpty()) {
            auto backup=filename+".bak";
            for (int i=1;QFileInfo::exists(backup);++i) { backup=filename+".bak."+QString::number(i); }
            write_file_atomically(backup,bytes);
        }
    }
    write_file_atomically(filename,QJsonDocument(config_to_json(config)).toJson(QJsonDocument::Indented));
}

QString default_config_path() {
    return QDir(QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation)).filePath("config.json");
}
} // namespace pathrefine
