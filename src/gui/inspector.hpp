#pragma once

#include "core/document.hpp"
#include "filter_editor.hpp"
#include "origin_picker.hpp"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QPushButton>
#include <QStackedWidget>

namespace pathrefine {

class Inspector final : public QWidget {
public:
    Inspector(const AppConfig& config);
    void show_settings(bool visible);
    void update_summary(const Document& document, const PathMetrics& source, const PathMetrics& current);
    void update_stage_count();
    std::vector<FilterStage> read_stages() const;

    std::vector<FilterEditor*> editors;
    QPushButton *apply, *close_settings;
    QPushButton* configure_gcode;
    QComboBox* aa;
    QLabel* aa_status;
    QDoubleSpinBox *selection_length, *sprite_size;
    OriginPicker* origin;
    QPushButton *minimum_color, *maximum_color, *sprite_color, *material_color;
    QCheckBox *show_material, *show_origin, *show_toolpath, *show_rapids, *show_points;
    QCheckBox *show_spline_spans, *show_detected_corners, *show_comb, *show_deviation;
    QPushButton *comb_outward, *calculate_comb;
    QDoubleSpinBox *comb_scale, *comb_spacing, *deviation_red_at;
    QWidget* deviation_row;
    QLabel* deviation_pending;

private:
    QWidget* filters_page(const AppConfig& config);
    QWidget* layers_page(const UiConfig& ui);
    QWidget* inspect_page(const UiConfig& ui);
    QWidget* settings_page(const AppConfig& config);

    QStackedWidget* stack_;
    QLabel *stage_count_, *points_, *length_, *shortest_;
    QFormLayout* timings_;
};

} // namespace pathrefine
