#pragma once

#include "core/config.hpp"
#include <QCheckBox>
#include <QLineEdit>
#include <QWidget>

namespace pathrefine {

class FilterEditor final : public QWidget {
    Q_OBJECT
public:
    explicit FilterEditor(FilterStage stage,QWidget* parent=nullptr);
    FilterStage read_stage();
    bool is_checked() const { return enabled_->isChecked(); }
signals:
    void edited();
private:
    void sync_fields();
    FilterStage stage_;
    QCheckBox* enabled_;
    QMap<QString,QLineEdit*> fields_;
};

} // namespace pathrefine
