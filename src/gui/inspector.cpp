#include "inspector.hpp"
#include "core/path_deviation.hpp"
#include "scene.hpp"
#include "theme.hpp"

#include <QButtonGroup>
#include <QScrollArea>
#include <QVBoxLayout>

namespace pathrefine {
namespace {

QLabel* label(const QString& text, const char* role="muted") {
    auto* widget=new QLabel(text);
    widget->setProperty(role,true);
    return widget;
}

QVBoxLayout* column(QWidget* parent, int padding=0, int gap=0) {
    auto* layout=new QVBoxLayout(parent);
    layout->setContentsMargins(padding,padding,padding,padding);
    layout->setSpacing(gap);
    return layout;
}

QScrollArea* scroll_page(QWidget* content) {
    auto* scroll=new QScrollArea;
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    scroll->setWidgetResizable(true);
    scroll->setWidget(content);
    scroll->viewport()->setBackgroundRole(QPalette::Window);
    return scroll;
}

QHBoxLayout* row(QVBoxLayout* parent, QWidget* left, QWidget* right) {
    if (auto* text=qobject_cast<QLabel*>(left)) {
        text->setBuddy(right);
        if (right->accessibleName().isEmpty()) { right->setAccessibleName(text->text()); }
    }
    auto* line=new QHBoxLayout;
    line->setSpacing(10);
    line->addWidget(left,1);
    line->addWidget(right);
    parent->addLayout(line);
    return line;
}

QCheckBox* toggle(const QString& name, const QString& text, bool checked=false) {
    auto* box=new QCheckBox(text);
    box->setObjectName(name);
    box->setChecked(checked);
    box->setMinimumHeight(28);
    box->setCursor(Qt::PointingHandCursor);
    return box;
}

class Measurement final : public QDoubleSpinBox {
public:
    Measurement(const QString& name, double value, int precision, const QString& unit, double minimum, double maximum) {
        setObjectName(name);
        setDecimals(precision);
        setRange(minimum,maximum);
        setValue(value);
        setSingleStep(precision==4 ? .001 : 1);
        setKeyboardTracking(false);
        setButtonSymbols(NoButtons);
        setAlignment(Qt::AlignRight);
        setFixedWidth(134);
        setSuffix(" "+unit);
    }

protected:
    QValidator::State validate(QString& input, int& position) const override {
        input=normalize(input);
        return QDoubleSpinBox::validate(input,position);
    }

    double valueFromText(const QString& input) const override {
        return QDoubleSpinBox::valueFromText(normalize(input));
    }

private:
    QString normalize(QString input) const {
        const auto decimal=locale().decimalPoint();
        return input.replace(".",decimal).replace(",",decimal);
    }
};

QComboBox* choice(const QString& name) {
    auto* combo=new QComboBox;
    combo->setObjectName(name);
    combo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    combo->setMinimumContentsLength(8);
    combo->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
    return combo;
}

} // namespace

Inspector::Inspector(const AppConfig& config) {
    setObjectName("inspector");
    setFixedWidth(350);
    auto* root=column(this);
    stack_=new QStackedWidget;
    root->addWidget(stack_);

    auto* tools=new QWidget;
    auto* layout=column(tools);
    auto* tabs=new QHBoxLayout;
    tabs->setSpacing(0);
    layout->addLayout(tabs);
    layout->addWidget(divider());
    auto* pages=new QStackedWidget;
    layout->addWidget(pages);
    auto* group=new QButtonGroup(this);
    const auto tab=[&](QString text,QWidget* page) {
        const auto id=text.toLower();
        auto* button=action_button(id+"Tab",text,id);
        button->setProperty("tab",true);
        button->setCheckable(true);
        const int index=pages->addWidget(page);
        group->addButton(button,index);
        tabs->addWidget(button,1);
        button->setChecked(index==0);
    };
    tab("Filters",filters_page(config));
    tab("Layers",scroll_page(layers_page(config.ui)));
    tab("Inspect",scroll_page(inspect_page(config.ui)));
    connect(group,&QButtonGroup::idClicked,pages,&QStackedWidget::setCurrentIndex);
    stack_->addWidget(tools);
    stack_->addWidget(settings_page(config));
}

QWidget* Inspector::filters_page(const AppConfig& config) {
    auto* page=new QWidget;
    auto* layout=column(page);
    auto* body=new QWidget;
    auto* stages=column(body);
    stage_count_=label({});
    stage_count_->setObjectName("enabledCount");
    auto* heading=row(stages,label("Filter pipeline","title"),stage_count_);
    heading->setContentsMargins(20,21,20,7);
    for (const auto& stage : config.stages) {
        if (!editors.empty()) { stages->addWidget(divider()); }
        auto* editor=new FilterEditor(stage);
        editors.push_back(editor);
        stages->addWidget(editor);
    }
    update_stage_count();
    stages->addStretch();
    layout->addWidget(scroll_page(body),1);
    layout->addWidget(divider());
    auto* actions=new QHBoxLayout;
    actions->setContentsMargins(20,16,20,16);
    apply=action_button("filterToolpath","Apply filters","play","Run the pipeline on the source path (Ctrl+Enter)");
    apply->setProperty("primary",true);
    actions->addWidget(apply);
    layout->addLayout(actions);
    return page;
}

void Inspector::update_stage_count() {
    int count=0;
    for (auto* editor : editors) { count+=editor->is_checked(); }
    stage_count_->setText(QString("%1 enabled").arg(count));
}

std::vector<FilterStage> Inspector::read_stages() const {
    std::vector<FilterStage> stages;
    for (auto* editor : editors) { stages.push_back(editor->read_stage()); }
    return stages;
}

QWidget* Inspector::layers_page(const UiConfig& ui) {
    auto* page=new QWidget;
    auto* layout=column(page,20,8);
    const auto swatch=[layout](const QString& name,const QString& title) {
        auto* button=new QPushButton;
        button->setObjectName(name);
        button->setAccessibleName(title);
        button->setCursor(Qt::PointingHandCursor);
        button->setFixedSize(134,30);
        row(layout,label(title),button);
        return button;
    };
    const Visibility defaults;
    layout->addWidget(label("Path layers","title"));
    layout->addWidget(show_toolpath=toggle("showToolpath","Toolpath",defaults.toolpath));
    layout->addWidget(show_rapids=toggle("showRapids","Rapid moves",defaults.rapids));
    layout->addWidget(show_points=toggle("showPoints","Points",defaults.points));
    layout->addWidget(show_detected_corners=toggle("showDetectedCorners","Detected corners",defaults.detected_corners));
    show_detected_corners->setToolTip("Show red markers from the last successful corner detection.");
    layout->addWidget(show_spline_spans=toggle("showSplineSpans","B-spline spans"));
    show_spline_spans->setToolTip("Color each spline span between knots. Path deviation takes precedence.");
    layout->addWidget(divider());
    layout->addWidget(label("APPEARANCE","caption"));
    minimum_color=swatch("minimumColor","Minimum Z");
    maximum_color=swatch("maximumColor","Maximum Z");
    sprite_color=swatch("spriteColor","Points");
    sprite_size=new Measurement("spriteSize",ui.sprite_size_px,1,"px",1,32);
    sprite_size->setSingleStep(.5);
    row(layout,label("Point size"),sprite_size);
    layout->addWidget(divider());
    layout->addWidget(label("WORKPIECE","caption"));
    layout->addWidget(show_material=toggle("showMaterial","Material block",defaults.material));
    material_color=swatch("materialColor","Block color");
    layout->addWidget(show_origin=toggle("showOrigin","Origin",defaults.origin));
    origin=new OriginPicker(ui.origin_position);
    row(layout,label("Origin position"),origin);
    layout->addStretch();
    return page;
}

QWidget* Inspector::inspect_page(const UiConfig& ui) {
    auto* page=new QWidget;
    auto* layout=column(page,20,12);
    layout->addWidget(label("Path summary","title"));
    row(layout,label("Points"),points_=new QLabel);
    row(layout,label("Cutting length"),length_=new QLabel);
    row(layout,label("Shortest edge"),shortest_=new QLabel);
    layout->addWidget(divider());

    layout->addWidget(show_deviation=toggle("showPathDeviation","Path deviation"));
    show_deviation->setToolTip("Compare each cutting move with its original imported run.");
    deviation_pending=label("Measuring…");
    deviation_pending->setObjectName("deviationPending");
    layout->addWidget(deviation_pending);
    deviation_pending->hide();
    deviation_row=new QWidget;
    auto* deviation=column(deviation_row,0,9);
    deviation_red_at=new Measurement("deviationRedAt",ui.deviation_red_at,4,"mm",min_deviation_scale_mm,UiConfig::max_deviation_scale);
    row(deviation,label("Deviation range"),deviation_red_at);
    auto* ramp=new QFrame;
    ramp->setObjectName("ramp");
    ramp->setFixedHeight(7);
    deviation->addWidget(ramp);
    auto* legend=new QHBoxLayout;
    auto* half=label({});
    auto* limit=label({});
    legend->addWidget(label("0 mm"),1);
    legend->addWidget(half,1,Qt::AlignCenter);
    legend->addWidget(limit,1,Qt::AlignRight);
    deviation->addLayout(legend);
    const auto update_legend=[half,limit](double value) {
        half->setText(half->locale().toString(value*.5,'g',10)+" mm");
        limit->setText(limit->locale().toString(value,'g',10)+" mm");
    };
    update_legend(deviation_red_at->value());
    connect(deviation_red_at,&QDoubleSpinBox::valueChanged,this,update_legend);
    layout->addWidget(deviation_row);
    deviation_row->hide();

    layout->addWidget(divider());
    layout->addWidget(show_comb=toggle("showCurvatureComb","Curvature comb"));
    show_comb->setEnabled(false);
    auto* direction=new QButtonGroup(page);
    auto* inward=action_button("combInward","Inward",{},"Point toward the local center of curvature.");
    comb_outward=action_button("combOutward","Outward",{},"Point away from the local center of curvature.");
    for (auto* button : {inward,comb_outward}) {
        button->setCheckable(true);
        direction->addButton(button);
    }
    comb_outward->setChecked(true);
    row(layout,label("Direction"),inward)->addWidget(comb_outward);
    comb_scale=new Measurement("combScale",100,3,QStringLiteral("mm\u00b2"),.001,1e6);
    comb_spacing=new Measurement("combSpacing",1,3,"mm",.001,1e6);
    comb_spacing->setSingleStep(.1);
    row(layout,label("Scale"),comb_scale);
    row(layout,label("Spacing"),comb_spacing);
    calculate_comb=action_button("calculateCurvatureComb","Calculate comb","inspect");
    layout->addWidget(calculate_comb);
    layout->addWidget(divider());
    layout->addWidget(label("FILTER TIMINGS","caption"));
    timings_=new QFormLayout;
    timings_->setVerticalSpacing(8);
    timings_->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    layout->addLayout(timings_);
    layout->addStretch();
    return page;
}

void Inspector::update_summary(const Document& document, const PathMetrics& source, const PathMetrics& current) {
    const bool empty=document.empty();
    points_->setText(empty ? "—" : QString("%L1 → %L2").arg(source.points).arg(current.points));
    length_->setText(empty ? "—" : QString("%L1 mm").arg(current.length,0,'f',2));
    shortest_->setText(empty ? "—" : QString("%L1 mm").arg(current.shortest,0,'g',5));
    while (timings_->rowCount()) { timings_->removeRow(0); }
    for (const auto& key : {"corner_detection","corner_rounding","noise_smoothing","spline_adaptive","adaptive_resampling","collinear_filter"}) {
        const auto it=document.timings.constFind(key);
        if (it==document.timings.cend()) { continue; }
        auto* time=new QLabel(QString("%L1 ms").arg(it.value()*1000,0,'f',1));
        time->setAlignment(Qt::AlignRight|Qt::AlignVCenter);
        const auto title=it.key()=="spline_adaptive" ? QString("Fitting + resampling") : filter_label(it.key());
        timings_->addRow(label(title),time);
    }
    if (const auto stats=document.rounding_stats()) {
        timings_->addRow(label("CORNER ROUNDING","caption"));
        auto* summary=label(QString("%L1 rounded · %L2 protected · %L3 skipped")
                            .arg(stats->rounded).arg(stats->protected_count).arg(stats->skipped));
        summary->setObjectName("roundingSummary");
        summary->setWordWrap(true);
        timings_->addRow(summary);
        if (stats->protected_count && !stats->rounded && !stats->skipped) {
            auto* hint=label("Corner detection protects every candidate. Raise its minimum angle or turn it off.");
            hint->setWordWrap(true);
            timings_->addRow(hint);
        }
    }
    if (document.timings.isEmpty()) { timings_->addRow(label("No filters applied")); }
    if (document.cached) { timings_->addRow(label("Cached result")); }
}

QWidget* Inspector::settings_page(const AppConfig& config) {
    auto* page=new QWidget;
    auto* layout=column(page);
    close_settings=action_button("closeSettings",{},"close","Close settings");
    close_settings->setProperty("flatAction",true);
    row(layout,label("Settings","title"),close_settings)->setContentsMargins(20,8,12,8);
    layout->addWidget(divider());
    auto* content=new QWidget;
    auto* form=column(content,20,12);
    form->addWidget(label("G-CODE","caption"));
    configure_gcode=action_button("configureGcode","G-code Configurator","chip","Edit recognition and output rules");
    form->addWidget(configure_gcode);
    auto* hint=label("Format detection uses the program contents. Export preserves the source program.");
    hint->setWordWrap(true);
    form->addWidget(hint);
    form->addSpacing(6);
    form->addWidget(divider());
    form->addWidget(label("WORKSPACE","caption"));
    aa=choice("antialiasing");
    for (int samples : {0,2,4,8,16,32}) { aa->addItem(samples ? QString::number(samples)+"×" : "Off",samples); }
    aa->setCurrentIndex(aa->findData(config.ui.antialiasing));
    row(form,label("Antialiasing"),aa);
    aa_status=label({});
    aa_status->setObjectName("antialiasingStatus");
    aa_status->setWordWrap(true);
    form->addWidget(aa_status);
    form->addWidget(divider());
    form->addWidget(label("SELECTION","caption"));
    selection_length=new Measurement("doubleClickSelectionLength",config.ui.double_click_selection_length,2,"mm",
                                     UiConfig::min_selection_length,UiConfig::max_selection_length);
    row(form,label("Double-click length"),selection_length);
    selection_length->setToolTip("The total length is split equally on either side of the double-click.");
    form->addStretch();
    layout->addWidget(scroll_page(content));
    return page;
}

void Inspector::show_settings(bool visible) {
    stack_->setCurrentIndex(visible ? 1 : 0);
}

} // namespace pathrefine
