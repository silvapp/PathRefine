#include "filter_editor.hpp"
#include <QGridLayout>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>

namespace pathrefine {
namespace {

QPainterPath stage_symbol(const FilterStage& stage) {
    QPainterPath path;
    const auto node=[&](qreal x,qreal y) { path.addEllipse(QPointF(x,y),2,2); };
    if (stage.is_detector()) {
        path.moveTo(20,18);
        path.lineTo(6,18);
        path.moveTo(5.2,16.4);
        path.lineTo(15,3);
        path.arcMoveTo(-4,10,16,16,0);
        path.arcTo(-4,10,16,16,0,54);
        node(4,18);
    } else if (stage.is_rounding()) {
        path.moveTo(4,6);
        path.lineTo(4,8);
        path.cubicTo(4,14,8,18,14,18);
        path.lineTo(16,18);
        node(4,4);
        node(18,18);
    } else if (stage.is_noise()) {
        path.moveTo(5,17);
        path.cubicTo(13,17,9,5,17,5);
        node(3,17);
        node(19,5);
    } else if (std::holds_alternative<AdaptiveOptions>(stage.options)) {
        path.moveTo(3.9,15.2);
        path.lineTo(7.1,8.8);
        path.moveTo(10,7);
        path.lineTo(12,7);
        path.moveTo(14.9,8.8);
        path.lineTo(18.1,15.2);
        node(3,17);
        node(8,7);
        node(14,7);
        node(19,17);
    } else {
        path.moveTo(4.6,15.8);
        path.lineTo(9.4,12.2);
        path.moveTo(12.6,9.8);
        path.lineTo(17.4,6.2);
        node(3,17);
        node(11,11);
        node(19,5);
    }
    return path;
}

class StageSwitch final : public QCheckBox {
public:
    StageSwitch(const FilterStage& stage,QWidget* parent)
        : QCheckBox(stage.label(),parent),symbol_(stage_symbol(stage)) {
        setObjectName("enabled");
        setChecked(stage.enabled);
        setCursor(Qt::PointingHandCursor);
        setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
        setFixedHeight(26);
        setAttribute(Qt::WA_Hover);
        setFocusPolicy(Qt::TabFocus);
    }

protected:
    bool hitButton(const QPoint& pos) const override { return rect().contains(pos); }

    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        const auto accent=palette().highlight().color();
        const auto muted=palette().placeholderText().color();
        painter.setPen(QPen(isChecked() ? accent : muted,1.6,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
        painter.drawPath(symbol_.translated(0,2));

        auto title=font();
        title.setPixelSize(13);
        title.setWeight(QFont::DemiBold);
        painter.setFont(title);
        painter.setPen(isChecked() || underMouse() ? palette().windowText().color() : muted);
        painter.drawText(rect().adjusted(32,0,-40,0),Qt::AlignLeft|Qt::AlignVCenter,text());

        const QRectF track(width()-32,4,32,18);
        auto fill=isChecked() ? accent : palette().mid().color();
        if (isEnabled() && underMouse()) {
            fill=fill.lightness()<128 ? fill.lighter(120) : fill.darker(110);
        }
        painter.setPen(Qt::NoPen);
        painter.setBrush(fill);
        painter.drawRoundedRect(track,9,9);
        painter.setBrush(isChecked() ? palette().highlightedText() : palette().windowText());
        const qreal radius=isDown() ? 5 : 6;
        painter.drawEllipse(track.center()+QPointF(isChecked() ? 7 : -7,0),radius,radius);
        if (hasFocus()) {
            painter.setBrush(Qt::NoBrush);
            painter.setPen(QPen(accent,1,Qt::DashLine));
            painter.drawRoundedRect(rect().adjusted(27,1,-37,-1),4,4);
        }
    }
private:
    QPainterPath symbol_;
};

class ParameterEdit final : public QLineEdit {
public:
    ParameterEdit(double value,QString unit,QWidget* parent)
        : QLineEdit(QString::number(value,'g',15),parent),unit_(std::move(unit)) {
        setAlignment(Qt::AlignRight);
        setFixedWidth(116);
        setTextMargins(0,0,26,0);
    }

protected:
    void paintEvent(QPaintEvent* event) override {
        QLineEdit::paintEvent(event);
        QPainter painter(this);
        auto unit_font=font();
        unit_font.setPixelSize(12);
        painter.setFont(unit_font);
        painter.setPen(palette().placeholderText().color());
        painter.drawText(QRect(width()-30,0,28,height()),Qt::AlignLeft|Qt::AlignVCenter,unit_);
    }

private:
    QString unit_;
};

} // namespace

FilterEditor::FilterEditor(FilterStage stage,QWidget* parent) : QWidget(parent),stage_(std::move(stage)) {
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
    auto* layout=new QGridLayout(this);
    layout->setContentsMargins(20,16,20,16);
    layout->setSpacing(10);
    layout->setColumnStretch(0,1);
    enabled_=new StageSwitch(stage_,this);
    layout->addWidget(enabled_,0,0,1,2);
    const auto field=[&](const QString& key,const QString& caption,double value,const QString& unit,const QString& tip) {
        auto* label=new QLabel(caption,this);
        label->setProperty("muted",true);
        label->setToolTip(tip);
        auto* edit=new ParameterEdit(value,unit,this);
        edit->setObjectName(key);
        edit->setAccessibleName(caption+" ("+unit+")");
        edit->setToolTip(tip);
        label->setBuddy(edit);
        fields_[key]=edit;
        const int row=layout->rowCount();
        layout->addWidget(label,row,0);
        layout->addWidget(edit,row,1);
        connect(edit,&QLineEdit::textEdited,this,&FilterEditor::edited);
    };
    if (stage_.is_detector()) {
        const auto& o=std::get<CornerDetectionOptions>(stage_.options);
        field("outline_tolerance","Outline tolerance",o.outline_tolerance,"mm",
            "Simplification tolerance for measuring turns. Set to zero to use every input vertex.");
        field("corner_angle","Minimum angle",o.corner_angle,QStringLiteral("\u00b0"),
            "Later filters preserve turns at or above this angle. Smaller values protect more vertices.");
    } else if (stage_.is_rounding()) {
        const auto& o=std::get<CornerRoundingOptions>(stage_.options);
        field("maximum_deviation","Maximum deviation",o.maximum_deviation,"mm",
            "Round distinct bends that Corner detection leaves unprotected. "
            "Limit deviation from the full input path. Zero bypasses rounding.");
        field("chord_tolerance","Chord tolerance",o.chord_tolerance,"mm",
            "Smaller values add points. Larger values allow fewer points. Zero uses automatic sampling.");
    } else if (stage_.is_noise()) {
        const auto& o=std::get<NoiseOptions>(stage_.options);
        field("tolerance","Noise allowance",o.tolerance,"mm",
            "Maximum fitted curve deviation from the input. Long straight moves stay linear.");
    } else if (const auto* o=std::get_if<CollinearOptions>(&stage_.options)) {
        field("tolerance","Collinear tolerance",o->tolerance,"mm",
            "Maximum distance from a removed point to its replacement chord. Zero bypasses the filter.");
    } else {
        field("tolerance","Path tolerance",std::get<AdaptiveOptions>(stage_.options).tolerance,"mm",
            "Maximum chord deviation from the fitted B-spline or input polyline. Zero bypasses the filter.");
    }
    connect(enabled_,&QCheckBox::toggled,this,[this] { sync_fields(); emit edited(); });
    sync_fields();
}

void FilterEditor::sync_fields() {
    for (auto* edit : fields_) { edit->setEnabled(enabled_->isChecked()); }
}

FilterStage FilterEditor::read_stage() {
    auto result=stage_; result.enabled=enabled_->isChecked();
    if (!result.enabled) { return result; }
    const auto number=[&](const QString& key,bool positive=false) {
        auto* edit=fields_[key]; bool ok=false;
        const double value=edit->text().trimmed().replace(',','.').toDouble(&ok);
        const bool valid=ok && std::isfinite(value) && (positive ? value>0 : value>=0);
        if (!valid) {
            const auto constraint=positive ? " must be greater than zero." : " must be zero or greater.";
            throw std::invalid_argument((edit->accessibleName()+constraint).toStdString());
        }
        return value;
    };
    if (result.is_detector()) {
        auto& o=std::get<CornerDetectionOptions>(result.options);
        o.outline_tolerance=number("outline_tolerance");
        const double angle=number("corner_angle",true);
        o.corner_angle=std::min(179.,angle);
        if (angle>179.) { fields_["corner_angle"]->setText("179"); }
    } else if (result.is_rounding()) {
        auto& o=std::get<CornerRoundingOptions>(result.options);
        o.maximum_deviation=number("maximum_deviation");
        o.chord_tolerance=number("chord_tolerance");
    } else if (result.is_noise()) {
        auto& o=std::get<NoiseOptions>(result.options);
        o.tolerance=number("tolerance");
    } else if (auto* collinear=std::get_if<CollinearOptions>(&result.options)) {
        collinear->tolerance=number("tolerance");
    } else {
        auto& o=std::get<AdaptiveOptions>(result.options);
        o.tolerance=number("tolerance");
    }
    validate_stage(result); stage_=result;
    return result;
}

} // namespace pathrefine
