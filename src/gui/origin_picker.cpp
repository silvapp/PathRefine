#include "origin_picker.hpp"
#include "core/config.hpp"

#include <QKeyEvent>
#include <QLineF>
#include <QMap>
#include <QMouseEvent>
#include <QPainter>
#include <limits>

namespace pathrefine {
namespace {

const QPointF bottom_left(14,34),bottom_right(84,69),top_left(56,13),top_right(126,48);
const QMap<QString,QPointF> corners{
    {"Left Bottom",bottom_left},{"Right Bottom",bottom_right},
    {"Left Top",top_left},{"Right Top",top_right}
};

QString nearest_corner(QPointF position) {
    QString nearest;
    auto best=std::numeric_limits<qreal>::infinity();
    for (const auto& [name,point] : corners.asKeyValueRange()) {
        const auto distance=QLineF(position,point).length();
        if (distance<best) { best=distance; nearest=name; }
    }
    return nearest;
}

} // namespace

OriginPicker::OriginPicker(QString position,QWidget* parent) : QWidget(parent) {
    setObjectName("originPicker");
    setFixedSize(140,92);
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    setCursor(Qt::PointingHandCursor);
    setAccessibleName("Material block origin");
    setToolTip("Click a corner or use the arrow keys to set the material origin.");
    set_position(position);
}

void OriginPicker::set_position(const QString& position) {
    const auto normalized=normalized_origin(position);
    if (normalized==position_) { return; }
    position_=normalized;
    setAccessibleDescription(position_+". "+toolTip());
    update();
    emit position_changed(position_);
}

void OriginPicker::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    const auto accent=palette().highlight().color();
    const auto outline=palette().placeholderText().color();
    const QPointF depth(0,11);
    painter.setPen(QPen(outline,1));
    painter.setBrush(palette().button());
    painter.drawPolygon(QPolygonF{bottom_left,bottom_right,bottom_right+depth,bottom_left+depth});
    painter.setBrush(palette().mid());
    painter.drawPolygon(QPolygonF{bottom_right,top_right,top_right+depth,bottom_right+depth});
    painter.setBrush(palette().alternateBase());
    painter.drawPolygon(QPolygonF{bottom_left,top_left,top_right,bottom_right});

    auto grid=outline;
    grid.setAlpha(70);
    painter.setPen(grid);
    for (int i=1;i<5;++i) {
        const auto offset=(bottom_right-bottom_left)*i/5;
        painter.drawLine(bottom_left+offset,top_left+offset);
    }
    for (int i=1;i<3;++i) {
        const auto offset=(top_left-bottom_left)*i/3;
        painter.drawLine(bottom_left+offset,bottom_right+offset);
    }

    for (const auto& [name,point] : corners.asKeyValueRange()) {
        if (name==position_) {
            painter.setBrush(palette().window());
            painter.setPen(QPen(accent,1.3));
            painter.drawEllipse(point,10.5,10.5);
            painter.setPen(Qt::NoPen);
            painter.setBrush(accent);
            painter.drawEllipse(point,7.,7.);
            painter.setBrush(palette().highlightedText());
            painter.drawEllipse(point,2.4,2.4);
        } else {
            const bool hovered=name==hovered_;
            const qreal radius=hovered ? 6 : 5;
            painter.setPen(QPen(hovered ? accent : outline,1.8));
            painter.setBrush(palette().base());
            painter.drawEllipse(point,radius,radius);
        }
    }
    if (hasFocus()) {
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(accent,1,Qt::DashLine));
        painter.drawRoundedRect(rect().adjusted(1,1,-1,-1),6,6);
    }
}

void OriginPicker::mousePressEvent(QMouseEvent* event) {
    if (event->button()!=Qt::LeftButton) { QWidget::mousePressEvent(event); return; }
    setFocus(Qt::MouseFocusReason);
    set_position(nearest_corner(event->position()));
    event->accept();
}

void OriginPicker::mouseMoveEvent(QMouseEvent* event) {
    const auto nearest=nearest_corner(event->position());
    if (hovered_!=nearest) { hovered_=nearest; update(); }
}

void OriginPicker::leaveEvent(QEvent* event) {
    hovered_.clear();
    update();
    QWidget::leaveEvent(event);
}

void OriginPicker::keyPressEvent(QKeyEvent* event) {
    auto position=position_;
    switch (event->key()) {
    case Qt::Key_Left: position.replace("Right","Left"); break;
    case Qt::Key_Right: position.replace("Left","Right"); break;
    case Qt::Key_Up: position.replace("Bottom","Top"); break;
    case Qt::Key_Down: position.replace("Top","Bottom"); break;
    default: QWidget::keyPressEvent(event); return;
    }
    set_position(position); event->accept();
}

} // namespace pathrefine
