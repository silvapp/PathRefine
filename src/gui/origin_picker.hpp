#pragma once

#include <QWidget>

namespace pathrefine {

class OriginPicker final : public QWidget {
    Q_OBJECT
public:
    explicit OriginPicker(QString position,QWidget* parent=nullptr);
    void set_position(const QString& position);
signals:
    void position_changed(QString position);
protected:
    void paintEvent(QPaintEvent*) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void leaveEvent(QEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
private:
    QString position_,hovered_;
};

} // namespace pathrefine
