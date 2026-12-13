#pragma once

#include <QFrame>

class QPushButton;

namespace pathrefine {

class TitleBar final : public QFrame {
public:
    static constexpr int height_px=32;
    explicit TitleBar(QWidget& owner);

    QPushButton *minimize, *maximize, *close_window;

protected:
    bool eventFilter(QObject* watched,QEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;

private:
    QWidget* border_;
    QPoint drag_start_;
};

} // namespace pathrefine
