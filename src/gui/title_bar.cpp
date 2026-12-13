#include "title_bar.hpp"
#include "theme.hpp"

#include <QApplication>
#include <QHBoxLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPushButton>
#include <QWindow>

namespace pathrefine {
namespace {

// Only the thin outer rim intercepts input. The window manager performs the resize.
class ResizeBorder final : public QWidget {
public:
    explicit ResizeBorder(QWidget& owner) : QWidget(&owner) {
        setMouseTracking(true);
    }

protected:
    void resizeEvent(QResizeEvent*) override {
        constexpr int rim=5;
        setMask(QRegion(rect())-rect().adjusted(rim,rim,-rim,-rim));
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        const auto edges=edges_at(event->pos());
        if (edges==Qt::LeftEdge || edges==Qt::RightEdge) { setCursor(Qt::SizeHorCursor); }
        else if (edges==Qt::TopEdge || edges==Qt::BottomEdge) { setCursor(Qt::SizeVerCursor); }
        else if (edges.testFlag(Qt::LeftEdge)==edges.testFlag(Qt::TopEdge)) { setCursor(Qt::SizeFDiagCursor); }
        else { setCursor(Qt::SizeBDiagCursor); }
    }

    void mousePressEvent(QMouseEvent* event) override {
        if (event->button()==Qt::LeftButton) {
            window()->windowHandle()->startSystemResize(edges_at(event->pos()));
        }
    }

private:
    Qt::Edges edges_at(QPoint point) const {
        constexpr int corner=10;
        Qt::Edges edges;
        if (point.x()<corner) { edges|=Qt::LeftEdge; }
        if (point.x()>=width()-corner) { edges|=Qt::RightEdge; }
        if (point.y()<corner) { edges|=Qt::TopEdge; }
        if (point.y()>=height()-corner) { edges|=Qt::BottomEdge; }
        return edges;
    }
};

} // namespace

TitleBar::TitleBar(QWidget& owner) : QFrame(&owner),border_(new ResizeBorder(owner)) {
    setObjectName("titleBar");
    setFixedHeight(height_px);
    auto* layout=new QHBoxLayout(this);
    layout->setContentsMargins(0,0,0,0);
    layout->setSpacing(0);
    auto* caption=new QLabel(owner.windowTitle());
    caption->setObjectName("windowTitle");
    caption->setAlignment(Qt::AlignCenter);
    caption->setAttribute(Qt::WA_TransparentForMouseEvents);
    connect(&owner,&QWidget::windowTitleChanged,caption,&QLabel::setText);

    minimize=action_button("minimizeWindow",{},"minus","Minimize");
    maximize=action_button("maximizeWindow",{},"maximize","Maximize");
    maximize->setCheckable(true);
    close_window=action_button("closeWindow",{},"close","Close");
    constexpr int button_width=44;
    layout->addSpacing(3*button_width);
    layout->addWidget(caption,1);
    for (auto* button : {minimize,maximize,close_window}) {
        button->setFixedSize(button_width,height_px);
        button->setFocusPolicy(Qt::NoFocus);
        button->setCursor(Qt::ArrowCursor);
        layout->addWidget(button);
    }
    owner.installEventFilter(this);
}

bool TitleBar::eventFilter(QObject* watched,QEvent* event) {
    if (watched==window()) {
        if (event->type()==QEvent::Resize) {
            border_->setGeometry(window()->rect());
            border_->raise();
        } else if (event->type()==QEvent::WindowStateChange) {
            const bool maximized=window()->isMaximized();
            maximize->setChecked(maximized);
            maximize->setToolTip(maximized ? "Restore" : "Maximize");
            maximize->setAccessibleName(maximize->toolTip());
            border_->setVisible(!maximized && !window()->isFullScreen());
        }
    }
    return QFrame::eventFilter(watched,event);
}

void TitleBar::mousePressEvent(QMouseEvent* event) {
    if (event->button()==Qt::LeftButton) { drag_start_=event->pos(); }
}

void TitleBar::mouseMoveEvent(QMouseEvent* event) {
    if (event->buttons().testFlag(Qt::LeftButton)
        && (event->pos()-drag_start_).manhattanLength()>=QApplication::startDragDistance()) {
        window()->windowHandle()->startSystemMove();
    }
}

void TitleBar::mouseDoubleClickEvent(QMouseEvent* event) {
    if (event->button()==Qt::LeftButton) { maximize->click(); }
}

} // namespace pathrefine
