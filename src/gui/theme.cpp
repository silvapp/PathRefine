#include "theme.hpp"

#include <QApplication>
#include <QFrame>
#include <QLocale>
#include <QPainter>
#include <QPalette>
#include <QPushButton>
#include <QStyleHints>
#include <QSvgRenderer>

static void initialize_icons() { Q_INIT_RESOURCE(icons); }

namespace pathrefine {
namespace {

// All toolbar symbols use a 24-unit grid.
const QMap<QString, QString> symbols{
    {"open", "M3 18V5h7l2 3h8v3 M2 19l3-8h17l-3 8z"},
    {"export", "M12 15V3m-5 5 5-5 5 5 M4 14v6h16v-6"},
    {"settings", "M10 3h4l.6 2.4 2 .9 2.2-1.1 2 3.5-1.9 1.7v3.2l1.9 1.7-2 3.5-2.2-1.1-2 .9L14 21h-4l-.6-2.4-2-.9-2.2 1.1-2-3.5 1.9-1.7v-3.2L3.2 8.7l2-3.5 2.2 1.1 2-.9z M15.4 12a3.4 3.4 0 1 1-6.8 0 3.4 3.4 0 1 1 6.8 0"},
    {"filters", "M3 6h3m5 0h10M3 12h10m5 0h3M3 18h5m5 0h8M6 4h5v4H6z M13 10h5v4h-5z M8 16h5v4H8z"},
    {"layers", "M2 7l10-5 10 5-10 5z M2 12l10 5 10-5 M2 17l10 5 10-5"},
    {"inspect", "M2 13h5l3-9 4 16 3-10 2 3h3"},
    {"play", "M6 4l13 8-13 8z"},
    {"close", "M6 6l12 12M6 18 18 6"},
    {"maximize", "M5 5h14v14H5z"},
    {"restore", "M5 9h10v10H5z M9 9V5h10v10h-4"},
    {"top", "M4 4h16v16H4z M4 9h16"},
    {"front", "M4 4h16v16H4z M4 15h16"},
    {"iso", "M12 2l9 5v10l-9 5-9-5V7z M3 7l9 5 9-5M12 12v10"},
    {"fit", "M8 3H3v5 M16 3h5v5 M3 16v5h5 M21 16v5h-5 M8 8h8v8H8z"},
    {"focus", "M3 9V3h6 M15 3h6v6 M3 15v6h6 M21 15v6h-6 M8 3 3 3l6 6 M15 15l6 6"},
    {"plus", "M5 12h14M12 5v14"},
    {"minus", "M5 12h14"},
    {"undo", "M9 5l-6 6 6 6 M4 11h10q6 0 6 6v2"},
    {"keyboard", "M2 5h20v14H2z M6 9h.2M10 9h.2M14 9h.2M18 9h.2M6 12h.2M10 12h.2M14 12h.2M18 12h.2M8 15h8"},
    {"chip", "M5 5h14v14H5z M9 9h6v6H9z M9 2v3m6-3v3M9 19v3m6-3v3M2 9h3m-3 6h3M19 9h3m-3 6h3"},
};

QPixmap draw_symbol(const QString& name, const QColor& color, bool with_label) {
    const auto svg=QStringLiteral(
        "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 24 24'>"
        "<path d='%1' stroke='%2' fill='%3' stroke-width='1.8' stroke-linecap='round' stroke-linejoin='round'/></svg>")
        .arg(symbols.value(name),color.name(),name=="play" ? color.name() : "none");
    QSvgRenderer renderer(svg.toUtf8());
    QPixmap pixmap(with_label ? 66 : 54,54);
    pixmap.fill(Qt::transparent);
    QPainter painter(&pixmap);
    renderer.render(&painter,QRectF(0,0,54,54));
    return pixmap;
}

} // namespace

void set_button_icons(QWidget& window) {
    const auto palette=window.palette();
    for (auto* button : window.findChildren<QPushButton*>()) {
        const auto name=button->property("symbol").toString();
        if (name.isEmpty()) { continue; }
        const bool on_canvas=button->property("canvas").toBool();
        auto color=palette.color(button->property("primary").toBool() ? QPalette::HighlightedText : QPalette::WindowText);
        if (on_canvas) { color=QColor("#dce3eb"); }
        const bool with_label=!button->text().isEmpty();
        QIcon icon;
        icon.addPixmap(draw_symbol(name,color,with_label));
        icon.addPixmap(draw_symbol(name,palette.color(QPalette::Disabled,QPalette::ButtonText),with_label),QIcon::Disabled);
        if (name=="maximize") {
            icon.addPixmap(draw_symbol("restore",color,false),QIcon::Normal,QIcon::On);
        } else if (button->isCheckable()) {
            icon.addPixmap(draw_symbol(name,palette.highlight().color(),with_label),QIcon::Normal,QIcon::On);
        }
        button->setIcon(icon);
    }
}

QPushButton* action_button(const QString& name, const QString& text, const QString& icon, const QString& tip) {
    auto* button=new QPushButton(text);
    button->setObjectName(name);
    button->setProperty("symbol",icon);
    button->setIconSize({text.isEmpty() ? 18 : 22,18});
    button->setToolTip(tip);
    button->setAccessibleName(text.isEmpty() ? tip : text);
    button->setCursor(Qt::PointingHandCursor);
    if (text.isEmpty()) { button->setFixedSize(34,34); }
    return button;
}

QWidget* divider(bool vertical) {
    auto* line=new QFrame;
    line->setObjectName("divider");
    if (vertical) { line->setFixedSize(1,22); }
    else { line->setFixedHeight(1); }
    return line;
}

void configure_appearance(QApplication& app) {
    // Keep dialogs and displayed values in English regardless of the desktop language.
    QLocale::setDefault(QLocale(QLocale::English,QLocale::UnitedStates));
    app.setAttribute(Qt::AA_DontUseNativeDialogs);
    initialize_icons();
    app.setWindowIcon(QIcon(":/icons/pathrefine.ico"));
    app.setDesktopFileName("pathrefine");
    app.styleHints()->setColorScheme(Qt::ColorScheme::Dark);
    auto font=app.font();
    font.setFamilies({"Inter","Segoe UI","Noto Sans",font.family()});
    font.setPixelSize(13);
    app.setFont(font);

    QPalette p;
    const auto text=QColor("#eff2f5"),muted=QColor("#a4afbd");
    const auto disabled=QColor("#7e8997"),line=QColor("#343d48");
    p.setColor(QPalette::Window,QColor("#1b2027"));
    p.setColor(QPalette::WindowText,text);
    p.setColor(QPalette::Text,text);
    p.setColor(QPalette::Base,QColor("#13171d"));
    p.setColor(QPalette::Button,QColor("#272e37"));
    p.setColor(QPalette::ButtonText,text);
    p.setColor(QPalette::AlternateBase,QColor("#212831"));
    p.setColor(QPalette::PlaceholderText,muted);
    p.setColor(QPalette::Mid,line);
    p.setColor(QPalette::Highlight,QColor("#c1f56a"));
    p.setColor(QPalette::HighlightedText,QColor("#182209"));
    p.setColor(QPalette::Link,p.highlight().color());
    for (auto role : {QPalette::Text,QPalette::WindowText,QPalette::ButtonText}) {
        p.setColor(QPalette::Disabled,role,disabled);
    }
    app.setPalette(p);
    app.setStyleSheet(QStringLiteral(R"css(
        QFrame#divider {background:palette(mid); border:0;}
        QFrame#titleBar {background:#151a20;border:0;}
        QLabel#windowTitle {color:#b4beca;font-size:13px;font-weight:600;}
        QLabel[muted="true"], QLabel#sourceFilename {color:%1;}
        QLabel[caption="true"] {color:%1;font-size:11px;font-weight:600;letter-spacing:1px;}
        QLabel[title="true"] {font-size:17px;font-weight:600;}
        QLabel#brand {font-size:19px;font-weight:700;letter-spacing:-0.6px;}
        QLabel#welcomeTitle {font-size:24px;color:#f1f5f8;font-weight:600;}
        QLabel#welcomeHint {color:#a1adbb;font-size:13px;}
        QLabel#status, QPushButton#processor {font-size:12px;}
        QLabel#enabledCount {font-size:12px;}
        QLabel#deviationPending {color:palette(highlight);}
        QFrame#ramp {border-radius:3px;background:qlineargradient(x1:0,y1:0,x2:1,y2:0,
              stop:0 #00ff00, stop:0.5 #ffff00, stop:1 #ff0000);}
        QPushButton {border:1px solid palette(mid);border-radius:6px;padding:0 12px;
            height:32px;font-weight:600;background:palette(button);}
        QPushButton[flatAction="true"] {background:transparent;border-color:transparent;padding:0 4px;}
        QPushButton:hover {background:#313b46;}
        QPushButton:pressed {background:palette(base);}
        QPushButton:checked {color:palette(highlight);background:palette(alternate-base);}
        QPushButton[primary="true"] {background:palette(highlight);color:palette(highlighted-text);
            border:1px solid transparent;font-size:14px;height:40px;border-radius:7px;}
        QPushButton[primary="true"]:hover {background:#cef88b;}
        QPushButton[primary="true"]:pressed {background:#add858;}
        QPushButton:disabled, QPushButton[primary="true"]:disabled {
            color:%2;background:palette(alternate-base);border-color:palette(mid);}
        QPushButton[tab="true"] {color:%1;border:0;border-bottom:2px solid transparent;
            border-radius:0;padding:0 2px;background:transparent;height:48px;}
        QPushButton[tab="true"]:hover {background:palette(alternate-base);color:palette(window-text);}
        QPushButton[tab="true"]:checked {color:palette(highlight);border-bottom-color:palette(highlight);}
        QFrame#cameraStrip {border:1px solid #39424d;background:#1c222a;border-radius:8px;}
        QLabel#fpsCounter {color:palette(highlight);background:#1c222a;border:1px solid #39424d;
            border-radius:6px;font-size:12px;font-weight:600;}
        QLabel#vsyncNotice {color:palette(window-text);background:#1c222a;border:1px solid #39424d;
            border-radius:6px;padding:0 10px;font-size:12px;}
        QPushButton[canvas="true"] {color:#dce3eb;background:#1c222a;border:1px solid transparent;
            font-size:12px;font-weight:500;padding:0 7px;height:30px;}
        QPushButton[canvas="true"]:hover {background:#323d49;}
        QPushButton[canvas="true"]:checked {color:#c1f56a;background:#323d35;}
        QPushButton#browse {padding:0 19px;}
        QPushButton#browse:disabled {background:#303943;color:#a4afbd;}
        QPushButton:focus, QPushButton[flatAction="true"]:focus {border:1px solid palette(highlight);}
        QPushButton[primary="true"]:focus {border:1px solid palette(highlighted-text);}
        #titleBar QPushButton {border:0;border-radius:0;padding:0;background:transparent;}
        #titleBar QPushButton:hover {background:#313b46;}
        #titleBar QPushButton:pressed {background:#414b57;}
        QPushButton#closeWindow:hover {background:#c03944;}
        QPushButton#closeWindow:pressed {background:#962e39;}
        QLineEdit, QComboBox, QAbstractSpinBox {
            background:palette(base);color:palette(text);border:1px solid palette(mid);
            border-radius:6px;padding:0 8px;min-height:30px;selection-background-color:palette(highlight);
            selection-color:palette(highlighted-text);}
        QLineEdit:hover, QComboBox:hover, QAbstractSpinBox:hover {border-color:%2;}
        QLineEdit:focus, QComboBox:focus, QAbstractSpinBox:focus {border-color:palette(highlight);}
        QLineEdit:disabled, QComboBox:disabled, QAbstractSpinBox:disabled {
            color:%2;background:palette(window);}
        QComboBox::drop-down {width:24px;border:0;}
        QComboBox::down-arrow {image:url(:/icons/chevron-down.svg);width:13px;height:13px;}
        QComboBox QAbstractItemView, QMenu {padding:4px;background:palette(base);color:palette(text);
            selection-background-color:palette(highlight);selection-color:palette(highlighted-text);}
        QMenu::item {padding:6px 18px;}
        QMenu::item:selected {background:palette(highlight);color:palette(highlighted-text);}
        QCheckBox {spacing:10px;}
        QCheckBox::indicator {width:15px;height:15px;border:1px solid %2;border-radius:4px;background:palette(base);}
        QCheckBox::indicator:checked {background:palette(highlight);border-color:palette(highlight);image:url(:/icons/checkmark.svg);}
        QCheckBox::indicator:hover {border-color:palette(highlight);}
        QScrollBar:vertical {background:transparent;width:8px;margin:2px;}
        #inspector QScrollArea QScrollBar:vertical {width:12px;margin:2px 6px 2px 2px;}
        QScrollBar::handle:vertical {background:%2;border-radius:2px;min-height:24px;}
        QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {height:0;}
        QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {background:none;}
        QToolTip {color:#eaf1f7;background:#252e38;border:1px solid #455363;padding:5px;}
    )css").arg(muted.name(),disabled.name()));
}

} // namespace pathrefine
