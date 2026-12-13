#include "main_window.hpp"
#include "io/profile_store.hpp"
#include "controller.hpp"
#include "theme.hpp"
#include "title_bar.hpp"

#include <QApplication>
#include <QCloseEvent>
#include <QDir>
#include <QDragEnterEvent>
#include <QMimeData>
#include <QPainter>
#include <QScreen>
#include <QSvgRenderer>

namespace pathrefine {
namespace {

QString dropped_file(const QMimeData* data) {
    const auto urls=data->urls();
    if (urls.size()!=1 || !urls.front().isLocalFile()) { return {}; }
    const auto file=urls.front().toLocalFile();
    return QFileInfo(file).isFile() ? file : QString{};
}

QWidget* strip(std::initializer_list<QPushButton*> buttons, QBoxLayout::Direction direction) {
    auto* frame=new QFrame;
    frame->setObjectName("cameraStrip");
    auto* layout=new QBoxLayout(direction,frame);
    layout->setContentsMargins(4,4,4,4);
    layout->setSpacing(1);
    for (auto* button : buttons) {
        button->setProperty("canvas",true);
        layout->addWidget(button);
    }
    return frame;
}

} // namespace

MainWindow::MainWindow(QString config_path,QWidget* parent)
    : QMainWindow(parent),config_path_(std::move(config_path)),config_(load_config(config_path_)),
      controller_(new Controller(*this)) {
    setWindowFlag(Qt::FramelessWindowHint);
    setWindowTitle(QCoreApplication::applicationName()+" "+QCoreApplication::applicationVersion());
    setAcceptDrops(true);
    setMinimumSize(820,540);
    resize(QSize(1280,800+TitleBar::height_px).boundedTo(screen()->availableSize()-QSize(24,24)));
    build_ui();
    controller_->connect_actions();
    set_button_icons(*this);
    update_summary();
    set_busy(false);
    try {
        const auto catalog=open_profiles(config_path_);
        if (catalog.warnings.isEmpty()) { set_status("Ready"); }
        else { set_error("Skipped profile files: "+catalog.warnings.join(" · ")); }
    } catch (const std::exception& e) { set_error(QString::fromUtf8(e.what())); }
}

MainWindow::~MainWindow() { delete controller_; }

void MainWindow::build_ui() {
    auto* central=new QWidget;
    setCentralWidget(central);
    title_bar_=new TitleBar(*this);
    setMenuWidget(title_bar_);
    auto* root=new QGridLayout(central);
    root->setContentsMargins(0,0,0,0);
    root->setSpacing(0);
    panel_=new Inspector(config_);
    root->addWidget(header(),0,0,1,2);
    root->addWidget(divider(),1,0,1,2);
    root->addWidget(workspace(),2,0);
    root->addWidget(panel_,2,1);
    root->addWidget(divider(),3,0,1,2);
    root->addWidget(footer(),4,0,1,2);
    root->setColumnStretch(0,1);
    root->setRowStretch(2,1);
    rebuild_view(config_.ui.antialiasing);
}

QWidget* MainWindow::header() {
    auto* bar=new QWidget;
    bar->setFixedHeight(64);
    auto* row=new QHBoxLayout(bar);
    row->setContentsMargins(16,0,18,0);
    row->setSpacing(9);
    auto* mark=new QLabel;
    mark->setObjectName("brandMark");
    mark->setFixedSize(40,40);
    mark->setScaledContents(true);
    mark->setPixmap(windowIcon().pixmap(128,128));
    row->addWidget(mark);
    auto* brand=new QLabel(QCoreApplication::applicationName());
    brand->setObjectName("brand");
    row->addWidget(brand);
    row->addSpacing(10);
    row->addWidget(divider(true));
    row->addSpacing(10);
    filename_=new QLabel("No file open");
    filename_->setTextFormat(Qt::PlainText);
    filename_->setObjectName("sourceFilename");
    filename_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    row->addWidget(filename_,1);
    undo_=action_button("undoDelete",{},"undo","Undo deletion (Ctrl+Z in preview)");
    undo_->setProperty("flatAction",true);
    row->addWidget(undo_);
    import_=action_button("importGcode","Open","open","Open G-code (Ctrl+O)");
    export_=action_button("exportGcode","Export","export","Export G-code (Ctrl+Shift+S)");
    row->addWidget(import_);
    row->addWidget(export_);
    row->addSpacing(6);
    row->addWidget(divider(true));
    row->addSpacing(3);
    shortcuts_=action_button("shortcuts",{},"keyboard","Keyboard and mouse controls (F1)");
    settings_=action_button("settings",{},"settings","Settings (Ctrl+,)");
    settings_->setCheckable(true);
    for (auto* button : {shortcuts_,settings_}) {
        button->setProperty("flatAction",true);
        row->addWidget(button);
    }
    return bar;
}

QWidget* MainWindow::workspace() {
    auto* canvas=new QWidget;
    preview_=new QGridLayout(canvas);
    preview_->setContentsMargins(0,0,0,0);
    preview_->setSpacing(0);
    for (int i : {0,2}) {
        preview_->setColumnMinimumWidth(i,18);
        preview_->setRowMinimumHeight(i,18);
    }
    preview_->setRowStretch(1,1);
    preview_->setColumnStretch(1,1);
    welcome_=new QWidget;
    welcome_->setObjectName("welcome");
    auto* content=new QVBoxLayout(welcome_);
    content->setContentsMargins(0,0,0,24);
    content->setSpacing(0);
    auto* drawing=new QLabel;
    QSvgRenderer artwork(QStringLiteral(":/icons/workpiece.svg"));
    QPixmap picture(720,440);
    picture.fill(Qt::transparent);
    QPainter painter(&picture);
    artwork.render(&painter);
    painter.end();
    picture.setDevicePixelRatio(2);
    drawing->setPixmap(picture);
    content->addWidget(drawing,0,Qt::AlignCenter);
    content->addSpacing(12);
    auto* title=new QLabel("Open a toolpath");
    title->setObjectName("welcomeTitle");
    content->addWidget(title,0,Qt::AlignCenter);
    content->addSpacing(8);
    auto* hint=new QLabel("Drop a G-code file here or choose one to open");
    hint->setObjectName("welcomeHint");
    content->addWidget(hint,0,Qt::AlignCenter);
    content->addSpacing(24);
    browse_=action_button("browse","Browse files","open","Open G-code (Ctrl+O)");
    browse_->setProperty("primary",true);
    content->addWidget(browse_,0,Qt::AlignCenter);
    preview_->addWidget(welcome_,1,1,Qt::AlignCenter);

    top_=action_button("topView","Top","top","Look down the Z axis");
    front_=action_button("frontView","Front","front","Look along the Y axis");
    iso_=action_button("isoView","Iso","iso","Frame the path in isometric view");
    fit_=action_button("fitView",{},"fit","Fit path from above (F)");
    zoom_in_=action_button("zoomIn",{},"plus","Zoom in");
    zoom_out_=action_button("zoomOut",{},"minus","Zoom out");
    focus_=action_button("focusView",{},"focus","Toggle full-width preview (F11)");
    focus_->setCheckable(true);
    camera_strip_=strip({top_,front_,iso_,fit_},QBoxLayout::LeftToRight);
    zoom_strip_=strip({focus_,zoom_in_,zoom_out_},QBoxLayout::TopToBottom);
    preview_->addWidget(camera_strip_,1,1,Qt::AlignTop|Qt::AlignLeft);
    preview_->addWidget(zoom_strip_,1,1,Qt::AlignTop|Qt::AlignRight);
    fps_=new QLabel;
    fps_->setObjectName("fpsCounter");
    fps_->setAlignment(Qt::AlignCenter);
    fps_->setFixedSize(84,28);
    fps_->setAttribute(Qt::WA_TransparentForMouseEvents);
    fps_->hide();
    vsync_=new QLabel;
    vsync_->setObjectName("vsyncNotice");
    vsync_->setFixedHeight(28);
    vsync_->setAttribute(Qt::WA_TransparentForMouseEvents);
    vsync_->hide();
    auto* indicators=new QVBoxLayout;
    indicators->setSpacing(6);
    indicators->addStretch();
    indicators->addWidget(vsync_,0,Qt::AlignHCenter);
    indicators->addWidget(fps_,0,Qt::AlignHCenter);
    preview_->addLayout(indicators,1,1);
    return canvas;
}

QWidget* MainWindow::footer() {
    auto* bar=new QWidget;
    bar->setFixedHeight(38);
    auto* row=new QHBoxLayout(bar);
    row->setContentsMargins(20,0,16,0);
    row->setSpacing(10);
    status_dot_=new QLabel;
    status_dot_->setFixedSize(8,8);
    row->addWidget(status_dot_);
    status_=new QLabel;
    status_->setObjectName("status");
    status_->setTextFormat(Qt::PlainText);
    status_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    status_->setTextInteractionFlags(Qt::TextSelectableByMouse|Qt::TextSelectableByKeyboard);
    row->addWidget(status_,1);
    row->addWidget(divider(true));
    processor_=action_button("processor","G-code Configurator","chip","Open G-code Configurator");
    processor_->setMaximumWidth(322);
    processor_->setMinimumWidth(0);
    processor_->setProperty("flatAction",true);
    processor_->setSizePolicy(QSizePolicy::Preferred,QSizePolicy::Fixed);
    row->addWidget(processor_);
    return bar;
}

void MainWindow::rebuild_view(int samples) {
    const Camera camera=view_ ? view_->camera : Camera{};
    delete view_;
    view_=new GlView(samples);
    view_->set_comb_scale(panel_->comb_scale->value());
    view_->set_deviation_scale(config_.ui.deviation_red_at);
    view_->camera=camera;
    preview_->addWidget(view_,0,0,3,3);
    view_->lower();
    controller_->connect_view();
    refresh_scene();
}

void MainWindow::update_deviation_display() {
    QString deviation_label="Path deviation";
    if (panel_->show_deviation->isChecked() && deviation_) {
        const auto distance=locale().toString(deviation_->maximum,'f',4);
        deviation_label+=QString(" (Max %1 mm)").arg(distance);
    }
    panel_->show_deviation->setText(deviation_label);
    view_->set_deviation(deviation_);
    update_visibility();
}

void MainWindow::refresh_scene(bool fit) {
    const auto& corners=document_.detected_corners;
    panel_->show_detected_corners->setText(corners ? QString("Detected corners (%1)").arg(corners->size()) : "Detected corners");
    const Points empty;
    view_->set_scene(document_.empty() ? Scene{} :
        build_scene(document_.current,document_.material,config_.ui,selection_,corners ? *corners : empty,
                    panel_->show_spline_spans->isChecked() ? &document_.spline_spans() : nullptr,
                    comb_ ? &*comb_ : nullptr));
    update_deviation_display();
    if (fit) { controller_->fit_view(); }
}

void MainWindow::update_visibility() {
    view_->set_visibility({panel_->show_material->isChecked(),panel_->show_origin->isChecked(),
                           panel_->show_toolpath->isChecked(),panel_->show_rapids->isChecked(),
                           panel_->show_points->isChecked(),panel_->show_detected_corners->isChecked(),
                           panel_->show_comb->isChecked(),panel_->show_deviation->isChecked()});
}

void MainWindow::persist() {
    try { save_config(config_path_,config_); }
    catch (const std::exception& error) { set_error("Cannot save settings: "+QString::fromUtf8(error.what())); }
}

void MainWindow::set_busy(bool busy) {
    busy_=busy;
    const bool loaded=!document_.empty();
    welcome_->setVisible(!loaded);
    camera_strip_->setVisible(loaded);
    zoom_strip_->setVisible(loaded);
    undo_->setVisible(document_.can_undo());
    undo_->setEnabled(!busy);
    import_->setEnabled(!busy);
    browse_->setEnabled(!busy);
    panel_->setEnabled(!busy);
    settings_->setEnabled(!busy);
    processor_->setEnabled(!busy);
    panel_->calculate_comb->setEnabled(!busy && loaded);
    panel_->apply->setEnabled(!busy && loaded);
    export_->setEnabled(!busy && loaded);
    view_->set_editing_enabled(!busy);
    if (!loaded) { focus_->setChecked(false); }
}

void MainWindow::set_status(const QString& message) {
    status_->setText(message);
    status_->setToolTip(message);
    const QString color=message.startsWith("Error:") ? "#fa7477" : busy_ ? "#f8bc65" : "#71c790";
    status_dot_->setStyleSheet("background:"+color+";border-radius:4px;");
}

void MainWindow::set_error(const QString& message) { set_status("Error: "+message); }

void MainWindow::update_summary() {
    const auto current=path_metrics(document_.current),source=path_metrics(document_.source);
    panel_->update_summary(document_,source,current);
    summary_=QString("%1    ·    %L2 → %L3 points    ·    %L4 mm    ·    Shortest %L5 mm")
        .arg(document_.name).arg(source.points).arg(current.points).arg(current.length,0,'f',2)
        .arg(current.shortest,0,'g',5)+(document_.cached ? "    ·    Cached" : "");
}

void MainWindow::dragEnterEvent(QDragEnterEvent* event) {
    if (!busy_ && !dropped_file(event->mimeData()).isEmpty()) { event->acceptProposedAction(); }
}

void MainWindow::dropEvent(QDropEvent* event) {
    const auto file=dropped_file(event->mimeData());
    if (busy_ || file.isEmpty()) { return; }
    event->acceptProposedAction();
    controller_->import_file(file);
}

void MainWindow::closeEvent(QCloseEvent* event) {
    if (busy_) { set_status("Wait for the current operation to finish before closing."); event->ignore(); return; }
    event->accept();
}

} // namespace pathrefine
