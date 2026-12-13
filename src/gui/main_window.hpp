#pragma once

#include "gl_view.hpp"
#include "inspector.hpp"

#include <QGridLayout>
#include <QMainWindow>

namespace pathrefine {

class Controller;
class TitleBar;

class MainWindow final : public QMainWindow {
    Q_OBJECT
public:
    MainWindow(QString config_path,QWidget* parent=nullptr);
    ~MainWindow() override;
    const Document& document() const { return document_; }
    const AppConfig& config() const { return config_; }
    GlView* view() const { return view_; }
    bool busy() const { return busy_; }
    QString status_text() const { return status_->text(); }
    Controller* controller() const { return controller_; }
signals:
    void operation_finished(bool success);
protected:
    void closeEvent(QCloseEvent* event) override;
    void dragEnterEvent(QDragEnterEvent* event) override;
    void dropEvent(QDropEvent* event) override;
private:
    friend class Controller;
    void build_ui();
    QWidget* header();
    QWidget* workspace();
    QWidget* footer();
    void rebuild_view(int samples);
    void refresh_scene(bool fit=false);
    void update_visibility();
    void update_deviation_display();
    void persist();
    void set_busy(bool busy);
    void set_status(const QString& message);
    void set_error(const QString& message);
    void update_summary();

    QString config_path_, summary_;
    AppConfig config_;
    Document document_;
    PathSelection selection_;
    std::optional<CurvatureComb> comb_;
    std::shared_ptr<const DeviationMesh> deviation_;
    bool busy_=false;
    Controller* controller_;
    TitleBar* title_bar_;
    Inspector* panel_;
    QGridLayout* preview_;
    GlView* view_=nullptr;
    QWidget *welcome_, *camera_strip_, *zoom_strip_;
    QLabel *filename_, *status_, *status_dot_, *fps_, *vsync_;
    QPushButton *import_, *export_, *browse_, *settings_, *shortcuts_, *processor_, *undo_;
    QPushButton *top_, *front_, *iso_, *fit_, *zoom_in_, *zoom_out_, *focus_;
};


} // namespace pathrefine
