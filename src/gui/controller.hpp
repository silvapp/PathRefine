#pragma once

#include "core/curvature_comb.hpp"
#include "core/document.hpp"
#include "deviation_mesh.hpp"
#include <QElapsedTimer>
#include <QFutureWatcher>
#include <QObject>
#include <QTimer>

namespace pathrefine {
class MainWindow;

enum class DocumentChange { Load, Filter };

struct JobResult {
    std::optional<Document> document;
    QString message,error;
    DocumentChange change=DocumentChange::Load;
    std::shared_ptr<const SourceProgram> configure;
    std::optional<ProgramExport> review;
    QString filename;
};

class Controller final : public QObject {
    Q_OBJECT
public:
    explicit Controller(MainWindow& window);
    ~Controller() override;
    void connect_actions();
    void import_file(const QString& filename);
    void export_file(const QString& filename);
    void filter();
    void clear_selection();
    void erase_selection();
    void undo_delete();
    void filters_edited();
    void connect_view();
    void fit_view();
private:
    using DeviationResult=std::shared_ptr<const DeviationMesh>;

    void connect_workspace();
    void connect_layers();
    void append_selection(PathSelection added);
    void reset_selection();
    void show_selection();
    std::optional<PathSelection> previous_selection_;
    bool cleared_on_click_=false;
    void clear_comb();
    void calculate_comb(bool show);
    QFutureWatcher<CurvatureComb>* comb_job_=nullptr;
    void update_deviation(bool invalidate=false);
    void start_job(const QString& message,std::function<JobResult()> job);
    void configure_gcode(std::shared_ptr<const SourceProgram> program,const QString& filename,const QString& reason);
    void commit_document(Document document,DocumentChange change);
    MainWindow& win_;
    QTimer fps_timer_;
    QElapsedTimer fps_interval_;
    bool vsync_enabled_=true;
    bool vsync_pending_=false;
    QTimer vsync_notice_;
    QFutureWatcher<JobResult> watcher_;
    QFutureWatcher<DeviationResult>* deviation_job_=nullptr;
};
} // namespace pathrefine
