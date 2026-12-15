#include "controller.hpp"
#include "gcode_configurator.hpp"
#include "io/file.hpp"
#include "main_window.hpp"
#include "title_bar.hpp"
#include <QColorDialog>
#include <QDialog>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QMenu>
#include <QPainter>
#include <QShortcut>
#include <QtConcurrentRun>
#include <algorithm>

namespace pathrefine {

Controller::Controller(MainWindow& window) : QObject(&window),win_(window) {
    connect(&watcher_,&QFutureWatcher<JobResult>::finished,this,[this] {
        auto result=watcher_.future().takeResult();
        if (!result.error.isEmpty()) {
            win_.set_busy(false); win_.set_error(result.error); emit win_.operation_finished(false); return;
        }
        if (result.configure) {
            win_.set_busy(false);
            configure_gcode(result.configure,result.filename,result.message);
            return;
        }
        if (result.review) {
            win_.set_busy(false);
            if (!confirm_travel(win_,*result.review)) {
                win_.set_status("Export cancelled.");
                emit win_.operation_finished(false);
                return;
            }
            start_job("Saving G-code…",[bytes=result.review->bytes,file=result.filename] {
                write_file_atomically(file,bytes);
                JobResult done; done.message="Exported: "+file; return done;
            });
            return;
        }
        if (result.document) { commit_document(std::move(*result.document),result.change); }
        win_.set_busy(false);
        win_.set_status(result.message.isEmpty() ? win_.summary_ : result.message);
        emit win_.operation_finished(true);
    });
}

Controller::~Controller() {
    if (deviation_job_) { deviation_job_->cancel(); }
    if (comb_job_) { comb_job_->cancel(); }
    watcher_.waitForFinished();
}

void Controller::update_deviation(bool invalidate) {
    if (invalidate) { win_.deviation_.reset(); }
    const bool enabled=win_.panel_->show_deviation->isChecked();
    if (deviation_job_ && (invalidate || !enabled)) {
        deviation_job_->cancel();
        deviation_job_=nullptr;
    }
    win_.panel_->deviation_pending->setVisible(deviation_job_!=nullptr);
    if (!enabled || deviation_job_ || win_.deviation_ || win_.document_.empty()) { return; }

    auto* job=new QFutureWatcher<DeviationResult>(this);
    deviation_job_=job;
    win_.panel_->deviation_pending->show();
    connect(job,&QFutureWatcher<DeviationResult>::finished,this,[this,job] {
        job->deleteLater();
        if (job!=deviation_job_) { return; }
        deviation_job_=nullptr;
        win_.panel_->deviation_pending->hide();
        try {
            win_.deviation_=job->future().takeResult();
            win_.update_deviation_display();
        } catch (const std::exception& error) {
            win_.panel_->show_deviation->setChecked(false);
            win_.set_error("Path deviation: "+QString::fromUtf8(error.what()));
        }
    });
    job->setFuture(QtConcurrent::run([original=win_.document_.imported_original(),
        current=win_.document_.current.segments](QPromise<DeviationResult>& promise) {
        const auto canceled=[&promise] { return promise.isCanceled(); };
        const auto profile=sample_path_deviation(current,*original,canceled);
        if (canceled()) { return; }
        auto result=build_deviation_mesh(current,profile,canceled);
        if (!promise.isCanceled()) { promise.addResult(std::move(result)); }
    }));
}

void Controller::clear_comb() {
    if (comb_job_) { comb_job_->cancel(); comb_job_=nullptr; }
    win_.comb_.reset();
    win_.panel_->show_comb->setChecked(false);
    win_.panel_->show_comb->setEnabled(false);
    win_.panel_->calculate_comb->setText("Calculate comb");
}

void Controller::calculate_comb(bool show) {
    if (win_.document_.empty()) { return; }
    if (comb_job_) { comb_job_->cancel(); }
    auto* job=new QFutureWatcher<CurvatureComb>(this);
    comb_job_=job;
    win_.panel_->calculate_comb->setText("Calculating…");
    connect(job,&QFutureWatcher<CurvatureComb>::finished,this,[this,job,show] {
        job->deleteLater();
        if (job!=comb_job_) { return; }
        comb_job_=nullptr;
        win_.panel_->calculate_comb->setText("Calculate comb");
        try {
            win_.comb_=job->future().takeResult();
            win_.panel_->show_comb->setEnabled(true);
            if (show) { win_.panel_->show_comb->setChecked(true); }
            win_.refresh_scene();
        } catch (const std::exception& error) {
            clear_comb(); win_.refresh_scene(); win_.set_error(QString::fromUtf8(error.what()));
        }
    });
    job->setFuture(QtConcurrent::run([segments=win_.document_.current.segments,
        corners=win_.document_.corner_indices(),spacing=win_.panel_->comb_spacing->value()]
        (QPromise<CurvatureComb>& promise) {
        auto result=calculate_curvature_comb(segments,spacing,corners,[&promise] { return promise.isCanceled(); });
        if (!promise.isCanceled()) { promise.addResult(std::move(result)); }
    }));
}

void Controller::connect_workspace() {
    connect(win_.title_bar_->minimize,&QPushButton::clicked,&win_,&QWidget::showMinimized);
    connect(win_.title_bar_->maximize,&QPushButton::clicked,this,[this] {
        if (win_.isMaximized()) { win_.showNormal(); }
        else { win_.showMaximized(); }
    });
    connect(win_.title_bar_->close_window,&QPushButton::clicked,&win_,&QWidget::close);
    auto* panel=win_.panel_;
    connect(win_.browse_,&QPushButton::clicked,win_.import_,&QPushButton::click);
    connect(win_.undo_,&QPushButton::clicked,this,&Controller::undo_delete);
    connect(win_.settings_,&QPushButton::toggled,this,[this](bool visible) {
        if (visible) { win_.focus_->setChecked(false); }
        win_.panel_->show_settings(visible);
    });
    connect(panel->close_settings,&QPushButton::clicked,win_.settings_,&QPushButton::click);
    const auto configure=[this] {
        if (!win_.busy_) { configure_gcode(win_.document_.program(),win_.document_.source_filename,{}); }
    };
    connect(win_.processor_,&QPushButton::clicked,this,configure);
    connect(panel->configure_gcode,&QPushButton::clicked,this,configure);
    connect(win_.focus_,&QPushButton::toggled,this,[this](bool expanded) {
        if (expanded) { win_.settings_->setChecked(false); }
        win_.panel_->setVisible(!expanded);
        win_.view_->setFocus();
    });
    connect(win_.top_,&QPushButton::clicked,this,[this] { win_.view_->top_view(); });
    connect(win_.front_,&QPushButton::clicked,this,[this] { win_.view_->front_view(); });
    connect(win_.iso_,&QPushButton::clicked,this,[this] {
        win_.view_->camera.isometric(win_.view_->size());
        win_.view_->update();
    });
    connect(win_.fit_,&QPushButton::clicked,this,&Controller::fit_view);
    const auto zoom=[this](int delta) {
        auto& camera=win_.view_->camera;
        camera.distance=wheel_zoom_distance(camera.distance,delta,camera.reference_distance);
        win_.view_->update();
    };
    connect(win_.zoom_in_,&QPushButton::clicked,this,[zoom] { zoom(120); });
    connect(win_.zoom_out_,&QPushButton::clicked,this,[zoom] { zoom(-120); });
    win_.import_->setShortcut(QKeySequence::Open);
    win_.export_->setShortcut(QKeySequence("Ctrl+Shift+S"));
    win_.settings_->setShortcut(QKeySequence("Ctrl+,"));
    win_.shortcuts_->setShortcut(Qt::Key_F1);
    win_.focus_->setShortcut(Qt::Key_F11);
    win_.fit_->setShortcut(Qt::Key_F);
    vsync_notice_.setSingleShot(true);
    connect(&vsync_notice_,&QTimer::timeout,win_.vsync_,&QWidget::hide);
    auto* vsync_shortcut=new QShortcut(Qt::Key_F7,&win_);
    vsync_shortcut->setAutoRepeat(false);
    connect(vsync_shortcut,&QShortcut::activated,this,[this] {
        vsync_enabled_=!vsync_enabled_;
        vsync_pending_=true;
        win_.view_->update();
    });
    auto* fps_shortcut=new QShortcut(Qt::Key_F6,&win_);
    fps_shortcut->setAutoRepeat(false);
    connect(fps_shortcut,&QShortcut::activated,this,[this] {
        if (fps_timer_.isActive()) {
            fps_timer_.stop();
            win_.fps_->hide();
            return;
        }
        win_.view_->take_frame_count();
        win_.fps_->setText("0 FPS");
        win_.fps_->show();
        fps_interval_.start();
        fps_timer_.start(500);
        win_.view_->update();
    });
    connect(&fps_timer_,&QTimer::timeout,this,[this] {
        const auto elapsed=fps_interval_.restart();
        const int fps=qRound(1000.0*win_.view_->take_frame_count()/elapsed);
        win_.fps_->setText(QString("%1 FPS").arg(fps));
    });
    for (const auto& key : {"Ctrl+Return","Ctrl+Enter"}) {
        new QShortcut(QKeySequence(key),&win_,[this] {
            if (win_.panel_->apply->isEnabled()) { filter(); }
        });
    }
    new QShortcut(QKeySequence(Qt::Key_Escape),&win_,[this] {
        win_.settings_->setChecked(false);
        win_.focus_->setChecked(false);
    });
    connect(win_.shortcuts_,&QPushButton::clicked,this,[this] {
        QDialog dialog(&win_);
        dialog.setWindowTitle("Keyboard and mouse controls");
        auto* grid=new QGridLayout(&dialog);
        grid->setContentsMargins(26,22,26,22);
        grid->setHorizontalSpacing(36);
        grid->setVerticalSpacing(12);
        int i=0;
        const auto command=[&](QString name,QString gesture) {
            grid->addWidget(new QLabel(name),i,0);
            auto* keys=new QLabel(gesture);
            keys->setProperty("muted",true);
            grid->addWidget(keys,i++,1,Qt::AlignRight);
        };
        command("Open G-code","Ctrl + O");
        command("Apply filters","Ctrl + Enter");
        command("Export G-code","Ctrl + Shift + S");
        command("Settings","Ctrl + ,");
        command("Toggle FPS counter","F6");
        command("Toggle VSync","F7");
        command("Full-width preview","F11");
        command("Fit from above","F");
        command("Pan","Right drag");
        command("Orbit","Ctrl + right drag");
        command("Zoom","Wheel or Alt + right drag");
        command("Field of view","Ctrl + wheel");
        command("Select path fragment","Double-click");
        command("Add fragment","Shift + double-click");
        command("Lasso","Ctrl + left drag");
        command("Selection menu","Right-click");
        command("Delete selection","Delete");
        command("Undo deletion","Ctrl + Z");
        dialog.exec();
    });
}

void Controller::connect_layers() {
    auto* panel=win_.panel_;
    const auto color_picker=[this](QPushButton* button,QString UiConfig::*member) {
        const auto swatch=[this,button,member] {
            const auto color=win_.config_.ui.*member;
            QPixmap image(32,32);
            image.fill(Qt::transparent);
            QPainter painter(&image);
            painter.setRenderHint(QPainter::Antialiasing);
            painter.setPen(QPen(QColor("#81909d"),1.5));
            painter.setBrush(QColor(color));
            painter.drawRoundedRect(2,2,28,28,6,6);
            painter.end();
            button->setIcon(QIcon(image));
            button->setText(color);
        };
        swatch();
        connect(button,&QPushButton::clicked,this,[this,member,swatch] {
            const auto chosen=QColorDialog::getColor(QColor(win_.config_.ui.*member),&win_,"Choose color");
            if (!chosen.isValid()) { return; }
            win_.config_.ui.*member=chosen.name().toUpper();
            swatch();
            win_.refresh_scene();
            win_.persist();
        });
    };
    color_picker(panel->minimum_color,&UiConfig::toolpath_min_color);
    color_picker(panel->maximum_color,&UiConfig::toolpath_max_color);
    color_picker(panel->sprite_color,&UiConfig::sprite_color);
    color_picker(panel->material_color,&UiConfig::material_block_color);
    connect(panel->sprite_size,&QDoubleSpinBox::valueChanged,this,[this](double value) {
        win_.config_.ui.sprite_size_px=value;
        win_.refresh_scene();
        win_.persist();
    });
    connect(panel->origin,&OriginPicker::position_changed,this,[this](const QString& value) {
        win_.config_.ui.origin_position=value;
        win_.refresh_scene();
        win_.persist();
    });
}

void Controller::connect_actions() {
    connect_workspace();
    connect_layers();
    for (auto* editor : win_.panel_->editors) {
        connect(editor,&FilterEditor::edited,this,&Controller::filters_edited);
    }
    connect(win_.panel_->calculate_comb,&QPushButton::clicked,this,[this] { calculate_comb(true); });
    connect(win_.panel_->comb_spacing,&QDoubleSpinBox::valueChanged,this,[this] {
        if (win_.comb_ || comb_job_) { calculate_comb(!win_.panel_->show_comb->isEnabled()); }
    });
    connect(win_.panel_->selection_length,&QDoubleSpinBox::valueChanged,this,[this](double value) {
        win_.config_.ui.double_click_selection_length=value;
        win_.persist();
    });
    connect(win_.import_,&QPushButton::clicked,this,[this] {
        const auto file=QFileDialog::getOpenFileName(&win_,"Import G-code",win_.config_.import_dir,
            "All files (*);;G-code (*.nc *.prg *.gcode *.ngc *.tap *.txt)");
        if (!file.isEmpty()) { import_file(file); }
    });
    connect(win_.panel_->show_spline_spans,&QCheckBox::toggled,this,[this] { win_.refresh_scene(); });
    connect(win_.panel_->apply,&QPushButton::clicked,this,&Controller::filter);
    connect(win_.panel_->show_deviation,&QCheckBox::toggled,this,[this](bool enabled) {
        win_.panel_->deviation_row->setVisible(enabled);
        update_deviation();
        win_.update_deviation_display();
    });
    connect(win_.panel_->deviation_red_at,&QDoubleSpinBox::valueChanged,this,[this](double value) {
        win_.config_.ui.deviation_red_at=value; win_.persist();
        win_.view_->set_deviation_scale(value);
    });
    connect(win_.export_,&QPushButton::clicked,this,[this] {
        try {
            win_.document_.require_exportable();
            const QFileInfo original(win_.document_.source_filename);
            const auto suffix=original.suffix();
            const auto suggested=original.completeBaseName()+"_refined"+(suffix.isEmpty() ? QString() : "."+suffix);
            const QDir directory(win_.config_.export_dir.isEmpty() ? original.absolutePath() : win_.config_.export_dir);
            auto file=QFileDialog::getSaveFileName(&win_,"Export G-code",directory.filePath(suggested),"All files (*)");
            if (!file.isEmpty()) {
                if (QFileInfo(file).suffix().isEmpty() && !suffix.isEmpty()) { file+='.'+suffix; }
                export_file(file);
            }
        } catch (const std::exception& error) { win_.set_error(QString::fromUtf8(error.what())); }
    });
    connect(win_.panel_->aa,&QComboBox::currentIndexChanged,this,[this] {
        win_.config_.ui.antialiasing=win_.panel_->aa->currentData().toInt(); win_.rebuild_view(win_.config_.ui.antialiasing); win_.persist();
    });
    auto* panel=win_.panel_;
    for (auto* toggle : {panel->show_material,panel->show_origin,panel->show_toolpath,panel->show_rapids,
                         panel->show_points,panel->show_detected_corners,panel->show_comb}) {
        connect(toggle,&QCheckBox::toggled,&win_,&MainWindow::update_visibility);
    }
}

void Controller::connect_view() {
    const auto update_comb_scale=[panel=win_.panel_,view=win_.view_] {
        const double scale=panel->comb_scale->value();
        view->set_comb_scale(panel->comb_outward->isChecked() ? -scale : scale);
    };
    connect(win_.panel_->comb_scale,&QDoubleSpinBox::valueChanged,win_.view_,update_comb_scale);
    connect(win_.panel_->comb_outward,&QPushButton::toggled,win_.view_,update_comb_scale);
    update_comb_scale();

    vsync_pending_=vsync_pending_ || !vsync_enabled_;
    // Let each completed swap pace the next frame independently of the FPS readout.
    connect(win_.view_,&GlView::frameSwapped,this,[this] {
        if (vsync_pending_) {
            vsync_pending_=false;
            const bool applied=win_.view_->apply_vsync(vsync_enabled_);
            win_.vsync_->setText(applied ? (vsync_enabled_ ? "VSync on" : "VSync off") : "VSync control unavailable");
            win_.vsync_->show();
            vsync_notice_.start(1800);
        }
        if (fps_timer_.isActive() && !win_.isMinimized() && win_.view_->renderer_ready()) {
            win_.view_->update();
        }
    });
    connect(win_.view_,&GlView::renderer_changed,this,[this] {
        win_.panel_->aa_status->setText(win_.view_->renderer_ready()
            ? QString("OpenGL: %1 samples").arg(win_.view_->actual_samples()) : win_.view_->renderer_error());
    });
    connect(win_.view_,&GlView::path_double_clicked,this,[this](QPointF position,bool additive) {
        if (win_.busy_ || win_.document_.empty()) { return; }
        auto picked=win_.view_->pick_path_span(win_.document_.current,position,win_.config_.ui.double_click_selection_length*.5);
        if (picked.empty()) { return; }
        if (additive) { append_selection(std::move(picked)); return; }
        // The first click of a double-click has already cleared the selection.
        if (!cleared_on_click_) { previous_selection_=std::move(win_.selection_); }
        cleared_on_click_=false;
        win_.selection_=std::move(picked);
        win_.refresh_scene();
        win_.set_status("Selected path fragment. Delete removes it. Ctrl+Z restores the last deletion.");
    });
    connect(win_.view_,&GlView::preview_menu_requested,this,[this](QPoint position) {
        auto* menu=new QMenu(win_.view_);
        menu->setAttribute(Qt::WA_DeleteOnClose);
        const bool selected=!win_.busy_ && !win_.selection_.empty();
        menu->addAction("Invert selection",this,[this] {
            if (win_.busy_ || win_.document_.empty()) { return; }
            auto inverse=invert_selection(win_.document_.current,win_.selection_.intervals);
            previous_selection_=std::move(win_.selection_);
            win_.selection_=std::move(inverse);
            show_selection();
        })->setEnabled(!win_.busy_ && !win_.document_.empty());
        menu->addAction("Delete selection",this,&Controller::erase_selection)->setEnabled(selected);
        menu->addAction("Undo selection",this,[this] {
            if (win_.busy_ || !previous_selection_) { return; }
            win_.selection_=std::move(*previous_selection_);
            previous_selection_.reset();
            show_selection();
        })->setEnabled(!win_.busy_ && previous_selection_.has_value());
        menu->popup(position);
    });
    connect(win_.view_,&GlView::lasso_finished,this,[this](const QPolygonF& polygon) {
        if (win_.busy_ || win_.document_.empty()) { return; }
        append_selection(select_lasso(win_.document_.current,win_.view_->project_path(win_.document_.current),polygon));
    });
    connect(win_.view_,&GlView::selection_cleared,this,&Controller::clear_selection);
    connect(win_.view_,&GlView::delete_requested,this,&Controller::erase_selection);
    connect(win_.view_,&GlView::undo_requested,this,&Controller::undo_delete);
}

void Controller::start_job(const QString& message,std::function<JobResult()> job) {
    if (win_.busy_) { return; }
    win_.set_busy(true); win_.set_status(message);
    watcher_.setFuture(QtConcurrent::run([job=std::move(job)] {
        try { return job(); }
        catch (const std::exception& error) { JobResult result; result.error=QString::fromUtf8(error.what()); return result; }
        catch (...) { JobResult result; result.error="The operation failed unexpectedly."; return result; }
    }));
}

void Controller::commit_document(Document document,DocumentChange change) {
    win_.document_=std::move(document);
    reset_selection();
    if (change==DocumentChange::Filter && win_.panel_->show_comb->isChecked()) {
        win_.comb_.reset();
        calculate_comb(false);
    } else {
        clear_comb();
    }
    update_deviation(true);
    win_.filename_->setText(QFileInfo(win_.document_.source_filename).fileName());
    win_.filename_->setToolTip(win_.document_.source_filename);
    const auto program=win_.document_.program();
    auto label=program->profile.name;
    if (program->excluded) { label+=QString(" · %1 excluded").arg(program->excluded); }
    win_.processor_->setText(win_.processor_->fontMetrics().elidedText(label,Qt::ElideMiddle,268));
    win_.processor_->setToolTip(label+"\nOpen G-code Configurator");
    win_.panel_->show_toolpath->setChecked(true);
    win_.update_summary();
    win_.refresh_scene(change==DocumentChange::Load);
    if (change==DocumentChange::Load) { win_.view_->setFocus(); }
}

void Controller::configure_gcode(std::shared_ptr<const SourceProgram> program,const QString& filename,const QString& reason) {
    const bool importing=!reason.isEmpty();
    ProfileCatalog catalog;
    try { catalog=open_profiles(win_.config_path_); }
    catch (const std::exception& e) {
        win_.set_error(QString::fromUtf8(e.what()));
        if (importing) { emit win_.operation_finished(false); }
        return;
    }
    GcodeConfigurator editor(&win_,program,catalog,reason);
    while (editor.exec()==QDialog::Accepted) {
        std::optional<Document> updated;
        if (editor.applied()) {
            updated=Document::from_program(filename,editor.program());
            if (!importing && win_.document_.program() && !win_.document_.can_update_rules(*updated) &&
                win_.document_.name!="Imported" && QMessageBox::question(&win_,"Reinterpret source",
                "The interpreted path changed. Discard edits and reload the source?",QMessageBox::Yes|QMessageBox::Cancel,
                QMessageBox::Cancel)!=QMessageBox::Yes) { continue; }
        }
        try { catalog.save(editor.profiles()); }
        catch (const std::exception& e) {
            QMessageBox::warning(&win_,"Cannot save profiles",QString::fromUtf8(e.what()));
            continue;
        }
        if (updated) {
            if (!importing && win_.document_.update_rules(*updated)) { updated=std::move(win_.document_); }
            commit_document(std::move(*updated),DocumentChange::Load);
            win_.set_busy(false);
            win_.set_status(win_.summary_);
        } else {
            win_.set_status(importing ? "Profiles saved. Import cancelled." : "Profiles saved.");
        }
        if (importing) { emit win_.operation_finished(editor.applied()); }
        return;
    }
    if (importing) {
        win_.set_status("Import cancelled.");
        emit win_.operation_finished(false);
    }
}

void Controller::import_file(const QString& filename) {
    if (win_.busy_ || filename.isEmpty()) { return; }
    win_.config_.import_dir=QFileInfo(filename).absolutePath();
    win_.persist();
    start_job("Recognizing G-code…",[filename,config_path=win_.config_path_] {
        const auto catalog=open_profiles(config_path);
        auto parsed=detect_program(read_program(filename),catalog.profiles);
        JobResult result;
        if (!parsed.ambiguity.isEmpty()) {
            result.configure=parsed.program;
            result.filename=filename;
            result.message=parsed.ambiguity;
        } else {
            result.document=Document::from_program(filename,std::move(parsed));
            if (!catalog.warnings.isEmpty()) { result.message="Skipped profile files: "+catalog.warnings.join(" · "); }
        }
        return result;
    });
}

void Controller::filter() {
    if (win_.busy_) { return; }
    try {
        win_.config_.stages=win_.panel_->read_stages(); win_.persist();
        start_job("Filtering toolpath…",[this,document=win_.document_,stages=win_.config_.stages]() mutable {
            document.filter(stages,[this](const QString& progress) {
                QMetaObject::invokeMethod(this,[this,progress] { win_.set_status(progress); },Qt::QueuedConnection);
            });
            JobResult result; result.document=std::move(document); result.change=DocumentChange::Filter; return result;
        });
    } catch (const std::exception& error) { win_.set_error(QString::fromUtf8(error.what())); emit win_.operation_finished(false); }
}

void Controller::export_file(const QString& filename) {
    if (win_.busy_ || filename.isEmpty()) { return; }
    try {
        win_.document_.require_exportable();
        win_.config_.export_dir=QFileInfo(filename).absolutePath();
        win_.persist();
        start_job("Checking G-code…",[document=win_.document_,filename] {
            auto output=document.prepare_export();
            JobResult result;
            if (!output.travel_code.isEmpty()) {
                result.review=std::move(output);
                result.filename=filename;
            } else {
                write_file_atomically(filename,output.bytes);
                result.message="Exported: "+filename;
            }
            return result;
        });
    } catch (const std::exception& error) { win_.set_error(QString::fromUtf8(error.what())); emit win_.operation_finished(false); }
}

void Controller::append_selection(PathSelection added) {
    if (added.empty()) { return; }
    previous_selection_=win_.selection_;
    win_.selection_.append(added);
    show_selection();
}
void Controller::reset_selection() {
    win_.selection_={};
    previous_selection_.reset();
    cleared_on_click_=false;
}
void Controller::show_selection() {
    cleared_on_click_=false;
    win_.refresh_scene(); win_.set_status(QString("Selected %1 edge portions. Delete removes them; Ctrl+Z restores the last deletion.").arg(win_.selection_.intervals.size()));
}
void Controller::clear_selection() {
    if (win_.busy_) { return; }
    cleared_on_click_=!win_.selection_.empty();
    if (cleared_on_click_) { previous_selection_=std::move(win_.selection_); }
    win_.selection_={}; win_.refresh_scene(); win_.set_status(win_.document_.empty() ? "Ready." : win_.summary_);
}
void Controller::erase_selection() {
    if (win_.busy_ || win_.selection_.empty()) { return; }
    win_.document_.erase_selection(win_.selection_.intervals); reset_selection();
    clear_comb();
    update_deviation(true);
    win_.update_summary();
    win_.refresh_scene(); win_.set_busy(false); win_.set_status("Selection deleted. Ctrl+Z to undo.");
}
void Controller::undo_delete() {
    if (win_.busy_) { return; }
    if (win_.document_.undo_delete()) {
        clear_comb();
        update_deviation(true);
        win_.update_summary();
        reset_selection(); win_.refresh_scene(); win_.set_busy(false); win_.set_status("Deletion undone.  "+win_.summary_);
    }
}
void Controller::filters_edited() {
    if (win_.busy_) { return; }
    win_.panel_->update_stage_count();
    try { win_.config_.stages=win_.panel_->read_stages(); win_.persist(); }
    catch (const std::exception&) { /* Keep the last valid settings while a number is being typed. */ }
}
void Controller::fit_view() {
    win_.view_->camera.fit(win_.document_.current,win_.panel_->show_rapids->isChecked(),win_.view_->size()); win_.view_->update();
    if (!win_.busy_) { win_.set_status(win_.summary_); }
}

} // namespace pathrefine
