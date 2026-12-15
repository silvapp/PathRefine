#pragma once

#include "deviation_mesh.hpp"
#include "scene.hpp"
#include <QOpenGLBuffer>
#include <QOpenGLFunctions_2_1>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QOpenGLVertexArrayObject>
#include <QPolygonF>
#include <memory>
#include <utility>

namespace pathrefine {

QSurfaceFormat gl_surface_format(int samples);

class GlView final : public QOpenGLWidget,protected QOpenGLFunctions_2_1 {
    Q_OBJECT
public:
    explicit GlView(int samples,QWidget* parent=nullptr);
    ~GlView() override;
    Camera camera;
    Visibility visibility;
    void set_scene(Scene scene);
    void set_deviation(std::shared_ptr<const DeviationMesh> mesh);
    void set_comb_scale(double value) { comb_scale_=float(value); update(); }
    float comb_scale() const { return comb_scale_; }
    void set_deviation_scale(double value) { deviation_scale_=float(value); update(); }
    void set_visibility(Visibility value);
    std::vector<std::vector<QPointF>> project_path(const Toolpath& path) const;
    bool renderer_ready() const { return ready_; }
    QString renderer_error() const { return error_; }
    int actual_samples() const { return actual_samples_; }
    unsigned take_frame_count() { return std::exchange(frame_count_,0u); }
    bool apply_vsync(bool enabled);
    std::size_t vertex_count() const { return scene_.vertices.size(); }
    void set_editing_enabled(bool enabled);
    void top_view();
    void front_view();
    PathSelection pick_path_span(const Toolpath& path,QPointF position,double radius) const;
signals:
    void path_double_clicked(QPointF position,bool additive);
    void preview_menu_requested(QPoint global_position);
    void lasso_finished(QPolygonF polygon);
    void selection_cleared();
    void delete_requested();
    void undo_requested();
    void renderer_changed();
protected:
    void initializeGL() override;
    void resizeEvent(QResizeEvent* event) override;
    void resizeGL(int width,int height) override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
private:
    void cleanup();
    void draw_deviation(const QMatrix4x4& matrix,float line_width);
    bool visible(SceneLayer layer) const;
    Scene scene_;
    float deviation_scale_=1,comb_scale_=-100;
    QOpenGLBuffer buffer_{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer grid_{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer deviation_buffer_{QOpenGLBuffer::VertexBuffer};
    std::shared_ptr<const DeviationMesh> deviation_;
    std::vector<int> strip_first_,strip_count_;
    bool deviation_dirty_=false;
    int grid_count_=0;
    QOpenGLVertexArrayObject vao_;
    std::unique_ptr<QOpenGLShaderProgram> shader_;
    bool dirty_=true,ready_=false,editing_enabled_=true;
    int requested_samples_=0,actual_samples_=0;
    unsigned frame_count_=0;
    QString error_;
    QPointF last_mouse_;
    std::optional<QPointF> right_click_start_;
    QPolygonF lasso_;
    std::optional<QPoint> plain_press_;
};

} // namespace pathrefine
