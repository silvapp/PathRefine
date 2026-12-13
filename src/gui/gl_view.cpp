#include "gl_view.hpp"
#include <QApplication>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QPainter>
#include <QResizeEvent>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace pathrefine {
namespace {

void draw_axes(QPainter& painter,QPointF center,const QMatrix4x4& projection,double focal_length) {
    const QColor colors[]={QColor(248,126,133),QColor(117,215,155),QColor(113,177,255)};
    const QColor ink(16,20,25);
    painter.setRenderHint(QPainter::Antialiasing);
    QFont font=painter.font();
    font.setPixelSize(11);
    font.setWeight(QFont::Bold);
    painter.setFont(font);
    QPointF tips[3];
    for (int i=0;i<3;++i) {
        const auto axis=QPointF(projection(0,i),-projection(1,i))*(36/focal_length);
        tips[i]=center+axis;
        const auto tail=center-axis*.72;
        painter.setPen(QPen(colors[i].darker(210),1.25));
        painter.drawLine(center,tail);
        painter.setBrush(ink);
        painter.drawEllipse(tail,3,3);
    }

    // Two axes can project to the same point when seen edge-on.
    for (int i=0;i<3;++i) {
        for (int j=i+1;j<3;++j) {
            const auto delta=tips[j]-tips[i];
            const auto distance=std::hypot(delta.x(),delta.y());
            if (distance>=20) { continue; }
            const auto shift=(distance<.01 ? QPointF(1,0) : delta/distance)*((20-distance)/2);
            tips[i]-=shift;
            tips[j]+=shift;
        }
        painter.setPen(QPen(ink,4));
        painter.drawLine(center,tips[i]);
        painter.setPen(QPen(colors[i],1.7));
        painter.drawLine(center,tips[i]);
    }
    painter.setPen(QPen(ink,1.5));
    painter.setBrush(QColor(193,205,216));
    painter.drawEllipse(center,3.5,3.5);
    for (int i=0;i<3;++i) {
        painter.setBrush(colors[i]);
        painter.drawEllipse(tips[i],9.5,9.5);
        painter.drawText(QRectF(tips[i]-QPointF(10,10),QSizeF(20,20)),Qt::AlignCenter,QString(QChar('X'+i)));
    }
}

void draw_scale(QPainter& painter,QSize viewport,double mm_per_pixel) {
    const double limit=std::min(112,viewport.width()/4)*mm_per_pixel;
    const double decade=std::pow(10.,std::floor(std::log10(limit)));
    const double length=decade*(limit>=5*decade ? 5 : limit>=2*decade ? 2 : 1);
    const double pixels=length/mm_per_pixel;
    const QPointF center(viewport.width()-24-std::max(40.,pixels*.5),viewport.height()-23.5);
    const auto left=center-QPointF(pixels*.5,0),right=center+QPointF(pixels*.5,0);
    QFont font=painter.font();
    font.setPixelSize(11);
    font.setWeight(QFont::Medium);
    painter.setFont(font);
    painter.setPen(QColor(179,193,206));
    painter.drawLine(left,right);
    for (const auto& tip : {left,right}) { painter.drawLine(tip,tip-QPointF(0,6)); }
    painter.drawLine(center,center-QPointF(0,3));
    painter.drawText(QRectF(center-QPointF(60,25),QSizeF(120,16)),Qt::AlignCenter,QString::number(length)+" mm");
}

} // namespace

QSurfaceFormat gl_surface_format(int samples) {
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setVersion(2,1);
    format.setProfile(QSurfaceFormat::NoProfile);
    format.setSamples(samples);
    format.setDepthBufferSize(24);
    format.setAlphaBufferSize(8);
    return format;
}

GlView::GlView(int samples,QWidget* parent) : QOpenGLWidget(parent),requested_samples_(samples) {
    setObjectName("glView");
    setFormat(gl_surface_format(samples));
    setFocusPolicy(Qt::StrongFocus);
    setMinimumSize(250,250);
}

GlView::~GlView() { cleanup(); }

void GlView::cleanup() {
    if (context()) { disconnect(context(),&QOpenGLContext::aboutToBeDestroyed,this,&GlView::cleanup); }
    if (context()) {
        makeCurrent();
        vao_.destroy(); buffer_.destroy(); grid_.destroy(); deviation_buffer_.destroy();
        shader_.reset();
        doneCurrent();
    }
    ready_=false;
}

void GlView::initializeGL() {
    initializeOpenGLFunctions();
    connect(context(),&QOpenGLContext::aboutToBeDestroyed,this,&GlView::cleanup,Qt::DirectConnection);
    shader_=std::make_unique<QOpenGLShaderProgram>();
    const char* vertex=R"glsl(#version 120
        attribute vec3 position;
        attribute vec4 color;
        uniform mat4 matrix;
        uniform float pointSize;
        uniform bool curvatureComb;
        uniform float combScale;
        varying vec4 vertexColor;
        varying float spriteSize;
        void main() {
            vec3 p=curvatureComb ? position+color.xyz*combScale : position;
            gl_Position=matrix*vec4(p,1.0);
            gl_PointSize=pointSize; spriteSize=pointSize;
            vertexColor=curvatureComb ? vec4(0.95,0.56,0.2,1.0) : color;
        }
    )glsl";
    const char* fragment=R"glsl(#version 120
        varying vec4 vertexColor;
        varying float spriteSize;
        uniform bool sprites;
        uniform bool pathDeviation;
        uniform float deviationScale;
        uniform bool antialias;
        void main() {
            gl_FragColor=vertexColor;
            if (pathDeviation) {
                float t=clamp(vertexColor.r/deviationScale,0.0,1.0);
                gl_FragColor=vec4(min(1.0,2.0*t),min(1.0,2.0*(1.0-t)),0.0,1.0);
            }
            if (sprites) {
                float radius=length((gl_PointCoord-vec2(0.5))*2.0);
                if (radius>1.0) discard;
                if (antialias) {
                    float feather=clamp(2.0/max(spriteSize,1.0),0.02,0.35);
                    gl_FragColor.a*=1.0-smoothstep(1.0-feather,1.0,radius);
                }
            }
        }
    )glsl";
    if (!shader_->addShaderFromSourceCode(QOpenGLShader::Vertex,vertex) ||
        !shader_->addShaderFromSourceCode(QOpenGLShader::Fragment,fragment) || !shader_->link()) {
        error_="Cannot load the preview shaders. Check that the graphics driver supports OpenGL 2.1.";
    } else if (!buffer_.create() || !grid_.create() || !deviation_buffer_.create()) {
        error_="Cannot allocate graphics buffers for the preview.";
    } else { ready_=true; dirty_=true; deviation_dirty_=bool(deviation_); error_.clear(); vao_.create(); }
    glGetIntegerv(GL_SAMPLES,&actual_samples_);
    emit renderer_changed();
}

void GlView::resizeEvent(QResizeEvent* event) {
    camera.resize_viewport(event->oldSize(),event->size());
    QOpenGLWidget::resizeEvent(event);
}

void GlView::resizeGL(int width,int height) {
    if (!ready_ || !width || !height) { return; }
    // Upload the screen-space grid once per resize. Align dots to physical pixels.
    const auto ratio=devicePixelRatioF();
    const auto offset=qRound(ratio)%2 ? .5 : 0.;
    const auto coordinate=[&](int i,int extent) {
        return float(2*(qRound((12+24*i)*ratio)+offset)/qRound(extent*ratio)-1);
    };
    std::vector<Vertex> dots;
    for (int y=0;12+24*y<height;++y) {
        for (int x=0;12+24*x<width;++x) {
            const float light=(x%5==0 && y%5==0) ? 1.65f : 1.f;
            dots.push_back({coordinate(x,width),-coordinate(y,height),0,.16f*light,.19f*light,.23f*light,1});
        }
    }
    grid_count_=int(dots.size());
    grid_.bind();
    grid_.allocate(dots.data(),grid_count_*int(sizeof(Vertex)));
    grid_.release();
}

void GlView::set_scene(Scene scene) { scene_=std::move(scene); camera.navigation=scene_.bounds; dirty_=true; update(); }
void GlView::set_deviation(std::shared_ptr<const DeviationMesh> mesh) {
    if (mesh==deviation_) { return; }
    deviation_=std::move(mesh);
    deviation_dirty_=true;
    update();
}

void GlView::draw_deviation(const QMatrix4x4& matrix,float line_width) {
    const auto ratio=devicePixelRatioF();
    deviation_->visible_strips(matrix,size()*ratio,line_width,strip_first_,strip_count_);
    if (strip_first_.empty()) { return; }
    deviation_buffer_.bind();
    shader_->setAttributeBuffer("position",GL_FLOAT,offsetof(DeviationVertex,position),3,sizeof(DeviationVertex));
    shader_->setAttributeBuffer("color",GL_FLOAT,offsetof(DeviationVertex,distance),1,sizeof(DeviationVertex));
    glMultiDrawArrays(GL_LINE_STRIP,strip_first_.data(),strip_count_.data(),int(strip_first_.size()));
}

void GlView::set_visibility(Visibility value) { visibility=value; update(); }
void GlView::set_editing_enabled(bool enabled) {
    editing_enabled_=enabled;
    if (!enabled) { plain_press_.reset(); lasso_.clear(); update(); }
}
void GlView::top_view() { camera.top(); update(); }
void GlView::front_view() { camera.front(); update(); }

bool GlView::visible(SceneLayer layer) const {
    switch (layer) {
    case SceneLayer::Material: case SceneLayer::MaterialEdges: return visibility.material;
    case SceneLayer::Toolpath: return visibility.toolpath;
    case SceneLayer::Plunges: case SceneLayer::Rapids: return visibility.rapids && visibility.toolpath;
    case SceneLayer::Origin: return visibility.origin;
    case SceneLayer::Points: return visibility.points;
    case SceneLayer::DetectedCorners: return visibility.detected_corners && visibility.toolpath;
    case SceneLayer::Comb: return visibility.comb && visibility.toolpath;
    case SceneLayer::Selection: return visibility.toolpath;
    }
    return false;
}

void GlView::paintGL() {
    glClearColor(16/255.f,20/255.f,25/255.f,1);
    glDepthMask(GL_TRUE); glClearDepth(1);
    glColorMask(GL_TRUE,GL_TRUE,GL_TRUE,GL_TRUE);
    glDisable(GL_STENCIL_TEST); glDisable(GL_SCISSOR_TEST);
    glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    if (!ready_) {
        QPainter painter(this);
        painter.setPen(Qt::white);
        painter.drawText(rect().adjusted(20,60,-20,-20),Qt::AlignCenter|Qt::TextWordWrap,error_);
        return;
    }
    glViewport(0,0,qRound(width()*devicePixelRatioF()),qRound(height()*devicePixelRatioF()));
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_CULL_FACE);
    if (requested_samples_>0) { glEnable(GL_MULTISAMPLE); glEnable(GL_LINE_SMOOTH); }
    else { glDisable(GL_MULTISAMPLE); glDisable(GL_LINE_SMOOTH); }
    int samples=0;
    glGetIntegerv(GL_SAMPLES,&samples);
    if (samples!=actual_samples_) { actual_samples_=samples; emit renderer_changed(); }
    // Keep our vertex bindings separate from QPainter's private VAO. OpenGL
    // 2.1 drivers without the VAO extension use the ordinary attribute state.
    if (vao_.isCreated()) { vao_.bind(); }
    shader_->bind();
    shader_->setUniformValue("curvatureComb",false);
    shader_->setUniformValue("combScale",comb_scale_);
    shader_->setUniformValue("deviationScale",deviation_scale_);
    shader_->setUniformValue("antialias",requested_samples_>0);
    shader_->setUniformValue("pathDeviation",false);
    const auto attributes=[this] {
        shader_->enableAttributeArray("position"); shader_->enableAttributeArray("color");
        shader_->setAttributeBuffer("position",GL_FLOAT,offsetof(Vertex,x),3,sizeof(Vertex));
        shader_->setAttributeBuffer("color",GL_FLOAT,offsetof(Vertex,r),4,sizeof(Vertex));
    };
    glEnable(0x8642); // GL_VERTEX_PROGRAM_POINT_SIZE, OpenGL 2.0.
    grid_.bind(); attributes();
    shader_->setUniformValue("matrix",QMatrix4x4());
    shader_->setUniformValue("sprites",false);
    shader_->setUniformValue("pointSize",float(qRound(devicePixelRatioF())));
    glDisable(GL_DEPTH_TEST); glDepthMask(GL_FALSE); glDrawArrays(GL_POINTS,0,grid_count_);
    grid_.release();
    if (deviation_dirty_) {
        deviation_buffer_.bind();
        if (deviation_) {
            const auto& vertices=deviation_->vertices;
            deviation_buffer_.allocate(vertices.data(),int(vertices.size()*sizeof(DeviationVertex)));
        } else { deviation_buffer_.allocate(0); }
        deviation_dirty_=false;
    }
    buffer_.bind();
    glEnable(GL_DEPTH_TEST); glDepthFunc(GL_LESS); glDepthMask(GL_TRUE);
    if (dirty_) {
        const auto bytes=scene_.vertices.size()*sizeof(Vertex);
        if (bytes>std::size_t(std::numeric_limits<int>::max())) {
            error_="The preview exceeds the GPU buffer size limit.";
            ready_=false;
        } else { buffer_.allocate(scene_.vertices.data(),int(bytes)); }
        dirty_=false;
    }
    attributes();
    const auto matrix=camera.matrix(size());
    shader_->setUniformValue("matrix",matrix);
    glEnable(0x8861); // GL_POINT_SPRITE, OpenGL 2.0.
    bool has_toolpath=false;
    if (ready_) {
        for (const auto& batch : scene_.batches) {
            if (batch.layer==SceneLayer::Toolpath) { has_toolpath=true; }
            if (!visible(batch.layer)) { continue; }
            const bool overlay=batch.layer==SceneLayer::Comb || batch.layer==SceneLayer::Selection || batch.layer==SceneLayer::Origin || batch.layer==SceneLayer::DetectedCorners;
            if (overlay) { glDisable(GL_DEPTH_TEST); } else { glEnable(GL_DEPTH_TEST); }
            // Translucent material must not hide the toolpath within the stock.
            glDepthMask(batch.layer==SceneLayer::Material ? GL_FALSE : GL_TRUE);
            glLineWidth(batch.width*devicePixelRatioF());
            shader_->setUniformValue("pointSize",float(batch.width*devicePixelRatioF()));
            shader_->setUniformValue("curvatureComb",batch.layer==SceneLayer::Comb);
            const bool deviation=batch.layer==SceneLayer::Toolpath && visibility.deviation && deviation_;
            shader_->setUniformValue("pathDeviation",deviation);
            shader_->setUniformValue("sprites",batch.layer==SceneLayer::Points || batch.layer==SceneLayer::DetectedCorners);
            const bool dashed=batch.layer==SceneLayer::Rapids;
            glDepthFunc(dashed || batch.layer==SceneLayer::Plunges ? GL_LEQUAL : GL_LESS);
            if (dashed) {
                glLineStipple(qMax(1,qRound(devicePixelRatioF())),0x1111);
                glEnable(GL_LINE_STIPPLE);
            }
            if (deviation) {
                draw_deviation(matrix,batch.width*devicePixelRatioF());
                buffer_.bind();
                attributes();
            } else {
                glDrawArrays(batch.mode,batch.first,batch.count);
            }
            if (dashed) { glDisable(GL_LINE_STIPPLE); }
        }
    }
    glDepthMask(GL_TRUE); glDisable(0x8861); glDisable(0x8642);
    shader_->disableAttributeArray("position"); shader_->disableAttributeArray("color");
    buffer_.release(); shader_->release();
    if (vao_.isCreated()) { vao_.release(); }
    ++frame_count_;
    if (lasso_.isEmpty() && !visibility.origin && !has_toolpath) { return; }
    QPainter painter(this);
    if (!lasso_.isEmpty()) {
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(40,140,255,35));
        painter.drawPolygon(lasso_,Qt::OddEvenFill);
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(QColor(40,140,255),1,Qt::DashLine));
        painter.drawPolyline(lasso_);
        painter.setPen(QPen(QColor(40,140,255,128),1,Qt::DashLine));
        if (lasso_.size()>1) { painter.drawLine(lasso_.last(),lasso_.first()); }
    }
    if (visibility.origin) {
        auto font=painter.font(); font.setPixelSize(16); font.setBold(true); painter.setFont(font);
        for (const auto& label : scene_.labels) {
            painter.setPen(label.first=="X" ? QColor(235,64,52) : label.first=="Y" ? QColor(80,230,120) : QColor(80,170,255));
            const auto p=camera.project({label.second.x(),label.second.y(),label.second.z()},size());
            if (std::isfinite(p.x()) && std::isfinite(p.y())) { painter.drawText(p,label.first); }
        }
    }
    if (has_toolpath) {
        // A square projection gives both axes the same scale. The length of
        // its first row (excluding translation) is the focal length in NDC.
        const auto projection=camera.matrix({1,1});
        const auto focal_length=projection.row(0).toVector3D().length();
        draw_axes(painter,{62.,height()-62.},projection,focal_length);
        draw_scale(painter,size(),2*camera.distance/(width()*focal_length));
    }
}

std::vector<std::vector<QPointF>> GlView::project_path(const Toolpath& path) const {
    std::vector<std::vector<QPointF>> projected;
    const auto matrix=camera.matrix(size());
    const auto nan=std::numeric_limits<double>::quiet_NaN();
    for (const auto& segment : path.segments) {
        std::vector<QPointF> points; points.reserve(segment.points.size());
        for (auto p : segment.points) {
            const auto c=matrix*QVector4D(p.x,p.y,p.z,1);
            points.emplace_back(c.w()>0 ? (c.x()/c.w()+1)*width()*.5 : nan,c.w()>0 ? (1-c.y()/c.w())*height()*.5 : nan);
        }
        projected.push_back(std::move(points));
    }
    return projected;
}

PathSelection GlView::pick_path_span(const Toolpath& path,QPointF position,double radius) const {
    const auto matrix=camera.matrix(size());
    const auto clip=[&](StoredPoint p) { return matrix*QVector4D(p.x,p.y,p.z,1); };
    const auto screen=[&](QVector4D p) {
        return QPointF((1+p.x()/p.w())*width()*.5,(1-p.y()/p.w())*height()*.5);
    };
    double best_squared=6.*6.,best_depth=std::numeric_limits<double>::infinity();
    std::size_t best_segment=path.segments.size(),best_edge=0;
    double best_fraction=0;
    for (std::size_t s=0; s<path.segments.size(); ++s) {
        const auto& points=path.segments[s].points;
        if (points.empty()) { continue; }
        auto next=clip(points.front());
        for (std::size_t i=1; i<points.size(); ++i) {
            const auto a=next;
            next=clip(points[i]);
            if (norm(points[i].precise()-points[i-1].precise())==0) { continue; }
            // Clip the edge to the camera depth range before projecting it.
            double low=0,high=1;
            for (int sign : {-1,1}) {
                const double da=a.w()+sign*a.z(),db=next.w()+sign*next.z();
                if (da<0 && db<0) { high=-1; break; }
                if (da<0) { low=std::max(low,da/(da-db)); }
                if (db<0) { high=std::min(high,da/(da-db)); }
            }
            if (low>high) { continue; }
            const auto start=a+(next-a)*low,finish=a+(next-a)*high;
            if (start.w()<=0 || finish.w()<=0) { continue; }
            const auto p=screen(start),delta=screen(finish)-p;
            const double squared=QPointF::dotProduct(delta,delta);
            const double t=squared>0 ? std::clamp(QPointF::dotProduct(position-p,delta)/squared,0.,1.) : double(finish.w()<start.w());
            const auto offset=p+t*delta-position;
            const double distance_squared=QPointF::dotProduct(offset,offset);
            // Convert the screen-space fraction back to a fraction along the 3D edge.
            const double depth=1./((1-t)/start.w()+t/finish.w());
            if (distance_squared>best_squared || (distance_squared==best_squared && depth>=best_depth)) { continue; }
            best_squared=distance_squared; best_depth=depth;
            best_segment=s; best_edge=i-1; best_fraction=low+(high-low)*t*depth/finish.w();
        }
    }
    if (best_segment==path.segments.size()) { return {}; }
    return select_around_hit(path,best_segment,best_edge,best_fraction,radius);
}

void GlView::mouseDoubleClickEvent(QMouseEvent* event) {
    const bool additive=event->modifiers()==Qt::ShiftModifier;
    if (editing_enabled_ && event->button()==Qt::LeftButton && (event->modifiers()==Qt::NoModifier || additive)) {
        plain_press_.reset();
        if (visibility.toolpath) { emit path_double_clicked(event->position(),additive); }
        event->accept();
    } else { QOpenGLWidget::mouseDoubleClickEvent(event); }
}

void GlView::mousePressEvent(QMouseEvent* event) {
    setFocus(Qt::MouseFocusReason); last_mouse_=event->position();
    if (event->button()==Qt::RightButton) {
        right_click_start_=event->position();
        lasso_.clear(); update();
    }
    if (event->button()==Qt::LeftButton && editing_enabled_) {
        if (event->modifiers() & Qt::ControlModifier) {
            lasso_={event->position()}; plain_press_.reset(); update();
        } else if (event->modifiers()==Qt::NoModifier) { plain_press_=event->position().toPoint(); }
    }
    event->accept();
}

void GlView::mouseMoveEvent(QMouseEvent* event) {
    if ((event->buttons() & Qt::RightButton) && right_click_start_) {
        if ((event->position()-*right_click_start_).manhattanLength()<QApplication::startDragDistance()) {
            event->accept(); return;
        }
        right_click_start_.reset();
    }
    const auto delta=event->position()-last_mouse_; last_mouse_=event->position();
    if (event->buttons() & Qt::RightButton) {
        if (event->modifiers() & Qt::ControlModifier) { camera.azimuth-=delta.x(); camera.elevation+=delta.y(); }
        else if (event->modifiers() & Qt::AltModifier) { camera.distance=wheel_zoom_distance(camera.distance,-delta.y()*8,camera.reference_distance); }
        else { camera.pan(delta,size()); }
        update();
    } else if ((event->buttons() & Qt::LeftButton) && !lasso_.isEmpty()) {
        if ((event->position()-lasso_.last()).manhattanLength()>=2) { lasso_.append(event->position()); update(); }
    }
    event->accept();
}

void GlView::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button()==Qt::RightButton && right_click_start_) {
        const bool clicked=(event->position()-*right_click_start_).manhattanLength()<QApplication::startDragDistance();
        right_click_start_.reset();
        if (clicked) { emit preview_menu_requested(event->globalPosition().toPoint()); }
    }
    if (event->button()==Qt::LeftButton) {
        if (!lasso_.isEmpty()) {
            lasso_.append(event->position());
            const auto polygon=lasso_; lasso_.clear(); update();
            if (polygon.size()>=3 && (polygon.boundingRect().width()>=4 || polygon.boundingRect().height()>=4)) { emit lasso_finished(polygon); }
        } else if (plain_press_) {
            const auto delta=event->position().toPoint()-*plain_press_; plain_press_.reset();
            if (std::abs(delta.x())<4 && std::abs(delta.y())<4) { emit selection_cleared(); }
        }
    }
    event->accept();
}

void GlView::wheelEvent(QWheelEvent* event) {
    const int delta=event->angleDelta().x() ? event->angleDelta().x() : event->angleDelta().y();
    if (event->modifiers() & Qt::ControlModifier) { camera.fov=std::clamp(camera.fov*std::pow(.999,delta),1.,179.); }
    else { camera.distance=wheel_zoom_distance(camera.distance,delta,camera.reference_distance); }
    update(); event->accept();
}

void GlView::keyPressEvent(QKeyEvent* event) {
    if (editing_enabled_ && event->key()==Qt::Key_Delete) { emit delete_requested(); event->accept(); }
    else if (editing_enabled_ && event->key()==Qt::Key_Z && (event->modifiers() & Qt::ControlModifier)) { emit undo_requested(); event->accept(); }
    else { QOpenGLWidget::keyPressEvent(event); }
}

} // namespace pathrefine
