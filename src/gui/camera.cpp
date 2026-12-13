#include "camera.hpp"
#include <QPointF>
#include <QtMath>
#include <algorithm>
#include <cmath>
#include <limits>

namespace pathrefine {
namespace {

double half_fov_tangent(double fov) {
    return std::tan(qDegreesToRadians(std::clamp(fov,1.,179.))*.5);
}

double aspect_ratio(QSize viewport) {
    return double(std::max(1,viewport.width()))/std::max(1,viewport.height());
}

} // namespace

void Bounds::include(StoredPoint p) {
    const QVector3D value(p.x,p.y,p.z);
    if (!valid) { minimum=maximum=value; valid=true; return; }
    for (int axis=0;axis<3;++axis) {
        minimum[axis]=std::min(minimum[axis],value[axis]);
        maximum[axis]=std::max(maximum[axis],value[axis]);
    }
}

void Bounds::include(const StoredPoints& points) {
    for (const auto point : points) { include(point); }
}

Bounds path_bounds(const Toolpath& path) {
    Bounds bounds;
    for (const auto& segment : path.segments) { bounds.include(segment.points); }
    return bounds;
}

double wheel_zoom_distance(double distance,double delta,double reference) {
    if (!std::isfinite(distance) || distance<=0) { distance=100; }
    distance=std::clamp(distance,1e-9,1e15);
    if (!std::isfinite(delta) || std::abs(delta)<1e-9) { return distance; }
    if (!std::isfinite(reference) || reference<=0) { reference=distance; }
    reference=std::clamp(reference,1e-9,1e15);
    const double notches=delta/120.,magnitude=std::abs(notches);
    const double target=std::exp(std::clamp(std::log(distance)+notches*std::log(.8),std::log(1e-9),std::log(1e15)));
    const double step=std::max(std::abs(target-distance),reference*.02*magnitude);
    const double close=std::pow(.25,std::min(magnitude,64.));
    if (notches>0) { return std::max(1e-9,distance-std::min(step,distance-std::max(1e-9,distance*close))); }
    return std::min(1e15,distance+std::min(step,std::min(1e15,distance/close)-distance));
}

QMatrix4x4 Camera::matrix(QSize viewport) const {
    const double near_clip=std::max(1e-12,distance*.001);
    const double far_clip=std::max(distance*1000,distance+navigation.extent()*2);
    const double half_width=near_clip*half_fov_tangent(fov);
    const double half_height=half_width/aspect_ratio(viewport);
    QMatrix4x4 projection,view;
    projection.frustum(-half_width,half_width,-half_height,half_height,near_clip,far_clip);
    view.translate(0,0,-distance);
    view.rotate(elevation-90,1,0,0);
    view.rotate(azimuth+90,0,0,-1);
    view.translate(-center);
    return projection*view;
}

QPointF Camera::project(StoredPoint point,QSize viewport) const {
    const auto clip=matrix(viewport)*QVector4D(point.x,point.y,point.z,1);
    if (clip.w()<=0) { const auto n=std::numeric_limits<double>::quiet_NaN(); return {n,n}; }
    return {(clip.x()/clip.w()+1)*viewport.width()*.5,(1-clip.y()/clip.w())*viewport.height()*.5};
}

void Camera::resize_viewport(QSize before,QSize after) {
    if (!navigation.valid || before.isEmpty() || after.isEmpty()) { return; }
    // Preserve the zoom relative to the limiting dimension when the inspector
    // opens or the window changes shape. Keep the orbit center and angles.
    const auto span=navigation.maximum-navigation.minimum;
    const auto width=[&](QSize size) {
        const double aspect=aspect_ratio(size);
        if (elevation==90 && azimuth==-90) {
            return std::max({1.,double(span.x()),span.y()*aspect});
        }
        return std::max(1.,aspect);
    };
    const double ratio=width(after)/width(before);
    distance*=ratio;
    reference_distance*=ratio;
}

void Camera::pan(QPointF delta,QSize viewport) {
    const double multiplier=std::clamp(reference_distance*.02/distance,1.,20.);
    const double scale=distance*2*half_fov_tangent(fov)/std::max(1,viewport.width())*multiplier;
    const double e=qDegreesToRadians(elevation),a=qDegreesToRadians(azimuth);
    center+=QVector3D(scale*(std::sin(a)*delta.x()-std::sin(e)*std::cos(a)*delta.y()),
        -scale*(std::cos(a)*delta.x()+std::sin(e)*std::sin(a)*delta.y()),scale*std::cos(e)*delta.y());
}

void Camera::top() {
    azimuth=-90; elevation=90;
    if (navigation.valid) { center=(navigation.minimum+navigation.maximum)*.5; center.setZ(navigation.maximum.z()); }
}

void Camera::front() {
    azimuth=-90; elevation=0;
    if (navigation.valid) { center=(navigation.minimum+navigation.maximum)*.5; center.setY(navigation.minimum.y()); }
}

void Camera::isometric(QSize viewport) {
    azimuth=-45;
    elevation=qRadiansToDegrees(std::atan(1/std::sqrt(2.)));
    if (!navigation.valid) { return; }
    center=(navigation.minimum+navigation.maximum)*.5;
    // Fit the enclosing sphere inside the narrower pair of frustum planes.
    const double radius=navigation.extent()*.5;
    const double slope=half_fov_tangent(fov)/std::max(1.,aspect_ratio(viewport));
    reference_distance=std::max(1.,1.1*radius*std::hypot(1.,1/slope));
    distance=reference_distance;
}

void Camera::fit(const Toolpath& path,bool rapids,QSize viewport) {
    navigation=path_bounds(path);
    auto bounds=navigation;
    if (rapids) {
        for (const auto& segment : path.rapid_segments) { bounds.include(segment); }
        bounds.include(path.rapid_entry);
        bounds.include(path.rapid_exit);
    }
    if (!bounds.valid) { return; }
    const auto span=bounds.maximum-bounds.minimum;
    // The FOV is horizontal. Fit the full width and height at the nearest
    // visible Z plane, while retaining the cutting surface as the orbit center.
    const double width=std::max(double(span.x()),span.y()*aspect_ratio(viewport));
    reference_distance=1.2*std::max(1.,width/(2*half_fov_tangent(fov)));
    const double primary_z=navigation.valid ? navigation.maximum.z() : bounds.maximum.z();
    const double rapid_height=std::max(0.,bounds.maximum.z()-primary_z);
    distance=std::max(reference_distance+rapid_height,rapid_height*1.002);
    center=(bounds.minimum+bounds.maximum)*.5; center.setZ(primary_z);
    azimuth=-90; elevation=90;
}

} // namespace pathrefine
