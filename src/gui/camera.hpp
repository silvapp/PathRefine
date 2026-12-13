#pragma once

#include "core/toolpath.hpp"
#include <QMatrix4x4>
#include <QSize>
#include <QVector3D>

namespace pathrefine {

struct Bounds {
    QVector3D minimum,maximum;
    bool valid = false;
    void include(StoredPoint point);
    void include(const StoredPoints& points);
    double extent() const { return valid ? (maximum-minimum).length() : 0; }
};

Bounds path_bounds(const Toolpath& path);
double wheel_zoom_distance(double distance,double delta,double reference);

struct Camera {
    QVector3D center;
    double distance = 300,azimuth = 270,elevation = 60,fov = 60,reference_distance = 300;
    Bounds navigation;
    QMatrix4x4 matrix(QSize viewport) const;
    QPointF project(StoredPoint point,QSize viewport) const;
    void resize_viewport(QSize before,QSize after);
    void pan(QPointF delta,QSize viewport);
    void top();
    void front();
    void isometric(QSize viewport);
    void fit(const Toolpath& path,bool rapids,QSize viewport);
};

} // namespace pathrefine
