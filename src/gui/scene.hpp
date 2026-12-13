#pragma once

#include "camera.hpp"
#include "core/curvature_comb.hpp"
#include "core/config.hpp"
#include "core/selection.hpp"
#include <QColor>
#include <QVector4D>

namespace pathrefine {

enum class SceneLayer { Material,MaterialEdges,Toolpath,Plunges,Rapids,Origin,Points,Selection,Comb,DetectedCorners };
struct Vertex { float x,y,z,r,g,b,a; };
struct DrawBatch {
    SceneLayer layer;
    int mode,first,count;
    float width;
};
struct Scene {
    std::vector<Vertex> vertices;
    std::vector<DrawBatch> batches;
    std::vector<std::pair<QString,QVector3D>> labels;
    Bounds bounds;
};
struct Visibility { bool material=false,origin=false,toolpath=true,rapids=true,points=false,detected_corners=false,comb=false,deviation=false; };

Scene build_scene(const Toolpath& path,MaterialSize material,const UiConfig& settings,const PathSelection& selection,
                  const Points& detected_corners = {},
                  const std::vector<SplineRanges>* spline_spans = nullptr,const CurvatureComb* comb = nullptr);

} // namespace pathrefine
