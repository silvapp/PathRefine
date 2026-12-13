#pragma once

#include "config.hpp"
#include "toolpath.hpp"
#include <QByteArray>
#include <QMap>
#include <functional>

namespace pathrefine {

struct FilterResult {
    Toolpath path;
    // Coordinates from the last active detector. An empty list records a run
    // that found zero corners. An absent list means no detector ran.
    std::optional<Points> detected_corners;
    std::optional<CornerRoundingStats> rounding;
    std::vector<CornerIndices> corner_indices;
    std::vector<SplineRanges> spline_spans;
    QMap<QString,double> seconds;
};

using Progress = std::function<void(const QString&)>;
FilterResult filter_path(const Toolpath& source,const std::vector<FilterStage>& stages,const Progress& progress = {});
QByteArray filter_signature(const Toolpath& source,const std::vector<FilterStage>& stages);

} // namespace pathrefine
