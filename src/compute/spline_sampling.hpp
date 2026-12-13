#pragma once

#include "common.hpp"

namespace pathrefine {

struct Spline;

struct SampledSpline {
    Points points;
    std::vector<double> parameters;
};

bool spline_within_deviation(const Spline& spline, const Spline& derivative, const Points& source,
                            const std::vector<double>& parameters, double tolerance,
                            std::vector<bool>* failed_edges);

SampledSpline preview_spline(const Spline& spline, const std::vector<double>& anchors,
                             const Points& exact, Point origin);
SampledSpline sample_spline(const Spline& spline, const Spline& derivative, double chord,
                           const std::vector<double>& anchors, const Points& anchor_points,
                           const Point& offset, bool periodic, double spacing_growth = 0.04);

} // namespace pathrefine
