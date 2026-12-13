#pragma once

#include "spline_math.hpp"
#include <memory>
#include <stdexcept>

namespace pathrefine {

struct CornerDetectionOptions {
    double outline_tolerance = 0.025;
    double corner_angle = 40.0;
};

struct CornerRoundingOptions {
    double maximum_deviation = 0.025;
    double chord_tolerance = 0; // Zero selects automatic sampling.
};

struct CornerRoundingStats {
    std::size_t rounded = 0;
    std::size_t protected_count = 0;
    std::size_t skipped = 0;
};

struct NoiseOptions {
    double tolerance = 0.025;
};

// One nonempty knot interval of the fitted cubic B-spline. Positions are
// fractional vertex indices on the output polyline (e.g. 2.5 is halfway
// along edge 2). A range crossing a closed seam retains its id on both sides.
struct DisplaySpline {
    Spline curve;
    Point origin;
    std::vector<double> parameters;
};
struct SplineRange {
    double begin, end;
    std::size_t id;
    std::shared_ptr<const DisplaySpline> geometry{};
    double sample_begin = 0;
    double sample_scale = 1;

    double parameter(double vertex) const {
        const auto& t=geometry->parameters;
        const double index=clamp(sample_begin+(vertex-begin)*sample_scale,0.,double(t.size()-1));
        const auto i=static_cast<std::size_t>(index);
        return i+1<t.size() ? t[i]+(index-i)*(t[i+1]-t[i]) : t.back();
    }
};
using SplineRanges = std::vector<SplineRange>;

struct AdaptiveOptions {
    double tolerance = 0.01;
};

struct CollinearOptions {
    double tolerance = 0.001;
};

inline void validate_points(const Points& points) {
    for (const Point& p : points) {
        if (!finite_point(p)) {
            throw std::invalid_argument("Expected finite N x 3 points.");
        }
    }
}

void validate_options(const CornerDetectionOptions& options);
void validate_options(const CornerRoundingOptions& options);
void validate_options(const NoiseOptions& options);
void validate_options(const AdaptiveOptions& options);
void validate_options(const CollinearOptions& options);

CornerIndices detect_corners(const Points& points, const CornerDetectionOptions& options = {});
// Sorted vertex indices refer to this segment. Each filter updates them to the
// exact occurrences in its output. A closed-loop seam is represented by index zero.
Points round_corners(Points points, const CornerRoundingOptions& options = {}, CornerIndices* corners = nullptr,
                     CornerRoundingStats* stats = nullptr, SplineRanges* splines = nullptr);
Points smooth_polyline(Points points, const NoiseOptions& options = {}, CornerIndices* corners = nullptr,
                       SplineRanges* splines = nullptr, const AdaptiveOptions* adaptive = nullptr);
Points adaptive_resample_polyline(Points points, const AdaptiveOptions& options = {}, CornerIndices* corners = nullptr,
                                  SplineRanges* splines = nullptr);

Points remove_collinear_points(Points points, const CollinearOptions& options = {}, CornerIndices* corners = nullptr,
                               SplineRanges* splines = nullptr);

} // namespace pathrefine
