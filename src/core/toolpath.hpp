#pragma once

#include "compute/filters.hpp"
#include <QString>
#include <optional>

namespace pathrefine {

struct StoredPoint {
    float x = 0, y = 0, z = 0;
    Point precise() const { return {x,y,z}; }
};
using StoredPoints = std::vector<StoredPoint>;

struct SegmentMetadata {
    int source_block = 0;
    std::optional<int> tool_number;
    QString tool_description;
    std::optional<double> spindle;
    std::optional<double> feed;
    std::optional<double> plunge_feed;
    std::size_t imported_segment = 0;
};

struct Segment {
    StoredPoints points;
    SegmentMetadata metadata;
    SplineRanges curves{};
};

struct Toolpath {
    std::vector<Segment> segments;
    std::vector<StoredPoints> rapid_segments;
    StoredPoints rapid_entry;
    StoredPoints rapid_exit;
    std::optional<double> z_safe;
    std::optional<double> feed;
    std::optional<double> plunge_feed;
    std::optional<int> tool;
    std::optional<double> spindle;
};

struct MaterialSize {
    double x = 0, y = 0, z = 0;
};

struct PathMetrics {
    std::size_t points = 0;
    double length = 0;
    double shortest = 0;
};

inline bool points_close(Point a, Point b, double tolerance = 1e-9) {
    return std::abs(a.x-b.x) <= tolerance && std::abs(a.y-b.y) <= tolerance &&
           std::abs(a.z-b.z) <= tolerance;
}

void require_linear_toolpath(const Toolpath& path);
StoredPoint store_point(Point point);
StoredPoints store_points(const Points& points);
Points precise_points(const StoredPoints& points);
StoredPoints flatten_path(const Toolpath& path, bool deduplicate = false);
bool equal_points(const StoredPoints& a, const StoredPoints& b, double tolerance = 0);
bool equal_geometry(const Toolpath& a, const Toolpath& b, double tolerance = 0);
PathMetrics path_metrics(const Toolpath& path);
void rebuild_rapids(Toolpath& path);

} // namespace pathrefine
