#include "toolpath.hpp"
#include <limits>
#include <stdexcept>

namespace pathrefine {

void require_linear_toolpath(const Toolpath& path) {
    for (const auto& segment : path.segments) {
        if (!segment.curves.empty()) {
            throw std::invalid_argument("Enable Adaptive resampling with a positive path tolerance and apply the filters before exporting G-code.");
        }
    }
}

StoredPoint store_point(Point p) {
    const StoredPoint result{static_cast<float>(p.x),static_cast<float>(p.y),static_cast<float>(p.z)};
    if (!std::isfinite(result.x) || !std::isfinite(result.y) || !std::isfinite(result.z)) {
        throw std::invalid_argument("Coordinates exceed the finite range supported by the toolpath.");
    }
    return result;
}

StoredPoints store_points(const Points& points) {
    StoredPoints result; result.reserve(points.size());
    for (const auto& p : points) { result.push_back(store_point(p)); }
    return result;
}

Points precise_points(const StoredPoints& points) {
    Points result; result.reserve(points.size());
    for (const auto& p : points) { result.push_back(p.precise()); }
    return result;
}

StoredPoints flatten_path(const Toolpath& path, bool deduplicate) {
    StoredPoints result;
    std::size_t count = 0;
    for (const auto& segment : path.segments) { count += segment.points.size(); }
    result.reserve(count);
    for (const auto& segment : path.segments) {
        for (const auto p : segment.points) {
            if (!deduplicate || result.empty() || !points_close(result.back().precise(), p.precise())) {
                result.push_back(p);
            }
        }
    }
    return result;
}

bool equal_points(const StoredPoints& a, const StoredPoints& b, double tolerance) {
    if (a.size() != b.size()) { return false; }
    for (std::size_t i=0; i<a.size(); ++i) {
        if (!points_close(a[i].precise(),b[i].precise(),tolerance)) { return false; }
    }
    return true;
}

bool equal_geometry(const Toolpath& a, const Toolpath& b, double tolerance) {
    if (!equal_points(flatten_path(a), flatten_path(b), tolerance) ||
        !equal_points(a.rapid_entry, b.rapid_entry, tolerance) ||
        !equal_points(a.rapid_exit, b.rapid_exit, tolerance) ||
        a.rapid_segments.size() != b.rapid_segments.size() || a.z_safe != b.z_safe || a.feed != b.feed) {
        return false;
    }
    for (std::size_t i=0; i<a.rapid_segments.size(); ++i) {
        if (!equal_points(a.rapid_segments[i], b.rapid_segments[i], tolerance)) { return false; }
    }
    return true;
}

PathMetrics path_metrics(const Toolpath& path) {
    PathMetrics result;
    double minimum = std::numeric_limits<double>::infinity();
    // Measure cutting edges only: disconnected segments are not cutting moves.
    for (const auto& segment : path.segments) {
        result.points += segment.points.size();
        for (std::size_t i=1; i<segment.points.size(); ++i) {
            const double length = norm(segment.points[i].precise()-segment.points[i-1].precise());
            result.length += length;
            if (length > 0) { minimum = std::min(minimum,length); }
        }
    }
    result.shortest = std::isfinite(minimum) ? minimum : 0;
    return result;
}

void rebuild_rapids(Toolpath& path) {
    path.rapid_segments.clear(); path.rapid_entry.clear(); path.rapid_exit.clear();
    if (path.segments.empty()) { return; }
    auto clearance = [&](StoredPoint p) {
        if (path.z_safe) { p.z=store_point({p.x,p.y,*path.z_safe}).z; }
        return p;
    };
    for (std::size_t i=1; i<path.segments.size(); ++i) {
        const auto a=path.segments[i-1].points.back(), b=path.segments[i].points.front();
        if (points_close(a.precise(),b.precise(),1e-6)) { path.rapid_segments.emplace_back(); }
        else { path.rapid_segments.push_back(path.z_safe ? StoredPoints{a,clearance(a),clearance(b)} : StoredPoints{a,b}); }
    }
    if (path.z_safe) {
        const auto first=path.segments.front().points.front(), last=path.segments.back().points.back();
        path.rapid_entry={clearance(first),first}; path.rapid_exit={last,clearance(last)};
    }
}
} // namespace pathrefine
