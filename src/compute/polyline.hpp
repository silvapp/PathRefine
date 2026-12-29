#pragma once

#include "common.hpp"
#include <limits>
#include <stdexcept>
#include <utility>

namespace pathrefine {

inline void validate_corner_indices(const CornerIndices& corners, std::size_t count) {
    if (!corners.empty() && (corners.back() >= count || !std::is_sorted(corners.begin(), corners.end()))) {
        throw std::invalid_argument("Protected corner indices must be ordered vertices of the input segment.");
    }
}

inline CornerIndices remove_consecutive_duplicates(Points& points, const CornerIndices* protected_corners) {
    if (!protected_corners || protected_corners->empty()) {
        points.erase(std::unique(points.begin(), points.end(), same_point), points.end());
        return {};
    }
    const auto& input = *protected_corners;
    validate_corner_indices(input, points.size());
    CornerIndices corners;
    corners.reserve(input.size());
    auto next = input.begin();
    std::size_t count = 0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (count == 0 || !same_point(points[i], points[count - 1])) {
            if (count != i) { points[count] = points[i]; }
            ++count;
        }
        while (next != input.end() && *next == i) {
            if (corners.empty() || corners.back() != count - 1) { corners.push_back(count - 1); }
            ++next;
        }
    }
    points.resize(count);
    if (count > 1 && corners.back() == count - 1 && same_point(points.front(), points.back())) {
        corners.pop_back();
        if (corners.empty() || corners.front() != 0) { corners.insert(corners.begin(), 0); }
    }
    return corners;
}

// Each span filter returns its two exact endpoints. Record the indices while
// joining spans so repeated visits to the same XYZ remain distinct.
template<class FilterRange>
Points filter_between_corners(const Points& points, CornerIndices& corners, const FilterRange& filter_range) {
    Points result{points.front()};
    result.reserve(points.size());
    std::size_t start = 0;
    const auto append_to = [&](std::size_t end) {
        if (end == start) { return; }
        const auto span = filter_range(start, end);
        result.insert(result.end(), span.begin() + 1, span.end());
        start = end;
    };
    for (auto& corner : corners) {
        append_to(corner);
        corner = result.size() - 1;
    }
    append_to(points.size() - 1);
    return result;
}

inline Point segment_projection_offset(Point offset, Point vec, double denom, double degenerate_threshold) {
    if (denom <= degenerate_threshold) { return offset; }
    const double projection = pathrefine::clamp(pathrefine::dot(offset, vec) / denom, 0.0, 1.0);
    return offset - vec * projection;
}

inline Point point_to_segment_offset(const Point& point, const Point& start, const Point& end, double degenerate_threshold) {
    const Point vec = end - start;
    return segment_projection_offset(point-start,vec,norm_sq(vec),degenerate_threshold);
}

inline double point_to_segment_distance_sq(const Point& point, const Point& start, const Point& end, double degenerate_threshold = 1e-15) {
    return pathrefine::norm_sq(point_to_segment_offset(point, start, end, degenerate_threshold));
}

// Check the complete source subpath for each chord, not just the sampled output
// vertices. Monotone projections give an order-preserving correspondence along
// the chord; convexity then bounds both polylines, including their edge interiors.
inline bool chord_fits(const Points& source, std::size_t first, std::size_t end,
    Point a, Point b, double tolerance, bool strict_progress=false) {
    const Point chord=b-a;
    const double magnitude=std::hypot(chord.x,chord.y,chord.z);
    if (!std::isfinite(magnitude) || magnitude==0) { return false; }
    const Point direction=chord/magnitude;
    double previous=0;
    for (std::size_t i=first;i<end;++i) {
        const double projection=dot(source[i]-a,direction);
        if (strict_progress && (projection<=previous || projection>=magnitude)) { return false; }
        if (projection<previous || projection>magnitude || point_to_segment_distance_sq(source[i],a,b,0)>tolerance*tolerance) { return false; }
        previous=projection;
    }
    return true;
}

inline std::size_t collinear_run_end(const Points& points, std::size_t start, std::size_t limit, double tolerance) {
    const auto fits = [&](std::size_t end) {
        return chord_fits(points, start + 1, end, points[start], points[end], tolerance, true);
    };
    std::size_t end = start + 1;
    while (end < limit) {
        const auto next = end + std::min(end - start, limit - end);
        if (fits(next)) { end = next; continue; }
        auto rejected = next;
        while (rejected - end > 1) {
            const auto middle = end + (rejected - end) / 2;
            if (fits(middle)) { end = middle; }
            else { rejected = middle; }
        }
        break;
    }
    return end;
}

// A bounded caller can abandon an outline that is already too large to use.
// Exceeding the limit returns an empty outline, never a partial one.
inline std::vector<std::size_t> rdp_indices(const Points& points, double tolerance,
        std::size_t limit = std::numeric_limits<std::size_t>::max()) {
    const std::size_t count = points.size();
    if (count <= 2 || tolerance <= 1e-12) {
        if (count > limit) { return {}; }
        std::vector<std::size_t> all;
        all.reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
            all.push_back(i);
        }
        return all;
    }

    std::size_t retained = 2;
    if (retained > limit) { return {}; }
    std::vector<char> keep(count, 0);
    keep.front() = 1;
    keep.back() = 1;
    std::vector<std::pair<std::size_t, std::size_t>> stack;
    stack.emplace_back(0, count - 1);
    const double tolerance_sq = tolerance * tolerance;

    while (!stack.empty()) {
        const auto [start, end] = stack.back();
        stack.pop_back();
        if (end <= start + 1) {
            continue;
        }
        std::size_t best_idx = start + 1;
        double best_dist = -1.0;
        for (std::size_t i = start + 1; i < end; ++i) {
            const double dist = point_to_segment_distance_sq(points[i], points[start], points[end]);
            if (dist > best_dist) {
                best_dist = dist;
                best_idx = i;
            }
        }
        if (best_dist > tolerance_sq) {
            if (++retained > limit) { return {}; }
            keep[best_idx] = 1;
            stack.emplace_back(start, best_idx);
            stack.emplace_back(best_idx, end);
        }
    }

    std::vector<std::size_t> indices;
    indices.reserve(retained);
    for (std::size_t i = 0; i < count; ++i) {
        if (keep[i]) {
            indices.push_back(i);
        }
    }
    return indices;
}

}  // namespace pathrefine
