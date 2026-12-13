#include "filters.hpp"
#include "polyline.hpp"

namespace pathrefine {
namespace {

std::size_t collinear_run_end(const Points& points, std::size_t start, std::size_t limit, double tolerance) {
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

// Project a spline color boundary onto the chord replacing its original edges.
double remap_boundary(double vertex, const Points& points, const CornerIndices& kept) {
    const auto next = std::lower_bound(kept.begin(), kept.end(), vertex);
    const auto index = next - kept.begin();
    if (*next == vertex) { return double(index); }
    const auto first = next[-1];
    if (*next == first + 1) { return double(index - 1) + (vertex - double(first)); }
    const auto edge = static_cast<std::size_t>(vertex);
    const Point offset = (points[edge] - points[first]) + (points[edge+1] - points[edge]) * (vertex - double(edge));
    const Point chord = points[*next] - points[first];
    return double(index - 1) + clamp(dot(offset,chord) / norm_sq(chord), 0., 1.);
}

} // namespace

void validate_options(const CollinearOptions& options) {
    if (!std::isfinite(options.tolerance) || options.tolerance < 0) {
        throw std::invalid_argument("Collinear tolerance must be finite and >= 0.");
    }
}

Points remove_collinear_points(Points points, const CollinearOptions& options, CornerIndices* corners,
                               SplineRanges* splines) {
    validate_options(options);
    validate_points(points);
    if (corners) { validate_corner_indices(*corners, points.size()); }
    if (options.tolerance == 0 || points.size() < 3) { return points; }
    const auto last = points.size() - 1;
    const bool closed = same_point(points.front(), points.back());
    if (closed && last <= 3) { return points; }

    CornerIndices kept{0};
    std::size_t corner = 0, range = 0;
    for (std::size_t start = 0; start < last;) {
        auto limit = closed && kept.size() < 3 ? last - (3 - kept.size()) : last;
        if (corners) {
            while (corner < corners->size() && (*corners)[corner] <= start) { ++corner; }
            if (corner < corners->size()) { limit = std::min(limit, (*corners)[corner]); }
        }
        // Analytic curves own their display samples. Only simplify linear stretches.
        if (splines) {
            while (range < splines->size() && (!(*splines)[range].geometry || (*splines)[range].end <= start)) { ++range; }
            if (range < splines->size()) {
                const auto first = static_cast<std::size_t>((*splines)[range].begin);
                limit = first <= start ? start + 1 : std::min(limit, first);
            }
        }
        start = collinear_run_end(points, start, limit, options.tolerance);
        kept.push_back(start);
    }
    if (kept.size() == points.size()) { return points; }
    if (corners) {
        for (auto& vertex : *corners) {
            vertex = std::lower_bound(kept.begin(), kept.end(), vertex) - kept.begin();
        }
    }
    if (splines) {
        for (auto& span : *splines) {
            span.begin = remap_boundary(span.begin, points, kept);
            span.end = remap_boundary(span.end, points, kept);
        }
    }
    for (std::size_t i = 0; i < kept.size(); ++i) { points[i] = points[kept[i]]; }
    points.resize(kept.size());
    return points;
}

} // namespace pathrefine
