#include "filters.hpp"
#include "polyline.hpp"

namespace pathrefine {

void validate_options(const CornerDetectionOptions& options) {
    if (!std::isfinite(options.outline_tolerance) || options.outline_tolerance < 0) {
        throw std::invalid_argument("Outline tolerance must be finite and >= 0.");
    }
    if (!std::isfinite(options.corner_angle) || options.corner_angle <= 0 || options.corner_angle >= 180) {
        throw std::invalid_argument("Corner angle must be between 0 and 180 degrees.");
    }
}

CornerIndices detect_corners(const Points& points, const CornerDetectionOptions& options) {
    validate_options(options);
    validate_points(points);
    if (points.size() < 3) { return {}; }

    auto outline = rdp_indices(points, options.outline_tolerance);
    // At zero tolerance the outline contains every original vertex, including
    // zero-length moves. Keep the first occurrence of each consecutive run.
    outline.erase(std::unique(outline.begin(), outline.end(), [&](auto a, auto b) {
        return same_point(points[a], points[b]);
    }), outline.end());
    if (outline.size() < 3) { return {}; }

    const double cosine_limit = std::cos(options.corner_angle * std::acos(-1.0) / 180.0);
    const auto direction = [&](std::size_t end) {
        const auto delta = points[outline[end]] - points[outline[end - 1]];
        const double length = norm(delta);
        return length > 0 ? delta / length : Point{};
    };
    CornerIndices corners;
    auto previous = direction(1);
    if (same_point(points.front(), points.back()) && dot(direction(outline.size() - 1), previous) <= cosine_limit) {
        corners.push_back(0);
    }
    for (std::size_t i = 2; i < outline.size(); ++i) {
        const auto next = direction(i);
        if (dot(previous, next) <= cosine_limit) { corners.push_back(outline[i - 1]); }
        previous = next;
    }
    return corners;
}

} // namespace pathrefine
