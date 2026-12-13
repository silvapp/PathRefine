#include "filters.hpp"
#include "polyline.hpp"
#include "spline_sampling.hpp"

#include <optional>

namespace pathrefine {
namespace {

struct Transition {
    std::size_t first, past;
    Spline curve;
    double left, right;
};

// Work relative to the corner so small blends remain accurate at large offsets.
std::optional<Transition> fit_transition(const Points& points, const std::vector<double>& arc,
                                         std::size_t index, double width, double tolerance) {
    const double left = arc[index] - width, right = arc[index] + width;
    if (!(left > 0 && left < arc[index] && right > arc[index] && right < arc.back())) { return {}; }
    // At an exact vertex, match the edge that will remain outside the blend.
    const std::size_t first = std::lower_bound(arc.begin(), arc.end(), left) - arc.begin();
    const std::size_t past = std::upper_bound(arc.begin(), arc.end(), right) - arc.begin();
    const auto tangent = [&](std::size_t end) {
        const auto delta = points[end] - points[end - 1];
        return delta / norm(delta);
    };
    const Point u = tangent(first), v = tangent(past), origin = points[index];
    const Point a = (points[first] - origin) - u * (arc[first] - left);
    const Point b = (points[past - 1] - origin) + v * (right - arc[past - 1]);
    auto curve = corner_transition(a, b, u, v, right - left);
    const Point chord = b - a;
    for (std::size_t k = 1; k < curve.control.size(); ++k) {
        if (dot(curve.control[k] - curve.control[k-1], chord) <= 1e-12 * width * width) { return {}; }
    }
    if (norm(curve.evaluate(.5)) > tolerance) { return {}; }

    Points source{a};
    std::vector<double> parameters{0};
    for (auto k = first; k < past; ++k) {
        const double t = (arc[k] - left) / (right - left);
        if (t <= parameters.back() || t >= 1) { continue; }
        source.push_back(points[k] - origin);
        parameters.push_back(t);
    }
    source.push_back(b);
    parameters.push_back(1);
    if (!spline_within_deviation(curve, curve.derivative(), source, parameters, tolerance, nullptr)) { return {}; }
    return Transition{first, past, std::move(curve), left, right};
}

// At sample sites the analytic deviation certificate already applies.
// Between sites the two polylines differ linearly up to each source vertex.
// Checking those remaining breakpoints bounds the entire replacement.
bool within_source(const Transition& blend, const SampledSpline& samples, const Points& points,
                   const std::vector<double>& arc, double tolerance) {
    std::size_t end = 1;
    for (auto k = blend.first; k < blend.past; ++k) {
        const double t = (arc[k] - blend.left) / (blend.right - blend.left);
        while (samples.parameters[end] < t) { ++end; }
        const double start = samples.parameters[end-1];
        const double fraction = (t - start) / (samples.parameters[end] - start);
        const Point p = samples.points[end-1] * (1 - fraction) + samples.points[end] * fraction;
        if (distance_sq(p, points[k]) > tolerance * tolerance) { return false; }
    }
    return true;
}

} // namespace

void validate_options(const CornerRoundingOptions& options) {
    if (!std::isfinite(options.chord_tolerance) || options.chord_tolerance < 0) {
        throw std::invalid_argument("Chord tolerance must be finite and >= 0.");
    }
    if (!std::isfinite(options.maximum_deviation) || options.maximum_deviation < 0) {
        throw std::invalid_argument("Maximum deviation must be finite and >= 0.");
    }
}

Points round_corners(Points points, const CornerRoundingOptions& options, CornerIndices* corners,
                     CornerRoundingStats* stats, SplineRanges* splines) {
    validate_options(options);
    if (corners) { validate_corner_indices(*corners, points.size()); }
    if (stats) { *stats = {}; }
    validate_points(points);
    if (options.maximum_deviation == 0 || points.size() < 3) { return points; }

    // Consider every change of direction. Consecutive duplicates and
    // straight runs contribute no turn. Keep original indices for anchors.
    CornerIndices candidates;
    std::size_t previous = 0, current = 0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        if (same_point(points[current], points[i])) { continue; }
        if (current != 0) {
            const auto incoming = points[current] - points[previous];
            const auto outgoing = points[i] - points[current];
            if (dot(incoming, outgoing) <= 0 || !same_point(cross(incoming, outgoing), {})) {
                candidates.push_back(current);
            }
        }
        previous = current;
        current = i;
    }
    if (candidates.empty()) { return points; }

    std::vector<double> arc(points.size());
    for (std::size_t i = 1; i < points.size(); ++i) {
        arc[i] = arc[i-1] + norm(points[i] - points[i-1]);
    }
    // Treat analytic ranges retained after deletion as immutable. Their
    // display mesh can move in the output array but must stay intact.
    CornerIndices fixed;
    if (corners) { fixed = *corners; }
    if (splines && !splines->empty()) {
        for (const auto& range : *splines) {
            for (auto i = std::size_t(range.begin); i <= std::ceil(range.end); ++i) { fixed.push_back(i); }
        }
        std::sort(fixed.begin(), fixed.end());
    }

    Points output;
    CornerIndices mapped;
    std::size_t cursor = 0, next = 0;
    auto copy_until = [&](std::size_t end) {
        while (next < fixed.size() && fixed[next] < end) {
            mapped.push_back(output.size() + (fixed[next++] - cursor));
        }
        output.insert(output.end(), points.begin() + cursor, points.begin() + end);
        cursor = end;
    };
    CornerRoundingStats counts;
    for (std::size_t j = 0; j < candidates.size(); ++j) {
        const auto i = candidates[j];
        const double center = arc[i];
        if (corners && std::binary_search(corners->begin(), corners->end(), i)) {
            ++counts.protected_count;
            continue;
        }
        // Split the space between neighbouring candidates. Keep the start,
        // end (including a closed seam) and each protected occurrence exact.
        double low = j ? arc[candidates[j-1]] : 0;
        double high = j+1 < candidates.size() ? arc[candidates[j+1]] : arc.back();
        const auto bound = std::lower_bound(fixed.begin(), fixed.end(), i);
        if (bound != fixed.begin()) { low = std::max(low, arc[bound[-1]]); }
        if (bound != fixed.end()) { high = std::min(high, arc[*bound]); }
        // Leave a short portion of the source between adjacent transitions.
        double upper = .45 * std::min(center - low, high - center);
        if (upper > 0) {
            const auto before = std::lower_bound(arc.begin(), arc.end(), center) - arc.begin() - 1;
            const auto after = std::upper_bound(arc.begin(), arc.end(), center) - arc.begin();
            const auto incoming = points[i] - points[before], outgoing = points[after] - points[i];
            if (dot(incoming, outgoing) <= (-1 + 1e-12) * norm(incoming) * norm(outgoing)) {
                ++counts.skipped;
                continue;
            }
        }
        double lower = 0;
        std::optional<Transition> best;
        const double minimum = 32 * std::numeric_limits<double>::epsilon() * arc.back();
        // Find a certified width by halving, then refine only inside the
        // bracket. No monotonicity assumption is needed for acceptance.
        for (int step = 0; step < 48 && upper > minimum; ++step) {
            const double width = step == 0 ? upper : (upper + lower) * .5;
            auto trial = fit_transition(points, arc, i, width, .9 * options.maximum_deviation);
            if (trial) {
                best = std::move(trial);
                lower = width;
            } else {
                upper = width;
            }
            if (upper - lower <= .001 * lower) { break; }
        }
        if (!best) { ++counts.skipped; continue; }

        const auto& curve = best->curve;
        const bool automatic = options.chord_tolerance == 0;
        const double budget = .1 * options.maximum_deviation;
        const double chord = automatic ? budget : options.chord_tolerance;
        const std::vector<double> anchors = automatic ? std::vector<double>{0,.25,.5,.75,1}
                                                      : std::vector<double>{0,.5,1};
        Points exact;
        for (double t : anchors) { exact.push_back(curve.evaluate(t) + points[i]); }
        const auto velocity = curve.derivative();
        auto samples = sample_spline(curve, velocity, chord, anchors, exact, points[i], false);
        if (chord > budget && !within_source(*best, samples, points, arc, options.maximum_deviation)) {
            samples = sample_spline(curve, velocity, budget, anchors, exact, points[i], false);
        }
        if (output.empty()) { output.reserve(points.size()); }
        copy_until(best->first);
        for (Point p : samples.points) {
            if (!same_point(output.back(), p)) { output.push_back(p); }
        }
        cursor = best->past;
        ++counts.rounded;
    }
    if (stats) { *stats = counts; }
    if (counts.rounded == 0) { return points; }
    copy_until(points.size());
    const auto remap = [&](std::size_t i) {
        return mapped[std::lower_bound(fixed.begin(), fixed.end(), i) - fixed.begin()];
    };
    if (corners) {
        for (auto& i : *corners) { i = remap(i); }
    }
    if (splines) {
        for (auto& range : *splines) {
            const auto first = std::size_t(range.begin);
            const double shift = double(remap(first)) - first;
            range.begin += shift;
            range.end += shift;
        }
    }
    return output;
}

} // namespace pathrefine
