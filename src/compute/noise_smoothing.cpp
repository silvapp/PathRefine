#include "filters.hpp"
#include "parallel_ranges.hpp"
#include "polyline.hpp"
#include "spline_math.hpp"
#include "spline_sampling.hpp"

#include <functional>
#include <future>
#include <limits>
#include <numeric>
#include <optional>
#include <stdexcept>

namespace pathrefine {
namespace {

struct CubicBasisSite {
    std::array<double, 4> values;
    int first;

    Point evaluate(const Points& control) const {
        Point result;
        for (int j = 0; j < 4; ++j) { result = result + control[first + j] * values[j]; }
        return result;
    }
};

struct Join {
    Point tangent;
    // A tangent arc may meet a straight with a nonzero curvature.
    // Retry joins always specify both derivatives.
    std::optional<Point> curvature = Point{};
};

struct JoinConditions {
    std::optional<Join> start, end;
    bool beside_line = false;
};

std::vector<double> fitting_knots(const std::vector<double>& u, std::size_t count, bool periodic) {
    std::vector<double> knots(4, 0.0);
    if (periodic) {
        // The seam has the same support on both sides as any interior site.
        // A clamped cubic with matching end derivatives has count - 3 spans.
        for (std::size_t i = 1; i < count - 3; ++i) {
            knots.push_back(static_cast<double>(i) / (count - 3));
        }
    } else {
        // At full refinement these are the cubic not-a-knot interpolation sites.
        const double step = static_cast<double>(u.size() - 1) / (count - 1);
        for (std::size_t i = 2; i + 2 < count; ++i) {
            const auto index = static_cast<std::size_t>(std::nearbyint(i * step));
            knots.push_back(u[index]);
        }
    }
    knots.insert(knots.end(), 4, 1.0);
    return knots;
}

// Both grids distribute simple knots in arc length between transitions.
void append_interior_knots(std::vector<double>& knots, double lo, double hi, std::size_t spans) {
    for (std::size_t j = 1; j < spans; ++j) {
        knots.push_back(lo + (hi - lo) * (double(j) / spans));
    }
}

std::vector<double> finish_grid(std::vector<double> knots, std::size_t control_limit) {
    knots.push_back(1.0);
    if (knots.size() > control_limit + 1 ||
        std::adjacent_find(knots.begin() + 3, knots.end(), std::greater_equal<double>()) != knots.end()) {
        return {};
    }
    knots.insert(knots.end(), 3, 1.0);
    return knots;
}

// Tight fillets and broad arcs can have very different sample spacing.
// Redistribute knots by arc length within each run of similar spacing.
// Bracket large spacing changes between well-sampled arcs. Keep a single
// knot next to a short residual edge on an open span.
std::vector<double> mixed_spacing_knots(const std::vector<double>& u, std::size_t control_limit,
                                        CornerIndices& sparse_edges, bool periodic, bool beside_line) {
    const auto last = u.size() - 1;
    struct Boundary { std::size_t index; double offset; };
    const double ratio = periodic ? 2.0 : 1.5;
    const auto jump = [&](std::size_t i) {
        const double left = i ? u[i] - u[i-1] : 1.0 - u[last-1];
        const double right = u[i+1] - u[i];
        const double shorter = std::min(left, right);
        return std::max(left, right) > ratio * shorter ? shorter : 0.0;
    };
    std::vector<Boundary> boundaries{{0, periodic ? jump(0) / 3.0 : 0.0}};
    const std::size_t per_boundary = periodic ? 2 : 1;
    for (std::size_t i = 1; i < last; ++i) {
        const double width = jump(i);
        if (width > 0) {
            const bool bracket = periodic || (beside_line && std::max(u[i] - u[i-1], u[i+1] - u[i]) > 2.0 * width);
            boundaries.push_back({i, bracket ? width / 3.0 : 0.0});
            if (per_boundary * boundaries.size() >= control_limit) { return {}; }
        }
    }
    if (boundaries.size() == 1 && !boundaries.front().offset) { return {}; }
    boundaries.push_back({last, boundaries.front().offset});

    // Reserve room for the transition knots and clamped ends. Keep at least
    // three source edges per ordinary interval, as in arc-length refinement.
    auto reserved = per_boundary * boundaries.size() + 2;
    if (beside_line) {
        for (std::size_t i = 1; i + 1 < boundaries.size(); ++i) {
            auto& boundary = boundaries[i];
            if (boundary.index - boundaries[i-1].index < 3 || boundaries[i+1].index - boundary.index < 3) {
                boundary.offset = 0.0;
            }
            if (boundary.offset > 0) { ++reserved; }
        }
    }
    if (reserved >= control_limit) { return {}; }
    const auto budget = control_limit - reserved;
    const auto stride = std::max<std::size_t>(3, (last + budget - 1) / budget);
    std::vector<double> knots(4, 0.0);
    for (std::size_t i = 1; i < boundaries.size(); ++i) {
        const auto [first, left] = boundaries[i-1];
        const auto [end, right] = boundaries[i];
        const double lo = u[first] + left, hi = u[end] - right;
        if (first != 0 || left > 0) { knots.push_back(lo); }
        append_interior_knots(knots, lo, hi, (end - first) / stride);
        if (right > 0) { knots.push_back(hi); }
        if (end - first < 3) {
            for (auto edge = first; edge < end; ++edge) { sparse_edges.push_back(edge); }
        }
    }
    return finish_grid(std::move(knots), control_limit);
}

// The vector's magnitude is the reciprocal circumradius. Its direction
// distinguishes opposite turns and changes of bending plane in XYZ.
Point oriented_curvature(Point a, Point b) {
    const double chord = norm(a + b);
    if (chord == 0.) { return {}; }
    return cross(a / norm(a), b / norm(b)) * (2. / chord);
}

// A blend can reach a circular arc with almost no change in point spacing.
// Look inward from each straight for a nearly flat shoulder followed by
// three consistent curvatures. A simple knot keeps the join free to move.
std::vector<double> blend_arc_knots(const Points& points, const std::vector<double>& u,
                                    const JoinConditions& joins, const std::vector<double>& mixed,
                                    std::size_t limit) {
    const auto last = points.size() - 1;
    const auto arc_start = [&](const std::optional<Join>& join, bool reverse) {
        const auto boundary = reverse ? last : 0;
        if (!join || !join->curvature) { return boundary; }
        const auto at = [&](std::size_t offset) {
            const auto i = reverse ? last - offset : offset;
            return oriented_curvature(points[i] - points[i-1], points[i+1] - points[i]);
        };
        for (std::size_t i = 3; i + 3 <= last; ++i) {
            const Point here = at(i);
            const double quarter_sq = norm_sq(here) / 16.;
            if (norm_sq(at(i-1)) < quarter_sq && distance_sq(here, at(i+1)) < quarter_sq &&
                distance_sq(here, at(i+2)) < quarter_sq) {
                return reverse ? last - i : i;
            }
        }
        return boundary;
    };
    const auto first = arc_start(joins.start, false), end = arc_start(joins.end, true);
    if (first + 3 > end) { return {}; }
    // A knot inside the transition edge already resolves the shoulder,
    // including the pairs bracketing a large spacing change.
    const bool missing_start = first > 0 && std::none_of(mixed.begin(), mixed.end(), [&](double t) {
        return u[first-1] < t && t <= u[first];
    });
    const bool missing_end = end < last && std::none_of(mixed.begin(), mixed.end(), [&](double t) {
        return u[end] <= t && t < u[end+1];
    });
    if (!missing_start && !missing_end) { return {}; }

    // Resolve the changing curvature of each blend with two edges per
    // interval. Keep the usual three on the arc and respect the fit budget.
    const auto budget = limit - 3;
    const auto stride = std::max<std::size_t>(2, (last + budget - 1) / budget);
    std::vector<double> knots(4, 0.);
    if (first > 0) {
        append_interior_knots(knots, 0., u[first], first / stride);
        knots.push_back(u[first]);
    }
    append_interior_knots(knots, u[first], u[end], (end - first) / std::max<std::size_t>(3, stride));
    if (end < last) {
        knots.push_back(u[end]);
        append_interior_knots(knots, u[end], 1., (last - end) / stride);
    }
    return finish_grid(std::move(knots), limit);
}

std::size_t edge_at(const std::vector<double>& u, double t) {
    const std::size_t next = std::upper_bound(u.begin(), u.end(), t) - u.begin();
    return std::min(next - 1, u.size() - 2);
}

Point on_edge(const Points& points, const std::vector<double>& u, std::size_t edge, double t) {
    const double fraction = (t - u[edge]) / (u[edge+1] - u[edge]);
    return points[edge] + (points[edge+1] - points[edge]) * fraction;
}

enum class OutlineGrid { open, periodic, sparse_periodic };
constexpr double coarse_outline_scale = 8.0;
constexpr double rms_floor_fraction = 0.25;

std::vector<double> outline_knots(const Points& points, const std::vector<double>& u,
        const CornerIndices& outline, double tolerance, double length, OutlineGrid grid) {
    std::vector<double> interior;
    const double relative_allowance = tolerance / length;
    const bool sparse = grid == OutlineGrid::sparse_periodic;
    const double probe = coarse_outline_scale * relative_allowance;
    auto add_bend = [&](std::size_t left, std::size_t vertex, std::size_t right) {
        const Point incoming = points[vertex] - points[left], outgoing = points[right] - points[vertex];
        const double sine = std::sin(0.5 * direction_angle(incoming, outgoing));
        const double site = u[vertex];
        const double available = std::min((vertex == 0 ? 1.0 : site) - u[left], u[right] - site) / 3.0;
        // A chord across a sharp turn at arc distance d cuts inside by d*sin(angle/2).
        // If that offset spans the entire probe, the turn is isolated on this outline.
        // The seam can truncate one approach. Still center turns above
        // 60 degrees next to it, but search only inside the available arc.
        const bool near_seam = left == 0 || right + 1 == u.size();
        const bool isolated = available * sine > probe || (near_seam && sine > .5);
        const double radius = std::min(available, probe);
        if (sparse && isolated && vertex != 0) {
            // RDP can pick the shoulder of a fillet. Center the probe on the
            // local extremum along the angle bisector. Never move the seam.
            const Point outward = incoming / norm(incoming) - outgoing / norm(outgoing);
            const auto first = std::lower_bound(u.begin(), u.end(), site - radius);
            for (auto it = first; it != u.end() && *it <= site + radius; ++it) {
                const auto i = it - u.begin();
                if (dot(points[i] - points[vertex], outward) > 0) { vertex = i; }
            }
        }
        const double center = u[vertex];
        if (vertex != 0) { interior.push_back(center); }
        if (sine == 0.0) { return; }
        const double left_end = vertex == 0 ? 1.0 : center;
        const auto bracket = [&](double width) {
            interior.push_back(left_end - width);
            interior.push_back(center + width);
        };
        if (!sparse) {
            bracket(std::min(available, 1.5 * relative_allowance / sine));
            return;
        }

        const double left_gap = left_end - u[left], right_gap = u[right] - center;
        // The seam is fixed, so the closest turn can use half the gap.
        const double room = std::min(left_gap, right_gap) / (near_seam ? 2.0 : 3.0);
        const auto at = [&](double t) { return on_edge(points, u, edge_at(u, t), t); };
        const auto a = at(left_end - radius), b = at(center + radius);
        const double sag = std::sqrt(point_to_segment_distance_sq(points[vertex], a, b, 0.)) / length;
        const double width = std::min(room, 2.0 * relative_allowance / sine);
        if (vertex == 0 && sag <= relative_allowance) {
            // The seam must interpolate its input point. Localize the effect
            // between long approaches or when it exceeds the RMS floor.
            if (sag > rms_floor_fraction * relative_allowance || available > probe) { bracket(width); }
        } else if (!isolated) {
            // A jump in outline spacing can mark a fillet shoulder.
            // Extend support farther onto the long approach, keeping the
            // knot on each side inside its own third of the gap.
            const bool uneven = std::max(left_gap, right_gap) > 2.0 * std::min(left_gap, right_gap);
            if (sag + probe * sine > (uneven ? .5 : 1.0) * relative_allowance) {
                interior.push_back(left_end - std::min(left_gap / 3.0, 2.0 * available));
                interior.push_back(center + std::min(right_gap / 3.0, 2.0 * available));
            }
        } else if (sag > relative_allowance) {
            // A rounded turn falls short of the sharp turn's sag. Estimate the
            // transition extent as four times the equivalent arc distance.
            // Two pairs of simple knots let the tangent change within the
            // fillet without bending the long spans on either side.
            const double outer = std::min(room, 4.0 * (radius - sag / sine));
            if (outer > width) {
                bracket(outer);
                bracket(outer / 3.0);
            } else {
                bracket(width);
            }
        }
    };
    for (std::size_t i = 1; i + 1 < outline.size(); ++i) {
        add_bend(outline[i-1], outline[i], outline[i+1]);
    }
    if (grid != OutlineGrid::open && outline.size() > 2) {
        add_bend(outline[outline.size()-2], 0, outline[1]);
    }
    std::sort(interior.begin(), interior.end());
    interior.erase(std::unique(interior.begin(), interior.end()), interior.end());
    std::vector<double> knots(4, 0.0);
    for (double site : interior) {
        if (site > 0.0 && site < 1.0) { knots.push_back(site); }
    }
    knots.insert(knots.end(), 4, 1.0);
    return knots;
}

// Measure bending over a common arc length, independent of how finely the
// input was sampled. The squared second difference is proportional to squared
// curvature at this scale. Reserve extra knots for above-average bends.
std::vector<double> loop_bend_weights(const Points& points, const std::vector<double>& u,
                                      const std::vector<double>& knots, double span) {
    const auto at = [&](double t) { return on_edge(points, u, edge_at(u, t), t); };
    std::vector<double> weights(knots.size());
    double mean = 0.0;
    for (std::size_t i = 4; i + 3 < knots.size(); ++i) {
        const double t = (knots[i-1] + knots[i]) * .5;
        if (t <= span || t >= 1.0 - span) { continue; }
        const Point center = at(t);
        weights[i] = norm_sq((at(t - span) - center) + (at(t + span) - center));
        mean += (knots[i] - knots[i-1]) * weights[i];
    }
    for (std::size_t i = 4; i + 3 < knots.size(); ++i) {
        weights[i] = (knots[i] - knots[i-1]) * std::max(0.0, weights[i] - mean);
    }
    return weights;
}

// Bound the ratio of smoothing distance to knot spacing on new subdivisions.
constexpr double max_span_ratio = 8.0;

// Keep the coarse turn knots and distribute extra controls by arc length.
std::vector<double> refine_loop_knots(const std::vector<double>& knots, const std::vector<double>& u,
                                      const Points& points, std::size_t limit, double reference_span) {
    if (knots.size() >= limit + 4) { return {}; }
    const auto extra = limit - (knots.size() - 4);
    std::size_t allocated = 0;
    for (std::size_t i = 4; i < knots.size(); ++i) {
        allocated += static_cast<std::size_t>((knots[i] - knots[i-1]) * extra);
    }
    const auto bends = reference_span > 0.0 ? loop_bend_weights(points, u, knots, reference_span)
                                            : std::vector<double>{};
    const double total = std::accumulate(bends.begin(), bends.end(), 0.0);
    const auto remaining = extra - allocated;
    std::vector<double> refined(4, 0.0);
    refined.reserve(limit + 4);
    for (std::size_t i = 4; i < knots.size(); ++i) {
        const double start = knots[i-1], width = knots[i] - start;
        auto pieces = 1 + static_cast<std::size_t>(width * extra);
        if (total > 0.0) {
            const auto share = static_cast<std::size_t>(remaining * (bends[i] / total));
            const auto cap = static_cast<std::size_t>(max_span_ratio * width / reference_span);
            if (cap > pieces) { pieces += std::min(cap - pieces, share); }
        } else if (allocated < extra && width > 0.0 && pieces == 1) {
            // On the dense retry grid, use the remainder on short fillets
            // with at least six edges and twice the mean sampling density.
            const auto edges = edge_at(u, knots[i]) - edge_at(u, start);
            if (edges >= 6 && edges > 2.0 * width * (u.size() - 1)) {
                ++pieces;
                ++allocated;
            }
        }
        for (std::size_t j = 1; j < pieces; ++j) {
            refined.push_back(start + width * (double(j) / pieces));
        }
        refined.push_back(knots[i]);
    }
    if (refined.size() == knots.size()) { return {}; }
    return refined;
}

Point guide_point(const Points& points, const std::vector<double>& u, double site,
                  double radius, double max_shift) {
    const Point center = on_edge(points, u, edge_at(u, site), site);
    const double start = site - radius, end = site + radius;
    if (end <= start) { return center; }
    // Integrate the original polyline in arc length. Averaging offsets in the
    // window avoids subtracting nearly equal full-path integrals at short knots.
    double t = start;
    std::size_t edge = edge_at(u, t);
    Point offset = on_edge(points, u, edge, t) - center, mean_offset;
    while (t < end && edge + 1 < u.size()) {
        const double next = std::min(end, u[edge+1]);
        const Point next_offset = on_edge(points, u, edge, next) - center;
        mean_offset = mean_offset + (offset + next_offset) * (0.5 * ((next - t) / (end - start)));
        t = next;
        offset = next_offset;
        ++edge;
    }
    const double shift = norm(mean_offset);
    if (shift > max_shift) { mean_offset = mean_offset * (max_shift / shift); }
    return center + mean_offset;
}

void add_direction_guide(std::vector<std::vector<double>>& normal, Points& projected,
        const Points& points, const std::vector<double>& u, const std::vector<double>& knots, double allowance) {
    Point previous = points.front();
    double previous_site = 0.0;
    for (std::size_t i = 1; i < projected.size(); ++i) {
        // At Greville sites a linear control polygon reproduces a straight
        // line exactly. Adjacent control differences determine spline tangents.
        const double site = (knots[i+1] + knots[i+2] + knots[i+3]) / 3.0;
        const double radius = std::min({0.5 * (knots[i+3] - knots[i+1]), site, 1.0 - site});
        const Point guide = guide_point(points, u, site, radius, allowance * 0.25);
        // Source quadrature weights sum to two. Weight differences at a
        // length of four local control intervals in the same position units.
        constexpr double guide_intervals = 4.0;
        const double weight = 2.0 * (site - previous_site) * guide_intervals * guide_intervals;
        const Point delta = (guide - previous) * weight;
        normal[i-1][0] += weight;
        normal[i][0] += weight;
        normal[i][1] -= weight;
        projected[i-1] = projected[i-1] - delta;
        projected[i] = projected[i] + delta;
        previous = guide;
        previous_site = site;
    }
}

struct DerivativePenalty {
    double strength = 0.0;
    double reference_span = 0.0;
};

// On each cubic knot span the third derivative is constant and depends on
// four controls. Penalize its squared norm integrated in source arc length.
// Smoothing lengths are fractions of the source length.
void add_third_derivative_penalty(std::vector<std::vector<double>>& normal,
                                  const std::vector<double>& knots, DerivativePenalty penalty, bool periodic) {
    for (std::size_t i = 0; i + 3 < normal.size(); ++i) {
        const double width = knots[i+4] - knots[i+3];
        const double left_scale = 6.0 * width / (knots[i+4] - knots[i+2]);
        const double right_scale = 6.0 * width / (knots[i+5] - knots[i+3]);
        const double left = left_scale * width / (knots[i+4] - knots[i+1]);
        const double middle = (left_scale + right_scale) * width / (knots[i+5] - knots[i+2]);
        const double right = right_scale * width / (knots[i+6] - knots[i+3]);
        // This row evaluates width^3 times the third derivative.
        const std::array<double,4> row{-left, left+middle, -middle-right, right};
        // The penalty scales with the sixth power of the smoothing length.
        // On the bend-refined grid use one physical distance even when the
        // knot spacing changes. Otherwise halving the spacing would weaken
        // smoothing by 64 at the very bends we want to resolve. Shorter
        // brackets around sharp turns and the seam retain local smoothing.
        const double relative_width = width * (normal.size() - 3);
        const bool shared = penalty.reference_span > 0.0 && width * max_span_ratio >= penalty.reference_span;
        const double local_scale = periodic && relative_width > 1.0 ? 1.0 / relative_width : 1.0;
        // On open blends the reference is a floor. A broader arc keeps
        // its full local smoothing distance across the transition.
        double scale = shared ? penalty.reference_span / width : local_scale;
        if (!periodic) { scale = std::max(1.0, scale); }
        const double cube = scale * scale * scale;
        const double local_strength = !shared && periodic && relative_width < .5
            ? std::min(penalty.strength, 1.0 / 64) : penalty.strength;
        const double weight = 2.0 * width * local_strength * cube * cube;
        for (int j = 0; j < 4; ++j) {
            for (int k = 0; k <= j; ++k) { normal[i+j][j-k] += weight * row[j] * row[k]; }
        }
    }
}

std::optional<Spline> fit_spline(
    const Points& points, const std::vector<double>& u, const std::vector<double>& weights,
    std::vector<double> knots, const std::vector<std::size_t>& anchors, bool periodic,
    const JoinConditions& joins, double length, double guide_allowance, DerivativePenalty penalty,
    std::vector<CubicBasisSite>& sites, const CornerIndices& sparse_edges
) {
    // Give each curvature constraint its own local degree of freedom.
    if (joins.start && joins.start->curvature) {
        const double knot = 0.5 * std::min(u[1], knots[4]);
        if (knot <= 0.0) { return std::nullopt; }
        knots.insert(knots.begin() + 4, knot);
    }
    if (joins.end && joins.end->curvature) {
        const double previous = std::max(u[u.size() - 2], knots[knots.size() - 5]);
        const double knot = 0.5 * (1.0 + previous);
        if (knot <= previous || knot >= 1.0) { return std::nullopt; }
        knots.insert(knots.end() - 4, knot);
    }
    const std::size_t count = knots.size() - 4;

    // Only four cubic basis functions overlap at a point. Accumulate directly
    // into a banded system without constructing a dense N x controls matrix.
    std::vector<std::vector<double>> normal(count, std::vector<double>(4, 0.0));
    Points projected(count);
    sites.resize(u.size());
    auto evaluate_site = [&](std::size_t row, int& first) {
        auto& site = sites[row];
        first = bspline_nonzero_basis(u[row], static_cast<int>(count), 3, knots, site.values, first);
        site.first = first;
    };
    auto accumulate = [&](const CubicBasisSite& site, Point point, double weight, int begin, int end) {
        const auto& basis = site.values;
        for (int i = begin; i < end; ++i) {
            const double weighted = weight * basis[i];
            projected[site.first + i] = projected[site.first + i] + point * weighted;
            for (int j = 0; j <= i; ++j) {
                normal[site.first + i][i - j] += weighted * basis[j];
            }
        }
    };
    auto accumulate_site = [&](std::size_t row, int begin, int end) {
        accumulate(sites[row], points[row], weights[row], begin, end);
    };
    constexpr std::size_t samples_per_chunk = 2048;
    if (u.size() < 2 * samples_per_chunk) {
        int first = 0;
        for (std::size_t row = 0; row < u.size(); ++row) {
            evaluate_site(row, first);
            accumulate_site(row, 0, 4);
        }
    } else {
        parallel_ranges(u.size(), samples_per_chunk, [&](std::size_t begin, std::size_t end) {
            const auto interior = knots.begin() + 4;
            int first = static_cast<int>(std::upper_bound(interior, knots.end() - 4, u[begin]) - interior);
            for (auto row = begin; row < end; ++row) { evaluate_site(row, first); }
        });
        // Assign entire control rows to a worker. Each sample contributes to four
        // consecutive controls. Visit contributing samples in their original order
        // to preserve even the rounding of the serial normal equations.
        const auto before_control = [](const CubicBasisSite& site, int control) {
            return site.first < control;
        };
        parallel_ranges(count, 4, [&](std::size_t begin, std::size_t end) {
            const int first = static_cast<int>(begin), last = static_cast<int>(end);
            if (begin==0 && end==count) {
                for (std::size_t row=0; row<u.size(); ++row) { accumulate_site(row,0,4); }
                return;
            }
            const auto start = std::lower_bound(sites.begin(), sites.end(), first - 3, before_control);
            const auto stop = std::lower_bound(start, sites.end(), last, before_control);
            for (auto it = start; it != stop; ++it) {
                accumulate_site(it - sites.begin(), std::max(0, first - it->first),
                                std::min(4, last - it->first));
            }
        });
    }
    // A cubic can bow between two distant endpoints. Replace the single
    // trapezoid on sparse edges with three, keeping the total weight and
    // the original sites for the RMS and continuous deviation checks.
    for (const auto edge : sparse_edges) {
        const double step = (u[edge+1] - u[edge]) / 3;
        accumulate(sites[edge], points[edge], -2 * step, 0, 4);
        accumulate(sites[edge+1], points[edge+1], -2 * step, 0, 4);
        for (int j : {1, 2}) {
            CubicBasisSite site;
            site.first = bspline_nonzero_basis(u[edge] + j * step, static_cast<int>(count), 3,
                                               knots, site.values, sites[edge].first);
            const Point point = points[edge] + (points[edge+1] - points[edge]) * (j / 3.0);
            accumulate(site, point, 2 * step, 0, 4);
        }
    }
    if (guide_allowance > 0.0) { add_direction_guide(normal, projected, points, u, knots, guide_allowance); }
    if (penalty.strength > 0.0) { add_third_derivative_penalty(normal, knots, penalty, periodic); }
    std::vector<std::vector<double>> constraints;
    Points values;
    for (const auto anchor : anchors) {
        const auto& site = sites[anchor];
        std::vector<double> row(count, 0.0);
        std::copy(site.values.begin(), site.values.end(), row.begin() + site.first);
        constraints.push_back(std::move(row));
        values.push_back(points[anchor]);
    }
    // A clamped cubic's first three controls determine position, velocity
    // and acceleration. Express both derivatives in source arc length so
    // unequal retry spans share a unit tangent and a curvature vector.
    std::vector<std::pair<std::size_t, Point>> fixed_controls;
    auto constrain_join = [&](const Join& join, bool start) {
        const double h = length * (start ? knots[4] : 1.0 - knots[count - 1]);
        const double k = length * (start ? knots[5] : 1.0 - knots[count - 2]);
        const Point endpoint = start ? points.front() : points.back();
        const Point direction = start ? join.tangent : join.tangent * -1.0;
        auto fix = [&](std::size_t offset, Point value) {
            fixed_controls.emplace_back(start ? offset : count - 1 - offset, value);
        };
        fix(1, endpoint + direction * (h / 3.0));
        if (join.curvature) {
            fix(2, endpoint + direction * ((h + k) / 3.0) + *join.curvature * (h * k / 6.0));
        }
    };
    if (joins.start) { constrain_join(*joins.start, true); }
    if (joins.end) { constrain_join(*joins.end, false); }
    for (const auto& [index, value] : fixed_controls) {
        constraints.emplace_back(count, 0.0);
        constraints.back()[index] = 1.0;
        values.push_back(value);
    }
    if (periodic) {
        // Derivative rows involve only the first/last three controls. Packing
        // them into XYZ avoids an otherwise quadratic identity basis matrix.
        Spline unit{knots, Points(count), 3};
        unit.control[0] = unit.control[count - 3] = {1.0, 0.0, 0.0};
        unit.control[1] = unit.control[count - 2] = {0.0, 1.0, 0.0};
        unit.control[2] = unit.control[count - 1] = {0.0, 0.0, 1.0};
        for (int order = 1; order <= 2; ++order) {
            unit = unit.derivative();
            const Point start = unit.evaluate(0.0), end = unit.evaluate(1.0);
            std::vector<double> row(count, 0.0);
            row[0] = start.x; row[1] = start.y; row[2] = start.z;
            row[count - 3] = -end.x; row[count - 2] = -end.y; row[count - 1] = -end.z;
            const double norm = std::sqrt(norm_sq(start) + norm_sq(end));
            for (double& value : row) { value /= norm; }
            constraints.push_back(std::move(row));
            values.push_back({});
        }
    }
    const auto factor = factor_banded_normal_matrix(std::move(normal), 3);
    if (!factor) { return std::nullopt; }
    Points controls = solve_banded_cholesky(*factor, projected);
    std::vector<std::vector<double>> influence;
    for (const auto& row : constraints) {
        influence.push_back(solve_banded_cholesky(*factor, row));
    }
    const std::size_t size = constraints.size();
    std::vector<std::vector<double>> schur(size, std::vector<double>(size, 0.0));
    Points rhs(size);
    for (std::size_t i = 0; i < size; ++i) {
        rhs[i] = Point{} - values[i];
        for (std::size_t k = 0; k < count; ++k) {
            if (constraints[i][k] == 0.0) { continue; }
            rhs[i] = rhs[i] + controls[k] * constraints[i][k];
            for (std::size_t j = 0; j < size; ++j) {
                schur[i][j] += constraints[i][k] * influence[j][k];
            }
        }
    }
    const auto multipliers = solve_linear_system(std::move(schur), std::move(rhs));
    if (multipliers.empty()) { return std::nullopt; }
    for (std::size_t i = 0; i < count; ++i) {
        for (std::size_t j = 0; j < size; ++j) {
            controls[i] = controls[i] - multipliers[j] * influence[j][i];
        }
    }
    // Pin constrained controls exactly before certification. Unclamping
    // adjacent pieces relies on these values even for ill-conditioned fits.
    if (!fixed_controls.empty()) {
        controls.front() = points.front();
        controls.back() = points.back();
        for (const auto& [index, value] : fixed_controls) { controls[index] = value; }
    }
    return Spline{std::move(knots), std::move(controls), 3};
}

// A trapezoid on squared vertex residuals can overestimate the error
// where the source crosses the fit. Integrate the actual piecewise linear
// input on the refined loop grids. Between consecutive source vertices
// and knots the residual is cubic. Five-point Gauss-Lobatto integrates its
// squared norm exactly, including both endpoints of every panel.
std::optional<Spline> fit_integrated_loop(
    const Points& points, const std::vector<double>& u, const std::vector<double>& weights,
    const std::vector<double>& knots, double length, double tolerance, double error_budget,
    bool check_vertex_rms, double reference_span
) {
    std::vector<double> parameters{0.0}, quadrature{0.0};
    Points samples{points.front()};
    CornerIndices vertices{0};
    const auto capacity = 4 * (u.size() + knots.size());
    parameters.reserve(capacity);
    quadrature.reserve(capacity);
    samples.reserve(capacity);
    vertices.reserve(u.size());
    // As in the vertex fit, the quadrature weights integrate to two.
    const double offset = .5 * std::sqrt(3.0 / 7.0);
    std::size_t k = 4;
    for (std::size_t i = 1; i < u.size(); ++i) {
        while (parameters.back() < u[i]) {
            const double start = parameters.back();
            while (knots[k] <= start) { ++k; }
            const double end = std::min(knots[k], u[i]), width = end - start;
            quadrature.back() += width / 10.0;
            for (double fraction : {.5 - offset, .5, .5 + offset}) {
                const double t = start + fraction * width;
                parameters.push_back(t);
                samples.push_back(on_edge(points, u, i-1, t));
                quadrature.push_back(width * (fraction == .5 ? 32.0 / 45 : 49.0 / 90));
            }
            parameters.push_back(end);
            samples.push_back(end == u[i] ? points[i] : on_edge(points, u, i-1, end));
            quadrature.push_back(width / 10.0);
        }
        vertices.push_back(parameters.size() - 1);
    }
    // Start with two mean spans of smoothing. Reduce the penalty only
    // when the fit exceeds its RMS budget or a peak cannot be corrected.
    std::vector<CubicBasisSite> sites;
    for (double strength = 64.0; strength >= 1.0 / 256; strength *= .5) {
        auto fit_weights = quadrature;
        for (int step = 0; step < 6; ++step) {
            auto fit = fit_spline(samples, parameters, fit_weights, knots, {0, samples.size() - 1},
                                  true, {}, length, 0, {strength, reference_span}, sites, {});
            if (!fit) { break; }
            double error = 0.0;
            for (std::size_t i = 0; i < sites.size(); ++i) {
                error += quadrature[i] * distance_sq(sites[i].evaluate(fit->control), samples[i]);
            }
            if (!(error <= error_budget)) { break; }
            // On the regular control budget, also meet the same vertex
            // RMS bound as the other candidates on this grid.
            if (check_vertex_rms) {
                double vertex_error = 0.;
                for (std::size_t j = 0; j < vertices.size(); ++j) {
                    const auto i = vertices[j];
                    vertex_error += weights[j] * distance_sq(sites[i].evaluate(fit->control), points[j]);
                }
                if (!(vertex_error <= error_budget)) { break; }
            }
            if (spline_within_deviation(*fit, fit->derivative(), points, u, tolerance, nullptr)) { return fit; }
            // Give vertices close to the limit at least their original
            // trapezoid weight, then double it on subsequent violations.
            // Only the solve is reweighted. The two error checks stay fixed.
            bool changed = false;
            for (std::size_t j = 1; j + 1 < vertices.size(); ++j) {
                const auto i = vertices[j];
                const double ratio = norm(sites[i].evaluate(fit->control) - points[j]) / tolerance;
                if (ratio > .975) {
                    fit_weights[i] += std::max(weights[j], fit_weights[i]);
                    changed = true;
                }
            }
            if (!changed) { break; }
        }
    }
    return {};
}

// Endpoints and the optional exact seam are the only placeholder vertices
// while retry fits are assembled. The adaptive sampler receives the controls.
struct PlacedFit {
    std::size_t begin, end;
    Spline spline;
    double length;
    double seam_parameter;
    std::optional<Join> start_join;
};

struct SpanResult {
    Points points;
    std::optional<std::size_t> seam;
    SplineRanges ranges;
    std::vector<PlacedFit> fits{};
};

// Place knot boundaries on the existing output chords without inserting sampling points.
SplineRanges sampled_knot_ranges(const Spline& spline, const std::vector<double>& parameters) {
    SplineRanges ranges;
    std::size_t sample = 1;
    double begin = 0.0;
    for (std::size_t i = spline.degree; i < spline.control.size(); ++i) {
        const double knot = spline.knots[i+1];
        if (knot == spline.knots[i]) { continue; }
        while (parameters[sample] < knot) { ++sample; }
        const double end = parameters[sample] == knot ? double(sample) :
            double(sample-1) + (knot-parameters[sample-1]) / (parameters[sample]-parameters[sample-1]);
        if (end > begin) { ranges.push_back({begin,end,ranges.size()}); }
        begin = end;
    }
    return ranges;
}

// Append a slice in traversal order. When a closed run starts inside a cubic,
// its two displayed pieces at the seam must share their palette index.
bool append_ranges(SplineRanges& target, const SplineRanges& source, std::size_t output_start,
                   double first = 0.0, double last = std::numeric_limits<double>::infinity()) {
    bool split_at_start = false;
    for (const auto& range : source) {
        const double begin = std::max(first,range.begin), end = std::min(last,range.end);
        if (begin >= end) { continue; }
        if (range.begin < first) { split_at_start = true; }
        target.push_back({double(output_start) + (begin-first),double(output_start) + (end-first),target.size(),
                          range.geometry,range.sample_begin+(begin-range.begin)});
    }
    return split_at_start;
}

struct SpanSampling {
    const AdaptiveOptions* adaptive;

    SpanResult polyline(const Points& points, std::optional<std::size_t> seam) const {
        if (!adaptive) { return {points,seam,{}}; }
        CornerIndices anchors;
        if (seam) { anchors.push_back(*seam); }
        auto sampled = adaptive_resample_polyline(points,*adaptive,&anchors);
        if (seam) { seam = anchors.front(); }
        return {std::move(sampled),seam,{}};
    }
};

// Shared first and second derivatives allow a single simple knot per join.
// Sample the resulting C2 spline as one run, including across retry cuts.
SpanResult sample_fitted_runs(SpanResult plan, const AdaptiveOptions* adaptive, bool periodic, bool track_splines) {
    if (plan.fits.empty()) { return plan; }
    SpanResult result;
    std::size_t cursor = 0;
    const auto copy_until = [&](std::size_t end) {
        while (cursor < end) {
            if (plan.seam == cursor) { result.seam = result.points.size(); }
            result.points.push_back(plan.points[cursor++]);
        }
    };
    for (std::size_t first = 0; first < plan.fits.size();) {
        auto past = first + 1;
        double length = plan.fits[first].length;
        while (past < plan.fits.size() && plan.fits[past].begin == plan.fits[past-1].end) {
            length += plan.fits[past++].length;
        }
        const auto begin = plan.fits[first].begin, end = plan.fits[past-1].end;
        copy_until(begin);
        const auto output_start = result.points.size();
        const Point origin = plan.points[begin];
        Spline curve;
        curve.knots.assign(4,0.);
        std::vector<double> anchors{0.};
        Points exact{origin};
        double distance = 0.;
        for (auto k = first; k < past; ++k) {
            auto& fit = plan.fits[k];
            const double start = distance / length;
            distance += fit.length;
            const double stop = k+1 == past ? 1. : distance / length;
            if (start >= stop) { throw std::invalid_argument("Joined spline span is below numerical precision."); }
            const auto map = [&](double u) { return start + (stop-start)*u; };
            const auto shift = plan.points[fit.begin] - origin;
            if (k != first) {
                // Undo clamping at the common endpoint. The only control
                // spanning both sides is the cubic blossom at (-a, 0, b)
                // relative to the join, in physical arc-length units.
                const auto& join = fit.start_join.value();
                const double a = (start - curve.knots.back()) * length;
                const double b = fit.spline.knots[4] * fit.length;
                curve.knots.push_back(start);
                curve.control.resize(curve.control.size() - 2);
                curve.control.push_back(shift + join.tangent * ((b - a) / 3.0)
                                        - join.curvature.value() * (a * b / 6.0));
            }
            for (auto i = std::size_t{4}; i+4 < fit.spline.knots.size(); ++i) {
                const double knot = map(fit.spline.knots[i]);
                if (knot <= curve.knots.back() || knot >= stop) {
                    throw std::invalid_argument("Joined spline knot spacing is below numerical precision.");
                }
                curve.knots.push_back(knot);
            }
            for (std::size_t i = k == first ? 0 : 2; i < fit.spline.control.size(); ++i) {
                curve.control.push_back(fit.spline.control[i] + shift);
            }
            if (plan.seam && *plan.seam > begin && *plan.seam < end &&
                *plan.seam >= fit.begin && *plan.seam < fit.end) {
                anchors.push_back(*plan.seam == fit.begin ? start : map(fit.seam_parameter));
                exact.push_back(plan.points[*plan.seam]);
            }
        }
        curve.knots.insert(curve.knots.end(),4,1.);
        anchors.push_back(1.);
        exact.push_back(plan.points[end]);
        const bool closed_run = periodic && begin == 0 && end+1 == plan.points.size();
        SampledSpline sampled;
        if (adaptive) {
            sampled = sample_spline(curve,curve.derivative(),adaptive->tolerance,anchors,exact,origin,closed_run,0.02);
        } else {
            sampled = preview_spline(curve,anchors,exact,origin);
        }
        if (plan.seam == begin) { result.seam = output_start; }
        if (anchors.size() == 3) {
            const auto at = std::lower_bound(sampled.parameters.begin(),sampled.parameters.end(),anchors[1]);
            result.seam = output_start + (at-sampled.parameters.begin());
        }
        if (track_splines) {
            auto ranges = sampled_knot_ranges(curve,sampled.parameters);
            if (!adaptive) {
                auto geometry = std::make_shared<DisplaySpline>(DisplaySpline{std::move(curve),origin,std::move(sampled.parameters)});
                for (auto& range : ranges) { range.geometry=geometry; range.sample_begin=range.begin; }
            }
            append_ranges(result.ranges,ranges,output_start);
        }
        // The next raw slice (or final copy) owns the exact end vertex.
        result.points.insert(result.points.end(),sampled.points.begin(),sampled.points.end()-1);
        cursor = end;
        first = past;
    }
    copy_until(plan.points.size());
    return result;
}

enum class FitMetric { jerk, curvature_energy, total_variation };

// T x dT/ds stays constant along a circular arc, including in a tilted plane.
// On mixed grids integrate magnitudes so one short transition between radii
// costs less than repeatedly overshooting and correcting the same turn.
double fitting_score(const Spline& velocity, double length, FitMetric metric) {
    const auto acceleration = velocity.derivative();
    const auto jerk = acceleration.derivative();
    const bool variation = metric == FitMetric::total_variation;
    double score = 0.0;
    int vi = 0, ai = 0;
    for (std::size_t i = 0; i < jerk.control.size(); ++i) {
        const double width = jerk.knots[i+1] - jerk.knots[i];
        const Point j = jerk.control[i];
        score += width * (variation ? norm(j) : norm_sq(j));
        if (metric == FitMetric::jerk) { continue; }
        // Two Gauss sites per cubic. In arc length s, the derivative of
        // (v x a)/|v|^3 is T x (j - 3 a (T.a)/|v|) / |v|^3.
        constexpr double offset = 0.28867513459481288;
        for (double fraction : {0.5 - offset, 0.5 + offset}) {
            const double t = jerk.knots[i] + width * fraction;
            const Point v = velocity.evaluate(t, vi), a = acceleration.evaluate(t, ai);
            const double speed = norm(v);
            if (!(speed > 0.0)) { return std::numeric_limits<double>::infinity(); }
            const Point tangent = v / speed;
            const Point change = cross(tangent, j - a * (3.0 * dot(tangent, a) / speed));
            // ds = speed dt. Scale by length^2 for variation and length^5
            // for squared rates to keep the same units as the jerk term.
            const double ratio = length / speed;
            const double squared = ratio * ratio;
            score += 0.5 * width * (variation ? norm(change) * squared : norm_sq(change) * squared * squared * ratio);
        }
    }
    return score;
}

// Keep four observations per cubic interval (three edges with shared ends).
// Bisect in arc length so denser input does not attract unnecessary knots.
// The middle half of the source indices bounds refinement depth on sparse edges.
bool refine_arc_breaks(const std::vector<double>& u, CornerIndices& breaks) {
    CornerIndices refined{0};
    refined.reserve(2 * breaks.size() - 1);
    for (std::size_t i = 1; i < breaks.size(); ++i) {
        const auto first = breaks[i - 1], last = breaks[i];
        const auto edges = last - first;
        if (edges >= 6) {
            const auto margin = std::max<std::size_t>(3, edges / 4);
            const auto lo = first + margin, hi = last - margin;
            const double middle = (u[first] + u[last]) * 0.5;
            auto split = static_cast<std::size_t>(std::lower_bound(u.begin() + lo, u.begin() + hi, middle) - u.begin());
            if (split > lo && middle - u[split - 1] < u[split] - middle) { --split; }
            refined.push_back(split);
        }
        refined.push_back(last);
    }
    if (refined.size() == breaks.size()) { return false; }
    breaks = std::move(refined);
    return true;
}

constexpr std::size_t max_fit_controls = 257;

std::optional<SpanResult> try_smooth_span(
    const Points& points, double tolerance,
    std::optional<std::size_t> seam, bool periodic, JoinConditions joins, std::vector<bool>& failed_edges
) {
    const std::size_t size = points.size();
    std::vector<double> u(size, 0.0), weights(size);
    Points local; local.reserve(size);
    for (std::size_t i = 0; i < size; ++i) {
        if (i > 0) { u[i] = u[i - 1] + norm(points[i] - points[i - 1]); }
        local.push_back(points[i] - points[0]);
    }
    const double length = u.back();
    constexpr std::size_t outline_limit = 2 * (max_fit_controls - 1) / 3;
    auto coarse_outline = rdp_indices(local, coarse_outline_scale * tolerance, outline_limit);
    const bool long_span = size > max_fit_controls && coarse_outline.empty();
    // Retry pieces already have fixed join conditions. Keep their local solves bounded.
    if (long_span && !joins.beside_line && (joins.start || joins.end)) { return std::nullopt; }
    for (double& value : u) { value /= length; }
    for (std::size_t i = 1; i < size; ++i) {
        if (!(u[i] > u[i - 1])) {
            throw std::invalid_argument("Point spacing is below numerical precision.");
        }
    }
    weights[0] = u[1]; weights.back() = 1.0 - u[size - 2];
    double weighted_variance = 0.0, interior_weight = 0.0;
    for (std::size_t i = 1; i + 1 < size; ++i) {
        weights[i] = u[i + 1] - u[i - 1];
        const double fraction = (u[i] - u[i - 1]) / weights[i];
        const Point residual = local[i] -
            (local[i - 1] * (1.0 - fraction) + local[i + 1] * fraction);
        const double variance = norm_sq(residual) /
            (1.0 + fraction * fraction + (1.0 - fraction) * (1.0 - fraction));
        weighted_variance += weights[i] * variance;
        interior_weight += weights[i];
    }
    const double rms_limit = std::max(std::sqrt(weighted_variance / interior_weight), tolerance * rms_floor_fraction);
    const double error_budget = rms_limit * rms_limit * std::accumulate(weights.begin(), weights.end(), 0.0);
    std::vector<std::size_t> anchors{0};
    if (seam) { anchors.push_back(*seam); }
    anchors.push_back(size - 1);
    // Count base controls here. fit_spline adds one knot and one
    // extra constraint per joined end, leaving this budget unchanged.
    const std::size_t min_controls = periodic ? 8 : std::max<std::size_t>(
        4, anchors.size() + joins.start.has_value() + joins.end.has_value());
    // Knots change at every trial. Keep only this trial's basis, sharing it
    // between normal assembly and RMS rather than evaluating each site twice.
    std::vector<CubicBasisSite> sites;
    // Bound the control count in the outline-guided and local retry fits.
    const auto control_limit = std::min(size, max_fit_controls);
    if (min_controls > control_limit) { return std::nullopt; }
    const auto supported = (size - 1) / 3 + 3;
    const auto limit = long_span ? supported : control_limit;
    CornerIndices sparse_edges;
    auto mixed = mixed_spacing_knots(u, limit, sparse_edges, periodic, joins.beside_line);
    if (mixed.size() < min_controls + 4) { mixed.clear(); }
    std::vector<double> blend;
    if (joins.beside_line && !long_span) {
        blend = blend_arc_knots(local, u, joins, mixed, control_limit);
        if (blend.size() < min_controls + 4) { blend.clear(); }
    }
    // Compare every candidate for this span with the same measure.
    const auto metric = (!mixed.empty() || !blend.empty()) ? FitMetric::total_variation :
                        periodic ? FitMetric::curvature_energy : FitMetric::jerk;
    struct FittedSpan { Spline spline; double score; };
    auto candidate = [&](std::vector<double> knots, double guide_allowance,
                         std::vector<bool>* failures, DerivativePenalty penalty = {},
                         const CornerIndices& gaps = {}) -> std::optional<FittedSpan> {
        auto fit = fit_spline(local, u, weights, std::move(knots), anchors, periodic,
                              joins, length, guide_allowance, penalty, sites, gaps);
        if (!fit) { return std::nullopt; }
        const auto& spline = *fit;
        double squared_error = 0.0;
        for (std::size_t i = 0; i < size; ++i) {
            const Point fitted = sites[i].evaluate(spline.control);
            squared_error += weights[i] * distance_sq(fitted, local[i]);
            if (squared_error > error_budget) { return std::nullopt; }
        }
        const Spline velocity = spline.derivative();
        if (!spline_within_deviation(spline, velocity, local, u, tolerance, failures)) { return std::nullopt; }
        const double score = fitting_score(velocity, length, metric);
        if (!std::isfinite(score)) { return std::nullopt; }
        return FittedSpan{std::move(*fit), score};
    };
    auto fair_candidate = [&](const std::vector<double>& knots, double guide, std::vector<bool>* failures = nullptr) {
        auto best = candidate(knots, guide, failures);
        if (!best) { return best; }
        // Squaring the third derivative gives a sixth power of length. These
        // strengths correspond to smoothing over two and one local knot spans.
        for (double strength : {64.0, 1.0}) {
            auto smoother = candidate(knots, guide, nullptr, {strength});
            if (smoother && smoother->score < best->score) { best = std::move(smoother); }
        }
        return best;
    };

    std::optional<FittedSpan> fit;
    std::size_t count = min_controls;
    if (periodic) {
        // A coarse loop can meet both position limits while still oscillating
        // in curvature. Compare finer grids while each span has three source
        // edges on average. Only go denser if needed to meet the error limits.
        const auto refinement_limit = std::min(control_limit, supported);
        if (!mixed.empty()) {
            // Smooth over half a local knot span without flattening the fillets.
            fit = candidate(std::move(mixed), 0.0, nullptr, {1.0 / 64.0}, sparse_edges);
        }
        for (;;) {
            auto trial = fair_candidate(fitting_knots(u, count, true), 0.0,
                                        count == limit ? &failed_edges : nullptr);
            if (trial && (!fit || trial->score < fit->score)) { fit = std::move(trial); }
            const auto stop = fit || count < refinement_limit ? refinement_limit : limit;
            if (count >= stop) { break; }
            count = std::min(stop, 2 * (count - 3) + 3);
        }
    }
    if (long_span && !fit) {
        // A long, smooth path may need many simple knots, but no geometric
        // joins. Fit the full span before introducing exact retry endpoints.
        CornerIndices breaks{0, size - 1};
        do {
            if (breaks.size() + 2 < min_controls) { continue; }
            std::vector<double> knots(3, 0.0);
            knots.reserve(breaks.size() + 6);
            for (const auto i : breaks) { knots.push_back(u[i]); }
            knots.insert(knots.end(), 3, 1.0);
            fit = fair_candidate(knots, 0.0);
        } while (!fit && refine_arc_breaks(u, breaks));
    }
    if (!long_span) {
        if (!periodic) {
            for (;;) {
                fit = candidate(fitting_knots(u, count, false), 0.0, count == control_limit ? &failed_edges : nullptr);
                // Removing the long approaches can leave a regular arc.
                // Compare one finer grid before accepting a coarse fit.
                if (fit && joins.beside_line && mixed.empty() && count * 2 <= std::min(control_limit, supported)) {
                    auto trial = candidate(fitting_knots(u, count * 2, false), 0.0, nullptr);
                    if (trial && trial->score < fit->score) { fit = std::move(trial); }
                }
                if (fit || count == control_limit) { break; }
                count = std::min(control_limit, count * 2);
            }
        }

        std::optional<FittedSpan> outline_fit;
        CornerIndices previous_outline;
        std::vector<double> coarse_periodic;
        // A loop starting on a smooth side can already pass the uniform
        // fit. Compare a bend-refined grid if the input supports the full
        // budget. When all controls are in use, start from the outline.
        if (periodic && fit && supported >= control_limit) {
            coarse_periodic = fit->spline.control.size() < control_limit ? fit->spline.knots :
                outline_knots(local, u, coarse_outline, tolerance, length, OutlineGrid::sparse_periodic);
        }
        for (double scale = coarse_outline_scale; scale >= 0.125; scale *= 0.5) {
            auto outline = scale == coarse_outline_scale ? std::move(coarse_outline)
                                                         : rdp_indices(local, scale * tolerance, outline_limit);
            if (outline.empty()) { break; }
            if (outline == previous_outline) { continue; }
            if (periodic && !fit) {
                // A tight bend can defeat every uniform grid. Place knots
                // around it before adding local direction guides.
                auto sparse = outline_knots(local, u, outline, tolerance, length, OutlineGrid::sparse_periodic);
                if (sparse.size() - 4 >= min_controls && sparse.size() - 4 <= control_limit) {
                    // A short transition can fall between input samples.
                    // Keep the penalty over half or a quarter of a span.
                    outline_fit = candidate(sparse, 0.0, nullptr, {1.0 / 64.0});
                    if (!outline_fit) { outline_fit = candidate(sparse, 0.0, nullptr, {1.0 / 4096.0}); }
                    if (outline_fit) { break; }
                    if (scale == coarse_outline_scale) { coarse_periodic = std::move(sparse); }
                }
            }
            auto knots = outline_knots(local, u, outline, tolerance, length,
                                       periodic ? OutlineGrid::periodic : OutlineGrid::open);
            previous_outline = std::move(outline);
            if (knots.size() - 4 < min_controls) { continue; }
            // Try the unguided fit first, with interior observations
            // on any sparse edges. The direction guide can introduce
            // ripples on a smooth arc adjoining a tight bend.
            // The sixth-power weight for sqrt(2) knot spans is eight.
            if (!periodic && !mixed.empty() && (joins.beside_line || !sparse_edges.empty())) {
                outline_fit = candidate(knots, 0.0, nullptr, {8.0}, sparse_edges);
                if (outline_fit) { break; }
            }
            outline_fit = fair_candidate(knots, tolerance);
            if (outline_fit) { break; }
        }
        if (!coarse_periodic.empty()) {
            // Sparse blend chords and dense noisy sides can share a loop.
            // Compare a fit weighted over the full chords before resorting
            // to weaker smoothing or a denser grid.
            const auto try_integrated = [&](const std::vector<double>& knots, double reference_span) {
                if (knots.empty()) { return; }
                auto curve = fit_integrated_loop(local, u, weights, knots, length, tolerance, error_budget,
                                                 knots.size() - 4 <= control_limit, reference_span);
                if (!curve) { return; }
                const double score = fitting_score(curve->derivative(), length, metric);
                if (std::isfinite(score) && (!outline_fit || score < outline_fit->score)) {
                    outline_fit = FittedSpan{std::move(*curve), score};
                }
            };
            const auto needs_refinement = [&] {
                return !fit && (!outline_fit || outline_fit->spline.control.size() > control_limit);
            };
            const auto budget = std::min(control_limit, supported);
            const double span = 1.0 / (budget - 3);
            const auto refined = refine_loop_knots(coarse_periodic, u, local, budget, span);
            try_integrated(refined, span);
            if (!refined.empty() && needs_refinement()) {
                for (double strength : {1.0 / 64.0, 1.0 / 512.0, 1.0 / 4096.0}) {
                    auto trial = candidate(refined, 0.0, nullptr, {strength, span});
                    if (!trial) { continue; }
                    if (!outline_fit || trial->score < outline_fit->score) { outline_fit = std::move(trial); }
                    break;
                }
            }
            if (needs_refinement()) {
                const auto dense = refine_loop_knots(coarse_periodic, u, local, std::min(2 * control_limit, supported), 0.0);
                try_integrated(dense, 0.0);
            }
        }
        if (!outline_fit) { outline_fit = fair_candidate(fitting_knots(u, count, periodic), tolerance); }
        if (outline_fit && (!fit || outline_fit->score < fit->score)) { fit = std::move(outline_fit); }
    }
    if (!periodic && !mixed.empty()) {
        // A sparse straight can meet a densely sampled blend and then a
        // broad arc. Try smoothing over a full and a half knot span without
        // pulling the control polygon toward each turn of the outline.
        for (double strength : {1.0, 1.0 / 64.0}) {
            auto trial = candidate(mixed, 0.0, nullptr, {strength}, sparse_edges);
            if (trial && (!fit || trial->score < fit->score)) { fit = std::move(trial); }
        }
    }
    if (!blend.empty()) {
        // Keep at least half the mean three-edge interval as the reference
        // length when the denser blend grid would weaken the penalty.
        const double reference = 0.5 / (supported - 3);
        // A spacing change already has its own locally smoothed trials.
        // Only relax this penalty when there is no such grid.
        const double minimum = mixed.empty() ? 1.0 / 64.0 : 1.0;
        for (double strength = 1.0; strength >= minimum; strength /= 8.0) {
            auto trial = candidate(blend, 0.0, nullptr, {strength, reference});
            if (trial && (!fit || trial->score < fit->score)) { fit = std::move(trial); }
        }
    }
    if (!fit) { return std::nullopt; }
    SpanResult plan;
    for (const auto index : anchors) { plan.points.push_back(points[index]); }
    if (seam) { plan.seam=1; }
    plan.fits.push_back({0, plan.points.size()-1, std::move(fit->spline), length, seam ? u[*seam] : 0., joins.start});
    return plan;
}

// Isolate clusters of failing source edges. Include an edge on either side so
// a local cubic can round the difficult region. Also bound the largest child
// to avoid repeatedly refitting almost the entire span for an end defect.
std::vector<std::size_t> retry_cuts(const std::vector<bool>& failed, std::size_t edges) {
    std::vector<std::size_t> cuts{0};
    for (std::size_t i=0; i<failed.size();) {
        if (!failed[i]) { ++i; continue; }
        const auto begin=i;
        while (i<failed.size() && failed[i]) { ++i; }
        const auto left=begin>0 ? begin-1 : 0;
        if (left>cuts.back()) { cuts.push_back(left); }
        const auto right=std::min(edges,i+1);
        if (right>cuts.back()) { cuts.push_back(right); }
    }
    if (cuts.back()!=edges) { cuts.push_back(edges); }
    // Keep smooth stretches together even when densely sampled. At most one
    // stretch covers over three quarters of the input. Bisect it for progress.
    const auto max_width = edges - std::max<std::size_t>(1, edges/4);
    for (std::size_t i=1; i<cuts.size(); ++i) {
        const auto width=cuts[i]-cuts[i-1];
        if (width > max_width) {
            cuts.insert(cuts.begin()+i, cuts[i-1] + (width+1)/2);
            break;
        }
    }
    return cuts;
}

// Arc-length average of source directions with triangular weights. The two
// indices coincide at an interior cut and wrap at a periodic closure.
std::optional<Join> retry_join(const Points& points, std::size_t incoming, std::size_t outgoing,
                               double radius, Point edge_direction) {
    Point sum, difference;
    for (bool forward : {false, true}) {
        std::size_t index = forward ? outgoing : incoming;
        double distance = 0.0;
        while (distance < radius && (forward ? index + 1 < points.size() : index > 0)) {
            const std::size_t edge = forward ? index : index - 1;
            const Point delta = points[edge+1] - points[edge];
            const double length = norm(delta);
            if (length > 0.0) {
                const double width = std::min(length, radius - distance);
                const double weight = 1.0 - (distance + 0.5 * width) / radius;
                const Point contribution = delta * ((width / length) * weight);
                sum = sum + contribution;
                difference = forward ? difference + contribution : difference - contribution;
                distance += width;
            }
            index = forward ? edge + 1 : edge;
        }
    }
    const double length = norm(sum);
    if (length <= radius * 1e-8 || dot(sum, edge_direction) <= 0.0) { return std::nullopt; }
    // Triangular weights have mass radius/2 and centroid radius/3 on
    // each side. Differentiate the two mean directions, removing any
    // tangential component to obtain the 3D curvature vector.
    const Point tangent = sum / length;
    const Point normal = difference - tangent * dot(tangent, difference);
    return Join{tangent, normal * (3.0 / (radius * radius))};
}

SpanResult smooth_span(const Points& points, double tolerance, SpanSampling sampling, bool track_splines,
                       std::optional<std::size_t> seam=std::nullopt, bool periodic=false, JoinConditions joins={}, bool parallel=true) {
    if (points.size()<(periodic ? 8u : 4u)) { return sampling.polyline(points,seam); }
    std::vector<bool> failed;
    if (auto fit=try_smooth_span(points,tolerance,seam,periodic,joins,failed)) { return std::move(*fit); }

    const auto edges=points.size()-1;
    const auto cuts=retry_cuts(failed,edges);
    // Cut inside source edges so even a short child returned as a polyline
    // meets the straight-edge join with zero curvature. Excluding the outer edges makes retries shrink.
    std::vector<std::size_t> split_edges;
    for (std::size_t i=1; i+1<cuts.size(); ++i) {
        const auto edge=std::clamp<std::size_t>(cuts[i]-1,1,edges-2);
        if (split_edges.empty() || split_edges.back()!=edge) { split_edges.push_back(edge); }
    }
    Points input;
    input.reserve(points.size()+split_edges.size()+1);
    struct Boundary { std::size_t index; std::optional<Join> join; };
    std::optional<std::size_t> input_seam;
    if (periodic) {
        // Open the loop halfway along its closing edge. The original seam
        // stays an exact interior anchor and the new closure shares both derivatives.
        input.push_back((points[edges-1]+points.back())*.5);
        seam=0;
        const Point edge=points.back()-points[edges-1];
        const Point tangent=edge/norm(edge);
        joins={Join{tangent},Join{tangent}};
    }
    std::vector<Boundary> boundaries{{0,joins.start}};
    auto split=split_edges.begin();
    for (std::size_t i=0; i<edges; ++i) {
        if (seam && *seam==i) { input_seam=input.size(); }
        input.push_back(points[i]);
        if (split!=split_edges.end() && *split==i) {
            const Point edge=points[i+1]-points[i];
            boundaries.push_back({input.size(),Join{edge/norm(edge)}});
            input.push_back((points[i]+points[i+1])*.5);
            ++split;
        }
    }
    input.push_back(periodic ? input.front() : points.back());
    boundaries.push_back({input.size()-1,joins.end});
    struct Child {
        Points points;
        std::optional<std::size_t> seam;
        std::optional<SpanResult> fit;
    };
    std::vector<Child> children;
    std::vector<double> arc(input.size(), 0.0);
    for (std::size_t i = 1; i < input.size(); ++i) { arc[i] = arc[i-1] + norm(input[i] - input[i-1]); }
    for (std::size_t i=1; i<boundaries.size(); ++i) {
        const auto begin=boundaries[i-1].index,end=boundaries[i].index;
        std::optional<std::size_t> inner;
        if (input_seam && begin<*input_seam && *input_seam<end) { inner=*input_seam-begin; }
        children.push_back({Points(input.begin()+begin,input.begin()+end+1), inner, std::nullopt});
    }
    auto try_child = [&](std::size_t index, JoinConditions conditions) -> std::optional<SpanResult> {
        const auto& child = children[index];
        if (child.points.size() < 4) { return std::nullopt; }
        std::vector<bool> failures;
        try {
            return try_smooth_span(child.points, tolerance, child.seam, false, conditions, failures);
        } catch (const std::invalid_argument&) {
            return std::nullopt; // optional join could not be represented at the requested precision
        }
    };
    std::vector<std::optional<Join>> averaged(boundaries.size());
    for (std::size_t right = periodic ? 0 : 1; right < children.size(); ++right) {
        const std::size_t left = right == 0 ? children.size()-1 : right-1;
        const auto incoming = boundaries[left+1].index, outgoing = boundaries[right].index;
        // Include neighboring edges even when the cut edge is longer
        // than the noise scale. A single straight edge carries no bend.
        const double edge_length = arc[incoming] - arc[incoming - 1] + (arc[outgoing + 1] - arc[outgoing]);
        const double radius = std::min({std::max(8.0 * tolerance, 2.0 * edge_length),
            0.5 * (arc[incoming] - arc[boundaries[left].index]),
            0.5 * (arc[boundaries[right+1].index] - arc[outgoing])});
        averaged[right] = retry_join(input, incoming, outgoing, radius, boundaries[right].join->tangent);
    }
    auto condition = [&](std::size_t join) {
        return averaged[join] ? averaged[join] : boundaries[join].join;
    };
    std::vector<std::size_t> pending(children.size());
    std::iota(pending.begin(), pending.end(), std::size_t{0});
    while (!pending.empty()) {
        const auto i = pending.back();
        pending.pop_back();
        const auto end = periodic && i+1 == children.size() ? 0 : i+1;
        if (!averaged[i] && !averaged[end]) {
            children[i].fit.reset();
            continue;
        }
        children[i].fit = try_child(i, {condition(i), condition(end)});
        if (children[i].fit) { continue; }
        // A join must work for both children. Restore the straight edge
        // and refit the neighbor when this side cannot certify it. Each join
        // can be restored only once, including the wrapped periodic join.
        if (averaged[i]) {
            averaged[i].reset();
            pending.push_back(i == 0 ? children.size()-1 : i-1);
        }
        if (averaged[end]) {
            averaged[end].reset();
            pending.push_back(end);
        }
    }
    auto finish_child = [&](std::size_t i) {
        auto& part = children[i];
        if (!part.fit) {
            part.fit = smooth_span(part.points, tolerance, sampling, track_splines, part.seam, false,
                                   {boundaries[i].join,boundaries[i+1].join}, false);
        }
    };
    // On a large failed fit, the two halves often dominate the entire job.
    // Dispatch at most one sibling per segment worker, only at the outer split.
    std::future<void> sibling;
    std::size_t dispatched = children.size();
    if (parallel && children.size() == 2 && points.size() >= 16384 &&
        !children[0].fit && !children[1].fit) {
        dispatched = 0;
        sibling = std::async(std::launch::async | std::launch::deferred, finish_child, dispatched);
    }
    for (std::size_t i = 0; i < children.size(); ++i) {
        if (i != dispatched) { finish_child(i); }
    }
    if (sibling.valid()) { sibling.get(); }
    SpanResult joined{{input.front()},std::nullopt,{}};
    for (auto& part : children) {
        auto& child = *part.fit;
        for (auto& fit : child.fits) {
            fit.begin += joined.points.size()-1;
            fit.end += joined.points.size()-1;
            joined.fits.push_back(std::move(fit));
        }
        if (child.seam) { joined.seam=joined.points.size()-1+*child.seam; }
        append_ranges(joined.ranges, child.ranges, joined.points.size()-1);
        joined.points.insert(joined.points.end(),child.points.begin()+1,child.points.end());
    }
    if (periodic) {
        joined = sample_fitted_runs(std::move(joined),sampling.adaptive,true,track_splines);
        if (!joined.ranges.empty()) {
            SplineRanges rotated;
            const auto seam_index = *joined.seam;
            const bool split = append_ranges(rotated, joined.ranges, 0, double(seam_index));
            append_ranges(rotated, joined.ranges, joined.points.size()-1-seam_index, 0, double(seam_index));
            if (split) { rotated.back().id = rotated.front().id; }
            joined.ranges = std::move(rotated);
        }
        std::rotate(joined.points.begin(),joined.points.begin()+*joined.seam,joined.points.end()-1);
        joined.points.back()=joined.points.front();
        joined.seam.reset();
    }
    return joined;
}

// A long chord, even one including a tiny collinear remainder, can be
// part of a sampled arc. Check the XYZ chords outside the entire run.
bool continues_bend(const Points& points, std::size_t start, std::size_t end, bool closed) {
    const auto count = points.size() - 1;
    const Point move = points[end] - points[start];
    const double length = norm(move);
    for (bool forward : {false, true}) {
        const auto available = forward ? count - end : start;
        if (!closed && !available) { continue; }
        const auto neighbor = [&](std::size_t step) {
            const auto i = (forward ? end + step - 1 : start + count - step) % count;
            return points[i+1] - points[i];
        };
        const Point adjacent = neighbor(1);
        const double step = norm(adjacent);
        // Nearly parallel moves can be successive pieces of a long line.
        // A run of similarly spaced turning chords is a sampled bend.
        if (dot(move, adjacent) <= 0. || direction_angle(move, adjacent) < 1e-4) { continue; }
        if (2. * step >= length) { return true; }
        if (!closed && available < 2) { continue; }

        // Even an isolated long chord can belong to a sparsely sampled
        // arc. Compare the oriented inverse radii of consecutive triples.
        const Point outer = neighbor(2);
        if (dot(adjacent, outer) <= 0.) { continue; }
        const Point here = oriented_curvature(move, adjacent);
        const Point next = oriented_curvature(adjacent, outer);
        if (distance_sq(here, next) <= .25 * std::max(norm_sq(here), norm_sq(next))) { return true; }
    }
    return false;
}

// Compare travel to the normal sampling step, independently of model size.
// Only group forward XYZ moves that agree to within coordinate rounding.
std::vector<bool> long_straight_edges(const Points& points, double tolerance, bool closed) {
    const auto last = points.size() - 1;
    std::vector<double> lengths(last);
    for (std::size_t i = 0; i < last; ++i) { lengths[i] = norm(points[i+1] - points[i]); }
    const auto median = lengths.begin() + last / 2;
    std::nth_element(lengths.begin(), median, lengths.end());
    const double minimum = 8.0 * *median;
    const double precision = std::min(.00001, .01 * tolerance);
    std::vector<bool> linear(last);
    std::size_t first_end = 0, last_start = 0;
    for (std::size_t start = 0; start < last;) {
        const auto end = collinear_run_end(points, start, last, precision);
        if (start == 0) { first_end = end; }
        if (end == last) { last_start = start; }
        const bool long_run = norm(points[end] - points[start]) >= minimum;
        if ((start == 0 && end == last) ||
            (long_run && !continues_bend(points, start, end, closed))) {
            std::fill(linear.begin() + start, linear.begin() + end, true);
        }
        start = end;
    }
    // The file can start partway along a straight. Check its two halves
    // together while retaining the exact starting vertex in the output.
    if (closed && norm(points[first_end] - points[last_start]) >= minimum &&
        !continues_bend(points, last_start, first_end, true)) {
        Points wrap(points.begin() + last_start, points.end());
        wrap.insert(wrap.end(), points.begin() + 1, points.begin() + first_end + 1);
        if (chord_fits(wrap, 1, wrap.size() - 1, wrap.front(), wrap.back(), precision, true)) {
            std::fill(linear.begin() + last_start, linear.end(), true);
            std::fill(linear.begin(), linear.begin() + first_end, true);
        }
    }
    return linear;
}

// Only align nearly tangent approaches. Leave sharp turns independent.
std::optional<Join> line_join(Point line, Point chord, Point next) {
    const double turn = direction_angle(line, chord);
    if (turn > std::acos(-1.) / 60.) { return std::nullopt; }
    // On a circular arc the first chord turns by half a step. Only
    // impose zero curvature when the initial turn is less than half
    // that estimate, as on a blend easing away from a straight.
    const double step = norm(chord);
    const double estimated = direction_angle(chord, next) * step / (step + norm(next));
    Join join{line / norm(line), std::nullopt};
    if (turn < .5 * estimated) { join.curvature = Point{}; }
    return join;
}

} // namespace

void validate_options(const NoiseOptions& options) {
    if (!std::isfinite(options.tolerance) || options.tolerance < 0) {
        throw std::invalid_argument("Noise allowance must be finite and >= 0.");
    }
}

Points smooth_polyline(Points points, const NoiseOptions& options, CornerIndices* protected_corners,
                       SplineRanges* splines, const AdaptiveOptions* adaptive) {
    validate_options(options);
    validate_points(points);
    if (splines) { splines->clear(); }
    const double tolerance = options.tolerance;
    if (adaptive) {
        validate_options(*adaptive);
        if (adaptive->tolerance == 0) { adaptive = nullptr; }
    }
    if (tolerance == 0 || points.size() < 4) {
        return adaptive ? adaptive_resample_polyline(std::move(points),*adaptive,protected_corners) : points;
    }
    auto anchors = remove_consecutive_duplicates(points, protected_corners);
    if (points.size() < 4) {
        if (protected_corners) { *protected_corners = std::move(anchors); }
        return adaptive ? adaptive_resample_polyline(std::move(points),*adaptive,protected_corners) : points;
    }
    const SpanSampling sampling{adaptive};
    const bool closed = same_point(points.front(), points.back());
    const auto linear = long_straight_edges(points, tolerance, closed);
    // Fit boundaries are local to this stage. Only detector anchors are
    // reported and passed on, even when they coincide with a line end.
    CornerIndices corners, anchor_slots;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const bool anchor = anchor_slots.size() < anchors.size() && anchors[anchor_slots.size()] == i;
        const bool boundary = i == 0 ? closed && (linear.front() || linear.back())
                                     : i < linear.size() && linear[i-1] != linear[i];
        if (anchor) { anchor_slots.push_back(corners.size()); }
        if (anchor || boundary) { corners.push_back(i); }
    }
    const auto fit_span = [&](const Points& input, std::optional<std::size_t> seam, bool periodic,
                              std::size_t start, std::size_t end) {
        if (linear[start] || input.size() < 4) { return sampling.polyline(input, seam); }
        JoinConditions joins;
        const auto before = start ? start-1 : linear.size()-1;
        const auto after = end == linear.size() ? 0 : end;
        if ((start || closed) && linear[before]) {
            joins.beside_line = true;
            if (!std::binary_search(anchors.begin(), anchors.end(), start)) {
                joins.start = line_join(points[before+1] - points[before], input[1] - input[0], input[2] - input[1]);
            }
        }
        if ((end < linear.size() || closed) && linear[after]) {
            joins.beside_line = true;
            if (!std::binary_search(anchors.begin(), anchors.end(), after)) {
                const auto last = input.size() - 1;
                joins.end = line_join(points[after+1] - points[after], input[last] - input[last-1],
                                      input[last-1] - input[last-2]);
            }
        }
        auto plan = smooth_span(input,tolerance,sampling,splines != nullptr,seam,periodic,joins);
        return sample_fitted_runs(std::move(plan),sampling.adaptive,periodic,splines != nullptr);
    };
    if (corners.empty()) {
        auto span = fit_span(points,std::nullopt,closed,0,linear.size());
        if (splines) { *splines = std::move(span.ranges); }
        return std::move(span.points);
    }
    std::size_t output_start = 0;
    auto fit_range = [&](std::size_t start, std::size_t end) {
        auto span = fit_span(Points(points.begin() + start, points.begin() + end + 1), std::nullopt, false, start, end);
        if (splines) {
            append_ranges(*splines, span.ranges, output_start);
            output_start += span.points.size()-1;
        }
        return std::move(span.points);
    };
    Points result;
    if (closed && corners.front() != 0) {
        Points wrapped(points.begin() + corners.back(), points.end());
        const std::size_t seam = wrapped.size() - 1;
        wrapped.insert(wrapped.end(), points.begin() + 1, points.begin() + corners.front() + 1);
        const auto wrap = fit_span(wrapped,seam,false,corners.back(),corners.front());
        result.assign(wrap.points.begin() + *wrap.seam, wrap.points.end());
        const bool split = splines && append_ranges(*splines, wrap.ranges, 0, double(*wrap.seam));
        output_start = result.size()-1;
        auto start = corners.front();
        corners.front() = result.size() - 1;
        for (std::size_t i = 1; i < corners.size(); ++i) {
            const auto span = fit_range(start, corners[i]);
            result.insert(result.end(), span.begin() + 1, span.end());
            start = corners[i];
            corners[i] = result.size() - 1;
        }
        if (splines) {
            append_ranges(*splines, wrap.ranges, result.size()-1, 0, double(*wrap.seam));
            if (split) { splines->back().id = splines->front().id; }
        }
        result.insert(result.end(), wrap.points.begin() + 1, wrap.points.begin() + *wrap.seam + 1);
    } else {
        result = filter_between_corners(points, corners, fit_range);
    }
    if (closed && adaptive && result.size() < 4) {
        if (protected_corners) { *protected_corners = std::move(anchors); }
        if (splines) { splines->clear(); }
        return points;
    }
    if (protected_corners) {
        for (std::size_t i = 0; i < anchors.size(); ++i) { anchors[i] = corners[anchor_slots[i]]; }
        *protected_corners = std::move(anchors);
    }
    return result;
}

} // namespace pathrefine
