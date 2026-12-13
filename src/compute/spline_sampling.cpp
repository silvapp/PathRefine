#include "spline_sampling.hpp"
#include "polyline.hpp"
#include "parallel_ranges.hpp"
#include "spline_math.hpp"

#include <iterator>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace pathrefine {
namespace {

using Bezier = std::array<Point, 4>;

std::vector<double> breaks_at(const std::vector<double>& knots, const std::vector<double>& sites) {
    std::vector<double> result;
    result.reserve(knots.size() + sites.size());
    std::merge(knots.begin(), knots.end(), sites.begin(), sites.end(), std::back_inserter(result));
    result.erase(std::unique(result.begin(), result.end()), result.end());
    return result;
}

// Traversal-local cache: only reuse an endpoint when its exact parameter
// matches. Density refinement may move every output parameter, so certificates
// themselves are never reused between output proposals.
struct BezierEvaluator {
    const Spline& spline;
    const Spline& derivative;
    double previous_parameter = std::numeric_limits<double>::quiet_NaN();
    Point previous_point{};
    Point previous_derivative{};
    int first_control = 0;
    double piece_start = 0.0, piece_end = 0.0;
    Point constant{}, linear{}, quadratic{}, cubic{}, endpoint{}, end_velocity{};

    Bezier operator()(double start, double end) {
        // All callers split at knots. Cache the polynomial on this cubic
        // piece for the many output chords or source edges inside it.
        if (start < piece_start || start >= piece_end) {
            const auto next = std::upper_bound(spline.knots.begin(), spline.knots.end(), start);
            piece_start = *(next-1);
            piece_end = *next;
            const double width = piece_end-piece_start;
            constant = spline.evaluate(piece_start, first_control);
            linear = derivative.evaluate(piece_start, first_control)*width;
            endpoint = spline.evaluate(piece_end, first_control);
            end_velocity = derivative.evaluate(piece_end, first_control, true);
            const Point change = endpoint-constant;
            const Point end_slope = end_velocity*width;
            quadratic = change*3.0-linear*2.0-end_slope;
            cubic = linear+end_slope-change*2.0;
        }
        auto evaluate = [&](double t) {
            if (t == piece_end) { return std::pair{endpoint,end_velocity}; }
            const double u = (t-piece_start)/(piece_end-piece_start);
            return std::pair{constant+(linear+(quadratic+cubic*u)*u)*u,
                             (linear+(quadratic*2.0+cubic*(3.0*u))*u)/(piece_end-piece_start)};
        };
        // At a triple knot the shared point has two distinct parameter velocities.
        const auto [p0,v0] = start == previous_parameter && start != piece_start
            ? std::pair{previous_point,previous_derivative} : evaluate(start);
        const auto [p1,v1] = evaluate(end);
        previous_parameter = end;
        previous_point = p1;
        previous_derivative = v1;
        const double scale = (end - start) / 3.0;
        return {p0, p0 + v0 * scale, p1 - v1 * scale, p1};
    }
};

struct BezierInterval { Bezier control; double start; double end; };

std::array<BezierInterval, 2> split_interval(const BezierInterval& interval) {
    const double middle = (interval.start + interval.end) / 2.0;
    if (middle == interval.start || middle == interval.end) {
        throw std::invalid_argument("Output tolerance cannot be satisfied at numerical precision.");
    }
    const auto& p = interval.control;
    const Point a = (p[0] + p[1]) / 2.0, b = (p[1] + p[2]) / 2.0, c = (p[2] + p[3]) / 2.0;
    const Point d = (a + b) / 2.0, e = (b + c) / 2.0, f = (d + e) / 2.0;
    return {{{{p[0], a, d, f}, interval.start, middle},
             {{f, e, c, p[3]}, middle, interval.end}}};
}

std::vector<BezierInterval> refine_intervals(
    const Spline& spline, const Spline& derivative, const std::vector<double>& breaks,
    double chord_sq
) {
    BezierEvaluator evaluate{spline, derivative};
    std::vector<BezierInterval> stack;
    std::vector<BezierInterval> result;
    for (std::size_t i = 1; i < breaks.size(); ++i) {
        const double start = breaks[i - 1], end = breaks[i];
        stack.push_back({evaluate(start, end), start, end});
        while (!stack.empty()) {
            const BezierInterval interval = stack.back();
            stack.pop_back();
            const auto& p = interval.control;
            const double error = std::max(
                point_to_segment_distance_sq(p[1], p[0], p[3], 0.0),
                point_to_segment_distance_sq(p[2], p[0], p[3], 0.0)
            );
            if (error <= chord_sq) {
                result.push_back(interval);
                continue;
            }
            const auto halves = split_interval(interval);
            stack.push_back(halves[1]);
            stack.push_back(halves[0]);
        }
    }
    return result;
}

struct SamplingGrid {
    std::vector<double> parameter{0.0};
    std::vector<double> arc{0.0};
    std::vector<double> step;
};

// Two-point Gauss quadrature. Each integration cell lies within one cubic.
constexpr double gauss_offset = 0.28867513459481288; // 1 / (2 sqrt(3))
constexpr std::size_t spacing_radius = 3;
constexpr int spacing_passes = 3;

SamplingGrid curvature_grid(const Spline& spline, const Spline& velocity,
                            const std::vector<double>& breaks, double chord,
                            bool periodic) {
    const auto intervals = refine_intervals(spline, velocity, breaks, chord * chord);
    SamplingGrid grid;
    const auto cell_count = intervals.size()*4;
    grid.parameter.resize(cell_count+1);
    grid.parameter.front()=breaks.front();
    grid.arc.resize(cell_count+1);
    std::vector<double> cell_mass(cell_count);
    parallel_ranges(intervals.size(), 512, [&](std::size_t first, std::size_t last) {
        for (auto i=first; i<last; ++i) {
            const auto& interval = intervals[i];
            // Differentiate the Bezier piece in its own [0,1] parameter. Arc
            // length and integrated curvature density are parameter invariant.
            const auto& p = interval.control;
            const Point d0 = (p[1]-p[0])*3.0, d1 = (p[2]-p[1])*3.0, d2 = (p[3]-p[2])*3.0;
            const Point linear = (d1-d0)*2.0, quadratic = (d2-d1)-(d1-d0);
            const double span = interval.end-interval.start;
            double start = interval.start;
            for (int j = 1; j <= 4; ++j) {
                const double end = j == 4 ? interval.end :
                    interval.start + (interval.end - interval.start) * (j / 4.0);
                const auto cell = i*4+j;
                grid.parameter[cell] = end;
                const double width = end-start;
                if (width == 0.0) { continue; }
                double speed_sum = 0.0, rate_sum = 0.0;
                for (double fraction : {0.5 - gauss_offset, 0.5 + gauss_offset}) {
                    const double t = ((start-interval.start) + width*fraction)/span;
                    const Point v = d0 + (linear + quadratic*t)*t;
                    const double speed = norm(v);
                    speed_sum += speed;
                    if (speed == 0.0) { continue; }
                    // |normal acceleration| = curvature * speed^2. Integrating
                    // density * speed avoids dividing twice near a stationary site.
                    const double normal = norm(cross(v / speed, linear + quadratic*(2.0*t)));
                    rate_sum += std::sqrt(normal / (5.0 * chord));
                }
                start = end;
                const double weight = 0.5 * (width/span);
                grid.arc[cell] = weight * speed_sum;
                cell_mass[cell-1] = weight * rate_sum;
            }
        }
    });
    // Compact any unrepresentable quarter-panel and accumulate length in
    // the original order; the parallel work above only computes increments.
    std::size_t cells = 0;
    for (std::size_t i=1; i<=cell_count; ++i) {
        if (grid.parameter[i]==grid.parameter[cells]) { continue; }
        grid.parameter[cells+1] = grid.parameter[i];
        grid.arc[cells+1] = grid.arc[cells]+grid.arc[i];
        cell_mass[cells] = cell_mass[i-1];
        ++cells;
    }
    grid.parameter.resize(cells+1);
    grid.arc.resize(cells+1);
    const double length = grid.arc.back();
    grid.step.reserve(cells+1);
    for (std::size_t i = 0; i <= cells; ++i) {
        const std::size_t left = i > 0 ? i - 1 : (periodic ? cells - 1 : 0);
        const std::size_t right = i < cells ? i : (periodic ? 0 : cells - 1);
        const double distance = (grid.arc[left + 1] - grid.arc[left]) + (grid.arc[right + 1] - grid.arc[right]);
        const double mass = cell_mass[left] + cell_mass[right];
        grid.step.push_back(mass > 0.0 ? std::clamp(distance / mass, length * 1e-14, length) : length);
    }
    return grid;
}

std::vector<double> graded_density(const SamplingGrid& grid, bool periodic, double growth) {
    std::vector<double> step = grid.step;
    // Propagate small steps into an inflection or adjoining straight before
    // smoothing the rate of change. Both distances and steps are in mm.
    for (int pass = 0; pass < (periodic ? 2 : 1); ++pass) {
        if (periodic) { step.front() = step.back() = std::min(step.front(), step.back()); }
        for (std::size_t i = 1; i < step.size(); ++i) {
            step[i] = std::min(step[i], step[i - 1] + growth * (grid.arc[i] - grid.arc[i - 1]));
        }
        for (std::size_t i = step.size() - 1; i > 0; --i) {
            step[i - 1] = std::min(step[i - 1], step[i] + growth * (grid.arc[i] - grid.arc[i - 1]));
        }
    }
    for (double& value : step) { value = 1.0 / value; }
    return step;
}

// Average arc increments (and therefore their successive differences) over
// neighboring output intervals. A symmetric kernel conserves total length
// and phase. Wrap at a periodic seam and reflect at open ends.
void smooth_spacing_changes(std::vector<double>& lengths, bool periodic) {
    const auto count = static_cast<std::ptrdiff_t>(lengths.size());
    const auto radius = std::min<std::ptrdiff_t>(spacing_radius, count - 1);
    if (radius == 0) { return; }
    std::vector<double> averaged(lengths.size());
    for (int pass = 0; pass < spacing_passes; ++pass) {
        for (std::ptrdiff_t i = 0; i < count; ++i) {
            double sum = 0.0;
            for (auto j = i - radius; j <= i + radius; ++j) {
                auto index = j;
                if (j < 0) { index = periodic ? count + j : -1 - j; }
                if (j >= count) { index = periodic ? j - count : count - 1 - (j - count); }
                sum += lengths[index];
            }
            averaged[i] = sum / (2 * radius + 1);
        }
        lengths.swap(averaged);
    }
}

// A cubic spline has quadratic velocity on each knot span. Cache its
// polynomial once instead of rebuilding a B-spline basis during every Newton
// iteration for every output point.
class VelocityEvaluator {
public:
    explicit VelocityEvaluator(const Spline& velocity) {
        int first_control = 0;
        for (std::size_t i = 1; i < velocity.knots.size(); ++i) {
            const double start = velocity.knots[i-1], end = velocity.knots[i];
            if (end <= start) { continue; }
            const Point first = velocity.evaluate(start, first_control);
            const Point middle = velocity.evaluate(start + 0.5*(end-start), first_control);
            const Point last = velocity.evaluate(end, first_control, true);
            const Point quadratic = (last + first - middle*2.0)*2.0;
            spans_.push_back({start,end,first,last-first-quadratic,quadratic});
        }
    }

    Point evaluate(double t) {
        while (index_+1 < spans_.size() && t >= spans_[index_].end) { ++index_; }
        while (index_ > 0 && t < spans_[index_].start) { --index_; }
        const auto& span = spans_[index_];
        const double u = (t-span.start)/(span.end-span.start);
        return span.constant + (span.linear + span.quadratic*u)*u;
    }

private:
    struct Span { double start, end; Point constant, linear, quadratic; };
    std::vector<Span> spans_;
    std::size_t index_ = 0;
};

double parameter_at_arc(const SamplingGrid& grid, VelocityEvaluator& velocity, double position, std::size_t& i) {
    while (i+1 < grid.arc.size() && grid.arc[i] <= position) { ++i; }
    const double length = grid.arc[i] - grid.arc[i - 1];
    const double target = position - grid.arc[i - 1];
    const double start = grid.parameter[i - 1], end = grid.parameter[i];
    if (target <= 0.0) { return start; }
    if (target >= length) { return end; }
    // Invert the same arc integral used to build the grid. A spline can
    // traverse even a geometrically straight cell at nonuniform speed.
    double low = start, high = end, t = start + (end - start) * (target / length);
    for (int iteration = 0; iteration < 24; ++iteration) {
        const double width = t - start;
        const double left_speed = norm(velocity.evaluate(start + width * (0.5 - gauss_offset)));
        const double right_speed = norm(velocity.evaluate(start + width * (0.5 + gauss_offset)));
        const double length_at_t = (0.5 * width) * (left_speed + right_speed);
        const double residual = length_at_t - target;
        if (std::abs(residual) <= 1e-10 * length) { break; }
        if (residual > 0.0) { high = t; } else { low = t; }
        const double speed = norm(velocity.evaluate(t));
        double next = speed > 0.0 ? t - residual / speed : t;
        if (!(next > low && next < high)) { next = (low + high) / 2.0; }
        if (t == next) { break; }
        t = next;
    }
    return t;
}

SampledSpline sample_curvature_density(const SamplingGrid& grid, const std::vector<double>& density,
                                       const Spline& spline, const Spline& velocity, const Point& offset,
                                       const std::vector<double>& anchors, const Points& anchor_points, bool periodic) {
    const auto& arc = grid.arc;
    std::vector<double> mass(arc.size(), 0.0);
    for (std::size_t i = 1; i < mass.size(); ++i) {
        mass[i] = mass[i - 1] + (arc[i] - arc[i - 1]) * (density[i - 1] + density[i]) / 2.0;
    }
    std::size_t mass_cell = 1;
    auto arc_at_mass = [&](double target) {
        while (mass_cell+1 < mass.size() && mass[mass_cell] <= target) { ++mass_cell; }
        const auto i = mass_cell;
        const double length = arc[i] - arc[i - 1];
        if (length == 0.0) { return arc[i]; }
        const double slope = (density[i] - density[i - 1]) / length;
        const double remaining = target - mass[i - 1];
        const double distance = 2.0 * remaining / (density[i - 1] +
            std::sqrt(std::max(0.0, density[i - 1] * density[i - 1] + 2.0 * slope * remaining)));
        return arc[i - 1] + std::clamp(distance, 0.0, length);
    };
    std::vector<double> lengths;
    std::vector<std::size_t> anchor_edges{0}, anchor_sites{0};
    for (std::size_t a = 1; a < anchors.size(); ++a) {
        const auto first = anchor_sites.back();
        const auto last = std::lower_bound(grid.parameter.begin(), grid.parameter.end(), anchors[a]) - grid.parameter.begin();
        const double amount = mass[last] - mass[first];
        const double count_value = std::max(periodic ? 3.0 : 1.0, std::ceil(amount));
        if (!std::isfinite(amount) || count_value >= static_cast<double>(lengths.max_size() - lengths.size())) {
            throw std::invalid_argument("Output spacing cannot be represented at numerical precision.");
        }
        const auto count = static_cast<std::size_t>(count_value);
        double previous = arc[first];
        for (std::size_t j = 1; j <= count; ++j) {
            const double next = j == count ? arc[last] : arc_at_mass(mass[first] + amount * (static_cast<double>(j) / count));
            lengths.push_back(next - previous);
            previous = next;
        }
        anchor_edges.push_back(lengths.size());
        anchor_sites.push_back(last);
    }
    smooth_spacing_changes(lengths, periodic);
    SampledSpline result{{anchor_points.front()}, {anchors.front()}};
    result.parameters.reserve(lengths.size() + 1);
    result.points.reserve(lengths.size() + 1);
    int first_control = 0;
    VelocityEvaluator evaluate_velocity{velocity};
    std::size_t arc_cell = 1;
    for (std::size_t a = 1; a < anchors.size(); ++a) {
        const auto first = anchor_edges[a - 1], last = anchor_edges[a];
        double position = arc[anchor_sites[a - 1]];
        const double sum = std::accumulate(lengths.begin() + first, lengths.begin() + last, 0.0);
        // Redistribute the residual across the span when a seam is an exact
        // interior anchor. Never leave a short final chord to hit an anchor.
        const double scale = sum > 0.0 ? (arc[anchor_sites[a]] - position) / sum : 1.0;
        for (std::size_t i = first; i + 1 < last; ++i) {
            position += scale * lengths[i];
            const double t = parameter_at_arc(grid, evaluate_velocity, position, arc_cell);
            if (!(t > result.parameters.back() && t < anchors[a])) {
                throw std::invalid_argument("Output spacing cannot be represented at numerical precision.");
            }
            result.parameters.push_back(t);
            result.points.push_back(spline.evaluate(t, first_control) + offset);
        }
        result.parameters.push_back(anchors[a]);
        result.points.push_back(anchor_points[a]);
    }
    return result;
}

} // namespace

bool spline_within_deviation(
    const Spline& spline, const Spline& derivative, const Points& points, const std::vector<double>& u, double tolerance,
    std::vector<bool>* failed_edges
) {
    const auto breaks = breaks_at(spline.knots, u);
    BezierEvaluator evaluate_interval{spline, derivative};
    std::size_t index = 0;
    auto source_at = [&](double t) {
        while (index + 2 < u.size() && u[index + 1] < t) { ++index; }
        const double fraction = (t - u[index]) / (u[index + 1] - u[index]);
        return points[index] * (1.0 - fraction) + points[index + 1] * fraction;
    };
    Point previous_source = source_at(breaks[0]);
    const double squared_limit = tolerance * tolerance;
    for (std::size_t i = 1; i < breaks.size(); ++i) {
        const Point source = source_at(breaks[i]);
        const auto controls = evaluate_interval(breaks[i - 1], breaks[i]);
        // The difference curve lies in this control hull. This bounds both
        // directions along entire source edges, rather than just at vertices.
        for (int j = 0; j < 4; ++j) {
            const double fraction = static_cast<double>(j) / 3.0;
            const Point linear = previous_source * (1.0 - fraction) + source * fraction;
            if (distance_sq(controls[j], linear) > squared_limit) {
                if (!failed_edges) { return false; }
                if (failed_edges->empty()) { failed_edges->resize(points.size()-1); }
                (*failed_edges)[index] = true;
                break;
            }
        }
        previous_source = source;
    }
    return !failed_edges || failed_edges->empty();
}

SampledSpline preview_spline(const Spline& spline, const std::vector<double>& anchors,
                             const Points& exact, Point origin) {
    const auto breaks = breaks_at(spline.knots,anchors);
    SampledSpline display{{exact.front()},{0}};
    int hint=0;
    std::size_t anchor=1;
    const auto derivative=spline.derivative();
    BezierEvaluator evaluate{spline,derivative};
    for (std::size_t i=1;i<breaks.size();++i) {
        const auto controls=evaluate(breaks[i-1],breaks[i]);
        const double roundoff=64*std::numeric_limits<double>::epsilon()*norm(controls[3]-controls[0]);
        const bool straight=point_to_segment_distance_sq(controls[1],controls[0],controls[3],0)<=roundoff*roundoff &&
                            point_to_segment_distance_sq(controls[2],controls[0],controls[3],0)<=roundoff*roundoff;
        const int subdivisions=straight ? 1 : 24;
        for (int j=1;j<=subdivisions;++j) {
            const double t=j==subdivisions ? breaks[i] : breaks[i-1]+(breaks[i]-breaks[i-1])*j/subdivisions;
            if (t<=display.parameters.back()) { continue; }
            display.parameters.push_back(t);
            display.points.push_back(t==anchors[anchor] ? exact[anchor++] : origin+spline.evaluate(t,hint));
        }
    }
    return display;
}

SampledSpline sample_spline(
    const Spline& spline, const Spline& derivative, double chord,
    const std::vector<double>& anchors, const Points& anchor_points,
    const Point& offset, bool periodic, double spacing_growth
) {
    auto breaks = breaks_at(spline.knots, anchors);
    breaks.erase(std::upper_bound(breaks.begin(),breaks.end(),anchors.back()),breaks.end());
    breaks.erase(breaks.begin(),std::lower_bound(breaks.begin(),breaks.end(),anchors.front()));
    auto grid = curvature_grid(spline, derivative, breaks, chord, periodic);
    if (grid.arc.back() == 0.0) { return {anchor_points, anchors}; }
    BezierEvaluator evaluate_interval{spline, derivative};
    auto certified = [&](double start, double end, Point first, Point last,
                         std::vector<double>::const_iterator& knot) {
        // Each cubic piece lies in its Bezier control hull, even when the
        // candidate chord crosses knots. Certify against the actual chord.
        while (knot != breaks.end() && *knot <= start) { ++knot; }
        while (start < end) {
            const double next = knot == breaks.end() ? end : std::min(end, *knot);
            const auto control = evaluate_interval(start, next);
            for (const auto& point : control) {
                if (point_to_segment_distance_sq(point, first, last, 0.0) > chord * chord) {
                    return false;
                }
            }
            start = next;
            if (knot != breaks.end() && *knot == next) { ++knot; }
        }
        return true;
    };
    const auto density = graded_density(grid, periodic, spacing_growth);
    const auto proposal = sample_curvature_density(grid, density, spline, derivative, offset,
                                                  anchors, anchor_points, periodic);
    SampledSpline result;
    result.points.reserve(proposal.points.size());
    result.parameters.reserve(proposal.parameters.size());
    result.points.push_back(proposal.points.front());
    result.parameters.push_back(proposal.parameters.front());
    auto knot = breaks.cbegin();
    int first_control = 0;
    // Refine only a rejected chord. Both children are checked against their
    // own control hulls, retaining the existing endpoint at each exact anchor.
    auto append = [&](auto&& self, double end, Point last, int depth) -> void {
        const double start = result.parameters.back();
        auto next_knot = knot;
        if (certified(start, end, result.points.back()-offset, last-offset, next_knot)) {
            knot = next_knot;
            result.parameters.push_back(end);
            result.points.push_back(last);
            return;
        }
        const double mid = start + (end-start)*0.5;
        if (mid <= start || mid >= end || depth >= std::numeric_limits<double>::digits) {
            throw std::invalid_argument("Output chord cannot be represented at numerical precision.");
        }
        self(self, mid, spline.evaluate(mid, first_control) + offset, depth+1);
        self(self, end, last, depth+1);
    };
    for (std::size_t i = 1; i < proposal.points.size(); ++i) {
        append(append, proposal.parameters[i], proposal.points[i], 0);
    }
    return result;
}

} // namespace pathrefine
