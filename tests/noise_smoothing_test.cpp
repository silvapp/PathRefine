#include "compute/filters.hpp"
#include "core/curvature_comb.hpp"
#include "core/document.hpp"

#include <QtTest>

using namespace pathrefine;

namespace {

// Vary the sampling density independently of the shape. The seam lies in
// the most densely or sparsely sampled region depending on the phase.
Points loop(int edges, double phase, double stretch, double noise) {
    Points points;
    for (int i = 0; i < edges; ++i) {
        const double t = 2 * std::acos(-1.) * i / edges;
        const double angle = t + .035 * std::sin(4 * t + phase);
        const double radius = 2.9 + noise * std::sin(27 * t);
        points.push_back({radius * std::cos(angle), stretch * radius * std::sin(angle), 0});
    }
    points.push_back(points.front());
    return points;
}

double curvature(Point velocity, Point acceleration) {
    return norm(cross(velocity, acceleration)) / std::pow(norm(velocity), 3);
}

// Two tangent fillets, one long straight edge and a broad reverse arc.
// A half turn about the midpoint closes the path with the same four pieces.
Points mixed_radius_loop() {
    Points points{{0, 0, 0}};
    double heading = 0;
    const auto arc = [&](double radius, double turn, int edges) {
        const auto start = points.back();
        const auto offset = [radius](double t) { return Point{radius * std::sin(t), -radius * std::cos(t), 0}; };
        for (int i = 1; i <= edges; ++i) {
            points.push_back(start + (offset(heading + turn * i / edges) - offset(heading)));
        }
        heading += turn;
    };
    const double pi = std::acos(-1.);
    arc(7, pi / 2, 66);
    points.push_back(points.back() + Point{0, 80, 0});
    arc(7, 2 * pi / 3, 88);
    arc(-600, -pi / 6, 200);
    const auto half = points.size() - 1;
    for (std::size_t i = 1; i <= half; ++i) { points.push_back(points[half] - points[i]); }
    return points;
}

} // namespace

class NoiseSmoothingTest : public QObject {
    Q_OBJECT

private slots:
    void bowed_square_without_corner_detection() {
        const auto doc = Document::import_file(QFINDTESTDATA("../Toolpath_Testing/noisy_3d_bowed_square.prg"));
        QCOMPARE(doc.source.segments.size(), 1u);
        const auto original = precise_points(doc.source.segments.front().points);
        // Locate the four turns for measurement only. None are passed to the fit.
        const auto turns = detect_corners(original, {.025, 20});
        QCOMPARE(turns.size(), 4u);
        constexpr double tolerance = .025;
        // Put the exact seam at a turn, just past it, and on a broad arc.
        for (auto start : {std::size_t{0}, std::size_t{1}, original.size() / 8}) {
            auto source = doc.source;
            auto& points = source.segments.front().points;
            std::rotate(points.begin(), points.begin() + start, points.end() - 1);
            points.back() = points.front();
            const auto result = filter_path(source, {{false, CornerDetectionOptions{}}, {true, NoiseOptions{tolerance}}});
            QVERIFY(!result.detected_corners && result.corner_indices.empty());
            const auto& segment = result.path.segments.front();
            QVERIFY(!segment.curves.empty() && segment.curves.front().geometry);
            const auto& geometry = segment.curves.front().geometry;
            for (const auto& range : segment.curves) { QVERIFY(range.geometry == geometry); }
            const auto input = precise_points(points);
            QVERIFY(same_point(segment.points.front().precise(), input.front()));
            QVERIFY(same_point(segment.points.back().precise(), input.front()));
            const auto& curve = geometry->curve;
            const auto v = curve.derivative(), a = v.derivative();
            QVERIFY(norm(v.evaluate(1) - v.evaluate(0)) < 1e-7);
            QVERIFY(norm(a.evaluate(1) - a.evaluate(0)) < 1e-4);

            std::vector<double> arc{0};
            for (std::size_t i = 1; i < input.size(); ++i) {
                arc.push_back(arc.back() + norm(input[i] - input[i-1]));
            }
            int hint = 0;
            for (std::size_t i = 1; i < input.size(); ++i) {
                for (double f : {0., .5, 1.}) {
                    const double t = (arc[i-1] + f * (arc[i] - arc[i-1])) / arc.back();
                    const auto p = geometry->origin + curve.evaluate(t, hint);
                    QVERIFY(norm(p - (input[i-1] + (input[i] - input[i-1]) * f)) <= tolerance);
                }
            }

            // Tight turns require high curvature. Measure ripples separately
            // on the four sides, leaving 1 mm around each turn.
            const auto comb = calculate_curvature_comb(result.path.segments, .05);
            QCOMPARE(comb.size(), 1u);
            double variation = 0., previous = -1.;
            for (const auto& tooth : comb.front()) {
                if (std::any_of(turns.begin(), turns.end(), [&](auto i) {
                        return norm(tooth.position - original[i]) <= 1.;
                    })) {
                    previous = -1.;
                    continue;
                }
                const double k = norm(tooth.curvature);
                QVERIFY(k < .04);
                if (previous >= 0.) { variation += std::abs(k - previous); }
                previous = k;
            }
            QVERIFY(variation < .35);
        }
    }

    void fillets_between_long_edges_and_broad_arcs() {
        const auto input = mixed_radius_loop();
        std::vector<double> arc{0};
        for (std::size_t i = 1; i < input.size(); ++i) {
            arc.push_back(arc.back() + norm(input[i] - input[i-1]));
        }
        for (double tolerance : {.01, .025}) {
            SplineRanges ranges;
            const auto result = smooth_polyline(input, {tolerance}, nullptr, &ranges);
            QVERIFY(same_point(result.front(), input.front()));
            QVERIFY(same_point(result.back(), input.front()));
            QVERIFY(!ranges.empty() && ranges.front().geometry);
            const auto& geometry = *ranges.front().geometry;
            const auto& curve = geometry.curve;
            const auto v = curve.derivative(), a = v.derivative();
            QVERIFY(norm(v.evaluate(1) - v.evaluate(0)) < 1e-7);
            QVERIFY(norm(a.evaluate(1) - a.evaluate(0)) < 1e-5);
            // Check the whole loop, including the seam and the unsupported
            // interior of each straight. Exclude only the curvature transitions
            // from the constant-radius check.
            int pi = 0, vi = 0, ai = 0;
            for (std::size_t i = 1; i < input.size(); ++i) {
                const double length = arc[i] - arc[i-1];
                for (int j = 0; j <= 8; ++j) {
                    const double f = j / 8.;
                    const double t = (arc[i-1] + f * length) / arc.back();
                    const Point p = geometry.origin + curve.evaluate(t, pi);
                    const Point source = input[i-1] + (input[i] - input[i-1]) * f;
                    QVERIFY(norm(p - source) < tolerance);
                    const auto velocity = v.evaluate(t, vi);
                    const double k = cross(velocity, a.evaluate(t, ai)).z / std::pow(norm(velocity), 3);
                    QVERIFY(k > -.002 && k < .145);
                    if (j == 4) {
                        const double expected = length < 1 ? 1./7 : length < 10 ? -1./600 : 0.;
                        QVERIFY(std::abs(k - expected) < (length < 1 ? .001 : .00001));
                    }
                }
            }
        }
    }

    void periodic_circle_has_no_wide_seam() {
        for (double phase : {0., std::acos(-1.)}) {
            auto input = loop(172, phase, 1., 0.);
            for (auto& p : input) { p = {p.x, .8 * p.y, .6 * p.y}; }
            SplineRanges ranges;
            const auto result = smooth_polyline(input, {.01}, nullptr, &ranges);
            QVERIFY(same_point(result.front(), input.front()));
            QVERIFY(same_point(result.back(), input.front()));
            QVERIFY(!ranges.empty() && ranges.front().geometry);
            const auto& curve = ranges.front().geometry->curve;
            const auto v = curve.derivative(), a = v.derivative();
            QVERIFY(norm(v.evaluate(1) - v.evaluate(0)) < 1e-9);
            QVERIFY(norm(a.evaluate(1) - a.evaluate(0)) < 1e-8);
            for (std::size_t i = 3; i < curve.control.size(); ++i) {
                const double width = curve.knots[i+1] - curve.knots[i];
                QVERIFY(std::abs(width - 1. / (curve.control.size() - 3)) < 1e-12);
            }
            for (int i = 0; i <= 2000; ++i) {
                const double t = i / 2000.;
                QVERIFY(std::abs(curvature(v.evaluate(t), a.evaluate(t)) - 1. / 2.9) < .001);
            }
        }
    }

    void noisy_ellipse_preserves_varying_curvature() {
        const auto input = loop(120, 0., 1.5, .005);
        SplineRanges ranges;
        smooth_polyline(input, {.01}, nullptr, &ranges);
        QVERIFY(!ranges.empty() && ranges.front().geometry);
        const auto& geometry = *ranges.front().geometry;
        const auto& curve = geometry.curve;
        const auto v = curve.derivative(), a = v.derivative();
        for (int i = 0; i <= 2000; ++i) {
            const double t = i / 2000.;
            const Point p = geometry.origin + curve.evaluate(t);
            // Compare at the corresponding ellipse angle, independent of spline speed.
            const double angle = std::atan2(p.y / 1.5, p.x);
            const double expected = 1.5 / (2.9 * std::pow(1 + 1.25 * std::pow(std::cos(angle), 2), 1.5));
            QVERIFY(std::abs(curvature(v.evaluate(t), a.evaluate(t)) - expected) < .025);
        }
    }
};

QTEST_GUILESS_MAIN(NoiseSmoothingTest)
#include "noise_smoothing_test.moc"
