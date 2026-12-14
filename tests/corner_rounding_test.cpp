#include "compute/filters.hpp"
#include "core/document.hpp"

#include <QtTest>

#include <limits>

using namespace pathrefine;

namespace {

// Check both polylines independently of the spline certificate and its parameterization.
double sampled_distance(const Points& source, const Points& target) {
    double largest = 0;
    for (std::size_t i = 1; i < source.size(); ++i) {
        for (int k = 0; k <= 8; ++k) {
            const Point p = source[i-1] + (source[i] - source[i-1]) * (k / 8.0);
            double nearest = std::numeric_limits<double>::infinity();
            for (std::size_t j = 1; j < target.size(); ++j) {
                const Point edge = target[j] - target[j-1], offset = p - target[j-1];
                const double t = norm_sq(edge) ? std::clamp(dot(offset, edge) / norm_sq(edge), 0., 1.) : 0.;
                nearest = std::min(nearest, norm(offset - edge * t));
            }
            largest = std::max(largest, nearest);
        }
    }
    return largest;
}

Points noisy_bend() {
    Points points;
    for (int i = -100; i <= 100; ++i) {
        points.push_back({std::min(i, 0) * .005, std::max(i, 0) * .005, .001 * std::sin(i)});
    }
    return points;
}

} // namespace

class CornerRoundingTest : public QObject {
    Q_OBJECT

private slots:
    void noisy_bend_spans_multiple_edges() {
        const auto input = noisy_bend();
        for (double chord : {0., .001, .05}) {
            CornerRoundingStats stats;
            const auto result = round_corners(input, {.025, chord}, nullptr, &stats);
            QCOMPARE(stats.rounded, 1u);
            QCOMPARE(stats.skipped, 0u);
            QVERIFY(same_point(input.front(), result.front()));
            QVERIFY(same_point(input.back(), result.back()));
            QVERIFY(result.size() < input.size());
            const double deviation = sampled_distance(input, result);
            QVERIFY(deviation > .01 && deviation <= .025);
            QVERIFY(sampled_distance(result, input) <= .025);
        }
    }

    void noisy_straight_and_smooth_curve() {
        Points line, curve;
        for (int i = 0; i <= 300; ++i) {
            const double x = i * .01, z = .001 * std::sin(2.4 * i);
            line.push_back({x, 0, z});
            curve.push_back({std::cos(x), std::sin(x), .2*x + z});
        }
        for (const auto* input : {&line, &curve}) {
            CornerRoundingStats stats;
            const auto result = round_corners(*input, {.01, .001}, nullptr, &stats);
            QCOMPARE(stats.rounded, 0u);
            QCOMPARE(stats.skipped, 0u);
            QVERIFY(std::equal(input->begin(), input->end(), result.begin(), result.end(), same_point));
        }
    }

    void alternating_noise_and_unequal_spacing() {
        for (double step : {.001, .004, .01, .1}) {
            Points line, bend;
            for (int i = -500; i <= 500; ++i) {
                const double x = std::min(i, 0) * .001, y = std::max(i, 0) * step;
                const double z = i % 2 ? .002 : -.002;
                line.push_back({x+y, 0, z});
                bend.push_back({x, y, z});
            }
            CornerRoundingStats stats;
            const auto straight = round_corners(line, {.01, .001}, nullptr, &stats);
            QCOMPARE(stats.rounded, 0u);
            QVERIFY(std::equal(line.begin(), line.end(), straight.begin(), straight.end(), same_point));
            const auto result = round_corners(bend, {.01, .001}, nullptr, &stats);
            QCOMPARE(stats.rounded, 1u);
            QVERIFY(std::none_of(result.begin(), result.end(), [&](Point p) { return same_point(p, bend[500]); }));
        }
    }

    void single_peak_at_different_spacings() {
        for (double step : {.02, .05, .06, .08, .15}) {
            Points points;
            for (int i = -50; i <= 50; ++i) {
                points.push_back({std::min(i, 0)*step, std::max(i, 0)*step, .005*std::sin(i)});
            }
            CornerRoundingStats stats;
            const auto result = round_corners(points, {.01, .001}, nullptr, &stats);
            QCOMPARE(stats.rounded, 1u);
            QVERIFY(sampled_distance(points, result) <= .01);
            QVERIFY(sampled_distance(result, points) <= .01);
        }
    }

    void adjacent_turns_duplicates_and_reversals() {
        const Points step{{0,0,0},{1,0,0},{1,0,0},{1,.01,0},{2,.01,0}};
        CornerRoundingStats stats;
        const auto output = round_corners(step, {.01, .001}, nullptr, &stats);
        QCOMPARE(stats.rounded, 2u);
        for (std::size_t i = 1; i < output.size(); ++i) {
            QVERIFY(output[i].x >= output[i-1].x && output[i].y >= output[i-1].y);
            QVERIFY(!same_point(output[i-1], output[i]));
        }
        const Points reversal{{0,0,0},{1,0,0},{.5,0,0}};
        const auto result = round_corners(reversal, {}, nullptr, &stats);
        QCOMPARE(stats.skipped, 1u);
        QVERIFY(std::equal(reversal.begin(), reversal.end(), result.begin(), result.end(), same_point));
    }

    void protected_occurrences_and_analytic_ranges() {
        const Points path{{0,0,0},{1,0,0},{1,1,0},{0,1,0},{1,0,0},{2,0,0},{2,1,0}};
        CornerIndices corners{2,4};
        auto geometry = std::make_shared<DisplaySpline>();
        SplineRanges ranges{{4,6,0,geometry}};
        CornerRoundingStats stats;
        const auto output = round_corners(path, {.025, .001}, &corners, &stats, &ranges);
        QCOMPARE(stats.protected_count, 2u);
        QCOMPARE(stats.rounded, 2u);
        QVERIFY(same_point(output[corners[0]], path[2]));
        QVERIFY(same_point(output[corners[1]], path[4]));
        QCOMPARE(ranges.front().begin, double(corners[1]));
        QCOMPARE(ranges.front().end, double(output.size() - 1));
        QVERIFY(std::equal(path.end() - 3, path.end(), output.end() - 3, same_point));
    }

    void transition_has_continuous_curvature() {
        const Point u{1,0,0}, v{0,.6,.8};
        const auto curve = corner_transition({-1,0,0}, v, u, v, 2);
        const auto velocity = curve.derivative(), acceleration = velocity.derivative();
        QVERIFY(norm(velocity.evaluate(0) - u*2) < 1e-12);
        QVERIFY(norm(velocity.evaluate(1) - v*2) < 1e-12);
        QVERIFY(norm(acceleration.evaluate(0)) < 1e-12);
        QVERIFY(norm(acceleration.evaluate(1)) < 1e-12);
        for (double t : {1./3, 2./3}) {
            int hint = 0;
            QVERIFY(norm(acceleration.evaluate(t, hint, true) - acceleration.evaluate(t)) < 1e-12);
        }
    }

    void sample_programs() {
        auto square = Document::import_file(QFINDTESTDATA("../Toolpath_Testing/noisy_3d_bowed_square.prg"));
        auto semicircle = Document::import_file(QFINDTESTDATA("../Toolpath_Testing/semicircle_r50_with_straights.nc"));
        const AppConfig config;
        auto rounding = config.stages[1];
        rounding.enabled = true;
        square.filter({config.stages[0], rounding});
        QVERIFY(square.detected_corners && square.rounding_stats());
        QCOMPARE(square.detected_corners->size(), 4u);
        QCOMPARE(square.rounding_stats()->protected_count, 3u); // Seam is always fixed.
        QCOMPARE(square.rounding_stats()->rounded, 0u);
        QVERIFY(equal_geometry(square.source, square.current));
        square.filter({rounding});
        QVERIFY(square.rounding_stats());
        QCOMPARE(square.rounding_stats()->rounded, 3u);
        QCOMPARE(square.rounding_stats()->skipped, 0u);
        const auto& original = square.source.segments.front().points;
        const auto& output = square.current.segments.front().points;
        QVERIFY(same_point(original.front().precise(), output.front().precise()));
        QVERIFY(same_point(original.back().precise(), output.back().precise()));
        square.filter({rounding});
        QVERIFY(square.cached);
        QCOMPARE(square.rounding_stats()->rounded, 3u);
        semicircle.filter({rounding});
        QVERIFY(semicircle.rounding_stats());
        QCOMPARE(semicircle.rounding_stats()->rounded, 2u);
        QCOMPARE(semicircle.rounding_stats()->skipped, 0u);
    }
};

QTEST_GUILESS_MAIN(CornerRoundingTest)
#include "corner_rounding_test.moc"
