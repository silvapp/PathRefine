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

std::vector<double> arc_lengths(const Points& input) {
    std::vector<double> arc{0};
    for (std::size_t i = 1; i < input.size(); ++i) {
        arc.push_back(arc.back() + norm(input[i] - input[i-1]));
    }
    return arc;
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
    void bowed_square_without_corner_detection_data() {
        QTest::addColumn<double>("deviation");
        QTest::addColumn<double>("chord");
        QTest::newRow("original") << 0. << .001;
        QTest::newRow("rounded") << .1 << .001;
        QTest::newRow("automatic sampling") << .1 << 0.;
        QTest::newRow("wider blends") << .2 << .001;
    }

    void bowed_square_without_corner_detection() {
        QFETCH(double, deviation);
        QFETCH(double, chord);
        const CornerRoundingOptions rounding{deviation, chord};
        const auto doc = Document::import_file(QFINDTESTDATA("../Toolpath_Testing/noisy_3d_bowed_square.prg"));
        QCOMPARE(doc.source.segments.size(), 1u);
        const auto original = precise_points(doc.source.segments.front().points);
        // Locate the four turns for measurement only. None are passed to the fit.
        const auto turns = detect_corners(original, {.025, 20});
        QCOMPARE(turns.size(), 4u);
        constexpr double tolerance = .025;
        // Start at a turn, just past it, on a broad arc and at a noisy point
        // on the opposite arc where the seam constraint affects the fit.
        for (auto start : {std::size_t{0}, std::size_t{1}, original.size() / 8, std::size_t{1914}}) {
            auto source = doc.source;
            auto& points = source.segments.front().points;
            std::rotate(points.begin(), points.begin() + start, points.end() - 1);
            points.back() = points.front();
            const auto result = filter_path(source, {{false, CornerDetectionOptions{}}, {deviation > 0, rounding},
                                                     {true, NoiseOptions{tolerance}}});
            QVERIFY(!result.detected_corners && result.corner_indices.empty());
            if (deviation > 0) {
                QVERIFY(result.rounding && result.rounding->rounded >= 3);
            }
            const auto& segment = result.path.segments.front();
            QVERIFY(!segment.curves.empty() && segment.curves.front().geometry);
            const auto& geometry = segment.curves.front().geometry;
            for (const auto& range : segment.curves) { QVERIFY(range.geometry == geometry); }
            // The fit is bounded against the full-precision input of its own stage.
            const auto input = round_corners(precise_points(points), rounding);
            QVERIFY(same_point(segment.points.front().precise(), input.front()));
            QVERIFY(same_point(segment.points.back().precise(), input.front()));
            QVERIFY(same_point(geometry->origin, input.front()));
            const auto& curve = geometry->curve;
            const auto v = curve.derivative(), a = v.derivative();
            QVERIFY(norm(v.evaluate(1) - v.evaluate(0)) < 1e-7);
            QVERIFY(norm(a.evaluate(1) - a.evaluate(0)) < 1e-4);

            const auto arc = arc_lengths(input);
            int hint = 0, vi = 0, ai = 0;
            for (std::size_t i = 1; i < input.size(); ++i) {
                for (double f : {0., .5, 1.}) {
                    const double t = (arc[i-1] + f * (arc[i] - arc[i-1])) / arc.back();
                    const auto p = geometry->origin + curve.evaluate(t, hint);
                    QVERIFY(norm(p - (input[i-1] + (input[i] - input[i-1]) * f)) <= tolerance);
                    // A rounded bend must not collapse back into a sharp spike.
                    // The fixed seam can prevent rounding its nearest turn.
                    if (deviation > 0 && norm(p - input.front()) > 1.) {
                        QVERIFY(curvature(v.evaluate(t, vi), a.evaluate(t, ai)) < 2. / deviation);
                    }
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

    void rounded_loop_with_tight_noise_allowance() {
        const auto doc = Document::import_file(QFINDTESTDATA("../Toolpath_Testing/noisy_3d_bowed_square.prg"));
        const auto source = precise_points(doc.source.segments.front().points);
        const auto input = round_corners(source, {.1, .001});
        SplineRanges ranges;
        const auto output = smooth_polyline(input, {.02}, nullptr, &ranges);
        QVERIFY(!ranges.empty() && ranges.front().geometry);
        const auto& fit = *ranges.front().geometry;
        QVERIFY(same_point(fit.origin, input.front()));
        QVERIFY(same_point(output.front(), output.back()));
        // Check the weighted RMS as well as peak error on the rounded path.
        const auto arc = arc_lengths(input);
        double integral = 0., previous = 0.;
        int hint = 0;
        for (std::size_t i = 1; i < input.size(); ++i) {
            const auto p = fit.origin + fit.curve.evaluate(arc[i] / arc.back(), hint);
            const double error = distance_sq(p, input[i]);
            QVERIFY(error <= .02 * .02);
            integral += .5 * (error + previous) * (arc[i] - arc[i-1]);
            previous = error;
        }
        QVERIFY(std::sqrt(integral / arc.back()) <= .005);
        const auto turns = detect_corners(source, {.025, 20});
        const auto v = fit.curve.derivative(), a = v.derivative();
        for (double t : fit.curve.knots) {
            const auto p = fit.origin + fit.curve.evaluate(t);
            if (std::none_of(turns.begin(), turns.end(), [&](auto i) { return norm(p - source[i]) <= 1.; })) {
                QVERIFY(curvature(v.evaluate(t), a.evaluate(t)) < .04);
            }
        }
    }

    void noisy_loop_remains_smooth_data() {
        QTest::addColumn<double>("allowance");
        QTest::addColumn<double>("rounding");
        QTest::addColumn<int>("start");
        for (int microns = 15; microns <= 19; ++microns) {
            QTest::addRow("rounded-%d", microns) << microns * .001 << .1 << 0;
        }
        QTest::newRow("seam before bend") << .015 << .1 << 757;
        QTest::newRow("wide rounding") << .015 << .5 << 0;
        QTest::newRow("without rounding") << .015 << 0. << 0;
    }

    void noisy_loop_remains_smooth() {
        QFETCH(double, allowance);
        QFETCH(double, rounding);
        QFETCH(int, start);
        const auto doc = Document::import_file(QFINDTESTDATA("../Toolpath_Testing/noisy_3d_bowed_square.prg"));
        auto source = precise_points(doc.source.segments.front().points);
        std::rotate(source.begin(), source.begin() + start, source.end() - 1);
        source.back() = source.front();
        const auto turns = detect_corners(source, {.025, 20});
        QCOMPARE(turns.size(), 4u);
        const double turn_radius = std::max(1., 4 * rounding);
        const auto input = round_corners(source, {rounding, .001});
        const auto arc = arc_lengths(input);
        SplineRanges ranges;
        const auto output = smooth_polyline(input, {allowance}, nullptr, &ranges);
        QVERIFY(same_point(output.front(), source.front()) && same_point(output.back(), source.front()));
        QVERIFY(!ranges.empty() && ranges.front().geometry);
        const auto& fit = *ranges.front().geometry;
        QVERIFY(same_point(fit.origin, input.front()));
        for (const auto& range : ranges) { QVERIFY(range.geometry.get() == &fit); }
        const auto v = fit.curve.derivative(), a = v.derivative();
        QVERIFY(norm(v.evaluate(1) - v.evaluate(0)) < 1e-7);
        QVERIFY(norm(a.evaluate(1) - a.evaluate(0)) < 1e-4);

        // Independently integrate the squared error with four-point Gauss-Legendre.
        // Check the ends of each interval too, including every original vertex.
        auto breaks = fit.curve.knots;
        for (double s : arc) { breaks.push_back(s / arc.back()); }
        std::sort(breaks.begin(), breaks.end());
        constexpr double sites[]{0., .0694318442029737, .3300094782075719, .6699905217924281, .9305681557970262, 1.};
        constexpr double weights[]{0., .1739274225687269, .3260725774312731, .3260725774312731, .1739274225687269, 0.};
        std::size_t edge = 0;
        double integral = 0., previous = -1., variation = 0.;
        int pi = 0, vi = 0, ai = 0;
        for (std::size_t i = 1; i < breaks.size(); ++i) {
            const double lo = breaks[i-1], hi = breaks[i];
            if (hi == lo) { continue; }
            while (arc[edge+1] / arc.back() <= lo) { ++edge; }
            for (std::size_t j = 0; j < std::size(sites); ++j) {
                const double t = lo + sites[j] * (hi - lo);
                const auto p = fit.origin + fit.curve.evaluate(t, pi);
                const double fraction = (t * arc.back() - arc[edge]) / (arc[edge+1] - arc[edge]);
                const auto q = input[edge] + (input[edge+1] - input[edge]) * fraction;
                const double error = distance_sq(p, q);
                QVERIFY(error <= allowance * allowance);
                integral += (hi - lo) * error * weights[j];
                if (std::any_of(turns.begin(), turns.end(), [&](auto turn) {
                        return norm(p - source[turn]) <= turn_radius;
                    })) {
                    previous = -1.;
                    continue;
                }
                const double k = curvature(v.evaluate(t, vi), a.evaluate(t, ai));
                QVERIFY(k < .055);
                if (previous >= 0.) { variation += std::abs(k - previous); }
                previous = k;
            }
        }
        // The estimated noise on the rounded fixture is just under 0.004012 mm.
        if (rounding > 0.) { QVERIFY(std::sqrt(integral) <= std::max(.004012, allowance / 4)); }
        QVERIFY(variation < 1.3);
    }

    void wide_blends_have_one_curvature_peak() {
        // Four smooth 3D sides with the same sampling density as a clean CAM loop.
        Points source;
        for (int side = 0; side < 4; ++side) {
            for (int i = 0; i < 202; ++i) {
                const double t = i / 202., bow = 4 * t * (1 - t);
                Point p{50 + 10 * bow, 100 * t - 50, 30 * bow};
                for (int j = 0; j < side; ++j) { p = {-p.y, p.x, p.z}; }
                source.push_back(p);
            }
        }
        source.push_back(source.front());
        const auto input = round_corners(source, {1., .001});
        const auto arc = arc_lengths(input);
        for (double allowance : {.015, .019, .05}) {
            SplineRanges ranges;
            smooth_polyline(input, {allowance}, nullptr, &ranges);
            QVERIFY(!ranges.empty() && ranges.front().geometry);
            const auto& fit = *ranges.front().geometry;
            QVERIFY(same_point(fit.origin, input.front()));
            const auto v = fit.curve.derivative(), a = v.derivative();
            // The fourth turn is the exact seam. Check both shoulders of
            // each of the three fillets, including between the spline knots.
            for (int turn : {202, 404, 606}) {
                double peak = 0., variation = 0., previous = -1.;
                for (std::size_t i = 1; i < input.size(); ++i) {
                    if (norm(input[i] - source[turn]) > 5.) { continue; }
                    for (int j = 0; j <= 16; ++j) {
                        const double t = (arc[i-1] + (arc[i] - arc[i-1]) * (j / 16.)) / arc.back();
                        const auto p = fit.origin + fit.curve.evaluate(t);
                        QVERIFY(norm(p - (input[i-1] + (input[i] - input[i-1]) * (j / 16.))) <= allowance);
                        const double k = curvature(v.evaluate(t), a.evaluate(t));
                        peak = std::max(peak, k);
                        if (previous >= 0.) { variation += std::abs(k - previous); }
                        previous = k;
                    }
                }
                QVERIFY(peak > .7 && peak < 1.2);
                QVERIFY(variation <= 2 * peak + .02);
            }
        }
    }

    void wide_rounding_keeps_one_smooth_loop_data() {
        QTest::addColumn<double>("chord");
        QTest::addColumn<double>("allowance");
        QTest::addColumn<int>("start");
        QTest::newRow("long blend chords") << .01 << .03 << 0;
        QTest::newRow("fine blend chords") << .001 << .03 << 0;
        QTest::newRow("default allowance") << .001 << .025 << 0;
        QTest::newRow("seam on smooth side") << .001 << .025 << 379;
    }

    void wide_rounding_keeps_one_smooth_loop() {
        QFETCH(double, chord);
        QFETCH(double, allowance);
        QFETCH(int, start);
        auto doc = Document::import_file(QFINDTESTDATA("../Toolpath_Testing/noisy_3d_bowed_square.prg"));
        auto& points = doc.source.segments.front().points;
        std::rotate(points.begin(), points.begin() + start, points.end() - 1);
        points.back() = points.front();
        const CornerRoundingOptions rounding{10., chord};
        const NoiseOptions noise{allowance};
        const auto original = precise_points(points);
        const auto input = round_corners(original, rounding);
        const auto result = filter_path(doc.source, {{true, rounding}, {true, noise}});
        QVERIFY(result.rounding && result.rounding->rounded == (start ? 4u : 3u));
        QVERIFY(!result.detected_corners);
        const auto& segment = result.path.segments.front();
        const auto& ranges = segment.curves;
        QVERIFY(!ranges.empty() && ranges.front().geometry);
        const auto& fit = *ranges.front().geometry;
        double end = 0.;
        for (const auto& range : ranges) {
            QCOMPARE(range.begin, end);
            QCOMPARE(range.geometry.get(), &fit);
            end = range.end;
        }
        QCOMPARE(end, double(segment.points.size() - 1));
        const auto arc = arc_lengths(input);
        int hint = 0;
        double squared_error = 0.;
        for (std::size_t i = 1; i < input.size(); ++i) {
            for (double f : {0., .5, 1.}) {
                const double t = (arc[i-1] + f * (arc[i] - arc[i-1])) / arc.back();
                const Point source = input[i-1] + (input[i] - input[i-1]) * f;
                const double error = norm(fit.origin + fit.curve.evaluate(t, hint) - source);
                QVERIFY(error <= noise.tolerance);
                if (f != .5) { squared_error += .5 * (arc[i] - arc[i-1]) * error * error; }
            }
        }
        if (chord == .001) { QVERIFY(std::sqrt(squared_error / arc.back()) <= allowance / 4); }

        // A single curvature peak can still have steep steps on its shoulders.
        // At a simple cubic knot only jerk jumps. The resulting jump in the
        // arc-length derivative of (v x a) / |v|^3 is (v x delta_j) / |v|^4.
        const auto turns = detect_corners(original, {.025, 20});
        QCOMPARE(turns.size(), 4u);
        const auto velocity = fit.curve.derivative(), acceleration = velocity.derivative();
        const auto jerk = acceleration.derivative();
        for (auto turn : turns) {
            if (turn == 0) { continue; } // A turn at the fixed seam stays sharp.
            double peak = 0., max_jump = 0.;
            for (std::size_t i = 1; i < jerk.control.size(); ++i) {
                const double t = jerk.knots[i];
                if (norm(fit.origin + fit.curve.evaluate(t) - original[turn]) > 22.) { continue; }
                const Point v = velocity.evaluate(t);
                peak = std::max(peak, curvature(v, acceleration.evaluate(t)));
                const Point change = cross(v, jerk.control[i] - jerk.control[i-1]);
                max_jump = std::max(max_jump, norm(change) / std::pow(norm(v), 4));
            }
            QVERIFY(peak > .08 && peak < .1);
            QVERIFY(max_jump < .004);
        }
        // Measure the middle 40 mm of each side separately from the
        // intentional curvature peaks at the blends and the fixed seam.
        const auto comb = calculate_curvature_comb(result.path.segments, .1);
        QCOMPARE(comb.size(), 1u);
        double previous = -1., variation = 0.;
        int samples = 0;
        for (const auto& tooth : comb.front()) {
            const auto p = tooth.position;
            if (std::abs(p.x - 150.) > 20. && std::abs(p.y + 150.) > 20.) {
                previous = -1.;
                continue;
            }
            const double k = norm(tooth.curvature);
            QVERIFY(k > .016 && k < .027);
            if (previous >= 0.) { variation += std::abs(k - previous); }
            previous = k;
            ++samples;
        }
        QVERIFY(samples > 1600);
        QVERIFY(variation < .09);
    }

    void isolated_long_chords_on_tilted_arc() {
        // The first, middle and last chords each span ten ordinary steps.
        // The neighboring triples all describe the same circle in 3D.
        Points input;
        for (int i = 0; i <= 120; ++i) {
            if ((i > 0 && i < 10) || (i > 55 && i < 65) || (i > 110 && i < 120)) { continue; }
            const double t = .01 * i;
            input.push_back({6 * std::sin(t), 8 * std::sin(t), 10 * std::cos(t)});
        }
        SplineRanges ranges;
        const auto output = smooth_polyline(input, {.03}, nullptr, &ranges);
        QVERIFY(!ranges.empty() && ranges.front().geometry);
        double end = 0.;
        for (const auto& range : ranges) {
            QCOMPARE(range.begin, end);
            QCOMPARE(range.geometry, ranges.front().geometry);
            end = range.end;
        }
        QCOMPARE(end, double(output.size() - 1));
    }

    void long_straights_between_arcs() {
        // A tilted racetrack. The initial straight crosses the seam and
        // neither half on its own reaches eight ordinary steps.
        Points input{{0, 0, 0}};
        const double pi = std::acos(-1.);
        const auto arc = [&](double x, double sign) {
            for (int i = 0; i <= 40; ++i) {
                const double t = pi * i / 40;
                const double y = 10 * (1 - sign * std::cos(t));
                input.push_back({x + sign * 10 * std::sin(t), .8 * y, .6 * y});
            }
        };
        arc(5, 1);
        arc(-5, -1);
        input.push_back(input.front());
        const AdaptiveOptions adaptive{.001};
        for (bool sample : {false, true}) {
            SplineRanges ranges;
            const auto output = smooth_polyline(input, {.1}, nullptr, &ranges, sample ? &adaptive : nullptr);
            QVERIFY(!ranges.empty());
            QCOMPARE(ranges.front().begin, 1.);
            QCOMPARE(ranges.back().end, double(output.size() - 2));
            QVERIFY(same_point(output.front(), input.front()));
            QVERIFY(same_point(output.back(), input.front()));
            QVERIFY(same_point(output[1], input[1]));
            QVERIFY(same_point(output[output.size()-2], input[input.size()-2]));
            int gaps = 0;
            for (std::size_t i = 0; i < ranges.size(); ++i) {
                QCOMPARE(bool(ranges[i].geometry), !sample);
                if (i == 0 || ranges[i-1].end == ranges[i].begin) { continue; }
                ++gaps;
                const auto edge = std::size_t(ranges[i-1].end);
                QCOMPARE(ranges[i].begin, double(edge + 1));
                QVERIFY(same_point(output[edge], input[41]));
                QVERIFY(same_point(output[edge+1], input[42]));
            }
            QCOMPARE(gaps, 1);
        }
    }

    void subdivided_straight_preserves_detector_anchors() {
        Points input;
        for (int i = 0; i <= 20; ++i) { input.push_back({.6 * i, 0, .8 * i}); }
        for (int i = 1; i <= 20; ++i) {
            const double t = i / 12.;
            input.push_back({12 + 7.2 * std::sin(t), 12 * (1 - std::cos(t)), 16 + 9.6 * std::sin(t)});
        }
        const AdaptiveOptions adaptive{.001};
        for (bool sample : {false, true}) {
            CornerIndices anchors{8, 20, 40};
            SplineRanges ranges;
            const auto output = smooth_polyline(input, {.025}, &anchors, &ranges, sample ? &adaptive : nullptr);
            QVERIFY(!ranges.empty());
            QCOMPARE(anchors.size(), 3u);
            QVERIFY(same_point(output[anchors[0]], input[8]));
            QVERIFY(same_point(output[anchors[1]], input[20]));
            QCOMPARE(anchors[2], output.size() - 1);
            QCOMPARE(ranges.front().begin, double(anchors[1]));
            if (!sample) {
                QCOMPARE(anchors[1], 20u);
                QVERIFY(std::equal(input.begin(), input.begin() + 21, output.begin(), same_point));
            }
        }
        input.resize(21);
        SplineRanges ranges;
        const auto line = smooth_polyline(input, {.1}, nullptr, &ranges);
        QVERIFY(ranges.empty());
        QVERIFY(std::equal(input.begin(), input.end(), line.begin(), line.end(), same_point));
    }

    void straight_projection_with_curved_depth() {
        Points input;
        for (int i = 0; i <= 50; ++i) {
            const double x = i - 25.;
            input.push_back({x, 0, -.01 * x * x});
        }
        SplineRanges ranges;
        const auto output = smooth_polyline(input, {.1}, nullptr, &ranges);
        QVERIFY(!ranges.empty());
        QCOMPARE(ranges.front().begin, 0.);
        QCOMPARE(ranges.back().end, double(output.size() - 1));
        QVERIFY(ranges.front().geometry == ranges.back().geometry);
        const auto& fit = *ranges.front().geometry;
        QVERIFY(std::abs(fit.origin.z + fit.curve.evaluate(.5).z) <= .1);
    }

    void rounded_semicircle_data() {
        QTest::addColumn<double>("deviation");
        QTest::addColumn<double>("allowance");
        QTest::addColumn<double>("chord");
        QTest::addColumn<double>("max_excess");
        QTest::newRow("wide blends") << 10. << .1 << .001 << .015;
        QTest::newRow("tight allowance") << 10. << .015 << .001 << .015;
        QTest::newRow("short residual edges") << 6. << .025 << .001 << .015;
        QTest::newRow("similar blend and arc spacing") << 5. << .01 << .001 << .001;
        QTest::newRow("coarse blend sampling") << 5. << .01 << .01 << .002;
        QTest::newRow("bracketed shoulder") << .8 << .025 << .0005 << .01;
        QTest::newRow("narrow blends") << 1. << .025 << .001 << .015;
        QTest::newRow("blend below noise allowance") << .01 << .025 << .001 << .015;
        QTest::newRow("sharp turns") << 0. << .1 << .001 << .015;
    }

    void rounded_semicircle() {
        QFETCH(double, deviation);
        QFETCH(double, allowance);
        QFETCH(double, chord);
        QFETCH(double, max_excess);
        const auto doc = Document::import_file(QFINDTESTDATA("../Toolpath_Testing/semicircle_r50_with_straights.nc"));
        const CornerRoundingOptions rounding{deviation, chord};
        const auto result = filter_path(doc.source, {{deviation > 0., rounding}, {true, NoiseOptions{allowance}}});
        if (deviation > 0.) { QVERIFY(result.rounding && result.rounding->rounded == 2); }
        const auto rounded = round_corners(precise_points(doc.source.segments.front().points), rounding);
        const auto& segment = result.path.segments.front();
        QVERIFY(same_point(segment.points.front().precise(), rounded.front()));
        QVERIFY(same_point(segment.points.back().precise(), rounded.back()));
        QVERIFY(!segment.curves.empty() && segment.curves.front().geometry);
        const auto& geometry = segment.curves.front().geometry;
        for (const auto& range : segment.curves) { QVERIFY(range.geometry == geometry); }

        // The approaches are single, exact linear moves. The analytic
        // parameter runs only from the end of one to the start of the other.
        QCOMPARE(segment.curves.front().begin, 1.);
        QCOMPARE(segment.curves.back().end, double(segment.points.size() - 2));
        const Points input(rounded.begin()+1, rounded.end()-1);
        const auto stored = store_points({input.front(), input.back()});
        QVERIFY(same_point(segment.points[1].precise(), stored.front().precise()));
        QVERIFY(same_point(segment.points[segment.points.size()-2].precise(), stored.back().precise()));
        const auto arc = arc_lengths(input);
        const auto& curve = geometry->curve;
        const auto v = curve.derivative(), a = v.derivative();
        double left = 0., right = 0., previous = 0., variation = 0.;
        // Include knot sites even when the blend is much shorter than a
        // source edge. Check both the fit and the signed curvature inside.
        auto breaks = curve.knots;
        for (double s : arc) { breaks.push_back(s / arc.back()); }
        std::sort(breaks.begin(), breaks.end());
        int pi = 0, vi = 0, ai = 0;
        std::size_t edge = 0;
        for (std::size_t i = 1; i < breaks.size(); ++i) {
            const double lo = breaks[i-1], hi = breaks[i];
            if (hi == lo) { continue; }
            while (arc[edge+1] / arc.back() <= lo) { ++edge; }
            for (int j = 0; j <= 8; ++j) {
                const double t = lo + (hi - lo) * (j / 8.);
                const double f = (t * arc.back() - arc[edge]) / (arc[edge+1] - arc[edge]);
                const Point p = geometry->origin + curve.evaluate(t, pi);
                const Point source = input[edge] + (input[edge+1] - input[edge]) * f;
                QVERIFY(norm(p - source) <= allowance);
                const Point velocity = v.evaluate(t, vi);
                const double k = cross(velocity, a.evaluate(t, ai)).z / std::pow(norm(velocity), 3);
                if (std::abs(source.x) <= 42.) { QVERIFY(std::abs(k + 1. / 50) < .0003); }
                auto& peak = p.x < 0. ? left : right;
                peak = std::max(peak, k);
                variation += std::abs(k - previous);
                previous = k;
            }
        }
        // From a straight to one peak per blend and the reverse R50 arc,
        // then back to a straight. Additional extrema increase this sum.
        if (deviation > 0.) {
            QVERIFY(left > .08 && right > .08);
            QVERIFY(direction_angle(v.evaluate(0), {1,0,0}) < 1e-10);
            QVERIFY(direction_angle(v.evaluate(1), {1,0,0}) < 1e-10);
        } else {
            // The unrounded vertical arc still meets both horizontal moves at a sharp turn.
            QVERIFY(std::abs(direction_angle(v.evaluate(0), {1,0,0}) - std::acos(0.)) < .01);
            QVERIFY(std::abs(direction_angle(v.evaluate(1), {1,0,0}) - std::acos(0.)) < .01);
        }
        variation += std::abs(previous);
        QVERIFY(variation < 2 * (left + right + 1. / 50) + max_excess);
    }

    void smooth_blend_to_reverse_arc_data() {
        QTest::addColumn<double>("chord");
        QTest::addColumn<int>("half");
        QTest::newRow("both shoulders in XY") << .001 << 0;
        QTest::newRow("leading blend in XZ") << .0005 << -1;
        QTest::newRow("trailing blend in XZ") << .01 << 1;
    }

    void smooth_blend_to_reverse_arc() {
        QFETCH(double, chord);
        QFETCH(int, half);
        auto source = Document::import_file(QFINDTESTDATA("../Toolpath_Testing/semicircle_r50_with_straights.nc")).source;
        if (half) {
            auto& points = source.segments.front().points;
            for (auto& p : points) { std::swap(p.y, p.z); }
            const auto middle = points.begin() + points.size() / 2;
            if (half < 0) { points.erase(middle + 1, points.end()); }
            else { points.erase(points.begin(), middle); }
        }
        const auto result = filter_path(source, {{true, CornerRoundingOptions{5., chord}}, {true, NoiseOptions{.01}}});
        const auto comb = calculate_curvature_comb(result.path.segments, .1);
        // In these two windows the normal turns from the blend toward
        // the R50 center. The signed curvature must not turn back.
        for (int side : {-1, 1}) {
            if (half && side != half) { continue; }
            std::vector<double> samples;
            for (const auto& run : comb) {
                for (const auto& tooth : run) {
                    const double x = side * tooth.position.x;
                    if (x >= 47. && x <= 52.) {
                        samples.push_back(std::copysign(norm(tooth.curvature), side * tooth.curvature.x));
                    }
                }
            }
            QVERIFY(samples.size() > 100);
            if (side > 0) { std::reverse(samples.begin(), samples.end()); }
            QVERIFY(samples.front() > .06);
            QVERIFY(samples.back() < -.018);
            QVERIFY(std::is_sorted(samples.rbegin(), samples.rend()));
        }
    }

    void fillets_between_long_edges_and_broad_arcs() {
        const auto input = mixed_radius_loop();
        const auto half = (input.size()-1) / 2;
        for (double tolerance : {.01, .025}) {
            SplineRanges ranges;
            const auto result = smooth_polyline(input, {tolerance}, nullptr, &ranges);
            QVERIFY(same_point(result.front(), input.front()));
            QVERIFY(same_point(result.back(), input.front()));
            QVERIFY(!ranges.empty() && ranges.front().geometry);
            // The seam now lies inside a single open fit. Both sides
            // reference the same parameter and therefore both derivatives.
            QCOMPARE(ranges.front().geometry, ranges.back().geometry);
            QCOMPARE(ranges.front().parameter(0), ranges.back().parameter(result.size() - 1));
            std::size_t lines = 0;
            for (std::size_t r = 1; r < ranges.size(); ++r) {
                if (ranges[r-1].end == ranges[r].begin) {
                    QCOMPARE(ranges[r-1].geometry, ranges[r].geometry);
                    continue;
                }
                const auto first = 67 + half * lines++;
                QVERIFY(first < input.size());
                const auto edge = std::size_t(ranges[r-1].end);
                QCOMPARE(ranges[r].begin, double(edge+1));
                QVERIFY(same_point(result[edge], input[first-1]));
                QVERIFY(same_point(result[edge+1], input[first]));
                const auto& geometry = *ranges[r].geometry;
                const auto& curve = geometry.curve;
                const auto v = curve.derivative(), a = v.derivative();
                const auto line = input[first] - input[first-1];
                QVERIFY(direction_angle(v.evaluate(0), line) < 1e-10);
                QVERIFY(direction_angle(v.evaluate(1), line * -1.) < 1e-10);
                Points span;
                for (std::size_t i = 0; i < half; ++i) {
                    span.push_back(input[(first+i) % (input.size()-1)]);
                }
                const auto arc = arc_lengths(span);
                int pi = 0, vi = 0, ai = 0;
                for (std::size_t i = 1; i < span.size(); ++i) {
                    const double length = arc[i] - arc[i-1];
                    for (int j = 0; j <= 8; ++j) {
                        const double f = j / 8.;
                        const double t = (arc[i-1] + f * length) / arc.back();
                        const Point p = geometry.origin + curve.evaluate(t, pi);
                        const Point source = span[i-1] + (span[i] - span[i-1]) * f;
                        QVERIFY(norm(p - source) < tolerance);
                        const auto velocity = v.evaluate(t, vi);
                        const double k = cross(velocity, a.evaluate(t, ai)).z / std::pow(norm(velocity), 3);
                        QVERIFY(k > -.002 && k < .145);
                        if (j == 4) {
                            const double expected = length < 1 ? 1./7 : -1./600;
                            QVERIFY(std::abs(k - expected) < (length < 1 ? .001 : .00001));
                        }
                    }
                }
            }
            QCOMPARE(lines, 2u);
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
