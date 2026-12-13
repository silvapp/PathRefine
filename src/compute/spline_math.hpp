#pragma once

#include "common.hpp"

#include <array>
#include <optional>
#include <utility>

namespace pathrefine {

// One pivot and elimination for each constraint row serves all three coordinates.
inline Points solve_linear_system(
    std::vector<std::vector<double>> matrix,
    Points rhs
) {
    const std::size_t size = matrix.size();
    if (size == 0 || rhs.size() != size) {
        return {};
    }
    for (const auto& row : matrix) {
        if (row.size() != size) {
            return {};
        }
    }
    for (std::size_t col = 0; col < size; ++col) {
        std::size_t pivot = col;
        double pivot_abs = std::abs(matrix[col][col]);
        for (std::size_t row = col + 1; row < size; ++row) {
            const double candidate = std::abs(matrix[row][col]);
            if (candidate > pivot_abs) {
                pivot_abs = candidate;
                pivot = row;
            }
        }
        if (pivot_abs <= 1e-18) {
            return {};
        }
        if (pivot != col) {
            std::swap(matrix[pivot], matrix[col]);
            std::swap(rhs[pivot], rhs[col]);
        }
        for (std::size_t row = col + 1; row < size; ++row) {
            const double factor = matrix[row][col] / matrix[col][col];
            if (factor == 0.0) {
                continue;
            }
            matrix[row][col] = 0.0;
            for (std::size_t inner = col + 1; inner < size; ++inner) {
                matrix[row][inner] -= factor * matrix[col][inner];
            }
            rhs[row] = rhs[row] - rhs[col] * factor;
        }
    }

    for (std::ptrdiff_t row = static_cast<std::ptrdiff_t>(size) - 1; row >= 0; --row) {
        const std::size_t idx = static_cast<std::size_t>(row);
        Point value = rhs[idx];
        for (std::size_t col = idx + 1; col < size; ++col) {
            value = value - rhs[col] * matrix[idx][col];
        }
        const double denom = matrix[idx][idx];
        if (std::abs(denom) <= 1e-18) {
            return {};
        }
        rhs[idx] = value / denom;
        if (!finite_point(rhs[idx])) {
            return {};
        }
    }
    return rhs;
}

struct BandedCholesky {
    std::vector<std::vector<double>> lower;
    std::size_t bandwidth = 0;
};

inline std::optional<BandedCholesky> factor_banded_normal_matrix(
    std::vector<std::vector<double>> normal,
    std::size_t bandwidth
) {
    const std::size_t size = normal.size();
    if (size == 0) {
        return std::nullopt;
    }
    for (const auto& row : normal) {
        if (row.size() != bandwidth + 1) {
            return std::nullopt;
        }
    }

    auto factor = [&](double regularization) -> std::optional<BandedCholesky> {
        std::vector<std::vector<double>> lower = normal;
        for (std::size_t row = 0; row < size; ++row) {
            lower[row][0] += regularization;
        }
        for (std::size_t row = 0; row < size; ++row) {
            const std::size_t col_start = row > bandwidth ? row - bandwidth : 0;
            for (std::size_t col = col_start; col <= row; ++col) {
                double value = lower[row][row - col];
                const std::size_t k_start = std::max(
                    row > bandwidth ? row - bandwidth : 0,
                    col > bandwidth ? col - bandwidth : 0
                );
                for (std::size_t k = k_start; k < col; ++k) {
                    value -= lower[row][row - k] * lower[col][col - k];
                }
                if (row == col) {
                    if (!std::isfinite(value) || value <= 1e-18) {
                        return std::nullopt;
                    }
                    lower[row][0] = std::sqrt(value);
                } else {
                    const double diagonal = lower[col][0];
                    if (!std::isfinite(diagonal) || diagonal <= 1e-18) {
                        return std::nullopt;
                    }
                    lower[row][row - col] = value / diagonal;
                }
            }
        }
        return BandedCholesky{std::move(lower), bandwidth};
    };

    if (std::optional<BandedCholesky> result = factor(0.0); result.has_value()) {
        return result;
    }
    double scale = 0.0;
    for (const auto& row : normal) {
        scale = std::max(scale, std::abs(row[0]));
    }
    if (!std::isfinite(scale) || scale <= 0.0) {
        scale = 1.0;
    }
    return factor(scale * 1e-12);
}

template <typename Value>
std::vector<Value> solve_banded_cholesky(
    const BandedCholesky& factor,
    const std::vector<Value>& rhs
) {
    const std::size_t size = factor.lower.size();
    if (rhs.size() != size) {
        return {};
    }
    std::vector<Value> solution(rhs);
    for (std::size_t row = 0; row < size; ++row) {
        Value value = solution[row];
        const std::size_t col_start = row > factor.bandwidth
            ? row - factor.bandwidth
            : 0;
        for (std::size_t col = col_start; col < row; ++col) {
            value = value - solution[col] * factor.lower[row][row - col];
        }
        solution[row] = value / factor.lower[row][0];
    }
    for (std::ptrdiff_t row = static_cast<std::ptrdiff_t>(size) - 1; row >= 0; --row) {
        const std::size_t idx = static_cast<std::size_t>(row);
        Value value = solution[idx];
        const std::size_t col_end = std::min(size, idx + factor.bandwidth + 1);
        for (std::size_t col = idx + 1; col < col_end; ++col) {
            value = value - solution[col] * factor.lower[col][col - idx];
        }
        solution[idx] = value / factor.lower[idx][0];
    }
    return solution;
}

inline int bspline_nonzero_basis(
    double parameter,
    int control_count,
    int degree,
    const std::vector<double>& knots,
    std::array<double, 4>& values, int first, bool from_left = false
) {
    values.fill(0.0);
    if (
        control_count <= 0 || degree < 0 || degree >= 4 ||
        control_count <= degree ||
        knots.size() < static_cast<std::size_t>(control_count + degree + 1)
    ) {
        return -1;
    }
    const double u = std::max(0.0, std::min(1.0, parameter));
    // Consecutive quadrature and fit sites commonly share a knot span.
    int span = first + degree;
    while (span + 1 < control_count && u >= knots[span + 1]) { ++span; }
    while (span > degree && (u < knots[span] || (from_left && u == knots[span]))) { --span; }

    std::array<double, 4> left{};
    std::array<double, 4> right{};
    values[0] = 1.0;
    for (int power = 1; power <= degree; ++power) {
        left[static_cast<std::size_t>(power)] =
            u - knots[static_cast<std::size_t>(span + 1 - power)];
        right[static_cast<std::size_t>(power)] =
            knots[static_cast<std::size_t>(span + power)] - u;
        double saved = 0.0;
        for (int idx = 0; idx < power; ++idx) {
            const double denominator =
                right[static_cast<std::size_t>(idx + 1)] +
                left[static_cast<std::size_t>(power - idx)];
            const double term = denominator > 0.0
                ? values[static_cast<std::size_t>(idx)] / denominator
                : 0.0;
            values[static_cast<std::size_t>(idx)] =
                saved + right[static_cast<std::size_t>(idx + 1)] * term;
            saved = left[static_cast<std::size_t>(power - idx)] * term;
        }
        values[static_cast<std::size_t>(power)] = saved;
    }
    return span - degree;
}

struct Spline {
    std::vector<double> knots;
    Points control;
    int degree = 3;

    Point evaluate(double u, int& first, bool from_left = false) const {
        std::array<double, 4> basis{};
        first = bspline_nonzero_basis(
            u, static_cast<int>(control.size()), degree, knots, basis, first, from_left
        );
        Point result;
        for (int j = 0; j <= degree; ++j) {
            result = result + control[first + j] * basis[j];
        }
        return result;
    }

    Point evaluate(double u) const {
        int first = 0;
        return evaluate(u, first);
    }

    Spline derivative() const {
        Spline result;
        result.degree = degree - 1;
        result.knots.assign(knots.begin() + 1, knots.end() - 1);
        result.control.reserve(control.size() - 1);
        for (std::size_t i = 0; i + 1 < control.size(); ++i) {
            const double width = knots[i + degree + 1] - knots[i + 1];
            result.control.push_back((control[i + 1] - control[i]) * (degree / width));
        }
        return result;
    }
};

// Connect two straight edges with unit tangents u and v.
inline Spline corner_transition(Point a, Point b, Point u, Point v, double speed) {
    // The first two derivative controls coincide, as do the last two.
    // The straight sides thus meet the cubic with zero curvature. Both
    // internal knots are simple, so curvature is continuous throughout.
    const double h = speed / 9;
    return {{0,0,0,0,1./3,2./3,1,1,1,1},
                 {a, a + u*h, a + u*(3*h), b - v*(3*h), b - v*h, b}};
}

} // namespace pathrefine
