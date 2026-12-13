#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace pathrefine {

struct Point {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

using Points = std::vector<Point>;
using CornerIndices = std::vector<std::size_t>;

inline bool same_point(const Point& a, const Point& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

inline bool finite_point(const Point& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

inline Point operator+(const Point& a, const Point& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Point operator-(const Point& a, const Point& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Point operator*(const Point& a, double s) {
    return {a.x * s, a.y * s, a.z * s};
}

inline Point operator/(const Point& a, double s) {
    return {a.x / s, a.y / s, a.z / s};
}

inline double dot(const Point& a, const Point& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Point cross(const Point& a, const Point& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

inline double norm_sq(const Point& a) {
    return dot(a, a);
}

inline double distance_sq(const Point& a, const Point& b) {
    return norm_sq(a - b);
}

inline double norm(const Point& a) {
    return std::sqrt(norm_sq(a));
}

inline double direction_angle(Point a, Point b) {
    // Normalization avoids overflowing products. atan2 resolves small turns.
    const double na = std::hypot(a.x, a.y, a.z), nb = std::hypot(b.x, b.y, b.z);
    if (na == 0.0 || nb == 0.0) { return 0.0; }
    a = a / na;
    b = b / nb;
    const Point perpendicular = cross(a, b);
    return std::atan2(std::hypot(perpendicular.x, perpendicular.y, perpendicular.z), dot(a, b));
}

inline double clamp(double value, double low, double high) {
    return std::max(low, std::min(high, value));
}

}  // namespace pathrefine
