#pragma once
#include <cmath>
namespace lab {
struct Vec2 {
    double x = 0, y = 0;
    Vec2 operator+(Vec2 b) const {
        return {x + b.x, y + b.y};
    }
    Vec2 operator-(Vec2 b) const {
        return {x - b.x, y - b.y};
    }
    Vec2 operator*(double s) const {
        return {x * s, y * s};
    }
    Vec2 operator/(double s) const {
        return {x / s, y / s};
    }
    Vec2 &operator+=(Vec2 b) {
        x += b.x;
        y += b.y;
        return *this;
    }
    double squaredNorm() const {
        return x * x + y * y;
    }
    double norm() const {
        return std::hypot(x, y);
    }
};
inline double cross(Vec2 a, Vec2 b) {
    return a.x * b.y - a.y * b.x;
}
} // namespace lab
