#include "NewtonCradle.hpp"
#include "core/math/Vec2.hpp"
#include <algorithm>
#include <array>

namespace lab {
namespace {
constexpr double gravity = 9.81;
constexpr double diameter = 2 * NewtonCradle::radius;
constexpr double length = NewtonCradle::length;
constexpr double mass = NewtonCradle::mass;

struct Bob {
    Vec2 center;
    Vec2 tangent;
};

Bob bob(std::size_t i, double angle) {
    const double s = std::sin(angle), c = std::cos(angle);
    return {{i * diameter + length * s, -length * c}, {c, s}};
}

double dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.y * b.y;
}
} // namespace

State NewtonCradle::release(std::size_t lifted) const {
    if (lifted > count)
        throw std::invalid_argument("Too many balls");
    State initial(dimension(), 0);
    std::fill_n(initial.begin(), lifted, -0.30);
    return initial;
}

void NewtonCradle::derivative(double, const State &y, State &out) const {
    if (y.size() != dimension() || out.size() != dimension())
        throw std::invalid_argument("Invalid cradle state size");
    std::array<Bob, count> balls;
    for (std::size_t i = 0; i < count; ++i) {
        balls[i] = bob(i, y[i]);
        out[i] = y[count + i];
        out[count + i] = -gravity * balls[i].tangent.y / length;
    }
    // Project each contact force onto the two pendulums' local tangents.
    for (std::size_t i = 1; i < count; ++i) {
        const Vec2 delta = balls[i].center - balls[i - 1].center;
        const double distance = delta.norm();
        if (distance >= diameter)
            continue;
        if (distance == 0)
            throw std::domain_error("Undefined contact normal");
        const double overlap = diameter - distance;
        const double force = stiffness * overlap * std::sqrt(overlap);
        const Vec2 normal = delta / distance;
        out[count + i - 1] -= force * dot(normal, balls[i - 1].tangent) / (mass * length);
        out[count + i] += force * dot(normal, balls[i].tangent) / (mass * length);
    }
}

double NewtonCradle::energy(const State &y) const {
    if (y.size() != dimension())
        throw std::invalid_argument("Invalid cradle state size");
    double total = 0;
    Vec2 previous;
    for (std::size_t i = 0; i < count; ++i) {
        const auto center = bob(i, y[i]).center;
        const double speed = length * y[count + i];
        total += mass * (0.5 * speed * speed + gravity * (length + center.y));
        if (i > 0) {
            const double overlap = std::max(0.0, diameter - (center - previous).norm());
            total += 0.4 * stiffness * std::pow(overlap, 2.5);
        }
        previous = center;
    }
    return total;
}
} // namespace lab
