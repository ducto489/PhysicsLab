#pragma once

#include "core/ode/DynamicalSystem.hpp"
#include <cstddef>

namespace lab {
// State = five angles measured from the downward vertical, then five angular speeds.
class NewtonCradle final : public DynamicalSystem {
  public:
    static constexpr std::size_t count = 5;
    static constexpr double length = 0.50; // m
    static constexpr double radius = 0.025; // m
    static constexpr double mass = 0.20; // kg
    static constexpr double stiffness = 1e9; // N / m^(3/2)

    std::size_t dimension() const noexcept override { return 2 * count; }
    State release(std::size_t lifted) const;
    void derivative(double t, const State &y, State &out) const override;
    double energy(const State &y) const;
};
} // namespace lab
