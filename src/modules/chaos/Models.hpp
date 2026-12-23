#pragma once
#include "core/ode/DynamicalSystem.hpp"
#include <array>
namespace lab {
struct Point {
    double x, y;
};
class SimplePendulum final : public DynamicalSystem {
    double m_, l_, g_;

  public:
    explicit SimplePendulum(double m = 1, double l = 1, double g = 9.81);
    size_t dimension() const noexcept override {
        return 2;
    }
    void derivative(double, const State &, State &) const override;
    double energy(const State &) const;
    Point bob(const State &) const;
};
class DoublePendulum final : public DynamicalSystem {
    double m1_, m2_, l1_, l2_, g_;

  public:
    explicit DoublePendulum(double m1 = 1, double m2 = 1, double l1 = 1, double l2 = 1,
                            double g = 9.81);
    size_t dimension() const noexcept override {
        return 4;
    }
    void derivative(double, const State &, State &) const override;
    double energy(const State &) const;
    double energyScale() const;
    std::array<Point, 2> bobs(const State &) const;
};
class LorenzSystem final : public DynamicalSystem {
    double sigma_, rho_, beta_;

  public:
    explicit LorenzSystem(double sigma = 10, double rho = 28, double beta = 8.0 / 3.0);
    size_t dimension() const noexcept override {
        return 3;
    }
    void derivative(double, const State &, State &) const override;
};
} // namespace lab
