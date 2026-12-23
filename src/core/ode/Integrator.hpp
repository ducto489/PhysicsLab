#pragma once
#include "DynamicalSystem.hpp"
namespace lab {
// Each instance owns reusable scratch and is used sequentially on one thread.
class Integrator {
  public:
    virtual ~Integrator() = default;
    virtual void step(const DynamicalSystem &, double t, double dt, State &) = 0;
};
class Euler final : public Integrator {
    State k, next;

  public:
    void step(const DynamicalSystem &, double, double, State &) override;
};
class RK4 final : public Integrator {
    State k1, k2, k3, k4, tmp, next;

  public:
    void step(const DynamicalSystem &, double, double, State &) override;
};
} // namespace lab
