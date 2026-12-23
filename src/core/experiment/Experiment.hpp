#pragma once
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace lab {
// Only lifecycle is shared. Physical state and numerical schemes remain typed.
class Experiment {
  public:
    virtual ~Experiment() = default;
    virtual void step() = 0;
    virtual void reset() = 0;
    virtual double time() const = 0;
    virtual double dt() const = 0;
};

class SimulationClock {
    double dt_, time_ = 0;

  public:
    explicit SimulationClock(double dt) : dt_(dt) {
        if (!std::isfinite(dt) || dt <= 0)
            throw std::invalid_argument("dt must be positive and finite");
    }
    double time() const {
        return time_;
    }
    double dt() const {
        return dt_;
    }
    double next() const {
        double value = time_ + dt_;
        if (!std::isfinite(value) || value <= time_)
            throw std::runtime_error("Time step cannot advance finite simulation time");
        return value;
    }
    // Called only after the state update has succeeded.
    void commit(double next) {
        time_ = next;
    }
    void reset() {
        time_ = 0;
    }
};

inline void runSteps(Experiment &experiment, std::size_t count) {
    for (std::size_t i = 0; i < count; ++i)
        experiment.step();
}
// Observers retain the concrete state API; called at t=0/current time and each step.
template <class Simulation, class Observer>
void runSteps(Simulation &experiment, std::size_t count, Observer observe) {
    observe(static_cast<const Simulation &>(experiment));
    for (std::size_t i = 0; i < count; ++i) {
        experiment.step();
        observe(static_cast<const Simulation &>(experiment));
    }
}
} // namespace lab
