#pragma once
#include "Integrator.hpp"
#include "core/experiment/Experiment.hpp"
#include <memory>
#include <utility>
namespace lab {
// Own a solver and share an immutable equation; multiple trajectories step atomically.
class OdeExperiment : public Experiment {
    std::shared_ptr<const DynamicalSystem> model_;
    std::unique_ptr<Integrator> solver_;
    std::vector<State> initial_, states_, next_;
    SimulationClock clock_;

  public:
    OdeExperiment(std::shared_ptr<const DynamicalSystem> model, std::unique_ptr<Integrator> solver,
                  std::vector<State> initial, double dt)
        : model_(std::move(model)), solver_(std::move(solver)), initial_(std::move(initial)),
          clock_(dt) {
        if (!model_ || !solver_ || initial_.empty() || model_->dimension() == 0)
            throw std::invalid_argument("ODE requires a model, solver and initial trajectories");
        for (const auto &s : initial_) {
            if (s.size() != model_->dimension())
                throw std::invalid_argument("ODE initial dimension mismatch");
            finite(s);
        }
        reset();
    }
    void step() override {
        double target = clock_.next();
        next_ = states_;
        for (auto &state : next_)
            solver_->step(*model_, time(), dt(), state);
        states_.swap(next_);
        clock_.commit(target);
    }
    void reset() override {
        states_ = initial_;
        clock_.reset();
    }
    double time() const override {
        return clock_.time();
    }
    double dt() const override {
        return clock_.dt();
    }
    const State &state(std::size_t trajectory = 0) const {
        return states_.at(trajectory);
    }
    std::size_t trajectories() const {
        return states_.size();
    }
};
} // namespace lab
