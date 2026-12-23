#pragma once
#include "Models.hpp"
#include "core/ode/OdeExperiment.hpp"
#include <iosfwd>
#include <memory>
#include <string>
namespace lab {
class ChaosSimulation : public Experiment {
    std::string scenario_, method_;
    std::shared_ptr<const SimplePendulum> simple_ = std::make_shared<SimplePendulum>();
    std::shared_ptr<const DoublePendulum> double_ = std::make_shared<DoublePendulum>();
    std::shared_ptr<const LorenzSystem> lorenz_ = std::make_shared<LorenzSystem>();
    std::unique_ptr<OdeExperiment> evolution_;
    double delta_, energy0_ = 0, energyB0_ = 0;

  public:
    explicit ChaosSimulation(std::string scenario = "double", std::string method = "rk4",
                             double dt = .005, double delta = .001);
    ChaosSimulation(const ChaosSimulation &) = delete;
    ChaosSimulation &operator=(const ChaosSimulation &) = delete;
    void reset() override;
    void step() override;
    const State &state() const {
        return evolution_->state();
    }
    const State &secondState() const {
        static const State empty;
        return evolution_->trajectories() > 1 ? evolution_->state(1) : empty;
    }
    const std::string &scenario() const {
        return scenario_;
    }
    const std::string &method() const {
        return method_;
    }
    double time() const override {
        return evolution_->time();
    }
    double dt() const override {
        return evolution_->dt();
    }
    double delta() const {
        return delta_;
    }
    // A second trajectory exists only for the double-pendulum scenario.
    double energy(bool second = false) const;
    double energyError(bool second = false) const;
    double separation() const;
    Point endpoint(bool second = false) const;
    // Paired bob positions are defined only for the double-pendulum scenario.
    std::array<Point, 2> bobs(bool second = false) const;
    std::string csvHeader() const;
    void csvRow(std::ostream &) const;
};
} // namespace lab
