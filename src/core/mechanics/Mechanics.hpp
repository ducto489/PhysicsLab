#pragma once
#include "core/experiment/Experiment.hpp"
#include "core/math/Vec2.hpp"
#include <memory>
#include <vector>
namespace lab {
class Body2D {
    double mass_;
    Vec2 position_, velocity_;

  public:
    Body2D(double mass, Vec2 position, Vec2 velocity = {});
    double mass() const {
        return mass_;
    }
    Vec2 position() const {
        return position_;
    }
    Vec2 velocity() const {
        return velocity_;
    }
    void setState(Vec2 position, Vec2 velocity);
};
// Position-dependent, autonomous conservative mechanics. Velocity-dependent or
// driven forces should use DynamicalSystem or the spring/force family instead.
class ConservativeSystem {
  public:
    virtual ~ConservativeSystem() = default;
    virtual void accelerations(const std::vector<Body2D> &, std::vector<Vec2> &) const = 0;
    virtual double energy(const std::vector<Body2D> &) const = 0;
};
class MechanicalIntegrator {
  public:
    virtual ~MechanicalIntegrator() = default;
    virtual void step(const ConservativeSystem &, double dt, std::vector<Body2D> &) = 0;
};
class MechanicalEuler final : public MechanicalIntegrator {
    std::vector<Vec2> acceleration_;
    std::vector<Body2D> next_;

  public:
    void step(const ConservativeSystem &, double dt, std::vector<Body2D> &) override;
};
class VelocityVerlet final : public MechanicalIntegrator {
    std::vector<Vec2> acceleration_, nextAcceleration_;
    std::vector<Body2D> next_;

  public:
    void step(const ConservativeSystem &, double dt, std::vector<Body2D> &) override;
};
class MechanicalExperiment : public Experiment {
    std::unique_ptr<ConservativeSystem> model_;
    std::unique_ptr<MechanicalIntegrator> solver_;
    std::vector<Body2D> initial_, bodies_, next_;
    SimulationClock clock_;
    double initialEnergy_;

  public:
    MechanicalExperiment(std::unique_ptr<ConservativeSystem> model,
                         std::unique_ptr<MechanicalIntegrator> solver, std::vector<Body2D> initial,
                         double dt);
    void step() override;
    void reset() override;
    double time() const override {
        return clock_.time();
    }
    double dt() const override {
        return clock_.dt();
    }
    const std::vector<Body2D> &bodies() const {
        return bodies_;
    }
    double energy() const;
    double energyError() const;
    Vec2 momentum() const;
    Vec2 centerOfMass() const;
    double angularMomentum() const;
};
} // namespace lab
