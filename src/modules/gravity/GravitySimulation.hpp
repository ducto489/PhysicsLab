#pragma once
#include "core/mechanics/Mechanics.hpp"
#include <string>
namespace lab {
// Compatibility names for existing GravLab clients; algorithms live in core.
using CelestialBody = Body2D;
using GravityIntegrator = MechanicalIntegrator;
using GravityEuler = MechanicalEuler;
class GravityModel final : public ConservativeSystem {
    double g_, softening_;

  public:
    explicit GravityModel(double g = 1, double softening = 0);
    void accelerations(const std::vector<Body2D> &, std::vector<Vec2> &) const override;
    double energy(const std::vector<Body2D> &) const override;
};
class GravitySimulation : public MechanicalExperiment {
    std::string scenario_, method_;

  public:
    explicit GravitySimulation(std::string scenario = "binary", std::string method = "verlet",
                               double dt = .005, size_t count = 3);
    const std::string &scenario() const {
        return scenario_;
    }
    const std::string &method() const {
        return method_;
    }
};
} // namespace lab
