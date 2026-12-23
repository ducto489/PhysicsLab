#pragma once
#include "Quantum.hpp"
#include "core/experiment/Experiment.hpp"
namespace lab {
struct RegionProbabilities {
    double left = 0, middle = 0, right = 0;
};
// Real static potentials, uniform 1D grids, homogeneous Dirichlet endpoints.
class QuantumExperiment : public Experiment {
    WaveFunction wave_, initial_;
    std::unique_ptr<Potential> potential_;
    CrankNicolsonSolver solver_;
    SimulationClock clock_;
    static const Potential &requirePotential(const std::unique_ptr<Potential> &p) {
        if (!p)
            throw std::invalid_argument("Quantum experiment requires a potential");
        return *p;
    }

  public:
    QuantumExperiment(WaveFunction initial, std::unique_ptr<Potential> potential, double dt)
        : wave_(std::move(initial)), initial_(wave_), potential_(std::move(potential)),
          solver_(wave_, requirePotential(potential_), dt), clock_(dt) {
        if (!std::isfinite(wave_.norm()) || wave_.norm() <= 0)
            throw std::invalid_argument("Initial wave must have positive finite norm");
    }
    void step() override {
        double target = clock_.next();
        solver_.step(wave_);
        clock_.commit(target);
    }
    void reset() override {
        wave_ = initial_;
        clock_.reset();
    }
    double time() const override {
        return clock_.time();
    }
    double dt() const override {
        return clock_.dt();
    }
    const WaveFunction &wave() const {
        return wave_;
    }
    const Potential &potential() const {
        return *potential_;
    }
    RegionProbabilities regionProbabilities(double left, double right) const {
        if (!std::isfinite(left) || !std::isfinite(right) || left > right)
            throw std::invalid_argument("Invalid diagnostic region");
        RegionProbabilities p;
        for (size_t i = 0; i < wave_.values().size(); ++i) {
            double value = std::norm(wave_.values()[i]) * wave_.dx();
            if (wave_.x(i) < left)
                p.left += value;
            else if (wave_.x(i) > right)
                p.right += value;
            else
                p.middle += value;
        }
        return p;
    }
};
} // namespace lab
