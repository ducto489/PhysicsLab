#pragma once
#include "Wave.hpp"
#include "core/experiment/Experiment.hpp"
#include <algorithm>
namespace lab {
struct WaveProblem {
    Grid2D grid;
    std::vector<double> displacement, velocity;
    std::vector<unsigned char> mask;
    std::unique_ptr<WaveSource> source;
    double speed = 1;
};
// Sources are deterministic, stateless functions of time. They must not resize
// buffers or change boundary/masked nodes; the scheme validates that contract.
class WaveExperiment : public Experiment {
    WaveProblem problem_;
    std::unique_ptr<WaveSolver> solver_;
    SimulationClock clock_;

  public:
    WaveExperiment(WaveProblem problem, double dt) : problem_(std::move(problem)), clock_(dt) {
        if (!problem_.source)
            throw std::invalid_argument("Wave experiment requires a source");
        reset();
    }
    void reset() override {
        auto next =
            std::make_unique<WaveSolver>(problem_.grid, problem_.speed, dt(), problem_.displacement,
                                         problem_.velocity, problem_.mask, *problem_.source);
        solver_ = std::move(next);
        clock_.reset();
    }
    void step() override {
        double target = clock_.next();
        solver_->step(problem_.grid, problem_.mask, *problem_.source, target);
        clock_.commit(target);
    }
    double time() const override {
        return clock_.time();
    }
    double dt() const override {
        return clock_.dt();
    }
    const Grid2D &grid() const {
        return problem_.grid;
    }
    const std::vector<unsigned char> &mask() const {
        return problem_.mask;
    }
    const std::vector<double> &values() const {
        return solver_->values();
    }
    double cfl() const {
        return problem_.speed * dt() / grid().spacing();
    }
    double maxAmplitude() const {
        double result = 0;
        for (double v : values())
            result = std::max(result, std::abs(v));
        return result;
    }
};
} // namespace lab
