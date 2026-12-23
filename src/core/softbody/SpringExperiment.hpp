#pragma once
#include "Springs.hpp"
#include "core/experiment/Experiment.hpp"
namespace lab {
struct SpringProblem {
    SoftBody body;
    std::vector<std::unique_ptr<ForceGenerator>> forces;
    std::vector<std::unique_ptr<Collider>> colliders;
    double gravityForEnergy = 0;
    // User-supplied bound for linear drag. Other custom forces require their own checks.
    double dampingRateBound = 0;
};
class SpringExperiment : public Experiment {
    SpringProblem problem_;
    SoftBody body_;
    std::vector<const Collider *> contacts_;
    SemiImplicitEuler solver_;
    SimulationClock clock_;
    int substeps_;
    double radius_;

  public:
    SpringExperiment(SpringProblem problem, double dt, int substeps = 5, double radius = .02)
        : problem_(std::move(problem)), body_(problem_.body), clock_(dt), substeps_(substeps),
          radius_(radius) {
        if (substeps < 1 || substeps > 1000 || !std::isfinite(radius) || radius < 0 ||
            !std::isfinite(problem_.gravityForEnergy) ||
            !std::isfinite(problem_.dampingRateBound) || problem_.dampingRateBound < 0)
            throw std::invalid_argument("Invalid spring experiment settings");
        double h = dt / substeps;
        if (h <= 0 || h * body_.frequencyBound() > .5 || h * problem_.dampingRateBound > .5)
            throw std::invalid_argument("Substep too large; increase substeps");
        for (const auto &f : problem_.forces)
            if (!f)
                throw std::invalid_argument("Null force generator");
        for (const auto &c : problem_.colliders) {
            if (!c)
                throw std::invalid_argument("Null collider");
            contacts_.push_back(c.get());
        }
    }
    void step() override {
        double target = clock_.next();
        solver_.step(body_, problem_.forces, contacts_, time(), dt(), substeps_, radius_);
        clock_.commit(target);
    }
    void reset() override {
        body_ = problem_.body;
        clock_.reset();
    }
    double time() const override {
        return clock_.time();
    }
    double dt() const override {
        return clock_.dt();
    }
    int substeps() const {
        return substeps_;
    }
    double radius() const {
        return radius_;
    }
    const SoftBody &body() const {
        return body_;
    }
    double energy() const {
        return body_.mechanicalEnergy(problem_.gravityForEnergy);
    }
    const std::vector<std::unique_ptr<Collider>> &colliders() const {
        return problem_.colliders;
    }
};
} // namespace lab
