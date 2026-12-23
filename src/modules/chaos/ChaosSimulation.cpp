#include "ChaosSimulation.hpp"
#include <algorithm>
#include <ostream>
namespace lab {
ChaosSimulation::ChaosSimulation(std::string scenario, std::string method, double dt, double delta)
    : scenario_(std::move(scenario)), method_(std::move(method)), delta_(delta) {
    if (!std::isfinite(delta) || delta <= 0)
        throw std::invalid_argument("delta must be positive and finite");
    std::unique_ptr<Integrator> integrator;
    if (method_ == "rk4")
        integrator = std::make_unique<RK4>();
    else if (method_ == "euler")
        integrator = std::make_unique<Euler>();
    else
        throw std::invalid_argument("Unknown method: " + method_);
    std::shared_ptr<const DynamicalSystem> model;
    std::vector<State> initial;
    if (scenario_ == "simple") {
        model = simple_;
        initial = {{.1, 0}};
    } else if (scenario_ == "double") {
        model = double_;
        initial = {{2.1, 1.4, 0, 0}, {2.1 + delta, 1.4, 0, 0}};
    } else if (scenario_ == "lorenz") {
        model = lorenz_;
        initial = {{1, 1, 1}};
    } else
        throw std::invalid_argument("Unknown scenario: " + scenario_);
    evolution_ = std::make_unique<OdeExperiment>(std::move(model), std::move(integrator),
                                                 std::move(initial), dt);
    reset();
}
void ChaosSimulation::reset() {
    evolution_->reset();
    energy0_ = energy();
    energyB0_ = secondState().empty() ? 0 : energy(true);
}
void ChaosSimulation::step() {
    evolution_->step();
}
double ChaosSimulation::energy(bool second) const {
    if (second && scenario_ != "double")
        throw std::invalid_argument("Only double pendulum has a second trajectory");
    const auto &y = second ? secondState() : state();
    if (scenario_ == "simple")
        return simple_->energy(y);
    if (scenario_ == "double")
        return double_->energy(y);
    return 0;
}
double ChaosSimulation::energyError(bool second) const {
    if (scenario_ == "lorenz")
        return 0;
    double e0 = second ? energyB0_ : energy0_,
           scale = scenario_ == "double" ? double_->energyScale() : 9.81;
    return std::abs(energy(second) - e0) / std::max(std::abs(e0), scale);
}
std::array<Point, 2> ChaosSimulation::bobs(bool second) const {
    if (scenario_ != "double")
        throw std::invalid_argument("Paired bob positions require a double pendulum");
    return double_->bobs(second ? secondState() : state());
}
Point ChaosSimulation::endpoint(bool second) const {
    if (scenario_ == "simple")
        return simple_->bob(state());
    if (scenario_ == "double")
        return bobs(second)[1];
    return {state()[0], state()[2]};
}
double ChaosSimulation::separation() const {
    if (secondState().empty())
        return 0;
    auto a = endpoint(), b = endpoint(true);
    return std::hypot(a.x - b.x, a.y - b.y);
}
std::string ChaosSimulation::csvHeader() const {
    if (scenario_ == "simple")
        return "time,theta,omega,energy";
    if (scenario_ == "double")
        return "time,theta1,theta2,omega1,omega2,theta1_b,theta2_b,omega1_b,omega2_b,energy_a,"
               "energy_b,separation";
    return "time,x,y,z";
}
void ChaosSimulation::csvRow(std::ostream &out) const {
    out << time();
    for (double v : state())
        out << ',' << v;
    for (double v : secondState())
        out << ',' << v;
    if (scenario_ != "lorenz")
        out << ',' << energy();
    if (!secondState().empty())
        out << ',' << energy(true) << ',' << separation();
    out << '\n';
}
} // namespace lab
