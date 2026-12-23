#include "QuantumSimulation.hpp"
namespace lab {
static WaveFunction initialWave(const std::string &scenario, size_t points) {
    WaveFunction wave(points);
    if (scenario == "box")
        wave.sineMode();
    else if (scenario == "free" || scenario == "barrier")
        wave.gaussian();
    else
        throw std::invalid_argument("Unknown quantum scenario: " + scenario);
    return wave;
}
static std::unique_ptr<Potential> potential(const std::string &scenario) {
    if (scenario == "barrier")
        return std::make_unique<BarrierPotential>();
    return std::make_unique<FreePotential>();
}
QuantumSimulation::QuantumSimulation(std::string scenario, double dt, size_t n)
    : QuantumExperiment(initialWave(scenario, n), lab::potential(scenario), dt),
      scenario_(std::move(scenario)) {}
} // namespace lab
