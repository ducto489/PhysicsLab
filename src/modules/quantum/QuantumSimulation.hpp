#pragma once
#include "core/quantum/QuantumExperiment.hpp"
#include <string>
namespace lab {
struct Probabilities {
    double reflected = 0, barrier = 0, transmitted = 0;
};
class QuantumSimulation : public QuantumExperiment {
    std::string scenario_;

  public:
    explicit QuantumSimulation(std::string scenario = "barrier", double dt = .002,
                               size_t points = 1024);
    Probabilities probabilities() const {
        auto p = regionProbabilities(-1, 1);
        return {p.left, p.middle, p.right};
    }
    const std::string &scenario() const {
        return scenario_;
    }
};
} // namespace lab
