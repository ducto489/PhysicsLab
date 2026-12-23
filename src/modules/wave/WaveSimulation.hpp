#pragma once
#include "core/wave/WaveExperiment.hpp"
#include <string>
namespace lab {
class WaveSimulation : public WaveExperiment {
    std::string scenario_;

  public:
    explicit WaveSimulation(std::string scenario = "slits", double dt = .025, size_t points = 128);
    const std::string &scenario() const {
        return scenario_;
    }
};
} // namespace lab
