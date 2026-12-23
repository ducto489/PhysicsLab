#pragma once
#include "core/softbody/SpringExperiment.hpp"
#include <optional>
#include <string>
namespace lab {
class SoftSimulation : public SpringExperiment {
    std::string scenario_;
    double stiffness_, damping_, wind_;

  public:
    explicit SoftSimulation(std::string scenario = "cloth", double dt = .005, size_t points = 16,
                            int substeps = 5, std::optional<double> stiffness = {},
                            std::optional<double> damping = {}, std::optional<double> wind = {});
    const std::string &scenario() const {
        return scenario_;
    }
    double stiffness() const {
        return stiffness_;
    }
    double damping() const {
        return damping_;
    }
    double wind() const {
        return wind_;
    }
    const FloorCollider &floor() const;
    const CircleCollider &circle() const;
};
} // namespace lab
