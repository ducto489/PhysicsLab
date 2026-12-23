#include "SoftSimulation.hpp"
#include <cmath>
namespace lab {
static void nonnegative(double value, const char *name) {
    if (!std::isfinite(value) || value < 0)
        throw std::invalid_argument(std::string(name) + " must be finite and nonnegative");
}
static SoftBody preset(const std::string &scenario, size_t n, double stiffness) {
    std::vector<Particle> p;
    std::vector<Spring> springs;
    if (scenario == "spring") {
        p.emplace_back(1, Vec2{-1, 2.5}, true);
        p.emplace_back(1, Vec2{.2, 2.5});
        springs.emplace_back(0, 1, 1, stiffness);
        return {std::move(p), std::move(springs)};
    }
    double spacing = 3.0 / (n - 1);
    const bool cloth = scenario == "cloth";
    const double top = cloth ? 4.35 : 4.5;
    size_t count = cloth ? n * n : n;
    double mass = 12.8 / count;
    for (size_t j = 0; j < (cloth ? n : 1); ++j)
        for (size_t i = 0; i < n; ++i)
            p.emplace_back(mass, Vec2{-1.5 + spacing * i, top - spacing * j},
                           j == 0 && (i == 0 || (cloth && i + 1 == n)));
    auto link = [&](size_t a, size_t b, double scale, SpringKind kind) {
        springs.emplace_back(a, b, (p[b].position() - p[a].position()).norm(), stiffness * scale,
                             kind);
    };
    for (size_t j = 0; j < (cloth ? n : 1); ++j)
        for (size_t i = 0; i < n; ++i) {
            size_t k = j * n + i;
            if (i + 1 < n)
                link(k, k + 1, 1, SpringKind::Structural);
            if (i + 2 < n)
                link(k, k + 2, .2, SpringKind::Bend);
            if (cloth) {
                if (j + 1 < n)
                    link(k, k + n, 1, SpringKind::Structural);
                if (j + 2 < n)
                    link(k, k + 2 * n, .2, SpringKind::Bend);
                if (i + 1 < n && j + 1 < n) {
                    link(k, k + n + 1, .7, SpringKind::Shear);
                    link(k + 1, k + n, .7, SpringKind::Shear);
                }
            }
        }
    return {std::move(p), std::move(springs)};
}

static SpringProblem problem(const std::string &scenario, size_t points, double k, double drag,
                             double wind) {
    if (scenario != "spring" && scenario != "rope" && scenario != "cloth")
        throw std::invalid_argument("Unknown soft-body scenario: " + scenario);
    if (points < 4 || points > 30)
        throw std::invalid_argument("Require points 4..30");
    nonnegative(k, "Stiffness");
    nonnegative(drag, "Damping");
    nonnegative(wind, "Wind");
    if (k == 0)
        throw std::invalid_argument("Stiffness must be positive");
    SpringProblem p{preset(scenario, points, k), {}, {}, scenario == "spring" ? 0 : 9.81, drag};
    p.forces.push_back(std::make_unique<GravityForce>(p.gravityForEnergy));
    p.forces.push_back(std::make_unique<DragForce>(drag));
    if (wind > 0)
        p.forces.push_back(std::make_unique<WindForce>(wind));
    if (scenario != "spring") {
        p.colliders.push_back(std::make_unique<FloorCollider>());
        p.colliders.push_back(std::make_unique<CircleCollider>());
    }
    return p;
}
SoftSimulation::SoftSimulation(std::string scenario, double dt, size_t points, int substeps,
                               std::optional<double> k, std::optional<double> damping,
                               std::optional<double> wind)
    : SpringExperiment(problem(scenario, points, k.value_or(scenario == "spring" ? 40 : 300),
                               damping.value_or(scenario == "spring" ? 0 : 1.5),
                               wind.value_or(scenario == "spring" ? 0 : 4)),
                       dt, substeps),
      scenario_(std::move(scenario)), stiffness_(k.value_or(scenario_ == "spring" ? 40 : 300)),
      damping_(damping.value_or(scenario_ == "spring" ? 0 : 1.5)),
      wind_(wind.value_or(scenario_ == "spring" ? 0 : 4)) {}
const FloorCollider &SoftSimulation::floor() const {
    if (scenario_ == "spring")
        throw std::logic_error("Isolated spring has no floor");
    return static_cast<const FloorCollider &>(*colliders().at(0));
}
const CircleCollider &SoftSimulation::circle() const {
    if (scenario_ == "spring")
        throw std::logic_error("Isolated spring has no circle");
    return static_cast<const CircleCollider &>(*colliders().at(1));
}
} // namespace lab
