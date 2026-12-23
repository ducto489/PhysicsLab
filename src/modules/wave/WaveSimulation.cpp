#include "WaveSimulation.hpp"
#include <algorithm>
namespace lab {
static WaveProblem preset(const std::string &scenario, size_t n) {
    if (scenario != "pulse" && scenario != "two" && scenario != "slits" && scenario != "standing" &&
        scenario != "travel" && scenario != "rest")
        throw std::invalid_argument("Unknown wave scenario: " + scenario);
    WaveProblem problem{Grid2D(n), {}, {}, {}, nullptr, 1};

    problem.mask.assign(n * n, 0);
    std::vector<double> u(n * n, 0), v(n * n, 0);
    double pi = std::acos(-1.0);
    if (scenario == "slits")
        for (size_t j = 0; j < n; ++j) {
            double y = problem.grid.coordinate(j);
            bool slit = (y >= 3.4 && y <= 4.1) || (y >= 5.9 && y <= 6.6);
            if (!slit)
                problem.mask[problem.grid.index(n / 2, j)] = 1;
        }
    if (scenario == "two") {
        size_t x = static_cast<size_t>(std::round(3 / problem.grid.spacing())),
               y = static_cast<size_t>(std::round(4 / problem.grid.spacing()));
        problem.source = std::make_unique<HarmonicSource>(
            std::vector<size_t>{problem.grid.index(x, y), problem.grid.index(x, n - 1 - y)});
    } else if (scenario == "slits") {
        std::vector<size_t> nodes;
        size_t x = static_cast<size_t>(std::round(1.5 / problem.grid.spacing()));
        for (size_t j = 1; j + 1 < n; ++j)
            nodes.push_back(problem.grid.index(x, j));
        problem.source = std::make_unique<HarmonicSource>(std::move(nodes));
    } else
        problem.source = std::make_unique<NoSource>();
    for (size_t j = 1; j + 1 < n; ++j)
        for (size_t i = 1; i + 1 < n; ++i) {
            double x = problem.grid.coordinate(i), y = problem.grid.coordinate(j);
            size_t k = problem.grid.index(i, j);
            if (scenario == "pulse")
                u[k] = std::exp(-((x - 5) * (x - 5) + (y - 5) * (y - 5)) / (2 * .35 * .35));
            if (scenario == "standing")
                u[k] = std::sin(pi * x / 10) * std::sin(pi * y / 10);
            if (scenario == "travel") {
                u[k] = std::exp(-(x - 2) * (x - 2) / (2 * .35 * .35)) * std::sin(pi * y / 10);
                v[k] = (x - 2) / (.35 * .35) * u[k];
            }
        }
    problem.displacement = std::move(u);
    problem.velocity = std::move(v);
    return problem;
}
WaveSimulation::WaveSimulation(std::string scenario, double dt, size_t n)
    : WaveExperiment(preset(scenario, n), dt), scenario_(std::move(scenario)) {}
} // namespace lab
