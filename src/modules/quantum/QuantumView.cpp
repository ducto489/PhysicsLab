#include "QuantumView.hpp"
#include "QuantumSimulation.hpp"
#include "app/FigureRunner.hpp"
#include "graphics/Figure.hpp"
namespace lab {
class QuantumView {
    Figure figure_;
    std::vector<sf::Vertex> vertices_;

  public:
    void reset() {}
    void sample(const QuantumSimulation &) {}
    void draw(sf::RenderTarget &target, const QuantumSimulation &s) {
        target.clear(sf::Color::White);
        auto num = [](double x) {
            std::ostringstream o;
            o << std::setprecision(5) << x;
            return o.str();
        };
        figure_.center(target,
                       s.scenario() == "barrier" ? "Wave packet scattering by a finite barrier"
                       : s.scenario() == "box"   ? "Stationary state in a one-dimensional box"
                                                 : "Free Gaussian wave packet",
                       640, 20, 26);
        figure_.annotation(target,
                           "Crank-Nicolson   |   hbar = m = 1   |   t = " + num(s.time()) +
                               "   |   dt = " + num(s.dt()),
                           "Crank-Nicolson   |   hbar = m = 1   |   t = 000.000   |   dt = 0.002",
                           640, 63, 17);
        figure_.axes(target, {{140, 125}, {1000, 290}}, -60, 60, 0, .25, "x", "Probability density",
                     8, 5);
        vertices_.clear();
        for (size_t i = 0; i < s.wave().values().size(); ++i)
            vertices_.push_back(
                {{140 + float((s.wave().x(i) + 60) / 120) * 1000,
                  415 - float(std::min(.25, std::norm(s.wave().values()[i])) / .25) * 290},
                 sf::Color(31, 119, 180)});
        target.draw(vertices_.data(), vertices_.size(), sf::PrimitiveType::LineStrip);
        figure_.axes(target, {{140, 520}, {1000, 95}}, -60, 60, 0, 2, "x", "Potential V(x)", 8, 2);
        vertices_.clear();
        for (size_t i = 0; i < s.wave().values().size(); ++i)
            vertices_.push_back({{140 + float((s.wave().x(i) + 60) / 120) * 1000,
                                  615 - float(s.potential().value(s.wave().x(i)) / 2) * 95},
                                 sf::Color(255, 127, 14)});
        target.draw(vertices_.data(), vertices_.size(), sf::PrimitiveType::LineStrip);
        auto p = s.probabilities();
        figure_.annotation(
            target,
            "Norm = " + num(s.wave().norm()) + "    P(x < -1) = " + num(p.reflected) +
                "    P(|x| <= 1) = " + num(p.barrier) + "    P(x > 1) = " + num(p.transmitted),
            "Norm = 1.00000    P(x < -1) = 0.00000    P(|x| <= 1) = 0.00000    P(x > 1) = 0.00000",
            640, 677, 16);
    }
};
int runQuantumFigure(int argc, char **argv) {
    auto o = figureOptions(argc, argv, "barrier", "cn", .002, 1024);
    if (o.method != "cn")
        throw std::invalid_argument("Quantum method is cn");
    QuantumSimulation sim(o.scenario, o.dt, o.points);
    QuantumView view;
    return runFigure(sim, view, o);
}
} // namespace lab
