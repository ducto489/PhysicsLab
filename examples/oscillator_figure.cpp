#include "core/ode/OdeExperiment.hpp"
#include "graphics/FigureRunner.hpp"
#include <deque>
using namespace lab;
class DampedOscillator final : public DynamicalSystem {
  public:
    size_t dimension() const noexcept override {
        return 2;
    }
    void derivative(double, const State &y, State &out) const override {
        out[0] = y[1];
        out[1] = -4 * y[0] - .2 * y[1];
    }
};
class OscillatorView {
    Figure figure_;
    struct Sample {
        double time, x;
    };
    std::deque<Sample> history_;

  public:
    void reset() {
        history_.clear();
    }
    void sample(const OdeExperiment &e) {
        history_.push_back({e.time(), e.state()[0]});
        if (history_.size() > 2001)
            history_.pop_front();
    }
    void draw(sf::RenderTarget &target, const OdeExperiment &e) {
        target.clear(sf::Color::White);
        figure_.center(target, "Damped harmonic oscillator with linear drag", 640, 24, 25);
        std::ostringstream title;
        title << std::fixed << std::setprecision(3) << "RK4   |   dt = " << e.dt()
              << " s   |   t = " << e.time() << " s";
        figure_.annotation(target, title.str(), "RK4   |   dt = 0.005 s   |   t = 000.000 s", 640,
                           68, 17);
        figure_.axes(target, {{150, 155}, {980, 420}}, 0, 10, -1.1, 1.1, "Time (s)",
                     "Displacement x (m)", 10, 4);
        const double omega = std::sqrt(3.99);
        std::vector<sf::Vertex> exact, computed;
        for (int i = 0; i <= 1000; ++i) {
            double t = .01 * i;
            double x = std::exp(-.1 * t) * (std::cos(omega * t) + .1 / omega * std::sin(omega * t));
            exact.push_back({{150 + float(t / 10) * 980, 365 - float(x / 2.2) * 420},
                             sf::Color(170, 170, 170)});
        }
        for (const auto &p : history_)
            computed.push_back({{150 + float(p.time / 10) * 980, 365 - float(p.x / 2.2) * 420},
                                sf::Color(31, 119, 180)});
        target.draw(exact.data(), exact.size(), sf::PrimitiveType::LineStrip);
        if (computed.size() > 1)
            target.draw(computed.data(), computed.size(), sf::PrimitiveType::LineStrip);
        figure_.text(target, "Gray: analytic solution     Blue: C++ RK4 trajectory", 150, 635, 18);
        figure_.text(target, "x'' + 0.2 x' + 4 x = 0;   x(0) = 1 m, v(0) = 0 m/s", 150, 669, 17);
    }
};
int main(int argc, char **argv) try {
    auto options = figureOptions(argc, argv, "oscillator", "rk4", .005);
    if (options.method != "rk4")
        throw std::invalid_argument("This example uses RK4");
    OdeExperiment experiment(std::make_shared<DampedOscillator>(), std::make_unique<RK4>(),
                             {{1, 0}}, options.dt);
    OscillatorView view;
    return runFigure(experiment, view, options);
} catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
}
