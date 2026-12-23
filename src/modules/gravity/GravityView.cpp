#include "GravityView.hpp"
#include "GravitySimulation.hpp"
#include "app/FigureRunner.hpp"
#include "graphics/Figure.hpp"
#include <deque>
namespace lab {
class GravityView {
    Figure figure_;
    std::vector<std::deque<Vec2>> trails_;
    std::vector<sf::Vertex> vertices_;

  public:
    void reset() {
        trails_.clear();
    }
    void sample(const GravitySimulation &s) {
        trails_.resize(s.bodies().size());
        for (size_t i = 0; i < trails_.size(); ++i) {
            trails_[i].push_back(s.bodies()[i].position());
            if (trails_[i].size() > 6000)
                trails_[i].pop_front();
        }
    }
    void draw(sf::RenderTarget &target, const GravitySimulation &s) {
        target.clear(sf::Color::White);
        figure_.center(target,
                       s.scenario() == "binary" ? "Two-body circular orbit"
                       : s.scenario() == "ring" ? "Low-mass bodies orbiting a central mass"
                                                : "Solar-like three-body system (not an ephemeris)",
                       640, 20, 26);
        auto num = [](double n) {
            std::ostringstream o;
            o << std::setprecision(5) << n;
            return o.str();
        };
        figure_.annotation(target,
                           s.method() + "   |   G = 1   |   dt = " + num(s.dt()) +
                               "   |   t = " + num(s.time()),
                           "verlet   |   G = 1   |   dt = 0.005   |   t = 000.000", 640, 61, 17);
        figure_.axes(target, {{388, 128}, {504, 504}}, -2.1, 2.1, -2.1, 2.1, "x (scaled length)",
                     "y (scaled length)", 4, 4);
        const sf::Color colors[] = {sf::Color(31, 119, 180), sf::Color(255, 127, 14),
                                    sf::Color(44, 160, 44)};
        for (size_t i = 0; i < s.bodies().size(); ++i) {
            auto color = colors[i % 3];
            vertices_.clear();
            for (auto p : trails_[i])
                vertices_.push_back({{640 + float(p.x) * 120, 380 - float(p.y) * 120}, color});
            if (vertices_.size() > 1)
                target.draw(vertices_.data(), vertices_.size(), sf::PrimitiveType::LineStrip);
            auto p = s.bodies()[i].position();
            sf::CircleShape dot(6);
            dot.setOrigin({6, 6});
            dot.setPosition({640 + float(p.x) * 120, 380 - float(p.y) * 120});
            dot.setFillColor(color);
            target.draw(dot);
        }
        figure_.text(target, "|E - E0| / |E0| = " + num(s.energyError()), 960, 202, 16);
        figure_.text(target, "|P| = " + num(s.momentum().norm()), 960, 242, 16);
        figure_.text(target, "Lz = " + num(s.angularMomentum()), 960, 282, 16);
    }
};
int runGravityFigure(int argc, char **argv) {
    auto o = figureOptions(argc, argv, "binary", "verlet", .005, 10);
    GravitySimulation sim(o.scenario, o.method, o.dt, o.points);
    GravityView view;
    auto toggle = [&] {
        o.method = o.method == "verlet" ? "euler" : "verlet";
        sim = GravitySimulation(o.scenario, o.method, o.dt, o.points);
    };
    return runFigure(sim, view, o, toggle);
}
} // namespace lab
