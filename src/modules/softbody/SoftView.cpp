#include "SoftView.hpp"
#include "SoftSimulation.hpp"
#include "app/FigureRunner.hpp"
#include "graphics/Figure.hpp"
#include <algorithm>
#include <deque>
namespace lab {
class SoftView {
    struct Sample {
        double time, value;
    };
    Figure figure_;
    std::vector<sf::Vertex> vertices_;
    std::deque<Sample> history_;
    float scale_ = 90, originX_ = 430;
    sf::Vector2f screen(Vec2 p) const {
        return {originX_ + float(p.x) * scale_, 600 - float(p.y) * scale_};
    }
    static double diagnostic(const SoftSimulation &s) {
        if (s.scenario() != "spring")
            return s.body().maxStrain();
        const auto &spring = s.body().springs()[0];
        const auto &p = s.body().particles();
        return (p[spring.b].position() - p[spring.a].position()).norm() - spring.restLength;
    }

  public:
    void reset() {
        history_.clear();
    }
    void sample(const SoftSimulation &s) {
        if (history_.empty() || s.time() - history_.back().time >= .0199) {
            history_.push_back({s.time(), diagnostic(s)});
            if (history_.size() > 1001)
                history_.pop_front();
        }
    }
    void draw(sf::RenderTarget &target, const SoftSimulation &s) {
        auto num = [](double x) {
            std::ostringstream o;
            o << std::setprecision(5) << x;
            return o.str();
        };
        target.clear(sf::Color::White);
        figure_.center(target,
                       s.scenario() == "spring" ? "Oscillation of a mass on a spring"
                       : s.scenario() == "rope" ? "Mass-spring rope under gravity and wind"
                                                : "Pinned mass-spring sheet under gravity and wind",
                       640, 20, 26);
        figure_.annotation(
            target,
            "Semi-implicit Euler   |   dt = " + num(s.dt()) + " s   |   substep = " +
                num(s.dt() / s.substeps()) + " s   |   t = " + num(s.time()) + " s",
            "Semi-implicit Euler   |   dt = 0.005 s   |   substep = 0.001 s   |   t = 000.000 s",
            640, 63, 17);
        figure_.center(target,
                       "k = " + num(s.stiffness()) + " N/m   |   drag rate = " + num(s.damping()) +
                           " /s   |   wind scale = " + num(s.wind()) + " m/s^2",
                       640, 94, 16);
        const bool rope = s.scenario() == "rope";
        scale_ = rope ? 75.f : 90.f;
        originX_ = rope ? 400.f : 430.f;
        if (rope)
            figure_.axes(target, {{100, 150}, {600, 450}}, -4, 4, 0, 6, "x (m)", "y (m)", 4, 6);
        else
            figure_.axes(target, {{160, 150}, {540, 450}}, -3, 3, 0, 5, "x (m)", "y (m)", 6, 5);
        if (s.scenario() != "spring") {
            sf::CircleShape circle(float(s.circle().radius()) * scale_, 96);
            circle.setOrigin(
                {float(s.circle().radius()) * scale_, float(s.circle().radius()) * scale_});
            circle.setPosition(screen(s.circle().center()));
            circle.setFillColor(sf::Color(240, 240, 240));
            circle.setOutlineColor(sf::Color(90, 90, 90));
            circle.setOutlineThickness(1);
            target.draw(circle);
            figure_.line(target, screen({rope ? -4. : -3., s.floor().height()}),
                         screen({rope ? 4. : 3., s.floor().height()}));
        }
        vertices_.clear();
        const auto &p = s.body().particles();
        for (const auto &spring : s.body().springs()) {
            if (spring.kind == SpringKind::Bend)
                continue;
            auto color = spring.kind == SpringKind::Structural ? sf::Color(31, 119, 180)
                                                               : sf::Color(190, 205, 220);
            vertices_.push_back({screen(p[spring.a].position()), color});
            vertices_.push_back({screen(p[spring.b].position()), color});
        }
        target.draw(vertices_.data(), vertices_.size(), sf::PrimitiveType::Lines);
        for (const auto &particle : p)
            if (particle.pinned() || s.scenario() != "cloth") {
                float radius = particle.pinned() ? 4 : 3;
                sf::CircleShape dot(radius);
                dot.setOrigin({radius, radius});
                dot.setPosition(screen(particle.position()));
                dot.setFillColor(particle.pinned() ? sf::Color(20, 20, 20)
                                                   : sf::Color(31, 119, 180));
                target.draw(dot);
            }
        figure_.text(target, "Particles: " + std::to_string(p.size()), 830, 170, 18);
        figure_.text(target, "Springs: " + std::to_string(s.body().springs().size()), 830, 207, 18);
        figure_.text(target, "Mechanical energy = " + num(s.energy()) + " J", 830, 259, 17);
        figure_.text(target, "Max |strain| = " + num(s.body().maxStrain()), 830, 299, 17);
        if (s.scenario() != "spring")
            figure_.text(target, "Wind, drag and contact exchange energy", 830, 342, 15);
        constexpr float left = 850, right = 1190, top = 450, bottom = 600;
        double start = history_.empty() ? 0 : history_.front().time,
               end = std::max(20.0, std::ceil(s.time() / 10) * 10),
               low = s.scenario() == "spring" ? -.25 : 0,
               high = s.scenario() == "spring" ? .25 : 2.5;
        figure_.axes(target, {{left, top}, {right - left, bottom - top}}, start, end, low, high,
                     "Time (s)", s.scenario() == "spring" ? "Extension (m)" : "Max |strain|", 4, 2);
        vertices_.clear();
        for (auto h : history_)
            vertices_.push_back(
                {{left + float((h.time - start) / (end - start)) * (right - left),
                  bottom -
                      float(std::clamp((h.value - low) / (high - low), 0.0, 1.0)) * (bottom - top)},
                 sf::Color(31, 119, 180)});
        if (vertices_.size() > 1)
            target.draw(vertices_.data(), vertices_.size(), sf::PrimitiveType::LineStrip);
        figure_.center(target,
                       s.scenario() == "spring"
                           ? "Fixed anchor in black; elastic spring with a point mass"
                           : "Black nodes are pinned; fixed floor and circle; no self-contact",
                       640, 679, 16);
    }
};
int runSoftFigure(int argc, char **argv) {
    auto o = figureOptions(argc, argv, "cloth", "semi", .005, 16);
    if (o.method != "semi")
        throw std::invalid_argument("Soft-body method is semi");
    SoftSimulation sim(o.scenario, o.dt, o.points, o.substeps, o.stiffness, o.damping, o.wind);
    SoftView view;
    return runFigure(sim, view, o);
}
} // namespace lab
