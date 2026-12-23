#include "ChaosView.hpp"
#include <algorithm>
namespace lab {
// Conventional scientific-plot colors on a white figure.
static const sf::Color blue(31, 119, 180), orange(255, 127, 14), ink(30, 30, 30),
    gray(100, 100, 100);
ChaosView::ChaosView() {
    vertices_.reserve(10000);
}
void ChaosView::reset() {
    trailA_.clear();
    trailB_.clear();
    history_.clear();
}
void ChaosView::sample(const ChaosSimulation &s) {
    trailA_.push_back(s.endpoint());
    if (s.scenario() == "double")
        trailB_.push_back(s.endpoint(true));
    size_t cap = s.scenario() == "lorenz" ? 10000 : 2000;
    if (trailA_.size() > cap)
        trailA_.pop_front();
    if (trailB_.size() > cap)
        trailB_.pop_front();
    if (history_.empty() || s.time() - history_.back().time >= .045) {
        history_.push_back({s.time(), s.separation(), s.state()[0]});
        if (history_.size() > 1000)
            history_.pop_front();
    }
}
void ChaosView::trail(sf::RenderTarget &target, const std::deque<Point> &points,
                      sf::Vector2f origin, float scale, sf::Color color) {
    vertices_.clear();
    for (auto p : points)
        vertices_.push_back(
            {{origin.x + float(p.x) * scale, origin.y - float(p.y) * scale}, color});
    if (vertices_.size() > 1)
        target.draw(vertices_.data(), vertices_.size(), sf::PrimitiveType::LineStrip);
}
void ChaosView::pendulum(sf::RenderTarget &target, const ChaosSimulation &s, bool second,
                         sf::Vector2f pivot, sf::Color color, bool trails) {
    constexpr float scale = 70;
    if (trails)
        trail(target, second ? trailB_ : trailA_, pivot, scale,
              sf::Color(color.r, color.g, color.b, 105));
    std::array<Point, 2> points{};
    size_t n = 1;
    if (s.scenario() == "double") {
        points = s.bobs(second);
        n = 2;
    } else
        points[0] = s.endpoint();
    auto last = pivot;
    for (size_t i = 0; i < n; ++i) {
        sf::Vector2f p{pivot.x + float(points[i].x) * scale, pivot.y - float(points[i].y) * scale};
        // A fixed-width rod avoids orientation-dependent overlapping pixel strokes.
        auto delta = p - last;
        sf::RectangleShape rod({std::hypot(delta.x, delta.y), 2.f});
        rod.setOrigin({0, 1});
        rod.setPosition(last);
        rod.setRotation(sf::radians(std::atan2(delta.y, delta.x)));
        rod.setFillColor(color);
        target.draw(rod);
        sf::CircleShape bob(6);
        bob.setOrigin({6, 6});
        bob.setPosition(p);
        bob.setFillColor(color);
        target.draw(bob);
        last = p;
    }
    sf::CircleShape pin(3);
    pin.setOrigin({3, 3});
    pin.setPosition(pivot);
    pin.setFillColor(ink);
    target.draw(pin);
}
void ChaosView::draw(sf::RenderTarget &target, const ChaosSimulation &s, bool trails) {
    target.clear(sf::Color::White);
    const bool paired = s.scenario() == "double", lorenz = s.scenario() == "lorenz";
    figure_.center(target,
                   lorenz   ? "Lorenz system"
                   : paired ? "Double pendulum: sensitivity to initial conditions"
                            : "Simple pendulum",
                   640, 18, 26);
    figure_.center(target, s.method() + "   |   dt = " + figureFixed(s.dt(), 5),
                   640, 56, 17, gray);
    figure_.metric(target, lorenz ? "Time" : "Time (s)", figureFixed(s.time(), 2),
                   1025, 1160, 56, 17, gray);
    if (lorenz) {
        figure_.center(target, "sigma = 10, rho = 28, beta = 8/3; initial state (1, 1, 1)", 640, 91,
                       17, gray);
        figure_.axes(target, {{424, 143}, {432, 450}}, -24, 24, 0, 50, "x", "z", 4, 5);
        if (trails)
            trail(target, trailA_, {640, 593}, 9, blue);
        auto p = s.endpoint();
        sf::CircleShape dot(3);
        dot.setOrigin({3, 3});
        dot.setPosition({640 + float(p.x) * 9, 593 - float(p.y) * 9});
        dot.setFillColor(blue);
        target.draw(dot);
        return;
    }
    if (paired) {
        figure_.center(target, "Reference", 340, 96, 19, blue);
        figure_.center(target, "Perturbed: delta theta1 = " + figureScientific(s.delta(), 2) + " rad", 940, 96,
                       19, orange);
        figure_.axes(target, {{186, 132}, {308, 308}}, -2.2, 2.2, -2.2, 2.2, "x (m)", "y (m)", 4,
                     4);
        figure_.axes(target, {{786, 132}, {308, 308}}, -2.2, 2.2, -2.2, 2.2, "x (m)", "y (m)", 4,
                     4);
        pendulum(target, s, false, {340, 286}, blue, trails);
        pendulum(target, s, true, {940, 286}, orange, trails);
        figure_.metric(target, "|E - E0| / E_scale", figureScientific(s.energyError(), 2),
                       186, 494, 505, 16, gray);
        figure_.metric(target, "|E - E0| / E_scale", figureScientific(s.energyError(true), 2),
                       786, 1094, 505, 16, gray);
    } else {
        figure_.axes(target, {{186, 132}, {308, 308}}, -2.2, 2.2, -2.2, 2.2, "x (m)", "y (m)", 4,
                     4);
        pendulum(target, s, false, {340, 286}, blue, trails);
        figure_.text(target, "m = 1 kg, L = 1 m, g = 9.81 m/s^2", 720, 163, 18);
        figure_.metric(target, "Theta (rad)", figureFixed(s.state()[0], 4), 720, 1050, 215);
        figure_.metric(target, "Omega (rad/s)", figureFixed(s.state()[1], 4), 720, 1050, 253);
        figure_.metric(target, "Energy (J)", figureFixed(s.energy(), 4), 720, 1050, 291);
        figure_.metric(target, "|E - E0| / (mgL)", figureScientific(s.energyError(), 2),
                       720, 1050, 343);
    }
    constexpr float left = 135, right = 1160, top = 550, bottom = 650;
    double start = history_.empty() ? 0 : history_.front().time,
           end = std::max(30.0, std::ceil(s.time() / 10) * 10);
    double low = paired ? 0 : -.15, high = paired ? 4 : .15;
    figure_.axes(target, {{left, top}, {right - left, bottom - top}}, start, end, low, high,
                 "Time (s)", paired ? "Separation (m)" : "Angle (rad)", 6, 2);
    vertices_.clear();
    for (auto h : history_) {
        double v = paired ? h.separation : h.angle;
        vertices_.push_back(
            {{left + float((h.time - start) / (end - start)) * (right - left),
              bottom - float(std::clamp((v - low) / (high - low), 0.0, 1.0)) * (bottom - top)},
             blue});
    }
    if (vertices_.size() > 1)
        target.draw(vertices_.data(), vertices_.size(), sf::PrimitiveType::LineStrip);
}
} // namespace lab
