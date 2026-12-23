#pragma once
#include "ChaosSimulation.hpp"
#include "graphics/Figure.hpp"
#include <deque>
namespace lab {
class ChaosView {
    struct Sample {
        double time, separation, angle;
    };
    Figure figure_;
    std::deque<Point> trailA_, trailB_;
    std::deque<Sample> history_;
    std::vector<sf::Vertex> vertices_;
    void trail(sf::RenderTarget &, const std::deque<Point> &, sf::Vector2f, float, sf::Color);
    void pendulum(sf::RenderTarget &, const ChaosSimulation &, bool, sf::Vector2f, sf::Color, bool);

  public:
    ChaosView();
    void reset();
    void sample(const ChaosSimulation &);
    void draw(sf::RenderTarget &, const ChaosSimulation &, bool trails = true);
};
} // namespace lab
