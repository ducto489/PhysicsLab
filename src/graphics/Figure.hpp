#pragma once
#include <SFML/Graphics.hpp>
#include <string>
namespace lab {
inline sf::ContextSettings figureContextSettings() {
    sf::ContextSettings settings;
    settings.antiAliasingLevel = 4;
    return settings;
}
std::string figureFixed(double value, int decimals);
std::string figureScientific(double value, int decimals);

class Figure {
    sf::Font font_;

  public:
    Figure();
    void text(sf::RenderTarget &, const std::string &, float, float, unsigned = 18,
              sf::Color = sf::Color(30, 30, 30));
    void center(sf::RenderTarget &, const std::string &, float, float, unsigned = 18,
                sf::Color = sf::Color(30, 30, 30));
    // Center a representative fixed-width label, then left-align changing values there.
    // The reference must stay constant throughout an animation.
    void annotation(sf::RenderTarget &, const std::string &value, const std::string &reference,
                    float centerX, float y, unsigned = 18, sf::Color = sf::Color(30, 30, 30));
    void metric(sf::RenderTarget &, const std::string &label, const std::string &value,
                float labelX, float valueRight, float y, unsigned = 18,
                sf::Color = sf::Color(30, 30, 30));
    void line(sf::RenderTarget &, sf::Vector2f, sf::Vector2f, sf::Color = sf::Color(30, 30, 30));
    void axes(sf::RenderTarget &, sf::FloatRect, double, double, double, double,
              const std::string &, const std::string &, int = 4, int = 4);
};
} // namespace lab
