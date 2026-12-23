#include "Figure.hpp"
#include <cmath>
#include <iomanip>
#include <sstream>
namespace lab {
static const sf::Color ink(30, 30, 30);
static std::string number(double x) {
    std::ostringstream o;
    o << std::setprecision(3) << x;
    return o.str();
}
std::string figureFixed(double value, int decimals) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(decimals) << value;
    auto formatted = out.str();
    if (formatted.front() == '-' && formatted.find_first_not_of("0.", 1) == std::string::npos)
        formatted.erase(0, 1);
    return formatted;
}
std::string figureScientific(double value, int decimals) {
    std::ostringstream out;
    out << std::scientific << std::setprecision(decimals) << value;
    return out.str();
}
Figure::Figure() {
    if (!font_.openFromFile(std::string(PHYSICSLAB_ASSETS) + "/DejaVuSans.ttf"))
        throw std::runtime_error("Cannot load bundled font");
}
void Figure::text(sf::RenderTarget &target, const std::string &value, float x, float y,
                  unsigned size, sf::Color color) {
    sf::Text t(font_, value, size);
    t.setPosition({x, y});
    t.setFillColor(color);
    target.draw(t);
}
void Figure::center(sf::RenderTarget &target, const std::string &value, float x, float y,
                    unsigned size, sf::Color color) {
    sf::Text t(font_, value, size);
    auto bounds = t.getLocalBounds();
    t.setPosition({std::round(x - bounds.position.x - bounds.size.x / 2), std::round(y)});
    t.setFillColor(color);
    target.draw(t);
}
void Figure::annotation(sf::RenderTarget &target, const std::string &value,
                        const std::string &reference, float centerX, float y, unsigned size,
                        sf::Color color) {
    sf::Text label(font_, reference, size);
    auto bounds = label.getLocalBounds();
    float left = std::round(centerX - bounds.position.x - bounds.size.x / 2);
    text(target, value, left, y, size, color);
}
void Figure::metric(sf::RenderTarget &target, const std::string &label, const std::string &value,
                    float labelX, float valueRight, float y, unsigned size, sf::Color color) {
    text(target, label, labelX, y, size, color);
    sf::Text number(font_, value, size);
    // Align by pen advance so the decimal point stays fixed as digits change.
    const auto end = number.findCharacterPos(value.size());
    number.setPosition({std::round(valueRight - end.x), std::round(y)});
    number.setFillColor(color);
    target.draw(number);
}
void Figure::line(sf::RenderTarget &target, sf::Vector2f a, sf::Vector2f b, sf::Color color) {
    sf::Vertex v[] = {sf::Vertex{a, color}, sf::Vertex{b, color}};
    target.draw(v, 2, sf::PrimitiveType::Lines);
}
void Figure::axes(sf::RenderTarget &target, sf::FloatRect box, double xmin, double xmax,
                  double ymin, double ymax, const std::string &xlabel, const std::string &ylabel,
                  int nx, int ny) {
    float l = box.position.x, t = box.position.y, r = l + box.size.x, b = t + box.size.y;
    line(target, {l, t}, {l, b}, ink);
    line(target, {l, b}, {r, b}, ink);
    line(target, {l, t}, {r, t}, ink);
    line(target, {r, t}, {r, b}, ink);
    for (int i = 0; i <= nx; ++i) {
        float x = l + box.size.x * i / nx;
        line(target, {x, b}, {x, b + 5}, ink);
        center(target, number(xmin + (xmax - xmin) * i / nx), x, b + 8, 14);
    }
    for (int i = 0; i <= ny; ++i) {
        float y = b - box.size.y * i / ny;
        line(target, {l - 5, y}, {l, y}, ink);
        center(target, number(ymin + (ymax - ymin) * i / ny), l - 26, y - 10, 14);
    }
    center(target, xlabel, (l + r) / 2, b + 33, 17);
    sf::Text label(font_, ylabel, 17);
    auto bounds = label.getLocalBounds();
    label.setOrigin({bounds.position.x + bounds.size.x / 2, bounds.position.y + bounds.size.y / 2});
    label.setPosition({l - 68, (t + b) / 2});
    label.setRotation(sf::degrees(-90));
    label.setFillColor(ink);
    target.draw(label);
}
} // namespace lab
