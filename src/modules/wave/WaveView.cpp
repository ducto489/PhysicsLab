#include "WaveView.hpp"
#include "WaveSimulation.hpp"
#include "app/FigureRunner.hpp"
#include "graphics/Figure.hpp"
#include <algorithm>
namespace lab {
class WaveView {
    Figure figure_;
    sf::Texture texture_;
    std::vector<std::uint8_t> pixels_;
    static sf::Color color(double u, double limit) {
        double a = std::clamp(std::abs(u) / limit, 0.0, 1.0);
        sf::Color end = u >= 0 ? sf::Color(178, 24, 43) : sf::Color(33, 102, 172);
        return {static_cast<std::uint8_t>(255 + (end.r - 255) * a),
                static_cast<std::uint8_t>(255 + (end.g - 255) * a),
                static_cast<std::uint8_t>(255 + (end.b - 255) * a)};
    }

  public:
    void reset() {}
    void sample(const WaveSimulation &) {}
    void draw(sf::RenderTarget &target, const WaveSimulation &s) {
        target.clear(sf::Color::White);
        auto num = [](double v) {
            std::ostringstream out;
            out << std::setprecision(4) << v;
            return out.str();
        };
        std::string title = s.scenario() == "slits" ? "Diffraction through two slits (scalar wave)"
                            : s.scenario() == "two" ? "Interference from two coherent sources"
                            : s.scenario() == "pulse" ? "Propagation of a circular wave pulse"
                                                      : "Two-dimensional wave equation";
        figure_.center(target, title, 640, 20, 26);
        figure_.annotation(target,
                           "c = 1   |   grid = " + std::to_string(s.grid().size()) + " x " +
                               std::to_string(s.grid().size()) + "   |   dt = " + num(s.dt()) +
                               "   |   t = " + num(s.time()),
                           "c = 1   |   grid = 128 x 128   |   dt = 0.025   |   t = 000.000", 640,
                           65, 17);
        size_t n = s.grid().size();
        if (texture_.getSize().x != n) {
            if (!texture_.resize({static_cast<unsigned>(n), static_cast<unsigned>(n)}))
                throw std::runtime_error("Cannot allocate wave texture");
            pixels_.resize(4 * n * n);
        }
        double limit = s.scenario() == "slits" ? 2 : 1;
        for (size_t j = 0; j < n; ++j)
            for (size_t i = 0; i < n; ++i) {
                size_t k = s.grid().index(i, j), pixel = 4 * ((n - 1 - j) * n + i);
                auto c = s.mask()[k] ? sf::Color(35, 35, 35) : color(s.values()[k], limit);
                pixels_[pixel] = c.r;
                pixels_[pixel + 1] = c.g;
                pixels_[pixel + 2] = c.b;
                pixels_[pixel + 3] = 255;
            }
        texture_.update(pixels_.data());
        sf::Sprite image(texture_);
        image.setPosition({390, 130});
        image.setScale({500.f / n, 500.f / n});
        target.draw(image);
        figure_.axes(target, {{390, 130}, {500, 500}}, 0, 10, 0, 10, "x (scaled length)",
                     "y (scaled length)", 5, 5);
        sf::Vertex bar[600];
        for (int y = 0; y < 300; ++y) {
            auto c = color(limit * (1 - 2.0 * y / 299), limit);
            bar[2 * y] = {{956, 225.f + y}, c};
            bar[2 * y + 1] = {{980, 225.f + y}, c};
        }
        target.draw(bar, 600, sf::PrimitiveType::TriangleStrip);
        figure_.text(target, num(limit), 990, 216, 16);
        figure_.text(target, "0", 990, 365, 16);
        figure_.text(target, num(-limit), 990, 516, 16);
        figure_.text(target, "Displacement u", 935, 185, 16);
        figure_.text(target, "Fixed color scale;", 935, 560, 14);
        figure_.text(target, "saturated outside limits", 935, 580, 14);
        figure_.center(target, "Fixed outer boundaries; black cells are reflecting walls", 640, 681,
                       16);
    }
};
int runWaveFigure(int argc, char **argv) {
    auto o = figureOptions(argc, argv, "slits", "fd", .025, 128);
    if (o.method != "fd")
        throw std::invalid_argument("Wave method is fd");
    WaveSimulation sim(o.scenario, o.dt, o.points);
    WaveView view;
    return runFigure(sim, view, o);
}
} // namespace lab
