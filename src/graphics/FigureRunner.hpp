#pragma once
#include "core/experiment/Sampling.hpp"
#include "graphics/Figure.hpp"
#include <SFML/Graphics.hpp>
#include <cmath>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
namespace lab {
struct FigureOptions {
    std::string scenario, method, capture, screenshot;
    double dt = .005, seconds = 0, timeScale = 1;
    int frames = 0, fps = 30, warmup = 0, points = 512, substeps = 5;
    std::optional<double> stiffness, damping, wind;
};
inline FigureOptions figureOptions(int argc, char **argv, std::string scenario, std::string method,
                                   double dt, int points = 512) {
    FigureOptions o;
    o.scenario = scenario;
    o.method = method;
    o.dt = dt;
    o.points = points;
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        if (k == "--help") {
            std::cout
                << "--module gravity|quantum|wave|soft --scenario NAME --method NAME --dt NUMBER "
                   "--points N --time-scale 1 --warmup-steps N --screenshot PATH "
                   "--capture-dir EMPTY_DIR "
                   "--frames N --fps 30 --run-seconds N\nSoft: --substeps 5 --stiffness K "
                   "--damping RATE --wind ACCEL\n";
            std::exit(0);
        }
        if (i + 1 == argc)
            throw std::invalid_argument("Missing value: " + k);
        std::string v = argv[++i];
        size_t end = 0;
        if (k == "--module")
            continue;
        else if (k == "--scenario")
            o.scenario = v;
        else if (k == "--method")
            o.method = v;
        else if (k == "--capture-dir")
            o.capture = v;
        else if (k == "--screenshot")
            o.screenshot = v;
        else if (k == "--stiffness" || k == "--damping" || k == "--wind") {
            double x = std::stod(v, &end);
            if (end != v.size() || !std::isfinite(x) || x < 0)
                throw std::invalid_argument("Expected finite nonnegative soft-body parameter");
            if (k == "--stiffness")
                o.stiffness = x;
            else if (k == "--damping")
                o.damping = x;
            else
                o.wind = x;
        } else if (k == "--dt" || k == "--run-seconds" || k == "--time-scale") {
            double x = std::stod(v, &end);
            if (end != v.size() || !std::isfinite(x) || x <= 0)
                throw std::invalid_argument("Expected positive finite number");
            if (k == "--dt")
                o.dt = x;
            else if (k == "--time-scale")
                o.timeScale = x;
            else
                o.seconds = x;
        } else if (k == "--frames" || k == "--fps" || k == "--warmup-steps" || k == "--points" ||
                   k == "--substeps") {
            int n = std::stoi(v, &end);
            if (end != v.size() || n < 0)
                throw std::invalid_argument("Expected nonnegative integer");
            if (k == "--frames")
                o.frames = n;
            else if (k == "--fps")
                o.fps = n;
            else if (k == "--points")
                o.points = n;
            else if (k == "--substeps")
                o.substeps = n;
            else
                o.warmup = n;
        } else
            throw std::invalid_argument("Unknown option: " + k);
    }
    if (o.fps < 1 || o.fps > 240 || o.capture.empty() != (o.frames == 0) ||
        (!o.capture.empty() && o.seconds > 0))
        throw std::invalid_argument(
            "Capture requires directory and positive frames, fps 1..240; no wall-clock limit");
    return o;
}
inline void saveFigure(const sf::RenderTexture &canvas, const std::filesystem::path &path) {
    if (!path.parent_path().empty())
        std::filesystem::create_directories(path.parent_path());
    if (!canvas.getTexture().copyToImage().saveToFile(path))
        throw std::runtime_error("Image write failed");
}
// A small common driver for the real repeated export/preview workflow, not a physics base class.
template <class Simulation, class View>
int runFigure(Simulation &sim, View &view, const FigureOptions &o,
              const std::function<void()> &toggleMethod = {}) {
    namespace fs = std::filesystem;
    sf::RenderTexture canvas({1280, 720}, figureContextSettings());
    auto step = [&] {
        sim.step();
        view.sample(sim);
    };
    view.sample(sim);
    for (int i = 0; i < o.warmup; ++i)
        step();
    if (!o.capture.empty() || !o.screenshot.empty()) {
        if (!o.capture.empty()) {
            if (fs::exists(o.capture) && !fs::is_empty(o.capture))
                throw std::invalid_argument("Capture directory must be new or empty");
            fs::create_directories(o.capture);
        }
        std::uint64_t completed = 0;
        int frames = o.capture.empty() ? 1 : o.frames;
        for (int f = 0; f < frames; ++f) {
            auto target = frameStepTarget(f, o.fps, o.timeScale, sim.dt());
            while (completed < target) {
                step();
                ++completed;
            }
            view.draw(canvas, sim);
            canvas.display();
            if (f == 0 && !o.screenshot.empty())
                saveFigure(canvas, o.screenshot);
            if (!o.capture.empty()) {
                std::ostringstream name;
                name << "frame_" << std::setw(5) << std::setfill('0') << f << ".png";
                saveFigure(canvas, fs::path(o.capture) / name.str());
            }
        }
        std::cout << "Rendered frames=" << frames << " simulated_time=" << sim.time() << '\n';
        return 0;
    }
    sf::RenderWindow window(sf::VideoMode({1280, 720}), "PhysicsLab figure preview",
                            sf::Style::Titlebar | sf::Style::Close);
    window.setFramerateLimit(60);
    window.setKeyRepeatEnabled(false);
    sf::Clock clock, elapsed;
    bool paused = false;
    double accumulator = 0;
    std::uint64_t frames = 0;
    while (window.isOpen()) {
        while (auto event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>())
                window.close();
            if (auto key = event->getIf<sf::Event::KeyPressed>()) {
                using K = sf::Keyboard::Key;
                if (key->code == K::Escape)
                    window.close();
                if (key->code == K::Space) {
                    paused = !paused;
                    accumulator = 0;
                    clock.restart();
                }
                if (key->code == K::R || key->code == K::I) {
                    if (key->code == K::I && toggleMethod)
                        toggleMethod();
                    else
                        sim.reset();
                    view.reset();
                    view.sample(sim);
                    accumulator = 0;
                    clock.restart();
                }
                if (key->code == K::N && paused)
                    step();
            }
        }
        if (!window.isOpen())
            break;
        double real = std::min(.1, double(clock.restart().asSeconds()));
        if (!paused) {
            accumulator += real * o.timeScale;
            int n = 0;
            while (accumulator >= sim.dt() && n++ < 20) {
                step();
                accumulator -= sim.dt();
            }
            if (accumulator >= sim.dt())
                accumulator = std::fmod(accumulator, sim.dt());
        }
        view.draw(canvas, sim);
        canvas.display();
        window.clear(sf::Color::White);
        window.draw(sf::Sprite(canvas.getTexture()));
        window.display();
        ++frames;
        if (o.seconds > 0 && elapsed.getElapsedTime().asSeconds() >= o.seconds)
            window.close();
    }
    double seconds = elapsed.getElapsedTime().asSeconds();
    std::cout << "preview_frames=" << frames << " elapsed_seconds=" << seconds
              << " average_fps=" << frames / seconds << " simulated_time=" << sim.time() << '\n';
    return 0;
}
} // namespace lab
