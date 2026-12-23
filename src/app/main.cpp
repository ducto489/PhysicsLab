#include "core/experiment/Sampling.hpp"
#include "graphics/Figure.hpp"
#include "modules/chaos/ChaosView.hpp"
#include "modules/gravity/GravityView.hpp"
#include "modules/quantum/QuantumView.hpp"
#include "modules/softbody/SoftView.hpp"
#include "modules/wave/WaveView.hpp"
#include <SFML/Graphics.hpp>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace lab;
namespace fs = std::filesystem;
struct Options {
    std::string scenario = "double", method = "rk4", capture, screenshot;
    double dt = .005, seconds = 0;
    int frames = 0, fps = 30, warmup = 0;
};
static Options options(int argc, char **argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        if (k == "--help") {
            std::cout
                << "physics_lab --module chaos|gravity|quantum|wave|soft --scenario NAME --method "
                   "rk4|euler --dt .005 [--run-seconds 30] [--warmup-steps 6000] "
                   "[--screenshot path] [--capture-dir path --frames 900 --fps 30]\n";
            std::exit(0);
        }
        if (i + 1 == argc)
            throw std::invalid_argument("Missing value: " + k);
        std::string v = argv[++i];
        size_t end = 0;
        if (k == "--scenario")
            o.scenario = v;
        else if (k == "--method")
            o.method = v;
        else if (k == "--capture-dir")
            o.capture = v;
        else if (k == "--screenshot")
            o.screenshot = v;
        else if (k == "--module") {
            if (v != "chaos")
                throw std::invalid_argument("Unknown module: " + v);
        } else if (k == "--dt" || k == "--run-seconds") {
            double x = std::stod(v, &end);
            if (end != v.size() || !std::isfinite(x) || x <= 0)
                throw std::invalid_argument("Expected positive finite number");
            if (k == "--dt")
                o.dt = x;
            else
                o.seconds = x;
        } else if (k == "--frames" || k == "--fps" || k == "--warmup-steps") {
            int x = std::stoi(v, &end);
            if (end != v.size() || x < 0)
                throw std::invalid_argument("Expected nonnegative integer");
            if (k == "--frames")
                o.frames = x;
            else if (k == "--fps")
                o.fps = x;
            else
                o.warmup = x;
        } else
            throw std::invalid_argument("Unknown option: " + k);
    }
    if (o.fps <= 0 || o.fps > 240 || o.frames < 0 || (!o.capture.empty() && o.frames == 0) ||
        (o.capture.empty() && o.frames > 0))
        throw std::invalid_argument(
            "Capture needs --capture-dir and positive --frames; fps must be 1..240");
    if (!o.capture.empty() && o.seconds > 0)
        throw std::invalid_argument("Use frame count for capture; omit --run-seconds");
    return o;
}
static void save(const sf::RenderTexture &canvas, const fs::path &path) {
    if (!path.parent_path().empty())
        fs::create_directories(path.parent_path());
    if (!canvas.getTexture().copyToImage().saveToFile(path))
        throw std::runtime_error("Screenshot write failed");
}
int main(int argc, char **argv) try {
    for (int i = 1; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--module" && std::string(argv[i + 1]) == "gravity")
            return runGravityFigure(argc, argv);
    for (int i = 1; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--module" && std::string(argv[i + 1]) == "quantum")
            return runQuantumFigure(argc, argv);
    for (int i = 1; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--module" && std::string(argv[i + 1]) == "wave")
            return runWaveFigure(argc, argv);
    for (int i = 1; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--module" && std::string(argv[i + 1]) == "soft")
            return runSoftFigure(argc, argv);
    auto o = options(argc, argv);
    double delta = .001;
    auto sim = std::make_unique<ChaosSimulation>(o.scenario, o.method, o.dt, delta);
    if (!o.capture.empty()) {
        if (fs::exists(o.capture) && !fs::is_empty(o.capture))
            throw std::invalid_argument("Capture directory must be new or empty");
        fs::create_directories(o.capture);
    }
    if (!o.capture.empty() || (!o.screenshot.empty() && o.seconds == 0)) {
        sf::RenderTexture figure({1280, 720}, figureContextSettings());
        ChaosView view;
        view.sample(*sim);
        for (int i = 0; i < o.warmup; ++i) {
            sim->step();
            view.sample(*sim);
        }
        std::uint64_t completed = 0;
        const int count = o.capture.empty() ? 1 : o.frames;
        for (int frame = 0; frame < count; ++frame) {
            const auto target = frameStepTarget(frame, o.fps, 1, o.dt);
            while (completed < target) {
                sim->step();
                view.sample(*sim);
                ++completed;
            }
            view.draw(figure, *sim);
            figure.display();
            if (frame == 0 && !o.screenshot.empty())
                save(figure, o.screenshot);
            if (!o.capture.empty()) {
                std::ostringstream name;
                name << "frame_" << std::setw(5) << std::setfill('0') << frame << ".png";
                save(figure, fs::path(o.capture) / name.str());
            }
        }
        std::cout << "Rendered frames=" << count << " simulated_time=" << sim->time() << '\n';
        return 0;
    }
    sf::RenderWindow window(sf::VideoMode({1280, 720}), "PhysicsLab - ChaosLab",
                            sf::Style::Titlebar | sf::Style::Close);
    window.setKeyRepeatEnabled(false);
    if (o.capture.empty())
        window.setFramerateLimit(60);
    sf::RenderTexture canvas({1280, 720}, figureContextSettings());
    ChaosView view;
    view.sample(*sim);
    auto advance = [&] {
        sim->step();
        view.sample(*sim);
    };
    for (int i = 0; i < o.warmup; ++i)
        advance();
    bool paused = false, trails = true;
    double speed = 1, accumulator = 0;
    std::string error;
    sf::Clock clock, elapsed;
    auto reset = [&] {
        sim = std::make_unique<ChaosSimulation>(o.scenario, o.method, o.dt, delta);
        view.reset();
        view.sample(*sim);
        accumulator = 0;
        error.clear();
        clock.restart();
    };
    std::uint64_t totalFrames = 0;
    while (window.isOpen()) {
        bool snapshot = false;
        while (auto event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>())
                window.close();
            if (auto key = event->getIf<sf::Event::KeyPressed>()) {
                using K = sf::Keyboard::Key;
                if (!o.capture.empty() && key->code != K::Escape)
                    continue;
                switch (key->code) {
                case K::Escape:
                    window.close();
                    break;
                case K::Num1:
                    o.scenario = "simple";
                    reset();
                    break;
                case K::Num2:
                    o.scenario = "double";
                    reset();
                    break;
                case K::Num3:
                    o.scenario = "lorenz";
                    reset();
                    break;
                case K::Space:
                    paused = !paused;
                    accumulator = 0;
                    clock.restart();
                    break;
                case K::R:
                    reset();
                    break;
                case K::I:
                    o.method = o.method == "rk4" ? "euler" : "rk4";
                    reset();
                    break;
                case K::D:
                    delta = delta == .0001 ? .001 : delta == .001 ? .01 : .0001;
                    reset();
                    break;
                case K::N:
                    if (paused && error.empty())
                        try {
                            advance();
                        } catch (const std::exception &e) {
                            error = e.what();
                        }
                    break;
                case K::T:
                    trails = !trails;
                    break;
                case K::S:
                    snapshot = true;
                    break;
                case K::Equal:
                case K::Add:
                case K::Up:
                    speed = std::min(8.0, speed * 2);
                    break;
                case K::Hyphen:
                case K::Subtract:
                case K::Down:
                    speed = std::max(.125, speed / 2);
                    break;
                default:
                    break;
                }
                std::cout << "Control key=" << static_cast<int>(key->code)
                          << " scenario=" << o.scenario << " method=" << o.method
                          << " time=" << sim->time() << " paused=" << paused << " speed=" << speed
                          << " delta=" << delta << " trails=" << trails << '\n';
            }
        }
        if (!window.isOpen())
            break;
        double real = clock.restart().asSeconds();
        try {
            if (!paused) {
                accumulator += std::min(real, .1) * speed;
                int count = 0;
                while (accumulator >= o.dt && count < 20) {
                    advance();
                    accumulator -= o.dt;
                    ++count;
                }
                if (accumulator >= o.dt) {
                    accumulator = std::fmod(accumulator, o.dt);
                    std::cerr << "Catch-up capped: preview slowed\n";
                }
            }
        } catch (const std::exception &e) {
            std::cerr << "Integration stopped: " << e.what() << '\n';
            paused = true;
            accumulator = 0;
            error = e.what();
        }
        view.draw(canvas, *sim, trails);
        canvas.display();
        window.clear();
        window.draw(sf::Sprite(canvas.getTexture()));
        window.display();
        ++totalFrames;
        if (snapshot) {
            auto stamp = std::chrono::system_clock::now().time_since_epoch().count();
            save(canvas,
                 fs::path("output/chaos") / ("screenshot_" + std::to_string(stamp) + ".png"));
        }
        if (!o.screenshot.empty()) {
            save(canvas, o.screenshot);
            o.screenshot.clear();
            if (o.capture.empty() && o.seconds == 0)
                window.close();
        }
        if (o.seconds > 0 && elapsed.getElapsedTime().asSeconds() >= o.seconds)
            window.close();
    }
    double seconds = elapsed.getElapsedTime().asSeconds();
    std::cout << "Rendered frames=" << totalFrames << " elapsed_seconds=" << seconds
              << " average_fps=" << totalFrames / seconds << " simulated_time=" << sim->time()
              << " scenario=" << o.scenario << " method=" << o.method << " dt=" << o.dt
              << " state=";
    for (double v : sim->state())
        std::cout << v << ' ';
    std::cout << '\n';
    return 0;
} catch (const std::exception &e) {
    std::cerr << "Error: " << e.what() << '\n';
    return 1;
}
