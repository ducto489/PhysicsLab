#include "GravitySimulation.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
using namespace lab;
int main(int argc, char **argv) try {
    std::string scenario = "binary", method = "verlet", csv;
    double dt = .005;
    long long steps = 2000;
    size_t count = 3;
    bool benchmark = false;
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        if (k == "--help") {
            std::cout << "gravity_cli --scenario binary|solar|ring --method verlet|euler --dt .005 "
                         "--steps 2000 --bodies 3 --csv path --benchmark\n";
            return 0;
        }
        if (k == "--benchmark") {
            benchmark = true;
            continue;
        }
        if (i + 1 == argc)
            throw std::invalid_argument("Missing value: " + k);
        std::string v = argv[++i];
        size_t end = 0;
        if (k == "--scenario")
            scenario = v;
        else if (k == "--method")
            method = v;
        else if (k == "--csv")
            csv = v;
        else if (k == "--dt") {
            dt = std::stod(v, &end);
            if (end != v.size())
                throw std::invalid_argument("Invalid dt");
        } else if (k == "--steps" || k == "--bodies") {
            auto n = std::stoll(v, &end);
            if (end != v.size() || n < 0)
                throw std::invalid_argument("Expected nonnegative integer");
            if (k == "--steps")
                steps = n;
            else
                count = static_cast<size_t>(n);
        } else
            throw std::invalid_argument("Unknown option: " + k);
    }
    GravitySimulation s(scenario, method, dt, count);
    std::ofstream out;
    if (!csv.empty()) {
        auto p = std::filesystem::path(csv).parent_path();
        if (!p.empty())
            std::filesystem::create_directories(p);
        out.open(csv);
        if (!out)
            throw std::runtime_error("Cannot open CSV");
        out.imbue(std::locale::classic());
        out << std::setprecision(17) << "time,body,mass,x,y,vx,vy,energy,angular_momentum\n";
    }
    auto row = [&] {
        if (!out.is_open())
            return;
        double e = s.energy(), l = s.angularMomentum();
        for (size_t i = 0; i < s.bodies().size(); ++i) {
            const auto &b = s.bodies()[i];
            out << s.time() << ',' << i << ',' << b.mass() << ',' << b.position().x << ','
                << b.position().y << ',' << b.velocity().x << ',' << b.velocity().y << ',' << e
                << ',' << l << '\n';
        }
    };
    row();
    auto start = std::chrono::steady_clock::now();
    for (long long i = 0; i < steps; ++i) {
        s.step();
        row();
    }
    double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (out.is_open()) {
        out.flush();
        if (!out)
            throw std::runtime_error("CSV write failed");
    }
    std::cout << std::setprecision(10) << scenario << " " << method
              << " bodies=" << s.bodies().size() << " steps=" << steps << " time=" << s.time()
              << " energy_error=" << s.energyError() << " momentum=" << s.momentum().norm()
              << " COM=" << s.centerOfMass().norm() << '\n';
    if (benchmark)
        std::cout << "elapsed_ms=" << ms << " steps_per_second=" << steps * 1000 / ms
                  << " csv=" << (!csv.empty()) << '\n';
    return 0;
} catch (const std::exception &e) {
    std::cerr << "Error: " << e.what() << '\n';
    return 1;
}
