#include "ChaosSimulation.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
using namespace lab;
int main(int argc, char **argv) try {
    std::string scenario = "simple", method = "rk4", csv;
    double dt = .005, delta = .001;
    long long steps = 2000;
    bool benchmark = false;
    for (int i = 1; i < argc; ++i) {
        std::string key = argv[i];
        if (key == "--help") {
            std::cout << "chaos_cli --scenario simple|double|lorenz --method rk4|euler --dt 0.005 "
                         "--steps 2000 --delta 0.001 --csv path [--benchmark]\n";
            return 0;
        }
        if (key == "--benchmark") {
            benchmark = true;
            continue;
        }
        if (i + 1 == argc)
            throw std::invalid_argument("Missing value: " + key);
        std::string v = argv[++i];
        size_t end = 0;
        if (key == "--scenario")
            scenario = v;
        else if (key == "--method")
            method = v;
        else if (key == "--csv")
            csv = v;
        else if (key == "--dt" || key == "--delta") {
            double x = std::stod(v, &end);
            if (end != v.size())
                throw std::invalid_argument("Invalid number");
            (key == "--dt" ? dt : delta) = x;
        } else if (key == "--steps") {
            steps = std::stoll(v, &end);
            if (end != v.size() || steps < 0)
                throw std::invalid_argument("steps must be a nonnegative integer");
        } else
            throw std::invalid_argument("Unknown option: " + key);
    }
    ChaosSimulation sim(scenario, method, dt, delta);
    std::ofstream out;
    if (!csv.empty()) {
        auto parent = std::filesystem::path(csv).parent_path();
        if (!parent.empty())
            std::filesystem::create_directories(parent);
        out.open(csv);
        if (!out)
            throw std::runtime_error("Cannot open CSV");
        out.imbue(std::locale::classic());
        out << std::setprecision(17) << sim.csvHeader() << '\n';
        sim.csvRow(out);
    }
    auto start = std::chrono::steady_clock::now();
    for (long long i = 0; i < steps; ++i) {
        sim.step();
        if (out.is_open())
            sim.csvRow(out);
    }
    double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (out.is_open()) {
        out.flush();
        if (!out)
            throw std::runtime_error("CSV write failed");
    }
    std::cout << std::setprecision(10) << scenario << " " << method << " steps=" << steps
              << " time=" << sim.time() << " state=";
    for (double v : sim.state())
        std::cout << v << ' ';
    if (scenario != "lorenz")
        std::cout << " scaled_energy_error=" << sim.energyError();
    if (scenario == "double")
        std::cout << " separation=" << sim.separation();
    std::cout << '\n';
    if (benchmark)
        std::cout << "Elapsed ms=" << ms << " steps/s=" << (ms > 0 ? steps * 1000 / ms : 0)
                  << " (CSV " << (csv.empty() ? "off" : "on") << ")\n";
    return 0;
} catch (const std::exception &e) {
    std::cerr << "Error: " << e.what() << '\n';
    return 1;
}
