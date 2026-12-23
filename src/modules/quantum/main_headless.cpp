#include "QuantumSimulation.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
using namespace lab;
int main(int argc, char **argv) try {
    std::string scenario = "barrier", csv;
    double dt = .002;
    long long steps = 10000;
    size_t points = 1024;
    bool benchmark = false;
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        if (k == "--help") {
            std::cout << "quantum_cli --scenario free|box|barrier --dt .002 --steps 10000 --points "
                         "1024 --csv path --benchmark\nCSV is the final spatial profile; initial "
                         "state can be exported with --steps 0.\n";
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
        else if (k == "--csv")
            csv = v;
        else if (k == "--dt") {
            dt = std::stod(v, &end);
            if (end != v.size())
                throw std::invalid_argument("Invalid dt");
        } else if (k == "--steps" || k == "--points") {
            auto n = std::stoll(v, &end);
            if (end != v.size() || n < 0)
                throw std::invalid_argument("Invalid integer");
            if (k == "--steps")
                steps = n;
            else
                points = n;
        } else
            throw std::invalid_argument("Unknown option: " + k);
    }
    QuantumSimulation s(scenario, dt, points);
    auto start = std::chrono::steady_clock::now();
    for (long long i = 0; i < steps; ++i)
        s.step();
    double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (!csv.empty()) {
        auto parent = std::filesystem::path(csv).parent_path();
        if (!parent.empty())
            std::filesystem::create_directories(parent);
        std::ofstream out(csv);
        out.imbue(std::locale::classic());
        out << std::setprecision(17) << "time,x,real,imag,density,potential\n";
        for (size_t i = 0; i < points; ++i) {
            auto v = s.wave().values()[i];
            double x = s.wave().x(i);
            out << s.time() << ',' << x << ',' << v.real() << ',' << v.imag() << ',' << std::norm(v)
                << ',' << s.potential().value(x) << '\n';
        }
        out.flush();
        if (!out)
            throw std::runtime_error("CSV write failed");
    }
    auto p = s.probabilities();
    std::cout << std::setprecision(10) << scenario << " points=" << points << " time=" << s.time()
              << " norm=" << s.wave().norm() << " mean_x=" << s.wave().meanPosition()
              << " R=" << p.reflected << " B=" << p.barrier << " T=" << p.transmitted << '\n';
    if (benchmark)
        std::cout << "elapsed_ms=" << ms << " steps_per_second=" << steps * 1000 / ms << '\n';
    return 0;
} catch (const std::exception &e) {
    std::cerr << "Error: " << e.what() << '\n';
    return 1;
}
