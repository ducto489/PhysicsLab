#include "WaveSimulation.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
using namespace lab;
int main(int argc, char **argv) try {
    std::string scenario = "slits", csv;
    double dt = .025;
    long long steps = 320;
    size_t points = 128;
    bool benchmark = false;
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        if (k == "--help") {
            std::cout
                << "wave_cli --scenario pulse|two|slits|standing|travel|rest --dt .025 --steps 320 "
                   "--points 128 --csv path --benchmark\nCSV is the final 2D field.\n";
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
            auto value = std::stoll(v, &end);
            if (end != v.size() || value < 0)
                throw std::invalid_argument("Invalid integer");
            if (k == "--steps")
                steps = value;
            else
                points = value;
        } else
            throw std::invalid_argument("Unknown option: " + k);
    }
    WaveSimulation s(scenario, dt, points);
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
        out << std::setprecision(17) << "time,x,y,displacement,wall\n";
        for (size_t j = 0; j < points; ++j)
            for (size_t i = 0; i < points; ++i) {
                auto k = s.grid().index(i, j);
                out << s.time() << ',' << s.grid().coordinate(i) << ',' << s.grid().coordinate(j)
                    << ',' << s.values()[k] << ',' << int(s.mask()[k]) << '\n';
            }
        out.flush();
        if (!out)
            throw std::runtime_error("CSV write failed");
    }
    std::cout << std::setprecision(10) << scenario << " grid=" << points << "x" << points
              << " time=" << s.time() << " CFL=" << s.cfl() << " max_amplitude=" << s.maxAmplitude()
              << '\n';
    if (benchmark)
        std::cout << "elapsed_ms=" << ms << " ms_per_step=" << ms / (steps ? steps : 1)
                  << " steps_per_second=" << steps * 1000 / ms << '\n';
    return 0;
} catch (const std::exception &e) {
    std::cerr << "Error: " << e.what() << '\n';
    return 1;
}
