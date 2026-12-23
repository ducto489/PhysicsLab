#include "SoftSimulation.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
using namespace lab;
int main(int argc, char **argv) try {
    std::string scenario = "cloth", csv;
    double dt = .005;
    long long steps = 4000;
    size_t points = 16;
    int substeps = 5;
    bool benchmark = false;
    std::optional<double> k, damping, wind;
    for (int i = 1; i < argc; ++i) {
        std::string key = argv[i];
        if (key == "--help") {
            std::cout << "soft_cli --scenario spring|rope|cloth --dt .005 --substeps 5 --points 16 "
                         "--stiffness 300 --damping 1.5 --wind 4 --steps 4000 --csv path "
                         "--benchmark\nCSV is the final particle profile; spring defaults k=40, "
                         "damping=wind=0.\n";
            return 0;
        }
        if (key == "--benchmark") {
            benchmark = true;
            continue;
        }
        if (i + 1 == argc)
            throw std::invalid_argument("Missing value: " + key);
        std::string value = argv[++i];
        size_t end = 0;
        if (key == "--scenario")
            scenario = value;
        else if (key == "--csv")
            csv = value;
        else if (key == "--dt" || key == "--stiffness" || key == "--damping" || key == "--wind") {
            double x = std::stod(value, &end);
            if (end != value.size() || !std::isfinite(x) || x < 0)
                throw std::invalid_argument("Expected finite nonnegative number");
            if (key == "--dt")
                dt = x;
            else if (key == "--stiffness")
                k = x;
            else if (key == "--damping")
                damping = x;
            else
                wind = x;
        } else if (key == "--steps" || key == "--points" || key == "--substeps") {
            long long n = std::stoll(value, &end);
            if (end != value.size() || n < 0)
                throw std::invalid_argument("Expected nonnegative integer");
            if (key == "--steps")
                steps = n;
            else if (key == "--points")
                points = n;
            else {
                if (n > 1000)
                    throw std::invalid_argument("Too many substeps");
                substeps = int(n);
            }
        } else
            throw std::invalid_argument("Unknown option: " + key);
    }
    SoftSimulation s(scenario, dt, points, substeps, k, damping, wind);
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
        out << std::setprecision(17) << "time,particle,mass,x,y,vx,vy,pinned\n";
        for (size_t i = 0; i < s.body().particles().size(); ++i) {
            const auto &p = s.body().particles()[i];
            out << s.time() << ',' << i << ',' << p.mass() << ',' << p.position().x << ','
                << p.position().y << ',' << p.velocity().x << ',' << p.velocity().y << ','
                << p.pinned() << '\n';
        }
        out.flush();
        if (!out)
            throw std::runtime_error("CSV write failed");
    }
    std::cout << std::setprecision(10) << scenario << " particles=" << s.body().particles().size()
              << " springs=" << s.body().springs().size() << " t=" << s.time() << " dt=" << dt
              << " substeps=" << substeps << " h=" << dt / substeps << " k=" << s.stiffness()
              << " damping=" << s.damping() << " wind=" << s.wind() << " energy=" << s.energy()
              << " max_strain=" << s.body().maxStrain() << '\n';
    if (benchmark)
        std::cout << "elapsed_ms=" << ms << " ms_per_outer_step=" << ms / (steps ? steps : 1)
                  << " steps_per_second=" << steps * 1000 / ms << '\n';
    return 0;
} catch (const std::exception &e) {
    std::cerr << "Error: " << e.what() << '\n';
    return 1;
}
