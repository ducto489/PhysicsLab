#include "GravitySimulation.hpp"
#include "core/experiment/CsvWriter.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
using namespace lab;
int main(int argc, char **argv) try {
    std::string scenario = "eight", method = "verlet", csv;
    double dt = .005;
    long long steps = 2000;
    size_t count = 3;
    bool benchmark = false;
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        if (k == "--help") {
            std::cout << "gravity_cli --scenario eight|binary|solar|ring --method verlet|euler --dt .005 "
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
    GravitySimulation sim(scenario, method, dt, count);
    CsvWriter writer(csv, "time,body,mass,x,y,vx,vy,energy,angular_momentum");
    auto start = std::chrono::steady_clock::now();
    runSteps(sim, steps, [&](const GravitySimulation &current) {
        writer.sample([&](std::ostream &out) {
            const double energy = current.energy();
            const double momentum = current.angularMomentum();
            for (size_t i = 0; i < current.bodies().size(); ++i) {
                const auto &body = current.bodies()[i];
                out << current.time() << ',' << i << ',' << body.mass() << ','
                    << body.position().x << ',' << body.position().y << ','
                    << body.velocity().x << ',' << body.velocity().y << ','
                    << energy << ',' << momentum << '\n';
            }
        });
    });
    writer.close();
    double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    std::cout << std::setprecision(10) << scenario << " " << method
              << " bodies=" << sim.bodies().size() << " steps=" << steps << " time=" << sim.time()
              << " energy_error=" << sim.energyError() << " momentum=" << sim.momentum().norm()
              << " COM=" << sim.centerOfMass().norm() << '\n';
    if (benchmark)
        std::cout << "elapsed_ms=" << ms << " steps_per_second=" << steps * 1000 / ms
                  << " csv=" << (!csv.empty()) << '\n';
    return 0;
} catch (const std::exception &e) {
    std::cerr << "Error: " << e.what() << '\n';
    return 1;
}
