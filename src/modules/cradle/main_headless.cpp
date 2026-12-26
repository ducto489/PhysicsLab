#include "NewtonCradle.hpp"
#include "core/PhysicsLab.hpp"
#include <iostream>

using namespace lab;
int main(int argc, char **argv) try {
    if (argc != 3 || (std::string(argv[1]) != "1" && std::string(argv[1]) != "2") || !*argv[2])
        throw std::invalid_argument("Usage: cradle_cli 1|2 output.csv");
    const auto model = std::make_shared<NewtonCradle>();
    const auto initial = model->release(std::stoi(argv[1]));
    // Integrate at 2 microseconds to resolve contacts. Save samples every millisecond.
    OdeExperiment sim(model, std::make_unique<RK4>(), {initial}, 0.000002);
    CsvWriter writer(argv[2], "time,theta1,theta2,theta3,theta4,theta5,"
                             "omega1,omega2,omega3,omega4,omega5,energy");
    std::size_t index = 0;
    runSteps(sim, 3000000, [&](const OdeExperiment &current) {
        if (index++ % 500 != 0)
            return;
        writer.sample([&](std::ostream &out) {
            out << current.time();
            for (double x : current.state())
                out << ',' << x;
            out << ',' << model->energy(current.state()) << '\n';
        });
    });
    writer.close();
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
