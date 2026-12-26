#include "modules/cradle/NewtonCradle.hpp"
#include "core/PhysicsLab.hpp"
#include <iostream>

using namespace lab;
int main() try {
    const auto model = std::make_shared<NewtonCradle>();
    for (std::size_t lifted : {1, 2}) {
        const State initial = model->release(lifted);
        const double energy = model->energy(initial);
        OdeExperiment sim(model, std::make_unique<RK4>(), {initial}, 0.000002);
        runSteps(sim, 350000);
        for (std::size_t i = 0; i < model->count; ++i) {
            const double angle = sim.state()[i];
            if (i >= model->count - lifted ? angle < .22 : std::abs(angle) > .08)
                throw std::runtime_error("Unexpected outgoing balls at 0.7 s");
        }
        if (std::abs(model->energy(sim.state()) / energy - 1) > 0.001)
            throw std::runtime_error("Excessive energy drift");
        sim.reset();
        if (sim.state() != initial)
            throw std::runtime_error("Reset failed");
    }
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
