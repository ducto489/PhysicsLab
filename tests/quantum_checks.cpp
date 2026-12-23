#include "modules/quantum/QuantumSimulation.hpp"
#include <algorithm>
#include <iostream>
using namespace lab;
int main() try {
    bool ok = true;
    QuantumSimulation box("box");
    auto initial = box.wave().values();
    double maxDrift = 0;
    for (int i = 0; i < 2000; ++i) {
        box.step();
        maxDrift = std::max(maxDrift, std::abs(box.wave().norm() - 1));
    }
    double dx = box.wave().dx(), pi = std::acos(-1.0);
    double eigenvalue = (1 - std::cos(13 * pi / (initial.size() - 1))) / (dx * dx);
    Complex phase = std::exp(Complex{0, -eigenvalue * box.time()});
    double error = 0;
    for (size_t i = 0; i < initial.size(); ++i)
        error += std::norm(box.wave().values()[i] - initial[i] * phase) * dx;
    error = std::sqrt(error);
    std::cout << "Box norm drift=" << maxDrift << " discrete eigenstate L2 error=" << error << '\n';
    ok = ok && maxDrift < 1e-6 && error < 1e-6;
    QuantumSimulation free("free"), half("free", .001);
    for (int i = 0; i < 500; ++i)
        free.step();
    for (int i = 0; i < 1000; ++i)
        half.step();
    double difference = 0;
    for (size_t i = 0; i < free.wave().values().size(); ++i)
        difference += std::norm(free.wave().values()[i] - half.wave().values()[i]) * dx;
    difference = std::sqrt(difference);
    double groupVelocity = std::sin(1.5 * dx) / dx;
    double meanError = std::abs(free.wave().meanPosition() - (-12 + groupVelocity * free.time()));
    std::cout << "Free t=1 h-halving L2=" << difference << " mean position error=" << meanError
              << '\n';
    ok = ok && difference < 1e-5 && meanError < .002;
    QuantumSimulation barrier("barrier");
    for (int i = 0; i < 10000; ++i)
        barrier.step();
    auto p = barrier.probabilities();
    std::cout << "Barrier t=20: R=" << p.reflected << " B=" << p.barrier << " T=" << p.transmitted
              << " norm=" << barrier.wave().norm() << '\n';
    ok = ok && std::abs(barrier.wave().norm() - 1) < 1e-6 && p.barrier < .02 && p.reflected > .05 &&
         p.transmitted > .001 &&
         std::abs(p.reflected + p.barrier + p.transmitted - barrier.wave().norm()) < 1e-12;
    double edgeProbability = 0;
    for (size_t i = 0; i < barrier.wave().values().size(); ++i)
        if (std::abs(barrier.wave().x(i)) > 55)
            edgeProbability += std::norm(barrier.wave().values()[i]) * barrier.wave().dx();
    std::cout << "Barrier probability within 5 units of boundaries=" << edgeProbability << '\n';
    ok = ok && edgeProbability < 1e-6;
    free.reset();
    ok = ok && free.time() == 0;
    for (int i = 0; i < 500; ++i)
        free.step();
    auto repeat = free.wave().values();
    free.reset();
    for (int i = 0; i < 500; ++i)
        free.step();
    ok = ok && repeat == free.wave().values();
    bool rejected = false;
    try {
        QuantumSimulation bad("free", 0);
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    ok = ok && rejected;
    std::cout << (ok ? "PASS" : "FAIL") << '\n';
    return !ok;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
