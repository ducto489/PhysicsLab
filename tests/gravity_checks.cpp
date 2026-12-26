#include "modules/gravity/GravitySimulation.hpp"
#include <algorithm>
#include <iostream>
using namespace lab;
int main() try {
    const double pi = std::acos(-1.0), period = 4 * pi;
    GravitySimulation sim;
    double maxE = 0, maxR = 0, maxP = 0, maxCom = 0, maxL = 0;
    double l0 = sim.angularMomentum();
    int steps = static_cast<int>(std::round(10 * period / sim.dt()));
    for (int i = 0; i < steps; ++i) {
        sim.step();
        maxE = std::max(maxE, sim.energyError());
        maxR = std::max(maxR, std::abs(sim.bodies()[0].position().norm() - 1));
        maxP = std::max(maxP, sim.momentum().norm());
        maxCom = std::max(maxCom, sim.centerOfMass().norm());
        maxL = std::max(maxL, std::abs(sim.angularMomentum() - l0));
    }
    std::cout << "Binary 10 periods: max energy=" << maxE << " radius=" << maxR
              << " momentum=" << maxP << " COM=" << maxCom << " angular momentum=" << maxL << '\n';
    bool ok = maxE < .01 && maxR < 1e-4 && maxP < 1e-12 && maxCom < 1e-12 && maxL < 1e-10;
    auto end = sim.bodies()[0].position();
    double angle = .5 * sim.time();
    Vec2 exact{-std::cos(angle), -std::sin(angle)};
    double orbitError = (end - exact).norm();
    std::cout << "Analytic circular orbit position error=" << orbitError << '\n';
    ok = ok && orbitError < 1e-3;
    sim.reset();
    auto init = sim.bodies()[0].position();
    for (int i = 0; i < 100; ++i)
        sim.step();
    auto repeat = sim.bodies()[0].position();
    sim.reset();
    ok = ok && sim.time() == 0 && sim.bodies()[0].position().x == init.x;
    for (int i = 0; i < 100; ++i)
        sim.step();
    ok = ok && (sim.bodies()[0].position() - repeat).norm() == 0;
    GravitySimulation euler("binary", "euler");
    for (int i = 0; i < 2000; ++i)
        euler.step();
    GravitySimulation verlet;
    for (int i = 0; i < 2000; ++i)
        verlet.step();
    std::cout << "At t=10: Euler energy=" << euler.energyError()
              << " Verlet=" << verlet.energyError() << '\n';
    ok = ok && euler.energyError() > verlet.energyError() * 100;
    // Compare each labelled body at the published period, not a rounded frame time.
    const double eightPeriod = 6.32591398;
    const int samples = 6400;
    GravitySimulation eight("eight", "verlet", eightPeriod / samples);
    const auto initial = eight.bodies();
    runSteps(eight, samples);
    double closure = 0;
    ok = ok && initial.size() == 3 && initial[2].position().norm() == 0;
    for (size_t i = 0; i < initial.size(); ++i) {
        const auto &body = eight.bodies()[i];
        closure = std::max(closure, (body.position() - initial[i].position()).norm());
        ok = ok && (body.velocity() - initial[i].velocity()).norm() < 1e-4;
    }
    std::cout << "Figure-eight position error after one period=" << closure << '\n';
    ok = ok && closure < 1e-4;
    GravityModel model;
    std::vector<CelestialBody> overlap{{1, {0, 0}, {}}, {1, {0, 0}, {}}};
    std::vector<Vec2> a;
    bool rejected = false;
    try {
        model.accelerations(overlap, a);
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    ok = ok && rejected;
    GravityModel softened(1, .1);
    softened.accelerations(overlap, a);
    ok = ok && std::isfinite(softened.energy(overlap));
    for (const std::string scenario : {"solar", "ring"}) {
        GravitySimulation s(scenario);
        for (int i = 0; i < 2000; ++i)
            s.step();
        ok = ok && std::isfinite(s.energy());
    }
    std::cout << (ok ? "PASS" : "FAIL") << '\n';
    return !ok;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
