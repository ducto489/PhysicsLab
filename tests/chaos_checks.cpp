#include "core/ode/Integrator.hpp"
#include "modules/chaos/ChaosSimulation.hpp"
#include <algorithm>
#include <iostream>
using namespace lab;
struct Exponential : DynamicalSystem {
    size_t dimension() const noexcept override {
        return 1;
    }
    void derivative(double, const State &y, State &d) const override {
        d[0] = y[0];
    }
};
int main() {
    Exponential m;
    RK4 r;
    Euler e;
    auto error = [&](Integrator &s, int n) {
        State y{1};
        for (int i = 0; i < n; ++i)
            s.step(m, double(i) / n, 1.0 / n, y);
        return std::abs(y[0] - std::exp(1.0));
    };
    double a = error(r, 10), b = error(r, 20), c = error(e, 10);
    std::cout << "RK4 errors " << a << " " << b << " Euler " << c << '\n';
    bool ok = a < 1e-5 && b < a / 12 && c > a;
    SimplePendulum pendulum;
    State rest{0, 0};
    for (int i = 0; i < 1000; ++i)
        r.step(pendulum, i * .005, .005, rest);
    ok = ok && rest == State({0, 0});
    State y{.1, 0};
    double last = .1, first = -1, period = 0;
    for (int i = 1; i <= 1500; ++i) {
        r.step(pendulum, (i - 1) * .005, .005, y);
        if (last > 0 && y[0] <= 0) {
            double t = (i - 1) * .005 + .005 * last / (last - y[0]);
            if (first < 0)
                first = t;
            else {
                period = t - first;
                break;
            }
        }
        last = y[0];
    }
    double analytic = 2 * std::acos(-1.0) / std::sqrt(9.81);
    std::cout << "Period measured=" << period << " small-angle=" << analytic << '\n';
    ok = ok && std::abs(period / analytic - 1) < .01;
    double maxError = 0, maxSep = 0;
    ChaosSimulation dp("double");
    for (int i = 0; i < 2000; ++i) {
        dp.step();
        maxError = std::max({maxError, dp.energyError(), dp.energyError(true)});
        maxSep = std::max(maxSep, dp.separation());
    }
    std::cout << "Double 10s max scaled drift=" << maxError << " max separation=" << maxSep << '\n';
    ok = ok && maxError < 1e-3;
    for (int i = 0; i < 4000; ++i) {
        dp.step();
        maxSep = std::max(maxSep, dp.separation());
    }
    std::cout << "Double 30s max separation=" << maxSep << '\n';
    ok = ok && maxSep > 1;
    ChaosSimulation dpFine("double", "rk4", .0025);
    double fineSep = 0;
    for (int i = 0; i < 12000; ++i) {
        dpFine.step();
        fineSep = std::max(fineSep, dpFine.separation());
    }
    std::cout << "Double h=.0025 30s max separation=" << fineSep << '\n';
    ok = ok && fineSep > 1;
    LorenzSystem lorenz;
    State origin{0, 0, 0}, derivative(3);
    lorenz.derivative(0, origin, derivative);
    ok = ok && origin == derivative;
    ChaosSimulation coarse("lorenz"), fine("lorenz", "rk4", .0025);
    for (int i = 0; i < 200; ++i)
        coarse.step();
    for (int i = 0; i < 400; ++i)
        fine.step();
    double difference = 0;
    for (size_t i = 0; i < 3; ++i)
        difference = std::max(difference, std::abs(coarse.state()[i] - fine.state()[i]));
    std::cout << "Lorenz t=1 h-halving max difference=" << difference << '\n';
    ok = ok && difference < 1e-3;
    for (int i = 0; i < 5800; ++i)
        coarse.step();
    finite(coarse.state());
    for (const std::string scenario : {"simple", "double", "lorenz"}) {
        ChaosSimulation sim(scenario);
        auto initial = sim.state();
        for (int i = 0; i < 100; ++i)
            sim.step();
        auto repeat = sim.state();
        auto repeatB = sim.secondState();
        sim.reset();
        ok = ok && sim.time() == 0 && sim.state() == initial;
        for (int i = 0; i < 100; ++i)
            sim.step();
        ok = ok && sim.state() == repeat && sim.secondState() == repeatB;
    }
    bool rejected = false;
    try {
        DoublePendulum bad(0);
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    ok = ok && rejected;
    rejected = false;
    try {
        ChaosSimulation bad("simple", "rk4", 0);
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    ok = ok && rejected;
    std::cout << (ok ? "PASS" : "FAIL") << '\n';
    return !ok;
}
