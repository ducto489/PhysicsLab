#include "modules/softbody/SoftSimulation.hpp"
#include <algorithm>
#include <iostream>
using namespace lab;
int main() try {
    bool ok = true;
    SoftSimulation oscillator("spring");
    double previous = .2, first = -1, period = 0, maxEnergy = 0, e0 = oscillator.energy();
    for (int i = 0; i < 1000; ++i) {
        oscillator.step();
        double x = oscillator.body().particles()[1].position().x;
        maxEnergy = std::max(maxEnergy, std::abs(oscillator.energy() / e0 - 1));
        if (previous > 0 && x <= 0) {
            double crossing =
                oscillator.time() - oscillator.dt() + oscillator.dt() * previous / (previous - x);
            if (first < 0)
                first = crossing;
            else if (period == 0)
                period = crossing - first;
        }
        previous = x;
    }
    double analytic = 2 * std::acos(-1.0) / std::sqrt(40.0);
    std::cout << "Spring period=" << period << " analytic=" << analytic
              << " maximum energy error=" << maxEnergy << '\n';
    ok = ok && std::abs(period / analytic - 1) < .01 && maxEnergy < .02;
    SoftSimulation coarse("spring"), fine("spring", .005, 16, 10);
    for (int i = 0; i < 80; ++i) {
        coarse.step();
        fine.step();
    }
    double exact = .2 * std::cos(std::sqrt(40.0) * .4);
    double error = std::abs(coarse.body().particles()[1].position().x - exact),
           fineError = std::abs(fine.body().particles()[1].position().x - exact);
    std::cout << "Spring t=.4 error=" << error << " half-substep=" << fineError << '\n';
    ok = ok && fineError < error / 1.5;
    SoftSimulation damped("spring", .005, 16, 5, 40, 2, 0);
    for (int i = 0; i < 2000; ++i)
        damped.step();
    std::cout << "Damped spring energy ratio at t=10=" << damped.energy() / e0 << '\n';
    ok = ok && damped.energy() / e0 < .01;
    for (const std::string scenario : {"rope", "cloth"}) {
        SoftSimulation s(scenario);
        auto initial = s.body().particles();
        double penetration = 0, pinError = 0, maxStrain = 0;
        size_t circleContacts = 0, floorContacts = 0;
        for (int step = 0; step < 4000; ++step) {
            s.step();
            maxStrain = std::max(maxStrain, s.body().maxStrain());
            for (size_t i = 0; i < initial.size(); ++i) {
                const auto &p = s.body().particles()[i];
                if (p.pinned()) {
                    pinError = std::max(pinError, (p.position() - initial[i].position()).norm() +
                                                      p.velocity().norm());
                    continue;
                }
                if (std::abs((p.position() - s.circle().center()).norm() - s.circle().radius() -
                             s.radius()) < 1e-10)
                    ++circleContacts;
                if (std::abs(p.position().y - s.radius()) < 1e-10)
                    ++floorContacts;
                penetration = std::max({penetration, s.radius() - p.position().y,
                                        s.circle().radius() + s.radius() -
                                            (p.position() - s.circle().center()).norm()});
            }
        }
        std::cout << scenario << " t=20 pin error=" << pinError
                  << " max penetration=" << penetration << " max strain=" << maxStrain
                  << " energy=" << s.energy() << " circle contacts=" << circleContacts
                  << " floor contacts=" << floorContacts << '\n';
        ok = ok && pinError == 0 && penetration < 1e-12 && std::isfinite(s.energy());
        if (scenario == "cloth")
            ok = ok && circleContacts > 0;
        s.reset();
        ok = ok && s.time() == 0;
        for (int i = 0; i < 20; ++i)
            s.step();
        auto repeat = s.body().particles();
        s.reset();
        for (int i = 0; i < 20; ++i)
            s.step();
        for (size_t i = 0; i < repeat.size(); ++i)
            ok = ok && (repeat[i].position() - s.body().particles()[i].position()).norm() == 0;
    }
    FloorCollider floor;
    CircleCollider circle;
    Vec2 p{0, -1}, v{2, -3};
    floor.resolve(p, v, .02);
    ok = ok && p.y == .02 && v.y == 0 && v.x == 2;
    p = circle.center();
    v = {0, -2};
    circle.resolve(p, v, .02);
    ok = ok && std::abs((p - circle.center()).norm() - .62) < 1e-12 && v.y == 0;
    // Degenerate zero-length spring is deliberately skipped, never divided by zero.
    SoftBody collapsed({Particle(1, {0, 0}), Particle(1, {0, 0})}, {Spring(0, 1, 1, 40)});
    SemiImplicitEuler solver;
    std::vector<std::unique_ptr<ForceGenerator>> forces;
    solver.step(collapsed, forces, {nullptr, nullptr}, 0, .001, 1, .02);
    ok = ok && std::isfinite(collapsed.mechanicalEnergy(0));
    bool rejected = false;
    try {
        SoftSimulation bad("cloth", .005, 16, 1);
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
