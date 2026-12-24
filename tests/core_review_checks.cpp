#include "core/ode/Integrator.hpp"
#include "modules/chaos/ChaosSimulation.hpp"
#include "modules/chaos/Models.hpp"
#include "modules/gravity/GravitySimulation.hpp"
#include "modules/softbody/SoftSimulation.hpp"
#include <iostream>
#include <limits>
using namespace lab;
namespace {
int failures = 0;
void check(bool ok, const char *message) {
    if (!ok) {
        std::cerr << "FAIL: " << message << '\n';
        ++failures;
    }
}
template <class F> void rejects(F f, const char *message) {
    bool rejected = false;
    try {
        f();
    } catch (const std::exception &) {
        rejected = true;
    }
    check(rejected, message);
}
struct Exponential : DynamicalSystem {
    size_t dimension() const noexcept override {
        return 1;
    }
    void derivative(double, const State &y, State &out) const override {
        out[0] = y[0];
    }
};
struct InvalidForce : ForceGenerator {
    void add(double, const std::vector<Particle> &, std::vector<Vec2> &f) const override {
        f[0].x = std::numeric_limits<double>::infinity();
    }
};
} // namespace
int main() try {
    // ChaosLab: independently differentiate the mechanical energy along the ODE.
    DoublePendulum pendulum(1.3, .7, 1.1, .8, 9.81);
    State y{.7, -1.2, 1.4, -.9}, d(4), plus = y, minus = y;
    pendulum.derivative(0, y, d);
    double epsilon = 1e-6;
    for (size_t i = 0; i < y.size(); ++i) {
        plus[i] += epsilon * d[i];
        minus[i] -= epsilon * d[i];
    }
    double rate = (pendulum.energy(plus) - pendulum.energy(minus)) / (2 * epsilon);
    std::cout << "Unequal double pendulum dE/dt=" << rate << '\n';
    check(std::abs(rate) < 1e-7, "double pendulum acceleration conserves energy instantaneously");
    Exponential exponential;
    RK4 rk;
    State state{1};
    rejects([&] { rk.step(exponential, 1e20, .005, state); },
            "RK4 rejects time that cannot advance");
    check(state == State{1}, "failed RK4 leaves input unchanged");
    ChaosSimulation simple("simple"), lorenz("lorenz");
    rejects([&] { simple.bobs(); }, "simple pendulum cannot index double-pendulum state");
    rejects([&] { lorenz.bobs(); }, "Lorenz cannot index double-pendulum state");
    rejects([&] { simple.energy(true); }, "simple pendulum has no second trajectory");
    // GravLab: force must match the gradient of the same softened potential.
    GravityModel gravity(1.7, .2);
    std::vector<CelestialBody> bodies{{2, {-.4, .2}, {}}, {3, {1.2, -.7}, {}}};
    std::vector<Vec2> acceleration;
    gravity.accelerations(bodies, acceleration);
    check((acceleration[0] * 2 + acceleration[1] * 3).norm() < 1e-13,
          "unequal masses obey action/reaction");
    auto bp = bodies, bm = bodies;
    bp[0].setState(bodies[0].position() + Vec2{epsilon, 0}, {});
    bm[0].setState(bodies[0].position() - Vec2{epsilon, 0}, {});
    double force = -(gravity.energy(bp) - gravity.energy(bm)) / (2 * epsilon);
    check(std::abs(force - 2 * acceleration[0].x) < 1e-8, "softened force/potential consistency");
    // SoftLab: internal spring impulses preserve total momentum for unequal masses.
    SoftBody body({Particle(2, {0, 0}), Particle(3, {1.2, 0})}, {Spring(0, 1, 1, 40)});
    SemiImplicitEuler semi;
    std::vector<std::unique_ptr<ForceGenerator>> forces;
    for (int i = 0; i < 100; ++i)
        semi.step(body, forces, {nullptr, nullptr}, i * .001, .001, 1, 0);
    Vec2 momentum{};
    for (const auto &p : body.particles())
        momentum += p.velocity() * p.mass();
    check(momentum.norm() < 1e-12, "spring-only body conserves momentum");
    Vec2 position = body.particles()[0].position();
    forces.push_back(std::make_unique<InvalidForce>());
    rejects([&] { semi.step(body, forces, {nullptr, nullptr}, .1, .001, 1, 0); },
            "soft solver rejects infinite force");
    check((body.particles()[0].position() - position).norm() == 0, "failed soft step is atomic");
    rejects([&] { semi.step(body, forces, {nullptr, nullptr}, .1, .001, 1, -1); },
            "soft solver rejects negative radius");
    std::cout << (failures ? "FAIL" : "PASS") << '\n';
    return failures != 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
