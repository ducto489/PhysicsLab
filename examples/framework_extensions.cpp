// An application of the public core API. This target links no preset/module library.
#include "core/PhysicsLab.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
using namespace lab;
namespace {
class DampedOscillator final : public DynamicalSystem {
  public:
    size_t dimension() const noexcept override {
        return 2;
    }
    void derivative(double, const State &y, State &out) const override {
        out[0] = y[1];
        out[1] = -4 * y[0] - .2 * y[1];
    }
};
class HarmonicTrap final : public ConservativeSystem {
  public:
    void accelerations(const std::vector<Body2D> &b, std::vector<Vec2> &out) const override {
        out.resize(b.size());
        for (size_t i = 0; i < b.size(); ++i)
            out[i] = b[i].position() * (-4);
    }
    double energy(const std::vector<Body2D> &b) const override {
        double e = 0;
        for (const auto &p : b)
            e += .5 * p.mass() * (p.velocity().squaredNorm() + 4 * p.position().squaredNorm());
        return e;
    }
};
class HorizontalDrive final : public ForceGenerator {
  public:
    void add(double t, const std::vector<Particle> &p, std::vector<Vec2> &forces) const override {
        for (size_t i = 0; i < p.size(); ++i)
            forces[i].x += p[i].mass() * (.5 + .2 * std::sin(t));
    }
};
class RightWall final : public Collider {
    double x_;

  public:
    explicit RightWall(double x) : x_(x) {}
    void resolve(Vec2 &p, Vec2 &v, double radius) const override {
        if (p.x > x_ - radius) {
            p.x = x_ - radius;
            if (v.x > 0)
                v.x = 0;
        }
    }
};
void require(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}
std::ofstream csv(const std::filesystem::path &folder, const char *name) {
    std::ofstream f;
    if (!folder.empty()) {
        f.open(folder / name);
        if (!f)
            throw std::runtime_error("Cannot write CSV");
        f << std::setprecision(17);
    }
    return f;
}
// A malformed user model must fail without committing a partial step.
class WrongAcceleration final : public ConservativeSystem {
  public:
    void accelerations(const std::vector<Body2D> &, std::vector<Vec2> &out) const override {
        out.clear();
    }
    double energy(const std::vector<Body2D> &) const override {
        return 1;
    }
};
} // namespace
int main(int argc, char **argv) try {
    std::filesystem::path folder;
    if (argc == 3 && std::string(argv[1]) == "--csv-dir") {
        folder = argv[2];
        std::filesystem::create_directories(folder);
    } else if (argc != 1)
        throw std::invalid_argument("Usage: framework_examples [--csv-dir PATH]");
    require(frameStepTarget(0, 30, 1, .005) == 0 && frameStepTarget(1, 30, 1, .005) == 6 &&
                frameStepTarget(2, 30, 1, .005) == 13 && frameStepTarget(899, 30, 1, .005) == 5993,
            "Frame schedule changed");
    OdeExperiment ode(std::make_shared<DampedOscillator>(), std::make_unique<RK4>(), {{1, 0}},
                      .002);
    auto o = csv(folder, "ode.csv");
    if (o)
        o << "time,x,v,exact\n";
    double omega = std::sqrt(3.99), maxOde = 0;
    runSteps(ode, 1000, [&](const auto &e) {
        double exact = std::exp(-.1 * e.time()) *
                       (std::cos(omega * e.time()) + .1 / omega * std::sin(omega * e.time()));
        maxOde = std::max(maxOde, std::abs(e.state()[0] - exact));
        if (o)
            o << e.time() << ',' << e.state()[0] << ',' << e.state()[1] << ',' << exact << '\n';
    });
    require(maxOde < 1e-9, "Custom ODE failed analytic comparison");
    auto repeat = ode.state();
    ode.reset();
    runSteps(ode, 1000);
    require(ode.state() == repeat, "ODE reset failed");
    std::cout << "custom_ode max_position_error=" << maxOde << '\n';

    MechanicalExperiment mechanics(std::make_unique<HarmonicTrap>(),
                                   std::make_unique<VelocityVerlet>(), {{1, {1, 0}, {0, 0}}}, .002);
    auto m = csv(folder, "mechanics.csv");
    if (m)
        m << "time,x,exact,energy_error\n";
    double maxMechanics = 0;
    runSteps(mechanics, 1000, [&](const auto &e) {
        double exact = std::cos(2 * e.time());
        maxMechanics = std::max(maxMechanics, std::abs(e.bodies()[0].position().x - exact));
        if (m)
            m << e.time() << ',' << e.bodies()[0].position().x << ',' << exact << ','
              << e.energyError() << '\n';
    });
    require(maxMechanics < 1e-5, "Custom conservative system failed analytic comparison");
    std::cout << "custom_mechanics max_position_error=" << maxMechanics << '\n';

    SpringProblem sp{
        SoftBody({Particle(1, {0, 1}, true), Particle(1, {.8, 1}), Particle(1, {.8, 1.8})},
                 {Spring(0, 1, .8, 20), Spring(1, 2, .8, 20)}),
        {},
        {},
        0,
        0};
    sp.forces.push_back(std::make_unique<HorizontalDrive>());
    sp.forces.push_back(std::make_unique<DragForce>(.1));
    sp.dampingRateBound = .1;
    sp.colliders.push_back(std::make_unique<FloorCollider>());
    sp.colliders.push_back(std::make_unique<RightWall>(.87));
    sp.colliders.push_back(std::make_unique<CircleCollider>(Vec2{-3, -3}, .1));
    SpringExperiment springs(std::move(sp), .005, 5);
    auto s = csv(folder, "springs.csv");
    if (s)
        s << "time,x,y,max_strain\n";
    double maxPenetration = 0;
    size_t contacts = 0;
    runSteps(springs, 400, [&](const auto &e) {
        for (const auto &p : e.body().particles()) {
            maxPenetration = std::max(maxPenetration, p.position().x - .85);
            if (std::abs(p.position().x - .85) < 1e-12 && !p.pinned())
                ++contacts;
        }
        const auto &p = e.body().particles()[1];
        if (s)
            s << e.time() << ',' << p.position().x << ',' << p.position().y << ','
              << e.body().maxStrain() << '\n';
    });
    require(maxPenetration < 1e-12 && contacts > 1 &&
                springs.body().particles()[0].position().x == 0,
            "Custom contacts/pin failed");
    std::cout << "custom_springs max_wall_penetration=" << maxPenetration
              << " contact_samples=" << contacts << '\n';

    MechanicalExperiment bad(std::make_unique<WrongAcceleration>(),
                             std::make_unique<VelocityVerlet>(), {{1, {1, 0}, {}}}, .01);
    bool rejected = false;
    try {
        bad.step();
    } catch (const std::runtime_error &) {
        rejected = true;
    }
    require(rejected && bad.time() == 0 && bad.bodies()[0].position().x == 1,
            "Malformed acceleration was not rolled back");
    std::cout << "extension_contracts rollback=PASS\nPASS\n";
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
