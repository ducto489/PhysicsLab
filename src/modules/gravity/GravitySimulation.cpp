#include "GravitySimulation.hpp"
#include <algorithm>
namespace lab {
GravityModel::GravityModel(double g, double eps) : g_(g), softening_(eps) {
    if (!std::isfinite(g) || g <= 0 || !std::isfinite(eps) || eps < 0)
        throw std::invalid_argument("Require positive G and nonnegative softening");
}
void GravityModel::accelerations(const std::vector<CelestialBody> &bodies,
                                 std::vector<Vec2> &out) const {
    out.assign(bodies.size(), {});
    for (size_t i = 0; i < bodies.size(); ++i)
        for (size_t j = i + 1; j < bodies.size(); ++j) {
            Vec2 d = bodies[j].position() - bodies[i].position();
            double r2 = d.squaredNorm() + softening_ * softening_;
            if (r2 <= 0 || !std::isfinite(r2))
                throw std::runtime_error("Singular or nonfinite gravity separation");
            Vec2 f = d * (g_ / (r2 * std::sqrt(r2)));
            out[i] += f * bodies[j].mass();
            out[j] += f * (-bodies[i].mass());
        }
}
double GravityModel::energy(const std::vector<CelestialBody> &b) const {
    double e = 0;
    for (size_t i = 0; i < b.size(); ++i) {
        e += .5 * b[i].mass() * b[i].velocity().squaredNorm();
        for (size_t j = i + 1; j < b.size(); ++j) {
            double r = std::sqrt((b[j].position() - b[i].position()).squaredNorm() +
                                 softening_ * softening_);
            if (r <= 0 || !std::isfinite(r))
                throw std::runtime_error("Singular gravity potential");
            e -= g_ * b[i].mass() * b[j].mass() / r;
        }
    }
    if (!std::isfinite(e))
        throw std::runtime_error("Nonfinite gravity energy");
    return e;
}
static std::vector<CelestialBody> preset(const std::string &scenario, size_t count) {
    if (scenario == "eight") {
        // Chenciner & Montgomery (2000), Fig. 1, G = 1. Initial data by C. Simó.
        const Vec2 position{.97000436, -.24308753};
        const Vec2 velocity{.466203685, .43236573};
        return {{1, position, velocity}, {1, position * -1, velocity},
                {1, {0, 0}, velocity * -2}};
    }
    if (scenario == "binary")
        return {{1, {-1, 0}, {0, -.5}}, {1, {1, 0}, {0, .5}}};
    if (scenario != "solar" && scenario != "ring")
        throw std::invalid_argument("Unknown gravity scenario: " + scenario);
    size_t n = scenario == "solar" ? 3 : count;
    if (n < 2 || n > 50)
        throw std::invalid_argument("Body count must be 2..50");
    std::vector<CelestialBody> b{{1, {0, 0}, {0, 0}}};
    for (size_t i = 1; i < n; ++i) {
        double r = scenario == "solar" ? (i == 1 ? 1 : 1.6) : .6 + .06 * i;
        double angle = scenario == "solar" ? (i - 1) * 1.7 : i * 2.399963229728653;
        double mass = scenario == "solar" ? (i == 1 ? .001 : .0003) : 1e-6;
        double c = std::cos(angle), s = std::sin(angle), v = std::sqrt(1 / r);
        b.emplace_back(mass, Vec2{r * c, r * s}, Vec2{-v * s, v * c});
    }
    Vec2 com{}, momentum{};
    double mass = 0;
    for (const auto &body : b) {
        mass += body.mass();
        com += body.position() * body.mass();
        momentum += body.velocity() * body.mass();
    }
    for (auto &body : b)
        body.setState(body.position() - com / mass, body.velocity() - momentum / mass);
    return b;
}
static std::unique_ptr<MechanicalIntegrator> solver(const std::string &method) {
    if (method == "verlet")
        return std::make_unique<VelocityVerlet>();
    if (method == "euler")
        return std::make_unique<MechanicalEuler>();
    throw std::invalid_argument("Unknown gravity method: " + method);
}
GravitySimulation::GravitySimulation(std::string scenario, std::string method, double dt,
                                     size_t count)
    : MechanicalExperiment(std::make_unique<GravityModel>(), solver(method),
                           preset(scenario, count), dt),
      scenario_(std::move(scenario)), method_(std::move(method)) {}
} // namespace lab
