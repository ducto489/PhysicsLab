#include "Mechanics.hpp"
#include <algorithm>
namespace lab {
static void validStep(double dt) {
    SimulationClock clock(dt);
}
Body2D::Body2D(double m, Vec2 p, Vec2 v) : mass_(m) {
    if (!std::isfinite(m) || m <= 0)
        throw std::invalid_argument("Mass must be positive and finite");
    setState(p, v);
}
void Body2D::setState(Vec2 p, Vec2 v) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(v.x) || !std::isfinite(v.y))
        throw std::runtime_error("Nonfinite mechanical state; reduce dt");
    position_ = p;
    velocity_ = v;
}
static void validAcceleration(const std::vector<Vec2> &a, size_t count) {
    if (a.size() != count)
        throw std::runtime_error("Acceleration model returned wrong dimension");
    for (auto v : a)
        if (!std::isfinite(v.x) || !std::isfinite(v.y))
            throw std::runtime_error("Nonfinite acceleration");
}
void MechanicalEuler::step(const ConservativeSystem &m, double dt, std::vector<Body2D> &b) {
    validStep(dt);
    m.accelerations(b, acceleration_);
    validAcceleration(acceleration_, b.size());
    next_ = b;
    for (size_t i = 0; i < b.size(); ++i)
        next_[i].setState(b[i].position() + b[i].velocity() * dt,
                          b[i].velocity() + acceleration_[i] * dt);
    b.swap(next_);
}
void VelocityVerlet::step(const ConservativeSystem &m, double dt, std::vector<Body2D> &b) {
    validStep(dt);
    m.accelerations(b, acceleration_);
    validAcceleration(acceleration_, b.size());
    next_ = b;
    for (size_t i = 0; i < b.size(); ++i)
        next_[i].setState(b[i].position() + b[i].velocity() * dt +
                              acceleration_[i] * (.5 * dt * dt),
                          b[i].velocity());
    m.accelerations(next_, nextAcceleration_);
    validAcceleration(nextAcceleration_, b.size());
    for (size_t i = 0; i < b.size(); ++i)
        next_[i].setState(next_[i].position(),
                          b[i].velocity() + (acceleration_[i] + nextAcceleration_[i]) * (.5 * dt));
    b.swap(next_);
}
} // namespace lab

namespace lab {
MechanicalExperiment::MechanicalExperiment(std::unique_ptr<ConservativeSystem> model,
                                           std::unique_ptr<MechanicalIntegrator> solver,
                                           std::vector<Body2D> initial, double dt)
    : model_(std::move(model)), solver_(std::move(solver)), initial_(std::move(initial)),
      clock_(dt) {
    if (!model_ || !solver_ || initial_.empty())
        throw std::invalid_argument("Mechanics requires a model, solver and bodies");
    bodies_ = initial_;
    initialEnergy_ = energy();
}
void MechanicalExperiment::step() {
    double target = clock_.next();
    next_ = bodies_;
    solver_->step(*model_, dt(), next_);
    if (next_.size() != bodies_.size())
        throw std::runtime_error("Mechanical solver changed body count");
    bodies_.swap(next_);
    clock_.commit(target);
}
void MechanicalExperiment::reset() {
    bodies_ = initial_;
    clock_.reset();
}
double MechanicalExperiment::energy() const {
    double e = model_->energy(bodies_);
    if (!std::isfinite(e))
        throw std::runtime_error("Nonfinite mechanical energy");
    return e;
}
double MechanicalExperiment::energyError() const {
    if (initialEnergy_ == 0)
        throw std::logic_error("Relative energy error is undefined for E0=0");
    return std::abs(energy() - initialEnergy_) / std::abs(initialEnergy_);
}
Vec2 MechanicalExperiment::momentum() const {
    Vec2 p{};
    for (const auto &b : bodies_)
        p += b.velocity() * b.mass();
    return p;
}
Vec2 MechanicalExperiment::centerOfMass() const {
    Vec2 p{};
    double m = 0;
    for (const auto &b : bodies_) {
        m += b.mass();
        p += b.position() * b.mass();
    }
    return p / m;
}
double MechanicalExperiment::angularMomentum() const {
    double l = 0;
    for (const auto &b : bodies_)
        l += b.mass() * cross(b.position(), b.velocity());
    return l;
}
} // namespace lab
