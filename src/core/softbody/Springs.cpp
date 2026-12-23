#include "Springs.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace lab {
static void nonnegative(double value, const char *name) {
    if (!std::isfinite(value) || value < 0)
        throw std::invalid_argument(std::string(name) + " must be finite and nonnegative");
}
static bool finite(Vec2 p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
}
Particle::Particle(double m, Vec2 p, bool pinned) : state_(m, p), anchor_(p), pinned_(pinned) {
    if (!std::isfinite(m) || m <= 0 || !finite(p))
        throw std::invalid_argument("Invalid particle mass/position");
}
void Particle::setState(Vec2 p, Vec2 v) {
    if (!finite(p) || !finite(v))
        throw std::runtime_error("Nonfinite spring state: reduce substep or stiffness");
    state_.setState(pinned_ ? anchor_ : p, pinned_ ? Vec2{} : v);
}
Spring::Spring(size_t first, size_t second, double rest, double k, SpringKind type)
    : a(first), b(second), restLength(rest), stiffness(k), kind(type) {
    if (a == b || !std::isfinite(rest) || rest <= 0 || !std::isfinite(k) || k <= 0)
        throw std::invalid_argument("Invalid spring endpoints/rest length/stiffness");
}
SoftBody::SoftBody(std::vector<Particle> p, std::vector<Spring> s)
    : particles_(std::move(p)), springs_(std::move(s)) {
    if (particles_.empty())
        throw std::invalid_argument("Empty soft body");
    for (const auto &spring : springs_)
        if (spring.a >= particles_.size() || spring.b >= particles_.size())
            throw std::invalid_argument("Spring endpoint outside body");
}
double SoftBody::mechanicalEnergy(double g) const {
    double e = 0;
    for (const auto &p : particles_)
        e += .5 * p.mass() * p.velocity().squaredNorm() + p.mass() * g * p.position().y;
    for (const auto &s : springs_) {
        double extension =
            (particles_[s.b].position() - particles_[s.a].position()).norm() - s.restLength;
        e += .5 * s.stiffness * extension * extension;
    }
    if (!std::isfinite(e))
        throw std::runtime_error("Nonfinite soft-body energy");
    return e;
}
double SoftBody::maxStrain() const {
    double strain = 0;
    for (const auto &s : springs_)
        strain = std::max(
            strain, std::abs((particles_[s.b].position() - particles_[s.a].position()).norm() /
                                 s.restLength -
                             1));
    return strain;
}
double SoftBody::frequencyBound() const {
    std::vector<double> sum(particles_.size(), 0);
    for (const auto &s : springs_) {
        sum[s.a] += s.stiffness;
        sum[s.b] += s.stiffness;
    }
    double bound = 0;
    for (size_t i = 0; i < sum.size(); ++i)
        if (!particles_[i].pinned())
            bound = std::max(bound, 2 * sum[i] / particles_[i].mass());
    return std::sqrt(bound);
}
GravityForce::GravityForce(double g) : gravity_(g) {
    nonnegative(g, "Gravity");
}
void GravityForce::add(double, const std::vector<Particle> &p, std::vector<Vec2> &f) const {
    for (size_t i = 0; i < p.size(); ++i)
        f[i].y -= p[i].mass() * gravity_;
}
DragForce::DragForce(double rate) : rate_(rate) {
    nonnegative(rate, "Damping rate");
}
void DragForce::add(double, const std::vector<Particle> &p, std::vector<Vec2> &f) const {
    for (size_t i = 0; i < p.size(); ++i)
        f[i] += p[i].velocity() * (-rate_ * p[i].mass());
}
WindForce::WindForce(double strength) : strength_(strength) {
    nonnegative(strength, "Wind strength");
}
void WindForce::add(double t, const std::vector<Particle> &p, std::vector<Vec2> &f) const {
    for (size_t i = 0; i < p.size(); ++i) {
        double phase = 1.4 * t + .2 * p[i].position().y;
        f[i] += Vec2{strength_ * std::sin(phase),
                     .15 * strength_ * std::sin(2 * t + .4 * p[i].position().x)} *
                p[i].mass();
    }
}
FloorCollider::FloorCollider(double h) : height_(h) {
    if (!std::isfinite(h))
        throw std::invalid_argument("Invalid floor height");
}
void FloorCollider::resolve(Vec2 &p, Vec2 &v, double radius) const {
    if (p.y < height_ + radius) {
        p.y = height_ + radius;
        if (v.y < 0)
            v.y = 0;
    }
}
CircleCollider::CircleCollider(Vec2 center, double radius) : center_(center), radius_(radius) {
    if (!finite(center) || !std::isfinite(radius) || radius <= 0)
        throw std::invalid_argument("Invalid circle collider");
}
void CircleCollider::resolve(Vec2 &p, Vec2 &v, double particleRadius) const {
    Vec2 d = p - center_;
    double l = d.norm(), r = radius_ + particleRadius;
    if (l < r) {
        Vec2 normal = l > 1e-12 ? d / l : Vec2{0, 1};
        p = center_ + normal * r;
        double inward = v.x * normal.x + v.y * normal.y;
        if (inward < 0)
            v = v - normal * inward;
    }
}
void SemiImplicitEuler::step(SoftBody &body,
                             const std::vector<std::unique_ptr<ForceGenerator>> &generators,
                             const std::vector<const Collider *> &colliders, double time, double dt,
                             int substeps, double radius) {
    if (!std::isfinite(dt) || dt <= 0 || substeps < 1 || substeps > 1000)
        throw std::invalid_argument("Invalid soft-body dt/substeps");
    if (!next_)
        next_ = std::make_unique<SoftBody>(body);
    else
        *next_ = body;
    auto &p = next_->particles_;
    forces_.resize(p.size());
    double h = dt / substeps;
    if (!std::isfinite(time) || !std::isfinite(time + dt) || time + dt <= time || h <= 0 ||
        !std::isfinite(radius) || radius < 0)
        throw std::invalid_argument("Invalid soft-body time, substep or particle radius");
    for (int step = 0; step < substeps; ++step) {
        std::fill(forces_.begin(), forces_.end(), Vec2{});
        for (const auto &generator : generators) {
            if (!generator)
                throw std::invalid_argument("Null force generator");
            generator->add(time + step * h, p, forces_);
            if (forces_.size() != p.size())
                throw std::runtime_error("Force generator resized buffer");
            for (auto f : forces_)
                if (!finite(f))
                    throw std::runtime_error("Nonfinite external force");
        }
        for (const auto &spring : next_->springs_) {
            Vec2 d = p[spring.b].position() - p[spring.a].position();
            double l = d.norm();
            if (l <= 1e-12)
                continue;
            Vec2 force = d * (spring.stiffness * (l - spring.restLength) / l);
            forces_[spring.a] += force;
            forces_[spring.b] += force * (-1);
        }
        for (size_t i = 0; i < p.size(); ++i) {
            if (p[i].pinned())
                continue;
            Vec2 velocity = p[i].velocity() + forces_[i] * (h / p[i].mass());
            Vec2 position = p[i].position() + velocity * h;
            for (const auto *collider : colliders)
                if (collider)
                    collider->resolve(position, velocity, radius);
            p[i].setState(position, velocity);
        }
    }
    // Commit only after all substeps complete; scratch body reuses its vector capacity.
    body.particles_.swap(next_->particles_);
}
} // namespace lab
