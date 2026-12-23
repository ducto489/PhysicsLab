#pragma once
#include "core/mechanics/Mechanics.hpp"
#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>
namespace lab {
class Particle {
    Body2D state_;
    Vec2 anchor_;
    bool pinned_;

  public:
    Particle(double mass, Vec2 position, bool pinned = false);
    double mass() const {
        return state_.mass();
    }
    Vec2 position() const {
        return state_.position();
    }
    Vec2 velocity() const {
        return state_.velocity();
    }
    bool pinned() const {
        return pinned_;
    }
    void setState(Vec2 position, Vec2 velocity);
};
enum class SpringKind { Structural, Shear, Bend };
struct Spring {
    size_t a, b;
    double restLength, stiffness;
    SpringKind kind;
    Spring(size_t a, size_t b, double rest, double k, SpringKind kind = SpringKind::Structural);
};
class SoftBody {
    std::vector<Particle> particles_;
    std::vector<Spring> springs_;
    friend class SemiImplicitEuler;

  public:
    SoftBody(std::vector<Particle>, std::vector<Spring>);
    const std::vector<Particle> &particles() const {
        return particles_;
    }
    const std::vector<Spring> &springs() const {
        return springs_;
    }
    double mechanicalEnergy(double gravity) const;
    double maxStrain() const;
    double frequencyBound() const;
};
class ForceGenerator {
  public:
    virtual ~ForceGenerator() = default;
    virtual void add(double time, const std::vector<Particle> &,
                     std::vector<Vec2> &forces) const = 0;
};
class GravityForce final : public ForceGenerator {
    double gravity_;

  public:
    explicit GravityForce(double g);
    void add(double, const std::vector<Particle> &, std::vector<Vec2> &) const override;
};
class DragForce final : public ForceGenerator {
    double rate_;

  public:
    explicit DragForce(double rate);
    void add(double, const std::vector<Particle> &, std::vector<Vec2> &) const override;
};
class WindForce final : public ForceGenerator {
    double strength_;

  public:
    explicit WindForce(double strength);
    void add(double, const std::vector<Particle> &, std::vector<Vec2> &) const override;
};
class Collider {
  public:
    virtual ~Collider() = default;
    virtual void resolve(Vec2 &position, Vec2 &velocity, double particleRadius) const = 0;
};
class FloorCollider final : public Collider {
    double height_;

  public:
    explicit FloorCollider(double height = 0);
    void resolve(Vec2 &, Vec2 &, double) const override;
    double height() const {
        return height_;
    }
};
class CircleCollider final : public Collider {
    Vec2 center_;
    double radius_;

  public:
    CircleCollider(Vec2 center = {0, .7}, double radius = .6);
    void resolve(Vec2 &, Vec2 &, double) const override;
    Vec2 center() const {
        return center_;
    }
    double radius() const {
        return radius_;
    }
};
class SemiImplicitEuler {
    std::vector<Vec2> forces_;
    std::unique_ptr<SoftBody> next_;

  public:
    void step(SoftBody &, const std::vector<std::unique_ptr<ForceGenerator>> &,
              const std::vector<const Collider *> &, double time, double dt, int substeps,
              double particleRadius);
};
} // namespace lab
