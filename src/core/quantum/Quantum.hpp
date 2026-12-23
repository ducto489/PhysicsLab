#pragma once
#include <complex>
#include <memory>
#include <string>
#include <vector>
namespace lab {
using Complex = std::complex<double>;
class Potential {
  public:
    virtual ~Potential() = default;
    virtual double value(double x) const = 0;
};
class FreePotential final : public Potential {
  public:
    double value(double) const override {
        return 0;
    }
};
class BarrierPotential final : public Potential {
    double height_, halfWidth_;

  public:
    BarrierPotential(double height = 1.5, double width = 2);
    double value(double x) const override;
};
class WaveFunction {
    std::vector<Complex> values_;
    double xmin_, dx_;
    friend class CrankNicolsonSolver;

  public:
    explicit WaveFunction(size_t points = 1024, double xmin = -60, double xmax = 60);
    void setValues(std::vector<Complex> values, bool normalize = true);
    void gaussian(double center = -12, double sigma = 2, double k = 1.5);
    void sineMode(int mode = 13);
    const std::vector<Complex> &values() const {
        return values_;
    }
    double x(size_t i) const {
        return xmin_ + i * dx_;
    }
    double dx() const {
        return dx_;
    }
    double norm() const;
    double meanPosition() const;
};
class CrankNicolsonSolver {
    std::vector<Complex> inverse_, upper_, rightDiagonal_, rhs_, next_;
    Complex leftOff_, rightOff_;
    size_t count_;
    double xmin_, dx_;

  public:
    CrankNicolsonSolver(const WaveFunction &, const Potential &, double dt);
    void step(WaveFunction &);
};
} // namespace lab
