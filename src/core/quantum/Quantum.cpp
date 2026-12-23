#include "Quantum.hpp"
#include <cmath>
#include <stdexcept>
namespace lab {
BarrierPotential::BarrierPotential(double h, double w) : height_(h), halfWidth_(w / 2) {
    if (!std::isfinite(h) || h < 0 || !std::isfinite(w) || w <= 0)
        throw std::invalid_argument("Invalid barrier height/width");
}
double BarrierPotential::value(double x) const {
    return std::abs(x) <= halfWidth_ ? height_ : 0;
}
WaveFunction::WaveFunction(size_t n, double xmin, double xmax) : xmin_(xmin) {
    if (n < 64 || n > 4096 || !std::isfinite(xmin) || !std::isfinite(xmax) || xmax <= xmin)
        throw std::invalid_argument("Require 64..4096 points and finite increasing bounds");
    dx_ = (xmax - xmin) / (n - 1);
    if (!std::isfinite(dx_) || dx_ <= 0)
        throw std::invalid_argument("Invalid quantum grid spacing");
    values_.resize(n);
}
void WaveFunction::setValues(std::vector<Complex> values, bool normalize) {
    if (values.size() != values_.size() || values.front() != Complex{} ||
        values.back() != Complex{})
        throw std::invalid_argument("Initial wave requires matching grid and zero endpoints");
    double norm = 0;
    for (auto v : values) {
        if (!std::isfinite(v.real()) || !std::isfinite(v.imag()))
            throw std::invalid_argument("Nonfinite amplitude");
        norm += std::norm(v) * dx_;
    }
    if (!std::isfinite(norm) || norm <= 0)
        throw std::invalid_argument("Initial wave must have positive finite norm");
    if (normalize)
        for (auto &v : values)
            v /= std::sqrt(norm);
    values_.swap(values);
}
void WaveFunction::gaussian(double c, double sigma, double k) {
    if (!std::isfinite(c) || !std::isfinite(sigma) || sigma <= 0 || !std::isfinite(k))
        throw std::invalid_argument("Invalid Gaussian parameters");
    for (size_t i = 0; i < values_.size(); ++i) {
        double d = x(i) - c;
        values_[i] = std::exp(Complex{-d * d / (4 * sigma * sigma), k * x(i)});
    }
    values_.front() = values_.back() = 0;
    double scale = std::sqrt(norm());
    if (!std::isfinite(scale) || scale <= 0)
        throw std::runtime_error("Cannot normalize initial Gaussian");
    for (auto &v : values_)
        v /= scale;
}
void WaveFunction::sineMode(int mode) {
    if (mode < 1 || size_t(mode) >= values_.size() - 1)
        throw std::invalid_argument("Invalid box mode");
    double pi = std::acos(-1.0), length = dx_ * (values_.size() - 1);
    for (size_t i = 0; i < values_.size(); ++i)
        values_[i] = std::sqrt(2 / length) * std::sin(mode * pi * i / (values_.size() - 1));
    values_.front() = values_.back() = 0;
}
double WaveFunction::norm() const {
    double sum = 0;
    for (auto v : values_)
        sum += std::norm(v);
    return sum * dx_;
}
double WaveFunction::meanPosition() const {
    double sum = 0;
    for (size_t i = 0; i < values_.size(); ++i)
        sum += x(i) * std::norm(values_[i]);
    return sum * dx_;
}
CrankNicolsonSolver::CrankNicolsonSolver(const WaveFunction &w, const Potential &p, double dt)
    : count_(w.values().size()), xmin_(w.x(0)), dx_(w.dx()) {
    if (!std::isfinite(dt) || dt <= 0)
        throw std::invalid_argument("dt must be positive and finite");
    inverse_.resize(count_);
    upper_.resize(count_);
    rightDiagonal_.resize(count_);
    rhs_.resize(count_);
    next_.resize(count_);
    double inverseDx2 = 1 / (w.dx() * w.dx());
    leftOff_ = Complex{0, -dt * inverseDx2 / 4};
    rightOff_ = -leftOff_;
    for (size_t i = 1; i + 1 < count_; ++i) {
        double diagonal = inverseDx2 + p.value(w.x(i));
        Complex left{1, dt * diagonal / 2};
        rightDiagonal_[i] = {1, -dt * diagonal / 2};
        Complex denominator = left - leftOff_ * upper_[i - 1];
        if (!std::isfinite(std::abs(denominator)) || std::abs(denominator) < 1e-14)
            throw std::runtime_error("Invalid Thomas denominator");
        inverse_[i] = 1.0 / denominator;
        upper_[i] = leftOff_ * inverse_[i];
    }
}
void CrankNicolsonSolver::step(WaveFunction &w) {
    if (w.values_.size() != count_ || w.x(0) != xmin_ || w.dx() != dx_)
        throw std::invalid_argument("CN wave grid changed; rebuild solver for the new grid");
    for (size_t i = 1; i + 1 < count_; ++i) {
        Complex b =
            rightDiagonal_[i] * w.values_[i] + rightOff_ * (w.values_[i - 1] + w.values_[i + 1]);
        rhs_[i] = (b - leftOff_ * rhs_[i - 1]) * inverse_[i];
    }
    next_.front() = next_.back() = 0;
    for (size_t i = count_ - 2; i > 0; --i) {
        next_[i] = rhs_[i] - upper_[i] * next_[i + 1];
        if (!std::isfinite(next_[i].real()) || !std::isfinite(next_[i].imag()))
            throw std::runtime_error("Nonfinite quantum state");
    }
    w.values_.swap(next_);
}
} // namespace lab
