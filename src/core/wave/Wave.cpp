#include "Wave.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace lab {
Grid2D::Grid2D(size_t n, double length) : n_(n), length_(length) {
    if (n < 16 || n > 512 || !std::isfinite(length) || length <= 0)
        throw std::invalid_argument("Require 16..512 grid points and positive finite length");
    h_ = length / (n - 1);
    if (!std::isfinite(h_) || h_ <= 0)
        throw std::invalid_argument("Invalid wave grid spacing");
}
HarmonicSource::HarmonicSource(std::vector<size_t> nodes, double amplitude, double frequency)
    : nodes_(std::move(nodes)), amplitude_(amplitude), frequency_(frequency) {
    if (!std::isfinite(amplitude) || !std::isfinite(frequency) || frequency <= 0)
        throw std::invalid_argument("Invalid harmonic source");
}
void HarmonicSource::apply(double t, const Grid2D &grid, const std::vector<unsigned char> &mask,
                           std::vector<double> &u) const {
    if (u.size() != grid.size() * grid.size() || mask.size() != u.size() || !std::isfinite(t))
        throw std::invalid_argument("Invalid harmonic-source buffers or time");
    double value = amplitude_ * std::sin(2 * std::acos(-1.0) * frequency_ * t);
    for (size_t i : nodes_) {
        if (i >= u.size())
            throw std::invalid_argument("Source node outside grid");
        size_t x = i % grid.size(), y = i / grid.size();
        if (x && y && x + 1 < grid.size() && y + 1 < grid.size() && !mask[i])
            u[i] = value;
    }
}
static void validateField(const Grid2D &g, const std::vector<unsigned char> &mask,
                          const std::vector<double> &u) {
    size_t n = g.size();
    if (u.size() != n * n)
        throw std::runtime_error("Source resized wave buffer");
    for (size_t j = 0; j < n; ++j)
        for (size_t i = 0; i < n; ++i) {
            size_t k = g.index(i, j);
            if (!std::isfinite(u[k]))
                throw std::runtime_error("Nonfinite wave field");
            if ((i == 0 || j == 0 || i + 1 == n || j + 1 == n || mask[k]) && u[k] != 0)
                throw std::runtime_error("Source changed a fixed boundary");
        }
}
static double laplacian(const std::vector<double> &u, size_t k, size_t n) {
    return u[k - 1] + u[k + 1] + u[k - n] + u[k + n] - 4 * u[k];
}
WaveSolver::WaveSolver(const Grid2D &g, double c, double dt,
                       const std::vector<double> &displacement, const std::vector<double> &velocity,
                       const std::vector<unsigned char> &mask, const WaveSource &source)
    : dt_(dt), spacing_(g.spacing()), count_(g.size()), previous_(displacement),
      current_(displacement), next_(displacement.size(), 0) {
    double ratio = c * dt / g.spacing();
    if (!std::isfinite(c) || c <= 0 || !std::isfinite(dt) || dt <= 0 || !std::isfinite(ratio) ||
        ratio <= 0 || ratio > 1 / std::sqrt(2.0))
        throw std::invalid_argument("Wave CFL requires 0 < c*dt/h <= 1/sqrt(2)");
    ratioSquared_ = ratio * ratio;
    size_t n = g.size();
    if (displacement.size() != n * n || velocity.size() != n * n || mask.size() != n * n)
        throw std::invalid_argument("Wave buffer dimension mismatch");
    for (size_t k = 0; k < displacement.size(); ++k)
        if (!std::isfinite(displacement[k]) || !std::isfinite(velocity[k]))
            throw std::invalid_argument("Nonfinite initial wave state");
    for (size_t j = 0; j < n; ++j)
        for (size_t i = 0; i < n; ++i) {
            size_t k = g.index(i, j);
            if (i == 0 || j == 0 || i + 1 == n || j + 1 == n || mask[k])
                current_[k] = previous_[k] = 0;
        }
    source.apply(0, g, mask, current_);
    validateField(g, mask, current_);
    // Taylor initialization of the previous layer, including initial velocity.
    for (size_t j = 1; j + 1 < n; ++j)
        for (size_t i = 1; i + 1 < n; ++i) {
            size_t k = g.index(i, j);
            if (!mask[k])
                previous_[k] =
                    current_[k] - dt * velocity[k] + .5 * ratioSquared_ * laplacian(current_, k, n);
        }
    source.apply(-dt, g, mask, previous_);
    validateField(g, mask, previous_);
}
void WaveSolver::step(const Grid2D &g, const std::vector<unsigned char> &mask,
                      const WaveSource &source, double t) {
    size_t n = g.size();
    if (n != count_ || g.spacing() != spacing_ || mask.size() != current_.size() ||
        !std::isfinite(t))
        throw std::invalid_argument("Wave grid/mask changed or invalid time");
    next_.assign(current_.size(), 0);
    for (size_t j = 1; j + 1 < n; ++j)
        for (size_t i = 1; i + 1 < n; ++i) {
            size_t k = g.index(i, j);
            next_[k] = mask[k] ? 0
                               : 2 * current_[k] - previous_[k] +
                                     ratioSquared_ * laplacian(current_, k, n);
        }
    source.apply(t, g, mask, next_);
    validateField(g, mask, next_);
    for (double v : next_)
        if (!std::isfinite(v))
            throw std::runtime_error("Nonfinite wave state");
    previous_.swap(current_);
    current_.swap(next_);
}
} // namespace lab
