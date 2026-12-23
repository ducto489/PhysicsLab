#include "Integrator.hpp"
namespace lab {
static void validate(const DynamicalSystem &m, double t, double h, const State &y) {
    if (y.size() != m.dimension() || !std::isfinite(t) || !std::isfinite(h) || h <= 0)
        throw std::invalid_argument("Invalid dimension, time or dt");
    if (!std::isfinite(t + h) || t + h <= t)
        throw std::invalid_argument("Time step cannot advance finite simulation time");
    finite(y);
}
static void validDerivative(const State &d, size_t n) {
    if (d.size() != n)
        throw std::runtime_error("Derivative returned wrong dimension");
    finite(d);
}
void Euler::step(const DynamicalSystem &m, double t, double h, State &y) {
    validate(m, t, h, y);
    k.resize(y.size());
    next.resize(y.size());
    m.derivative(t, y, k);
    validDerivative(k, y.size());
    for (size_t i = 0; i < y.size(); ++i)
        next[i] = y[i] + h * k[i];
    finite(next);
    y.swap(next);
}
void RK4::step(const DynamicalSystem &m, double t, double h, State &y) {
    validate(m, t, h, y);
    auto n = y.size();
    k1.resize(n);
    k2.resize(n);
    k3.resize(n);
    k4.resize(n);
    tmp.resize(n);
    next.resize(n);
    m.derivative(t, y, k1);
    validDerivative(k1, n);
    for (size_t i = 0; i < n; ++i)
        tmp[i] = y[i] + h * k1[i] / 2;
    finite(tmp);
    m.derivative(t + h / 2, tmp, k2);
    validDerivative(k2, n);
    for (size_t i = 0; i < n; ++i)
        tmp[i] = y[i] + h * k2[i] / 2;
    finite(tmp);
    m.derivative(t + h / 2, tmp, k3);
    validDerivative(k3, n);
    for (size_t i = 0; i < n; ++i)
        tmp[i] = y[i] + h * k3[i];
    finite(tmp);
    m.derivative(t + h, tmp, k4);
    validDerivative(k4, n);
    for (size_t i = 0; i < n; ++i)
        next[i] = y[i] + h * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]) / 6;
    finite(next);
    y.swap(next);
}
} // namespace lab
