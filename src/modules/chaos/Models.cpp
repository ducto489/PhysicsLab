#include "Models.hpp"
namespace lab {
static void positive(double v) {
    if (!std::isfinite(v) || v <= 0)
        throw std::invalid_argument("Model parameters must be positive and finite");
}
SimplePendulum::SimplePendulum(double m, double l, double g) : m_(m), l_(l), g_(g) {
    positive(m);
    positive(l);
    positive(g);
}
void SimplePendulum::derivative(double, const State &y, State &d) const {
    d[0] = y[1];
    d[1] = -g_ / l_ * std::sin(y[0]);
}
double SimplePendulum::energy(const State &y) const {
    return .5 * m_ * l_ * l_ * y[1] * y[1] + m_ * g_ * l_ * (1 - std::cos(y[0]));
}
Point SimplePendulum::bob(const State &y) const {
    return {l_ * std::sin(y[0]), -l_ * std::cos(y[0])};
}
DoublePendulum::DoublePendulum(double m1, double m2, double l1, double l2, double g)
    : m1_(m1), m2_(m2), l1_(l1), l2_(l2), g_(g) {
    for (double v : {m1, m2, l1, l2, g})
        positive(v);
}
void DoublePendulum::derivative(double, const State &y, State &out) const {
    const double d = y[0] - y[1], a = (m1_ + m2_) * l1_ * l1_, b = m2_ * l1_ * l2_ * std::cos(d),
                 c = m2_ * l2_ * l2_;
    const double r1 =
        -m2_ * l1_ * l2_ * std::sin(d) * y[3] * y[3] - (m1_ + m2_) * g_ * l1_ * std::sin(y[0]);
    const double r2 = m2_ * l1_ * l2_ * std::sin(d) * y[2] * y[2] - m2_ * g_ * l2_ * std::sin(y[1]);
    const double det = a * c - b * b;
    if (!std::isfinite(det) || det <= 0)
        throw std::runtime_error("Invalid double-pendulum mass matrix");
    out[0] = y[2];
    out[1] = y[3];
    out[2] = (c * r1 - b * r2) / det;
    out[3] = (a * r2 - b * r1) / det;
}
double DoublePendulum::energy(const State &y) const {
    return .5 * (m1_ + m2_) * l1_ * l1_ * y[2] * y[2] + .5 * m2_ * l2_ * l2_ * y[3] * y[3] +
           m2_ * l1_ * l2_ * y[2] * y[3] * std::cos(y[0] - y[1]) -
           (m1_ + m2_) * g_ * l1_ * std::cos(y[0]) - m2_ * g_ * l2_ * std::cos(y[1]);
}
double DoublePendulum::energyScale() const {
    return (m1_ + m2_) * g_ * l1_ + m2_ * g_ * l2_;
}
std::array<Point, 2> DoublePendulum::bobs(const State &y) const {
    Point p{l1_ * std::sin(y[0]), -l1_ * std::cos(y[0])};
    return {p, Point{p.x + l2_ * std::sin(y[1]), p.y - l2_ * std::cos(y[1])}};
}
LorenzSystem::LorenzSystem(double s, double r, double b) : sigma_(s), rho_(r), beta_(b) {
    positive(s);
    positive(r);
    positive(b);
}
void LorenzSystem::derivative(double, const State &y, State &d) const {
    d[0] = sigma_ * (y[1] - y[0]);
    d[1] = y[0] * (rho_ - y[2]) - y[1];
    d[2] = y[0] * y[1] - beta_ * y[2];
}
} // namespace lab
