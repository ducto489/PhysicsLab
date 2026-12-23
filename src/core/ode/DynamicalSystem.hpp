#pragma once
#include <cmath>
#include <stdexcept>
#include <vector>
namespace lab {
using State = std::vector<double>;
inline void finite(const State &y) {
    for (double v : y)
        if (!std::isfinite(v))
            throw std::runtime_error("Nonfinite ODE state: check model and timestep");
}
class DynamicalSystem {
  public:
    virtual ~DynamicalSystem() = default;
    virtual std::size_t dimension() const noexcept = 0;
    // Input and pre-sized output must be distinct buffers of dimension() elements.
    virtual void derivative(double t, const State &y, State &out) const = 0;
};
} // namespace lab
