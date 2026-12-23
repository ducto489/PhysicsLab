#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>
namespace lab {
// Mapping output time to fixed integration steps, independent of rendering speed.
inline std::uint64_t frameStepTarget(std::uint64_t frame, int fps, double timeScale, double dt) {
    if (fps <= 0 || !std::isfinite(timeScale) || timeScale <= 0 || !std::isfinite(dt) || dt <= 0)
        throw std::invalid_argument("Invalid frame schedule settings");
    double steps = std::floor((double(frame) / fps) * timeScale / dt + 1e-9);
    if (!std::isfinite(steps) || steps < 0 ||
        static_cast<long double>(steps) >= std::ldexp(1.0L, 64))
        throw std::overflow_error("Frame schedule exceeds step counter range");
    return static_cast<std::uint64_t>(steps);
}
} // namespace lab
