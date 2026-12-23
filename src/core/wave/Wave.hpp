#pragma once
#include <memory>
#include <string>
#include <vector>
namespace lab {
class Grid2D {
    size_t n_;
    double length_, h_;

  public:
    explicit Grid2D(size_t n = 128, double length = 10);
    size_t size() const {
        return n_;
    }
    size_t index(size_t x, size_t y) const {
        return y * n_ + x;
    }
    double coordinate(size_t i) const {
        return i * h_;
    }
    double spacing() const {
        return h_;
    }
    double length() const {
        return length_;
    }
};
class WaveSource {
  public:
    virtual ~WaveSource() = default;
    virtual void apply(double t, const Grid2D &, const std::vector<unsigned char> &mask,
                       std::vector<double> &) const = 0;
};
class NoSource final : public WaveSource {
  public:
    void apply(double, const Grid2D &, const std::vector<unsigned char> &,
               std::vector<double> &) const override {}
};
class HarmonicSource final : public WaveSource {
    std::vector<size_t> nodes_;
    double amplitude_, frequency_;

  public:
    HarmonicSource(std::vector<size_t> nodes, double amplitude = .4, double frequency = 2.0 / 3.0);
    void apply(double, const Grid2D &, const std::vector<unsigned char> &,
               std::vector<double> &) const override;
};
class WaveSolver {
    double ratioSquared_, dt_, spacing_;
    size_t count_;
    std::vector<double> previous_, current_, next_;

  public:
    WaveSolver(const Grid2D &, double c, double dt, const std::vector<double> &displacement,
               const std::vector<double> &velocity, const std::vector<unsigned char> &mask,
               const WaveSource &source);
    void step(const Grid2D &, const std::vector<unsigned char> &, const WaveSource &,
              double nextTime);
    const std::vector<double> &values() const {
        return current_;
    }
};
} // namespace lab
