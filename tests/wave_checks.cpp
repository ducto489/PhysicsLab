#include "modules/wave/WaveSimulation.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
using namespace lab;
int main() try {
    bool ok = true, rejected = false;
    try {
        WaveSimulation bad("pulse", .1);
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    ok = ok && rejected;
    WaveSimulation rest("rest");
    for (int i = 0; i < 100; ++i)
        rest.step();
    ok = ok && rest.maxAmplitude() == 0;
    WaveSimulation standing("standing");
    auto initial = standing.values();
    double pi = std::acos(-1.0), omega = std::sqrt(2.0) * pi / 10;
    double maxError = 0;
    for (int step = 0; step < 566; ++step) {
        standing.step();
        for (size_t i = 0; i < initial.size(); ++i)
            maxError = std::max(maxError, std::abs(standing.values()[i] -
                                                   initial[i] * std::cos(omega * standing.time())));
    }
    std::cout << "Standing wave t=" << standing.time()
              << " analytic max error over interval=" << maxError << '\n';
    ok = ok && maxError < .002;
    WaveSimulation travel("travel");
    for (int i = 0; i < 80; ++i)
        travel.step();
    size_t n = travel.grid().size(), peak = 1;
    for (size_t i = 2; i + 1 < n; ++i)
        if (travel.values()[travel.grid().index(i, n / 2)] >
            travel.values()[travel.grid().index(peak, n / 2)])
            peak = i;
    double measured = travel.grid().coordinate(peak);
    std::cout << "Travel pulse t=2 peak x=" << measured << " expected 4\n";
    ok = ok && std::abs(measured - 4) < .15;
    for (const std::string scenario : {"pulse", "two", "slits"}) {
        WaveSimulation s(scenario);
        for (int i = 0; i < 320; ++i)
            s.step();
        double symmetry = 0, boundary = 0;
        n = s.grid().size();
        for (size_t j = 0; j < n; ++j)
            for (size_t i = 0; i < n; ++i) {
                auto k = s.grid().index(i, j);
                symmetry = std::max(
                    symmetry, std::abs(s.values()[k] - s.values()[s.grid().index(i, n - 1 - j)]));
                if (i == 0 || j == 0 || i + 1 == n || j + 1 == n || s.mask()[k])
                    boundary = std::max(boundary, std::abs(s.values()[k]));
            }
        std::cout << scenario << " t=8 symmetry=" << symmetry
                  << " fixed/masked boundary=" << boundary << " max amplitude=" << s.maxAmplitude()
                  << '\n';
        ok = ok && symmetry < 1e-10 && boundary == 0 && std::isfinite(s.maxAmplitude());
        s.reset();
        ok = ok && s.time() == 0;
        for (int i = 0; i < 5; ++i)
            s.step();
        auto repeat = s.values();
        s.reset();
        for (int i = 0; i < 5; ++i)
            s.step();
        ok = ok && repeat == s.values();
    }
    std::cout << (ok ? "PASS" : "FAIL") << '\n';
    return !ok;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
