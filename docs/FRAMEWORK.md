# PhysicsLab::Core

Include `core/PhysicsLab.hpp` and link `PhysicsLab::Core` in a C++17 target. The library provides vector math and ODE integration, planar mechanics and an experiment lifecycle.

`Experiment` exposes step, reset, time and dt. Use `runSteps(experiment, n, observer)` to collect n+1 samples starting at the current time. In the observer, call `writer.sample([&](std::ostream &out) { ... });` to format a sample. Create the writer with a path and a CSV header and call `close()` after the run.

| Mathematical structure | Reusable wrapper | User supplies / extends | Existing application |
|---|---|---|---|
| First-order real ODE, y'=f(t,y) | `OdeExperiment` | `DynamicalSystem::derivative`, initial trajectories, `Integrator` | ChaosLab composes an ODE experiment |
| Autonomous position-dependent conservative mechanics | `MechanicalExperiment` | `ConservativeSystem::accelerations` and `energy`, bodies, `MechanicalIntegrator` | GravLab derives from the wrapper; `GravityModel` implements the law |

For position-dependent conservative forces, implement both accelerations and total energy. Populate one acceleration per body using the same positions. Use the ODE interface for velocity-dependent forces.

## Minimal extension

```cpp
#include "core/PhysicsLab.hpp"
using namespace lab;

class DampedOscillator final : public DynamicalSystem {
public:
    size_t dimension() const noexcept override { return 2; }
    void derivative(double, const State& y, State& out) const override {
        out[0] = y[1];
        out[1] = -4*y[0] - 0.2*y[1];
    }
};

OdeExperiment experiment(std::make_shared<DampedOscillator>(),
                         std::make_unique<RK4>(), {{1, 0}}, 0.002);
runSteps(experiment, 1000, [](const auto& e) {
    // Read e.time(), e.state(); compute/export an observable here.
});
```

The derivative must fill the distinct, pre-sized output buffer. The wrapper owns the numerical strategy and shares an immutable equation object. Multiple initial trajectories are advanced into candidate buffers and committed together. The model's energy, position mapping or other observable remains application code; a dissipative system is not required to invent a conserved energy method.

[framework_extensions.cpp](../examples/framework_extensions.cpp) exercises both interfaces with analytic checks. Build the project as in the [README](../README.md), then run `./build/framework_examples --csv-dir output/examples`.
