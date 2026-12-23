# PhysicsLab as a simulation framework

PhysicsLab supplies reusable numerical components so a new experiment can define its physics and observations outside the core. The five named modules are applications of those components, rather than the public extension boundary.

Start from the physical question, choose a state and governing differential equation, specify initial/boundary conditions, choose a compatible numerical family, and supply an observer or view. Inheritance expresses a varying physical law or numerical strategy. Composition assembles a concrete experiment. A new experiment does not need a new entry in the preset switch statements.

## Public API and responsibilities

Include `core/PhysicsLab.hpp` and link `PhysicsLab::Core`. This target includes only standard C++17 numerical libraries, with no module, SFML, display or encoder dependencies. A consumer can use `add_subdirectory` with `PHYSICSLAB_BUILD_GUI=OFF` and build its own target alone.

`Experiment` provides only `step()`, `reset()`, `time()` and `dt()`. `SimulationClock` validates a positive fixed step and advances only after a successful state update. `runSteps` optionally calls a typed, const observer at the initial/current state and after each step. It deliberately leaves the meaning and representation of physical state to each family.

| Mathematical structure | Reusable wrapper | User supplies / extends | Existing application |
|---|---|---|---|
| First-order real ODE, y'=f(t,y) | `OdeExperiment` | `DynamicalSystem::derivative`, initial trajectories, `Integrator` | ChaosLab composes an ODE experiment |
| Autonomous position-dependent conservative mechanics | `MechanicalExperiment` | `ConservativeSystem::accelerations` and `energy`, bodies, `MechanicalIntegrator` | GravLab derives from the wrapper; `GravityModel` implements the law |
| 1D Schrödinger, static real potential | `QuantumExperiment` | `Potential::value`, uniform `WaveFunction`, initial amplitudes | QuantumLab derives from the wrapper |
| 2D scalar wave, fixed Dirichlet boundaries | `WaveExperiment` | `WaveProblem`: grid, u0, v0, mask, `WaveSource`, speed | WaveLab derives from the wrapper |
| Planar mass–spring dynamics with external forces/contact | `SpringExperiment` | `SpringProblem`: particles, topology, `ForceGenerator`, any number of `Collider` objects | SoftLab derives from the wrapper |

`Body2D` encapsulates validated mass, position and velocity. GravLab uses it directly; spring `Particle` composes it and adds pin/anchor semantics. `Vec2`, lifecycle, observation and frame scheduling are shared across the applicable families. A real ODE vector, a complex wavefunction and a wave solver's two time layers are not interchangeable state types. CN and finite differences are not forced through RK4, and Verlet is restricted to compatible conservative systems.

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

The derivative must fill the distinct, pre-sized output buffer. The wrapper owns the numerical strategy and shares an immutable equation object. Multiple initial trajectories are advanced into candidate buffers and committed together. The scene's energy, position mapping or other observable remains application code; a dissipative system is not required to invent a conserved energy method.

The same pattern is demonstrated for all five families in [framework_extensions.cpp](../examples/framework_extensions.cpp). It defines a damped oscillator, a conservative harmonic trap, a quadratic potential, a finite burst source, a horizontal drive and a right wall. It never includes a preset/module header and links only `PhysicsLab::Core`.

```sh
cmake -S . -B build-headless -DPHYSICSLAB_BUILD_GUI=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build-headless --target framework_examples -j6
./build-headless/framework_examples --csv-dir output/framework/data
ctest --test-dir build-headless --output-on-failure
```

## From an experiment to an actual figure

`graphics/Figure` supplies scientific axes, text and lines. `graphics/FigureRunner.hpp` accepts a concrete experiment and a view with `sample`, `draw`, and `reset`, independently of a registry of module names. A view reads the actual typed state and owns the presentation choices. `app/FigureRunner.hpp` remains a compatibility include.

[oscillator_figure.cpp](../examples/oscillator_figure.cpp) is a complete graphical extension: it defines the new ODE and its view, composes the existing RK4/ODE wrapper, and calls `runFigure`. Its CMake target links the core and `physics_figures`, not any of the five module libraries.

```sh
cmake --build build --target framework_oscillator -j6
./build/framework_oscillator --warmup-steps 1200 --screenshot output/framework/oscillator.png
./build/framework_oscillator --capture-dir output/framework/frames-new --frames 180 --fps 30
ffmpeg -framerate 30 -i output/framework/frames-new/frame_%05d.png \
  -c:v libx264 -crf 18 -pix_fmt yuv420p output/framework/oscillator.mp4
```

A real SFML/OpenGL context is required. The fixed view bounds in this example cover t=0..10 s and x=-1.1..1.1 m. They are a choice of this observation, not a generic automatic plot-range policy. The five original preset views likewise retain their physical scales and titles; they are not universal views for every user-defined problem.

`frameStepTarget` in the headless core maps frame index to fixed integration steps. Both export paths use it. Neither slow PNG writing nor MP4 encoding changes the numerical dt. Time annotations retain their fixed left anchor.

## Extension contracts and limits

- A conservative acceleration callback returns one finite vector per body; its energy diagnostic must match its force law. Velocity-dependent or time-dependent forces belong in an ODE or force-based problem, not position-only Verlet.
- Quantum potentials are static real functions. `WaveFunction::setValues` validates dimensions, finite nonzero norm and exact zero endpoints; optional normalization occurs only on initialization. CN remains tied to its original grid and potential coefficients. `regionProbabilities(left, right)` reports spatial left/middle/right occupancy; reflection/barrier/transmission labels belong only to the QuantumLab scattering adapter.
- Wave sources are deterministic functions of supplied time, must preserve buffer size and fixed boundary/masked zeros, and must return finite data. The solver checks these conditions before swapping the current field. Stateful random sources need an explicit reproducibility/reset design before use.
- Spring forces/colliders must likewise be deterministic and return finite states with preserved buffer sizes. Contact lists are no longer fixed to two objects. The spring frequency/drag guard does not bound every possible custom forcing law; its damping bound is supplied with the problem.
- Wrappers reject the tested malformed callbacks without advancing observable state/time. C++ cannot sandbox arbitrary callback code or undo external side effects. Examples test known finite configurations; they are not a proof of arbitrary-model stability.
- Reusing a solver does not validate a new physical model. Each new experiment needs its own units, invariants or reference solution, resolution/timestep study, boundary interpretation and observable definitions.

## Source organization

`src/core/experiment`, `ode`, `mechanics`, `quantum`, `wave`, `softbody` contain reusable contracts, states, numerical algorithms and wrappers. `src/modules` contains named laws/preset assembly, CLI output conventions and preset views. `examples` demonstrates extension from outside those modules. `graphics` is optional and depends on SFML; numerical libraries have no graphics dependency. There is no runtime plugin loader, arbitrary PDE compiler, automatic UI or Phase 6 implementation.
