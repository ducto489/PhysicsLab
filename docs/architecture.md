# Framework architecture

The intended product is a C++17 foundation for constructing physical simulation experiments. The five named modules demonstrate it. The derivation runs from physical laws to differential equations, from state and discretization to compatible solvers, and from an assembled experiment to observables and figures. See [FRAMEWORK](FRAMEWORK.md) for executable extension examples and contracts.

```mermaid
flowchart TD
  Q[Physical question and assumptions] --> D[Differential equation, initial and boundary conditions]
  D --> S[Typed state and numerical family]
  S --> E[Reusable core experiment wrapper]
  M[User-defined law / potential / source / force / contact] --> E
  E --> O[Typed const observer / diagnostic]
  O --> CSV[CSV / numerical checks]
  O --> V[Optional SFML view + FigureRunner]
  V --> PNG[Actual PNG frames / MP4]
```

`Experiment` is the common lifecycle interface, not a universal physical state. All family wrappers implement it. `SimulationClock` checks dt and time advancement. `runSteps` can operate through lifecycle or call an observer with the actual concrete const state. `frameStepTarget` is shared by both existing graphics export paths.

- `OdeExperiment` owns a numerical strategy, shares an immutable `DynamicalSystem`, and owns one or more real state trajectories. Euler/RK4 work for compatible first-order ODEs. All trajectories commit together. ChaosLab composes this wrapper and provides pendulum/Lorenz-specific diagnostics and CSV.
- `MechanicalExperiment` owns bodies, a `ConservativeSystem` and a `MechanicalIntegrator`. `MechanicalEuler` and `VelocityVerlet` are not tied to Newtonian gravity. GravLab supplies `GravityModel` and body presets. `Body2D` is also composed into spring `Particle`, sharing validated mass/position/velocity while preserving pin semantics.
- `QuantumExperiment` composes `WaveFunction`, a static real `Potential`, cached CN/Thomas and a clock. QuantumLab supplies the familiar Gaussian/barrier/box presets. Arbitrary initial amplitudes are set through validated initialization, not mutation of live buffers.
- `WaveExperiment` owns a `WaveProblem` and its solver; problem data includes a uniform grid, initial displacement/velocity, fixed-wall mask, speed and a polymorphic source. WaveLab constructs pulse/two-source/slit/standing/travel/rest problem data. Source changes are extension code, not solver edits.
- `SpringExperiment` owns a `SpringProblem`, evolving body, substepped solver, clock and an arbitrary-length contact pointer view into owned colliders. SoftLab constructs rope/sheet/spring data, built-in forces and preset colliders. New topologies, force laws and colliders are assembled by application code.

The public `PhysicsLab::Core` target links standard C++ only; `core/PhysicsLab.hpp` includes its APIs. `framework_examples` links only that target and implements five outside-core extensions, independently checked against analytic solutions or explicit callback/contact invariants. `framework_oscillator` additionally links `physics_figures`, provides a new ODE/view and uses the shared figure exporter without adding a module branch.

`graphics/FigureRunner.hpp` is the optional generic view/step/export driver. Existing `app/FigureRunner.hpp` is a compatibility include. The default preset views remain specialized scientific observations with fixed scales; a new observable needs an appropriate view/observer, not automatic reuse of an unrelated plot.

State candidates and callback result validation protect tested failure paths. They do not sandbox user C++ or roll back external side effects. Fixed real potentials, homogeneous wave boundaries, position-only conservative Verlet and planar discrete spring contacts are explicit family limits. Custom physics still needs independent numerical acceptance checks. No future phase, plugin loader or universal PDE engine is introduced.
