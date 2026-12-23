# GravLab — Newtonian N-body dynamics

**Framework revision:** reusable numerical state/solvers now live under `src/core`. This module is a preset application of `MechanicalExperiment` (`core/mechanics/Mechanics.hpp`), not the extension API. Custom equations/conditions are assembled from the public `PhysicsLab::Core` target without editing this module. See [FRAMEWORK](../../../docs/FRAMEWORK.md) for current ownership and outside-module examples. Historical performance/media below belong to their recorded pre-refactor snapshots; the new source is verified locally.


Phase 2 implements direct pairwise gravity in 2D with our own Forward Euler and Velocity Verlet algorithms. Units are dimensionless/scaled: G=1. These are point masses in vacuum with no relativity, collisions, contact response or ephemeris inputs. The solar-like preset is illustrative, not an astronomical prediction.

## Equations and numerical method

For each body, with mass m, position r and velocity v,

$$\dot r_i=v_i,\qquad \dot v_i=G\sum_{j\ne i}m_j\frac{r_j-r_i}{(|r_j-r_i|^2+\epsilon^2)^{3/2}}.$$

Each pair is evaluated once, adding mass-weighted opposite accelerations to both bodies from the same position state. The energy diagnostic uses the matching softened potential:

$$E=\sum_i\tfrac12m_i|v_i|^2-\sum_{i<j}\frac{Gm_im_j}{\sqrt{|r_j-r_i|^2+\epsilon^2}}.$$

The model accepts nonnegative softening; all current presets use epsilon=0 and reject coincident bodies. Positive finite masses and G are required. Near encounters require smaller timesteps; no adaptive integrator or merger is implied.

Forward Euler advances positions and velocities simultaneously from their old values. Velocity Verlet instead computes

```text
a = acceleration(r)
rNext = r + v*dt + .5*a*dt*dt  (all bodies first)
aNext = acceleration(rNext)
vNext = v + .5*(a+aNext)*dt
```

The solver owns scratch vectors, not physical parameters or time. Each successful controller step commits all bodies then advances time once. Work is O(N²) per step and O(N) scratch memory. We deliberately do not force this second-order mechanical algorithm through the generic Phase 1 ODE interface.

Diagnostics: total energy, `|E-E0|/|E0|` for the documented nonzero-energy presets, total linear momentum, barycenter and angular momentum `sum m cross(r,v)`. Conservation of these quantities is useful evidence but not a universal accuracy guarantee.

## Presets and checks

- `binary`: two masses 1, separation 2; positions (-1,0),(1,0), velocities (0,-.5),(0,.5). Barycenter and net momentum are zero. Analytic angular frequency is .5 and period is `2*pi*sqrt(2^3/(1+1)) = 4*pi`. Default dt=.005.
- `solar`: central mass 1; orbiting masses .001 and .0003 at radii 1 and 1.6, initial angles 0 and 1.7, approximate circular speeds sqrt(1/r). All positions and velocities are shifted into the barycentric frame. Non-ephemeris.
- `ring`: 2–50 bodies for modest performance measurements: a central unit mass and light masses 1e-6 with documented deterministic radius/angle generation in `preset()`. Not an equilibrium or long-term stability claim.

`gravity_checks` evolves the circular binary for 10 periods, measures maximum energy/radius/momentum/COM/angular-momentum drift, compares final position to the analytic circular solution, tests reset/repeat, checks Euler versus Verlet over the same interval, rejects unsoftened overlaps, and checks softened overlaps plus finite solar/ring evolution. Checks use explicit return values in Release.

Local GCC 11.4 Release result before Colab verification:

```text
Binary 10 periods: max energy=9.78684e-12 radius=3.125e-06 momentum=0 COM=0 angular momentum=1.37668e-14
Analytic circular orbit position error=0.000130899
At t=10: Euler energy=0.0238778 Verlet=3.4972e-12
PASS
```

Acceptance: binary energy drift <1%, radius error <1e-4, analytic position error <1e-3, momentum/COM <1e-12, angular momentum drift <1e-10. Phase 1 checks continue to pass. The same results were reproduced by the Colab GCC 13.3 Release build; publication evidence is in root `docs/PROGRESS.md`.

## OOP roles

```mermaid
classDiagram
    Experiment <|-- MechanicalExperiment
    MechanicalExperiment <|-- GravitySimulation
    ConservativeSystem <|-- GravityModel
    MechanicalIntegrator <|-- MechanicalEuler
    MechanicalIntegrator <|-- VelocityVerlet
    MechanicalExperiment *-- ConservativeSystem
    MechanicalExperiment *-- MechanicalIntegrator
    MechanicalExperiment *-- Body2D
    GravityView ..> GravitySimulation
```

`GravityModel` supplies the gravity law to the reusable `MechanicalExperiment`. GravLab's wrapper adds named presets and method labels. `Body2D`, strategies, clock and diagnostics live in the core; `CelestialBody`, `GravityIntegrator` and `GravityEuler` remain compatibility aliases. A new conservative law is injected into `MechanicalExperiment` without editing this module. Body2D is also composed into spring particles. The SFML view reads only state and diagnostics.


## Run and export

```sh
./build-headless/gravity_cli --scenario binary --method verlet --dt .005 --steps 6000 --csv output/gravity/binary.csv
./build-headless/gravity_cli --scenario solar --steps 6000 --csv output/gravity/solar.csv
./build-headless/gravity_cli --scenario ring --bodies 50 --steps 10000 --benchmark
./build/physics_lab --module gravity --scenario binary
./build/physics_lab --module gravity --scenario solar --warmup-steps 2000 --screenshot output/gravity/solar.png
./build/physics_lab --module gravity --scenario solar --capture-dir output/gravity/frames --frames 600 --fps 30
```

CSV writes the initial state and every completed step, one row per body: time, index, mass, x/y, vx/vy, energy and angular momentum. Benchmark excludes CSV unless explicitly requested. Offline render uses an actual SFML context; on Colab it runs under Xvfb with software OpenGL. White scientific figures and MP4 are primary outputs. Optional preview supports Space (pause), N (step), R (reset), I (solver switch and reset), Escape (close); no control legend is burned into media.

Optional figure-eight, mouse insertion and large-N acceleration are intentionally deferred. No later phase is required to use this module.

## Verified Colab delivery

CPU High-RAM, 8 logical CPUs / ~51 GiB, GCC 13.3 Release: all checks passed, and actual binary/solar PNGs plus a 20 s H.264 MP4 were published through the shared executor. Source/publication identities are in root progress. Benchmark: 10,000 paired force/integration steps, N=3 .7906 ms, N=10 5.564067 ms, N=50 129.035379 ms; no CSV/render. These are short elapsed-time measurements, not CPU utilization or accuracy comparisons. Latest final-source preview averaged 58.87 FPS in a 2 s Xvfb run with a 60 FPS cap; this is a smoke observation rather than a sustained-performance claim.

Selected images: [binary](../../../media/gravity/binary.png), [solar-like](../../../media/gravity/solar.png). Local recovered video: `output/gravity/demo.mp4`.
