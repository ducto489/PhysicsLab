# SoftLab — mass–spring dynamics

**Framework revision:** reusable numerical state/solvers now live under `src/core`. This module is a preset application of `SpringExperiment` (`core/softbody/SpringExperiment.hpp`), not the extension API. Custom equations/conditions are assembled from the public `PhysicsLab::Core` target without editing this module. See [FRAMEWORK](../../../docs/FRAMEWORK.md) for current ownership and outside-module examples. Historical performance/media below belong to their recorded pre-refactor snapshots; the new source is verified locally.


Phase 5 implements our own 2D spring network with gravity, velocity damping, prescribed wind, pinned particles and fixed floor/circle contact. The main deliverable is a white scientific figure/MP4, consistent with the other modules. It is a planar elastic-sheet illustration, not a 3D textile/FEM model. There is no self-contact, tearing or complex friction.

## Force law and integration

Each particle has positive mass m, position r (meters), velocity v (m/s), and an optional fixed anchor. For a spring between a and b, let d=r_b-r_a, l=|d|, rest length l0 and stiffness k (N/m):

$$F_a=k(l-l_0)d/l,\qquad F_b=-F_a.$$

The same complete position state supplies both equal/opposite forces. If l<=1e-12 m, the undefined direction is deliberately skipped rather than divided by zero. Presets have much larger rest lengths. Structural, diagonal shear and two-hop links are one value type with different endpoints/rest lengths/stiffness, not artificial subclasses.

Additional forces:

- Gravity: `(0,-m*g)`, g=9.81 m/s² for rope/sheet; zero for the isolated spring.
- Linear damping: `-m*gamma*v`, where gamma is a nonnegative rate in 1/s. Its continuous power is `-sum m*gamma*|v|²`.
- Prescribed wind acceleration: `a_x=A*sin(1.4*t+.2*y)`, `a_y=.15*A*sin(2*t+.4*x)`; force is m*a. A is in m/s²; time/position coefficients have the matching inverse units. This is a deterministic external field, not an aerodynamic drag/pressure simulation.

Semi-implicit Euler evaluates forces from the old substep state, then advances all unpinned particles:

```text
vNext = v + (F/m)*h
rNext = r + vNext*h
project particle contact and remove inward normal velocity
```

An outer dt=.005 s contains five fixed substeps, h=.001 s. Simulation time advances once after the full successful outer step. The solver reuses force/candidate-body storage and commits only after every substep succeeds. Pinned particles retain their exact anchor and zero velocity. No numerical-state clamping to hide instability or per-step energy normalization is used; contact projection is explicitly part of the physical approximation.

A conservative **configuration filter**, based on unstrained linear-network frequency bounds, requires `h*sqrt(max_i(2*sum incident k / m_i)) <= .5` and `h*gamma <= .5`. Too-large substeps are rejected with instructions to increase `--substeps`. This is an engineering guard, not a stability proof for arbitrary nonlinear deformation/contact/stiffness. All measured presets also undergo actual finite-state checks. Construction rejects nonfinite/invalid mass, stiffness, dt, damping, wind, connectivity and collider parameters.

## Contact and diagnostics

Particles have collision radius .02 m. The fixed floor is y=0. The fixed circle has center (0,.7) m and radius .6 m. Penetrating particles are projected to the boundary and the inward component of velocity is removed (zero restitution); tangent velocity is unchanged. Exact circle-center coincidence uses a deterministic upward normal. Pinned particles are not projected. The circle plus particle radius remains above the floor, so these two constraints do not conflict.

This is discrete particle-level contact: spring segments/faces can cross an obstacle between nodes, high-speed tunneling is not continuously detected, and sheets can cross themselves. It is not a general cloth collision engine.

Mechanical energy is kinetic + spring potential + gravitational potential (zero at the floor):

$$E=\sum_i\tfrac12m_i|v_i|^2+\sum_s\tfrac12k_s(l_s-l_{0s})^2+\sum_i m_i g y_i.$$

For wind/damped/contact presets, this energy is **not expected to be conserved**. The figure labels mechanical energy, not energy error. Maximum absolute spring strain is `max |l/l0-1|`, including compression; it is not a material stress/yield estimate.

## Presets and modest scale

- `spring`: anchor (-1,2.5), bob (.2,2.5), m=1 kg, l0=1 m, k=40 N/m; gravity, damping and wind default to zero. The equilibrium x is zero and initial extension is .2 m. Analytic small/one-dimensional oscillation period `2*pi*sqrt(m/k)` is .993459 s.
- `rope`: 16 particles initially horizontal from x=-1.5 to 1.5 at y=4.5; first node pinned. Nearest-neighbor and weaker two-hop springs; gravity/wind/damping and contact active.
- `cloth`: 16×16 particles on a 3×3 m vertical sheet, top edge at y=4.35, pinned at the two upper corners. Its initial lower edge is at y=1.35, giving 0.03 m clearance above the cylinder after accounting for particle radius. Nearest links use k=300 N/m, both diagonal directions .7*k, two-hop links .2*k. There are 256 particles and 1378 springs. Total mass is 12.8 kg; per-node mass is total/count. Default gamma=1.5/s, A=4 m/s².

Optional 30×30 uses the same 3×3 m size and total mass, with h=.0005 s (`--substeps 10`). This is the largest implemented/tested resolution, not a claim that larger grids cannot work or a continuum-convergence result. Higher resolution changes discrete topology, anchor sampling and frequency limits. The CLI supports 4..30 points per side (or along rope); spring always has two particles. The sheet can reach large strains, so it should not be interpreted as a calibrated linear-elastic textile.

## OOP roles

```mermaid
classDiagram
    Experiment <|-- SpringExperiment
    SpringExperiment <|-- SoftSimulation
    SpringExperiment *-- SpringProblem
    SpringExperiment *-- SemiImplicitEuler
    SpringProblem *-- SoftBody
    SpringProblem *-- ForceGenerator
    SpringProblem *-- Collider
    Particle *-- Body2D
    ForceGenerator <|-- GravityForce
    ForceGenerator <|-- DragForce
    ForceGenerator <|-- WindForce
    Collider <|-- FloorCollider
    Collider <|-- CircleCollider
```

`Particle` composes the common Body2D validated state and adds pins/anchors. `SpringProblem` assembles arbitrary topology, forces and an arbitrary-length list of owned colliders. `SpringExperiment` owns the current body, solver, clock and checked contact references. SoftLab's derived wrapper assembles spring/rope/sheet presets and presentation parameters. New force/collider classes are passed to the core wrapper without changing the presets or substep loop. Vec2/Body2D are core utilities, with no dependency on Gravity physics. Custom-force stability and reproducibility remain application responsibilities.


## Checks actually run locally

GCC 11.4 Release, fixed dt=.005:

```text
Spring period=0.993457 analytic=0.993459 maximum energy error=0.00317222
Spring t=.4 error=0.000363714 half-substep=0.000181736
Damped spring energy ratio at t=10=1.82759e-09
rope t=20 pin error=0 max penetration=2.22045e-16 max strain=1.97587
cloth t=20 pin error=0 max penetration=2.22045e-16 max strain=0.540756
PASS
```

`soft_checks` uses interpolated crossings (period within 1%), bounded undamped energy error (<2%), first-order substep refinement (>1.5× error reduction), damping energy decay (<1% at t=10), and actual 20 s rope/sheet runs. Pins must remain exact; every sampled free node stays outside floor/circle within 1e-12. Circle contact was actually activated (cloth: 12651 particle-contact samples; rope: 2349 circle and 2445 floor), not just drawn. Reset/repeat, direct collider cases including circle-center coincidence, degenerate spring handling and unstable-configuration rejection are checked. Local 30×30 also ran 4000 outer steps (20 s) finitely with ten substeps. Prior module checks continue to pass.

The Colab verification below used the earlier cloth preset with a 4.50 m top edge. The local results above use the 4.35 m preset.

## Run and export

```sh
./build-headless/soft_checks
./build-headless/soft_cli --scenario spring --steps 1000 --csv output/soft/spring.csv
./build-headless/soft_cli --scenario cloth --steps 4000 --csv output/soft/cloth.csv --benchmark
./build-headless/soft_cli --scenario cloth --points 30 --substeps 10 --steps 4000 --benchmark
./build-headless/soft_cli --scenario cloth --stiffness 150 --wind 0 --steps 4000
./build-headless/soft_cli --scenario cloth --stiffness 600 --wind 0 --steps 4000
./build-headless/soft_cli --scenario spring --damping 2 --steps 2000
./build/physics_lab --module soft --scenario cloth --warmup-steps 1600 --screenshot output/soft/cloth.png
./build/physics_lab --module soft --scenario cloth --capture-dir output/soft/frames --frames 1000 --fps 50
```

CSV is the final particle profile: time,particle,mass,x,y,vx,vy,pinned. `--steps 0` gives initial state. Benchmark excludes CSV/render/initialization. Physical parameters can be changed by CLI and create fresh initial states; arbitrary slider tweaking during integration is not needed. Optional preview retains Space/N/R/Escape; no mouse dragging or keyboard legend is required for the MP4 workflow. The scientific figure shows mesh/anchors/obstacles, mechanical energy and bounded strain/extension history. Fixed plot ranges may clip configurations outside the documented presets; numeric state is unchanged.

The public 20 s / 720p / 50 FPS demo is produced by actual C++ integration and SFML rendering. Frame zero shows the initial state. Each subsequent output frame advances four outer steps, and orange marks show the nodes at the cylinder boundary. FFmpeg is only an encoder, not a physics dependency. Phase 6 remains unimplemented.

## Rendering bounds

Inspection of the first rope screenshot found a small excursion beyond x=-3. An actual 20 s C++ trajectory scan measured x∈[-3.74492,2.21108], so the rope figure now uses fixed x∈[-4,4], y∈[0,6] at the same pixels-per-meter on both axes. Other presets keep their previous fixed ranges. No dynamic rescaling or changes to the physical state were used to repair the image. The initial publication is preserved; the final source/render is published to a new attempt.

## Earlier Colab measurements

Final GCC 13.3 / CMake 3.31.10 Release build on CPU High-RAM (8 logical CPUs, ~51 GiB) passes **5/5** CTest groups with GUI=ON and a separately configured GUI=OFF build, including all earlier modules. The final recipe's 43 compiled-input files (CMake, C++ source/headers/tests and assets) match local bytes exactly. Archive and every indexed file were verified by full digest after retrieval.

Actual costs, 4000 outer steps / 20 simulated seconds, no CSV/render: 16×16 with five substeps **591.820847 ms**, .147955 ms/outer step; 30×30 with ten substeps **4331.571543 ms**, 1.082893 ms/outer step. Largest tested scale is 900 particles / 5102 springs. Numerical fields remain finite at both scales; this is not a general stability or continuum-convergence guarantee.

Matched wind=0 sheet runs at t=20: k=150 gives maximum strain .589890, k=600 gives .250764, with identical mass, geometry, damping, dt and substeps. This demonstrates stiffness dependence without claiming an exact inverse law in a contact/nonlinear geometry. Damped spring (gamma=2/s) at t=10 has energy 1.462074515e-9 J, versus initial .8 J.

Optional preview: 297 frames / 5.00402 s = **59.3523 FPS**, cap 60; short observation, not a sustained guarantee. The 600-frame PNG export took **41.64531 s** (~69.41 ms/frame including integration, drawing, readback and file I/O); MP4 encoding separately took 3.42429 s. These are elapsed-time measurements, not CPU utilization or isolated GPU draw costs.

Actual Colab images: [spring](../../../media/softbody/spring.png), [rope](../../../media/softbody/rope.png), [sheet](../../../media/softbody/cloth.png). Recovered video: `output/soft/demo.mp4`, **20 s, 1280×720, H.264, 30 FPS, 600 frames**, 5,542,142 bytes. Full FFmpeg decode returned 0; final simulation time is 19.965 s. Final CSVs were checked finite with 2/16/256 rows and the expected pinned-node counts. Raw frame sequences and bulk native output remain outside Git.
