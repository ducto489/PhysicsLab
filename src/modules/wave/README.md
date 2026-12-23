# WaveLab — propagation, interference and diffraction

**Framework revision:** reusable numerical state/solvers now live under `src/core`. This module is a preset application of `WaveExperiment` (`core/wave/WaveExperiment.hpp`), not the extension API. Custom equations/conditions are assembled from the public `PhysicsLab::Core` target without editing this module. See [FRAMEWORK](../../../docs/FRAMEWORK.md) for current ownership and outside-module examples. Historical performance/media below belong to their recorded pre-refactor snapshots; the new source is verified locally.


Phase 4 solves the scalar 2D wave equation on a square [0,10]² domain with c=1 in scaled units. This is a scalar-wave analogy, not a full electromagnetic or quantum double-slit experiment. Solid walls and the outer boundary are fixed-displacement reflectors; no perfectly absorbing boundary is claimed.

## Equation, grid and stepping

$$u_{tt}=c^2(u_{xx}+u_{yy}).$$

A uniform N×N node grid includes endpoints, with h=10/(N-1). State is three flat contiguous arrays (previous/current/next), one byte mask per node and grid geometry. Centered differences give

```text
uNext[i,j] = 2*u[i,j] - uPrev[i,j]
  + (c*dt/h)^2*(u[i-1,j]+u[i+1,j]+u[i,j-1]+u[i,j+1]-4*u[i,j])
```

Construction enforces positive finite c,dt and `c*dt/h <= 1/sqrt(2)`. Defaults N=128, dt=.025 give CFL=.3175. The previous layer is initialized consistently:

```text
uPrev = u0 - dt*v0 + .5*(c*dt/h)^2*discreteLaplacian(u0)
```

Boundary/masked nodes are zero in every layer. Prescribed source nodes are imposed at t=0, -dt and after every complete update at the next time. The three layers swap only after all nodes are computed and checked finite. There are no per-cell allocations. Work and memory are O(N²); the solver is single-threaded. CFL guarantees the usual linear finite-difference stability condition, not arbitrary physical accuracy or absence of resonant growth in a driven reflective cavity.

## Presets

- `pulse`: initial localized Gaussian centered (5,5), sigma=.35, zero velocity, no continuing source.
- `two`: coherent prescribed-displacement point sources at nominal (3,4),(3,6), snapped to grid symmetrically. Amplitude .4, frequency 2/3 (period 1.5); elsewhere the homogeneous wave equation applies.
- `slits`: reflecting vertical wall at nominal x=5 (grid column N/2), with openings y∈[3.4,4.1] and [5.9,6.6]. A prescribed harmonic line at nominal x=1.5 excites the incident field. Positions and apertures are snapped to actual grid nodes. Source amplitude .4 and period 1.5.
- `standing`: initial `sin(pi*x/10)*sin(pi*y/10)`, zero velocity, no source; used to check the analytic frequency `omega=c*pi*sqrt(2)/10`.
- `travel`: right-moving Gaussian ridge centered x=2, multiplied by sin(pi*y/10) to meet y boundaries; initial velocity is `-c*du/dx`. Used for a pulse-speed check at t=2 before boundary returns.
- `rest`: all-zero displacement/velocity and no forcing, used for equilibrium verification.

Sources impose displacement at selected nodes; they are not an unmodeled body-force term or infinite-domain plane wave. Reflections eventually enter every driven demo. A reflecting cavity can accumulate energy under ongoing forcing, including physically resonant amplification. Rendering does not clamp or renormalize the numerical field.

## Checks and actual local results

`wave_checks`, GCC 11.4 Release, N=128, dt=.025:

```text
Standing wave t=14.15 analytic max error over interval=9.79897e-05
Travel pulse t=2 peak x=4.01575 expected 4
pulse t=8 symmetry=6.53991e-16 fixed/masked boundary=0 max amplitude=0.151755
two t=8 symmetry=4.71845e-16 fixed/masked boundary=0 max amplitude=0.34641
slits t=8 symmetry=4.77396e-15 fixed/masked boundary=0 max amplitude=1.64836
PASS
```

Standing-wave error is checked over the whole first period, not just near a cosine maximum: target <.002. Travel peak target is within .15 spatial units of x=4, appropriate to the grid and finite pulse width. Every outer/masked node must stay exactly zero, y-reflection symmetry must hold to 1e-10, rest must remain exactly zero, reset/repeat must be deterministic, and a CFL-violating dt=.1 must be rejected. All earlier modules' checks remain active. These results were subsequently reproduced on Colab with GCC 13.3; full artifacts and provenance are in root progress.

## OOP mapping

```mermaid
classDiagram
    Experiment <|-- WaveExperiment
    WaveExperiment <|-- WaveSimulation
    WaveSource <|-- NoSource
    WaveSource <|-- HarmonicSource
    WaveExperiment *-- WaveProblem
    WaveExperiment *-- WaveSolver
    WaveProblem *-- Grid2D
    WaveProblem *-- WaveSource
    WaveView ..> WaveSimulation
```

`WaveProblem` supplies grid, initial displacement/velocity, mask, speed and source to the core `WaveExperiment`. WaveLab assembles the named geometries and conditions as problem data. A custom source or domain no longer requires modifying this module. `WaveSolver` owns the time layers and validates source result size, finite values and fixed boundaries before committing. WaveView is a specialized observation of the presets; the shared renderer accepts other views without a module registry.


## Build, data and media

```sh
./build-headless/wave_checks
./build-headless/wave_cli --scenario pulse --steps 320 --csv output/wave/pulse.csv
./build-headless/wave_cli --scenario two --steps 320 --csv output/wave/two.csv
./build-headless/wave_cli --scenario slits --steps 320 --points 128 --dt .025 --csv output/wave/slits.csv
./build-headless/wave_cli --scenario slits --points 256 --dt .0125 --steps 2000 --benchmark
./build/physics_lab --module wave --scenario slits --warmup-steps 320 --screenshot output/wave/slits.png
./build/physics_lab --module wave --scenario slits --capture-dir output/wave/frames --frames 600 --fps 30 --time-scale .5
```

CSV is the final grid profile: time,x,y,displacement,wall. `--steps 0` exports initial conditions. N=128 is the baseline; N=256 is included only as a measured optional scale. CFL validation still applies when changing points/dt. Preview uses Space/N/R/Escape; parameters/presets are selected from the CLI. Main output is white scientific figures and MP4.

The field uses **one texture upload and one sprite draw per output frame**, with y inversion only at the rendering boundary. The red/white/blue scale is fixed at ±2 for slits and ±1 for other presets, independent of frame-to-frame extrema. Values beyond color limits are saturated visually, explicitly labeled; raw data and physics remain unchanged. The colorbar is a single vertex batch. Black pixels indicate wall nodes. There are no per-node draw calls, keyboard legends or FPS HUDs.

The selected 20-second slit video uses `--time-scale .5`: half a simulated second per playback second, dt unchanged. Last frame is t=9.975, so the early diffraction pattern can be seen before later repeated cavity returns dominate. Playback is not a performance benchmark. Default time-scale is 1 for every renderer; it only affects offline frame-to-step scheduling.

Limits: uniform finite grid, stair-stepped apertures, numerical dispersion, fixed reflecting boundaries and hard sources. No absorbing layer, obstacles editor, general boundary hierarchy or future-phase physics has been added. Full performance and media publication evidence is linked in root progress.

## Verified Colab delivery and costs

The final Colab snapshot passes all four CTest groups in both GUI=ON and separately configured GUI=OFF builds. The Wave results above are reproduced by GCC 13.3 Release on the 8-CPU / ~51 GiB high-RAM host. For 2,000 driven-slit steps with no CSV/render: 128² at dt=.025 took 76.761797 ms (.0383809 ms/step), 256² at dt=.0125 took 307.288227 ms (.1536441 ms/step). Those timings compare cost per step on different grids, not equal-duration physical trajectories. Long driven reflective runs grow in amplitude; the benchmark's finite maximum at t=50 is 10.3364, beyond the display's ±2 color limits, which never clamp raw data.

The 600-frame export took 44.01366 s (about 73.36 ms/output frame including solver scheduling, software OpenGL, readback and PNG writes); encoding separately took 3.27934 s. This is end-to-end export cost, not isolated CPU/GPU draw time. A separate 2 s capped preview observed 58.98 FPS; it is only a preview smoke check, not sustained-performance proof.

Verified Colab figures: [pulse](../../../media/wave/pulse.png), [two-source](../../../media/wave/two.png), [slits](../../../media/wave/slits.png). The recovered video `output/wave/demo.mp4` is 20 s H.264, 1280×720/30 FPS; full decode passed. Exact source/publication identities and archive verification are in root progress.
