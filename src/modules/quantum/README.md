# QuantumLab — one-dimensional wave packets

**Framework revision:** reusable numerical state/solvers now live under `src/core`. This module is a preset application of `QuantumExperiment` (`core/quantum/QuantumExperiment.hpp`), not the extension API. Custom equations/conditions are assembled from the public `PhysicsLab::Core` target without editing this module. See [FRAMEWORK](../../../docs/FRAMEWORK.md) for current ownership and outside-module examples. Historical performance/media below belong to their recorded pre-refactor snapshots; the new source is verified locally.


Phase 3 solves the time-dependent Schrödinger equation in C++17 using our own cached tridiagonal Crank–Nicolson solver. All variables are dimensionless with hbar=m=1. The system is a single nonrelativistic particle in a static, real potential; there is no many-body or measurement model.

## Discretization and algorithm

$$i\partial_t\psi=-\tfrac12\partial_{xx}\psi+V(x)\psi.$$

Use 1024 uniformly spaced points including endpoints on [-60,60], with Dirichlet psi=0 at both endpoints. Centered second differences give H's diagonal `1/dx² + V(x_i)` and off-diagonals `-1/(2dx²)`. Crank–Nicolson is

$$(I+i\,dt\,H/2)\psi^{n+1}=(I-i\,dt\,H/2)\psi^n.$$

The left matrix has diagonal `1+i*dt*(1/dx²+V)/2` and off-diagonals `-i*dt/(4dx²)`; the right matrix is its conjugate for this real symmetric Hamiltonian. The Thomas algorithm caches inverse modified diagonals and upper coefficients on construction; each step forms the complete RHS, performs forward substitution and back substitution, checks finite values and swaps buffers. Endpoints remain exactly zero. Every denominator is checked. Work and storage are O(N); no dense algebra library or per-step renormalization is used. Only the initial Gaussian is normalized.

The scheme preserves the discrete norm for this Hermitian discretization to floating-point accuracy. Stability does not guarantee physical accuracy: grid spacing, dt, barrier resolution and boundaries all matter. Default dt=.002. Reconstructing the controller changes potential/grid/dt and rebuilds the factorization.

## Presets and interpretation

- `free`: V=0, Gaussian `psi ∝ exp(-(x+12)^2/(4*2^2))*exp(i*1.5*x)`. Initial density standard deviation 2 and mean momentum 1.5.
- `barrier`: same packet; V=1.5 for |x|<=1, otherwise zero. The mean kinetic energy is below the barrier, but the finite-bandwidth packet also has above-barrier components. The measured transmission is packet scattering, not a monochromatic tunneling coefficient.
- `box`: V=0 inside the domain with fixed zero endpoints; sine eigenstate mode 13, normalized by sqrt(2/L). Density should stay stationary while phase rotates.

At each time, integrate density using `sum |psi_i|² dx`. For barrier diagnostics define R over x<-1, B over |x|<=1 and T over x>1. Their sum equals the norm, including residual barrier probability. The reported R and T are spatial probabilities; they approximate separated reflected/transmitted packets only after interaction and before significant boundary returns.

The domain was enlarged from [-40,40] to [-60,60] after measuring residual probability near the first domain's walls. At t=20, the final preset has probability 2.54e-10 within five units of the walls and B≈5.49e-5. This supports a separated-packet readout with negligible boundary occupancy, not a claim of exactly zero tails or a perfectly absorbing domain. Fixed endpoints ultimately reflect waves.

## Scientific checks actually run locally

GCC 11.4, Release, 1024 points:

```text
Box norm drift=4.3987e-13 discrete eigenstate L2 error=2.58928e-10
Free t=1 h-halving L2=7.29582e-07 mean position error=0.000643944
Barrier t=20: R=0.862283 B=5.49088e-05 T=0.137662 norm=1
Barrier probability within 5 units of boundaries=2.53671e-10
PASS
```

Box validation uses the exact discrete eigenvalue `(1-cos(13*pi/(N-1)))/dx²`, so temporal and spatial errors are not confused. Checks require norm drift and phase-evolution L2 error <1e-6 after 2000 steps. Free-packet h-halving agrees within 1e-5 at t=1; its mean follows discrete group velocity `sin(k*dx)/dx` within .002 (the packet has a momentum spread). Barrier evolution runs 10,000 actual steps, verifies norm to 1e-6, R+B+T consistency to 1e-12, finite state, small remaining barrier probability and negligible edge occupancy. Reset/repeat and invalid dt are also checked. These local values were subsequently reproduced on the GCC 13.3 Colab Release build; exact evidence is in root progress.

## OOP mapping

```mermaid
classDiagram
    Experiment <|-- QuantumExperiment
    QuantumExperiment <|-- QuantumSimulation
    Potential <|-- FreePotential
    Potential <|-- BarrierPotential
    QuantumExperiment *-- Potential
    QuantumExperiment *-- WaveFunction
    QuantumExperiment *-- CrankNicolsonSolver
    QuantumView ..> QuantumSimulation
```

`QuantumExperiment` owns state, static potential, cached CN/Thomas and clock in the public core. QuantumLab's derived wrapper assembles the named free/barrier/box initial states. `WaveFunction::setValues` accepts validated general initial amplitudes; users derive Potential and pass it to the core wrapper. The independent quadratic-potential example links no QuantumLab library. No solver hierarchy is invented for the single implemented CN scheme, and graphics remain separate.


## Reproduction and figures

```sh
./build-headless/quantum_checks
./build-headless/quantum_cli --scenario free --steps 0 --csv output/quantum/initial.csv
./build-headless/quantum_cli --scenario barrier --dt .002 --steps 10000 --points 1024 --csv output/quantum/barrier.csv --benchmark
./build/physics_lab --module quantum --scenario barrier --warmup-steps 10000 --screenshot output/quantum/barrier.png
./build/physics_lab --module quantum --scenario barrier --capture-dir output/quantum/frames --frames 600 --fps 30
```

CSV is a **final spatial profile**, not every intermediate time: time,x,real,imag,density,potential. `--steps 0` exports the initial profile. Exporting every cell on every step is intentionally avoided. The figure shows density and potential in separate labeled panels/scales; it never overlays unlike units on an unlabeled shared axis. Scientific labels and probability diagnostics remain on a white background; there is no dashboard or keyboard legend. Optional preview supports Space/N/R/Escape. Native method is `cn`; no meaningless Euler toggle is offered.

Verified Colab performance, screenshots and MP4 are recorded in root progress. Quantum is a finite-domain educational discretization: no absorbing boundary, adaptive grid, general potential editor or harmonic-oscillator extension is included. Grid convergence must be studied before treating transmission as a high-precision scattering result.

## Verified Colab delivery

CPU High-RAM / GCC 13.3 Release reproduced the checks above. Barrier CLI at t=20 measured R=.8622834793, B=.00005490881768, T=.1376616119, norm≈1. 10,000 CN steps on 1024 points took 108.335888 ms (about 92,306 steps/s), excluding CSV/render and construction/factorization. This is local-to-that-worker elapsed time, not a guaranteed rate. All earlier checks also passed.

Actual Colab images: [free](../../../media/quantum/free.png), [box](../../../media/quantum/box.png), [barrier](../../../media/quantum/barrier.png). The 20 s 1280×720/30 FPS H.264 video, fully decoded without error, is recovered to `output/quantum/demo.mp4`. Shared publication is verified, not inferred from an upload acceptance message; exact identities are in root progress.
