# ChaosLab: equations, design and verification

**Framework revision:** reusable numerical state/solvers now live under `src/core`. This module is a preset application of `OdeExperiment` (`core/ode/OdeExperiment.hpp`), not the extension API. Custom equations/conditions are assembled from the public `PhysicsLab::Core` target without editing this module. See [FRAMEWORK](../../../docs/FRAMEWORK.md) for current ownership and outside-module examples. Historical performance/media below belong to their recorded pre-refactor snapshots; the new source is verified locally.

Chaos now composes an `OdeExperiment` sharing immutable model objects; the earlier selected-member raw pointer is removed.


ChaosLab links a phenomenon to a first-order state vector, interchangeable numerical method, scientific check and live visualization. All simulation results come from our C++17 equations and solvers. Pendulum angles are absolute, measured in radians from downward vertical; positions use y positive upward. Masses are point particles, rods are massless and rigid, pivots are fixed, and there is no damping.

## Simple pendulum

Tangential Newton's law is `m L theta'' = -m g sin(theta)`. Thus, for state `y=[theta, omega]`,

$$\dot\theta=\omega,\qquad\dot\omega=-\frac{g}{L}\sin\theta.$$

The bob is at `(L sin(theta), -L cos(theta))`, in meters. Energy with zero potential at the bottom is

$$E=\tfrac12 m L^2\omega^2+mgL(1-\cos\theta).$$

Defaults: `m=L=1`, `g=9.81`, initial state `[0.1,0]`. Time is seconds. For small angles, `sin(theta) ≈ theta`, giving `theta(t) ≈ theta0 cos(sqrt(g/L)t)` and `T ≈ 2 pi sqrt(L/g)`. This is an approximate comparison, not an exact nonlinear solution. The display's simple-pendulum scaled energy error divides by `mgL` (9.81 J for this preset).

## Double pendulum

State order is **`[theta1, theta2, omega1, omega2]`**, with `d=theta1-theta2`. Positions are

$$p_1=(L_1\sin\theta_1,-L_1\cos\theta_1),\quad p_2=p_1+(L_2\sin\theta_2,-L_2\cos\theta_2).$$

Differentiating positions and squaring speeds gives

$$T=\tfrac12(m_1+m_2)L_1^2\omega_1^2+\tfrac12m_2L_2^2\omega_2^2+m_2L_1L_2\omega_1\omega_2\cos d,$$
$$V=-(m_1+m_2)gL_1\cos\theta_1-m_2gL_2\cos\theta_2.$$

Use `d/dt (∂(T−V)/∂omega_i) − ∂(T−V)/∂theta_i = 0`. For example, differentiating the cross term in the first momentum introduces `-m2 L1 L2 sin(d)(omega1−omega2)omega2`; its `omega1 omega2` contribution cancels the angle derivative, leaving the `omega2²` term below. The second equation similarly leaves `omega1²` with the opposite sign. At each evaluation solve

$$\begin{bmatrix}a&b\\b&c\end{bmatrix}\begin{bmatrix}\alpha_1\\\alpha_2\end{bmatrix}=\begin{bmatrix}r_1\\r_2\end{bmatrix},$$

```text
a  = (m1+m2)*L1^2
b  = m2*L1*L2*cos(d)
c  = m2*L2^2
r1 = -m2*L1*L2*sin(d)*omega2^2 - (m1+m2)*g*L1*sin(theta1)
r2 =  m2*L1*L2*sin(d)*omega1^2 - m2*g*L2*sin(theta2)
det = a*c-b*b
alpha1 = (c*r1-b*r2)/det
alpha2 = (a*r2-b*r1)/det
y' = [omega1, omega2, alpha1, alpha2]
```

For positive masses and lengths, `det = m2 L1² L2² (m1 + m2 sin²(d)) > 0`. Code checks for finite positive determinant, and construction rejects nonpositive/nonfinite physical parameters. Extreme values remain outside the intended educational presets.

Energy is `E=T+V`. For each trajectory independently,

$$E_{scale}=\max(|E_0|,(m_1+m_2)gL_1+m_2gL_2),\qquad\epsilon_E=|E-E_0|/E_{scale}.$$

This is a **scaled energy error**, not ordinary relative error; the scale remains useful when E0 is near zero. Separation is the Euclidean distance between the two lower bobs, in meters, not a Lyapunov exponent.

The demo uses `m1=m2=L1=L2=1`, `g=9.81`, initial `[2.1,1.4,0,0]`, and a second trajectory with `theta1 += .001`. `D` cycles `.001 → .01 → .0001 → .001`. The handoff's theta2=1.5 only reached .0454 m separation in 30 s in our C++ experiment. Theta2=1.4 gives 3.89473 m maximum separation at dt=.005, and 3.48868 m at dt=.0025 over 30 s. The revised preset therefore works within a presentation-length demo without relying on Euler instability. Long-time chaotic trajectories at different timesteps need not match point for point. Energy conservation alone does not prove trajectory accuracy.

## Lorenz system

State `[x,y,z]` and time are dimensionless:

$$\dot x=\sigma(y-x),\quad\dot y=x(\rho-z)-y,\quad\dot z=xy-\beta z.$$

Defaults: `sigma=10`, `rho=28`, `beta=8.0/3.0`, initial `[1,1,1]`. The desktop plots x against z at a fixed scale; the initial transient is genuinely integrated. Ten thousand bounded trail points retain up to 50 simulated time units at dt=.005. This dissipative system has no mechanical energy-conservation check.

Conventions were checked against [myPhysicsLab's double-pendulum derivation](https://myphysicslab.com/pendulum/double-pendulum-en.html) and [University of Florida's Lorenz equations](https://cmp.phys.ufl.edu/PHZ4710/files/unit5/Lorenz-system.html). Our mass-matrix implementation and numerical methods are written locally rather than using third-party physics code.

## Numerical method and OOP

Forward Euler uses `y_next = y + h f(t,y)` with all components evaluated from the old state. Classical RK4 computes

```text
k1 = f(t,     y)
k2 = f(t+h/2, y+h*k1/2)
k3 = f(t+h/2, y+h*k2/2)
k4 = f(t+h,   y+h*k3)
y_next = y+h*(k1+2*k2+2*k3+k4)/6
```

Every stage uses a complete temporary state. Default dt is .005 for every experiment; Euler is an educational comparison. Work and scratch memory are O(n) per step for these constant-size models. RK4 uses four derivative evaluations per trajectory per step; Euler uses one. Reusable scratch/candidate vectors avoid per-step heap allocation after initialization.

See [architecture and UML](../../../docs/architecture.md). `DynamicalSystem` abstracts derivatives; the three models inherit that contract and encapsulate validated private parameters. `Integrator` abstracts stepping; Euler/RK4 are runtime strategies. `ChaosSimulation` composes an `OdeExperiment` sharing immutable models. The core wrapper owns solver, trajectories, initial state and clock; the module supplies presets and diagnostics. `ChaosView` renders and the desktop event loop sends commands. This demonstrates abstraction, encapsulation, inheritance and runtime polymorphism with practical roles. RAII vectors, unique pointers and streams manage resources. No manual new/delete or unsafe downcasts are needed.

## Validation actually run

GCC 11.4, Release, Linux/WSL2 on Intel i7-12800H. `chaos_checks` uses explicit conditions and nonzero exit on failure, including in Release. CTest passes in both builds.

| Experiment | Measured result | Acceptance |
|---|---:|---|
| y'=y at t=1, RK4 h=.1 | absolute error 2.08432e-6 | <1e-5 |
| RK4 h=.05 | 1.35803e-7 | >12x error reduction |
| Euler h=.1 | .124539 | worse than RK4 |
| Simple pendulum rest | exactly [0,0] | unchanged |
| Period from interpolated downward zero crossings | 2.00732 s vs 2.00607 s approximation | within 1% |
| Double, first 10 s, both trajectories | maximum scaled energy error 1.11829e-8 | <1e-3 |
| Double, 30 s | max separation 3.89473 m; half-dt 3.48868 m | both >1 m, finite |
| Lorenz origin | derivative exactly zero | unchanged equilibrium |
| Lorenz at t=1, h=.005 vs .0025 | max coordinate difference 1.93708e-6 | <1e-3 |
| Lorenz at t=30 | finite | finite |
| Reset all three presets | exact initial state/time and repeated trajectory | deterministic |

An identical 10 s, dt=.005 double-pendulum CLI comparison gave final scaled energy error **.312854 for Euler** versus **1.02550e-8 for RK4** (see current CLI for full precision). Switching `I` in the GUI resets both trajectories and histories to make this comparison fair. Nonfinite integration fails export or pauses preview with a terminal message; states are never clamped to hide instability.

Performance: 10,000 RK4 controller steps, **two** double pendulums per step, dt=.005, no CSV/render: 3.527 ms, approximately 2.84 million paired steps/s in one local run. This is steady-clock elapsed time, not CPU utilization; short benchmarks vary (other runs 3.19–3.90 ms). Before the white-figure revision, a normal 1280×720 double-pendulum preview at 1x speed rendered 1,768 frames over 30.0202 s, averaging 58.8936 FPS including startup, capped at 60. No PNG writes occurred during that run. The local display reports vertical sync unsupported; frame limiting still works.

## Figure/video output and optional preview

Build, control table and commands are in the [root README](../../../README.md). Press 2 and let the pair evolve for 20–30 simulated seconds; compare the endpoint separation plot and energy error. Use 3 to show Lorenz, or 1 then I to explain integration error. Step at pause using N. Capture requires a real graphics context even when driven deterministically.

Selected real screenshots are in `media/chaos/`. Video, CSV and raw frames are local ignored output. Deterministic capture defines frame zero as the initial state (or the explicitly integrated warmup state). Frame f advances to `floor((f/fps)/dt + 1e-9)` steps beyond warmup, so .005 at 30 FPS alternates 6/7-step increments; dt never changes. Simulation time is at most one dt behind the frame timestamp. Capture renders directly through an SFML RenderTexture without opening an interactive window. It is independent of keyboard input. Output directory must be new or empty. Failed image writes return nonzero. Frame generation is slower than playback and is not an FPS benchmark.

Known limits: desktop packaging and Windows native builds are untested; font location is computed at configure time from the checkout's bundled asset, so rebuild after moving the checkout. No general parameter editor, ImGui, 3D camera, Lyapunov estimator, ensemble mode, or later-phase module is implemented. Fixed preset scales may clip unstable Euler trajectories and plot ranges; the simulation values are not modified. Future extensions require review first.

## White-figure presentation revision

The main deliverable is a rendered scientific animation/MP4. Figures use a white canvas, black text and labeled axes with numerical ticks, equal x/y scales for pendulums, and conventional blue/orange series colors. The experiment title is above the plot; the separation/angle history is below. Runtime FPS, run/pause state, speed indicators, branding and keyboard legends have been removed from the figure. Method, dt, simulation time and energy diagnostics remain as scientific context. There is no Matplotlib runtime dependency; the appearance follows conventional scientific plotting while SFML renders the C++ states.

`--capture-dir` and single `--screenshot` commands use an offscreen RenderTexture with a real graphics context, so no interactive window is created. The optional live preview and its shortcuts remain for internal inspection. Physics, CSV formats and fixed-step scheduling are unchanged. Latest video: `output/chaos/demo-white.mp4`.

The public double-pendulum demo uses 50 FPS with RK4 and dt = 0.005 s, advancing exactly four solver steps between video frames.
