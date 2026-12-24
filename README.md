# PhysicsLab

A **C++17 framework for building physical simulation experiments**. Start with a physical law/differential equation, supply a model or condition, assemble a compatible core wrapper/solver, then choose observations and optional scientific figures. The three modules below are applications of this foundation.

The public `PhysicsLab::Core` target and `core/PhysicsLab.hpp` provide reusable ODE, conservative mechanics and planar spring families. Read the [framework guide](docs/FRAMEWORK.md) and [architecture](docs/architecture.md). [Three independent headless extensions](examples/framework_extensions.cpp) and a [complete custom ODE/SFML application](examples/oscillator_figure.cpp) build without linking any preset module library.

Computational physics in **C++17**, built with **CMake** and **SFML 3.1.0**. Physical models and numerical solvers are implemented here using ordinary standard C++ data structures. Headless numerical libraries are independent of SFML.

The main visual output is a **white scientific figure animation exported as MP4**: experiment titles, labeled axes/units and numerical diagnostics. There is no dashboard or keyboard legend in the figures. Matplotlib is a visual reference, not a dependency. SFML renders the actual C++ simulation states.

| Phase | Module | Implemented physics / methods | Notes |
|---|---|---|---|
| 1 | [ChaosLab](src/modules/chaos/README.md) | Simple/double pendulum, Lorenz; Euler/RK4 | Local numerical/media verification preserved |
| 2 | [GravLab](src/modules/gravity/README.md) | Newtonian 2D N-body; Euler/Velocity Verlet | Colab high-RAM checks, benchmarks and media verified |
| 3 | [SoftLab](src/modules/softbody/README.md) | Mass–spring network; semi-implicit Euler/substeps | Colab high-RAM checks, benchmarks and media verified |

All three modules are implemented. See [architecture](docs/architecture.md) for the core design and each module README for its numerical checks.

## Actual figures and videos

![GravLab — actual Colab SFML render](media/gravity/solar.png)

![SoftLab — orange nodes at cylinder contact](media/softbody/cloth-contact.png)

SoftLab figures: [isolated spring](media/softbody/spring.png), [rope](media/softbody/rope.png).

Selected additional figures: [binary](media/gravity/binary.png), [reviewed double pendulum](media/chaos/double-reviewed.png), [Lorenz](media/chaos/lorenz.png).

Mechanics demos (H.264, 1280×720, 50 FPS): [ChaosLab, 30 s](https://github.com/ducto489/PhysicsLab/releases/download/mechanics-demo-v2/ChaosLab.mp4), [GravLab, 20 s](https://github.com/ducto489/PhysicsLab/releases/download/mechanics-demo-v2/GravLab.mp4), and [SoftLab, 20 s](https://github.com/ducto489/PhysicsLab/releases/download/mechanics-demo-v2/SoftLab.mp4). SFML renders the C++ simulation states in each video.

## Build without graphics first

Requires a C++17 compiler and CMake 3.24+. No graphics package discovery or dependency download occurs with GUI=OFF.

```sh
cmake -S . -B build-headless -DCMAKE_BUILD_TYPE=Release -DPHYSICSLAB_BUILD_GUI=OFF
cmake --build build-headless --config Release -j
ctest --test-dir build-headless -C Release --output-on-failure
```

Executables in a single-config Unix build:

```sh
./build-headless/chaos_cli --scenario double --method rk4 --dt .005 --steps 6000 --csv output/chaos/double.csv
./build-headless/gravity_cli --scenario solar --method verlet --dt .005 --steps 6000 --csv output/gravity/solar.csv
./build-headless/soft_cli --scenario cloth --dt .005 --substeps 5 --points 16 --steps 4000 --csv output/soft/cloth.csv
```

All CLIs support `--help` and reject invalid inputs with a useful error/nonzero exit. They create output parent directories and use decimal-point, 17-digit CSV numbers. Chaos CSV has t=0 and every step; Gravity writes one row per body per step including the initial state. SoftLab exports the **final spatial profile**; `--steps 0` exports initial conditions. No external library supplies the numerical results.

Benchmarks use `--benchmark` without `--csv`. Gravity additionally supports `--scenario ring --bodies 3|10|50`.

## Build the renderer

The GUI build requires **CMake 3.28+**, the minimum of pinned SFML 3.1.0; the headless-only build remains 3.24+. First GUI configure needs Git/network for pinned SFML **3.1.0** and its text dependency SheenBidi **v3.0.0**. Audio/network modules are disabled. Linux needs X11/OpenGL/udev/FreeType/HarfBuzz development files; see [upstream CMake setup](https://www.sfml-dev.org/tutorials/3.1/getting-started/cmake/) and [source-build dependencies](https://www.sfml-dev.org/tutorials/3.1/getting-started/build-from-source/). The bundled DejaVu Sans has its [redistribution license](assets/DejaVu-LICENSE.txt).

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPHYSICSLAB_BUILD_GUI=ON
cmake --build build --config Release -j
ctest --test-dir build -C Release --output-on-failure
```

This local WSL installation lacked libudev-dev; it was extracted under the ignored build folder without a system package installation:

```sh
mkdir -p build/local-deps
(cd build/local-deps && apt download libudev-dev && dpkg-deb -x libudev-dev_*.deb .)
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPHYSICSLAB_BUILD_GUI=ON \
  -DUDEV_INCLUDE_DIR="$PWD/build/local-deps/usr/include" \
  -DUDEV_LIBRARIES=/usr/lib/x86_64-linux-gnu/libudev.so.1
cmake --build build -j
```

Those paths are Linux-specific. Normally install your platform's development dependencies and use the standard configure. Existing local `build` already has the workaround. On multi-config generators binaries may be under `build/Release/`; Windows uses `.exe`. Native Windows builds/packaging are untested. Font location is derived from the checkout at configure time: rebuild after moving it.

## Export figures and video

```sh
./build/physics_lab --module gravity --scenario solar --warmup-steps 2000 --screenshot output/gravity/solar.png

# A new or empty frame directory is required. Frame zero is the initial state.
./build/physics_lab --module gravity --scenario solar \
  --capture-dir output/gravity/frames-new --frames 1000 --fps 50
ffmpeg -framerate 50 -start_number 0 -i output/gravity/frames-new/frame_%05d.png \
  -c:v libx264 -preset fast -crf 20 -pix_fmt yuv420p output/gravity/demo-new.mp4
```

Swap `--module gravity|soft|chaos` and choose its documented scenario. All three modules default to a numerical dt of .005 s. Capture renders directly to an SFML RenderTexture without an interactive window; a real graphics context is still required. Colab uses Xvfb and software OpenGL. FFmpeg is optional and not linked to C++.

Frame f represents `floor((f/fps)*timeScale/dt + 1e-9)` completed steps beyond any actual-solver warmup. The default timeScale is 1. Gravity and SoftLab support `--time-scale`. Encoding/capture throughput is separate from live FPS or numerical step throughput.

Soft uses dt=.005 s with five fixed substeps (h=.001 s) by default. Its `--points 30` sheet needs `--substeps 10` at that dt. Parameters `--stiffness`, `--damping` (rate in 1/s) and `--wind` (acceleration scale) create a fresh run; see its module notes for the engineering stability filter and limits.

```sh
./build/physics_lab --module soft --scenario cloth --warmup-steps 1600 --screenshot output/soft/cloth.png
./build/physics_lab --module soft --scenario cloth --capture-dir output/soft/frames-new --frames 600 --fps 30
./build-headless/soft_cli --scenario cloth --points 30 --substeps 10 --steps 4000 --benchmark
```

An optional window preview remains available with no figure UI/legend:

```sh
./build/physics_lab --module gravity --scenario binary
```

Preview keys: Space pause, N one dt while paused, R reset, Escape quit. Gravity additionally supports I to switch Euler/Verlet and reset. Chaos retains its earlier 1/2/3, I, D, T, +/- and S shortcuts. Parameters/presets are chosen through CLI arguments; no general slider interface is intended. Invalid/nonfinite physics is reported rather than silently clamped.

In the three mechanics demos, annotation labels and numeric columns have fixed positions. Time is shown to two decimal places, and small errors use scientific notation with two decimal places in the mantissa. The demos capture one frame every four 0.005 s solver steps. Render textures request 4× MSAA; support depends on the graphics driver.

## Verification

The five CTest targets cover ChaosLab, GravLab, SoftLab, cross-module regression checks, and core extension examples. Checks include conservation and analytic orbits, spring convergence and damping, exact pins, contact constraints, deterministic reset, and rejected updates that preserve state.

## Build a new experiment from the core

```sh
cmake --build build-headless --target framework_examples -j6
./build-headless/framework_examples --csv-dir output/framework/data
cmake --build build --target framework_oscillator -j6
./build/framework_oscillator --warmup-steps 1200 --screenshot output/framework/oscillator.png
```

For a new physical question, extend `DynamicalSystem`, `ConservativeSystem`, `ForceGenerator` or `Collider`, or compose different initial states/topologies. Supply it to a family wrapper and a typed observer. Existing preset switches need no edits. Limits and executable examples are in [FRAMEWORK](docs/FRAMEWORK.md).

The [oscillator figure](media/framework/oscillator.png) shows the output of the independent ODE example.
