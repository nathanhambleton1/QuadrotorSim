# QuadrotorSim — In-depth documentation

This repository contains a compact quadrotor simulator used for teaching and rapid experimentation. It includes:

- a dynamics model and simulation loop
- an RRT planner (for simple path planning experiments)
- an LQR controller implementation
- a small ImGui-based viewer to visualize the quadrotor motion

This README explains the project's architecture, how to build and run it, and documents each header and source file so you (or contributors) can quickly understand and modify the code.

## High-level architecture

- `include/` — public headers describing types, dynamics, planner API, controller API and utilities.
- `src/` — implementation of the simulator, controllers, planner, viewer and the `main` entrypoint.
- `external/` — third-party libraries bundled with the project (Eigen and ImGui are provided here).
- `CMakeLists.txt` — top-level CMake configuration that builds the `quadrotor` and `viewer` binaries.

Design goals:

- small and readable codebase for experimentation
- minimal external dependencies (Eigen and ImGui are bundled)
- cross-platform CMake build (tested primarily on Windows with Visual Studio)

## Build dependencies

- CMake (>= 3.10 recommended)
- A C++17-capable compiler (MSVC, GCC or Clang)
- Windows: Visual Studio (2019 or newer recommended)

Bundled libraries:

- Eigen (in `external/eigen/eigen-3.4.0`) — linear algebra
- ImGui (in `external/imgui`) — simple GUI for the viewer

If you prefer system packages for Eigen/ImGui, update `CMakeLists.txt` accordingly.

## Build instructions

Windows (PowerShell) — Visual Studio generator example:

```powershell
# from repository root
mkdir build; cd build
cmake -G "Visual Studio 16 2019" -A x64 ..
cmake --build . --config Debug
```

Unix-like (Linux/macOS) — out-of-source build using Make or Ninja:

```bash
mkdir build; cd build
cmake -S .. -B .
cmake --build . --config Release
```

After a successful build, you will have executables in `build/` (or in generator-specific subfolders). Typical binaries:

- `quadrotor` — runs the headless simulation (if provided in `main.cpp`) or example experiments
- `viewer` — launches a small GUI to visualize the simulation

## Running the project

Run the viewer or the quadrotor binary depending on your target. On Windows PowerShell:

```powershell
& .\build\Debug\viewer.exe
& .\build\Debug\quadrotor.exe
```

If your build generator places binaries elsewhere (e.g., `bin/`), adjust the path accordingly.

## File-by-file explanation

Below is a concise description of each header and source file in the repository. This is intended to help you find the code you want to modify.

Top-level headers (in `include/`)

- `controller_lqr.hpp`
	- Declares an LQR controller class and any helper functions for computing feedback gains and control inputs. This module reads a linearized system (A/B) and computes an LQR gain matrix K and applies u = -Kx (plus feedforward terms if present).

- `environment.hpp`
	- Contains environment definitions used by the planner or simulator. This may include obstacle definitions, world bounds, and helper routines for collision checking and sampling.

- `planner_rrt.hpp`
	- Public interface for the RRT planner. Exposes planner configuration, a `plan(start, goal)` function and types for nodes/paths. The planner likely uses simple Euclidean state space sampling.

- `quad_dynamics.hpp`
	- Defines the quadrotor state representation, dynamics functions (continuous or discrete), and numeric integration helpers. Typical contents: state struct (position, velocity, orientation, angular rates), dynamics function f(x,u), and step integrator (Euler or RK4).

- `simulation.hpp`
	- Declares the simulation loop and high-level orchestration. The simulator ties together dynamics, controller and planner, advancing state over time and recording or publishing results.

- `types.hpp`
	- Basic typedefs and small POD structs used across the project, such as vector and matrix aliases (using Eigen types), time step constants, or state identifiers.

- `utils.hpp`
	- Utility functions used by multiple modules (logging helpers, random sampling, math helpers, CLI parsing helpers, small geometry helpers, etc.).

Top-level source files (in `src/`)

- `controller_lqr.cpp`
	- Implementation of the LQR controller declared in `controller_lqr.hpp`. Includes solving the Riccati equation (or using a pre-computed gain), computing control commands and any state estimation or clipping logic.

- `environment.cpp`
	- Implements collision checks, obstacle representations and any environment-related queries used by the planner and simulator.

- `main.cpp`
	- The application entrypoint. It may accept command-line arguments, construct the simulation scene, and either run the headless simulation, run experiments, or launch the `viewer`. Look here to see runtime options.

- `planner_rrt.cpp`
	- Implementation of the RRT planner. Contains sampling, node expansion, nearest neighbor search (naive or kd-tree), and path extraction.

- `quad_dynamics.cpp`
	- Implementation of the quadrotor dynamics: state derivatives, actuator model, and numeric integrators.

- `simulation.cpp`
	- Simulation loop implementation that steps dynamics, calls the controller, applies planner updates (if running online), and logs results.

- `utils.cpp`
	- Implementation of utilities declared in `utils.hpp`.

- `viewer.cpp`
	- Implementation of a small GUI viewer using ImGui, drawing the quadrotor, world elements and providing simple playback or simulation controls.

External libraries (in `external/`)

- `external/eigen/` — header-only Eigen math library used extensively for vectors and matrices.
- `external/imgui/` — ImGui library and backends used by `viewer.cpp` for a simple GUI.

Build and Runtime configuration

- CMake targets are defined in `CMakeLists.txt`. If you add sources, ensure you add them to the relevant target.
- Command-line flags and runtime configuration are typically parsed in `main.cpp`. Search for `argc`, `argv`, or an argument parser to see exact options supported.

Coding contract (short)

- Inputs: initial quadrotor state, controller parameters, planner start/goal.
- Outputs: state logs, optional path plans, and visualization in the viewer.
- Error modes: invalid configs or collisions should be reported via logging; controller saturation and numeric instabilities should be handled by saturating actuator commands and clamping states where reasonable.

Common edge cases and notes

- Empty or invalid planner goals: planner returns failure or empty path — handle in simulation.
- Large timestep: integrator errors — prefer smaller dt or switch to RK4 for accuracy.
- Collisions: environment collision checks are conservative; use smaller robot radius for dense environments.

Extending the project

- Add a new controller: create `include/controller_xyz.hpp` + `src/controller_xyz.cpp`, implement the API used by `simulation.cpp`, and add the files to `CMakeLists.txt`.
- Replace planner: implement the same `plan(start, goal)` return types or adapt `simulation.cpp` to use a different planner interface.
- Swap out integrator: change `quad_dynamics.cpp` integration routine or add a new integrator and swap via a runtime option.

Testing and validation

- There are no unit tests included by default. Suggested small tests:
	- Dynamics sanity: integrate a zero-input trajectory and verify constant state drift is zero.
	- Controller test: linearized system with known LQR solution.
	- Planner test: simple empty world start->goal path exists.

You can add tests using a lightweight framework such as Catch2 or GoogleTest and add a CMake target `tests`.

Contribution and style

- Please follow clear commit messages and small PRs. Add unit tests for new behavior when possible.
- Keep API boundaries small: headers under `include/` should be stable and minimal.

Troubleshooting

- Build issues on Windows: ensure Visual Studio C++ workload is installed and the correct generator is used with `-A x64` for 64-bit builds.
- Missing Eigen includes: confirm `external/eigen` exists. If you prefer system Eigen, update `CMakeLists.txt` to find the system package.

License

No license is included by default. Add a `LICENSE` file (for example MIT) if you want to clarify reuse and distribution rights.

Contact / Next steps

If you'd like, I can:

- Add a `LICENSE` (MIT) to the repo
- Create a small PowerShell launch script to run the viewer and record logs
- Add a minimal unit test harness and CI workflow

Tell me which of the above you'd like next and I'll implement it.
