# QuadrotorSim — Documentation

This repository provides a compact quadrotor simulation environment used for teaching and rapid experimentation. It implements a simple dynamics model, an RRT planner for collision-free path planning, an LQR-style controller for tracking, and a small ImGui-based viewer for visualization.

This README gives an expanded, practical guide: architecture, build/run instructions (PowerShell and Unix), file-by-file descriptions, implementation notes (controller and planner details), the CSV output format, guidance for preparing the course report, and suggested next steps.

## Quick status

- Planner: RRT (implemented in `src/planner_rrt.cpp`) — produces a densified Euclidean waypoint list.
- Controller: LQR-style / PD-like feedback (implemented in `src/controller_lqr.cpp`) — fixed K gains with gravity compensation and saturation. See "Controller details" below.
- Simulator: `src/simulation.cpp` wires planner, controller and dynamics and writes trajectories to CSV (`src/utils.cpp`).

## Table of contents

- High-level architecture
- Build & run (PowerShell + Unix)
- Controller details
- Planner details
- Simulation and environment
- CSV / outputs
- File-by-file overview
- Preparing the course report (what to include)
- Troubleshooting and next steps

## High-level architecture

- `include/` — public headers describing types, dynamics, planner API, controller API and utilities.
- `src/` — implementation of the simulator, controllers, planner, viewer and the `main` entrypoint.
- `external/` — third-party libraries bundled with the project (Eigen and ImGui are provided here).
- `CMakeLists.txt` — top-level CMake configuration that builds the `quadrotor` (headless) and `viewer` binaries.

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
- ImGui (in `external/imgui`) — GUI for the viewer

If you prefer system packages for Eigen/ImGui, update `CMakeLists.txt` accordingly.

## Build instructions

Windows (PowerShell) — Visual Studio generator example:

```powershell
# from repository root
mkdir build; cd build
cmake -G "Visual Studio 16 2019" -A x64 ..
cmake --build . --config Debug
```

Notes:

- Replace generator name with your Visual Studio version if needed (e.g., "Visual Studio 17 2022").
- If you want a single-config generator on Windows (Ninja), use the corresponding generator and specify CMAKE_BUILD_TYPE.

Unix-like (Linux/macOS) — out-of-source build using Make or Ninja:

```bash
mkdir build; cd build
cmake -S .. -B .
cmake --build . --config Release
```

After a successful build, executables are in `build/` (or generator-specific subfolders). Typical binaries:

- `quadrotor` — headless simulation that runs scenarios in `main.cpp` and writes CSV trajectories
- `viewer` — launches a GUI to visualize the simulation

## Run the examples (PowerShell)

From repository root after a build (example path for Visual Studio Debug generator):

```powershell
& .\build\Debug\quadrotor.exe
# or to run the GUI viewer
& .\build\Debug\viewer.exe
```

`main.cpp` runs a set of example scenarios (baseline, obstacles, highgoal), simulates each, and writes CSV files named `traj_<scenario>.csv` in the working directory.

## Controller details

- Implemented class: `ControllerLQR` (`include/controller_lqr.hpp`, `src/controller_lqr.cpp`).
- Interface: `ControlInput compute(const QuadState& x, const QuadState& x_des)` — returns thrust and virtual torques used by the simplified dynamics.
- Implementation details:
  - The code uses a fixed 3x6 gain matrix `K_` (PD-like feedback) rather than solving the Algebraic Riccati Equation at runtime. The feedback law is u = -K * (x - x_des).
  - Gravity compensation is added to the z-component: thrust += mass * 9.81.
  - Actuator saturation is applied in `saturate(...)` to prevent unbounded commands.

Important note for the report: If you call this a "LQR" controller, explicitly state that the gains are pre-chosen (PD-style) and not computed by an ARE solver in the code. If you want a runtime LQR, we can add a small routine to compute K by solving the continuous-time ARE.

## Planner details

- Implemented class: `PlannerRRT` (`include/planner_rrt.hpp`, `src/planner_rrt.cpp`).
- Behavior:
  - Samples in a user-specified (hard-coded) bounding box.
  - Uses naive nearest neighbor search (linear scan over nodes).
  - Performs collision checking by discretizing segments and calling `Environment::segmentInCollision(...)` before adding edges.
  - If a goal is found within `goalThreshold`, it connects to the goal; otherwise falls back to a straight-line path.
  - The returned path is densified by `densifyPath(...)` to produce smoothly spaced waypoints for the controller to track.

Planner parameters (in code): `maxIterations`, `stepSize`, `goalThreshold` — change in `src/planner_rrt.cpp` as needed.

## Simulation and environment

- Orchestration: `src/simulation.cpp` constructs the planner, dynamics and controller. Typical per-step logic:
  1. If no waypoints, plan with `m_planner.plan(start, goal)`.
  2. Update current waypoint index using nearest along the path (never moves backwards).
 3. Pick a look-ahead waypoint and set `x_des` accordingly (position + zero velocity).
 4. Compute control `u = m_controller.compute(x, x_des)` and step dynamics `m_dynamics.step(x, u, dt)`.

- Environment collision API: `include/environment.hpp` defines `segmentInCollision(...)` and `isCollision(...)`. The planner uses `segmentInCollision(...)` before adding an edge.

## CSV output format

- Trajectories are written by `src/utils.cpp` using `writeCSV(filename, trajectory, dt)`.
- CSV columns: timestamp, px, py, pz, vx, vy, vz, roll, pitch, yaw, wx, wy, wz
- Filenames: `traj_<scenario>.csv` (where scenario is `baseline`, `obstacles`, `highgoal`, etc.)

Use these CSVs to generate plots for the report (3D trajectory, XY map with obstacles, time histories).

## File-by-file overview (short)

- include/
  - `types.hpp` — `QuadState`, `ControlInput` PODs.
  - `controller_lqr.hpp` — controller API.
  - `planner_rrt.hpp` — RRT planner API.
  - `environment.hpp` — obstacle types and collision queries.
  - `quad_dynamics.hpp` — dynamics + integrator declarations.
  - `simulation.hpp` — top-level simulation class.
  - `utils.hpp` — CSV writer, helpers.

- src/
  - `controller_lqr.cpp` — fixed-gain controller implementation.
  - `planner_rrt.cpp` — RRT implementation (sampling, steering, collision checks, densify).
  - `environment.cpp` — obstacle management and collision checks.
  - `quad_dynamics.cpp` — step integrator and dynamics model.
  - `simulation.cpp` — simulation loop and waypoint tracking.
  - `main.cpp` — example scenarios and CSV logging (entrypoint).
  - `utils.cpp` — CSV writing utilities.

## Preparing the course report (what to include)

Your final submission for Track 1 should include code (this repository) and a report (≤6 pages, two-column). The report should contain at minimum:

1. Abstract: one-paragraph summary of what you implemented and results.
2. Introduction/Background: problem motivation and related approaches.
3. Methods: detailed math for the dynamics, control law used (explicitly show K matrix and gravity compensation), planner algorithm (RRT pseudocode and parameter choices), and simulation parameters (dt, integrator, robot model).
4. Results: plots and discussion. Include at least one 3D trajectory plot and a top-down map with obstacles and planned path. Use CSV files produced by the code for plots.
5. Discussion: design choices (e.g., why fixed-K vs runtime LQR), limitations, and future improvements.
6. Conclusion and references.

Practical note: explicitly state whether your controller is a pre-tuned PD/LQR-style controller or a full LQR computed from A/B and Q/R. If needed, I can help compute LQR gains (solve ARE) and add that to the code.

## Troubleshooting

- Build problems on Windows: ensure Visual Studio C++ workload is installed and select the correct generator and architecture (`-A x64`).
- Missing headers (Eigen): ensure `external/eigen` is present or modify `CMakeLists.txt` to find a system Eigen.
- If planner returns no path often: adjust sampling bounds, increase `maxIterations`, or check obstacle placements via `sim.env().loadDefaultObstacles()` / `clearObstacles()` in `main.cpp`.

## Recommended next steps (I can do these for you)

1. Generate trajectory CSVs by running the examples and produce plots (Python/matplotlib). I can create the plotting script and produce figures.
2. Draft a two-column LaTeX report (≤6 pages) using your chosen figures and the method descriptions. I can prepare the template and populate it with code excerpts and figures.
3. Implement a formal continuous-time LQR gain computation (solve ARE) and compare performance with the current fixed-gain controller.

Tell me which of the above you'd like me to do next (for example: "run the simulation and make plots" or "draft the LaTeX report") and I'll proceed.

## License

No license file is included by default. If you want me to add an MIT license, say so and I will add `LICENSE` to the repo.

## Contact

If you need additional edits, plots or an actual run of the simulation to produce example CSV files and images for the report, let me know which scenario(s) to run and I'll produce them and attach the artifacts.

---
Updated README to be more actionable and to capture implementation details needed for the course report.
