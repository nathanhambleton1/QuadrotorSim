https://github.com/user-attachments/assets/db126b61-e186-4ee9-8105-748f6db2b8b0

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

## File-by-file (detailed)

Below is a more detailed description of what each header and source contains and the key functions you may want to look at when preparing the report or extending the project.

- include/
  - `types.hpp`
    - Defines `QuadState` and `ControlInput` PODs used across the codebase. `QuadState` contains position (px,py,pz), velocity (vx,vy,vz), orientation (roll,pitch,yaw) and body rates (wx,wy,wz). `ControlInput` contains thrust and virtual torques (tau_roll, tau_pitch, tau_yaw).

  - `controller_lqr.hpp`
    - Declares `ControllerLQR` with constructors and two main methods:
      - `Eigen::Vector3d computeControl(const Eigen::VectorXd& x, const Eigen::VectorXd& x_des) const;` — low-level compute returning thrust/x/y components.
      - `ControlInput compute(const QuadState& x, const QuadState& x_des) const;` — convenience wrapper producing `ControlInput` used by the dynamics.
    - Implementation detail: the class stores a 3x6 gain matrix `K_` and a `mass_` parameter.

  - `planner_rrt.hpp`
    - Declares `PlannerRRT` and helper types (`Waypoint`, `Node`). Public API:
      - `PlannerRRT(const Environment& env);` — constructor that stores a reference to the environment for collision checks.
      - `std::vector<Waypoint> plan(const QuadState& start, const QuadState& goal);` — returns a densified waypoint list.

  - `environment.hpp`
    - Defines `SphereObstacle` and `Environment` class. Key APIs used by planner:
      - `bool isCollision(double x, double y, double z) const;`
      - `bool segmentInCollision(const Eigen::Vector3d& p1, const Eigen::Vector3d& p2, int samples = 20) const;`
      - Management: `addObstacle`, `removeObstacle`, `loadDefaultObstacles`, `clearObstacles`.

  - `quad_dynamics.hpp`
    - Declares the quadrotor dynamic model and a step integrator used by the simulator. Typical functions:
      - `QuadState step(const QuadState& x, const ControlInput& u, double dt);` — advances state by dt using the implemented integrator.

  - `simulation.hpp`
    - Top-level `Simulation` class that ties planner, controller and dynamics together. Important methods:
      - `bool planPath();` — calls the planner and stores waypoints.
      - `void step(double dt);` — simulation tick: selects a lookahead waypoint, computes control and advances dynamics.
      - `void setStart(...)`, `void setGoal(...)`, `void reset()`.

  - `utils.hpp`
    - Utility functions such as `bool writeCSV(const std::string& filename, const std::vector<QuadState>& traj, double dt);` and obstacle CSV writers.

- src/
  - `controller_lqr.cpp`
    - Implements the fixed-gain controller. Key points:
      - `K_` is initialized with hand-designed gains (PD-like). The control law used is u = -K * (x - x_des) with gravity compensation applied to the thrust component and final saturation via `saturate(...)`.
      - The file contains `computeControl` and the `compute` wrapper that converts `QuadState` into Eigen vectors.

  - `planner_rrt.cpp`
    - RRT planner implementation with the following functions:
      - `sampleRandom()` — samples within a hard-coded 3D bounding box.
      - `nearestNode(...)` — linear nearest search over nodes.
      - `steer(...)` — move toward sampled point by `stepSize`.
      - `segmentInCollision(...)` checks through environment before adding an edge.
      - `reconstructPath(...)` and `densifyPath(...)` — produces final waypoint list used by the controller.
    - Parameters such as `maxIterations`, `stepSize`, and `goalThreshold` are defined near the top of `plan(...)` and can be tuned.

  - `environment.cpp`
    - Implements obstacle storage and the collision-checking helpers used by the planner. `loadDefaultObstacles()` is convenient for demos and `segmentInCollision(...)` samples collision along a segment.

  - `quad_dynamics.cpp`
    - Implements the physics used in `step(...)`. The exact integrator and model are in this file (Euler or RK4-style). This module converts `ControlInput` into acceleration/torque effects and integrates the state.

  - `simulation.cpp`
    - Contains the simulation loop used by `main.cpp`. Important behaviors:
      - Calls `m_planner.plan(m_start, m_goal)` and stores `m_waypoints`.
      - Tracks `m_currentWaypointIndex` and selects a lookahead waypoint (`currentTargetWaypoint(...)`) for the controller.
      - Computes `u = m_controller.compute(x, x_des)` and steps dynamics via `m_dynamics.step(x, u, dt)`.
      - Writes checkpoints via `utils::writeCSV` from `main.cpp`.

  - `main.cpp`
    - Example entrypoint that runs several scenarios (baseline, obstacles, highgoal). Sets up environment (default obstacles or clear), calls `sim.planPath()`, runs the tick loop and writes `traj_<scenario>.csv` files.

  - `utils.cpp`
    - CSV writing utilities for trajectories and obstacles. Useful when creating figures for the report.

## Project completion checklist (Track 1 mapping)

This checklist maps the course Track 1 requirements to the repository artifacts and current completion status. Use it to prepare the final submission and the short report.

- Requirement: Control algorithm (e.g., LQR) implemented and used to stabilize/track the quadrotor.
  - Implemented: Yes (fixed-gain LQR-style PD controller).
  - Key files: `include/controller_lqr.hpp`, `src/controller_lqr.cpp`.
  - Notes: Gains are hard-coded in `controller_lqr.cpp`. If you want to present a computed LQR, add an ARE solver or compute K offline and document it in the report.

- Requirement: Planning algorithm (trajectory or path planner) implemented to avoid obstacles.
  - Implemented: Yes (RRT).
  - Key files: `include/planner_rrt.hpp`, `src/planner_rrt.cpp`.
  - Notes: Planner uses `Environment::segmentInCollision(...)` to ensure edges are collision-free. Returned path is densified for tracking.

- Requirement: Simulation that ties dynamics, planner, and controller to produce collision-free trajectories.
  - Implemented: Yes.
  - Key files: `include/simulation.hpp`, `src/simulation.cpp`, `src/quad_dynamics.cpp`, `src/environment.cpp`.
  - Notes: `main.cpp` contains example scenarios and writes trajectory CSVs for analysis.

- Requirement: Evidence / results (plots, logs, CSVs) for the report.
  - Implemented: Partially — code writes CSVs via `src/utils.cpp`, but CSVs/plots are not yet added to the repo.
  - Key files: `src/utils.cpp`, `main.cpp` (which triggers CSV writing).
  - Next action: Run `quadrotor` to produce example `traj_<scenario>.csv` files and generate plots (I can do this for you).

- Requirement: Final report (≤6 pages two-column) describing methods and results.
  - Implemented: No (report missing). The README now documents what to include.
  - Next action: Draft the LaTeX (IEEE two-column) report, include plots from CSVs, and export PDF for submission.

Checklist summary:

- Code for control + planning + simulation: PRESENT
- Collision checking with obstacles: PRESENT
- CSV output for trajectories: PRESENT (writer implemented, artifacts not produced yet)
- Final written report (PDF): MISSING — required before submission

If you'd like, I can run the headless `quadrotor` scenarios, produce the CSVs, generate figures (3D trajectory + top-down), and draft the 6-page LaTeX report with those figures. Tell me which scenarios you want to include (default: all three from `main.cpp`) and I'll run/build and attach the artifacts.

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
