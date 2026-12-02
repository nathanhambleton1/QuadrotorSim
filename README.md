https://github.com/user-attachments/assets/724a550a-998c-4e17-91e0-73dfc19b1bd0

# QuadrotorSim

This repository provides a compact quadrotor simulation environment used for teaching and rapid experimentation. It implements a simple dynamics model, an RRT planner for collision-free path planning, an LQR-style controller for tracking, and a small ImGui-based viewer for visualization.

This README covers the architecture, build and run instructions (PowerShell and Unix), controller and planner details, the CSV output format, and a file-by-file overview.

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
- Troubleshooting
- Future work
- License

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

## Troubleshooting

- Build problems on Windows: ensure Visual Studio C++ workload is installed and select the correct generator and architecture (`-A x64`).
- Missing headers (Eigen): ensure `external/eigen` is present or modify `CMakeLists.txt` to find a system Eigen.
- If planner returns no path often: adjust sampling bounds, increase `maxIterations`, or check obstacle placements via `sim.env().loadDefaultObstacles()` / `clearObstacles()` in `main.cpp`.

## Future work

- Compute LQR gains from the linearized model (solve the ARE) and compare with the current fixed-gain controller.
- Plot the trajectory CSVs (3D path and top-down view with obstacles).

## License

[MIT](LICENSE). Third-party code under `external/` (Eigen, Dear ImGui, Matplot++) keeps its own license.
