
// Quadrotor Simulation Main
//
// This program sets up an environment, plans a path using RRT, and simulates a quadrotor following the path
// using LQR control and quadrotor dynamics. The resulting trajectory is saved to CSV.

#include <iostream>
#include <vector>
#include <cmath>
#include "types.hpp"
#include "quad_dynamics.hpp"
#include "controller_lqr.hpp"
#include "environment.hpp"
#include "planner_rrt.hpp"
#include "utils.hpp"

int main() {
    // Create environment
    Environment env;

    // Define start and goal states
    QuadState start;
    start.px = 0.0;
    start.py = 0.0;
    start.pz = 1.0;
    // All other fields default to 0

    QuadState goal;
    goal.px = 6.0;
    goal.py = 2.0;
    goal.pz = 1.5;
    // goal.yaw = 0 by default

    // Construct planner
    PlannerRRT planner(env);

    // Plan path
    std::vector<Waypoint> path = planner.plan(start, goal);

    if (path.empty()) {
        std::cerr << "[ERROR] Path planning failed: no path found." << std::endl;
        return 1;
    }
    std::cout << "Planned path with " << path.size() << " waypoints." << std::endl;

    // Construct dynamics and controller
    QuadDynamics dynamics;
    ControllerLQR controller;

    // Simulation parameters
    double dt = 0.01;
    double totalTime = 30.0;
    double waypointTolerance = 0.2;

    std::vector<QuadState> trajectory;
    trajectory.push_back(start);

    QuadState x = start;
    std::size_t currentWaypointIndex = 0;
    int numWaypoints = static_cast<int>(path.size());

    for (double t = 0.0; t < totalTime; t += dt) {
        // Check if we’ve reached the current waypoint
        if (currentWaypointIndex < path.size()) {
            const Waypoint& wp = path[currentWaypointIndex];
            double dx = wp.x - x.px;
            double dy = wp.y - x.py;
            double dz = wp.z - x.pz;
            double dist = std::sqrt(dx*dx + dy*dy + dz*dz);

            if (dist < waypointTolerance) {
                // Move to next waypoint if any
                if (currentWaypointIndex + 1 < path.size()) {
                    currentWaypointIndex++;
                    std::cout << "Reached waypoint " << currentWaypointIndex
                              << " / " << (numWaypoints - 1) << std::endl;
                }
            }
        }

        // Choose desired state based on current waypoint (or goal if finished)
        QuadState x_des = x; // start with current and overwrite position
        if (currentWaypointIndex < path.size()) {
            const Waypoint& wp = path[currentWaypointIndex];
            x_des.px = wp.x;
            x_des.py = wp.y;
            x_des.pz = wp.z;
        } else {
            // if somehow beyond last waypoint, hold at goal
            x_des.px = goal.px;
            x_des.py = goal.py;
            x_des.pz = goal.pz;
        }
        x_des.yaw = 0.0; // keep yaw target at 0

        // Compute control
        ControlInput u = controller.compute(x, x_des);

        // Step dynamics
        x = dynamics.step(x, u, dt);

        // Log state
        trajectory.push_back(x);

        // Optional early exit: if at last waypoint and very close to goal, break
        double dxg = goal.px - x.px;
        double dyg = goal.py - x.py;
        double dzg = goal.pz - x.pz;
        double distGoal = std::sqrt(dxg*dxg + dyg*dyg + dzg*dzg);
        if (currentWaypointIndex == path.size() - 1 && distGoal < waypointTolerance) {
            std::cout << "Reached goal within tolerance at t = " << t << " s" << std::endl;
            break;
        }
    }

    // Write trajectory to CSV
    bool ok = writeCSV("trajectory.csv", trajectory, dt);
    if (ok) {
        std::cout << "Saved trajectory to trajectory.csv" << std::endl;
    } else {
        std::cerr << "Failed to write trajectory.csv" << std::endl;
    }

    return 0;
}
