
// Quadrotor Simulation Main
//
// This program runs several scenarios: it sets up an environment, plans a path using the
// built-in RRT planner via the Simulation class, simulates the quadrotor following the path
// using LQR control and quadrotor dynamics, and saves the resulting trajectory to CSV.

#include <iostream>
#include <vector>
#include <cmath>
#include "types.hpp"
#include "simulation.hpp"
#include "utils.hpp"

int main() {
    // Simulation parameters
    double dt = 0.01;
    double totalTime = 30.0;
    double waypointTolerance = 0.2;

    struct Scenario {
        std::string name;
        bool useObstacles;
        double goalHeight;
    };
    std::vector<Scenario> scenarios = {
        {"baseline", false, 1.5},
        {"obstacles", true, 1.5},
        {"highgoal", true, 2.5}
    };

    for (const auto& scenario : scenarios) {
        std::cout << "\n=== Running scenario: " << scenario.name << " ===" << std::endl;

        Simulation sim;
        if (scenario.useObstacles) {
            sim.env().loadDefaultObstacles();
        } else {
            sim.env().clearObstacles();
        }

        QuadState start;
        start.px = 0.0; start.py = 0.0; start.pz = 1.0;

        QuadState goal;
        goal.px = 6.0; goal.py = 2.0; goal.pz = scenario.goalHeight;

        sim.setStart(start);
        sim.setGoal(goal);
        sim.setWaypointTolerance(waypointTolerance);

        bool okPlan = sim.planPath();
        if (!okPlan) {
            std::cerr << "[ERROR] Path planning failed: no path found for scenario " << scenario.name << std::endl;
            continue;
        }

        const auto& path = sim.waypoints();
        std::cout << "Planned path with " << path.size() << " waypoints." << std::endl;

        std::vector<QuadState> trajectory;
        trajectory.push_back(sim.state());

        for (double t = 0.0; t < totalTime; t += dt) {
            sim.step(dt);
            QuadState x = sim.state();
            trajectory.push_back(x);

            double dxg = goal.px - x.px;
            double dyg = goal.py - x.py;
            double dzg = goal.pz - x.pz;
            double distGoal = std::sqrt(dxg*dxg + dyg*dyg + dzg*dzg);
            if (distGoal < waypointTolerance) {
                std::cout << "Reached goal within tolerance at t = " << t << " s" << std::endl;
                break;
            }
        }

        std::string filename = "traj_" + scenario.name + ".csv";
        bool ok = writeCSV(filename, trajectory, dt);
        if (ok) {
            std::cout << "Saved trajectory to " << filename << std::endl;
        } else {
            std::cerr << "Failed to write " << filename << std::endl;
        }
    }

    return 0;
}
