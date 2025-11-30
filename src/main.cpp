// Quadrotor Simulation Main
//
// Runs several scenarios: sets up an environment, plans a path using the
// RRT planner, simulates the quadrotor following the path with LQR control,
// and saves the resulting trajectory to CSV.

#include <iostream>
#include <vector>
#include <cmath>

#include "types.hpp"
#include "simulation.hpp"
#include "utils.hpp"
#include "plotting.hpp"

int main() {
    double dt = 0.01;
    double totalTime = 30.0;
    double waypointTolerance = 0.2;

    struct Scenario {
        std::string name;
        bool useObstacles;
        double goalHeight;
    };

    std::vector<Scenario> scenarios = {
        {"baseline",  false, 1.5},
        {"obstacles", true,  1.5},
        {"highgoal",  true,  2.5}
    };

    for (const auto& scenario : scenarios) {
        std::cout << "\n=== Running scenario: " << scenario.name << " ===\n";

        Simulation sim;
        if (scenario.useObstacles) {
            sim.env().loadDefaultObstacles();
            // Export obstacles for plotting
            sim.env().writeObstaclesCSV("output/obstacles.csv");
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

        if (!sim.planPath()) {
            std::cerr << "[ERROR] Path planning failed for scenario " << scenario.name << "\n";
            continue;
        }

        const auto& path = sim.waypoints();
        std::cout << "Planned path with " << path.size() << " waypoints.\n";

        std::vector<QuadState> trajectory;
        trajectory.reserve(static_cast<size_t>(totalTime / dt) + 2);
        trajectory.push_back(sim.state());

        for (double t = 0.0; t < totalTime; t += dt) {
            sim.step(dt);
            QuadState x = sim.state();
            trajectory.push_back(x);

            double dx = goal.px - x.px;
            double dy = goal.py - x.py;
            double dz = goal.pz - x.pz;
            double distGoal = std::sqrt(dx*dx + dy*dy + dz*dz);
            if (distGoal < waypointTolerance) {
                std::cout << "Reached goal within tolerance at t = " << t << " s\n";
                break;
            }
        }

        std::string filename = "traj_" + scenario.name + ".csv";
        if (writeCSV(filename, trajectory, dt)) {
            std::cout << "Saved trajectory to " << filename << "\n";
        } else {
            std::cerr << "Failed to write " << filename << "\n";
        }
    }

    // After running all scenarios and writing CSVs, generate plots.
    Plotting::generateAllPlots();

    return 0;
}
