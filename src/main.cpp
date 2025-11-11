#include <iostream>
#include <vector>
#include <chrono>

#include "../include/types.hpp"
#include "../include/environment.hpp"
#include "../include/planner_rrt.hpp"
#include "../include/quad_dynamics.hpp"
#include "../include/controller_lqr.hpp"
#include "../include/utils.hpp"

int main() {
    std::cout << "Quadrotor sim skeleton starting...\n";

    Environment env;
    QuadDynamics quad;
    ControllerLQR ctrl;
    PlannerRRT planner(env);

    QuadState start;
    start.px = 0; start.py = 0; start.pz = 0;

    QuadState goal;
    goal.px = 5; goal.py = 0; goal.pz = 2;

    auto path = planner.plan(start, goal);

    SimulationLogger logger;

    double dt = 0.01;
    const double sim_t = 5.0;

    QuadState x = start;
    size_t next_wp = 0;

    for (double t = 0.0; t < sim_t; t += dt) {
        // choose desired waypoint (simple)
        QuadState x_des = goal;
        if (next_wp < path.size()) {
            x_des.px = path[next_wp].x;
            x_des.py = path[next_wp].y;
            x_des.pz = path[next_wp].z;
        }

        ControlInput u = ctrl.compute(x, x_des);
        x = quad.step(x, u, dt);

        logger.push(x);

        // advance waypoint if close
        double dx = x.px - x_des.px;
        double dy = x.py - x_des.py;
        double dz = x.pz - x_des.pz;
        double dist2 = dx*dx + dy*dy + dz*dz;
        if (dist2 < 0.01 && next_wp + 1 < path.size()) next_wp++;
    }

    logger.save("plots/trajectory.csv");
    std::cout << "Simulation finished. CSV written to plots/trajectory.csv\n";
    return 0;
}
