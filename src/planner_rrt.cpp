#include "../include/planner_rrt.hpp"
#include "../include/environment.hpp"

PlannerRRT::PlannerRRT(const Environment& env) : m_env(env) {}

std::vector<Waypoint> PlannerRRT::plan(const QuadState& start, const QuadState& goal) {
    // Very small stub planner: return a straight-line plan of two waypoints
    std::vector<Waypoint> path;
    Waypoint w0{start.px, start.py, start.pz};
    Waypoint w1{goal.px, goal.py, goal.pz};
    path.push_back(w0);
    path.push_back(w1);
    return path;
}
