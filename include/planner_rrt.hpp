#ifndef PLANNER_RRT_HPP
#define PLANNER_RRT_HPP

#include "types.hpp"
#include <vector>

struct Waypoint {
    double x=0, y=0, z=0;
};

class Environment; // forward

class PlannerRRT {
public:
    PlannerRRT(const Environment& env);
    std::vector<Waypoint> plan(const QuadState& start, const QuadState& goal);
private:
    const Environment& m_env;
    // private helpers (stubs)
};

#endif // PLANNER_RRT_HPP
