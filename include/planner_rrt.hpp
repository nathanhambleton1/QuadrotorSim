#pragma once

#include <vector>
#include <random>
#include <limits>
#include <Eigen/Dense>

#include "types.hpp"
#include "environment.hpp"

struct Waypoint {
    double x;
    double y;
    double z;
};

class PlannerRRT {
public:
    PlannerRRT(const Environment& env);
    std::vector<Waypoint> plan(const QuadState& start, const QuadState& goal);

private:
    struct Node {
        double x, y, z;
        int parent; // index into the nodes vector, -1 for root
    };

    const Environment& m_env;
    std::mt19937 m_rng;

    Waypoint sampleRandom();
    int nearestNode(const std::vector<Node>& nodes, const Waypoint& w) const;
    Waypoint steer(const Node& from, const Waypoint& to, double stepSize) const;
    std::vector<Waypoint> reconstructPath(const std::vector<Node>& nodes, int goalIndex) const;
    std::vector<Waypoint> densifyPath(const std::vector<Waypoint>& coarse,
                                      double maxSegmentLength) const;
};
