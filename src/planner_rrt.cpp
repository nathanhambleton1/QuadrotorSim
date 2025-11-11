#include "planner_rrt.hpp"
#include <cmath>
#include <algorithm>

// Constructor: initializes RNG with a random device
PlannerRRT::PlannerRRT(const Environment& env)
    : m_env(env)
{
    std::random_device rd;
    m_rng = std::mt19937(rd());
}

// Sample a random waypoint within a fixed 3D bounding box
Waypoint PlannerRRT::sampleRandom() {
    std::uniform_real_distribution<double> distX(0.0, 10.0);
    std::uniform_real_distribution<double> distY(-3.0, 3.0);
    std::uniform_real_distribution<double> distZ(0.5, 3.0);
    Waypoint w;
    w.x = distX(m_rng);
    w.y = distY(m_rng);
    w.z = distZ(m_rng);
    return w;
}

int PlannerRRT::nearestNode(const std::vector<Node>& nodes, const Waypoint& w) const {
    int nearestIdx = -1;
    double minDist2 = std::numeric_limits<double>::max();
    for (int i = 0; i < static_cast<int>(nodes.size()); ++i) {
        double dx = nodes[i].x - w.x;
        double dy = nodes[i].y - w.y;
        double dz = nodes[i].z - w.z;
        double dist2 = dx*dx + dy*dy + dz*dz;
        if (dist2 < minDist2) {
            minDist2 = dist2;
            nearestIdx = i;
        }
    }
    return nearestIdx;
}

// Steer from 'from' toward 'to' by at most stepSize
Waypoint PlannerRRT::steer(const Node& from, const Waypoint& to, double stepSize) const {
    double dx = to.x - from.x;
    double dy = to.y - from.y;
    double dz = to.z - from.z;
    double dist = std::sqrt(dx*dx + dy*dy + dz*dz);
    if (dist <= stepSize) {
        return to;
    }
    Waypoint result;
    result.x = from.x + stepSize * dx / dist;
    result.y = from.y + stepSize * dy / dist;
    result.z = from.z + stepSize * dz / dist;
    return result;
}

// Reconstruct the path from goalIndex back to root, then reverse
std::vector<Waypoint> PlannerRRT::reconstructPath(const std::vector<Node>& nodes,
                                                  int goalIndex) const {
    std::vector<Waypoint> path;
    int idx = goalIndex;
    while (idx != -1) {
        const Node& n = nodes[idx];
        path.push_back(Waypoint{n.x, n.y, n.z});
        idx = n.parent;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

// Simple linear densification so path looks smooth and is easy to track
std::vector<Waypoint> PlannerRRT::densifyPath(const std::vector<Waypoint>& coarse,
                                              double maxSegmentLength) const {
    std::vector<Waypoint> dense;
    if (coarse.empty()) return dense;

    dense.push_back(coarse.front());
    for (std::size_t i = 0; i + 1 < coarse.size(); ++i) {
        const auto& a = coarse[i];
        const auto& b = coarse[i + 1];
        double dx = b.x - a.x;
        double dy = b.y - a.y;
        double dz = b.z - a.z;
        double dist = std::sqrt(dx*dx + dy*dy + dz*dz);

        int numSegments = std::max(1, static_cast<int>(std::ceil(dist / maxSegmentLength)));
        for (int s = 1; s < numSegments; ++s) {
            double t = static_cast<double>(s) / numSegments;
            Waypoint p;
            p.x = a.x + t * dx;
            p.y = a.y + t * dy;
            p.z = a.z + t * dz;
            dense.push_back(p);
        }
        dense.push_back(b);
    }
    return dense;
}

// Plan a path from start to goal using RRT
std::vector<Waypoint> PlannerRRT::plan(const QuadState& start, const QuadState& goal) {
    constexpr int    maxIterations = 1500;
    constexpr double stepSize      = 0.7;
    constexpr double goalThreshold = 0.6;

    std::vector<Node> nodes;
    nodes.reserve(maxIterations + 2);
    nodes.push_back(Node{start.px, start.py, start.pz, -1});

    int goalIdx = -1;
    for (int iter = 0; iter < maxIterations; ++iter) {
        Waypoint rand_wpt;
        if ((iter % 10) == 0) {
            rand_wpt = {goal.px, goal.py, goal.pz};
        } else {
            rand_wpt = sampleRandom();
        }

        int nearest = nearestNode(nodes, rand_wpt);
        if (nearest < 0) continue;

        Waypoint new_wpt = steer(nodes[nearest], rand_wpt, stepSize);

        Eigen::Vector3d from(nodes[nearest].x, nodes[nearest].y, nodes[nearest].z);
        Eigen::Vector3d to(new_wpt.x, new_wpt.y, new_wpt.z);

        if (!m_env.segmentInCollision(from, to)) {
            nodes.push_back(Node{new_wpt.x, new_wpt.y, new_wpt.z, nearest});
            int newIdx = static_cast<int>(nodes.size()) - 1;

            double dx = new_wpt.x - goal.px;
            double dy = new_wpt.y - goal.py;
            double dz = new_wpt.z - goal.pz;
            double distGoal = std::sqrt(dx*dx + dy*dy + dz*dz);

            if (distGoal < goalThreshold) {
                Eigen::Vector3d goalVec(goal.px, goal.py, goal.pz);
                if (!m_env.segmentInCollision(to, goalVec)) {
                    nodes.push_back(Node{goal.px, goal.py, goal.pz, newIdx});
                    goalIdx = static_cast<int>(nodes.size()) - 1;
                    break;
                }
            }
        }
    }

    std::vector<Waypoint> path;
    if (goalIdx != -1) {
        path = reconstructPath(nodes, goalIdx);
    } else {
        // Fallback: straight line
        path.push_back({start.px, start.py, start.pz});
        path.push_back({goal.px, goal.py, goal.pz});
    }

    // Densify to make tracking smoother
    path = densifyPath(path, 0.3);
    return path;
}
