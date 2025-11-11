
#include <cmath>
#include <random>
#include "planner_rrt.hpp"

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

// Find the index of the node nearest to waypoint w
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

// Check if the straight segment from 'from' to 'to' is collision-free
bool PlannerRRT::collisionFreeSegment(const Node& from, const Waypoint& to) const {
    const int numSamples = 20;
    for (int i = 1; i <= numSamples; ++i) {
        double t = static_cast<double>(i) / numSamples;
        double x = from.x + t * (to.x - from.x);
        double y = from.y + t * (to.y - from.y);
        double z = from.z + t * (to.z - from.z);
        if (m_env.isCollision(x, y, z)) {
            return false;
        }
    }
    return true;
}

// Reconstruct the path from goalIndex back to root, then reverse
std::vector<Waypoint> PlannerRRT::reconstructPath(const std::vector<Node>& nodes, int goalIndex) const {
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



// Plan a path from start to goal using RRT
std::vector<Waypoint> PlannerRRT::plan(const QuadState& start, const QuadState& goal) {
    constexpr int maxIterations = 1000;
    constexpr double stepSize = 0.7;
    constexpr double goalThreshold = 0.6;
    std::vector<Node> nodes;
    // Add start node
    nodes.push_back(Node{start.px, start.py, start.pz, -1});
    int goalIdx = -1;
    for (int iter = 0; iter < maxIterations; ++iter) {
        // With some probability, sample the goal directly (goal bias)
        Waypoint rand_wpt;
        if ((iter % 10) == 0) {
            rand_wpt = {goal.px, goal.py, goal.pz};
        } else {
            rand_wpt = sampleRandom();
        }
        int nearest = nearestNode(nodes, rand_wpt);
        if (nearest < 0) continue;
        Waypoint new_wpt = steer(nodes[nearest], rand_wpt, stepSize);
        // Collision check: use Environment's segmentInCollision
        Eigen::Vector3d from(nodes[nearest].x, nodes[nearest].y, nodes[nearest].z);
        Eigen::Vector3d to(new_wpt.x, new_wpt.y, new_wpt.z);
        if (!m_env.segmentInCollision(from, to)) {
            // Add new node
            nodes.push_back(Node{new_wpt.x, new_wpt.y, new_wpt.z, nearest});
            int newIdx = static_cast<int>(nodes.size()) - 1;
            // Check if goal is reached
            double dx = new_wpt.x - goal.px;
            double dy = new_wpt.y - goal.py;
            double dz = new_wpt.z - goal.pz;
            double distGoal = std::sqrt(dx*dx + dy*dy + dz*dz);
            if (distGoal < goalThreshold) {
                // Add goal as a node if segment is collision-free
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
        // Fallback: just return start and goal
        path.push_back({start.px, start.py, start.pz});
        path.push_back({goal.px, goal.py, goal.pz});
    }
    return path;
}


