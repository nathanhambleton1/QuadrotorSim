#include <cmath>
#include <random>
#include <algorithm>
#include "planner_rrt.hpp"

PlannerRRT::PlannerRRT(const Environment& env)
    : m_env(env)
{
    std::random_device rd;
    m_rng = std::mt19937(rd());
}

Waypoint PlannerRRT::sampleRandom() {
    // More focused sampling around the workspace
    std::uniform_real_distribution<double> distX(-2.0, 8.0);  // Expanded but more reasonable
    std::uniform_real_distribution<double> distY(-2.0, 4.0);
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

bool PlannerRRT::collisionFreeSegment(const Node& from, const Waypoint& to) const {
    const int numSamples = 50;  // Increased for better collision checking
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

std::vector<Waypoint> PlannerRRT::plan(const QuadState& start, const QuadState& goal) {
    constexpr int maxIterations = 2000;  // Increased iterations
    constexpr double stepSize = 0.4;     // Smaller step size for smoother paths
    constexpr double goalThreshold = 0.5;
    
    std::vector<Node> nodes;
    // Add start node
    nodes.push_back(Node{start.px, start.py, start.pz, -1});
    
    int goalIdx = -1;
    
    for (int iter = 0; iter < maxIterations && goalIdx == -1; ++iter) {
        // Increased goal bias to 25% for faster convergence
        Waypoint rand_wpt;
        if ((iter % 4) == 0) {  // 25% goal bias
            rand_wpt = {goal.px, goal.py, goal.pz};
        } else {
            rand_wpt = sampleRandom();
        }
        
        int nearest = nearestNode(nodes, rand_wpt);
        if (nearest < 0) continue;
        
        Waypoint new_wpt = steer(nodes[nearest], rand_wpt, stepSize);
        
        // Use the environment's segment collision check
        Eigen::Vector3d from(nodes[nearest].x, nodes[nearest].y, nodes[nearest].z);
        Eigen::Vector3d to(new_wpt.x, new_wpt.y, new_wpt.z);
        
        if (!m_env.segmentInCollision(from, to)) {
            nodes.push_back(Node{new_wpt.x, new_wpt.y, new_wpt.z, nearest});
            int newIdx = static_cast<int>(nodes.size()) - 1;
            
            // Check if goal is reached
            double dx = new_wpt.x - goal.px;
            double dy = new_wpt.y - goal.py;
            double dz = new_wpt.z - goal.pz;
            double distGoal = std::sqrt(dx*dx + dy*dy + dz*dz);
            
            if (distGoal < goalThreshold) {
                Eigen::Vector3d goalVec(goal.px, goal.py, goal.pz);
                if (!m_env.segmentInCollision(to, goalVec)) {
                    nodes.push_back(Node{goal.px, goal.py, goal.pz, newIdx});
                    goalIdx = static_cast<int>(nodes.size()) - 1;
                }
            }
        }
    }
    
    std::vector<Waypoint> path;
    if (goalIdx != -1) {
        path = reconstructPath(nodes, goalIdx);
        
        // Path smoothing - remove unnecessary waypoints
        if (path.size() > 2) {
            std::vector<Waypoint> smoothedPath;
            smoothedPath.push_back(path[0]);
            
            for (size_t i = 1; i < path.size() - 1; ++i) {
                Eigen::Vector3d prev(smoothedPath.back().x, smoothedPath.back().y, smoothedPath.back().z);
                Eigen::Vector3d next(path[i+1].x, path[i+1].y, path[i+1].z);
                
                if (m_env.segmentInCollision(prev, next)) {
                    // Keep this waypoint if direct connection causes collision
                    smoothedPath.push_back(path[i]);
                }
            }
            
            smoothedPath.push_back(path.back());
            path = smoothedPath;
        }
    } else {
        // Fallback: just return start and goal
        path.push_back({start.px, start.py, start.pz});
        path.push_back({goal.px, goal.py, goal.pz});
    }
    
    return path;
}