
#include "../include/environment.hpp"
#include <cmath>



Environment::Environment() {
    loadDefaultObstacles();
}


void Environment::clearObstacles() {
    m_obs.clear();
}


void Environment::loadDefaultObstacles() {
    m_obs.clear();
    // Hardcoded spherical obstacles for testing the RRT planner
    m_obs.push_back({2.0, 0.0, 1.0, 0.5});   // Obstacle 1
    m_obs.push_back({4.0, 1.0, 1.0, 0.75});  // Obstacle 2
    m_obs.push_back({3.0, -1.0, 0.8, 0.6});  // Obstacle 3
}

bool Environment::isCollision(double x, double y, double z) const {
    // Treat z < 0.0 as collision with the ground
    if (z < 0.0) return true;
    for (const auto& obs : m_obs) {
        double dx = x - obs.x;
        double dy = y - obs.y;
        double dz = z - obs.z;
        double dist2 = dx*dx + dy*dy + dz*dz;
        if (dist2 <= obs.r * obs.r) {
            return true;
        }
    }
    return false;
}

bool Environment::segmentInCollision(const Eigen::Vector3d& p1, const Eigen::Vector3d& p2, int samples) const {
    for (int i = 0; i <= samples; ++i) {
        double t = static_cast<double>(i) / samples;
        Eigen::Vector3d p = (1 - t) * p1 + t * p2;
        if (isCollision(p.x(), p.y(), p.z())) {
            return true;
        }
    }
    return false;
}

const std::vector<SphereObstacle>& Environment::obstacles() const {
    return m_obs;
}

void Environment::updateObstacle(std::size_t idx, double r) {
    if (idx < m_obs.size()) {
        if (r < 0.0) r = 0.0;
        m_obs[idx].r = r;
    }
}
