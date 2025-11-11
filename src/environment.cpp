#include "../include/environment.hpp"
#include <cmath>

// Obstacles are simple spheres for now; can be extended to more complex shapes later.
Environment::Environment() {
    // Hardcoded spherical obstacles for visual testing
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

const std::vector<SphereObstacle>& Environment::obstacles() const {
    return m_obs;
}
