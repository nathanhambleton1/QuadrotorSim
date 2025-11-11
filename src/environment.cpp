#include "../include/environment.hpp"
#include <cmath>

Environment::Environment() {
    // Add a couple of hardcoded spherical obstacles
    m_obs.push_back({2.0, 0.0, 1.0, 0.5});
    m_obs.push_back({-1.0, 1.5, 0.5, 0.4});
}

bool Environment::isCollision(double x, double y, double z) const {
    for (const auto& o : m_obs) {
        double dx = x - o.x;
        double dy = y - o.y;
        double dz = z - o.z;
        double d2 = dx*dx + dy*dy + dz*dz;
        if (d2 <= o.r*o.r) return true;
    }
    return false;
}
