#include "environment.hpp"
#include <fstream>
#include <iomanip>
#include <filesystem>
#include <cmath>

Environment::Environment() {
    loadDefaultObstacles();
}

void Environment::clearObstacles() {
    m_obs.clear();
}

void Environment::loadDefaultObstacles() {
    m_obs.clear();
    // Hardcoded spherical obstacles for testing
    m_obs.push_back({2.0,  0.0, 1.0, 0.5});
    m_obs.push_back({4.0,  1.0, 1.0, 0.75});
    m_obs.push_back({3.0, -1.0, 0.8, 0.6});
}

bool Environment::isCollision(double x, double y, double z) const {
    // Ground at z = 0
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

bool Environment::segmentInCollision(const Eigen::Vector3d& p1,
                                     const Eigen::Vector3d& p2,
                                     int samples) const {
    for (int i = 0; i <= samples; ++i) {
        double t = static_cast<double>(i) / samples;
        Eigen::Vector3d p = (1.0 - t) * p1 + t * p2;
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

void Environment::updateObstaclePosition(std::size_t idx, double x, double y, double z) {
    if (idx < m_obs.size()) {
        m_obs[idx].x = x;
        m_obs[idx].y = y;
        m_obs[idx].z = z;
    }
}

void Environment::addObstacle(double x, double y, double z, double r) {
    SphereObstacle s;
    s.x = x; s.y = y; s.z = z; s.r = r;
    m_obs.push_back(s);
}

void Environment::removeObstacle(std::size_t idx) {
    if (idx < m_obs.size()) {
        m_obs.erase(m_obs.begin() + static_cast<long>(idx));
    }
}

void Environment::writeObstaclesCSV(const std::string& filename) const {
    // Ensure parent directory exists
    try {
        std::filesystem::path p(filename);
        if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
    } catch (...) {
        // ignore filesystem errors and attempt to open file anyway
    }
    std::ofstream ofs(filename);
    if (!ofs) return;
    ofs << "cx,cy,cz,r\n";
    ofs << std::fixed << std::setprecision(6);
    for (const auto& o : m_obs) {
        ofs << o.x << "," << o.y << "," << o.z << "," << o.r << "\n";
    }
}
