#pragma once

#include <vector>
#include <Eigen/Dense>

struct SphereObstacle {
    double x;
    double y;
    double z;
    double r;
};

class Environment {
public:
    Environment();

    void clearObstacles();
    void loadDefaultObstacles();

    bool isCollision(double x, double y, double z) const;
    bool segmentInCollision(const Eigen::Vector3d& p1,
                            const Eigen::Vector3d& p2,
                            int samples = 20) const;

    const std::vector<SphereObstacle>& obstacles() const;

    // Update obstacle radius at runtime
    void updateObstacle(std::size_t idx, double r);

private:
    std::vector<SphereObstacle> m_obs;
};
