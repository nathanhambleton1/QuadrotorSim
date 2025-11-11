
#pragma once
#include <vector>
#include <Eigen/Dense>

// Simple spherical obstacle
struct Obstacle {
    Eigen::Vector3d center;
    double radius;
};

class Environment {
public:
    Environment();

    // Start / goal in world coordinates
    Eigen::Vector3d getStart() const;
    Eigen::Vector3d getGoal() const;

    // Obstacles in the environment (spheres)
    const std::vector<Obstacle>& getObstacles() const;

    // Collision checking API using Eigen vectors
    bool isInCollision(const Eigen::Vector3d& p) const;

    // Backwards-compatible shims (existing code may call these)
    bool isCollision(double x, double y, double z) const;
    const std::vector<Obstacle>& obstacles() const;

private:
    std::vector<Obstacle> obstacles_;
    Eigen::Vector3d start_;
    Eigen::Vector3d goal_;
};
