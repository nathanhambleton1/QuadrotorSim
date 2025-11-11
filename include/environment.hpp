#ifndef ENVIRONMENT_HPP
#define ENVIRONMENT_HPP

#include <vector>

struct SphereObstacle {
    double x=0, y=0, z=0, r=0;
};

class Environment {
public:
    Environment();
    bool isCollision(double x, double y, double z) const;
    const std::vector<SphereObstacle>& obstacles() const { return m_obs; }
private:
    std::vector<SphereObstacle> m_obs;
};

#endif // ENVIRONMENT_HPP
