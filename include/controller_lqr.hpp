#pragma once

#include "types.hpp"
#include <Eigen/Dense>

class ControllerLQR {
public:
    explicit ControllerLQR(double mass);
    ControllerLQR();

    // Core LQR/PD: x, x_des are 6x1 [px, py, pz, vx, vy, vz]
    Eigen::Vector3d computeControl(const Eigen::VectorXd& x,
                                   const Eigen::VectorXd& x_des) const;

    // Convenience wrapper for QuadState
    ControlInput compute(const QuadState& x, const QuadState& x_des) const;

private:
    double mass_;
    Eigen::Matrix<double, 3, 6> K_;

    Eigen::Vector3d saturate(const Eigen::Vector3d& u) const;
};
