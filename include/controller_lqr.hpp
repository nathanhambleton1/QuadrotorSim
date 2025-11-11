
#pragma once

#include "types.hpp"


#include <Eigen/Dense>

class ControllerLQR {
public:
    ControllerLQR(double mass);
    ControllerLQR();

    // Compute LQR control input given current and desired state vectors
    Eigen::Vector3d computeControl(const Eigen::VectorXd& x, const Eigen::VectorXd& x_des) const;

    // Compute ControlInput given QuadState
    ControlInput compute(const QuadState& x, const QuadState& x_des) const;

private:
    double mass_;
    Eigen::Matrix<double, 3, 6> K_;
};
