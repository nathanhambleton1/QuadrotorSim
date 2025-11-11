
#include "controller_lqr.hpp"
#include <Eigen/Dense>


ControllerLQR::ControllerLQR(double mass) : mass_(mass) {
    K_ <<
        2.5, 0,   0, 1.2, 0,   0,
        0,   2.5, 0, 0,   1.2, 0,
        0,   0,   3.0, 0, 0,   1.5;
}

ControllerLQR::ControllerLQR() : ControllerLQR(1.0) {}
// Compute ControlInput given QuadState
ControlInput ControllerLQR::compute(const QuadState& x, const QuadState& x_des) const {
    // Convert QuadState to Eigen vectors [px, py, pz, vx, vy, vz]
    Eigen::VectorXd x_vec(6), x_des_vec(6);
    x_vec << x.px, x.py, x.pz, x.vx, x.vy, x.vz;
    x_des_vec << x_des.px, x_des.py, x_des.pz, x_des.vx, x_des.vy, x_des.vz;
    Eigen::Vector3d u = computeControl(x_vec, x_des_vec);
    ControlInput ctrl;
    ctrl.tau_roll = u.x();
    ctrl.tau_pitch = u.y();
    ctrl.thrust = u.z();
    ctrl.tau_yaw = 0.0; // No yaw control in LQR
    return ctrl;
}

Eigen::Vector3d ControllerLQR::computeControl(const Eigen::VectorXd& x, const Eigen::VectorXd& x_des) const {
    // x, x_des: 6x1 vectors [px, py, pz, vx, vy, vz]
    Eigen::VectorXd e = x - x_des;
    Eigen::Vector3d u = -K_ * e;
    // Gravity compensation (assume thrust.z is up)
    u.z() += mass_ * 9.81;
    return u;
}
