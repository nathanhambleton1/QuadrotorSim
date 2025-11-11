#include "controller_lqr.hpp"
#include <algorithm>

ControllerLQR::ControllerLQR(double mass) : mass_(mass) {
    // Simple PD-like gains for double-integrator model
    // u = -K (x - x_des), x = [p, v]
    K_ <<
        1.5, 0.0, 0.0, 1.0, 0.0, 0.0,   // x
        0.0, 1.5, 0.0, 0.0, 1.0, 0.0,   // y
        0.0, 0.0, 3.0, 0.0, 0.0, 2.0;   // z
}

ControllerLQR::ControllerLQR() : ControllerLQR(1.0) {}

Eigen::Vector3d ControllerLQR::saturate(const Eigen::Vector3d& u) const {
    Eigen::Vector3d v = u;
    const double maxHoriz = 20.0;
    const double maxVert  = 30.0;

    v.x() = std::clamp(v.x(), -maxHoriz, maxHoriz);
    v.y() = std::clamp(v.y(), -maxHoriz, maxHoriz);
    v.z() = std::clamp(v.z(), -maxVert,  maxVert);
    return v;
}

Eigen::Vector3d ControllerLQR::computeControl(const Eigen::VectorXd& x,
                                              const Eigen::VectorXd& x_des) const {
    // x, x_des: 6x1 [px, py, pz, vx, vy, vz]
    Eigen::VectorXd e = x - x_des;   // e = x - x_des
    Eigen::Vector3d u = -K_ * e;     // PD / LQR
    // Gravity compensation on z
    u.z() += mass_ * 9.81;
    return saturate(u);
}

ControlInput ControllerLQR::compute(const QuadState& x, const QuadState& x_des) const {
    Eigen::VectorXd x_vec(6), x_des_vec(6);
    x_vec << x.px, x.py, x.pz, x.vx, x.vy, x.vz;
    x_des_vec << x_des.px, x_des.py, x_des.pz, x_des.vx, x_des.vy, x_des.vz;
    Eigen::Vector3d u = computeControl(x_vec, x_des_vec);

    ControlInput ctrl;
    ctrl.tau_roll  = u.x();
    ctrl.tau_pitch = u.y();
    ctrl.thrust    = u.z();
    ctrl.tau_yaw   = 0.0; // yaw not used here
    return ctrl;
}
