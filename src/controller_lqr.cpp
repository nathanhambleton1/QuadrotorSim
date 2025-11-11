#include "controller_lqr.hpp"
#include <Eigen/Dense>
#include <iostream>

ControllerLQR::ControllerLQR(double mass) : mass_(mass) {
    // Better tuned LQR gains for quadrotor control
    // Position gains (stronger) and velocity gains (damping)
    K_ <<
        5.0, 0,   0,   2.5, 0,   0,    // x control: strong position, moderate velocity
        0,   5.0, 0,   0,   2.5, 0,    // y control: strong position, moderate velocity  
        0,   0,   8.0, 0,   0,   3.0;  // z control: strongest (against gravity), good damping
}

ControllerLQR::ControllerLQR() : ControllerLQR(1.0) {}

ControlInput ControllerLQR::compute(const QuadState& x, const QuadState& x_des) const {
    // Convert QuadState to Eigen vectors [px, py, pz, vx, vy, vz]
    Eigen::VectorXd x_vec(6), x_des_vec(6);
    x_vec << x.px, x.py, x.pz, x.vx, x.vy, x.vz;
    x_des_vec << x_des.px, x_des.py, x_des.pz, x_des.vx, x_des.vy, x_des.vz;
    
    Eigen::Vector3d u = computeControl(x_vec, x_des_vec);
    
    ControlInput ctrl;
    
    // Add saturation limits to prevent extreme control inputs
    const double MAX_TORQUE = 3.0;
    const double MAX_THRUST = 20.0;
    const double MIN_THRUST = 0.5;
    
    ctrl.tau_roll = std::max(-MAX_TORQUE, std::min(MAX_TORQUE, u.x()));
    ctrl.tau_pitch = std::max(-MAX_TORQUE, std::min(MAX_TORQUE, u.y()));
    
    // Ensure thrust is always positive and within bounds
    ctrl.thrust = std::max(MIN_THRUST, std::min(MAX_THRUST, u.z()));
    ctrl.tau_yaw = 0.0; // No yaw control in LQR
    
    return ctrl;
}

Eigen::Vector3d ControllerLQR::computeControl(const Eigen::VectorXd& x, const Eigen::VectorXd& x_des) const {
    Eigen::VectorXd e = x - x_des;
    Eigen::Vector3d u = -K_ * e;
    
    // Gravity compensation (more careful)
    u.z() += mass_ * 9.81;
    
    return u;
}