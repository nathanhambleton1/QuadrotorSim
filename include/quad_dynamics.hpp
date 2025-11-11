#pragma once

#include "types.hpp"
#include <Eigen/Dense>

// Minimal point-mass quadrotor model:
// State:  [px, py, pz, vx, vy, vz, yaw]
// Inputs: [tau_roll, tau_pitch, thrust, tau_yaw]
// tau_* are "virtual forces" here to keep the model simple.

class QuadDynamics {
public:
    QuadDynamics();

    // xdot = f(x, u)
    QuadState derivative(const QuadState& x, const ControlInput& u) const;

    // Simple forward Euler integrator
    QuadState step(const QuadState& x, const ControlInput& u, double dt) const;

private:
    double m_mass; // kg
    double m_g;    // m/s^2
    Eigen::Vector3d g_; // [0, 0, -g]
};
