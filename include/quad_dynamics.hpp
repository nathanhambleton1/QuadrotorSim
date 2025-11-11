

#pragma once

#include "types.hpp"
#include <Eigen/Dense>

// Quadrotor state layout (minimal model):
// x = [px, py, pz, vx, vy, vz, yaw]^T
//   px, py, pz: position in world frame (meters)
//   vx, vy, vz: linear velocity in world frame (m/s)
//   yaw: heading (radians)
//
// For a full model, state would be:
// x = [px, py, pz, vx, vy, vz, roll, pitch, yaw, wx, wy, wz]^T
//   roll, pitch, yaw: orientation (radians)
//   wx, wy, wz: body angular rates (rad/s)

class QuadDynamics {
public:
    QuadDynamics();

    // Compute state derivative \dot{x} for given state and control
    QuadState derivative(const QuadState& x, const ControlInput& u) const;

    // Advance state by one time step using forward Euler integration
    QuadState step(const QuadState& x, const ControlInput& u, double dt) const;

private:
    double m_mass; // quadrotor mass (kg)
    double m_g;    // gravity (m/s^2)
    Eigen::Vector3d g_; // gravity vector [0, 0, -g]
};
