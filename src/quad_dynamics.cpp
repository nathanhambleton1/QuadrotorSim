
#include <cmath>
#include "quad_dynamics.hpp"


// Constructor: set simple physical parameters (placeholder values)
QuadDynamics::QuadDynamics() {
    m_mass = 1.0; // 1 kg point-mass
    m_g = 9.81;   // gravity (m/s^2)
    g_ = Eigen::Vector3d(0.0, 0.0, -m_g);
}


// Compute state derivative \dot{x} for given state and control
// This is a very simplified, linear placeholder model for demonstration purposes only.
// It can be replaced later with a more accurate linearized A/B model or RK4 integrator.
QuadState QuadDynamics::derivative(const QuadState& x, const ControlInput& u) const {
    QuadState xdot; // zero-initialized by default constructor

    // Kinematics: position derivatives are current velocities
    xdot.px = x.vx;
    xdot.py = x.vy;
    xdot.pz = x.vz;

    // --- Explicit force/acceleration model ---
    // Control input as force in world frame (simplified)
    Eigen::Vector3d force(u.tau_roll, u.tau_pitch, u.thrust); // treat as force for this model
    Eigen::Vector3d acc = force / m_mass + g_; // m * v_dot = F + mg
    xdot.vx = acc.x();
    xdot.vy = acc.y();
    xdot.vz = acc.z();

    // --- Yaw dynamics (optional, for report completeness) ---
    xdot.yaw = u.tau_yaw; // tau_yaw as commanded yaw-rate (dummy)

    // --- Placeholders for full attitude (not simulated here) ---
    // xdot.roll = 0.0;
    // xdot.pitch = 0.0;
    // xdot.wx = 0.0;
    // xdot.wy = 0.0;
    // xdot.wz = 0.0;

    return xdot;
}


// Advance state by one time step using forward Euler integration
// This is a placeholder integrator; can be replaced with RK4 or other methods later.
QuadState QuadDynamics::step(const QuadState& x, const ControlInput& u, double dt) const {
    QuadState xdot = derivative(x, u);
    QuadState x_next = x;
    x_next.px += xdot.px * dt;
    x_next.py += xdot.py * dt;
    x_next.pz += xdot.pz * dt;
    x_next.vx += xdot.vx * dt;
    x_next.vy += xdot.vy * dt;
    x_next.vz += xdot.vz * dt;
    x_next.yaw += xdot.yaw * dt;
    // Placeholders for full attitude (not simulated)
    // x_next.roll += xdot.roll * dt;
    // x_next.pitch += xdot.pitch * dt;
    // x_next.wx += xdot.wx * dt;
    // x_next.wy += xdot.wy * dt;
    // x_next.wz += xdot.wz * dt;
    return x_next;
}
