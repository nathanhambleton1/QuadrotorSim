
#include <cmath>
#include "quad_dynamics.hpp"


// Constructor: set simple physical parameters (placeholder values)
QuadDynamics::QuadDynamics() {
    m_mass = 1.0; // 1 kg point-mass
    m_g = 9.81;   // gravity (m/s^2)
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

    // Linear accelerations (very simplified):
    // tau_roll directly accelerates vx, tau_pitch directly accelerates vy
    // thrust is a vertical acceleration command that must overcome gravity
    xdot.vx = u.tau_roll;              // placeholder mapping
    xdot.vy = u.tau_pitch;             // placeholder mapping
    xdot.vz = u.thrust - m_g;          // thrust minus gravity

    // Attitude and angular rates (simplified placeholders)
    xdot.roll = x.wx;
    xdot.pitch = x.wy;
    xdot.yaw = x.wz;

    // Angular accelerations: only tau_yaw affects wz
    xdot.wx = 0.0;
    xdot.wy = 0.0;
    xdot.wz = u.tau_yaw;

    return xdot;
}


// Advance state by one time step using forward Euler integration
// This is a placeholder integrator; can be replaced with RK4 or other methods later.
QuadState QuadDynamics::step(const QuadState& x, const ControlInput& u, double dt) const {
    QuadState xdot = derivative(x, u);
    QuadState x_next;
    x_next.px = x.px + xdot.px * dt;
    x_next.py = x.py + xdot.py * dt;
    x_next.pz = x.pz + xdot.pz * dt;
    x_next.vx = x.vx + xdot.vx * dt;
    x_next.vy = x.vy + xdot.vy * dt;
    x_next.vz = x.vz + xdot.vz * dt;
    x_next.roll = x.roll + xdot.roll * dt;
    x_next.pitch = x.pitch + xdot.pitch * dt;
    x_next.yaw = x.yaw + xdot.yaw * dt;
    x_next.wx = x.wx + xdot.wx * dt;
    x_next.wy = x.wy + xdot.wy * dt;
    x_next.wz = x.wz + xdot.wz * dt;
    return x_next;
}
