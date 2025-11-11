#include "quad_dynamics.hpp"

QuadDynamics::QuadDynamics()
    : m_mass(1.0),
      m_g(9.81),
      g_(0.0, 0.0, -9.81)
{}

// Very simple point-mass model
QuadState QuadDynamics::derivative(const QuadState& x,
                                   const ControlInput& u) const {
    QuadState xdot;

    // Position derivatives are current velocities
    xdot.px = x.vx;
    xdot.py = x.vy;
    xdot.pz = x.vz;

    // Treat tau_roll, tau_pitch, thrust as forces in world frame
    Eigen::Vector3d force(u.tau_roll, u.tau_pitch, u.thrust);
    Eigen::Vector3d acc = force / m_mass + g_;

    xdot.vx = acc.x();
    xdot.vy = acc.y();
    xdot.vz = acc.z();

    // Simple yaw kinematics: tau_yaw is yaw rate
    xdot.yaw = u.tau_yaw;

    // Other attitude components unused
    return xdot;
}

QuadState QuadDynamics::step(const QuadState& x,
                             const ControlInput& u,
                             double dt) const {
    QuadState xdot = derivative(x, u);
    QuadState x_next = x;

    x_next.px   += xdot.px * dt;
    x_next.py   += xdot.py * dt;
    x_next.pz   += xdot.pz * dt;

    x_next.vx   += xdot.vx * dt;
    x_next.vy   += xdot.vy * dt;
    x_next.vz   += xdot.vz * dt;

    x_next.yaw  += xdot.yaw * dt;

    return x_next;
}
