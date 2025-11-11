#include <cmath>
#include "quad_dynamics.hpp"

QuadDynamics::QuadDynamics() {
    m_mass = 1.0; // 1 kg point-mass
    m_g = 9.81;   // gravity (m/s^2)
    g_ = Eigen::Vector3d(0.0, 0.0, -m_g);
}

QuadState QuadDynamics::derivative(const QuadState& x, const ControlInput& u) const {
    QuadState xdot;

    // Kinematics: position derivatives are current velocities
    xdot.px = x.vx;
    xdot.py = x.vy;
    xdot.pz = x.vz;

    // Improved dynamics model with damping
    const double LINEAR_DAMPING = 0.1; // Air resistance
    
    // Control input as acceleration in world frame
    Eigen::Vector3d acc;
    acc.x() = u.tau_roll / m_mass - LINEAR_DAMPING * x.vx;
    acc.y() = u.tau_pitch / m_mass - LINEAR_DAMPING * x.vy;
    acc.z() = u.thrust / m_mass - m_g - LINEAR_DAMPING * x.vz;
    
    xdot.vx = acc.x();
    xdot.vy = acc.y();
    xdot.vz = acc.z();

    // Yaw dynamics
    xdot.yaw = u.tau_yaw;

    return xdot;
}

QuadState QuadDynamics::step(const QuadState& x, const ControlInput& u, double dt) const {
    // Use RK4 integration for better accuracy
    QuadState k1 = derivative(x, u);
    QuadState k2 = derivative(x + k1 * (dt/2.0), u);
    QuadState k3 = derivative(x + k2 * (dt/2.0), u);  
    QuadState k4 = derivative(x + k3 * dt, u);
    
    QuadState x_next = x + (k1 + k2*2.0 + k3*2.0 + k4) * (dt/6.0);
    return x_next;
}
