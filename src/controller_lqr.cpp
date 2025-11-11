#include "controller_lqr.hpp"

// ControllerLQR implements a structured PD controller with LQR-like architecture.
// Gains are rough and can be replaced with a true LQR K matrix later.

ControllerLQR::ControllerLQR()
{
    // Gravity (m/s^2)
    m_g = 9.81;

    // Rough PD gains (tune as needed)
    m_kp_xy = 1.0;   // Proportional gain for x/y
    m_kd_xy = 0.5;   // Derivative gain for x/y
    m_kp_z  = 2.0;   // Proportional gain for z
    m_kd_z  = 0.7;   // Derivative gain for z
    m_kp_yaw = 1.0;  // Proportional gain for yaw
    m_kd_yaw = 0.3;  // Derivative gain for yaw
    // These are rough gains; a real LQR K matrix can replace this later.
}

ControlInput ControllerLQR::compute(const QuadState& x, const QuadState& x_des) const
{
    ControlInput u{}; // Zero-initialized

    // Position errors
    double ex = x_des.px - x.px;
    double ey = x_des.py - x.py;
    double ez = x_des.pz - x.pz;

    // Velocity errors (desired vx, vy, vz = 0)
    double evx = 0.0 - x.vx;
    double evy = 0.0 - x.vy;
    double evz = 0.0 - x.vz;

    // Yaw errors (desired yaw_rate = 0)
    double e_yaw  = x_des.yaw - x.yaw;
    double e_wyaw = 0.0 - x.wz;
    // Optionally wrap e_yaw to [-pi, pi] if needed

    // Vertical control (thrust)
    u.thrust = m_g + m_kp_z * ez + m_kd_z * evz;

    // Clamp thrust to [0, 20] to avoid extreme values
    if (u.thrust < 0.0) u.thrust = 0.0;
    if (u.thrust > 20.0) u.thrust = 20.0;

    // Horizontal control (virtual accelerations)
    u.tau_roll  = m_kp_xy * ex + m_kd_xy * evx;   // x axis
    u.tau_pitch = m_kp_xy * ey + m_kd_xy * evy;   // y axis

    // Yaw control
    u.tau_yaw = m_kp_yaw * e_yaw + m_kd_yaw * e_wyaw;

    // This is a structured PD controller playing the role of LQR.
    // The architecture allows plugging in a real LQR gain matrix later.
    return u;
}
