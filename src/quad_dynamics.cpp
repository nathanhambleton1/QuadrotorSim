#include "../include/quad_dynamics.hpp"
#include <cmath>

QuadDynamics::QuadDynamics() {}

QuadState QuadDynamics::derivative(const QuadState& x, const ControlInput& u) const {
    QuadState dx;
    // Very simple placeholder dynamics: thrust affects vz, torques affect angular rates
    dx.px = x.vx;
    dx.py = x.vy;
    dx.pz = x.vz;

    // gravity and thrust (very rough)
    const double g = 9.81;
    dx.vx = 0.0;
    dx.vy = 0.0;
    dx.vz = u.thrust - g;

    // angular states: integrate body rates
    dx.roll = x.wx;
    dx.pitch = x.wy;
    dx.yaw = x.wz;

    dx.wx = u.tau_roll;
    dx.wy = u.tau_pitch;
    dx.wz = u.tau_yaw;

    return dx;
}

QuadState QuadDynamics::step(const QuadState& x, const ControlInput& u, double dt) const {
    // simple Euler integration using derivative
    QuadState dx = derivative(x, u);
    QuadState xn = x;
    xn.px += dx.px * dt;
    xn.py += dx.py * dt;
    xn.pz += dx.pz * dt;

    xn.vx += dx.vx * dt;
    xn.vy += dx.vy * dt;
    xn.vz += dx.vz * dt;

    xn.roll += dx.roll * dt;
    xn.pitch += dx.pitch * dt;
    xn.yaw += dx.yaw * dt;

    xn.wx += dx.wx * dt;
    xn.wy += dx.wy * dt;
    xn.wz += dx.wz * dt;

    return xn;
}
