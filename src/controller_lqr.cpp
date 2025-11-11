#include "../include/controller_lqr.hpp"

ControllerLQR::ControllerLQR() {}

ControlInput ControllerLQR::compute(const QuadState& x, const QuadState& x_des) const {
    ControlInput u;
    // Placeholder: simple P on altitude and zero torques
    double kp_z = 10.0;
    double err_z = x_des.pz - x.pz;
    u.thrust = kp_z * err_z + 9.81; // counter gravity
    u.tau_roll = 0.0;
    u.tau_pitch = 0.0;
    u.tau_yaw = 0.0;
    return u;
}
