
#pragma once

#include "types.hpp"

class ControllerLQR {
public:
    ControllerLQR();

    // Compute control input given current and desired state
    ControlInput compute(const QuadState& x, const QuadState& x_des) const;

private:
    // PD gains for position and yaw
    double m_kp_xy;
    double m_kd_xy;
    double m_kp_z;
    double m_kd_z;
    double m_kp_yaw;
    double m_kd_yaw;
    // Gravity constant
    double m_g;
};
