#pragma once

#include <cstddef>

// Full quadrotor state (we only use a subset in dynamics/controller)
struct QuadState {
    // Position in world frame (m)
    double px{0.0};
    double py{0.0};
    double pz{0.0};

    // Linear velocity in world frame (m/s)
    double vx{0.0};
    double vy{0.0};
    double vz{0.0};

    // Orientation (rad)
    double roll{0.0};
    double pitch{0.0};
    double yaw{0.0};

    // Body angular rates (rad/s)
    double wx{0.0};
    double wy{0.0};
    double wz{0.0};

    QuadState() = default;
};

// Control input to quadrotor (simplified)
struct ControlInput {
    double thrust{0.0};      // vertical force
    double tau_roll{0.0};    // x-direction virtual force
    double tau_pitch{0.0};   // y-direction virtual force
    double tau_yaw{0.0};     // yaw rate (simplified)

    ControlInput() = default;
};
