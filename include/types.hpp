
#pragma once

// Minimal standard header for size_t if needed in future
#include <cstddef>

// Represents the full state of a simplified quadrotor
struct QuadState {
    // Position in world frame (meters)
    double px{0.0};
    double py{0.0};
    double pz{0.0};
    // Linear velocity in world frame (m/s)
    double vx{0.0};
    double vy{0.0};
    double vz{0.0};
    // Orientation angles (radians)
    double roll{0.0};
    double pitch{0.0};
    double yaw{0.0};
    // Body angular rates (rad/s)
    double wx{0.0};
    double wy{0.0};
    double wz{0.0};
    // Default constructor
    QuadState() = default;
};

// Represents control input to the quadrotor
struct ControlInput {
    double thrust{0.0};      // Overall thrust command (vertical accel placeholder)
    double tau_roll{0.0};    // Command influencing motion in x
    double tau_pitch{0.0};   // Command influencing motion in y
    double tau_yaw{0.0};     // Command influencing yaw
    // Default constructor
    ControlInput() = default;
};
