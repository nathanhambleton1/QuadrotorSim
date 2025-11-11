#pragma once
#include <cstddef>

struct QuadState {
    double px{0.0};
    double py{0.0};
    double pz{0.0};
    double vx{0.0};
    double vy{0.0};
    double vz{0.0};
    double roll{0.0};
    double pitch{0.0};
    double yaw{0.0};
    double wx{0.0};
    double wy{0.0};
    double wz{0.0};
    
    QuadState() = default;
};

struct ControlInput {
    double thrust{0.0};
    double tau_roll{0.0};
    double tau_pitch{0.0};
    double tau_yaw{0.0};
    ControlInput() = default;
};

// Add these operator overloads for RK4 integration
inline QuadState operator+(const QuadState& a, const QuadState& b) {
    QuadState result;
    result.px = a.px + b.px;
    result.py = a.py + b.py;
    result.pz = a.pz + b.pz;
    result.vx = a.vx + b.vx;
    result.vy = a.vy + b.vy;
    result.vz = a.vz + b.vz;
    result.roll = a.roll + b.roll;
    result.pitch = a.pitch + b.pitch;
    result.yaw = a.yaw + b.yaw;
    result.wx = a.wx + b.wx;
    result.wy = a.wy + b.wy;
    result.wz = a.wz + b.wz;
    return result;
}

inline QuadState operator*(const QuadState& a, double scalar) {
    QuadState result;
    result.px = a.px * scalar;
    result.py = a.py * scalar;
    result.pz = a.pz * scalar;
    result.vx = a.vx * scalar;
    result.vy = a.vy * scalar;
    result.vz = a.vz * scalar;
    result.roll = a.roll * scalar;
    result.pitch = a.pitch * scalar;
    result.yaw = a.yaw * scalar;
    result.wx = a.wx * scalar;
    result.wy = a.wy * scalar;
    result.wz = a.wz * scalar;
    return result;
}