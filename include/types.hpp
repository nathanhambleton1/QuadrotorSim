#ifndef QUAD_TYPES_HPP
#define QUAD_TYPES_HPP

#include <array>
#include <vector>
#include <string>

// Simple shared types for the quadrotor project

struct QuadState {
    double px=0, py=0, pz=0;   // position
    double vx=0, vy=0, vz=0;   // linear velocity
    double roll=0, pitch=0, yaw=0; // orientation
    double wx=0, wy=0, wz=0;   // angular velocity
};

struct ControlInput {
    double thrust=0;
    double tau_roll=0;
    double tau_pitch=0;
    double tau_yaw=0;
};

#endif // QUAD_TYPES_HPP
