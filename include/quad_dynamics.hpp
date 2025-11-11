
#pragma once

#include "types.hpp"

class QuadDynamics {
public:
    QuadDynamics();

    // Compute state derivative \dot{x} for given state and control
    QuadState derivative(const QuadState& x, const ControlInput& u) const;

    // Advance state by one time step using forward Euler integration
    QuadState step(const QuadState& x, const ControlInput& u, double dt) const;

private:
    double m_mass; // quadrotor mass (kg)
    double m_g;    // gravity (m/s^2)
};
