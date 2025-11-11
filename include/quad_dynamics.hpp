#ifndef QUAD_DYNAMICS_HPP
#define QUAD_DYNAMICS_HPP

#include "types.hpp"

class QuadDynamics {
public:
    QuadDynamics();
    QuadState derivative(const QuadState& x, const ControlInput& u) const;
    QuadState step(const QuadState& x, const ControlInput& u, double dt) const;
private:
    // placeholder for linearized matrices or parameters
};

#endif // QUAD_DYNAMICS_HPP
