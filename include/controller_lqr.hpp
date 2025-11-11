#ifndef CONTROLLER_LQR_HPP
#define CONTROLLER_LQR_HPP

#include "types.hpp"

class ControllerLQR {
public:
    ControllerLQR();
    ControlInput compute(const QuadState& x, const QuadState& x_des) const;
private:
    // K gain matrix placeholder
};

#endif // CONTROLLER_LQR_HPP
