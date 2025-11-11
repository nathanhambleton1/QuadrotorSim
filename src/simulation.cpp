#include "simulation.hpp"
#include <iostream>
#include <cmath>
#include <limits>

Simulation::Simulation()
    : m_planner(m_env), m_dynamics(), m_controller()
{
    // default start/goal
    m_start = QuadState();
    m_start.px = 0.0; m_start.py = 0.0; m_start.pz = 1.0;
    m_state = m_start;

    m_goal = QuadState();
    m_goal.px = 6.0; m_goal.py = 2.0; m_goal.pz = 1.5;
}

void Simulation::reset() {
    m_state = m_start;
    m_currentWaypointIndex = 0;
}

void Simulation::setStart(const QuadState& s) {
    m_start = s;
    m_state = s;
    m_currentWaypointIndex = 0;
}

void Simulation::setGoal(const QuadState& g) {
    m_goal = g;
}

Environment& Simulation::env() { return m_env; }
const Environment& Simulation::env() const { return m_env; }

bool Simulation::planPath() {
    m_waypoints = m_planner.plan(m_start, m_goal);
    m_currentWaypointIndex = 0;

    if (m_waypoints.empty()) {
        std::cerr << "[Simulation] planPath: planner returned empty path\n";
        return false;
    }
    return true;
}

// Choose index along path closest to current position, but never go backwards
void Simulation::updateCurrentWaypointIndex(const QuadState& x) {
    if (m_waypoints.empty()) return;

    Eigen::Vector3d p(x.px, x.py, x.pz);
    double bestDist2 = std::numeric_limits<double>::max();
    std::size_t bestIdx = m_currentWaypointIndex;

    for (std::size_t i = m_currentWaypointIndex; i < m_waypoints.size(); ++i) {
        const auto& wp = m_waypoints[i];
        Eigen::Vector3d q(wp.x, wp.y, wp.z);
        double d2 = (p - q).squaredNorm();
        if (d2 < bestDist2) {
            bestDist2 = d2;
            bestIdx = i;
        }
    }

    m_currentWaypointIndex = bestIdx;
}

// Pick target waypoint a few points ahead of current index
Waypoint Simulation::currentTargetWaypoint(const QuadState& x) const {
    (void)x; // currently unused, but kept for future improvements
    if (m_waypoints.empty()) {
        return Waypoint{m_goal.px, m_goal.py, m_goal.pz};
    }

    std::size_t lastIdx = m_waypoints.size() - 1;
    std::size_t targetIdx = m_currentWaypointIndex + lookaheadPoints_;
    if (targetIdx > lastIdx) targetIdx = lastIdx;

    return m_waypoints[targetIdx];
}

void Simulation::step(double dt) {
    QuadState x = m_state;

    // No path: just fly straight to goal
    if (m_waypoints.empty()) {
        QuadState x_des = x;
        x_des.px = m_goal.px;
        x_des.py = m_goal.py;
        x_des.pz = m_goal.pz;
        x_des.yaw = 0.0;

        ControlInput u = m_controller.compute(x, x_des);
        m_state = m_dynamics.step(x, u, dt);
        return;
    }

    // 1) Update which part of the path we are "on"
    updateCurrentWaypointIndex(x);

    // 2) Pick a lookahead target waypoint
    Waypoint target = currentTargetWaypoint(x);

    QuadState x_des = x;
    x_des.px = target.x;
    x_des.py = target.y;
    x_des.pz = target.z;
    x_des.vx = 0.0;
    x_des.vy = 0.0;
    x_des.vz = 0.0;
    x_des.yaw = 0.0;

    // 3) Compute control and step dynamics
    ControlInput u = m_controller.compute(x, x_des);
    QuadState x_next = m_dynamics.step(x, u, dt);
    m_state = x_next;
}
