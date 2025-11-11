#include "simulation.hpp"
#include <iostream>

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
    m_waypoints.clear();
}

void Simulation::setStart(const QuadState& s) {
    m_start = s;
    m_state = s;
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
        std::cerr << "[Simulation] planPath: planner returned empty path" << std::endl;
        return false;
    }
    return true;
}

void Simulation::step(double dt) {
    // If no waypoints, do nothing (or try to move toward goal directly)
    QuadState x = m_state;

    // Determine current desired point
    QuadState x_des = x;
    if (m_currentWaypointIndex < m_waypoints.size()) {
        const Waypoint& wp = m_waypoints[m_currentWaypointIndex];
        x_des.px = wp.x;
        x_des.py = wp.y;
        x_des.pz = wp.z;
    } else {
        x_des.px = m_goal.px;
        x_des.py = m_goal.py;
        x_des.pz = m_goal.pz;
    }
    x_des.yaw = 0.0;

    // Check if reached current waypoint
    if (m_currentWaypointIndex < m_waypoints.size()) {
        const Waypoint& wp = m_waypoints[m_currentWaypointIndex];
        double dx = wp.x - x.px;
        double dy = wp.y - x.py;
        double dz = wp.z - x.pz;
        double dist = std::sqrt(dx*dx + dy*dy + dz*dz);
        if (dist < waypointTolerance_) {
            if (m_currentWaypointIndex + 1 < m_waypoints.size()) {
                ++m_currentWaypointIndex;
            }
        }
    }

    // Compute control and step dynamics
    ControlInput u = m_controller.compute(x, x_des);
    QuadState x_next = m_dynamics.step(x, u, dt);
    m_state = x_next;
}
