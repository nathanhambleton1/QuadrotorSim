#pragma once

#include "environment.hpp"
#include "planner_rrt.hpp"
#include "quad_dynamics.hpp"
#include "controller_lqr.hpp"
#include "types.hpp"
#include <Eigen/Dense>
#include <vector>
#include <string>

class Simulation {
public:
    Simulation();

    // Configure/reset
    void reset();
    void setStart(const QuadState& s);
    void setGoal(const QuadState& g);
    Environment& env();
    const Environment& env() const;

    // Planning
    bool planPath(); // run RRT, fill m_waypoints

    // Stepping
    void step(double dt);

    // Accessors
    const std::vector<Waypoint>& waypoints() const { return m_waypoints; }
    QuadState state() const { return m_state; }
    Eigen::Vector3d position() const { return Eigen::Vector3d(m_state.px, m_state.py, m_state.pz); }

    void setWaypointTolerance(double tol) { waypointTolerance_ = tol; }

private:
    Environment m_env;
    PlannerRRT m_planner;
    QuadDynamics m_dynamics;
    ControllerLQR m_controller;

    QuadState m_start;
    QuadState m_state;
    QuadState m_goal;

    std::vector<Waypoint> m_waypoints;
    std::size_t m_currentWaypointIndex{0};
    double waypointTolerance_{0.2};
};