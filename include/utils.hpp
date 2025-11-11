#pragma once

#include <vector>
#include <string>
#include "types.hpp"


// Writes a trajectory to a CSV file. Adds a timestamp column if not present.
// Returns true on success, false on failure.
bool writeCSV(const std::string& filename,
              const std::vector<QuadState>& traj,
              double dt);

// Writes a list of obstacles (center + radius) to a CSV file for plotting.
// Each row: x, y, z, r
// Returns true on success, false on failure.
struct SphereObstacle; // Forward declaration
bool writeObstaclesCSV(const std::string& filename,
                       const std::vector<SphereObstacle>& obstacles);
