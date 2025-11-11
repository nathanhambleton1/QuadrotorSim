#pragma once

#include <vector>
#include <string>
#include "types.hpp"

// Writes a trajectory to a CSV file. Returns true on success, false on failure.
bool writeCSV(const std::string& filename,
              const std::vector<QuadState>& traj,
              double dt);
