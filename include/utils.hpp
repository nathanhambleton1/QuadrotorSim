#ifndef UTILS_HPP
#define UTILS_HPP

#include <string>
#include <vector>
#include "types.hpp"

void writeCSV(const std::string& filename, const std::vector<QuadState>& traj);

struct SimulationLogger {
    void push(const QuadState& s) { data.push_back(s); }
    void save(const std::string& filename) const { writeCSV(filename, data); }
    std::vector<QuadState> data;
};

#endif // UTILS_HPP
