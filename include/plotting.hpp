#pragma once

#include <string>
#include <Eigen/Dense>

namespace Plotting {

void generateAllPlots();

void generateBaselinePlots(const std::string& csvPath, const Eigen::Vector3d& goal);

void generateObstaclesPlots(const std::string& trajCsvPath, const std::string& obstaclesCsvPath, const Eigen::Vector3d& goal);

void generateHighgoalPlots(const std::string& csvPath, const Eigen::Vector3d& goal, const std::string& obstaclesCsvPath = "");

void generateMetricsSummary();

} // namespace Plotting
