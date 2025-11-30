#include "plotting.hpp"

#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>
#include <cmath>
#include <iostream>
#include <limits>

#ifdef USE_MATPLOT
#include <matplot/matplot.h>
#endif

namespace fs = std::filesystem;

struct TrajectorySample {
    double t{0.0};
    double px{0.0}, py{0.0}, pz{0.0};
};

struct SphereObstacle {
    double cx{0.0}, cy{0.0}, cz{0.0}, r{0.0};
};

static std::vector<SphereObstacle> loadObstaclesCSV(const std::string& csvPath) {
    std::vector<SphereObstacle> out;
    std::ifstream ifs(csvPath);
    if (!ifs.is_open()) {
        std::cerr << "Failed to open obstacles CSV: " << csvPath << "\n";
        return out;
    }
    std::string line;
    // Read header
    if (!std::getline(ifs, line)) return out;

    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string item;
        SphereObstacle s;
        if (!std::getline(ss, item, ',')) continue;
        s.cx = std::stod(item);
        if (!std::getline(ss, item, ',')) continue;
        s.cy = std::stod(item);
        if (!std::getline(ss, item, ',')) continue;
        s.cz = std::stod(item);
        if (!std::getline(ss, item, ',')) continue;
        s.r = std::stod(item);
        out.push_back(s);
    }
    return out;
}

static std::vector<TrajectorySample> loadTrajectoryCSV(const std::string& csvPath) {
    std::vector<TrajectorySample> out;
    std::ifstream ifs(csvPath);
    if (!ifs.is_open()) {
        std::cerr << "Failed to open trajectory CSV: " << csvPath << "\n";
        return out;
    }
    std::string line;
    // Read header
    if (!std::getline(ifs, line)) return out;

    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string item;
        TrajectorySample s;
        // Columns: timestamp,px,py,pz,vx,vy,vz,roll,pitch,yaw,wx,wy,wz
        // We only parse first 4 columns
        if (!std::getline(ss, item, ',')) continue;
        s.t = std::stod(item);
        if (!std::getline(ss, item, ',')) continue;
        s.px = std::stod(item);
        if (!std::getline(ss, item, ',')) continue;
        s.py = std::stod(item);
        if (!std::getline(ss, item, ',')) continue;
        s.pz = std::stod(item);
        out.push_back(s);
    }
    return out;
}

// Helper: compute total path length (meters)
static double computePathLength(const std::vector<TrajectorySample>& samples) {
    double path_length = 0.0;
    if (samples.size() < 2) return 0.0;
    for (size_t i = 1; i < samples.size(); ++i) {
        double dx = samples[i].px - samples[i-1].px;
        double dy = samples[i].py - samples[i-1].py;
        double dz = samples[i].pz - samples[i-1].pz;
        path_length += std::sqrt(dx*dx + dy*dy + dz*dz);
    }
    return path_length;
}

// Helper: compute RMS error, max error, and time-to-goal (threshold r_goal)
static void computeErrorMetrics(const std::vector<TrajectorySample>& samples,
                                const Eigen::Vector3d& goal,
                                double r_goal,
                                double &out_rms,
                                double &out_max,
                                double &out_time_to_goal) {
    out_max = 0.0;
    double sum_sq = 0.0;
    out_time_to_goal = -1.0;
    if (samples.empty()) { out_rms = 0.0; return; }
    std::vector<double> errors; errors.reserve(samples.size());
    for (const auto &s : samples) {
        double dx = s.px - goal.x();
        double dy = s.py - goal.y();
        double dz = s.pz - goal.z();
        double e = std::sqrt(dx*dx + dy*dy + dz*dz);
        errors.push_back(e);
        if (e > out_max) out_max = e;
        sum_sq += e*e;
    }
    out_rms = std::sqrt(sum_sq / static_cast<double>(errors.size()));
    for (size_t i = 0; i < errors.size(); ++i) {
        if (errors[i] <= r_goal) { out_time_to_goal = samples[i].t; break; }
    }
}

// Helper: compute minimum clearance to any obstacle (distance - radius). Returns +inf if no obstacles.
static double computeMinClearance(const std::vector<TrajectorySample>& samples,
                                  const std::vector<SphereObstacle>& obstacles) {
    if (samples.empty() || obstacles.empty()) return std::numeric_limits<double>::infinity();
    double global_min = std::numeric_limits<double>::infinity();
    for (const auto &s : samples) {
        double min_d = std::numeric_limits<double>::infinity();
        for (const auto &o : obstacles) {
            double dx = s.px - o.cx;
            double dy = s.py - o.cy;
            double dz = s.pz - o.cz;
            double d = std::sqrt(dx*dx + dy*dy + dz*dz) - o.r;
            if (d < min_d) min_d = d;
        }
        if (min_d < global_min) global_min = min_d;
    }
    return global_min;
}

namespace Plotting {

void generateBaselinePlots(const std::string& csvPath, const Eigen::Vector3d& goal) {
    auto samples = loadTrajectoryCSV(csvPath);
    if (samples.empty()) {
        std::cerr << "No samples loaded from " << csvPath << "\n";
        return;
    }

    // Ensure output directories exist
    fs::create_directories("figures/baseline");

    std::vector<double> xs, ys, zs, ts;
    xs.reserve(samples.size()); ys.reserve(samples.size()); zs.reserve(samples.size()); ts.reserve(samples.size());
    for (const auto& s : samples) {
        xs.push_back(s.px);
        ys.push_back(s.py);
        zs.push_back(s.pz);
        ts.push_back(s.t);
    }

    

    // 3D trajectory plot
#ifdef USE_MATPLOT
    matplot::figure();
    matplot::plot3(xs, ys, zs);
    // Mark start and end
    matplot::scatter3(std::vector<double>{xs.front()}, std::vector<double>{ys.front()}, std::vector<double>{zs.front()}, 30.0, "o");
    matplot::scatter3(std::vector<double>{xs.back()}, std::vector<double>{ys.back()}, std::vector<double>{zs.back()}, 50.0, "x");
    matplot::xlabel("x [m]");
    matplot::ylabel("y [m]");
    matplot::zlabel("z [m]");
    matplot::title("Baseline 3D Trajectory");
    matplot::save("figures/baseline/baseline_traj_3d.png");

    // XY top-down plot
    matplot::figure();
    matplot::plot(xs, ys);
    matplot::scatter(std::vector<double>{xs.front()}, std::vector<double>{ys.front()}, 30.0, "o");
    matplot::scatter(std::vector<double>{xs.back()}, std::vector<double>{ys.back()}, 50.0, "x");
    matplot::xlabel("x [m]");
    matplot::ylabel("y [m]");
    matplot::title("Baseline XY Trajectory (Top-Down)");
    matplot::axis_equal();
    matplot::save("figures/baseline/baseline_traj_xy.png");
#else
    // Use gnuplot to generate PNGs directly (fallback when Matplot++ isn't built)
    auto run_gnuplot_script = [](const std::string &script_path) {
        // Try to find gnuplot on PATH by inspecting environment PATH entries
        auto find_gnuplot = []() -> std::string {
            const char* path_c = std::getenv("PATH");
            if (!path_c) return std::string();
            std::string path = path_c;
            std::vector<std::string> parts;
#ifdef _WIN32
            const char sep = ';';
#else
            const char sep = ':';
#endif
            size_t start = 0;
            while (true) {
                size_t pos = path.find(sep, start);
                std::string part = (pos == std::string::npos) ? path.substr(start) : path.substr(start, pos - start);
                if (!part.empty()) parts.push_back(part);
                if (pos == std::string::npos) break;
                start = pos + 1;
            }
            for (const auto &p : parts) {
#ifdef _WIN32
                std::string candidate = p + "\\gnuplot.exe";
#else
                std::string candidate = p + "/gnuplot";
#endif
                if (fs::exists(candidate)) return candidate;
            }
            // Common Windows install locations
#ifdef _WIN32
            const std::vector<std::string> common = {
                "C:\\Program Files\\gnuplot\\bin\\gnuplot.exe",
                "C:\\Program Files (x86)\\gnuplot\\bin\\gnuplot.exe"
            };
            for (const auto &c : common) if (fs::exists(c)) return c;
#endif
            return std::string();
        };

        static std::string gnuplot_path = find_gnuplot();
        if (gnuplot_path.empty()) {
            std::cerr << "gnuplot executable not found on PATH. Generated script: " << script_path << "\n";
            std::cerr << "Install gnuplot and/or ensure it's on PATH, then run: gnuplot " << script_path << "\n";
            return false; // not found
        }
        std::string cmd = "\"" + gnuplot_path + "\" " + script_path;
        int rc = std::system(cmd.c_str());
        if (rc != 0) {
            std::cerr << "Failed to run gnuplot script: " << script_path << " (rc=" << rc << ")\n";
        }
        return rc == 0;
    };

    // 3D plot script
    {
        std::string out = "figures/baseline/baseline_traj_3d.png";
        std::string script =
            "set terminal pngcairo size 800,600 enhanced font 'Arial,10'\n";
        script += "set output '" + out + "'\n";
        script += "set datafile separator ','\n";
        script += "set title 'Baseline 3D Trajectory'\n";
        script += "set xlabel 'x [m]'\n";
        script += "set ylabel 'y [m]'\n";
        script += "set zlabel 'z [m]'\n";
        script += "splot '" + csvPath + "' using 2:3:4 every ::1 with lines title 'traj'\n";
        std::string script_path = "figures/baseline/baseline_traj_3d.gp";
        std::ofstream ofs(script_path);
        ofs << script;
        ofs.close();
        if (!run_gnuplot_script(script_path)) {
            std::cerr << "Created gnuplot script: " << script_path << " (gnuplot not run)\n";
        }
    }

    // XY top-down plot
    {
        std::string out = "figures/baseline/baseline_traj_xy.png";
        std::string script =
            "set terminal pngcairo size 800,600 enhanced font 'Arial,10'\n";
        script += "set output '" + out + "'\n";
        script += "set datafile separator ','\n";
        script += "set title 'Baseline XY Trajectory (Top-Down)'\n";
        script += "set xlabel 'x [m]'\n";
        script += "set ylabel 'y [m]'\n";
        // Ensure equal ratio
        script += "set size ratio -1\n";
        script += "plot '" + csvPath + "' using 2:3 every ::1 with lines title 'traj'\n";
        std::string script_path = "figures/baseline/baseline_traj_xy.gp";
        std::ofstream ofs(script_path);
        ofs << script;
        ofs.close();
        run_gnuplot_script(script_path);
    }
#endif

    // Position error vs time
    std::vector<double> errors;
    errors.reserve(samples.size());
    for (const auto& s : samples) {
        double dx = s.px - goal.x();
        double dy = s.py - goal.y();
        double dz = s.pz - goal.z();
        double err = std::sqrt(dx*dx + dy*dy + dz*dz);
        errors.push_back(err);
    }

    // Plot error vs time
#ifdef USE_MATPLOT
    matplot::figure();
    matplot::plot(ts, errors);
    matplot::xlabel("t [s]");
    matplot::ylabel("||p(t) - p_goal|| [m]");
    matplot::title("Baseline Position Error vs Time");
    matplot::save("figures/baseline/baseline_error_vs_time.png");
#else
    {
        std::string out = "figures/baseline/baseline_error_vs_time.png";
        std::string script = "set terminal pngcairo size 800,600 enhanced font 'Arial,10'\n";
        script += "set output '" + out + "'\n";
        script += "set datafile separator ','\n";
        script += "set title 'Baseline Position Error vs Time'\n";
        script += "set xlabel 't [s]'\n";
        script += "set ylabel '||p(t) - p_goal|| [m]'\n";
        // gnuplot can compute the norm on the fly using columns 1:t, 2:px, 3:py, 4:pz
        script += "plot '" + csvPath + "' using 1:(sqrt(($2-" + std::to_string(goal.x()) + ")**2 + ($3-" + std::to_string(goal.y()) + ")**2 + ($4-" + std::to_string(goal.z()) + ")**2)) every ::1 with lines title 'error'\n";
        std::string script_path = "figures/baseline/baseline_error_vs_time.gp";
        std::ofstream ofs(script_path);
        ofs << script;
        ofs.close();
        if (!run_gnuplot_script(script_path)) {
            std::cerr << "Created gnuplot script: " << script_path << " (gnuplot not run)\n";
        }
    }
#endif

    // Metrics
    double max_err = 0.0;
    double sum_sq = 0.0;
    for (double e : errors) {
        if (e > max_err) max_err = e;
        sum_sq += e*e;
    }
    double rms_err = std::sqrt(sum_sq / static_cast<double>(errors.size()));
    // time-to-goal with threshold
    const double r_goal = 0.3;
    double time_to_goal = -1.0;
    for (size_t i = 0; i < errors.size(); ++i) {
        if (errors[i] <= r_goal) { time_to_goal = ts[i]; break; }
    }

    std::cout << "Baseline metrics:\n";
    std::cout << "  Max error (m): " << max_err << "\n";
    std::cout << "  RMS error (m): " << rms_err << "\n";
    if (time_to_goal >= 0.0) {
        std::cout << "  Time to goal (threshold " << r_goal << " m): " << time_to_goal << " s\n";
    } else {
        std::cout << "  Time to goal: not reached within trajectory (threshold " << r_goal << " m)\n";
    }

    // Altitude vs time
#ifdef USE_MATPLOT
    matplot::figure();
    matplot::plot(ts, zs);
    matplot::xlabel("t [s]");
    matplot::ylabel("z [m]");
    matplot::title("Baseline Altitude vs Time");
    matplot::save("figures/baseline/baseline_altitude_vs_time.png");
#else
    {
        std::string out = "figures/baseline/baseline_altitude_vs_time.png";
        std::string script = "set terminal pngcairo size 800,600 enhanced font 'Arial,10'\n";
        script += "set output '" + out + "'\n";
        script += "set datafile separator ','\n";
        script += "set title 'Baseline Altitude vs Time'\n";
        script += "set xlabel 't [s]'\n";
        script += "set ylabel 'z [m]'\n";
        script += "plot '" + csvPath + "' using 1:4 every ::1 with lines title 'z'\n";
        std::string script_path = "figures/baseline/baseline_altitude_vs_time.gp";
        std::ofstream ofs(script_path);
        ofs << script;
        ofs.close();
        if (!run_gnuplot_script(script_path)) {
            std::cerr << "Created gnuplot script: " << script_path << " (gnuplot not run)\n";
        }
    }
#endif
}

void generateAllPlots() {
    // Hardcoded baseline goal (matches baseline scenario in main.cpp)
    Eigen::Vector3d goal_baseline(6.0, 2.0, 1.5);

    // The main program writes CSVs to the current working directory as
    // "traj_baseline.csv" etc. Older code attempted to read from
    // "output/traj_baseline.csv" which may not exist. Try both locations
    // so plotting works regardless of where CSVs are written.
    const std::string baseline_paths[2] = {"output/traj_baseline.csv", "traj_baseline.csv"};
    std::string baseline_to_use;
    for (const auto &p : baseline_paths) {
        if (fs::exists(p)) { baseline_to_use = p; break; }
    }
    if (baseline_to_use.empty()) {
        // Fall back to first path (will cause an informative error in loader)
        baseline_to_use = baseline_paths[0];
    }

    std::cout << "Using baseline CSV: " << baseline_to_use << "\n";
    generateBaselinePlots(baseline_to_use, goal_baseline);

    // Obstacles scenario
    Eigen::Vector3d goal_obstacles(6.0, 2.0, 1.5);
    const std::string obs_traj = "output/traj_obstacles.csv";
    const std::string obs_file = "output/obstacles.csv";
    std::cout << "Using obstacles CSV: " << obs_traj << " and " << obs_file << "\n";
    generateObstaclesPlots(obs_traj, obs_file, goal_obstacles);

    // High-goal scenario
    Eigen::Vector3d goal_high(6.0, 2.0, 2.5);
    generateHighgoalPlots("output/traj_highgoal.csv", goal_high, "output/obstacles.csv");
    // After generating individual scenario plots, create the metrics summary and optional bar charts
    generateMetricsSummary();

}

// Implement obstacles plotting and metrics
void generateObstaclesPlots(const std::string& trajCsvPath, const std::string& obstaclesCsvPath, const Eigen::Vector3d& goal) {
    auto samples = loadTrajectoryCSV(trajCsvPath);
    if (samples.empty()) {
        std::cerr << "No trajectory samples loaded from " << trajCsvPath << "\n";
        return;
    }
    auto obstacles = loadObstaclesCSV(obstaclesCsvPath);
    if (obstacles.empty()) {
        std::cerr << "No obstacles loaded from " << obstaclesCsvPath << "\n";
        // continue, plotting can still show trajectory
    }

    fs::create_directories("figures/obstacles");

    std::vector<double> xs, ys, zs, ts;
    xs.reserve(samples.size()); ys.reserve(samples.size()); zs.reserve(samples.size()); ts.reserve(samples.size());
    for (const auto& s : samples) {
        xs.push_back(s.px);
        ys.push_back(s.py);
        zs.push_back(s.pz);
        ts.push_back(s.t);
    }

#ifdef USE_MATPLOT
    // 3D trajectory with spheres
    matplot::figure();
    matplot::plot3(xs, ys, zs);
    // start and goal
    matplot::scatter3(std::vector<double>{xs.front()}, std::vector<double>{ys.front()}, std::vector<double>{zs.front()}, 30.0, "o");
    matplot::scatter3(std::vector<double>{goal.x()}, std::vector<double>{goal.y()}, std::vector<double>{goal.z()}, 50.0, "x");

    // draw each obstacle as a sphere (wire/surface)
    const int ntheta = 36;
    const int nphi = 18;
    const double PI = std::acos(-1.0);
    for (const auto& o : obstacles) {
        std::vector<std::vector<double>> X(nphi, std::vector<double>(ntheta));
        std::vector<std::vector<double>> Y(nphi, std::vector<double>(ntheta));
        std::vector<std::vector<double>> Z(nphi, std::vector<double>(ntheta));
        for (int i = 0; i < nphi; ++i) {
            double phi = PI * static_cast<double>(i) / (nphi - 1);
            std::vector<double> rx(ntheta), ry(ntheta), rz(ntheta);
            for (int j = 0; j < ntheta; ++j) {
                double theta = 2.0 * PI * static_cast<double>(j) / (ntheta - 1);
                double sx = o.cx + o.r * std::sin(phi) * std::cos(theta);
                double sy = o.cy + o.r * std::sin(phi) * std::sin(theta);
                double sz = o.cz + o.r * std::cos(phi);
                rx[j] = sx; ry[j] = sy; rz[j] = sz;
            }
            matplot::plot3(rx, ry, rz);
        }
    }
    matplot::xlabel("x [m]");
    matplot::ylabel("y [m]");
    matplot::zlabel("z [m]");
    matplot::title("Obstacles Scenario: 3D Trajectory and Obstacles");
    matplot::save("figures/obstacles/obstacles_traj_3d.png");

    // Top-down XY with obstacle footprints
    matplot::figure();
    matplot::plot(xs, ys);
    matplot::scatter(std::vector<double>{xs.front()}, std::vector<double>{ys.front()}, 30.0, "o");
    matplot::scatter(std::vector<double>{goal.x()}, std::vector<double>{goal.y()}, 50.0, "x");
    // draw circles for obstacles
    const int ncirc = 128;
    for (const auto& o : obstacles) {
        std::vector<double> cx(ncirc), cy(ncirc);
        for (int k = 0; k < ncirc; ++k) {
            double a = 2.0 * PI * static_cast<double>(k) / ncirc;
            cx[k] = o.cx + o.r * std::cos(a);
            cy[k] = o.cy + o.r * std::sin(a);
        }
        matplot::plot(cx, cy);
    }
    matplot::xlabel("x [m]");
    matplot::ylabel("y [m]");
    matplot::title("Obstacles Scenario: XY Trajectory and Obstacle Footprints");
    matplot::axis_equal();
    matplot::save("figures/obstacles/obstacles_traj_xy.png");

    // Distance-to-closest-obstacle vs time
    std::vector<double> dmins; dmins.reserve(samples.size());
    for (const auto& s : samples) {
        double min_d = std::numeric_limits<double>::infinity();
        for (const auto& o : obstacles) {
            double dx = s.px - o.cx;
            double dy = s.py - o.cy;
            double dz = s.pz - o.cz;
            double d = std::sqrt(dx*dx + dy*dy + dz*dz) - o.r;
            if (d < min_d) min_d = d;
        }
        if (obstacles.empty()) min_d = std::numeric_limits<double>::infinity();
        dmins.push_back(min_d);
    }
    matplot::figure();
    matplot::plot(ts, dmins);
    matplot::xlabel("t [s]");
    matplot::ylabel("min clearance [m]");
    matplot::title("Minimum Distance to Obstacles vs Time");
    matplot::save("figures/obstacles/obstacles_clearance_vs_time.png");

    // Print global minimum clearance
    double global_min = std::numeric_limits<double>::infinity();
    for (double d : dmins) if (d < global_min) global_min = d;
    if (global_min == std::numeric_limits<double>::infinity()) {
        std::cout << "Global minimum clearance: (no obstacles)\n";
    } else {
        std::cout << "Global minimum clearance (m): " << global_min << "\n";
    }

    // Position error vs time
    std::vector<double> errors; errors.reserve(samples.size());
    for (const auto& s : samples) {
        double dx = s.px - goal.x();
        double dy = s.py - goal.y();
        double dz = s.pz - goal.z();
        errors.push_back(std::sqrt(dx*dx + dy*dy + dz*dz));
    }
    matplot::figure();
    matplot::plot(ts, errors);
    matplot::xlabel("t [s]");
    matplot::ylabel("||p(t) - p_goal|| [m]");
    matplot::title("Obstacles Scenario: Position Error vs Time");
    matplot::save("figures/obstacles/obstacles_error_vs_time.png");

    // Print error metrics
    double max_err = 0.0; double sum_sq = 0.0;
    for (double e : errors) { if (e > max_err) max_err = e; sum_sq += e*e; }
    double rms_err = std::sqrt(sum_sq / static_cast<double>(errors.size()));
    const double r_goal = 0.3;
    double time_to_goal = -1.0;
    for (size_t i = 0; i < errors.size(); ++i) {
        if (errors[i] <= r_goal) { time_to_goal = ts[i]; break; }
    }
    std::cout << "Obstacles metrics:\n";
    std::cout << "  Max error (m): " << max_err << "\n";
    std::cout << "  RMS error (m): " << rms_err << "\n";
    if (time_to_goal >= 0.0) {
        std::cout << "  Time to goal (threshold " << r_goal << " m): " << time_to_goal << " s\n";
    } else {
        std::cout << "  Time to goal: not reached within trajectory (threshold " << r_goal << " m)\n";
    }

#else
    // Fallback: write gnuplot scripts for the main figures
    // 3D plot
    {
        std::string out = "figures/obstacles/obstacles_traj_3d.png";
        std::string script = "set terminal pngcairo size 800,600 enhanced font 'Arial,10'\n";
        script += "set output '" + out + "'\n";
        script += "set datafile separator ','\n";
        script += "set title 'Obstacles Scenario: 3D Trajectory and Obstacles'\n";
        script += "set xlabel 'x [m]'\nset ylabel 'y [m]'\nset zlabel 'z [m]'\n";
        script += "splot '" + trajCsvPath + "' using 2:3:4 every ::1 with lines title 'traj'\n";
        std::string script_path = "figures/obstacles/obstacles_traj_3d.gp";
        std::ofstream ofs(script_path); ofs << script; ofs.close();
    }

    // XY plot
    {
        std::string out = "figures/obstacles/obstacles_traj_xy.png";
        std::string script = "set terminal pngcairo size 800,600 enhanced font 'Arial,10'\n";
        script += "set output '" + out + "'\n";
        script += "set datafile separator ','\n";
        script += "set title 'Obstacles Scenario: XY Trajectory and Obstacle Footprints'\n";
        script += "set xlabel 'x [m]'\nset ylabel 'y [m]'\nset size ratio -1\n";
        script += "plot '" + trajCsvPath + "' using 2:3 every ::1 with lines title 'traj'\n";
        std::string script_path = "figures/obstacles/obstacles_traj_xy.gp";
        std::ofstream ofs(script_path); ofs << script; ofs.close();
    }

    // Clearance and error plots use gnuplot scripts too
    {
        std::string out = "figures/obstacles/obstacles_clearance_vs_time.png";
        std::string script = "set terminal pngcairo size 800,600 enhanced font 'Arial,10'\n";
        script += "set output '" + out + "'\n";
        script += "set datafile separator ','\n";
        script += "set title 'Minimum Distance to Obstacles vs Time'\n";
        script += "set xlabel 't [s]'\nset ylabel 'min clearance [m]'\n";
        std::string script_path = "figures/obstacles/obstacles_clearance_vs_time.gp";
        std::ofstream ofs(script_path); ofs << script; ofs.close();
    }

    {
        std::string out = "figures/obstacles/obstacles_error_vs_time.png";
        std::string script = "set terminal pngcairo size 800,600 enhanced font 'Arial,10'\n";
        script += "set output '" + out + "'\n";
        script += "set datafile separator ','\n";
        script += "set title 'Obstacles Scenario: Position Error vs Time'\n";
        script += "set xlabel 't [s]'\nset ylabel '||p(t)-p_goal|| [m]'\n";
        script += "plot '" + trajCsvPath + "' using 1:(sqrt(($2-" + std::to_string(goal.x()) + ")**2 + ($3-" + std::to_string(goal.y()) + ")**2 + ($4-" + std::to_string(goal.z()) + ")**2)) every ::1 with lines title 'error'\n";
        std::string script_path = "figures/obstacles/obstacles_error_vs_time.gp";
        std::ofstream ofs(script_path); ofs << script; ofs.close();
    }

#endif
}

void generateHighgoalPlots(const std::string& csvPath, const Eigen::Vector3d& goal, const std::string& obstaclesCsvPath) {
    auto samples = loadTrajectoryCSV(csvPath);
    if (samples.empty()) {
        std::cerr << "No trajectory samples loaded from " << csvPath << "\n";
        return;
    }

    std::vector<SphereObstacle> obstacles;
    if (!obstaclesCsvPath.empty() && fs::exists(obstaclesCsvPath)) {
        obstacles = loadObstaclesCSV(obstaclesCsvPath);
    }

    fs::create_directories("figures/highgoal");

    std::vector<double> xs, ys, zs, ts;
    xs.reserve(samples.size()); ys.reserve(samples.size()); zs.reserve(samples.size()); ts.reserve(samples.size());
    for (const auto& s : samples) {
        xs.push_back(s.px);
        ys.push_back(s.py);
        zs.push_back(s.pz);
        ts.push_back(s.t);
    }

#ifdef USE_MATPLOT
    // 3D trajectory
    matplot::figure();
    matplot::plot3(xs, ys, zs);
    // start and goal
    matplot::scatter3(std::vector<double>{xs.front()}, std::vector<double>{ys.front()}, std::vector<double>{zs.front()}, 30.0, "o");
    matplot::scatter3(std::vector<double>{goal.x()}, std::vector<double>{goal.y()}, std::vector<double>{goal.z()}, 50.0, "x");

    // optionally draw obstacles as spheres
    if (!obstacles.empty()) {
        const int ntheta = 36;
        const int nphi = 18;
        const double PI = std::acos(-1.0);
        for (const auto& o : obstacles) {
            for (int i = 0; i < nphi; ++i) {
                double phi = PI * static_cast<double>(i) / (nphi - 1);
                std::vector<double> rx(ntheta), ry(ntheta), rz(ntheta);
                for (int j = 0; j < ntheta; ++j) {
                    double theta = 2.0 * PI * static_cast<double>(j) / (ntheta - 1);
                    double sx = o.cx + o.r * std::sin(phi) * std::cos(theta);
                    double sy = o.cy + o.r * std::sin(phi) * std::sin(theta);
                    double sz = o.cz + o.r * std::cos(phi);
                    rx[j] = sx; ry[j] = sy; rz[j] = sz;
                }
                matplot::plot3(rx, ry, rz);
            }
        }
    }

    matplot::xlabel("x [m]");
    matplot::ylabel("y [m]");
    matplot::zlabel("z [m]");
    matplot::title("High-goal Scenario: 3D Trajectory");
    matplot::save("figures/highgoal/highgoal_traj_3d.png");
#else
    // gnuplot fallback
    auto run_gnuplot_script = [](const std::string &script_path) {
        const char* path_c = std::getenv("PATH");
        if (!path_c) { std::cerr << "PATH not set\n"; return false; }
        std::string path = path_c;
        std::vector<std::string> parts;
#ifdef _WIN32
        const char sep = ';';
#else
        const char sep = ':';
#endif
        size_t start = 0;
        while (true) {
            size_t pos = path.find(sep, start);
            std::string part = (pos == std::string::npos) ? path.substr(start) : path.substr(start, pos - start);
            if (!part.empty()) parts.push_back(part);
            if (pos == std::string::npos) break;
            start = pos + 1;
        }
        std::string gnuplot_path;
        for (const auto &p : parts) {
#ifdef _WIN32
            std::string candidate = p + "\\gnuplot.exe";
#else
            std::string candidate = p + "/gnuplot";
#endif
            if (fs::exists(candidate)) { gnuplot_path = candidate; break; }
        }
#ifdef _WIN32
        if (gnuplot_path.empty()) {
            const std::vector<std::string> common = {
                "C:\\Program Files\\gnuplot\\bin\\gnuplot.exe",
                "C:\\Program Files (x86)\\gnuplot\\bin\\gnuplot.exe"
            };
            for (const auto &c : common) if (fs::exists(c)) { gnuplot_path = c; break; }
        }
#endif
        if (gnuplot_path.empty()) {
            std::cerr << "gnuplot not found; created script: " << script_path << "\n";
            return false;
        }
        std::string cmd = "\"" + gnuplot_path + "\" " + script_path;
        int rc = std::system(cmd.c_str());
        return rc == 0;
    };

    {
        std::string out = "figures/highgoal/highgoal_traj_3d.png";
        std::string script = "set terminal pngcairo size 800,600 enhanced font 'Arial,10'\n";
        script += "set output '" + out + "'\n";
        script += "set datafile separator ','\n";
        script += "set title 'High-goal Scenario: 3D Trajectory'\n";
        script += "set xlabel 'x [m]'\n";
        script += "set ylabel 'y [m]'\n";
        script += "set zlabel 'z [m]'\n";
        script += "splot '" + csvPath + "' using 2:3:4 every ::1 with lines title 'traj'\n";
        std::string script_path = "figures/highgoal/highgoal_traj_3d.gp";
        std::ofstream ofs(script_path); ofs << script; ofs.close();
        run_gnuplot_script(script_path);
    }
#endif

    // Metrics: path length, RMS error, max error, time-to-goal
    double path_length = 0.0;
    for (size_t i = 1; i < samples.size(); ++i) {
        double dx = samples[i].px - samples[i-1].px;
        double dy = samples[i].py - samples[i-1].py;
        double dz = samples[i].pz - samples[i-1].pz;
        path_length += std::sqrt(dx*dx + dy*dy + dz*dz);
    }

    std::vector<double> errors; errors.reserve(samples.size());
    double max_err = 0.0; double sum_sq = 0.0;
    for (const auto &s : samples) {
        double dx = s.px - goal.x();
        double dy = s.py - goal.y();
        double dz = s.pz - goal.z();
        double e = std::sqrt(dx*dx + dy*dy + dz*dz);
        errors.push_back(e);
        if (e > max_err) max_err = e;
        sum_sq += e*e;
    }
    double rms_err = std::sqrt(sum_sq / static_cast<double>(errors.size()));
    const double r_goal = 0.3;
    double time_to_goal = -1.0;
    for (size_t i = 0; i < errors.size(); ++i) {
        if (errors[i] <= r_goal) { time_to_goal = ts[i]; break; }
    }

    std::cout << "[Highgoal] Path length (m): " << path_length << "\n";
    std::cout << "[Highgoal] Max error (m): " << max_err << "\n";
    std::cout << "[Highgoal] RMS error (m): " << rms_err << "\n";
    if (time_to_goal >= 0.0) {
        std::cout << "[Highgoal] Time to goal (threshold " << r_goal << " m): " << time_to_goal << " s\n";
    } else {
        std::cout << "[Highgoal] Time to goal: not reached within trajectory (threshold " << r_goal << " m)\n";
    }
}

void generateMetricsSummary() {
    // Ensure metrics output directory exists
    fs::create_directories("figures/metrics");

    const double r_goal = 0.3;

    // Scenario definitions
    struct ScenarioInfo { std::string name; std::string traj; std::string obstacles; Eigen::Vector3d goal; bool hasObstacles; };
    std::vector<ScenarioInfo> scenarios;
    scenarios.push_back({"Baseline", "output/traj_baseline.csv", "", Eigen::Vector3d(6.0,2.0,1.5), false});
    scenarios.push_back({"Obstacles", "output/traj_obstacles.csv", "output/obstacles.csv", Eigen::Vector3d(6.0,2.0,1.5), true});
    scenarios.push_back({"Highgoal", "output/traj_highgoal.csv", "", Eigen::Vector3d(6.0,2.0,2.5), false});

    // Prepare CSV
    std::string csv_out = "figures/metrics/metrics_summary.csv";
    std::ofstream ofs(csv_out);
    if (!ofs.is_open()) {
        std::cerr << "Failed to open metrics CSV for writing: " << csv_out << "\n";
        return;
    }
    ofs << "Scenario,PathLength_m,TimeToGoal_s,RMSerror_m,MaxError_m,MinClearance_m\n";

    // Collect data for bar charts
    std::vector<std::string> labels;
    std::vector<double> path_lengths;
    std::vector<double> times_to_goal;

    for (const auto &sc : scenarios) {
        labels.push_back(sc.name);
        double path_length = 0.0;
        double rms_err = 0.0;
        double max_err = 0.0;
        double time_to_goal = -1.0;
        double min_clearance = std::numeric_limits<double>::infinity();

        if (!fs::exists(sc.traj)) {
            std::cerr << "Metrics: trajectory CSV not found for scenario '" << sc.name << "': " << sc.traj << "\n";
            // write empty row with N/A
            ofs << sc.name << "," << "" << "," << "" << "," << "" << "," << "" << "," << "" << "\n";
            path_lengths.push_back(0.0);
            times_to_goal.push_back(0.0);
            continue;
        }

        auto samples = loadTrajectoryCSV(sc.traj);
        if (!samples.empty()) {
            path_length = computePathLength(samples);
            computeErrorMetrics(samples, sc.goal, r_goal, rms_err, max_err, time_to_goal);
            if (sc.hasObstacles && fs::exists(sc.obstacles)) {
                auto obstacles = loadObstaclesCSV(sc.obstacles);
                min_clearance = computeMinClearance(samples, obstacles);
            }
        }

        // CSV formatting: if min_clearance is +inf, write empty or N/A
        ofs << sc.name << ",";
        ofs << path_length << ",";
        if (time_to_goal >= 0.0) ofs << time_to_goal << ","; else ofs << ",";
        ofs << rms_err << "," << max_err << ",";
        if (min_clearance == std::numeric_limits<double>::infinity()) ofs << ""; else ofs << min_clearance;
        ofs << "\n";

        path_lengths.push_back(path_length);
        times_to_goal.push_back(time_to_goal >= 0.0 ? time_to_goal : 0.0);
    }

    ofs.close();
    std::cout << "Wrote metrics CSV: " << csv_out << "\n";

#ifdef USE_MATPLOT
    // Draw simple vertical-line bars using matplot::plot (compatible with the vendored stub)
    // Path length "bars"
    matplot::figure();
    std::vector<double> xpos(path_lengths.size());
    for (size_t i = 0; i < xpos.size(); ++i) xpos[i] = static_cast<double>(i);
    for (size_t i = 0; i < path_lengths.size(); ++i) {
        std::vector<double> xv = {xpos[i], xpos[i]};
        std::vector<double> yv = {0.0, path_lengths[i]};
        matplot::plot(xv, yv);
    }
    matplot::ylabel("Path length [m]");
    matplot::title("Path Length by Scenario");
    matplot::save("figures/metrics/path_length_bar.png");

    // Time to goal "bars"
    matplot::figure();
    for (size_t i = 0; i < times_to_goal.size(); ++i) {
        std::vector<double> xv = {xpos[i], xpos[i]};
        std::vector<double> yv = {0.0, times_to_goal[i]};
        matplot::plot(xv, yv);
    }
    matplot::ylabel("Time to goal [s]");
    matplot::title("Time to Goal by Scenario");
    matplot::save("figures/metrics/time_to_goal_bar.png");
#else
    // Matplot++ not available – skip bar charts
#endif


} // namespace Plotting

}

// NOTE: extra closing brace added to balance an unmatched opening brace

