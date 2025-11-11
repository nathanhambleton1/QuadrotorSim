
#include "../include/utils.hpp"
#include "../include/environment.hpp" // for SphereObstacle
#include <fstream>
#include <iomanip>
#include <filesystem>


// Writes a trajectory to a CSV file with time and state columns.
// Columns: timestamp, px, py, pz, vx, vy, vz, roll, pitch, yaw, wx, wy, wz
// timestamp: time (s)
// px,py,pz: position (m)
// vx,vy,vz: velocity (m/s)
// roll,pitch,yaw: orientation (rad)
// wx,wy,wz: body angular rates (rad/s)
// This format is easy to plot in MATLAB or Python.
bool writeCSV(const std::string& filename,
              const std::vector<QuadState>& traj,
              double dt) {
    std::ofstream ofs(filename);
    if (!ofs.is_open()) {
        return false;
    }
    ofs << std::fixed << std::setprecision(6);
    // Write header
    ofs << "timestamp,px,py,pz,vx,vy,vz,roll,pitch,yaw,wx,wy,wz\n";
    for (size_t i = 0; i < traj.size(); ++i) {
        double t = i * dt;
        const auto& s = traj[i];
        ofs << t << ','
            << s.px << ',' << s.py << ',' << s.pz << ','
            << s.vx << ',' << s.vy << ',' << s.vz << ','
            << s.roll << ',' << s.pitch << ',' << s.yaw << ','
            << s.wx << ',' << s.wy << ',' << s.wz << '\n';
    }
    ofs.close();
    return true;
}

// Writes obstacles (center + radius) to a CSV file for plotting.
// Each row: x, y, z, r
bool writeObstaclesCSV(const std::string& filename,
                       const std::vector<SphereObstacle>& obstacles) {
    std::ofstream ofs(filename);
    if (!ofs.is_open()) {
        return false;
    }
    ofs << std::fixed << std::setprecision(6);
    ofs << "x,y,z,r\n";
    for (const auto& obs : obstacles) {
        ofs << obs.x << ',' << obs.y << ',' << obs.z << ',' << obs.r << '\n';
    }
    ofs.close();
    return true;
}
