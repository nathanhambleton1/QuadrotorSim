#include "../include/utils.hpp"
#include <fstream>
#include <iomanip>
#include <filesystem>

// Writes a trajectory to a CSV file with time and state columns.
// Columns: t,px,py,pz,vx,vy,vz,roll,pitch,yaw,wx,wy,wz
// t: time (s)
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
    ofs << "t,px,py,pz,vx,vy,vz,roll,pitch,yaw,wx,wy,wz\n";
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
