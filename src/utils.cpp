#include "../include/utils.hpp"
#include <fstream>
#include <iomanip>
#include <filesystem>

void writeCSV(const std::string& filename, const std::vector<QuadState>& traj) {
    std::filesystem::path p(filename);
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());

    std::ofstream f(filename);
    f << std::fixed << std::setprecision(6);
    // header
    f << "px,py,pz,vx,vy,vz,roll,pitch,yaw,wx,wy,wz\n";
    for (const auto& s : traj) {
        f << s.px << ',' << s.py << ',' << s.pz << ','
          << s.vx << ',' << s.vy << ',' << s.vz << ','
          << s.roll << ',' << s.pitch << ',' << s.yaw << ','
          << s.wx << ',' << s.wy << ',' << s.wz << '\n';
    }
}
