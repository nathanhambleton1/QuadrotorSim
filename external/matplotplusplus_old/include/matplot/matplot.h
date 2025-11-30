// Minimal vendored stub of Matplot++ header to allow compilation and
// incremental integration. Replace this with the real Matplot++ headers
// (https://github.com/alandefreitas/matplotplusplus) or add as a git
// submodule under external/matplotplusplus when ready.

#pragma once

#include <vector>
#include <string>
#include <iostream>

namespace matplot {

// Minimal API surface used by plotting.cpp. These are no-op implementations
// that only print brief messages so the project links and runs while you
// integrate the real Matplot++ library later.

inline void figure() { /* no-op */ }

inline void plot(const std::vector<double>& x, const std::vector<double>& y) {
	(void)x; (void)y; // no-op
}

inline void plot3(const std::vector<double>& x, const std::vector<double>& y, const std::vector<double>& z) {
	(void)x; (void)y; (void)z; // no-op
}

inline void scatter3(const std::vector<double>& x, const std::vector<double>& y, const std::vector<double>& z, double /*size*/ = 10.0, const std::string& /*marker*/ = "o") {
	(void)x; (void)y; (void)z;
}

inline void scatter(const std::vector<double>& x, const std::vector<double>& y, double /*size*/ = 10.0, const std::string& /*marker*/ = "o") {
	(void)x; (void)y;
}

inline void xlabel(const std::string& s) { (void)s; }
inline void ylabel(const std::string& s) { (void)s; }
inline void zlabel(const std::string& s) { (void)s; }
inline void title(const std::string& s) { (void)s; }
inline void legend(const std::vector<std::string>& /*labels*/) { }

// Set equal aspect ratio for XY plots (no-op stub)
inline void axis_equal() { }

// Save a figure to file. The real matplot::save takes more options; this
// simplified stub just prints a message so builds remain informative.
inline void save(const std::string& filename) {
	std::cout << "[matplot stub] save: " << filename << std::endl;
}

} // namespace matplot
