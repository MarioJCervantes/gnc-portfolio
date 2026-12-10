// fuselage_angle.hpp — normal and lateral angles to the fuselage from a 4x4 range grid
// (TR-01B, eqs. 1.9–1.13). Dependency-free, suitable for a Teensy 4.0.
//
// Reference implementation written for the portfolio.
#pragma once
#include <cmath>
#include "constants.hpp"

namespace gnc {

struct SkinAngles { double normal_rad, lateral_rad; };

// (1.10)-(1.12) Fit a line through four (u, w) points and return its angle.
inline double line_angle(const double rbar[4], double delta_rad) {
  double u[4], w[4], um = 0, wm = 0;
  for (int k = 0; k < 4; ++k) {
    const double beta = (k + 1 - 2.5) * delta_rad;            // (1.10)
    u[k] = rbar[k] * std::sin(beta);                            // (1.11)
    w[k] = rbar[k] * std::cos(beta);
    um += u[k] / 4; wm += w[k] / 4;
  }
  double sxy = 0, sxx = 0;
  for (int k = 0; k < 4; ++k) { sxy += (u[k] - um) * (w[k] - wm); sxx += (u[k] - um) * (u[k] - um); }
  return std::atan(sxy / sxx);                                  // (1.12)
}

// (1.9) Average rows and columns of the grid d[i][j], then fit each direction.
// Row averages c_i give the normal angle; column averages r_j give the lateral angle.
inline SkinAngles skin_angles(const double d[4][4], double fov_rad) {
  const double delta = fov_rad / 4.0;
  double c[4] = {0, 0, 0, 0}, r[4] = {0, 0, 0, 0};
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) { c[i] += d[i][j] / 4; r[j] += d[i][j] / 4; }
  return { line_angle(c, delta), line_angle(r, delta) };
}

}  // namespace gnc
