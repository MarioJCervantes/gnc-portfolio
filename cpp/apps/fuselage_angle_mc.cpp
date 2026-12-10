// fuselage_angle_mc — Monte Carlo of the fuselage-angle estimator (Fig. 1.4b, eqs. 1.9–1.13).
// ASSUMED values, not flight data: 45 deg field of view, 1 m range, 1 cm noise per zone.
#include "gnc/fuselage_angle.hpp"
#include <cmath>
#include <cstdio>
#include <random>

int main() {
  using namespace gnc;
  const double fov = 45.0 * kPi / 180.0, delta = fov / 4.0, w0 = 1.0, sigma = 0.01;
  const int trials = 3000;
  std::mt19937 rng(7); std::normal_distribution<double> n1(0.0, sigma), n4(0.0, sigma / 2.0);
  std::printf("tilt(deg)  1-sigma one row (deg)  1-sigma 4-row average (deg)\n");
  for (int tdeg = -30; tdeg <= 30; tdeg += 5) {
    const double al = tdeg * kPi / 180.0;
    double r[4];
    for (int k = 0; k < 4; ++k) { const double b = (k + 1 - 2.5) * delta; r[k] = w0 / (std::cos(b) - std::sin(b) * std::tan(al)); }
    double s1 = 0, q1 = 0, s4 = 0, q4 = 0;
    for (int t = 0; t < trials; ++t) {
      double a[4], b[4];
      for (int k = 0; k < 4; ++k) { a[k] = r[k] + n1(rng); b[k] = r[k] + n4(rng); }   // averaging 4 rows halves sigma (1.13)
      const double e1 = line_angle(a, delta) * 180 / kPi, e4 = line_angle(b, delta) * 180 / kPi;
      s1 += e1; q1 += e1 * e1; s4 += e4; q4 += e4 * e4;
    }
    const double sd1 = std::sqrt(q1 / trials - (s1 / trials) * (s1 / trials));
    const double sd4 = std::sqrt(q4 / trials - (s4 / trials) * (s4 / trials));
    std::printf("%6d     %10.2f              %10.2f\n", tdeg, sd1, sd4);
  }
  return 0;
}
