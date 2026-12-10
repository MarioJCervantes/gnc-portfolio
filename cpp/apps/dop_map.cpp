// dop_map — HDOP/VDOP over the Grenoble anchor layout at 2 m flight height (Fig. 1.3),
// plus a multilateration example with noisy ranges (eq. 1.2). Writes dop_map.csv.
#include "gnc/uwb.hpp"
#include <algorithm>
#include <cstdio>
#include <random>

int main() {
  using namespace gnc;
  const auto A = grenoble_anchors();
  const double h = 2.0;   // flight height above the floor; z points down
  std::vector<double> H, V;
  FILE* f = std::fopen("dop_map.csv", "w");
  std::fprintf(f, "x,y,hdop,vdop\n");
  for (double y = -1.0; y <= 6.2 + 1e-9; y += 0.1)
    for (double x = -1.0; x <= 13.0 + 1e-9; x += 0.1) {
      const DOP d = dilution_of_precision({x, y, -h}, A);
      std::fprintf(f, "%.2f,%.2f,%.4f,%.4f\n", x, y, d.hdop, d.vdop);
      if (x >= 0 && x <= 12 && y >= 0 && y <= 5.2) { H.push_back(d.hdop); V.push_back(d.vdop); }
    }
  std::fclose(f);
  auto med = [](std::vector<double> v) { std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; };
  std::printf("Inside the 12 x 5.2 m footprint at %.1f m:\n", h);
  std::printf("  HDOP %.2f to %.2f (median %.2f)\n", *std::min_element(H.begin(), H.end()), *std::max_element(H.begin(), H.end()), med(H));
  std::printf("  VDOP %.2f to %.2f (median %.2f)\n", *std::min_element(V.begin(), V.end()), *std::max_element(V.begin(), V.end()), med(V));

  // Multilateration with 10 cm ranging noise at a point inside the footprint
  std::mt19937 rng(1); std::normal_distribution<double> noise(0.0, 0.10);
  const Eigen::Vector3d truth(6.0, 3.0, -2.0);
  std::vector<double> d;
  for (const auto& a : A) d.push_back((truth - a).norm() + noise(rng));
  const FixResult fix = multilaterate(A, d, Eigen::Vector3d(5, 2, -1));
  std::printf("\nMultilateration, 10 cm range noise: truth (6.00, 3.00, -2.00) m\n");
  std::printf("  estimate (%.2f, %.2f, %.2f) m after %d Gauss-Newton steps, rms residual %.3f m\n",
              fix.p.x(), fix.p.y(), fix.p.z(), fix.iterations, fix.rms_residual);
  std::printf("  wrote dop_map.csv\n");
  return 0;
}
