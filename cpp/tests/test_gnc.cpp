// test_gnc — checks the C++ reference code against the numbers published on the portfolio site.
#include "gnc/fuselage_angle.hpp"
#include "gnc/geodesy.hpp"
#include "gnc/swarm_frame.hpp"
#include "gnc/trajectory_eval.hpp"
#include "gnc/uwb.hpp"
#include <cmath>
#include <cstdio>

static int fails = 0;
#define CHECK(name, cond) do { bool ok = (cond); std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name); if (!ok) ++fails; } while (0)
static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

int main() {
  using namespace gnc;
  const Geodetic origin{45.28728672, 5.93205857, 229.0};

  // TR-01 worked example (1.5)-(1.6): (6, 3, -2) m -> 45.28732418, 5.93212566, 231 m
  const NED ned = uwb_to_ned(6, 3, -2, deg2rad(25));
  CHECK("rotation (1.5) gives dN = 4.170, dE = 5.255", near(ned.n, 4.170, 5e-4) && near(ned.e, 5.255, 5e-4));
  const Geodetic g = ned_to_geodetic_spherical(ned, origin);
  CHECK("worked example latitude 45.28732418", near(g.lat_deg, 45.28732418, 5e-9));
  CHECK("worked example longitude 5.93212566", near(g.lon_deg, 5.93212566, 5e-9));
  CHECK("worked example height 231 m", near(g.h_m, 231.0, 1e-9));

  // (1.7) and (1.8)
  CHECK("1 deg latitude = 111319.5 m", near(metres_per_degree_lat(), 111319.5, 0.05));
  CHECK("1 deg longitude = 78319.1 m", near(metres_per_degree_lon(origin.lat_deg), 78319.1, 0.05));
  const double lat0 = deg2rad(origin.lat_deg);
  CHECK("M = 6367703 m", near(radius_meridian(lat0), 6367703, 1.0));
  CHECK("N = 6388946 m", near(radius_prime_vertical(lat0), 6388946, 1.0));

  // Fig. 1.2b: worst spherical-model error at 12 m is about 2.1 cm
  double worst = 0;
  for (int k = 0; k < 360; ++k) {
    const double az = deg2rad(k), n = 12 * std::cos(az), e = 12 * std::sin(az);
    const ENU x = geodetic_to_enu(ned_to_geodetic_spherical({n, e, 0}, origin), origin);
    worst = std::fmax(worst, std::hypot(x.e - e, x.n - n));
  }
  CHECK("conversion error at 12 m is 2.1 cm", near(worst * 100, 2.1, 0.05));

  // Fig. 1.3: HDOP inside the footprint at 2 m stays within 0.87-1.33
  const auto A = grenoble_anchors();
  double hmin = 1e9, hmax = 0;
  for (double y = 0; y <= 5.2 + 1e-9; y += 0.1)
    for (double x = 0; x <= 12 + 1e-9; x += 0.1) {
      const double h = dilution_of_precision({x, y, -2}, A).hdop; hmin = std::fmin(hmin, h); hmax = std::fmax(hmax, h);
    }
  CHECK("HDOP range 0.87-1.33", near(hmin, 0.87, 0.01) && near(hmax, 1.33, 0.01));

  // (1.2) noiseless multilateration recovers the point
  std::vector<double> d; const Eigen::Vector3d truth(4, 1, -2.5);
  for (const auto& a : A) d.push_back((truth - a).norm());
  CHECK("multilateration recovers the true position", (multilaterate(A, d, {6, 3, -1}).p - truth).norm() < 1e-6);

  // (1.9)-(1.12): noiseless grid of a skin tilted by 15 deg returns 15 deg
  const double fov = deg2rad(45), dl = fov / 4, al = deg2rad(15);
  double grid[4][4];
  for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) { const double b = (j + 1 - 2.5) * dl; grid[i][j] = 1.0 / (std::cos(b) - std::sin(b) * std::tan(al)); }
  CHECK("lateral angle of a 15 deg skin", near(skin_angles(grid, fov).lateral_rad, al, 1e-9));

  // TR-02 (19): allocation matrix has full rank 6 and condition number 19.0
  Eigen::Matrix<double, 6, 6> Mphi;
  Mphi << -10.07, 10.07, 0, -10.07, 10.07, 0,
           5.81, 5.81, -11.63, 5.81, 5.81, -11.63,
           31.95, 31.95, 31.95, 31.95, 31.95, 31.95,
           6.46, 6.46, 0, -6.46, -6.46, 0,
          -3.73, 3.73, 7.46, 3.73, -3.73, -7.46,
           6.33, -6.33, 6.33, -6.33, 6.33, -6.33;
  Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(Mphi);
  const auto sv = svd.singularValues();
  CHECK("allocation matrix (19) rank 6", sv(5) > 1e-6 * sv(0));
  CHECK("allocation matrix (19) condition number 6.1", near(sv(0) / sv(5), 6.1, 0.05));
  const Eigen::Matrix<double, 6, 1> hover = Mphi.colPivHouseholderQr().solve((Eigen::Matrix<double, 6, 1>() << 0, 0, 1.525 * 9.81 / 1e-6, 0, 0, 0).finished());
  CHECK("hover: all six rotors at 279 rad/s", (hover.array().sqrt() - 279.0).abs().maxCoeff() < 0.5);

  // TR-03: Umeyama recovers a known rigid transform; time alignment recovers a known offset
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(0.7, Eigen::Vector3d(0.2, 0.3, 1).normalized()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(1, -2, 0.5);
  std::vector<StampedPose> P, Q;
  for (int i = 0; i < 200; ++i) {
    const double t = 0.05 * i;
    const Eigen::Vector3d p(std::sin(t), std::cos(0.7 * t), 0.3 * std::sin(1.3 * t));
    const Eigen::Quaterniond q(Eigen::AngleAxisd(0.4 * std::sin(t), Eigen::Vector3d::UnitZ()));
    P.push_back({t, p, q});
    Q.push_back({t, T * p, Eigen::Quaterniond(T.linear()) * q});
  }
  const Eigen::Isometry3d S = align_umeyama(P, Q);
  CHECK("Umeyama recovers the frame transform", (S.matrix() - T.matrix()).norm() < 1e-9);
  const Scores sc = score(P, Q, S, 1.0);
  CHECK("perfect estimate scores zero ATE and attitude error", sc.ate_rmse < 1e-9 && sc.att_rmse_deg < 1e-4);

  Trajectory est, gt;
  for (int i = 0; i <= 2000; ++i) {
    const double t = 0.01 * i;
    const Eigen::Quaterniond q(Eigen::AngleAxisd(0.6 * std::sin(0.9 * t) + 0.3 * std::sin(2.3 * t), Eigen::Vector3d::UnitZ()));
    gt.push_back({t + 0.15, Eigen::Vector3d::Zero(), q});
    if (i % 5 == 0 && t > 1 && t < 19) est.push_back({t, Eigen::Vector3d::Zero(), q});
  }
  CHECK("time alignment (3.1) recovers a 0.150 s offset", near(estimate_time_offset(est, gt), 0.150, 0.004));

  // TR-04 (4.1): the offset is the mean ENU difference; a 2 m outlier is rejected
  const Geodetic base{25.65, -100.29, 540.0};
  std::vector<Geodetic> gs; std::vector<Vec3> loc;
  for (int j = 0; j < 25; ++j) { gs.push_back(ned_to_geodetic_ellipsoidal({3.0, 4.0, 0.0}, base)); loc.push_back({1.0, 1.0, 0.0}); }
  const auto off = frame_offset(gs, loc, base);
  CHECK("swarm frame offset (4.1)", off && near(off->x, 3.0, 0.01) && near(off->y, 2.0, 0.01));
  loc[3] = {-1.0, 1.0, 0.0};
  CHECK("swarm offset rejected when samples spread > 1 m", !frame_offset(gs, loc, base));

  std::printf("\n%s (%d failure%s)\n", fails ? "SOME CHECKS FAILED" : "ALL CHECKS PASSED", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
