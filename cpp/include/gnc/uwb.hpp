// uwb.hpp — UWB ranging, multilateration and dilution of precision (TR-01, eqs. 1.1–1.4)
//
// Reference implementation written for the portfolio (Eigen 3).
#pragma once
#include <Eigen/Dense>
#include <vector>

namespace gnc {

constexpr double kSpeedOfLight = 299792458.0;

// (1.1) Two-way ranging: range from round-trip and reply times (seconds).
inline double twr_range(double t_round, double t_reply) {
  return kSpeedOfLight * (t_round - t_reply) / 2.0;
}

// The seven surveyed Pozyx anchors of the Grenoble hangar, UWB frame, metres (z down).
inline std::vector<Eigen::Vector3d> grenoble_anchors() {
  return { {0, 0, -1.19}, {0, 0, -6.48}, {12, 0, -5.40}, {12, 0, -1.19},
           {9, 5.2, -3.28}, {3, 5.2, -5.40}, {3, 5.2, -2.24} };
}

// (1.3) Geometry matrix: one unit line-of-sight vector per anchor.
inline Eigen::MatrixXd geometry_matrix(const Eigen::Vector3d& p, const std::vector<Eigen::Vector3d>& a) {
  Eigen::MatrixXd H(a.size(), 3);
  for (size_t i = 0; i < a.size(); ++i) H.row(i) = (p - a[i]).normalized().transpose();
  return H;
}

struct DOP { double hdop, vdop, pdop; };
// (1.4) Dilution of precision from the cofactor matrix Q = (H^T H)^-1.
inline DOP dilution_of_precision(const Eigen::Vector3d& p, const std::vector<Eigen::Vector3d>& a) {
  const Eigen::MatrixXd H = geometry_matrix(p, a);
  const Eigen::Matrix3d Q = (H.transpose() * H).inverse();
  return { std::sqrt(Q(0, 0) + Q(1, 1)), std::sqrt(Q(2, 2)), std::sqrt(Q.trace()) };
}

// (1.2) Multilateration by Gauss-Newton: p = argmin sum_i (||p - a_i|| - d_i)^2.
struct FixResult { Eigen::Vector3d p; int iterations; double rms_residual; };
inline FixResult multilaterate(const std::vector<Eigen::Vector3d>& a, const std::vector<double>& d,
                               Eigen::Vector3d p0 = Eigen::Vector3d::Zero(), int max_iter = 20) {
  Eigen::Vector3d p = p0;
  const int n = static_cast<int>(a.size());
  Eigen::VectorXd r(n);
  int it = 0;
  for (; it < max_iter; ++it) {
    Eigen::MatrixXd H = geometry_matrix(p, a);          // Jacobian of ||p - a_i|| w.r.t. p
    for (int i = 0; i < n; ++i) r(i) = d[i] - (p - a[i]).norm();
    const Eigen::Vector3d dp = (H.transpose() * H).ldlt().solve(H.transpose() * r);
    p += dp;
    if (dp.norm() < 1e-9) break;
  }
  for (int i = 0; i < n; ++i) r(i) = d[i] - (p - a[i]).norm();
  return { p, it + 1, std::sqrt(r.squaredNorm() / n) };
}

}  // namespace gnc
