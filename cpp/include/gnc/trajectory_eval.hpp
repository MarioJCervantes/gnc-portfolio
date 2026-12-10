// trajectory_eval.hpp — score an onboard pose estimate against motion-capture ground truth
// (TR-03, eqs. 3.1–3.6): time alignment, rigid SE(3) alignment (Umeyama, no scale),
// absolute trajectory error, relative pose error and attitude error.
//
// Reference implementation written for the portfolio (Eigen 3).
#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace gnc {

struct StampedPose {
  double t;
  Eigen::Vector3d p;
  Eigen::Quaterniond q;   // body -> world
};
using Trajectory = std::vector<StampedPose>;

// CSV with header: t,x,y,z,qw,qx,qy,qz (seconds, metres, unit quaternion).
inline Trajectory load_csv(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open " + path);
  Trajectory out; std::string line; std::getline(f, line);  // skip header
  while (std::getline(f, line)) {
    if (line.empty()) continue;
    std::stringstream ss(line); double v[8]; char c;
    for (int i = 0; i < 8; ++i) { ss >> v[i]; if (i < 7) ss >> c; }
    out.push_back({v[0], {v[1], v[2], v[3]}, Eigen::Quaterniond(v[4], v[5], v[6], v[7]).normalized()});
  }
  return out;
}

// Pose of a trajectory at time t: linear interpolation of position, slerp of attitude.
inline bool sample(const Trajectory& tr, double t, StampedPose& out) {
  if (tr.size() < 2 || t < tr.front().t || t > tr.back().t) return false;
  auto it = std::lower_bound(tr.begin(), tr.end(), t, [](const StampedPose& s, double v) { return s.t < v; });
  if (it == tr.begin()) { out = *it; return true; }
  const StampedPose& b = *it; const StampedPose& a = *(it - 1);
  const double s = (t - a.t) / (b.t - a.t);
  out = {t, a.p + s * (b.p - a.p), a.q.slerp(s, b.q)};
  return true;
}

// Body angular-rate magnitude from consecutive attitudes.
inline std::vector<std::pair<double, double>> rate_magnitude(const Trajectory& tr) {
  std::vector<std::pair<double, double>> w;
  for (size_t i = 1; i < tr.size(); ++i) {
    const double dt = tr[i].t - tr[i - 1].t;
    if (dt <= 0) continue;
    const Eigen::AngleAxisd d(tr[i - 1].q.conjugate() * tr[i].q);
    w.push_back({0.5 * (tr[i].t + tr[i - 1].t), std::abs(d.angle()) / dt});
  }
  return w;
}

// (3.1) Clock offset tau that best lines up the angular-rate magnitudes (grid search).
inline double estimate_time_offset(const Trajectory& est, const Trajectory& gt,
                                   double max_offset = 1.0, double step = 0.002) {
  const auto we = rate_magnitude(est), wg = rate_magnitude(gt);
  auto interp = [&](double t, double& v) {
    auto it = std::lower_bound(wg.begin(), wg.end(), t, [](const std::pair<double, double>& s, double x) { return s.first < x; });
    if (it == wg.begin() || it == wg.end()) return false;
    const auto& b = *it; const auto& a = *(it - 1);
    v = a.second + (t - a.first) / (b.first - a.first) * (b.second - a.second); return true;
  };
  // Normalized form of (3.1): Pearson correlation of the two rate signals, so the
  // score does not simply favour the busiest part of the flight.
  double best_tau = 0, best = -1e300;
  std::vector<double> a, b;
  for (double tau = -max_offset; tau <= max_offset + 1e-12; tau += step) {
    a.clear(); b.clear();
    for (const auto& s : we) { double v; if (interp(s.first + tau, v)) { a.push_back(s.second); b.push_back(v); } }
    const size_t n = a.size();
    if (n < 10) continue;
    double ma = 0, mb = 0; for (size_t i = 0; i < n; ++i) { ma += a[i] / n; mb += b[i] / n; }
    double sab = 0, saa = 0, sbb = 0;
    for (size_t i = 0; i < n; ++i) { sab += (a[i] - ma) * (b[i] - mb); saa += (a[i] - ma) * (a[i] - ma); sbb += (b[i] - mb) * (b[i] - mb); }
    const double c = sab / std::sqrt(saa * sbb + 1e-300);
    if (c > best) { best = c; best_tau = tau; }
  }
  return best_tau;
}

// Pairs of (estimate, ground truth) poses on the estimate's time stamps, after the offset.
inline void associate(const Trajectory& est, const Trajectory& gt, double tau,
                      std::vector<StampedPose>& P, std::vector<StampedPose>& Q) {
  P.clear(); Q.clear();
  for (const auto& e : est) { StampedPose g; if (sample(gt, e.t + tau, g)) { P.push_back(e); Q.push_back(g); } }
}

// (3.2)-(3.3) Umeyama / Kabsch: rigid transform (R, t), no scale, minimizing sum ||q - (R p + t)||^2.
inline Eigen::Isometry3d align_umeyama(const std::vector<StampedPose>& P, const std::vector<StampedPose>& Q) {
  const size_t n = P.size();
  if (n < 3) throw std::runtime_error("need at least 3 associated poses");
  Eigen::Vector3d pm = Eigen::Vector3d::Zero(), qm = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < n; ++i) { pm += P[i].p; qm += Q[i].p; }
  pm /= double(n); qm /= double(n);
  Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
  for (size_t i = 0; i < n; ++i) H += (P[i].p - pm) * (Q[i].p - qm).transpose();
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Matrix3d U = svd.matrixU(), V = svd.matrixV();
  Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
  D(2, 2) = (V * U.transpose()).determinant() > 0 ? 1.0 : -1.0;   // guard against reflections
  Eigen::Isometry3d S = Eigen::Isometry3d::Identity();
  S.linear() = V * D * U.transpose();
  S.translation() = qm - S.linear() * pm;
  return S;
}

inline Eigen::Isometry3d to_iso(const StampedPose& s) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity(); T.linear() = s.q.toRotationMatrix(); T.translation() = s.p; return T;
}

struct Scores {
  size_t n;
  double ate_rmse, ate_max;          // (3.4) metres
  double rpe_trans_rmse;             // (3.5) metres per window
  double rpe_rot_rmse_deg;           // (3.5) degrees per window
  double att_rmse_deg, att_max_deg;  // (3.6) degrees
  double yaw_rmse_deg;               // heading component of the attitude error
};

// (3.4)-(3.6) after alignment S. RPE uses a fixed time window delta_t (seconds).
inline Scores score(const std::vector<StampedPose>& P, const std::vector<StampedPose>& Q,
                    const Eigen::Isometry3d& S, double delta_t = 1.0) {
  Scores r{P.size(), 0, 0, 0, 0, 0, 0, 0};
  double se = 0, sa = 0, sy = 0;
  for (size_t i = 0; i < P.size(); ++i) {
    const Eigen::Isometry3d Ei = to_iso(Q[i]).inverse() * S * to_iso(P[i]);
    const double et = Ei.translation().norm();
    se += et * et; r.ate_max = std::max(r.ate_max, et);
    // (3.6) attitude error as a single rotation angle, log map of R_vic^T R_est
    const Eigen::Matrix3d Rest = S.linear() * P[i].q.toRotationMatrix();
    const Eigen::Matrix3d Re = Q[i].q.toRotationMatrix().transpose() * Rest;
    const double ang = std::acos(std::clamp((Re.trace() - 1.0) / 2.0, -1.0, 1.0)) * 180.0 / 3.14159265358979323846;
    sa += ang * ang; r.att_max_deg = std::max(r.att_max_deg, ang);
    const double yaw = std::atan2(Re(1, 0), Re(0, 0)) * 180.0 / 3.14159265358979323846;
    sy += yaw * yaw;
  }
  r.ate_rmse = std::sqrt(se / P.size());
  r.att_rmse_deg = std::sqrt(sa / P.size());
  r.yaw_rmse_deg = std::sqrt(sy / P.size());
  // (3.5) relative pose error over delta_t
  double st = 0, sr = 0; size_t m = 0, j = 0;
  for (size_t i = 0; i < P.size(); ++i) {
    while (j < P.size() && P[j].t < P[i].t + delta_t) ++j;
    if (j >= P.size()) break;
    const Eigen::Isometry3d dQ = to_iso(Q[i]).inverse() * to_iso(Q[j]);
    const Eigen::Isometry3d dP = to_iso(P[i]).inverse() * to_iso(P[j]);
    const Eigen::Isometry3d E = dQ.inverse() * dP;
    st += E.translation().squaredNorm();
    const double a = Eigen::AngleAxisd(E.linear()).angle() * 180.0 / 3.14159265358979323846;
    sr += a * a; ++m;
  }
  if (m) { r.rpe_trans_rmse = std::sqrt(st / m); r.rpe_rot_rmse_deg = std::sqrt(sr / m); }
  return r;
}

}  // namespace gnc
