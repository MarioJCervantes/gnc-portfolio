// make_synthetic_flight — writes a SYNTHETIC test pair (estimate + "Vicon") to exercise
// eval_trajectory. These are not flight results: the truth, the injected clock offset,
// frame transform, drift and noise are all chosen here, so the scores can be checked.
#include <Eigen/Geometry>
#include <cmath>
#include <cstdio>
#include <random>

int main() {
  std::mt19937 rng(3); std::normal_distribution<double> n(0.0, 1.0);
  const double tau = 0.120;                                        // injected clock offset (s)
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();             // odometry frame -> arena frame
  T.linear() = Eigen::AngleAxisd(0.6, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Eigen::Vector3d(1.5, -0.8, 0.0);
  FILE* fe = std::fopen("synthetic_estimate.csv", "w"); FILE* fg = std::fopen("synthetic_vicon.csv", "w");
  std::fprintf(fe, "t,x,y,z,qw,qx,qy,qz\n"); std::fprintf(fg, "t,x,y,z,qw,qx,qy,qz\n");
  auto truth = [](double t, Eigen::Vector3d& p, Eigen::Quaterniond& q) {
    p = {1.5 * std::sin(0.4 * t), 1.0 * std::sin(0.8 * t), 1.2 + 0.2 * std::sin(0.3 * t)};
    q = Eigen::AngleAxisd(0.5 * std::sin(0.4 * t), Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(0.08 * std::sin(1.3 * t), Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(0.08 * std::cos(1.1 * t), Eigen::Vector3d::UnitX());
  };
  for (double t = 0; t <= 60.0; t += 0.01) {          // ground truth at 100 Hz, arena frame
    Eigen::Vector3d p; Eigen::Quaterniond q; truth(t, p, q);
    std::fprintf(fg, "%.3f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f\n", t + tau, p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z());
  }
  for (double t = 0.5; t <= 59.5; t += 0.05) {        // estimate at 20 Hz, odometry frame, with drift and noise
    Eigen::Vector3d p; Eigen::Quaterniond q; truth(t, p, q);
    const Eigen::Vector3d drift(0.002 * t, -0.001 * t, 0.0005 * t);
    const Eigen::Quaterniond dq(Eigen::AngleAxisd(0.0005 * t, Eigen::Vector3d::UnitZ()));
    p += drift + 0.01 * Eigen::Vector3d(n(rng), n(rng), n(rng));
    const Eigen::Vector3d po = T.inverse() * p;
    const Eigen::Quaterniond qo = (Eigen::Quaterniond(T.linear().transpose()) * dq * q).normalized();
    std::fprintf(fe, "%.3f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f\n", t, po.x(), po.y(), po.z(), qo.w(), qo.x(), qo.y(), qo.z());
  }
  std::fclose(fe); std::fclose(fg);
  std::printf("wrote synthetic_estimate.csv and synthetic_vicon.csv (injected offset %.3f s)\n", tau);
  return 0;
}
