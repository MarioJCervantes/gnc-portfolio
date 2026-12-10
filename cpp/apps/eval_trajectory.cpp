// eval_trajectory — score an onboard trajectory against Vicon ground truth (TR-03, eqs. 3.1–3.6).
//
// usage: eval_trajectory estimate.csv vicon.csv [rpe_window_s=1.0]
// CSV format (with header): t,x,y,z,qw,qx,qy,qz
#include "gnc/trajectory_eval.hpp"
#include <cstdio>

int main(int argc, char** argv) {
  if (argc < 3) { std::fprintf(stderr, "usage: %s estimate.csv vicon.csv [rpe_window_s]\n", argv[0]); return 1; }
  using namespace gnc;
  const Trajectory est = load_csv(argv[1]), gt = load_csv(argv[2]);
  const double win = argc > 3 ? std::atof(argv[3]) : 1.0;
  const double tau = estimate_time_offset(est, gt);                 // (3.1)
  std::vector<StampedPose> P, Q; associate(est, gt, tau, P, Q);
  const Eigen::Isometry3d S = align_umeyama(P, Q);                   // (3.2)-(3.3)
  const Scores s = score(P, Q, S, win);                              // (3.4)-(3.6)
  std::printf("associated poses      %zu\n", s.n);
  std::printf("clock offset tau      %+.3f s\n", tau);
  std::printf("ATE RMSE / max        %.3f / %.3f m\n", s.ate_rmse, s.ate_max);
  std::printf("RPE over %.1f s        %.3f m, %.2f deg\n", win, s.rpe_trans_rmse, s.rpe_rot_rmse_deg);
  std::printf("attitude RMSE / max   %.2f / %.2f deg (yaw RMSE %.2f deg)\n", s.att_rmse_deg, s.att_max_deg, s.yaw_rmse_deg);
  return 0;
}
