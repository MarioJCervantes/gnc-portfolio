%DEMO_SCORE_SYNTHETIC  Exercise score_flight on SYNTHETIC data with a known answer.
%   These are not flight results. The truth, the 0.12 s clock offset, the frame transform,
%   the drift and the noise are chosen here, so you can check the scoring recovers them.
%   For real flights: S = score_flight(readmatrix('lio.csv'), readmatrix('vicon.csv'));
gnc_style(); rng(3);
eul2q = @(y, p, r) [cos(r/2)*cos(p/2)*cos(y/2) + sin(r/2)*sin(p/2)*sin(y/2), ...
                    sin(r/2)*cos(p/2)*cos(y/2) - cos(r/2)*sin(p/2)*sin(y/2), ...
                    cos(r/2)*sin(p/2)*cos(y/2) + sin(r/2)*cos(p/2)*sin(y/2), ...
                    cos(r/2)*cos(p/2)*sin(y/2) - sin(r/2)*sin(p/2)*cos(y/2)];
truth = @(t) deal([1.5*sin(0.4*t), sin(0.8*t), 1.2 + 0.2*sin(0.3*t)], ...
                  eul2q(0.5*sin(0.4*t), 0.08*sin(1.3*t), 0.08*cos(1.1*t)));
tau = 0.12; th = 0.6; Rt = [cos(th) -sin(th) 0; sin(th) cos(th) 0; 0 0 1]; tt = [1.5; -0.8; 0];
tg = (0:0.01:60)'; gt = zeros(numel(tg), 8);
for i = 1:numel(tg), [p, q] = truth(tg(i)); gt(i,:) = [tg(i) + tau, p, q]; end
te = (0.5:0.05:59.5)'; est = zeros(numel(te), 8);
for i = 1:numel(te)
    [p, q] = truth(te(i));
    p = p + [0.002 -0.001 0.0005]*te(i) + 0.01*randn(1,3);       % drift + noise
    po = (Rt' * (p' - tt))';                                      % expressed in the odometry frame
    qo = [cos(th/2) 0 0 -sin(th/2)];                              % rotate attitude by Rt'
    qo = [qo(1)*q(1) - dot(qo(2:4), q(2:4)), qo(1)*q(2:4) + q(1)*qo(2:4) + cross(qo(2:4), q(2:4))];
    est(i,:) = [te(i), po, qo];
end
S = score_flight(est, gt, 1.0);
fprintf('clock offset %.3f s (injected 0.120 s)\n', S.tau);
fprintf('ATE RMSE %.3f m, max %.3f m; RPE(1 s) %.3f m; attitude RMSE %.2f deg\n', ...
    S.ate_rmse, S.ate_max, S.rpe_trans_rmse, S.att_rmse_deg);
fig = figure('Position', [100 100 760 360]);
plot(S.ate_t, 100*S.ate); xlabel('Time (s)'); ylabel('Position error (cm)');
title('ATE over time, synthetic test flight (not flight data)');
save_figure(fig, 'fig3_x_synthetic_ate');
