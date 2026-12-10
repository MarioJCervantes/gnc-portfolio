%FIG1_4B_ANGLE_ESTIMATOR  Monte Carlo of the fuselage-angle estimator (Fig. 1.4b, eqs. 1.9-1.13).
%   ASSUMED values, not flight data: 45 deg field of view, 1 m range, 1 cm noise per zone.
gnc_style(); rng(7);
fov = deg2rad(45); delta = fov/4; beta = ((1:4) - 2.5)*delta; w0 = 1; sig = 0.01; n = 3000;
ranges = @(al) w0 ./ (cos(beta) - sin(beta)*tan(al));
tilts = -30:5:30; S1 = zeros(size(tilts)); S4 = S1;
for k = 1:numel(tilts)
    r = ranges(deg2rad(tilts(k))); e1 = zeros(n,1); e4 = e1;
    for t = 1:n
        e1(t) = rad2deg(fuselage_angle(r + sig*randn(1,4), delta));
        e4(t) = rad2deg(fuselage_angle(r + sig/2*randn(1,4), delta));   % (1.13): 4-row average halves sigma
    end
    S1(k) = std(e1); S4(k) = std(e4);
end
fprintf('at 0 deg tilt: one row %.2f deg, 4-row average %.2f deg (1-sigma)\n', S1(tilts==0), S4(tilts==0));
fig = figure('Position', [100 100 640 360]);
plot(tilts, S1, 's-', tilts, S4, 'o-'); ylim([0 1.4]);
xlabel('True tilt \alpha (deg)'); ylabel('1\sigma angle error (deg)');
legend('one row (4 zones)', '4-row average', 'Location', 'south');
title('Estimator accuracy, 3000 trials per point (assumed sensor values)');
save_figure(fig, 'fig1_4b_angle_estimator');
