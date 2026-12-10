%RUN_UUV_DEPTH_HEADING  Adaptive sliding mode control of the 6-DOF model (TR-05): dive to
%   1.5 m and turn to 90 deg, with a 2 N side current from t = 30 s.
%   ILLUSTRATIVE parameters (uuv_params_example): shows the method, not the real vehicle.
gnc_style(); p = uuv_params_example();
dt = 0.01; T = 60; N = round(T/dt) + 1; t = (0:N-1)*dt;
eta = zeros(6,1); nu = zeros(6,1); K = p.Kmin;
LG.eta = zeros(6,N); LG.tau = zeros(6,N); LG.K = zeros(6,N);
for i = 1:N
    eta_d = [0; 0; 1.5; 0; 0; deg2rad(90)];
    [M, C, D, g, J] = uuv_model(eta, nu, p);
    e = eta - eta_d; de = J*nu;                                % eta_d constant
    s = de + p.Lambda*e;                                       % (5.9)
    a_cmd = -p.Lambda*de - K.*sqrt(abs(s)).*sign(s) - p.kd.*s; % commanded eta_ddot
    tau = M*(J \ a_cmd) + C*nu + D*nu + g;                     % feedback linearization, thrusters assumed to deliver tau
    dK = p.k.*sign(abs(s) - p.mu); dK(K <= p.Kmin & dK < 0) = 0;
    w = zeros(6,1); if t(i) >= 30, w(2) = 2; end               % side current, body y (N)
    LG.eta(:,i) = eta; LG.tau(:,i) = tau; LG.K(:,i) = K;
    % RK4 on [eta; nu] with tau held over the step
    F = @(st) uuv_rhs(st, tau + w, p);
    x = [eta; nu];
    k1 = F(x); k2 = F(x + dt/2*k1); k3 = F(x + dt/2*k2); k4 = F(x + dt*k3);
    x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4); eta = x(1:6); nu = x(7:12);
    K = max(K + dt*dK, p.Kmin);
end
fprintf('max horizontal excursion from the current: %.1f cm\n', 100*max(hypot(LG.eta(1,:), LG.eta(2,:))));
fprintf('final depth %.3f m, heading %.2f deg; depth error after 20 s: %.3f m RMS\n', ...
    LG.eta(3,end), rad2deg(LG.eta(6,end)), sqrt(mean((LG.eta(3, t > 20) - 1.5).^2)));
fig = figure('Position', [100 100 820 520]);
subplot(2,2,1); plot(t, LG.eta(3,:)); hold on; plot(t, 1.5 + 0*t, 'r--'); set(gca, 'YDir', 'reverse');
ylabel('Depth z (m)'); title('Depth'); legend('ASMC', 'Ref', 'Location', 'southeast');
subplot(2,2,2); plot(t, rad2deg(LG.eta(6,:)), t, 90 + 0*t, 'r--'); ylabel('\psi (deg)'); title('Heading');
subplot(2,2,3); plot(t, 100*LG.eta(1,:), t, 100*LG.eta(2,:)); ylabel('Position (cm)'); xlabel('Time (s)');
title('Horizontal position, current from t = 30 s'); legend('x (North)', 'y (East)');
subplot(2,2,4); plot(t, LG.tau'); ylabel('\tau'); xlabel('Time (s)'); title('Generalized forces');
legend('X', 'Y', 'Z', 'K', 'M', 'N', 'Location', 'eastoutside');
save_figure(fig, 'fig5_x_uuv_depth_heading_illustrative');

