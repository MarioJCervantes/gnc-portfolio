%RUN_HEXAROTOR_ASMC  Reproduce the ICUAS 2019 simulation (Figs. 2.5-2.8): circular climbing
%   trajectory, disturbance P = [3, -3, -6] N between t = 20 s and 30 s, Runge-Kutta 0.01 s.
gnc_style(); p = hexarotor_params();
dt = 0.01; T = 60; N = round(T/dt) + 1; t = (0:N-1)*dt;
X = zeros(12,1); K = p.Kmin;
LOG.X = zeros(12,N); LOG.ref = zeros(6,N); LOG.F = zeros(6,N); LOG.Om = zeros(6,N); LOG.K = zeros(6,N);
for i = 1:N
    ti = t(i); w = pi/12;
    ref.x   = [2*sin(w*ti + pi/2); 2*sin(w*ti); ti/6; 0; 0; 0];      % Fig. 2.4
    ref.dx  = [2*w*cos(w*ti + pi/2); 2*w*cos(w*ti); 1/6; 0; 0; 0];
    ref.ddx = [-2*w^2*sin(w*ti + pi/2); -2*w^2*sin(w*ti); 0; 0; 0; 0];
    [F_M, Om, ~, dK] = asmc_control(X, K, ref, p);
    Pd = zeros(3,1);
    if ti >= p.dist_window(1) && ti < p.dist_window(2), Pd = p.dist_force; end
    LOG.X(:,i) = X; LOG.ref(:,i) = ref.x; LOG.F(:,i) = F_M; LOG.Om(:,i) = Om; LOG.K(:,i) = K;
    f = @(Z) hexarotor_dynamics(Z, F_M, Pd, p);                         % zero-order hold on the input
    k1 = f(X); k2 = f(X + dt/2*k1); k3 = f(X + dt/2*k2); k4 = f(X + dt*k3);
    X = X + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    K = max(K + dt*dK, p.Kmin);
end
e = LOG.X(1:3, t > 10) - LOG.ref(1:3, t > 10);
fprintf('position RMS error after 10 s: %.3f m; max |attitude|: %.2f deg; rotor speeds %.0f-%.0f rad/s\n', ...
    sqrt(mean(sum(e.^2))), rad2deg(max(max(abs(LOG.X(4:6,:))))), min(LOG.Om(:)), max(LOG.Om(:)));
fprintf('F_x, F_y, F_z during the disturbance (t = 25 s): %.2f, %.2f, %.2f N\n', LOG.F(1:3, t == 25));

lbl = {'x (m)', 'y (m)', 'z (m)', '\phi (deg)', '\theta (deg)', '\psi (deg)'};
fig = figure('Position', [50 50 900 640]);                              % Fig. 2.6
for k = 1:3
    subplot(3,2,2*k-1); plot(t, LOG.ref(k,:), 'r--', t, LOG.X(k,:), 'k'); ylabel(lbl{k});
    if k == 1, title('Position'); legend('Ref', 'ASMC'); end
    subplot(3,2,2*k); plot(t, rad2deg(LOG.ref(k+3,:)), 'r--', t, rad2deg(LOG.X(k+3,:)), 'b'); ylim([-20 20]); ylabel(lbl{k+3});
    if k == 1, title('Attitude'); end
end
subplot(3,2,5); xlabel('Time (s)'); subplot(3,2,6); xlabel('Time (s)');
save_figure(fig, 'fig2_6_position_attitude');

fig = figure('Position', [50 50 900 640]);                              % Fig. 2.7
fl = {'F_x (N)', 'F_y (N)', 'F_z (N)', '\tau_\phi (Nm)', '\tau_\theta (Nm)', '\tau_\psi (Nm)'};
for k = 1:3
    subplot(3,2,2*k-1); plot(t, LOG.F(k,:), 'k'); ylabel(fl{k});
    subplot(3,2,2*k);   plot(t, LOG.F(k+3,:), 'b'); ylabel(fl{k+3}); ylim([-0.01 0.01]);
end
subplot(3,2,5); xlabel('Time (s)'); subplot(3,2,6); xlabel('Time (s)');
save_figure(fig, 'fig2_7_forces_torques');

fig = figure('Position', [50 50 900 640]);                              % Fig. 2.8
c = {'k', 'b', 'r'}; order = [1 4; 2 5; 3 6];                          % layout of the paper's figure
for row = 1:3
    for col = 1:2
        k = order(row, col);
        subplot(3,2,2*(row-1)+col); plot(t, LOG.Om(k,:), c{row}); ylabel(sprintf('\\Omega_%d (rad/s)', k)); ylim([0 600]);
    end
end
subplot(3,2,5); xlabel('Time (s)'); subplot(3,2,6); xlabel('Time (s)');
save_figure(fig, 'fig2_8_rotor_speeds');

fig = figure('Position', [50 50 900 420]);                              % Fig. 2.5
plot(t, LOG.K'); xlabel('Time (s)'); ylabel('K(t)'); title('Adaptive gains, eq. (29)');
legend('x', 'y', 'z', '\phi', '\theta', '\psi');
save_figure(fig, 'fig2_5_adaptive_gains');
