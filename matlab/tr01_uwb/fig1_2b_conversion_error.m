%FIG1_2B_CONVERSION_ERROR  Spherical firmware conversion vs. exact WGS-84 (Fig. 1.2b, eq. 1.8).
gnc_style(); s = grenoble_setup();
d = linspace(0, 200, 81); az = deg2rad(0:3:357);
W = zeros(numel(az), numel(d));
for i = 1:numel(az)
    n = d*cos(az(i)); e = d*sin(az(i));
    lat = s.lat0 + rad2deg(n/s.a); lon = s.lon0 + rad2deg(e/(s.a*cosd(s.lat0)));
    [E, N] = geodetic_to_enu(lat, lon, s.h0 + 0*d, s);
    W(i,:) = hypot(E - e, N - n)*100;      % cm
end
fprintf('worst error: %.1f cm at 12 m, %.1f cm at 50 m, %.1f cm at 100 m\n', ...
    interp1(d, max(W), 12), interp1(d, max(W), 50), interp1(d, max(W), 100));
fig = figure('Position', [100 100 820 380]);
subplot(1,2,1); hold on
fill([d fliplr(d)], [min(W) fliplr(max(W))], [0 .447 .741], 'FaceAlpha', .2, 'EdgeColor', 'none');
plot(d, max(W), 'Color', [0 .447 .741]); plot(d, min(W), '--', 'Color', [0 .447 .741]);
e12 = interp1(d, max(W), 12); plot(12, e12, 'o', 'Color', [.85 .325 .098], 'MarkerFaceColor', [.85 .325 .098]);
text(20, e12 + 2, sprintf('%.1f cm at 12 m', e12));
xlabel('Distance from the UWB origin (m)'); ylabel('Position error (cm)');
title('(a) Spherical vs. exact WGS-84'); legend('all headings', 'worst heading', 'best heading', 'Location', 'northwest');
subplot(1,2,2); hold on
r = [100 50 12]; c = [0 .447 .741; .466 .674 .188; .85 .325 .098];
for k = 1:3
    [~, j] = min(abs(d - r(k))); rr = W(:, j)';
    plot([rr rr(1)].*sin([az az(1)]), [rr rr(1)].*cos([az az(1)]), 'Color', c(k,:));
end
axis equal; xlabel('East (cm)'); ylabel('North (cm)'); title('(b) Error by heading');
legend('100 m', '50 m', '12 m', 'Location', 'southoutside', 'Orientation', 'horizontal');
save_figure(fig, 'fig1_2b_conversion_error');
