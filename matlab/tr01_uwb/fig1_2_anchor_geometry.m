%FIG1_2_ANCHOR_GEOMETRY  3D view of the surveyed anchors (Fig. 1.2).
gnc_style(); s = grenoble_setup(); A = s.anchors; H = -A(:,3);
fig = figure('Position', [100 100 760 480]); hold on
for i = 1:size(A,1)
    plot3([A(i,1) A(i,1)], [A(i,2) A(i,2)], [0 H(i)], ':', 'Color', [.5 .5 .5]);
    text(A(i,1)+.3, A(i,2)+.2, H(i)+.3, sprintf('%s  %.2f m', s.names{i}, H(i)), 'FontSize', 8);
end
scatter3(A(:,1), A(:,2), H, 60, H, 'filled', 'MarkerEdgeColor', 'k');
colormap(gnc_parula()); caxis([1 6.6]);
plot3([0 12 12 0 0], [0 0 5.2 5.2 0], zeros(1,5), 'k--', 'LineWidth', .6);
t = linspace(0, 2*pi, 120);
plot3(6 + 4.2*cos(t), 2.6 + 1.6*sin(t), 2 + 0*t, 'Color', [.85 .325 .098], 'LineWidth', 1.5);
o = [6 2]; L = 2.2;
quiver3(o(1), o(2), 0, L*cos(s.psi), -L*sin(s.psi), 0, 0, 'Color', [.85 .325 .098], 'LineWidth', 1.6);
quiver3(o(1), o(2), 0, L*sin(s.psi),  L*cos(s.psi), 0, 0, 'Color', [0 .447 .741], 'LineWidth', 1.6);
text(o(1)+2.6*cos(s.psi), o(2)-2.6*sin(s.psi), 0, 'N', 'FontWeight', 'bold');
text(o(1)+2.6*sin(s.psi), o(2)+2.6*cos(s.psi), 0, 'E', 'FontWeight', 'bold');
xlabel('x (m)'); ylabel('y (m)'); zlabel('height (m)');
title('Pozyx anchor geometry, UWB frame'); grid on; view(-58, 24);
if ~exist('OCTAVE_VERSION', 'builtin'), daspect([1 1 1]); end
xlim([-.5 13]); ylim([-.5 6]); zlim([0 7]);
save_figure(fig, 'fig1_2_anchor_geometry');
