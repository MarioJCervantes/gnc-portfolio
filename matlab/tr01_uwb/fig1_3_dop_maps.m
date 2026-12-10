%FIG1_3_DOP_MAPS  HDOP and VDOP at 2 m flight height from the surveyed layout (Fig. 1.3, eqs. 1.3-1.4).
gnc_style(); s = grenoble_setup(); A = s.anchors; h = 2;
xs = -1:0.1:13; ys = -1:0.1:6.2;
HD = zeros(numel(ys), numel(xs)); VD = HD;
for i = 1:numel(ys)
    for j = 1:numel(xs)
        d = [xs(j) ys(i) -h] - A;               % rows: p - a_i
        G = d ./ sqrt(sum(d.^2, 2));            % (1.3) unit line-of-sight vectors
        Q = inv(G'*G);
        HD(i,j) = sqrt(Q(1,1) + Q(2,2));        % (1.4)
        VD(i,j) = sqrt(Q(3,3));
    end
end
in = ys' >= 0 & ys' <= 5.2 & xs >= 0 & xs <= 12;
fprintf('HDOP %.2f-%.2f (median %.2f), VDOP %.2f-%.2f (median %.2f)\n', ...
    min(HD(in)), max(HD(in)), median(HD(in)), min(VD(in)), max(VD(in)), median(VD(in)));
fig = figure('Position', [100 100 720 640]);
maps = {HD, VD}; ttl = {'(a) HDOP at 2 m flight height', '(b) VDOP at 2 m flight height'};
for k = 1:2
    subplot(2,1,k); Z = min(maps{k}, 1.8);
    contourf(xs, ys, Z, 24, 'LineStyle', 'none'); hold on
    [C, hc] = contour(xs, ys, Z, [0.7 0.8 0.9 1.0 1.1 1.2 1.3 1.4], 'k', 'LineWidth', .5);
    clabel(C, hc, 'FontSize', 7);
    plot([0 12 12 0 0], [0 0 5.2 5.2 0], 'w--', 'LineWidth', 1);
    plot(A(:,1), A(:,2), 'k^', 'MarkerFaceColor', 'w', 'MarkerSize', 7);
    colormap(gnc_parula()); colorbar; axis equal tight; grid off
    title(ttl{k}); ylabel('y (m)');
end
xlabel('x (m)');
save_figure(fig, 'fig1_3_dop_maps');
