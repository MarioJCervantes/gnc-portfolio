%WORKED_EXAMPLE  One UWB fix through (1.5)-(1.6), and what a degree is worth (1.7)-(1.8).
s = grenoble_setup();
[lat, lon, h, dN, dE] = uwb_to_geodetic(6, 3, -2, s);
fprintf('UWB fix (6.00, 3.00, -2.00) m\n');
fprintf('Rotated (dN, dE, dh) = (%.3f, %.3f, %.2f) m\n', dN, dE, 2);
fprintf('GPS format: %.8f deg, %.8f deg, %.2f m\n\n', lat, lon, h);
fprintf('1 deg latitude  = %.1f m\n', pi*s.a/180);                      % (1.7)
fprintf('1 deg longitude = %.1f m\n', pi*s.a/180*cosd(s.lat0));
M = s.a*(1 - s.e2)/(1 - s.e2*sind(s.lat0)^2)^1.5;                        % (1.8)
N = s.a/sqrt(1 - s.e2*sind(s.lat0)^2);
fprintf('M = %.0f m, N = %.0f m\n', M, N);
