function alpha = fuselage_angle(rbar, delta)
%FUSELAGE_ANGLE  Skin angle from four averaged ranges, eqs. (1.10)-(1.12).
%   rbar: 1x4 averaged ranges (row or column averages, eq. 1.9); delta: zone pitch (rad).
beta = ((1:4) - 2.5) * delta;          % (1.10)
u = rbar .* sin(beta);                 % (1.11)
w = rbar .* cos(beta);
m = sum((u - mean(u)).*(w - mean(w))) / sum((u - mean(u)).^2);
alpha = atan(m);                       % (1.12)
end
