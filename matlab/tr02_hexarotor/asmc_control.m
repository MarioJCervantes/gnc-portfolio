function [F_M, Omega, sigma, dK] = asmc_control(X, K, ref, p)
%ASMC_CONTROL  Adaptive sliding mode controller with feedback linearization, eqs. (21)-(29).
%   ref.x, ref.dx, ref.ddx: desired pose chi_d and its derivatives (6x1 each).
%   Note on signs: with sigma defined as in (25) and u_aux as in (28), the auxiliary
%   term enters the commanded acceleration with a minus sign, so that the closed loop
%   is sigma_dot = u_aux - Delta and V = sigma^2/2 decreases (eqs. 32-36).
eul = X(4:6); v = X(7:12);
[R1, R2] = rotations(eul);
Rb = blkdiag(R1, R2);
x  = X(1:6);  dx = Rb*v;                                            % chi and chi_dot
sigma = ref.dx - dx + p.lambda.*(ref.x - x);                        % (25)
u_aux = -K.*sqrt(abs(sigma)).*sign(sigma) - p.k2.*sigma;            % (28)
ddx_cmd = ref.ddx + p.lambda.*(ref.dx - dx) - u_aux;                % (27), commanded chi_ddot
dv_cmd = Rb \ ddx_cmd;                                              % near-hover map to body accelerations
Phi = [skew(v(4:6)) skew(v(1:3)); zeros(3) skew(v(4:6))];
F_g = p.m*p.g*[sin(eul(2)); -cos(eul(2))*sin(eul(1)); -cos(eul(2))*cos(eul(1)); 0; 0; 0];
F_req = p.M*dv_cmd - Phi'*p.M*v - F_g;                              % invert (1) and (12)
Omega2 = p.Mphi \ F_req;                                            % invert (20)
Omega2 = min(max(Omega2, 0), p.Omega_max^2);                        % rotors cannot reverse thrust
Omega = sqrt(Omega2);
F_M = p.Mphi*Omega2;
dK = p.k.*sign(abs(sigma) - p.mu);                                  % (29)
dK(K <= p.Kmin & dK < 0) = 0;
end
