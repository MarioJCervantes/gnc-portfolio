function [M, C, D, g, J] = uuv_model(eta, nu, p)
%UUV_MODEL  Fossen 6-DOF marine-craft model, eqs. (5.2)-(5.7):
%   M nu_dot + C(nu) nu + D(nu) nu + g(eta) = tau,  eta_dot = J(eta) nu.
S = @(a) [0 -a(3) a(2); a(3) 0 -a(1); -a(2) a(1) 0];
v1 = nu(1:3); v2 = nu(4:6);
MRB = [p.m*eye(3), -p.m*S(p.rg); p.m*S(p.rg), p.Io];                    % (5.4)
M = MRB + p.Ma;                                                           % (5.5)
CRB = [p.m*S(v2), -p.m*S(v2)*S(p.rg); p.m*S(p.rg)*S(v2), -S(p.Io*v2)];  % rigid-body Coriolis
a = p.Ma*nu;
CA = [zeros(3), -S(a(1:3)); -S(a(1:3)), -S(a(4:6))];                     % added-mass Coriolis
C = CRB + CA;
D = p.Dl + p.Dq*diag(abs(nu));                                            % (5.6)
ph = eta(4); th = eta(5);
dW = p.W - p.B; xg = p.rg(1); yg = p.rg(2); zg = p.rg(3); xb = p.rb(1); yb = p.rb(2); zb = p.rb(3);
g = [ dW*sin(th);                                                         % (5.7)
     -dW*cos(th)*sin(ph);
     -dW*cos(th)*cos(ph);
     -(yg*p.W - yb*p.B)*cos(th)*cos(ph) + (zg*p.W - zb*p.B)*cos(th)*sin(ph);
      (zg*p.W - zb*p.B)*sin(th) + (xg*p.W - xb*p.B)*cos(th)*cos(ph);
     -(xg*p.W - xb*p.B)*cos(th)*sin(ph) - (yg*p.W - yb*p.B)*sin(th)];
cf = cos(ph); sf = sin(ph); ct = cos(th); st = sin(th); cp = cos(eta(6)); sp = sin(eta(6));
R = [cp*ct, -cf*sp + cp*sf*st,  sf*sp + cf*cp*st;
     ct*sp,  cf*cp + sf*st*sp, -cp*sf + sp*st*cf;
     -st,    ct*sf,             ct*cf];
T = [1, sf*st/ct, cf*st/ct; 0, cf, -sf; 0, sf/ct, cf/ct];
J = blkdiag(R, T);                                                        % (5.2)
end
