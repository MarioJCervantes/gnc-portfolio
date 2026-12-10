function dX = hexarotor_dynamics(X, F_M, F_dist_inertial, p)
%HEXAROTOR_DYNAMICS  Newton-Euler rigid-body model, eqs. (1)-(13).
%   X = [position; Euler angles; body linear velocity; body angular velocity] (12x1)
%   F_M: motor forces and torques in the body frame (6x1), eq. (20).
eul = X(4:6); v = X(7:12);
[R1, R2] = rotations(eul);
Phi = [skew(v(4:6)) skew(v(1:3)); zeros(3) skew(v(4:6))];        % (9)
F_g = p.m*p.g*[sin(eul(2)); -cos(eul(2))*sin(eul(1)); -cos(eul(2))*cos(eul(1)); 0; 0; 0];   % (13)
F_d = [R1'*F_dist_inertial; 0; 0; 0];
F = F_g + F_M + F_d;                                                % (12)
dv = p.M \ (F + Phi'*p.M*v);                                        % (1)
dX = [R1*v(1:3); R2*v(4:6); dv];                                    % (2)-(3)
end
