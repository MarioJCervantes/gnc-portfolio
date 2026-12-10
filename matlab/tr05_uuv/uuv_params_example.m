function p = uuv_params_example()
%UUV_PARAMS_EXAMPLE  ILLUSTRATIVE parameters for the 6-DOF model (TR-05).
%   These numbers are placeholders of a plausible size for a small AUV. They were NOT
%   identified for the VantTec vehicle. Replace them with measured or CAD values before
%   drawing any conclusion about the real vehicle.
p.m   = 25;                       % kg
p.g   = 9.81;
p.W   = p.m*p.g;                  % weight (N)
p.B   = 1.02*p.W;                 % buoyancy (N), slightly positive
p.rg  = [0; 0; 0.02];             % centre of gravity, body frame (m)
p.rb  = [0; 0; 0];                % centre of buoyancy (m)
p.Io  = diag([0.8 1.2 1.3]);      % kg m^2
p.Ma  = diag([8 12 14 0.3 0.5 0.5]);              % added mass, -X_udot ... -N_rdot
p.Dl  = diag([10 15 15 2 3 3]);                    % linear damping, -X_u ...
p.Dq  = diag([40 60 60 4 6 6]);                    % quadratic damping, -X_|u|u ...
% Adaptive sliding mode controller, eq. (5.9)
p.Lambda = diag([1 1 1.5 2 2 1.5]);
p.k    = [2 2 3 1 1 1]';      % adaptation rate
p.Kmin = [0.2 0.2 0.3 0.1 0.1 0.1]';
p.mu   = [0.02 0.02 0.02 0.01 0.01 0.01]';
p.kd   = [1 1 1.5 1 1 1]';
end
