function p = hexarotor_params()
%HEXAROTOR_PARAMS  Tilted-motor hexarotor parameters (TR-02, after Arizaga, Castañeda and
%   Castillo, ICUAS 2019). Allocation matrix M_phi is eq. (19) of the paper.
p.m  = 1.525;  p.l = 0.27;  p.g = 9.81;
p.kT = 3.4e-5; p.kQ = 3.4e-6;                       % (14)-(15), N/(rad/s)^2
p.J  = diag([0.0411 0.0478 0.0599]);                % (8), kg m^2
p.M  = blkdiag(p.m*eye(3), p.J);                    % (6)
p.tilt  = deg2rad(20);                              % motor tilt
p.alpha = deg2rad([30 -30 -90 -150 150 90]);        % arm angles
p.Mphi = 1e-6 * [ -10.07  10.07   0     -10.07  10.07   0;      % (19)
                    5.81   5.81 -11.63    5.81   5.81 -11.63;   % entry (2,3): see note below
                   31.95  31.95  31.95   31.95  31.95  31.95;
                    6.46   6.46   0      -6.46  -6.46   0;
                   -3.73   3.73   7.46    3.73  -3.73  -7.46;
                    6.33  -6.33   6.33   -6.33   6.33  -6.33];
% Note: entry (2,3) is -11.63. With +11.63 the lateral forces of the six motors do not cancel
% and hover would need only two rotors; with -11.63 all six hover at 279 rad/s, as in the
% paper's Fig. 8. Check against the original paper.
p.Omega_max = 1000;                                 % rad/s, actuator limit used in the simulation
% Adaptive sliding mode controller, eqs. (25)-(29)
p.lambda = 10*ones(6,1);
p.k      = [1.5 2.5 4.0 0.25 0.25 0.10]';
p.Kmin   = [0.1 0.1 1.0 0.01 0.01 0.01]';
p.mu     = [0.05 0.05 0.1 0.01 0.01 0.1]';
p.k2     = [0.01 0.01 0.001 10 10 5]';
% Disturbance, t = 20-30 s, inertial frame (N)
p.dist_window = [20 30];
p.dist_force  = [3; -3; -6];
end
