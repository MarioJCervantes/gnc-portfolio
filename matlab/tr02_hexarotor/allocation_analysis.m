%ALLOCATION_ANALYSIS  Why the tilted-motor hexarotor is fully actuated (eq. 19).
p = hexarotor_params();
s = svd(p.Mphi);
fprintf('rank(M_phi) = %d, condition number = %.1f\n', rank(p.Mphi), s(1)/s(end));
% The same six motors with zero tilt: thrust only along body z
Mpar = zeros(6,6);
for i = 1:6
    a = p.alpha(i); spin = (-1)^(i+1);
    Mpar(:,i) = [0; 0; p.kT; p.l*p.kT*sin(a); -p.l*p.kT*cos(a); spin*p.kQ];
end
fprintf('parallel motors: rank = %d\n', rank(Mpar));
% Hover rotor speed
Om_h = sqrt((p.Mphi \ [0; 0; p.m*p.g; 0; 0; 0]));
fprintf('hover rotor speeds: %s rad/s\n', mat2str(round(Om_h')));
