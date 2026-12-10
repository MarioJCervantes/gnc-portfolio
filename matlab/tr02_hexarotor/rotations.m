function [R1, R2] = rotations(eul)
%ROTATIONS  Body-to-inertial rotation R1 (4) and rate transformation R2 (5); eul = [phi theta psi].
cf = cos(eul(1)); sf = sin(eul(1)); ct = cos(eul(2)); st = sin(eul(2)); cp = cos(eul(3)); sp = sin(eul(3));
R1 = [cp*ct, -cf*sp + cp*sf*st,  sf*sp + cf*cp*st;
      ct*sp,  cf*cp + sf*st*sp, -cp*sf + sp*st*cf;
      -st,    ct*sf,             ct*cf];
R2 = [1, sf*st/ct, cf*st/ct;
      0, cf,       -sf;
      0, sf/ct,    cf/ct];
end
