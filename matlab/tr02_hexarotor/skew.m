function S = skew(a)
%SKEW  Cross-product matrix [a x], eqs. (10)-(11).
S = [0 -a(3) a(2); a(3) 0 -a(1); -a(2) a(1) 0];
end
