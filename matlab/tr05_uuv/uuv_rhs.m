function dx = uuv_rhs(x, tau, p)
%UUV_RHS  State derivative of the 6-DOF model, eqs. (5.2)-(5.3).
eta = x(1:6); nu = x(7:12);
[M, C, D, g, J] = uuv_model(eta, nu, p);
dx = [J*nu; M \ (tau - C*nu - D*nu - g)];                     % (5.3)
end
