function dyds = cable_ode(s, y, rho, EA)
% cable_ode: ODE system for catenary-elastic cable.
% y = [r(3); n(3)] where r is position, n is tension vector.
% s: unstrained arc length.
    r = y(1:3);
    n = y(4:6);
    f = [0; 0; -rho*9.81];  % gravity per unit length
    % dr/ds = (1 + |n|/EA) * n/|n|
    n_norm = norm(n);
    if n_norm < 1e-6
        n_norm = 1e-6;
    end
    drds = (1 + n_norm/EA) * n / n_norm;
    dnds = -f;  % static equilibrium
    dyds = [drds; dnds];
end