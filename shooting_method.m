function [T_solved, r_end] = shooting_method(p_pulley, p_anchor, rho, EA, T_guess)
% shooting_method: Solve TPBVP for cable initial tension.
% Inputs:
%   p_pulley, p_anchor: 3x1 positions
%   rho: linear density (kg/m)
%   EA: axial stiffness (N)
%   T_guess: initial guess for tension vector at pulley (3x1)
% Outputs:
%   T_solved: converged tension vector at pulley
%   r_end: computed end position (should match p_anchor)

    L0 = norm(p_anchor - p_pulley);  % initial estimate of unstrained length
    tol = 1e-8;
    max_iter = 20;
    T = T_guess;
    
    for iter = 1:max_iter
        % Integrate ODEs from s=0 to L0
        y0 = [p_pulley; T];
        [~, Y] = ode45(@(s,y) cable_ode(s, y, rho, EA), [0 L0], y0, ...
            odeset('RelTol',1e-8,'AbsTol',1e-8));
        r_end = Y(end,1:3)';
        n_end = Y(end,4:6)';
        
        % Residual
        e = p_anchor - r_end;
        if norm(e) < tol
            break;
        end
        
        % Finite difference Jacobian (perturb each component)
        delta = 1e-6;
        J = zeros(3,3);
        for i = 1:3
            T_pert = T;
            T_pert(i) = T_pert(i) + delta;
            y0_pert = [p_pulley; T_pert];
            [~, Y_pert] = ode45(@(s,y) cable_ode(s, y, rho, EA), [0 L0], y0_pert, ...
                odeset('RelTol',1e-8,'AbsTol',1e-8));
            r_pert = Y_pert(end,1:3)';
            J(:,i) = (r_pert - r_end) / delta;
        end
        
        % Newton update
        dT = J \ e;
        T = T + dT;
    end
    T_solved = T;
end