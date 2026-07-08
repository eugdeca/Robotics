%% State, Dynamics, and Output Construction for Feedback Linearization
% Definition of basic symbolic variables
% (Make sure you have already defined them in your main script)
syms x y_base theta q0 q1 q2 real % y_base to avoid overwriting the 'y' output
syms v omega dq0 dq1 dq2 real
syms dx dy dtheta real % Old variables to be removed
syms tau1 tau2 tau3 tau4 tau5 real % Inputs to the 5 motors (2 base + 3 joints)
% Vector assembly
q = [x; y_base; theta; q0; q1; q2]; % Positions (6x1)
nu = [v; omega; dq0; dq1; dq2];     % Velocities (5x1)
tau = [tau1; tau2; tau3; tau4; tau5]; % Control inputs (5x1)
dq_old = [dx; dy; dtheta; dq0; dq1; dq2];
dq_sub = S * nu; % Kinematic constraint
C_bar = subs(C_bar, dq_old, dq_sub);
% EXTENDED STATE X (11 dimensions)
X = [q; nu];
% Derivative of positions (q_dot)
q_dot = S * nu;
% Derivative of velocities (nu_dot)
nu_dot = M_bar \ (tau - C_bar * nu - G_bar);
% Assembly of the derivative vector X_dot (11x1)
X_dot = [q_dot; nu_dot];
% --- AFFINE FORM EXTRACTION ---
f_X = [q_dot; 
      -M_bar \ (C_bar * nu + G_bar)]; % Drift term (11x1)
g_X = [zeros(6, 5); 
       inv(M_bar)];                   % Control matrix (11x5)
% THE OUTPUT y 
P_ee = subs(P_ee, y, y_base);
y = P_ee; 
% Print example to verify dimensions
disp('--- System Dimensions Check ---');
fprintf('Dimension of State X: %d\n', length(X));
fprintf('Dimension of f(X): %d x %d\n', size(f_X,1), size(f_X,2));
fprintf('Dimension of g(X): %d x %d\n', size(g_X,1), size(g_X,2));
fprintf('Dimension of Output y: %d\n', length(y));
% --- OPTIMIZED KINEMATIC CALCULATION (OFFLINE) ---
J_ee = jacobian(y, q); 
J_rid = J_ee * S; % Maps base and joint velocities (3x5)
% Calculate the purely kinematic acceleration J_rid_dot * nu
y_dot = J_rid * nu;
y_dot_jac_q = jacobian(y_dot, q);
J_rid_dot_nu = y_dot_jac_q * (S * nu); % This is a 3x1 vector without inverses!
% Export these three clean functions for Simulink
matlabFunction(y, J_rid, J_rid_dot_nu, ...
     'File', 'Utilities/kinematics_EE', ...
     'Vars', {q, nu});