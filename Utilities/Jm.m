function [eeInit, ee_sym] = Jm(xInit, params_val)
    %% Calculates Jacobian and Forward Kinematics for Unicycle + 3R Arm
    syms x y theta q0 q1 q2 real
    q = [x; y; theta; q0; q1; q2];
    
    % Extraction of necessary parameters (using the indices of your params_val)
    % params_val = [m_b, m0, m1, m2, Ibx..., l0, l1, l2, lc0, lc1, lc2, h_base, h0, g]
    l0     = params_val(17);
    l1     = params_val(18);
    l2     = params_val(19);
    h_base = params_val(22);
    h0     = params_val(23);
    
    %% 1. Forward Kinematics (Exploiting homogeneous matrices)
    % Using the same logic as your dynamics script
    [~, T_wb] = frame_change('z', theta, [x; y; h_base]);
    [~, T_b0] = frame_change('z', q0, [0; 0; h0]);
    [~, T_01] = frame_change('y', q1, [0; 0; l0/2]);
    [~, T_12] = frame_change('y', q2, [l1; 0; 0]);
    
    % The End Effector is located at the end of Link 2 (distance l2 along local x)
    P_ee_local = [l2; 0; 0; 1]; 
    T_w2 = T_wb * T_b0 * T_01 * T_12;
    P_ee_world = T_w2 * P_ee_local;
    
    ee = P_ee_world(1:3); % [x_ee; y_ee; z_ee]
    ee_sym = ee;
    
    %% 2. Calculation of eeInit for the initial state
    eeInit = double(subs(ee, q, xInit));
    
    %% 3. Task Space Jacobian
    % We want to control the EE and maybe monitor the base [x_ee; y_ee; z_ee; x; y; theta]
    full_out = [ee; q(1:3)]; 
    
    % Analytical Jacobian with respect to generalized coordinates (6x6)
    J = jacobian(full_out, q);
    
    %% 4. S Matrix (Null Space) 6x5
    % Maps the inputs [v; omega; q0_dot; q1_dot; q2_dot] 
    % to the state derivatives [x_dot; y_dot; theta_dot; q0_dot; q1_dot; q2_dot]
    S = [cos(theta) 0 0 0 0;...
         sin(theta) 0 0 0 0;...
                  0 1 0 0 0;...
                  0 0 1 0 0;...
                  0 0 0 1 0;...
                  0 0 0 0 1];
    
    %% 5. Mobile Jacobian (6x5)
    % This links the inputs to the EE velocities
    Jm_full = J * S;
    
    % Reduced Jacobian for control (e.g., only the first 3 rows for x,y,z of the EE)
    J_ctrl = Jm_full(1:3, :);
    % Generation of numerical functions for Simulink
    matlabFunction(Jm_full,J_ctrl, 'File','Utilities/Jm_num', 'Vars', {q});
end

