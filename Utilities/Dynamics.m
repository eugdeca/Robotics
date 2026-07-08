function [M_bar, C_bar, G_bar, S] = Dynamics()
    %% Dynamic system
    % 1. Definition of symbolic variables (now there are 6 degrees of freedom!)
    syms x y theta q0 q1 q2 real
    syms dx dy dtheta dq0 dq1 dq2 real
    syms Ibx Iby Ibz I0x I0y I0z I1x I1y I1z I2x I2y I2z real
    syms m_b I_b m0 I0 m1 I1 m2 I2 g l0 l1 l2 lc1 lc2 h real
    syms h_base h0 real
    
    q = [x; y; theta; q0; q1; q2];
    dq = [dx; dy; dtheta; dq0; dq1; dq2];
    
    %% Rotational Matrices
    %Base->World
    rel_pos = [x;y;h_base];
    [Rwb,T_wb] = frame_change('z',theta,rel_pos);
    %Link0->Base
    rel_pos = [0;0;h0];
    [~,T_b0] = frame_change('z',q0,rel_pos);
    %Link1->Link0
    rel_pos = [0;0;l0/2];
    [~,T_01] = frame_change('y',q1,rel_pos);
    %Link2->Link1
    rel_pos = [l1;0;0];
    [~,T_12] = frame_change('y',q2,rel_pos);
    
    %% Forward Kinematics (Absolute matrices with respect to the World)
    T_w0 = T_wb * T_b0;
    T_w1 = T_w0 * T_01;
    T_w2 = T_w1 * T_12;
    
    %% Center of Mass (CoM) Positions in the World Frame
    P_cb_local = [0; 0; 0; 1]; 
    % Link 0 is vertical
    P_c0_local = [0; 0; 0; 1]; 
    % Links 1 and 2 extend along X in their local frame
    P_c1_local = [lc1; 0; 0; 1]; 
    P_c2_local = [lc2; 0; 0; 1]; 
    
    % Transformation into the global world
    P_cb_world = T_wb * P_cb_local;
    P_c0_world = T_w0 * P_c0_local;
    P_c1_world = T_w1 * P_c1_local;
    P_c2_world = T_w2 * P_c2_local;
    
    % Extract only [x; y; z] to discard the final 1
    P_cb = P_cb_world(1:3);
    P_c0 = P_c0_world(1:3);
    P_c1 = P_c1_world(1:3);
    P_c2 = P_c2_world(1:3);
    
    %% Linear Velocities of the CoMs (The Jacobian trick)
    % By multiplying the position Jacobian by the velocity vector dq,
    % we get [vx; vy; vz] for each part instantaneously!
    v_cb = jacobian(P_cb, q) * dq;
    v_c0 = jacobian(P_c0, q) * dq;
    v_c1 = jacobian(P_c1, q) * dq;
    v_c2 = jacobian(P_c2, q) * dq;
    
    %% Translational Kinetic Energy (T_trasl)
    T_trasl_b = 0.5 * m_b * (v_cb.' * v_cb);
    T_trasl_0 = 0.5 * m0  * (v_c0.' * v_c0);
    T_trasl_1 = 0.5 * m1  * (v_c1.' * v_c1);
    T_trasl_2 = 0.5 * m2  * (v_c2.' * v_c2);
    
    %% Potential Energy (U)
    U_b = m_b * g * P_cb(3);
    U_0 = m0  * g * P_c0(3);
    U_1 = m1  * g * P_c1(3);
    U_2 = m2  * g * P_c2(3);
   
    %% Inertia Matrices (Diagonal tensors in local frames)
    I_tensor_b = diag([Ibx, Iby, Ibz]);
    I_tensor_0 = diag([I0x, I0y, I0z]);
    I_tensor_1 = diag([I1x, I1y, I1z]);
    I_tensor_2 = diag([I2x, I2y, I2z]);
    
    %% Absolute Rotations (Extrapolated from homogeneous matrices)
    R_w0 = T_w0(1:3, 1:3);
    R_w1 = T_w1(1:3, 1:3);
    R_w2 = T_w2(1:3, 1:3);
    
    %% Global Angular Velocities (World Frame)
    % Kinematics propagates from the base to the end-effector
    omega_b_world = [0; 0; dtheta];
    omega_0_world = omega_b_world + Rwb  * [0; 0; dq0]; % Pan rotates on local Z
    omega_1_world = omega_0_world + R_w0 * [0; dq1; 0]; % Tilt 1 rotates on local Y
    omega_2_world = omega_1_world + R_w1 * [0; dq2; 0]; % Tilt 2 rotates on local Y
    
    %% Local Angular Velocities and Rotational Kinetic Energy (T_rot)
    % Bring global omegas onto the links using the transpose (.')
    omega_b_local = Rwb.'  * omega_b_world;
    omega_0_local = R_w0.' * omega_0_world;
    omega_1_local = R_w1.' * omega_1_world;
    omega_2_local = R_w2.' * omega_2_world;
    
    % Calculate T_rot = 1/2 * w' * I * w
    T_rot_b = 0.5 * (omega_b_local.' * I_tensor_b * omega_b_local);
    T_rot_0 = 0.5 * (omega_0_local.' * I_tensor_0 * omega_0_local);
    T_rot_1 = 0.5 * (omega_1_local.' * I_tensor_1 * omega_1_local);
    T_rot_2 = 0.5 * (omega_2_local.' * I_tensor_2 * omega_2_local);
    
    %% TOTAL ENERGY AND DYNAMIC EQUATIONS
    
    % 1. Sum of all energies
    T_tot = T_trasl_b + T_trasl_0 + T_trasl_1 + T_trasl_2 + ...
            T_rot_b   + T_rot_0   + T_rot_1   + T_rot_2;
    U_tot = U_b + U_0 + U_1 + U_2;
    
    %L = T-U and the dynamic system is: d/dt(dL/dqdot)-dL/dq=tau
    
    % 2. DYNAMICS EXTRACTION (The magic of Euler-Lagrange)
    % Inertia Matrix (6x6) - The Hessian of the kinetic energy!
    M = hessian(T_tot, dq);
    
    % Gravity Vector (6x1) - The gradient of the potential!
    G = jacobian(U_tot, q).';
    
    % Simplify matrices (optional, but helps clean up sines and cosines)
    M = simplify(M);
    G = simplify(G);
    
    %% Coriolis Matrix and Centrifugal Forces (C)
    n = length(q); % Number of generalized coordinates (6 in your case)
    C = sym(zeros(n,n)); % Initialize the empty matrix C
    
    for i = 1:n
        for j = 1:n
            for k = 1:n
                % Calculation of the Christoffel symbol c_ijk
                c_ijk = 0.5 * (diff(M(i,j), q(k)) + diff(M(i,k), q(j)) - diff(M(j,k), q(i)));
                
                % Construction of matrix C
                C(i,j) = C(i,j) + c_ijk * dq(k);
            end
        end
    end
    
    % Optional: simplification to compact the terms
    C = simplify(C);
    
    %% Constrained Dynamic
    % Pfaffian
    A = [-sin(theta), cos(theta), 0, 0, 0, 0];
    
    % 2. Definition of the Null Space Matrix S (6x5)
    S = [cos(theta), 0, 0, 0, 0;
         sin(theta), 0, 0, 0, 0;
                  0, 1, 0, 0, 0;
                  0, 0, 1, 0, 0;
                  0, 0, 0, 1, 0;
                  0, 0, 0, 0, 1];
    
    % Direct analytical definition of S_dot
    S_dot = [-dtheta*sin(theta), 0, 0, 0, 0;
              dtheta*cos(theta), 0, 0, 0, 0;
                              0, 0, 0, 0, 0;
                              0, 0, 0, 0, 0;
                              0, 0, 0, 0, 0;
                              0, 0, 0, 0, 0];
    
    %% Reduced dynamics   Mdnu+Cnu+G=tau where tau is tangential force and the torques of base link 0 1 and 2
    M_bar = simplify(S.' * M * S);
    C_bar = simplify(S.' * M * S_dot + S.' * C * S);
    G_bar = simplify(S.' * G);
    
    %%
    % First define the parameter vector (as we did before)
    params = [m_b, m0, m1, m2, Ibx, Iby, Ibz, I0x, I0y, I0z, I1x, I1y, I1z, I2x, I2y, I2z, l0, l1, l2, lc1, lc2, h_base, h0, g];
    
    % Export everything into a single function with multiple outputs
    matlabFunction(M_bar, C_bar, G_bar, S, ...
        'File', 'Utilities/dynamicMatrices', ...
        'Vars', {q, dq, params});
       
    
    
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% 
    %% Dynamic with payload on ee
    % 1. Declare the only true unknown
    syms m_p real
    syms nu1 nu2 nu3 nu4 nu5 real
    syms a_ref1 a_ref2 a_ref3 a_ref4 a_ref5 real
    nu_sym = [nu1; nu2; nu3; nu4; nu5];
    a_ref_sym = [a_ref1; a_ref2; a_ref3; a_ref4; a_ref5];
    %% THE CORRECT PART: Integrated Symbolic EE Kinematics
    % Define the position of the End-Effector (at the end of link 2)
    P_ee_local = [l2; 0; 0; 1]; 
    P_ee_world = T_w2 * P_ee_local;
    P_ee = P_ee_world(1:3); % Extract SYMBOLIC [x; y; z]
    
    % Calculate the SYMBOLIC linear velocity of the End-Effector
    v_ee = jacobian(P_ee, q) * dq; 
    
    %% Payload Energy
    syms m_p real
    T_payload = 0.5 * m_p * (v_ee.' * v_ee); 
    U_payload = m_p * g * P_ee(3); % Use the symbolic Z!
    
    % 1. Sum of all energies
    T_tot = T_trasl_b + T_trasl_0 + T_trasl_1 + T_trasl_2 + ...
            T_rot_b   + T_rot_0   + T_rot_1   + T_rot_2 + T_payload;
    U_tot = U_b + U_0 + U_1 + U_2 + U_payload;
    
    %L = T-U and the dynamic system is: d/dt(dL/dqdot)-dL/dq=tau+
    
    % 2. DYNAMICS EXTRACTION (The magic of Euler-Lagrange)
    % Inertia Matrix (6x6) - The Hessian of the kinetic energy!
    M = hessian(T_tot, dq);
    
    % Gravity Vector (6x1) - The gradient of the potential!
    G = jacobian(U_tot, q).';
    
    % Simplify matrices (optional, but helps clean up sines and cosines)
    M = simplify(M);
    G = simplify(G);
    
    %% Coriolis Matrix and Centrifugal Forces (C)
    n = length(q); % Number of generalized coordinates (6 in your case)
    C = sym(zeros(n,n)); % Initialize the empty matrix C
    
    for i = 1:n
        for j = 1:n
            for k = 1:n
                % Calculation of the Christoffel symbol c_ijk
                c_ijk = 0.5 * (diff(M(i,j), q(k)) + diff(M(i,k), q(j)) - diff(M(j,k), q(i)));
                
                % Construction of matrix C
                C(i,j) = C(i,j) + c_ijk * dq(k);
            end
        end
    end
    
    % Optional: simplification to compact the terms
    C = simplify(C);     
    %% Reduced dynamics   Mdnu+Cnu+G=tau where tau is tangential force and the torques of base link 0 1 and 2
    M_bar_tot = simplify(S.' * M * S);
    C_bar_tot = simplify(S.' * M * S_dot + S.' * C * S);
    G_bar_tot = simplify(S.' * G);
    %% Backstepping Regressor
    tau = C_bar_tot*nu_sym+G_bar_tot+M_bar_tot*a_ref_sym;
    Y_payload = jacobian(tau, m_p);
    % 4. Export the function
    matlabFunction(Y_payload, 'File', 'Utilities/matrixRegressor', 'Vars', {q, dq, nu_sym, a_ref_sym, params});
    matlabFunction(M_bar_tot, C_bar_tot, G_bar_tot,'File', 'Utilities/payloadDynamic','Vars', {q, dq, params, m_p});
end