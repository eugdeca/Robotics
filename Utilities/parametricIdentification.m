%% Payload Observability
% 1. Symbolic Variables Definition
syms q0 q1 q2 real
syms dq0 dq1 dq2 real
syms ddq0 ddq1 ddq2 real
syms m_p real % Payload (uncertain parameter)

q = [q0; q1; q2];
dq = [dq0; dq1; dq2];
ddq = [ddq0; ddq1; ddq2];

% 2. Forward Kinematics
% Link0 (Fixed base, Pan rotation on Z)
[Rb0, T_b0] = frame_change('z', q0, [0; 0; h0]);
% Link1 (Tilt 1 on Y)
[R01, T_01] = frame_change('y', q1, [0; 0; l0/2]);
% Link2 (Tilt 2 on Y)
[R12, T_12] = frame_change('y', q2, [l1; 0; 0]);

% Absolute transformations
T_w0 = T_b0;
T_w1 = T_w0 * T_01;
T_w2 = T_w1 * T_12;

% 3. Center of Mass (CoM) Positions and Velocities
P_c0_local = [0; 0; 0; 1];
P_c1_local = [lc1; 0; 0; 1];
P_c2_local = [lc2; 0; 0; 1];

P_c0 = T_w0 * P_c0_local; P_c0 = P_c0(1:3);
P_c1 = T_w1 * P_c1_local; P_c1 = P_c1(1:3);
P_c2 = T_w2 * P_c2_local; P_c2 = P_c2(1:3);

v_c0 = jacobian(P_c0, q) * dq;
v_c1 = jacobian(P_c1, q) * dq;
v_c2 = jacobian(P_c2, q) * dq;

% 4. Addition of End-Effector and Payload
P_ee_local = [l2; 0; 0; 1];
P_ee_world = T_w2 * P_ee_local;
P_ee = P_ee_world(1:3);
v_ee = jacobian(P_ee, q) * dq;

% 5. Translational and Potential Energies (Including Payload)
T_trasl_0 = 0.5 * m0  * (v_c0.' * v_c0);
T_trasl_1 = 0.5 * m1  * (v_c1.' * v_c1);
T_trasl_2 = 0.5 * m2  * (v_c2.' * v_c2);
T_payload = 0.5 * m_p * (v_ee.' * v_ee); % Payload Kinetic Energy

U_0 = m0  * g * P_c0(3);
U_1 = m1  * g * P_c1(3);
U_2 = m2  * g * P_c2(3);
U_payload = m_p * g * P_ee(3); % Payload Potential Energy

% 6. Rotational Energies (Robot only)
I_tensor_0 = diag([I0x, I0y, I0z]);
I_tensor_1 = diag([I1x, I1y, I1z]);
I_tensor_2 = diag([I2x, I2y, I2z]);

R_w0 = T_w0(1:3, 1:3);
R_w1 = T_w1(1:3, 1:3);
R_w2 = T_w2(1:3, 1:3);

omega_0_world = [0; 0; dq0];
omega_1_world = omega_0_world + R_w0 * [0; dq1; 0];
omega_2_world = omega_1_world + R_w1 * [0; dq2; 0];

omega_0_local = R_w0.' * omega_0_world;
omega_1_local = R_w1.' * omega_1_world;
omega_2_local = R_w2.' * omega_2_world;

T_rot_0 = 0.5 * (omega_0_local.' * I_tensor_0 * omega_0_local);
T_rot_1 = 0.5 * (omega_1_local.' * I_tensor_1 * omega_1_local);
T_rot_2 = 0.5 * (omega_2_local.' * I_tensor_2 * omega_2_local);

% 7. Energy Sum and Dynamics Calculation (M, C, G)
T_tot = T_trasl_0 + T_trasl_1 + T_trasl_2 + T_rot_0 + T_rot_1 + T_rot_2 + T_payload;
U_tot = U_0 + U_1 + U_2 + U_payload;

% Inertia Matrix
M = hessian(T_tot, dq);
M = simplify(M);

% Gravity Vector
G_vec = jacobian(U_tot, q).';
G_vec = simplify(G_vec);

% Coriolis Matrix
n = length(q);
C = sym(zeros(n,n));
for i = 1:n
    for j = 1:n
        for k = 1:n
            c_ijk = 0.5 * (diff(M(i,j), q(k)) + diff(M(i,k), q(j)) - diff(M(j,k), q(i)));
            C(i,j) = C(i,j) + c_ijk * dq(k);
        end
    end
end
C = simplify(C);

% ---------------------------------------------------------
% PARAMETRIC OBSERVABILITY (Hermann-Krener Method)
% ---------------------------------------------------------
disp('--- Formal Parametric Observability Calculation ---');

% 1. Extended State Definition X (7x1)
X = [q; dq; m_p];
q_num = [pi/4; pi/6; pi/3];
dq_num = [1; 0.5; -0.5];

% 2. Affine system representation: X_dot = f_x + g_x * tau
% Retrieve acceleration: ddq = inv(M) * (tau - C*dq - G_vec)
invM = inv(M); % NOTE: If the PC slows down here, it's normal, symbolic inverse is heavy.

% Drift vector field f_x (7x1)
f_x = [ dq;
    -invM * (C*dq + G_vec);
    0 ]; % m_p is constant, zero derivative

% Control matrix g_x (7x3, since we have 3 torques tau)
g_x = [ zeros(3,3);
    invM;
    zeros(1,3) ];

% 3. System output (Sensors read joint positions)
h_x = q;

% Construction of the Observability Codistribution (Delta)
% STEP 0: Output gradient with respect to state X
Omega_0 = jacobian(h_x, X);
Omega_0_num = double(subs(Omega_0, ...
    [q0, q1, q2, dq0, dq1, dq2, m_p], ...
    [q_num(1), q_num(2), q_num(3), dq_num(1), dq_num(2), dq_num(3), 2.5]));
rank_Omega_0 = rank(Omega_0_num);
fprintf('Rank of Codistribution Omega0: %d\n', rank_Omega_0);
% Expected result: [eye(3), zeros(3,3), zeros(3,1)] -> [eye(3), zeros(3,4)] as you mentioned.
disp('Calculated Omega_0 (Rank 3 - Position information)');

% STEP 1: First Lie Derivative (L_f h)
Lf_h = jacobian(h_x, X) * f_x; % It results exactly equal to 'dq'
% Add the gradient of the first Lie derivative
d_Lf_h = jacobian(Lf_h, X);
% Expected result: [zeros(3,3), eye(3), zeros(3,1)]
Omega_1 = [Omega_0; d_Lf_h];
Omega_1_num = double(subs(Omega_1, ...
    [q0, q1, q2, dq0, dq1, dq2, m_p], ...
    [q_num(1), q_num(2), q_num(3), dq_num(1), dq_num(2), dq_num(3), 2.5]));
rank_Omega_1 = rank(Omega_1_num);
fprintf('Rank of Codistribution Omega1: %d\n', rank_Omega_1);
disp('Calculated Omega_1 (Rank 6 - Velocity information)');

% STEP 2: Second Lie Derivative (L^2_f h)
% This is where the actual dynamics come into play and m_p appears!
Lf2_h = jacobian(Lf_h, X) * f_x; % Equivalent to the free acceleration: -invM*(C*dq + G)
% Calculate the gradient of this monster with respect to X
d_Lf2_h = jacobian(Lf2_h, X);
Omega_2 = [Omega_1; d_Lf2_h];
disp('Calculated Omega_2 (Dimension 9x7 - Acceleration and mass information)');

Omega_2_num = double(subs(Omega_2, ...
    [q0, q1, q2, dq0, dq1, dq2, m_p], ...
    [q_num(1), q_num(2), q_num(3), dq_num(1), dq_num(2), dq_num(3), 2.5]));
rank_Omega_2 = rank(Omega_2_num);
fprintf('Rank of Codistribution Omega2: %d\n', rank_Omega_2);

if rank_Omega_2 == length(X)
    disp('>> SUCCESS: Rank is full (7). The annihilator distribution is empty.');
    disp('>> THE PARAMETER m_p IS STRUCTURALLY OBSERVABLE.');
else
    disp('>> FAILED: The parameter is not observable.');
end