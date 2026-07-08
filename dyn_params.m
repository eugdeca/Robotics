%% Plausible Parameters Script - 3R Mobile Robot (FULLY PARAMETRIC)
% All units are in the International System (kg, m, s)

%% 1. Global Constants
g = 9.81;
h_base = 0.15; % CoM height of the platform from the ground

%% 2. Mobile Base (Unicycle Platform)
% Assumed as a square-based parallelepiped
L_base = 0.50; % Side of the square (50 cm)
m_b = 20.0; 

% Total base height is twice its CoM height
H_base_tot = 2 * h_base; 

% Barycentric inertias for a parallelepiped
Ibx = (1/12) * m_b * (L_base^2 + H_base_tot^2); % Roll
Iby = (1/12) * m_b * (L_base^2 + H_base_tot^2); % Pitch
Ibz = (1/12) * m_b * (L_base^2 + L_base^2);     % Yaw (Rotation around Z)

%% 3. Link 0 (Turret / Pan)
% Assumed as a solid vertical cylinder
m0 = 3.0; 
l0 = 0.05;     % Turret height
r0 = 0.1;      % Turret radius (10 cm)
h0 = l0/2 + h_base;

% Barycentric inertias for a cylinder aligned with Z
I0x = (1/12) * m0 * (3*r0^2 + l0^2);
I0y = (1/12) * m0 * (3*r0^2 + l0^2);
I0z = (1/2)  * m0 * r0^2; % Principal inertia of the Pan rotation

%% 4. Link 1 (First Arm / Tilt)
% Assumed as a solid cylinder aligned along the local X-axis
l1 = 0.4;
m1 = 2.5;
r1 = 0.05;     % Arm radius (5 cm)
lc1 = l1 / 2;  % CoM exactly in the middle

% Barycentric inertias for a cylinder aligned with X
I1x = (1/2)  * m1 * r1^2;            % Very low (rotation along the arm axis)
I1y = (1/12) * m1 * (3*r1^2 + l1^2); % Principal inertia (Tilt)
I1z = (1/12) * m1 * (3*r1^2 + l1^2);

%% 5. Link 2 (Second Arm / Forearm)
% Assumed as a solid cylinder aligned along the local X-axis
l2 = 0.3;
m2 = 1.5;
r2 = 0.04;     % Forearm radius (4 cm)
lc2 = l2 / 2;  % CoM exactly in the middle

% Barycentric inertias for a cylinder aligned with X
I2x = (1/2)  * m2 * r2^2;
I2y = (1/12) * m2 * (3*r2^2 + l2^2);
I2z = (1/12) * m2 * (3*r2^2 + l2^2);

%% 6. Params Vector for generated functions
% Strictly in the same order required by MATLAB functions
params_val = [m_b, m0, m1, m2, ...
              Ibx, Iby, Ibz, ...
              I0x, I0y, I0z, ...
              I1x, I1y, I1z, ...
              I2x, I2y, I2z, ...
              l0, l1, l2, lc1, lc2, h_base, h0, g];
              
% Payload
m_p_true = 5;