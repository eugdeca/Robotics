clc
clear 
close all
addpath("Utilities","Utilities\");
%% Params
dyn_params();
% Initial conditions [x; y; theta; q0; q1;q2]
xInit = [1.5; 1.5; 0; 0; pi/4; -pi/4]; %1.5
% Trajectory parameters (Circle)
R = 0.3;            % Circle radius [m]
v_r = 0.5;          % Nominal linear velocity [m/s]
poli_des = [-1, -1.1, -1.2]; 
%% Main 
%% Cinematic Accessibility (LARC Filtration)
accessibility();
%% Payload Observability
parametricIdentification()
%% Kinematic Control
[eeInit, P_ee] = Jm(xInit,params_val); % EE initial position and full J eeDot=J*dq
out_Init = [eeInit; xInit(1:3)];
[K,omega_r] = Movement_unicycle(R,v_r, poli_des);
%% Dynamics
[M_bar, C_bar, G_bar, S] = Dynamics();
% 1. Reconstruction of the symbolic parameter vector (same order as Dynamics)
syms m_b m0 m1 m2 Ibx Iby Ibz I0x I0y I0z I1x I1y I1z I2x I2y I2z g l0 l1 l2 lc1 lc2 h_base h0 real
params_sym = [m_b, m0, m1, m2, Ibx, Iby, Ibz, I0x, I0y, I0z, I1x, I1y, I1z, I2x, I2y, I2z, l0, l1, l2, lc1, lc2, h_base, h0, g];
% 2. Substitution of physical parameters
M_bar = subs(M_bar, params_sym, params_val);
C_bar = subs(C_bar, params_sym, params_val);
G_bar = subs(G_bar, params_sym, params_val);
%% Feedback linearization
feedbackLin();