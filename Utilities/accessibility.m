%% Cinematic Accessibility (LARC Filtration)
disp('--- Kinematic Accessibility Verification ---');
% 1. State and input definition
syms x y theta q0 q1 q2 real
syms v omega q0_dot q1_dot q2_dot real
q = [x; y; theta; q0; q1; q2]; % State vector n=6

% 2. Map inputs to state derivatives (Matrix S or G)
S = [cos(theta) 0 0 0 0;...
     sin(theta) 0 0 0 0;...
              0 1 0 0 0;...
              0 0 1 0 0;...
              0 0 0 1 0;...
              0 0 0 0 1];
          
% Extraction of the 5 base vector fields
g1 = S(:,1);
g2 = S(:,2);
g3 = S(:,3);
g4 = S(:,4);
g5 = S(:,5);

% 3. Step 0: Initial Filtration
delta_0 = S;
rk_delta_0 = rank(double(subs(delta_0, theta, pi/4)));
fprintf('Rank of Delta_0 (Initial): %d\n', rk_delta_0);

% 4. Step 1: Lie Bracket [g1, g2]
% Formula: [g1, g2] = (dg2/dq)*g1 - (dg1/dq)*g2
dg2_dq = jacobian(g2, q);
dg1_dq = jacobian(g1, q);
g6 = dg2_dq * g1 - dg1_dq * g2;
g6 = simplify(g6); % MATLAB will find exactly [sin(theta); -cos(theta); 0; 0; 0; 0]

% 5. Step 2: Distribution Update and LARC Check
delta_1 = [delta_0, g6];
rk_delta_1 = rank(double(subs(delta_1, theta, pi/4)));
fprintf('Rank of Delta_1 (After Lie Bracket): %d\n', rk_delta_1);

if rk_delta_1 == length(q) % If the rank is 6
    disp('-> SUCCESS: The cinematic system satisfies the LARC and is fully Accessible!');
else
    disp('-> FAILED: The system is not fully accessible.');
end