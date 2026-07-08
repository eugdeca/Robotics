function [K,omega_r] = Movement_unicycle(R,v_r, poli_des)
    omega_r = v_r / R;  % Nominal angular velocity [rad/s]
    
    %% Matrices of the linearized system (Unicycle Error)
    % The state is e = [e1; e2; e3]
    A = [0,  omega_r, 0;
        -omega_r, 0,  v_r;
         0,       0,  0];
    
    B = [-1, 0;
         0, 0;
         0, -1];
    
    %% Gain K calculation
    K = place(A, B, poli_des);
end