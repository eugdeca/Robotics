function [R,T] = frame_change(tag, theta, rel_pos) 
%% Function to calculate the matrix of change of frame
    switch tag
        case 'x'
            R = [1, 0,          0; 
                 0, cos(theta), -sin(theta); 
                 0, sin(theta), cos(theta)];
        case 'y'
            R = [cos(theta),  0, sin(theta); 
                     0,       1, 0; 
                 -sin(theta), 0, cos(theta)];
        case 'z'
            R = [cos(theta), -sin(theta), 0; 
                 sin(theta),  cos(theta), 0;
                     0,           0,      1];
        otherwise
            error('Tag is not valid. Use ''x'', ''y'' or ''z''.');
    end
    %Final matrix
    T = [R,  rel_pos;
        zeros(1,3), 1];
end