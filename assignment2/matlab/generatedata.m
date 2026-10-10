% Generate synthetic data to test hand-eye calibration.
% e_bh and e_sc are Nx7 matrices that represent E_bh and E_sc
% transformations. Each row is of the form [ tx ty tz qx qy qz qw ]
% where tx, ty and tz denote a translation and 
% qx, qy, qz, qw represent a quaternion.

% X is a randomly generated hand-eye transformation
function [e_bh, e_sc, X] = generatedata(N)
    % Assume we know the transformation between the world and the
    % checkerboard

    % E_bc = [1 0 0 1
    %         0 1 0 0
    %         0 0 1 0 
    %         0 0 0 1 ]
    E_bc = [ eye(3) [ 1; 0; 0 ]; 0 0 0 1 ]; 

    % Create a random X for generating the data
    X = randSE3();
    e_bh = [];
    e_sc = [];

    for i=1:N
        % Now that you have X and E_bc
        % TODO: Generate a random E_bh, you can use rotm2quat to convert
        % the rotation matrix to a quaternion (be careful because it
        % outputs in the format [qw, qx, qy, qz]) and append the
        % transformation to e_bh
        % Now that you have X, E_bc and E_bh
        % Find E_sc and append the transformation to e_sc
        E_bh = randSE3();
        R_bh = E_bh(1:3,1:3); 
        t_bh = E_bh(1:3,4);

        % Quaternion
        q_bh = rotm2quat(R_bh);
        q_bh = [q_bh(2) q_bh(3) q_bh(4) q_bh(1)]; % Change to ROS format [qx qy qz qw]
        
        % Append one row
        e_bh = [e_bh;
                t_bh' q_bh];


        %Solve for E_sc
        E_sc = inv(E_bh * X) * E_bc;

        R_sc = E_sc(1:3, 1:3);
        t_sc = E_sc(1:3, 4);

        q_sc = rotm2quat(R_sc);
        q_sc = [q_sc(2) q_sc(3) q_sc(4) q_sc(1)];

        e_sc = [e_sc;
            t_sc' q_sc];
     
    end
end


%% 
% Generate a random SE3 transformation
function Rt = randSE3()
    % TODO: Generate a random rotation matrix
    A = randn(3,3);

    [R, ~] = qr(A); % Gives [R, Q] where R is orthogonal (R.T*R=I)

    if det(R) < 0   % det(R) = -1: Do a reflection to get det(R)=1 BY flipping one column (make it neg) 
        R(:, 1) = -R(:, 1); % Make first column * (-1)
    end

    % Check values
    R' * R;
    det(R);
        
    % TODO: Generate a random translation
    t = randn(3,1);

    % Make transformation matrix 4x4
    Rt = [  R   t; 
          0 0 0 1];
end
 
