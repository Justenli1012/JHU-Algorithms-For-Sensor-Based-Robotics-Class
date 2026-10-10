% This function does everything. It preprocesses the input transformations and calls the other
% functions to solve for the hand eye calibration transformation X

function X=axxb( e_bh, e_sc )
    % e_bh: a Nx7 matrix that contain N forward kinematics measurements
    % obtained from tf_echo. The format of each row must be
    % [𝑡𝑡𝑥𝑥 𝑡𝑡𝑦𝑦 𝑡𝑡𝑧𝑧 𝑞𝑞𝑥𝑥 𝑞𝑞𝑦𝑦 𝑞𝑞𝑧𝑧 𝑞𝑞𝑤𝑤]
    % 
    % e_sc: a Nx7 matrix that contain N AR tag measurements obtained from
    % tf_echo. The format of each row must be [𝑡𝑡𝑥𝑥 𝑡𝑡𝑦𝑦 𝑡𝑡𝑧𝑧 𝑞𝑞𝑥𝑥 𝑞𝑞𝑦𝑦 𝑞𝑞𝑧𝑧 𝑞𝑞𝑤𝑤]
    % 
    % return: the 4x4 homogeneous transformation of the hand-eye
    % calibration

    %% Find E_bh = E1, E2, ... E_N, Find E_sc = S1, S2, ... S_N
    
    N = size(e_bh, 1); %N = #rows or #A's
    N_motion = N-1;

    E_bh = zeros(4,4,N);
    E_sc = zeros(4,4,N);

    for i = 1:N
        % Make E_bh = E1, E2, ... E_N
        t_bh = e_bh(i,1:3)';
        R_bh = quat2rotm( [e_bh(i,7), e_bh(i,4:6)] );

        E_bh(:,:,i) = [R_bh, t_bh; 
                        0 0 0 1];

        t_sc = e_sc(i,1:3)';
        R_sc = quat2rotm([e_sc(i,7), e_sc(i,4:6)]);
        E_sc(:,:,i) = [R_sc, t_sc; 0 0 0 1];
    end
       
    %% Then get A, B
    % A1 = E1^-1 * E2 , A2 = E1^-1 * E3, ... , A_N = E1^-1 * E_N
    % B = S1 * S_N^-1   
    % Get RA, tA, RB, tB 

    A_N = size(E_bh, 3);
    B_N = size(E_sc, 3);
    A = zeros(4,4,N_motion);
    B = zeros(4,4,N_motion);
    RA = zeros(3,3,N_motion);
    tA = zeros(3,N_motion);
    RB = zeros(3,3,N_motion);
    tB = zeros(3,N_motion);

    for i = 2:N
        j = i-1;

        A(:,:,j) = inv( E_bh(:,:,1) ) * E_bh(:,:,i);
        RA(:,:,j) = A(1:3, 1:3,j);
        tA(:,j) = A(1:3, 4,j);
    end

    for i = 2:N
        j=i-1;

        B(:,:,j) = E_sc(:,:,1) * inv( E_sc(:,:,i) );
        RB(:,:,j) = B(1:3, 1:3,j);
        tB(:,j) = B(1:3, 4,j);
    end

    %% USE A,B to solve AX=XB
    % Find alphas, betas to solve RX
    alphas = zeros(3,N);
    betas = zeros(3,N);

    for i = 1:N_motion

        %alphas
        RA_i = RA(:,:,i);
        RA_skew = logm(RA_i);
        alphas(:,i) = [RA_skew(3,2), RA_skew(1,3), RA_skew(2,1)]';
        
        %betas
        RB_i = RB(:,:,i);
        RB_skew = logm(RB_i);
        betas(:,i) = [RB_skew(3,2), RB_skew(1,3), RB_skew(2,1)]';
        
    end
    
    %%
    RX = solveRx(alphas, betas);
    tX = solveTx(RA, tA, RB, tB, RX);

    X = [RX   tX;
         0 0 0 1];
end
    