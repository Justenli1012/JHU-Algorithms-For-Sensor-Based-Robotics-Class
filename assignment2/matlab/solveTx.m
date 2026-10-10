function tx = solveTx( RA, tA, RB, tB, RX )
% RA: a 3x3xN matrix with all the rotations matrices 𝑅𝑅𝐴𝐴𝑖𝑖, 
% where N = #matrices
% tA: a 3xN matrix with all the translation vectors 𝒕𝒕𝐴𝐴𝑖𝑖
% RB: a 3x3xN matrix with all the rotations matrices 𝑅𝑅𝐵𝐵𝑖𝑖
% tB: a 3xN matrix with all the translation vectors 𝒕𝒕𝐵𝐵𝑖𝑖
% RX: the 3x3 rotation matrix Rx
% return: the 3x1 translation vector tx
    
    % tx = A \ b
    N = size(RA, 3); %N = # of RA_i matrices stacked in RA
    A = [];
    b = [];

    for i = 1:N
        %Make A_i
        RA_i = RA(:,:,i);
        A_i = eye(3) - RA_i;
        
        %Make b 
        tA_i = tA(:,i);
        tB_i = tB(:,i);
        b_i = tA_i - RX*tB_i;
        
        %Add to large matrices
        A = [A; A_i];
        b = [b; b_i];
        
    end
   
    tx = A \ b;

end 

    %%
    % X = [Rx,  tx;
    %      0 0 0 1];
    % 
    % Error Check
    % left1  = A1 * X;
    % right1 = X * B1;
    % left2  = A2 * X;
    % right2 = X * B2;
    % 
    % error1 = norm(left1 - right1);
    % error2 = norm(left2 - right2);