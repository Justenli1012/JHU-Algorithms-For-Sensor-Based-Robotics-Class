function Rx = solveRx( alphas, betas )
    % alphas = [a1 a2 a3 ... an], a1 = [ax ay az].T
    % betas = [b1 b2 b3 ... bn]

    % Rx = (M.T*M)^(-1/2) * M.T
    % M = sum(beta_i * alpha_i^T) ; M_1 = [b1a1 b1a2 b1a3 ; 
    %                                    b2a1 b2a2 b2a3;
    %                                    b3a1 b3a2 b3a3]
    % Add up all M's for #pairs of alpha's,beta's

    
    N = size(alphas, 2); % N = #col's in alphas, or value of n in a_n
    M = zeros(3,3);
    
    for i = 1:N
        M = M + ( (betas(:,i) * alphas(:,i)') );
    end

    Rx = (M' * M)^(-1/2) * M';
end


