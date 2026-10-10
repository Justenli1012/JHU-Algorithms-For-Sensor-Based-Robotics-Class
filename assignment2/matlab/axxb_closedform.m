function X = axxb_closedform(e_bh, e_sc)

    % ROS quaternion:    [qx qy qz qw]
    % MATLAB quat2rotm: [qw qx qy qz]
    
    %% Convert e_bh into homogeneous transformations
    
    q1 = [e_bh(1,7), e_bh(1,4), e_bh(1,5), e_bh(1,6)];
    R1 = quat2rotm(q1);
    E1 = [R1, e_bh(1,1:3)';
          0 0 0 1];
    
    q2 = [e_bh(2,7), e_bh(2,4), e_bh(2,5), e_bh(2,6)];
    R2 = quat2rotm(q2);
    E2 = [R2, e_bh(2,1:3)';
          0 0 0 1];
    
    q3 = [e_bh(3,7), e_bh(3,4), e_bh(3,5), e_bh(3,6)];
    R3 = quat2rotm(q3);
    E3 = [R3, e_bh(3,1:3)';
          0 0 0 1];
    
    
    %% Convert e_sc into homogeneous transformations
    
    q1_sc = [e_sc(1,7), e_sc(1,4), e_sc(1,5), e_sc(1,6)];
    R1_sc = quat2rotm(q1_sc);
    E1_sc = [R1_sc, e_sc(1,1:3)';
             0 0 0 1];
    
    q2_sc = [e_sc(2,7), e_sc(2,4), e_sc(2,5), e_sc(2,6)];
    R2_sc = quat2rotm(q2_sc);
    E2_sc = [R2_sc, e_sc(2,1:3)';
             0 0 0 1];
    
    q3_sc = [e_sc(3,7), e_sc(3,4), e_sc(3,5), e_sc(3,6)];
    R3_sc = quat2rotm(q3_sc);
    E3_sc = [R3_sc, e_sc(3,1:3)';
             0 0 0 1];
    
    
    %% Construct relative motions
    % We decided to use pose 1->2 and pose 1->3
    
    A1 = E1 \ E2;
    A2 = E1 \ E3;
    
    B1 = E1_sc / E2_sc;
    B2 = E1_sc / E3_sc;
    
    
    %% Extract rotation and translation
    
    RA1 = A1(1:3,1:3);
    tA1 = A1(1:3,4);
    
    RA2 = A2(1:3,1:3);
    tA2 = A2(1:3,4);
    
    RB1 = B1(1:3,1:3);
    tB1 = B1(1:3,4);
    
    RB2 = B2(1:3,1:3);
    tB2 = B2(1:3,4);
    
    
    %% Park-Martin rotation solution
    
    LA1 = logm(RA1);
    alpha1 = [LA1(3,2);
              LA1(1,3);
              LA1(2,1)];
    
    LA2 = logm(RA2);
    alpha2 = [LA2(3,2);
              LA2(1,3);
              LA2(2,1)];
    
    LB1 = logm(RB1);
    beta1 = [LB1(3,2);
             LB1(1,3);
             LB1(2,1)];
    
    LB2 = logm(RB2);
    beta2 = [LB2(3,2);
             LB2(1,3);
             LB2(2,1)];
    
    
    %% Closed-form Rx
    % alpha = Rx * beta
    %
    % Add cross products to form full 3x3 bases
    
    Arot = [alpha1, alpha2, cross(alpha1, alpha2)];
    Brot = [beta1,  beta2,  cross(beta1, beta2)];
    
    Rx = Arot / Brot;
    
    
    %% Solve translation
    %
    % (RA - I) tx = Rx*tB - tA
    
    M = [
        RA1 - eye(3);
        RA2 - eye(3)
    ];
    
    b = [
        Rx*tB1 - tA1;
        Rx*tB2 - tA2
    ];
    
    tx = M \ b;
    
    
    %% Final hand-eye transformation
    
    X = [Rx, tx;
         0 0 0 1];

end