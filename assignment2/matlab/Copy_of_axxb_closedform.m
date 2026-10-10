
%[tx ty tz qx qy qz qw] ROS Form: have to convert to matlab form [tx ty tz qw qx qy qz] 
e_bh = [
    0.428 -0.002 0.235 0.767 -0.634 -0.094 -0.022;
    0.432 -0.035 0.023 0.772 -0.634 -0.044  0.014;
    0.417  0.013 0.041 0.811 -0.584 -0.007 -0.035
    ];

e_sc = [
    0.084 -0.029 0.388 0.767 -0.633 -0.100 0.024;
    0.067  0.007 0.287 0.773 -0.627 -0.028 0.099;
    0.073 -0.010 0.207 0.811 -0.584 -0.007 0.034
    ];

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

%For B: solving for sensor to checkerboard transformations using e_sc
% e_sc transformations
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
%Solve A1, A2, B1, B2
A1 = inv(E1)*E2
A2 = inv(E1)*E3;
B1 = E1_sc * inv(E2_sc);
B2 = E1_sc * inv(E3_sc);

%Extract R and t 
RA1 = A1(1:3,1:3);
tA1 = A1(1:3,4);
RA2 = A2(1:3,1:3);
tA2 = A2(1:3,4);

RB1 = B1(1:3,1:3);
tB1 = B1(1:3,4);
RB2 = B2(1:3,1:3);
tB2 = B2(1:3,4);

%Use Park and Martin Method to solve AX=XB 
% 1) RA*RX = RX*RB
% 2) use RX to solve tx using least squares: Ra*tx + ta = Rx*tb + tx
%     Rearrange: Ra*tx - tx = Rx*tb - ta  
%              = (Ra - I)tx = Rx*tb - ta
%     [RA1 - I ] tx = [Rx*tB1 - tA1]
%     [RA2 - I ] tx = [Rx*tB2 - tA2]

% 1) Solve for Rx --> log(RA1) = RA1_skew --> alpha1 , beta1
RA1_skew = logm(RA1)
alpha1 = [RA1_skew(3,2);
          RA1_skew(1,3);
          RA1_skew(2,1) ];
RA2_skew = logm(RA2);
alpha2 = [RA2_skew(3,2); 
          RA2_skew(1,3); 
          RA2_skew(2,1) ];

RB1_skew = logm(RB1)
beta1 = [RB1_skew(3,2);
         RB1_skew(1,3);
         RB1_skew(2,1) ];
RB22_skew = logm(RB2);
beta2 = [RB2_skew(3,2);
         RB2_skew(1,3);
         RB2_skew(2,1)];
% R = A * B^-1
Rx = A * inv(B)

% tx = M \ b
M = [
    RA1 - eye(3);
    RA2 - eye(3)
    ];

b = [
    Rx*tB1 - tA1;
    Rx*tB2 - tA2
    ];

tx = M \ b;

X = [Rx,  tx;
     0 0 0 1];

%Error Check
left1  = A1 * X;
right1 = X * B1;
left2  = A2 * X;
right2 = X * B2;

error1 = norm(left1 - right1);
error2 = norm(left2 - right2);

% Compare X to actual camera transform in simulation
t = X(1:3,4); % t = [X Y Z]
R = X(1:3,1:3)
q = rotm2quat(R); % MATLAB gives [qw qx qy qz]

qx = q(2); qy = q(3); qz = q(4); qw = q(1); %convert to ROS form

% RUN in ROS
% ros2 run tf2_ros static_transform_publisher \
% --x X --y Y --z Z \
% --qx QX --qy QY --qz QZ --qw QW \
% --frame-id gripper_pick \
% --child-frame-id result








