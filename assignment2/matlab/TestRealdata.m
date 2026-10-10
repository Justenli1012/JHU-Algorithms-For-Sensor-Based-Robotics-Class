clear;
clc;

%% Real ROS data
% [tx ty tz qx qy qz qw]
% 12 Datapoints/Orienations of Robot Arm

e_bh = [
    0.494   0.101   0.185   0.110   0.993   0.049   0.005;
    0.503  -0.014   0.185   0.223   0.973   0.048   0.011;
    0.469  -0.002   0.348   0.211   0.960   0.026   0.183;
    0.507  -0.016   0.434   0.201   0.937   0.012   0.284;
    0.465  -0.000   0.189   0.219   0.971   0.039   0.085;
    0.417   0.080   0.150   0.223   0.962   0.159   0.010;
    0.485  -0.044   0.201   0.305   0.936   0.136   0.113;
    0.395   0.012   0.161   0.276   0.922   0.100   0.253;
    0.417   0.006   0.250   0.326   0.928   0.179  -0.013;
    0.528  -0.063   0.428   0.276   0.923   0.115   0.243;
    0.414   0.008   0.510   0.253   0.905   0.090   0.330;
    0.496   0.090   0.295   0.950  -0.125   0.249   0.141];

e_sc = [
    0.004  -0.052   0.340   0.110   0.992   0.053  -0.004;
    0.042   0.055   0.351   0.224   0.974   0.046  -0.009;
    0.125   0.032   0.500   0.212   0.960   0.026  -0.181;
    0.274   0.015   0.524   0.202   0.937   0.012  -0.286;
    0.030   0.056   0.357   0.219   0.971   0.039  -0.086;
   -0.085  -0.017   0.290   0.223   0.962   0.159  -0.008;
    0.073   0.039   0.366   0.306   0.936   0.135  -0.113;
    0.016   0.048   0.356   0.276   0.922   0.099  -0.251;
   -0.072   0.027   0.405   0.326   0.928   0.178   0.013;
    0.254  -0.047   0.522   0.276   0.923   0.114  -0.244;
    0.253  -0.079   0.612   0.254   0.906   0.089  -0.328;
   -0.099   0.084   0.443   0.950  -0.127   0.248  -0.138];

%% Closed-form result using the 3 measurements

X_closed = axxb_closedform(e_bh, e_sc);

disp("Closed-form X:")
disp(X_closed)

%% Check rotation matrix

R_closed = X_closed(1:3,1:3);

disp("det(R):")
disp(det(R_closed))

%% Check AX = XB residuals

% Rebuild the 3 absolute transforms

E_bh = zeros(4,4,3);
E_sc = zeros(4,4,3);

for i = 1:3

    q_bh = [e_bh(i,7), e_bh(i,4:6)];
    R_bh = quat2rotm(q_bh);
    t_bh = e_bh(i,1:3)';

    E_bh(:,:,i) = [
        R_bh  t_bh;
        0 0 0 1
    ];

    q_sc = [e_sc(i,7), e_sc(i,4:6)];
    R_sc = quat2rotm(q_sc);
    t_sc = e_sc(i,1:3)';

    E_sc(:,:,i) = [
        R_sc  t_sc;
        0 0 0 1
    ];

end

%% Relative motions

A1 = inv(E_bh(:,:,1)) * E_bh(:,:,2);
A2 = inv(E_bh(:,:,1)) * E_bh(:,:,3);

B1 = E_sc(:,:,1) * inv(E_sc(:,:,2));
B2 = E_sc(:,:,1) * inv(E_sc(:,:,3));

%% Error checking

error1 = norm(A1 * X_closed - X_closed * B1);
error2 = norm(A2 * X_closed - X_closed * B2);

disp("AX-XB error for motion 1:")
disp(error1)

disp("AX-XB error for motion 2:")
disp(error2)

X_ls = axxb(e_bh, e_sc);

disp("Least-squares X:")
disp(X_ls)

%% Compare with X_True

X_true = [
    1 0 0 -0.032;
    0 1 0 -0.063;
    0 0 1 -0.164;
    0 0 0  1
];


X_est = X_ls;

% Translation error
t_true = X_true(1:3,4);
t_est  = X_est(1:3,4);
translation_error = norm(t_true - t_est);

disp("Translation error (mm):")
disp(translation_error * 1000)

% Rotation error
R_true = X_true(1:3,1:3);
R_est  = X_est(1:3,1:3);
R_error = R_true * R_est';
theta_error = acos((trace(R_error) - 1)/2);

disp("Rotation error (rad):")
disp(theta_error)