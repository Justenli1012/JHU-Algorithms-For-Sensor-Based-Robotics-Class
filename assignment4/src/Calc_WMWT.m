clear;
clc;

% State orientation
syms theta_x theta_y theta_z real

% Inputs
syms v w dt real

% Noise tuning parameters
syms alpha1 alpha2 alpha3 alpha4 real

% Components of world-frame forward velocity
a = cos(theta_y)*cos(theta_z);

b = cos(theta_x)*sin(theta_z) ...
    + sin(theta_x)*sin(theta_y)*cos(theta_z);

c = sin(theta_x)*sin(theta_z) ...
    - cos(theta_x)*sin(theta_y)*cos(theta_z);

% Process noise Jacobian W
W = [dt*a, 0;
    dt*b, 0;
    dt*c, 0;
    0,    0;
    0,    0;
    0,    dt];

% Input noise covariance M
M = [alpha1*v^2 + alpha2*w^2, 0;
    0, alpha3*v^2 + alpha4*w^2];

% Process covariance
WMWt = W*M*W.';

% Simplify
WMWt = simplify(WMWt);

% Display matrix
disp('W = ');
disp(W);

disp('M = ');
disp(M);

disp('WMWt = ');
disp(WMWt);

% Generate C code
disp('C code for WMWt:');
ccode(WMWt)