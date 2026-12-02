clear;
clc;

% State variables
syms x y z theta_x theta_y theta_z real

% Inputs
syms v w dt real

% Define the 6 terms of f
f1 = x + v*dt*cos(theta_y)*cos(theta_z);

f2 = y + v*dt*( ...
    cos(theta_x)*sin(theta_z) + ...
    sin(theta_x)*sin(theta_y)*cos(theta_z));

f3 = z + v*dt*( ...
    sin(theta_x)*sin(theta_z) - ...
    cos(theta_x)*sin(theta_y)*cos(theta_z));

f4 = theta_x;
f5 = theta_y;
f6 = theta_z + w*dt;

% Stack into process model
f = [f1;
    f2;
    f3;
    f4;
    f5;
    f6]

% State vector
state = [x;
    y;
    z;
    theta_x;
    theta_y;
    theta_z]

% Compute system Jacobian A = df/dstate
A = jacobian(f, state)

% Simplify
A = simplify(A);

disp('Process model f:')
pretty(f)

disp('Jacobian A:')
pretty(A)

ccode(A)