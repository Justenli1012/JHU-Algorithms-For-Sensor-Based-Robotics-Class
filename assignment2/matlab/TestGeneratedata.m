clear;
clc;

%% Generate 3 perfect measurements
[e_bh, e_sc, X_true] = generatedata(5); %Use 3 and N>3

%% Run closed-form calibration
X_result = axxb_closedform(e_bh, e_sc);

%% Compare
disp("True X:")
disp(X_true)

disp("Calculated X:")
disp(X_result)

disp("Difference:")
disp(X_result - X_true)

disp("Error:")
disp(norm(X_result - X_true))