%% MASTER RUN SCRIPT: 3D HUMANOID BIPED WALKING (LIPM + ZMP PREVIEW)
% =========================================================================
% Project: Bipedal Locomotion & Control Suite in MATLAB
% Topic:   3D Biped Locomotion using Linear Inverted Pendulum Model (LIPM),
%          Optimal Discrete ZMP Preview Control (Kajita et al.),
%          12-DOF Inverse Kinematics, and Instantaneous Capture Point (CP / XCoM).
%
% Theoretical References:
%   1. Kajita, Kanehiro, Kaneko, Fujiwara, Harada, Hirukawa (2003)
%      "Biped walking pattern generation by using preview control of zero-moment point", IEEE ICRA.
%   2. Pratt, Carff, Drakunov, Goswami (2006)
%      "Capture Point: A Step towards Humanoid Push recovery", IEEE-RAS Humanoids.
% =========================================================================

clear; clc; close all;

% 1. Add all project folders to MATLAB search path
project_dir = fileparts(mfilename('fullpath'));
addpath(genpath(project_dir));

fprintf('=================================================================\n');
fprintf('   3D HUMANOID BIPED LOCOMOTION DEMO (LIPM & ZMP PREVIEW)        \n');
fprintf('=================================================================\n\n');

%% 2. Configure Simulation Parameters
num_steps   = 12;      % Number of planned footsteps
step_length = 0.22;    % Forward step length [m]
step_width  = 0.20;    % Lateral step width [m]
step_period = 0.80;    % Duration per step [s]

% Configure external push disturbance at t = 3.5 s (Force = 60 N lateral push)
push_disturbance = struct('time', 3.5, 'force', [0, 50], 'duration', 0.1);

%% 3. Execute 3D Walking Simulation
sim_3d = simulate_lipm_3d_walk(num_steps, step_length, step_width, step_period, push_disturbance);

%% 4. Plot Locomotion Metrics & ZMP Tracking
fprintf('Plotting ZMP preview tracking, lateral oscillations, and CoM trails...\n');
plot_locomotion_metrics(sim_3d, '3D');

%% 5. Play Interactive 3D Humanoid Skeleton Animation
fprintf('Launching 3D humanoid animation with real-time CoM and ZMP trails...\n');
animate_biped_3d(sim_3d, 1.0);

fprintf('\n=== 3D Demo Completed Successfully ===\n');
