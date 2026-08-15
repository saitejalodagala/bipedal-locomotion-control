%% MASTER RUN SCRIPT: 5-LINK PLANAR BIPED DYNAMIC WALKING
% =========================================================================
% Project: Bipedal Locomotion & Control Suite in MATLAB
% Topic:   5-Link Planar Biped Locomotion using Hybrid Zero Dynamics (HZD),
%          Feedback Linearization, Impact Dynamics, and Poincaré Map Stability.
%
% Theoretical References:
%   1. Westervelt, Grizzle, Chevallereau, Choi, Morris (2007)
%      "Feedback Control of Dynamic Bipedal Robot Locomotion", CRC Press.
%   2. Grizzle, Abba, Plestan (2001)
%      "Asymptotically Stable Walking for Underactuated Biped Robots", IEEE TAC.
% =========================================================================

clear; clc; close all;

% 1. Add all project folders to MATLAB search path
project_dir = fileparts(mfilename('fullpath'));
addpath(genpath(project_dir));

fprintf('=================================================================\n');
fprintf('   5-LINK PLANAR BIPED HYBRID DYNAMICS & LOCOMOTION DEMO         \n');
fprintf('=================================================================\n\n');

%% 2. Load Robot Physical Parameters
params = Biped5LinkParams();
fprintf('Robot Total Mass: %.1f kg | Height: %.2f m\n', params.total_mass, params.total_height);
fprintf('Actuator Torque Limit: +/- %.1f N*m\n\n', params.torque_max);

%% 3. Simulate Multi-Step Hybrid Walking
num_steps = 8;
controller_type = 'HZD_FeedbackLinearization'; % 'HZD_FeedbackLinearization' or 'ComputedTorque'

sim_results = simulate_5link_gait(num_steps, [], [], controller_type, params);

%% 4. Perform Formal Poincaré Orbital Stability Analysis
fprintf('\n--- Running Poincaré Map Eigenvalue Analysis ---\n');
poincare_res = poincare_stability_analysis(sim_results.step_events(end).q_plus, params);

%% 5. Plot Diagnostics & Locomotion Performance
fprintf('Generating diagnostic plots (joint states, phase portraits, torques)...\n');
plot_locomotion_metrics(sim_results, '2D');

%% 6. Run Interactive 2D Stick-Figure Animation
fprintf('Starting 2D stick figure animation...\n');
animate_biped_2d(sim_results, 1.0);

fprintf('\n=== Demo Completed Successfully ===\n');
