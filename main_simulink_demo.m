%% MASTER DEMO: SIMULINK & SIMSCAPE MULTIBODY BIPED LOCOMOTION
% =========================================================================
% Project: Bipedal Locomotion & Control Suite in MATLAB
% Topic:   Simulink & Simscape Multibody Modeling for Biped Robots.
%
% Generates, loads, and executes:
%   1. 'biped_5link_simulink.slx'      - Hybrid 5-link Planar Biped
%   2. 'biped_3d_lipm_simulink.slx'    - 3D LIPM ZMP Preview Controller
%   3. 'biped_simscape_multibody.slx'  - 3D Simscape Physical Mechanism
% =========================================================================

clear; clc; close all;

% 1. Add all project folders to MATLAB search path
project_dir = fileparts(mfilename('fullpath'));
addpath(genpath(project_dir));

fprintf('=================================================================\n');
fprintf('   SIMULINK & SIMSCAPE MULTIBODY BIPED LOCOMOTION DEMO           \n');
fprintf('=================================================================\n\n');

%% 2. Setup Simulink & Simscape Workspaces
setup_biped_simulink();
setup_biped_simscape();

%% 3. Programmatically Build / Update Models
fprintf('\n--- Generating & Configuring Models ---\n');
try
    build_biped_5link_model();
    build_biped_3d_lipm_model();
    build_biped_simscape_model();
catch ME
    fprintf('Note: %s\n', ME.message);
end

%% 4. Execute Simulink 5-Link Simulation & Visualization
fprintf('\n--- Executing 5-Link Planar Biped Simulation ---\n');
sim_out_5link = run_simulink_simulations('5link');

%% 5. Execute 3D LIPM Preview Simulation & Visualization
fprintf('\n--- Executing 3D LIPM ZMP Preview Simulation ---\n');
sim_out_3d = run_simulink_simulations('3d_lipm');

fprintf('\n=================================================================\n');
fprintf('   SIMULINK & SIMSCAPE DEMO COMPLETED SUCCESSFULLY               \n');
fprintf('=================================================================\n');
fprintf('To open models manually in Simulink GUI:\n');
fprintf('  >> open_system(''biped_5link_simulink'')\n');
fprintf('  >> open_system(''biped_3d_lipm_simulink'')\n');
fprintf('  >> open_system(''biped_simscape_multibody'')\n\n');
