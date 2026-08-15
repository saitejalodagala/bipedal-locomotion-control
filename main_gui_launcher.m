%% MASTER GUI LAUNCHER: BIPED LOCOMOTION & CONTROL APP
% =========================================================================
% Project: Bipedal Locomotion & Control Suite in MATLAB
% Launches the interactive GUI with live sliders, real-time animation,
% push disturbance buttons, and stability diagnostics.
% =========================================================================

clear; clc; close all;

% Add all subfolders to path
project_dir = fileparts(mfilename('fullpath'));
addpath(genpath(project_dir));

fprintf('Launching Biped Locomotion MATLAB Interactive Application...\n');
app = BipedLocomotionApp();
