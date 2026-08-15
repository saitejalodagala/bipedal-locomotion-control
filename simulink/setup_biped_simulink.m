function sim_env = setup_biped_simulink()
% SETUP_BIPED_SIMULINK Initializes workspace data, bus definitions, and
% configuration parameters for Simulink and Simscape biped locomotion models.
%
% Sets up:
%   - 5-Link Planar Biped physical parameters, initial states, and Bézier gait
%   - 3D LIPM ZMP Preview Controller discrete gains (DARE) and sample times
%   - Solver parameters (ode45 / ode15s with variable/fixed step)
%   - Bus and signal routing objects for Simulink models

    % Add all parent paths
    current_dir = fileparts(mfilename('fullpath'));
    project_root = fileparts(current_dir);
    addpath(genpath(project_root));

    fprintf('=== Initializing Biped Locomotion Simulink Environment ===\n');

    %% 1. 5-Link Planar Biped Parameters
    sim_env = struct();
    sim_env.params = Biped5LinkParams();
    sim_env.gait   = BezierGaitGenerator();

    % Initial periodic limit cycle states
    sim_env.q0     = [-0.15; 0.12; -0.07; 0.28; 0.32];
    sim_env.qdot0  = [0.85; 0.50; -0.05; -1.20; -1.50];

    % Control Gains for Simulink
    sim_env.Kp_5link = 400.0;
    sim_env.Kd_5link = 40.0;

    %% 2. 3D LIPM & Preview Controller Parameters
    zc = 0.70;
    Ts = 0.005;
    g  = 9.81;

    sim_env.lipm       = LIPM_3D(zc, Ts, g);
    sim_env.planner    = FootstepPlanner3D(12, 0.22, 0.20, 0.05, 0.80, 0.0);
    sim_env.zmp_traj   = ZMPTrajectoryGenerator(sim_env.planner, Ts, 0.15);
    sim_env.controller = ZMPPreviewController(sim_env.lipm, 320, 1.0, 1e-6);
    sim_env.kinematics = Biped3DKinematics();

    % Preview Gains Matrix
    sim_env.Gi = sim_env.controller.Gi;
    sim_env.Gx = sim_env.controller.Gx;
    sim_env.Gp = sim_env.controller.Gp;
    sim_env.N_preview = sim_env.controller.N_preview;
    sim_env.Ts = Ts;

    %% 3. Simulation Solver Settings
    sim_env.StopTime = sim_env.planner.total_time;
    sim_env.MaxStep  = 0.005;
    sim_env.RelTol   = 1e-5;
    sim_env.AbsTol   = 1e-7;

    % Export variables to base workspace for Simulink block access
    assignin('base', 'biped_params', sim_env.params);
    assignin('base', 'gait_params',  sim_env.gait);
    assignin('base', 'q0',           sim_env.q0);
    assignin('base', 'qdot0',        sim_env.qdot0);
    assignin('base', 'Kp_5link',     sim_env.Kp_5link);
    assignin('base', 'Kd_5link',     sim_env.Kd_5link);
    assignin('base', 'lipm_data',    sim_env.lipm);
    assignin('base', 'Gi',           sim_env.Gi);
    assignin('base', 'Gx',           sim_env.Gx);
    assignin('base', 'Gp',           sim_env.Gp);
    assignin('base', 'Ts',           sim_env.Ts);
    assignin('base', 'zmp_ref_px',   sim_env.zmp_traj.px_ref);
    assignin('base', 'zmp_ref_py',   sim_env.zmp_traj.py_ref);
    assignin('base', 'zmp_time',     sim_env.zmp_traj.time);
    assignin('base', 'sim_env',      sim_env);

    fprintf('  [OK] Exported parameters & preview gains to Base Workspace.\n');
end
