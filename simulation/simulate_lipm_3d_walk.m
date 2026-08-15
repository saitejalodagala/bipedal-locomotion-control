function sim_3d = simulate_lipm_3d_walk(num_steps, step_len, step_width, step_period, push_disturbance)
% SIMULATE_LIPM_3D_WALK Simulates 3D biped walking locomotion using
% Linear Inverted Pendulum Model (LIPM), ZMP Preview Control, and 12-DOF Inverse Kinematics.
%
% Integrates:
%   - 3D Footstep planning & 5th-order swing foot trajectories
%   - Discrete ZMP preview tracking with Riccati solver
%   - Instantaneous Capture Point (CP / XCoM) calculation
%   - 12-DOF Full Body Inverse Kinematics (6 DOF per leg)
%   - Lateral & Sagittal disturbance push injection and recovery
%
% Inputs:
%   num_steps        - Number of footsteps to execute (default: 10)
%   step_len         - Forward step length [m] (default: 0.22)
%   step_width       - Lateral step separation [m] (default: 0.20)
%   step_period      - Step duration [s] (default: 0.80)
%   push_disturbance - Struct with disturbance parameters:
%                      .time: trigger time [s] (e.g. 3.0)
%                      .force: [Fx, Fy] in Newtons (e.g. [50, -30])
%                      .duration: impulse duration [s] (e.g. 0.1)

    if nargin < 1 || isempty(num_steps),        num_steps   = 10;   end
    if nargin < 2 || isempty(step_len),         step_len    = 0.22; end
    if nargin < 3 || isempty(step_width),       step_width  = 0.20; end
    if nargin < 4 || isempty(step_period),      step_period = 0.80; end
    if nargin < 5 || isempty(push_disturbance), push_disturbance = struct('time', -1, 'force', [0,0], 'duration', 0.1); end

    %% 1. Initialize Models & Engines
    zc = 0.70;   % Constant CoM height [m]
    Ts = 0.005;  % Control sampling period [s]
    g  = 9.81;

    lipm       = LIPM_3D(zc, Ts, g);
    kinematics = Biped3DKinematics();
    planner    = FootstepPlanner3D(num_steps, step_len, step_width, 0.05, step_period, 0.0);
    zmp_traj   = ZMPTrajectoryGenerator(planner, Ts, 0.15);
    controller = ZMPPreviewController(lipm, 320, 1.0, 1e-6);
    cp_ctrl    = CapturePointController(lipm, 0.20, 0.10);

    %% 2. Initialize State Trajectories
    N_samples = zmp_traj.N_samples;
    t_vec     = zmp_traj.time;

    % Initial state: CoM aligned with initial ZMP
    X_state = [zmp_traj.px_ref(1); 0; 0]; % [pos; vel; acc] in X
    Y_state = [zmp_traj.py_ref(1); 0; 0]; % [pos; vel; acc] in Y

    px_actual = zeros(1, N_samples);
    py_actual = zeros(1, N_samples);

    com_pos = zeros(3, N_samples);
    com_vel = zeros(3, N_samples);
    com_acc = zeros(3, N_samples);

    cp_pos  = zeros(2, N_samples);

    lfoot_pos = zeros(3, N_samples);
    rfoot_pos = zeros(3, N_samples);

    q_joints = zeros(12, N_samples); % 6 Left, 6 Right
    ik_success = true(1, N_samples);

    err_integral_x = 0.0;
    err_integral_y = 0.0;

    fprintf('--- Starting 3D LIPM Biped Walking Simulation (%d Steps, Duration: %.2f s) ---\n', ...
            num_steps, t_vec(end));

    %% 3. Simulation Loop
    footsteps = planner.footsteps;
    num_ft = length(footsteps);

    for k = 1:N_samples
        t = t_vec(k);

        % Measure current ZMP from state
        p_curr_x = lipm.calcZMP(X_state);
        p_curr_y = lipm.calcZMP(Y_state);

        px_actual(k) = p_curr_x;
        py_actual(k) = p_curr_y;

        % Store CoM & CP
        com_pos(:, k) = [X_state(1); Y_state(1); zc];
        com_vel(:, k) = [X_state(2); Y_state(2); 0];
        com_acc(:, k) = [X_state(3); Y_state(3); 0];
        cp_pos(:, k)  = [lipm.calcCP(X_state); lipm.calcCP(Y_state)];

        % Accumulate integral tracking error
        err_integral_x = err_integral_x + (p_curr_x - zmp_traj.px_ref(k));
        err_integral_y = err_integral_y + (p_curr_y - zmp_traj.py_ref(k));

        % Fetch future preview window
        [px_prev, py_prev] = zmp_traj.getPreview(k, controller.N_preview);

        % Compute Jerk Control Inputs (u_x, u_y)
        u_x = controller.computeInput(X_state, err_integral_x, px_prev);
        u_y = controller.computeInput(Y_state, err_integral_y, py_prev);

        % Apply Push Disturbance (if active)
        if t >= push_disturbance.time && t < (push_disturbance.time + push_disturbance.duration)
            robot_mass = 40.0; % kg
            acc_dist_x = push_disturbance.force(1) / robot_mass;
            acc_dist_y = push_disturbance.force(2) / robot_mass;
            X_state(3) = X_state(3) + acc_dist_x * Ts;
            Y_state(3) = Y_state(3) + acc_dist_y * Ts;
            if abs(t - push_disturbance.time) < 1e-4
                fprintf('  [!] Injected Push Disturbance at t = %.2f s: Fx = %.1f N, Fy = %.1f N\n', ...
                        t, push_disturbance.force(1), push_disturbance.force(2));
            end
        end

        % Propagate LIPM Discrete Dynamics
        X_state = lipm.A * X_state + lipm.B * u_x;
        Y_state = lipm.A * Y_state + lipm.B * u_y;

        % 4. Compute 3D Foot Positions (Kinematics)
        % Default: initial stance positions
        p_l = [footsteps(2).x; footsteps(2).y; footsteps(2).z];
        p_r = [footsteps(1).x; footsteps(1).y; footsteps(1).z];

        for s = 3:num_ft
            if t >= footsteps(s).t_start && t < footsteps(s).t_end
                t_rel  = t - footsteps(s).t_start;
                T_step = footsteps(s).t_end - footsteps(s).t_start;

                % Swing foot moves from previous location to target step
                p_start = [footsteps(s-2).x; footsteps(s-2).y; footsteps(s-2).z];
                p_end   = [footsteps(s).x;   footsteps(s).y;   footsteps(s).z];

                [p_sw, ~, ~] = planner.evalSwingFoot(p_start, p_end, t_rel, T_step);

                if strcmp(footsteps(s).foot, 'left')
                    p_l = p_sw;
                    p_r = [footsteps(s-1).x; footsteps(s-1).y; footsteps(s-1).z];
                else
                    p_r = p_sw;
                    p_l = [footsteps(s-1).x; footsteps(s-1).y; footsteps(s-1).z];
                end
                break;
            elseif t >= footsteps(end).t_end
                p_l = [footsteps(end-1).x; footsteps(end-1).y; footsteps(end-1).z];
                p_r = [footsteps(end).x;   footsteps(end).y;   footsteps(end).z];
            end
        end

        lfoot_pos(:, k) = p_l;
        rfoot_pos(:, k) = p_r;

        % 5. Solve Full Body 12-DOF Inverse Kinematics
        p_waist = com_pos(:, k);
        R_waist = eye(3);
        R_feet  = eye(3);

        [q_all, succ] = kinematics.solveFullIK(p_waist, R_waist, p_l, R_feet, p_r, R_feet);
        q_joints(:, k) = q_all;
        ik_success(k)  = succ;
    end

    %% 6. Compile Simulation Results
    sim_3d = struct();
    sim_3d.time        = t_vec;
    sim_3d.com_pos     = com_pos;
    sim_3d.com_vel     = com_vel;
    sim_3d.com_acc     = com_acc;
    sim_3d.px_ref      = zmp_traj.px_ref;
    sim_3d.py_ref      = zmp_traj.py_ref;
    sim_3d.px_actual   = px_actual;
    sim_3d.py_actual   = py_actual;
    sim_3d.cp_pos      = cp_pos;
    sim_3d.lfoot_pos   = lfoot_pos;
    sim_3d.rfoot_pos   = rfoot_pos;
    sim_3d.q_joints    = q_joints;
    sim_3d.ik_success  = ik_success;
    sim_3d.footsteps   = footsteps;
    sim_3d.params      = kinematics.params;
    sim_3d.lipm        = lipm;

    % Performance Metrics
    zmp_rmse_x = sqrt(mean((px_actual - zmp_traj.px_ref).^2));
    zmp_rmse_y = sqrt(mean((py_actual - zmp_traj.py_ref).^2));
    fprintf('=== 3D Walking Completed: ZMP Tracking RMSE -> X: %.4f m, Y: %.4f m ===\n', ...
            zmp_rmse_x, zmp_rmse_y);
end
