function sim_results = simulate_5link_gait(num_steps, q0, qdot0, controller_type, params)
% SIMULATE_5LINK_GAIT Simulates multi-step hybrid dynamic locomotion of a 5-link
% planar biped robot using event-driven numerical integration.
%
% Integrates:
%   - Continuous Single Support Phase (Lagrange dynamics + Controller)
%   - Discrete Heel-Strike Impact Event (Rigid collision + Coordinate relabeling)
%
% Inputs:
%   num_steps       - Number of consecutive walking steps to simulate (default: 6)
%   q0              - Initial joint angles 5x1 (default: periodic limit cycle start)
%   qdot0           - Initial joint velocities 5x1 (default: periodic limit cycle start)
%   controller_type - 'HZD_FeedbackLinearization' (default) or 'ComputedTorque'
%   params          - Robot physical parameter struct
%
% Outputs:
%   sim_results     - Struct containing continuous time trajectories, joint states,
%                     torques, ground positions, and step performance metrics.

    if nargin < 1 || isempty(num_steps),       num_steps       = 6; end
    if nargin < 4 || isempty(controller_type), controller_type = 'HZD_FeedbackLinearization'; end
    if nargin < 5 || isempty(params),          params          = Biped5LinkParams(); end

    % Default initial state close to periodic orbit
    if nargin < 2 || isempty(q0)
        q0 = [-0.15; 0.12; -0.07; 0.28; 0.32];
    end
    if nargin < 3 || isempty(qdot0)
        qdot0 = [0.85; 0.50; -0.05; -1.20; -1.50];
    end

    % Set up gait planning parameters
    gait = BezierGaitGenerator();

    % Simulation memory buffers
    all_time       = [];
    all_q          = [];
    all_qdot       = [];
    all_u          = [];
    all_stance_pos = [];
    all_com_pos    = [];
    all_sw_pos     = [];
    step_events    = [];

    current_q     = q0;
    current_qdot  = qdot0;
    current_time  = 0.0;
    stance_x_pos  = 0.0; % Stance foot horizontal ground anchor

    max_step_duration = 1.2; % Maximum timeout per step in seconds
    ode_options = odeset('RelTol', 1e-5, 'AbsTol', 1e-7, 'Events', @(t, x) impact_event_func(t, x, params));

    fprintf('--- Starting 5-Link Biped Simulation (%d Steps, Controller: %s) ---\n', num_steps, controller_type);

    for step = 1:num_steps
        t_span = [current_time, current_time + max_step_duration];
        x0 = [current_q; current_qdot];

        % Continuous Single Support Integration via ODE45
        [t_step, x_step, te, xe, ie] = ode45(@(t, x) biped_ssp_dynamics(t, x, gait, controller_type, params), ...
                                             t_span, x0, ode_options);

        % Extract step data
        n_pts = length(t_step);
        q_step    = x_step(:, 1:5);
        qdot_step = x_step(:, 6:10);
        u_step    = zeros(n_pts, 4);
        com_step  = zeros(n_pts, 2);
        sw_step   = zeros(n_pts, 2);

        for k = 1:n_pts
            [u_k, ~, ~, ~] = evaluate_control(q_step(k,:)', qdot_step(k,:)', t_step(k), gait, controller_type, params);
            u_step(k, :) = u_k';
            
            [~, ~, ~, ~, kin] = LagrangeBipedDynamics(q_step(k,:)', qdot_step(k,:)', params);
            com_step(k, :) = (kin.p_com + [stance_x_pos; 0])';
            sw_step(k, :)  = (kin.p_swing_foot + [stance_x_pos; 0])';
        end

        % Append to global trajectories
        all_time       = [all_time; t_step];
        all_q          = [all_q; q_step];
        all_qdot       = [all_qdot; qdot_step];
        all_u          = [all_u; u_step];
        all_stance_pos = [all_stance_pos; repmat([stance_x_pos, 0], n_pts, 1)];
        all_com_pos    = [all_com_pos; com_step];
        all_sw_pos     = [all_sw_pos; sw_step];

        % Handle Heel-Strike Impact Event
        q_minus    = q_step(end, :)';
        qdot_minus = qdot_step(end, :)';
        
        [q_plus, qdot_plus, delta_F, step_len] = ImpactDynamics(q_minus, qdot_minus, params);

        step_events = [step_events; struct('step', step, 'time', t_step(end), ...
                                           'step_length', step_len, 'impact_impulse', delta_F, ...
                                           'q_minus', q_minus, 'q_plus', q_plus)];

        fprintf('  Step %d finished at t = %.3f s | Step length: %.3f m | Impact impulse Fy: %.1f N*s\n', ...
                step, t_step(end), step_len, delta_F(2));

        % Prepare for next step
        stance_x_pos = stance_x_pos + step_len;
        current_time = t_step(end);
        current_q    = q_plus;
        current_qdot = qdot_plus;
    end

    % Package results
    sim_results = struct();
    sim_results.time        = all_time;
    sim_results.q           = all_q;
    sim_results.qdot        = all_qdot;
    sim_results.u           = all_u;
    sim_results.stance_pos  = all_stance_pos;
    sim_results.com_pos     = all_com_pos;
    sim_results.swing_pos   = all_sw_pos;
    sim_results.step_events = step_events;
    sim_results.params      = params;
    sim_results.controller  = controller_type;

    % Performance Summary
    total_dist = stance_x_pos;
    total_duration = all_time(end);
    sim_results.avg_velocity = total_dist / total_duration;
    fprintf('=== Locomotion Summary: Total Distance = %.2f m | Avg Velocity = %.2f m/s ===\n', ...
            total_dist, sim_results.avg_velocity);
end

%% ========================================================================
%  CONTINUOUS SINGLE-SUPPORT PHASE STATE DERIVATIVE FUNCTION
% ========================================================================
function xdot = biped_ssp_dynamics(t, x, gait, controller_type, params)
    q    = x(1:5);
    qdot = x(6:10);

    % Evaluate control torques
    [u, ~, ~, ~] = evaluate_control(q, qdot, t, gait, controller_type, params);

    % Evaluate non-linear dynamics: M(q)*qddot + C*qdot + G = B*u
    [M, C_qdot, G, B] = LagrangeBipedDynamics(q, qdot, params);

    % Solve for accelerations: qddot = M \ (B*u - C*qdot - G)
    qddot = M \ (B * u - C_qdot - G);

    xdot = [qdot; qddot];
end

%% ========================================================================
%  CONTROL DISPATCHER
% ========================================================================
function [u, y, ydot, extra] = evaluate_control(q, qdot, t, gait, controller_type, params)
    switch controller_type
        case 'HZD_FeedbackLinearization'
            % Hybrid Zero Dynamics Output Linearization
            theta = gait.c_theta * q;
            [hd, dhd_dth, d2hd_dth2, ~] = gait.evaluate(theta);
            
            [u, y, ydot, A_mat] = FeedbackLinearization(q, qdot, gait.H0, hd, dhd_dth, d2hd_dth2, ...
                                                        gait.c_theta, params);
            extra = A_mat;

        case 'ComputedTorque'
            % Computed Torque Control targeting nominal Bézier trajectory
            theta = gait.c_theta * q;
            [hd, dhd_dth, d2hd_dth2, ~] = gait.evaluate(theta);
            
            % Map relative desired coordinates to full 5D coordinates
            qd = [q(1); q(1) + hd(1); hd(2); hd(2) + hd(3); hd(2) + hd(3) + hd(4)];
            qdot_d  = zeros(5, 1);
            qddot_d = zeros(5, 1);

            [u, ~, e, edot] = ComputedTorqueController(q, qdot, qd, qdot_d, qddot_d, params);
            y = e;
            ydot = edot;
            extra = [];

        otherwise
            error('Unknown controller type: %s', controller_type);
    end
end

%% ========================================================================
%  IMPACT EVENT DETECTION FUNCTION FOR ODE45
% ========================================================================
function [value, isterminal, direction] = impact_event_func(t, x, params)
    q    = x(1:5);
    qdot = x(6:10);

    [~, ~, ~, ~, kin] = LagrangeBipedDynamics(q, qdot, params);
    
    y_sw     = kin.p_swing_foot(2); % Vertical height of swing foot
    y_sw_dot = kin.v_swing_foot(2); % Vertical velocity of swing foot
    x_sw     = kin.p_swing_foot(1); % Horizontal position

    % The swing foot touches ground (y_sw = 0) with downward velocity (y_sw_dot < 0)
    % after passing ahead of the stance foot (x_sw > 0.05 m)
    value = y_sw;
    
    if x_sw > 0.05 && y_sw_dot < 0
        isterminal = 1; % Stop integration
    else
        isterminal = 0; % Keep integrating
    end
    direction = -1; % Trigger on decreasing zero-crossing
end
