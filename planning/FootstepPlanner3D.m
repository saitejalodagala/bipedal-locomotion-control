function planner = FootstepPlanner3D(num_steps, step_length, step_width, step_height, step_period, yaw_per_step)
% FOOTSTEPPLANNER3D 3D Footstep sequence planner and swing foot trajectory
% generator for humanoid biped robots.
%
% Generates:
%   1. Discrete footstep sequence (x, y, z, yaw) for left and right feet.
%   2. C2-continuous 5th-order polynomial 3D swing foot trajectories.
%
% Inputs:
%   num_steps     - Total number of footsteps to plan (default: 12)
%   step_length   - Forward distance per step [m] (default: 0.20)
%   step_width    - Lateral spacing between feet [m] (default: 0.20)
%   step_height   - Maximum foot clearance above ground [m] (default: 0.05)
%   step_period   - Duration of each single-support step [s] (default: 0.80)
%   yaw_per_step  - Heading angle change per step [rad] (default: 0.0)

    if nargin < 1 || isempty(num_steps),    num_steps    = 12;   end
    if nargin < 2 || isempty(step_length),  step_length  = 0.20; end
    if nargin < 3 || isempty(step_width),   step_width   = 0.20; end
    if nargin < 4 || isempty(step_height),  step_height  = 0.05; end
    if nargin < 5 || isempty(step_period),  step_period  = 0.80; end
    if nargin < 6 || isempty(yaw_per_step), yaw_per_step = 0.00; end

    planner = struct();
    planner.num_steps    = num_steps;
    planner.step_length  = step_length;
    planner.step_width   = step_width;
    planner.step_height  = step_height;
    planner.step_period  = step_period;
    planner.yaw_per_step = yaw_per_step;

    %% 1. Generate Footstep Sequence
    footsteps = repmat(struct('foot', '', 'x', 0, 'y', 0, 'z', 0, 'yaw', 0, 't_start', 0, 't_end', 0), num_steps + 2, 1);

    % Initial stationary stance feet (both on ground)
    footsteps(1).foot = 'right';
    footsteps(1).x = 0.0;
    footsteps(1).y = -step_width / 2;
    footsteps(1).z = 0.0;
    footsteps(1).yaw = 0.0;
    footsteps(1).t_start = 0.0;
    footsteps(1).t_end = step_period;

    footsteps(2).foot = 'left';
    footsteps(2).x = 0.0;
    footsteps(2).y = step_width / 2;
    footsteps(2).z = 0.0;
    footsteps(2).yaw = 0.0;
    footsteps(2).t_start = 0.0;
    footsteps(2).t_end = step_period;

    curr_x = 0.0;
    curr_y = 0.0;
    curr_yaw = 0.0;
    current_time = step_period;

    % Alternating footsteps
    current_foot = 'left'; % First moving foot is left
    for k = 3:(num_steps + 2)
        curr_yaw = curr_yaw + yaw_per_step;
        
        % Advance forward in heading direction
        if k == 3
            curr_x = curr_x + (step_length / 2) * cos(curr_yaw);
            curr_y = curr_y + (step_length / 2) * sin(curr_yaw);
        elseif k == (num_steps + 2)
            % Final closing step
            curr_x = curr_x;
        else
            curr_x = curr_x + step_length * cos(curr_yaw);
            curr_y = curr_y + step_length * sin(curr_yaw);
        end

        footsteps(k).foot = current_foot;
        footsteps(k).yaw  = curr_yaw;
        footsteps(k).z    = 0.0;
        footsteps(k).t_start = current_time;
        footsteps(k).t_end   = current_time + step_period;

        % Lateral offset based on left/right foot
        if strcmp(current_foot, 'left')
            footsteps(k).x = curr_x - (step_width / 2) * sin(curr_yaw);
            footsteps(k).y = curr_y + (step_width / 2) * cos(curr_yaw);
            current_foot = 'right';
        else
            footsteps(k).x = curr_x + (step_width / 2) * sin(curr_yaw);
            footsteps(k).y = curr_y - (step_width / 2) * cos(curr_yaw);
            current_foot = 'left';
        end

        current_time = current_time + step_period;
    end

    planner.footsteps = footsteps;
    planner.total_time = current_time;

    %% 2. Swing Foot Continuous Trajectory Evaluation Method
    planner.evalSwingFoot = @(p_start, p_end, t_rel, T_step) ...
        evalSwingTrajectory_internal(p_start, p_end, t_rel, T_step, step_height);
end

%% ========================================================================
%  INTERNAL 5TH-ORDER POLYNOMIAL TRAJECTORY GENERATOR
% ========================================================================
function [p_sw, v_sw, a_sw] = evalSwingTrajectory_internal(p_start, p_end, t_rel, T_step, h_max)
    tau = max(min(t_rel / T_step, 1.0), 0.0);

    % Quintic polynomial blending s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5
    s     = 10*tau^3 - 15*tau^4 + 6*tau^5;
    s_dot = (30*tau^2 - 60*tau^3 + 30*tau^4) / T_step;
    s_ddot= (60*tau - 180*tau^2 + 120*tau^3) / (T_step^2);

    % Planar motion (X, Y)
    p_xy = p_start(1:2) + (p_end(1:2) - p_start(1:2)) * s;
    v_xy = (p_end(1:2) - p_start(1:2)) * s_dot;
    a_xy = (p_end(1:2) - p_start(1:2)) * s_ddot;

    % Vertical clearance motion (Z)
    % Parabolic/Cycloid profile peaking at tau = 0.5
    % sz(tau) = 64 * (tau^3 - 2*tau^4 + tau^5) / (max height scaling)
    sz     = 16 * (tau^2 - 2*tau^3 + tau^4);
    sz_dot = 16 * (2*tau - 6*tau^2 + 4*tau^3) / T_step;
    sz_ddot= 16 * (2 - 12*tau + 12*tau^2) / (T_step^2);

    p_z = p_start(3) + (p_end(3) - p_start(3))*s + h_max * sz;
    v_z = (p_end(3) - p_start(3))*s_dot + h_max * sz_dot;
    a_z = (p_end(3) - p_start(3))*s_ddot + h_max * sz_ddot;

    p_sw = [p_xy; p_z];
    v_sw = [v_xy; v_z];
    a_sw = [a_xy; a_z];
end
