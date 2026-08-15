function cp_ctrl = CapturePointController(lipm, foot_L, foot_W)
% CAPTUREPOINTCONTROLLER Push recovery and dynamic footstep adaptation using
% the Instantaneous Capture Point (CP) / Extrapolated Center of Mass (XCoM).
%
% Theoretical Foundation (Pratt et al., 2006; Koolen et al., 2012):
%   The Capture Point is the point on the ground where the robot must step
%   to bring its Center of Mass to a complete stop:
%     CP = [x_com; y_com] + [x_vel; y_vel] / omega0
%   where omega0 = sqrt(g / zc) is the natural inverted pendulum frequency.
%
% Recovery Strategies:
%   1. Ankle Strategy: Shift ZMP within the current stance foot support polygon.
%   2. Stepping Strategy: Retarget swing foot landing position to encapsulate CP.

    if nargin < 2 || isempty(foot_L), foot_L = 0.20; end
    if nargin < 3 || isempty(foot_W), foot_W = 0.10; end

    cp_ctrl = struct();
    cp_ctrl.lipm = lipm;
    cp_ctrl.omega0 = lipm.omega0;
    cp_ctrl.foot_L = foot_L;
    cp_ctrl.foot_W = foot_W;

    %% Function Handles
    % Compute instantaneous 2D Capture Point
    cp_ctrl.computeCP = @(p_com, v_com) p_com(1:2) + v_com(1:2) / cp_ctrl.omega0;

    % Evaluate if CP is inside current support polygon
    cp_ctrl.isStableInStance = @(cp, p_stance) ...
        (abs(cp(1) - p_stance(1)) <= foot_L/2) && (abs(cp(2) - p_stance(2)) <= foot_W/2);

    % Compute modified next footstep location for push recovery
    cp_ctrl.adaptNextFootstep = @(nominal_step, cp_actual, cp_nominal, gain) ...
        adaptFootstep_internal(nominal_step, cp_actual, cp_nominal, gain, foot_L, foot_W);
end

function adapted_step = adaptFootstep_internal(nominal_step, cp_actual, cp_nominal, gain, foot_L, foot_W)
    if nargin < 4 || isempty(gain), gain = 1.0; end

    % Capture Point error
    delta_cp = cp_actual - cp_nominal;

    % Stepping adjustment proportional to capture point deviation
    delta_step = gain * delta_cp;

    % Limit step adjustment to maximum kinematic reach
    max_step_reach = 0.35; % meters
    if norm(delta_step) > max_step_reach
        delta_step = delta_step * (max_step_reach / norm(delta_step));
    end

    adapted_step = nominal_step + [delta_step; 0];
end
