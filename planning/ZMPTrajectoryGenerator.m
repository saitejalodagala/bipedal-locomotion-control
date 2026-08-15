function zmp_traj = ZMPTrajectoryGenerator(footstep_planner, Ts, dsp_ratio)
% ZMPTRAJECTORYGENERATOR Generates continuous reference Zero Moment Point (ZMP)
% trajectories from a 3D footstep sequence for preview control.
%
% Inputs:
%   footstep_planner - Struct from FootstepPlanner3D()
%   Ts               - Sampling time [s] (default: 0.005)
%   dsp_ratio        - Double Support Phase fraction of step period (default: 0.15)
%
% Outputs:
%   zmp_traj - Struct containing time vector, px_ref, py_ref, and preview access functions.

    if nargin < 2 || isempty(Ts),        Ts = 0.005; end
    if nargin < 3 || isempty(dsp_ratio), dsp_ratio = 0.15; end

    footsteps  = footstep_planner.footsteps;
    total_time = footstep_planner.total_time;
    t_vec      = 0:Ts:total_time;
    N_samples  = length(t_vec);

    px_ref = zeros(1, N_samples);
    py_ref = zeros(1, N_samples);
    support_foot_id = cell(1, N_samples);

    num_steps = length(footsteps);

    for k = 1:N_samples
        t = t_vec(k);

        % Find which foot is currently in stance
        if t <= footsteps(1).t_end
            % Initial double support stance: ZMP between both feet
            px_ref(k) = (footsteps(1).x + footsteps(2).x) / 2;
            py_ref(k) = (footsteps(1).y + footsteps(2).y) / 2;
            support_foot_id{k} = 'double_support';
        else
            % Identify active single support stance foot
            found = false;
            for s = 3:num_steps
                if t >= footsteps(s).t_start && t < footsteps(s).t_end
                    % The opposite foot is the stance foot!
                    % If moving foot is 'left', stance foot is 'right' (footsteps(s-1))
                    stance_idx = s - 1;
                    
                    t_in_step = t - footsteps(s).t_start;
                    T_step = footsteps(s).t_end - footsteps(s).t_start;
                    T_dsp  = dsp_ratio * T_step;

                    if t_in_step < T_dsp && s > 3
                        % Double support smooth transition from previous stance to current stance
                        prev_stance = s - 2;
                        tau = t_in_step / T_dsp;
                        blend = 3*tau^2 - 2*tau^3;
                        px_ref(k) = footsteps(prev_stance).x + blend * (footsteps(stance_idx).x - footsteps(prev_stance).x);
                        py_ref(k) = footsteps(prev_stance).y + blend * (footsteps(stance_idx).y - footsteps(prev_stance).y);
                        support_foot_id{k} = 'double_transition';
                    else
                        % Single support: ZMP firmly at center of stance foot
                        px_ref(k) = footsteps(stance_idx).x;
                        py_ref(k) = footsteps(stance_idx).y;
                        support_foot_id{k} = footsteps(stance_idx).foot;
                    end
                    found = true;
                    break;
                end
            end
            
            if ~found || t >= footsteps(end).t_end
                % Final stop stance: ZMP between feet
                px_ref(k) = (footsteps(end-1).x + footsteps(end).x) / 2;
                py_ref(k) = (footsteps(end-1).y + footsteps(end).y) / 2;
                support_foot_id{k} = 'double_support';
            end
        end
    end

    zmp_traj = struct();
    zmp_traj.time = t_vec;
    zmp_traj.px_ref = px_ref;
    zmp_traj.py_ref = py_ref;
    zmp_traj.support_foot_id = support_foot_id;
    zmp_traj.Ts = Ts;
    zmp_traj.N_samples = N_samples;

    % Method to retrieve preview window [p_ref(k+1) ... p_ref(k+N)]
    zmp_traj.getPreview = @(k_idx, N_preview) getPreview_internal(zmp_traj, k_idx, N_preview);
end

function [px_preview, py_preview] = getPreview_internal(zmp_traj, k_idx, N_preview)
    N_total = zmp_traj.N_samples;
    indices = (k_idx + 1):(k_idx + N_preview);
    
    % Pad with final ZMP position if index exceeds total time
    valid_mask = indices <= N_total;
    
    px_preview = zeros(N_preview, 1);
    py_preview = zeros(N_preview, 1);

    px_preview(valid_mask)  = zmp_traj.px_ref(indices(valid_mask));
    px_preview(~valid_mask) = zmp_traj.px_ref(end);

    py_preview(valid_mask)  = zmp_traj.py_ref(indices(valid_mask));
    py_preview(~valid_mask) = zmp_traj.py_ref(end);
end
