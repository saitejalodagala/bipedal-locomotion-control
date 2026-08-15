function animate_biped_2d(sim_results, playback_speed, save_gif_path)
% ANIMATE_BIPED_2D Interactive 2D stick-figure animation of the 5-link planar biped.
%
% Renders:
%   - Stance Leg (Blue), Torso & Head (Charcoal), Swing Leg (Crimson)
%   - Footprints on ground, CoM trajectory trail, Swing foot clearance arc
%   - Live telemetry HUD (time, step count, walking velocity)
%
% Inputs:
%   sim_results    - Output struct from simulate_5link_gait()
%   playback_speed - Playback speed multiplier (default: 1.0)
%   save_gif_path  - Optional file path to export animated GIF (e.g. 'biped_2d.gif')

    if nargin < 2 || isempty(playback_speed), playback_speed = 1.0; end
    if nargin < 3, save_gif_path = ''; end

    time_vec   = sim_results.time;
    q_mat      = sim_results.q;
    qdot_mat   = sim_results.qdot;
    stance_mat = sim_results.stance_pos;
    com_mat    = sim_results.com_pos;
    sw_mat     = sim_results.swing_pos;
    params     = sim_results.params;

    N_frames = length(time_vec);
    
    % Downsample for smooth 30-60 FPS playback
    dt_avg = mean(diff(time_vec));
    target_dt = 0.033; % ~30 FPS
    step_skip = max(1, round(target_dt / dt_avg));
    frame_indices = 1:step_skip:N_frames;

    % Create Figure
    fig = figure('Name', '5-Link Biped Locomotion (2D)', 'Color', [0.96, 0.96, 0.98], ...
                 'Position', [100, 100, 1000, 600]);
    ax = axes('Parent', fig);
    hold(ax, 'on');
    grid(ax, 'on');
    axis(ax, 'equal');

    % Set axis limits
    total_dist = max(stance_mat(:, 1)) + 0.6;
    xlim(ax, [-0.4, total_dist]);
    ylim(ax, [-0.1, params.total_height + 0.3]);
    xlabel(ax, 'Horizontal Position X [m]', 'FontSize', 11, 'FontWeight', 'bold');
    ylabel(ax, 'Vertical Height Y [m]', 'FontSize', 11, 'FontWeight', 'bold');
    title(ax, sprintf('5-Link Planar Biped Locomotion (%s)', sim_results.controller), ...
          'FontSize', 13, 'FontWeight', 'bold', 'Color', [0.1, 0.2, 0.4]);

    % Draw ground
    plot(ax, [-1, total_dist + 1], [0, 0], 'k-', 'LineWidth', 2.5);
    % Ground hatching
    for gx = -0.5:0.1:(total_dist + 0.5)
        plot(ax, [gx, gx - 0.05], [0, -0.04], 'Color', [0.6, 0.6, 0.6], 'LineWidth', 1.0);
    end

    % Static trails
    com_trail_line = plot(ax, nan, nan, 'g--', 'LineWidth', 1.5, 'DisplayName', 'CoM Trail');
    sw_trail_line  = plot(ax, nan, nan, 'm:',  'LineWidth', 1.5, 'DisplayName', 'Swing Foot Trail');

    % Biped Graphic Elements
    h_stance_leg = plot(ax, nan, nan, 'b-o', 'LineWidth', 3.5, 'MarkerSize', 6, ...
                        'MarkerFaceColor', 'b', 'DisplayName', 'Stance Leg');
    h_torso      = plot(ax, nan, nan, 'k-o', 'LineWidth', 4.5, 'MarkerSize', 8, ...
                        'MarkerFaceColor', [0.3, 0.3, 0.3], 'DisplayName', 'Torso');
    h_swing_leg  = plot(ax, nan, nan, 'r-o', 'LineWidth', 3.5, 'MarkerSize', 6, ...
                        'MarkerFaceColor', 'r', 'DisplayName', 'Swing Leg');
    
    % Head circle & CoM marker
    h_head = plot(ax, nan, nan, 'ko', 'MarkerSize', 14, 'MarkerFaceColor', [0.9, 0.75, 0.6], 'LineWidth', 1.5);
    h_com  = plot(ax, nan, nan, 'kp', 'MarkerSize', 11, 'MarkerFaceColor', [0.2, 0.8, 0.2]);

    % HUD Text Annotation
    hud_text = text(ax, 0.03, 0.92, '', 'Units', 'normalized', 'FontSize', 11, ...
                    'FontName', 'Courier', 'BackgroundColor', [1, 1, 1, 0.85], ...
                    'EdgeColor', [0.8, 0.8, 0.8]);

    legend(ax, [h_stance_leg, h_swing_leg, h_torso, com_trail_line, sw_trail_line], ...
           'Location', 'northeast', 'FontSize', 10);

    %% Animation Loop
    first_frame = true;

    for idx = frame_indices
        if ~ishandle(fig), break; end

        t_now = time_vec(idx);
        q_now = q_mat(idx, :)';
        qdot_now = qdot_mat(idx, :)';
        p_stance = stance_mat(idx, :)';

        % Evaluate Kinematics relative to world stance foot
        [~, ~, ~, ~, kin] = LagrangeBipedDynamics(q_now, qdot_now, params);
        
        p_sk = kin.p_stance_knee + p_stance;
        p_h  = kin.p_hip + p_stance;
        p_th = kin.p_torso_head + p_stance;
        p_wk = kin.p_swing_knee + p_stance;
        p_sw = kin.p_swing_foot + p_stance;
        p_cm = kin.p_com + p_stance;

        % Update graphical links
        set(h_stance_leg, 'XData', [p_stance(1), p_sk(1), p_h(1)], ...
                          'YData', [p_stance(2), p_sk(2), p_h(2)]);
        set(h_torso,      'XData', [p_h(1), p_th(1)], ...
                          'YData', [p_h(2), p_th(2)]);
        set(h_swing_leg,  'XData', [p_h(1), p_wk(1), p_sw(1)], ...
                          'YData', [p_h(2), p_wk(2), p_sw(2)]);
        
        set(h_head, 'XData', p_th(1), 'YData', p_th(2));
        set(h_com,  'XData', p_cm(1), 'YData', p_cm(2));

        % Update trails
        set(com_trail_line, 'XData', com_mat(1:idx, 1), 'YData', com_mat(1:idx, 2));
        set(sw_trail_line,  'XData', sw_mat(1:idx, 1),  'YData', sw_mat(1:idx, 2));

        % Update HUD
        step_num = sum([sim_results.step_events.time] <= t_now) + 1;
        hud_str = sprintf('Time: %5.2f s | Step: %d\nX-Pos: %4.2f m | Vel: %4.2f m/s', ...
                          t_now, step_num, p_cm(1), sim_results.avg_velocity);
        set(hud_text, 'String', hud_str);

        drawnow;

        % Capture frame for GIF export
        if ~isempty(save_gif_path)
            frame = getframe(fig);
            im = frame2im(frame);
            [imind, cm] = rgb2ind(im, 256);
            if first_frame
                imwrite(imind, cm, save_gif_path, 'gif', 'Loopcount', inf, 'DelayTime', target_dt/playback_speed);
                first_frame = false;
            else
                imwrite(imind, cm, save_gif_path, 'gif', 'WriteMode', 'append', 'DelayTime', target_dt/playback_speed);
            end
        end

        pause(target_dt / playback_speed);
    end

    if ~isempty(save_gif_path)
        fprintf('Saved 2D biped animation to: %s\n', save_gif_path);
    end
end
