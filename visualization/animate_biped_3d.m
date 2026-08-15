function animate_biped_3d(sim_3d, playback_speed, save_gif_path)
% ANIMATE_BIPED_3D Interactive 3D biped locomotion animation rendering
% humanoid kinematics, CoM trajectories, ZMP, and Capture Point.
%
% Renders:
%   - 3D Multilink Humanoid Body (Pelvis, Torso, Left/Right leg chains, Feet)
%   - Footprint support polygons on the ground
%   - 3D Center of Mass (CoM) trajectory (Green)
%   - Reference Zero Moment Point (ZMP) track (Black dashed)
%   - Actual Dynamic ZMP marker (Red)
%   - Instantaneous Capture Point (CP / XCoM) marker (Magenta)
%
% Inputs:
%   sim_3d         - Output struct from simulate_lipm_3d_walk()
%   playback_speed - Playback speed multiplier (default: 1.0)
%   save_gif_path  - Optional path to export GIF

    if nargin < 2 || isempty(playback_speed), playback_speed = 1.0; end
    if nargin < 3, save_gif_path = ''; end

    t_vec     = sim_3d.time;
    com_pos   = sim_3d.com_pos;
    px_ref    = sim_3d.px_ref;
    py_ref    = sim_3d.py_ref;
    px_act    = sim_3d.px_actual;
    py_act    = sim_3d.py_actual;
    cp_pos    = sim_3d.cp_pos;
    q_joints  = sim_3d.q_joints;
    footsteps = sim_3d.footsteps;
    params    = sim_3d.params;

    kinematics = Biped3DKinematics(params);

    N_frames = length(t_vec);
    target_dt = 0.033;
    dt_avg = mean(diff(t_vec));
    step_skip = max(1, round(target_dt / dt_avg));
    frame_indices = 1:step_skip:N_frames;

    % Create 3D Figure
    fig = figure('Name', '3D Humanoid Biped Locomotion', 'Color', [0.95, 0.95, 0.97], ...
                 'Position', [150, 100, 1100, 680]);
    ax = axes('Parent', fig);
    hold(ax, 'on');
    grid(ax, 'on');
    axis(ax, 'equal');
    view(ax, 45, 25); % 3D Perspective angle

    xlabel(ax, 'X - Forward [m]', 'FontSize', 11, 'FontWeight', 'bold');
    ylabel(ax, 'Y - Lateral [m]', 'FontSize', 11, 'FontWeight', 'bold');
    zlabel(ax, 'Z - Height [m]',  'FontSize', 11, 'FontWeight', 'bold');
    title(ax, '3D Biped Locomotion (LIPM & ZMP Preview Control)', ...
          'FontSize', 13, 'FontWeight', 'bold', 'Color', [0.1, 0.15, 0.35]);

    zlim(ax, [-0.05, 1.25]);

    % Draw Ground Footsteps (Support Polygons)
    foot_L = params.foot_L;
    foot_W = params.foot_W;
    
    for s = 1:length(footsteps)
        fx = footsteps(s).x;
        fy = footsteps(s).y;
        
        % Foot rectangle coordinates
        x_poly = [fx - foot_L/2, fx + foot_L/2, fx + foot_L/2, fx - foot_L/2];
        y_poly = [fy - foot_W/2, fy - foot_W/2, fy + foot_W/2, fy + foot_W/2];
        
        if strcmp(footsteps(s).foot, 'left')
            patch(ax, x_poly, y_poly, zeros(1,4), [0.8, 0.85, 1.0], ...
                  'EdgeColor', [0.2, 0.4, 0.9], 'LineWidth', 1.2, 'FaceAlpha', 0.6);
        else
            patch(ax, x_poly, y_poly, zeros(1,4), [1.0, 0.85, 0.85], ...
                  'EdgeColor', [0.9, 0.3, 0.3], 'LineWidth', 1.2, 'FaceAlpha', 0.6);
        end
    end

    % Reference ZMP ground line
    plot3(ax, px_ref, py_ref, zeros(size(px_ref)), 'k--', 'LineWidth', 1.8, 'DisplayName', 'ZMP Reference');

    % Dynamic Trails
    h_com_trail = plot3(ax, nan, nan, nan, 'g--', 'LineWidth', 1.5, 'DisplayName', 'CoM Path');
    h_zmp_trail = plot3(ax, nan, nan, nan, 'r-',  'LineWidth', 1.5, 'DisplayName', 'Actual ZMP');

    % Markers
    h_zmp_now = plot3(ax, nan, nan, nan, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r', 'DisplayName', 'ZMP Instant');
    h_cp_now  = plot3(ax, nan, nan, nan, 'md', 'MarkerSize', 8, 'MarkerFaceColor', 'm', 'DisplayName', 'Capture Point');
    h_com_now = plot3(ax, nan, nan, nan, 'gp', 'MarkerSize', 10, 'MarkerFaceColor', [0.1, 0.8, 0.1], 'DisplayName', 'CoM');

    % 3D Skeleton Graphic Objects
    h_torso = plot3(ax, nan, nan, nan, 'k-o', 'LineWidth', 5.0, 'MarkerSize', 6, 'MarkerFaceColor', 'k');
    h_pelvis= plot3(ax, nan, nan, nan, 'k-',   'LineWidth', 4.0);
    h_lleg  = plot3(ax, nan, nan, nan, 'b-o', 'LineWidth', 3.5, 'MarkerSize', 5, 'MarkerFaceColor', 'b', 'DisplayName', 'Left Leg');
    h_rleg  = plot3(ax, nan, nan, nan, 'r-o', 'LineWidth', 3.5, 'MarkerSize', 5, 'MarkerFaceColor', 'r', 'DisplayName', 'Right Leg');
    h_head  = plot3(ax, nan, nan, nan, 'ko',  'MarkerSize', 12, 'MarkerFaceColor', [0.9, 0.75, 0.6]);

    % HUD
    hud_text = text(ax, 0.03, 0.90, '', 'Units', 'normalized', 'FontSize', 11, ...
                    'FontName', 'Courier', 'BackgroundColor', [1, 1, 1, 0.85], ...
                    'EdgeColor', [0.8, 0.8, 0.8]);

    legend(ax, [h_lleg, h_rleg, h_com_now, h_zmp_now, h_cp_now], 'Location', 'northeast', 'FontSize', 9);

    %% Animation Loop
    first_frame = true;

    for idx = frame_indices
        if ~ishandle(fig), break; end

        t_now = t_vec(idx);
        p_w = com_pos(:, idx);
        q_l = q_joints(1:6, idx);
        q_r = q_joints(7:12, idx);

        % Evaluate Forward Kinematics
        fk = kinematics.forwardKinematics(p_w, eye(3), q_l, q_r);

        % Update Links
        set(h_pelvis, 'XData', [fk.l_hip(1), fk.r_hip(1)], ...
                      'YData', [fk.l_hip(2), fk.r_hip(2)], ...
                      'ZData', [fk.l_hip(3), fk.r_hip(3)]);

        set(h_torso,  'XData', [p_w(1), fk.head(1)], ...
                      'YData', [p_w(2), fk.head(2)], ...
                      'ZData', [p_w(3), fk.head(3)]);

        set(h_head,   'XData', fk.head(1), 'YData', fk.head(2), 'ZData', fk.head(3));

        set(h_lleg,   'XData', [fk.l_hip(1), fk.l_knee(1), fk.l_ankle(1), fk.l_foot(1)], ...
                      'YData', [fk.l_hip(2), fk.l_knee(2), fk.l_ankle(2), fk.l_foot(2)], ...
                      'ZData', [fk.l_hip(3), fk.l_knee(3), fk.l_ankle(3), fk.l_foot(3)]);

        set(h_rleg,   'XData', [fk.r_hip(1), fk.r_knee(1), fk.r_ankle(1), fk.r_foot(1)], ...
                      'YData', [fk.r_hip(2), fk.r_knee(2), fk.r_ankle(2), fk.r_foot(2)], ...
                      'ZData', [fk.r_hip(3), fk.r_knee(3), fk.r_ankle(3), fk.r_foot(3)]);

        % Update Markers
        set(h_com_now, 'XData', p_w(1), 'YData', p_w(2), 'ZData', p_w(3));
        set(h_zmp_now, 'XData', px_act(idx), 'YData', py_act(idx), 'ZData', 0);
        set(h_cp_now,  'XData', cp_pos(1, idx), 'YData', cp_pos(2, idx), 'ZData', 0);

        % Update Trails
        set(h_com_trail, 'XData', com_pos(1, 1:idx), 'YData', com_pos(2, 1:idx), 'ZData', com_pos(3, 1:idx));
        set(h_zmp_trail, 'XData', px_act(1:idx),      'YData', py_act(1:idx),      'ZData', zeros(1, idx));

        % Pan Camera smoothly along X axis
        xlim(ax, [p_w(1) - 0.6, p_w(1) + 1.2]);
        ylim(ax, [-0.5, 0.5]);

        % Update HUD
        zmp_err = sqrt((px_act(idx) - px_ref(idx))^2 + (py_act(idx) - py_ref(idx))^2);
        hud_str = sprintf('Time: %5.2f s\nCoM X: %4.2f m | CoM Y: %4.2f m\nZMP Error: %.3f m', ...
                          t_now, p_w(1), p_w(2), zmp_err);
        set(hud_text, 'String', hud_str);

        drawnow;

        % Capture GIF frame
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
end
