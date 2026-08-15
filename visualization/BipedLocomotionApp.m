function app = BipedLocomotionApp()
% BIPEDLOCOMOTIONAPP Interactive Graphical User Interface for Bipedal Motion
% Simulation, Control, Stability Analysis, and Real-Time Visualization.
%
% Features:
%   - Multi-mode selection (2D 5-Link Planar Biped & 3D LIPM ZMP Preview)
%   - Live parameter tuning (Step length, period, Kp/Kd gains, preview length)
%   - Push disturbance injection button with Capture Point recovery
%   - Real-time animated visualization with trails and telemetry HUD
%   - Poincaré map stability eigenvalue analyzer

    % Create Main Window
    fig = figure('Name', 'Biped Locomotion & Control Suite (MATLAB)', ...
                 'NumberTitle', 'off', ...
                 'Color', [0.94, 0.95, 0.97], ...
                 'Position', [100, 80, 1280, 740], ...
                 'MenuBar', 'none', ...
                 'ToolBar', 'figure');

    app = struct();
    app.fig = fig;
    app.last_sim_2d = [];
    app.last_sim_3d = [];
    app.is_simulating = false;

    %% 1. Left Control Panel
    ctrl_panel = uipanel('Parent', fig, 'Title', ' Control & Parameters ', ...
                         'FontSize', 11, 'FontWeight', 'bold', ...
                         'BackgroundColor', [0.98, 0.98, 1.0], ...
                         'Position', [0.015, 0.02, 0.28, 0.95]);

    y_pos = 0.92;

    % Mode Selector
    uicontrol('Parent', ctrl_panel, 'Style', 'text', 'String', 'Locomotion Model:', ...
              'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.035], ...
              'FontWeight', 'bold', 'HorizontalAlignment', 'left', 'BackgroundColor', [0.98, 0.98, 1.0]);
    y_pos = y_pos - 0.045;
    app.popup_mode = uicontrol('Parent', ctrl_panel, 'Style', 'popupmenu', ...
                               'String', {'2D 5-Link Planar Biped (HZD/Lagrange)', '3D LIPM (ZMP Preview & 12-DOF IK)'}, ...
                               'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.04], ...
                               'FontSize', 10);

    % Controller Selection
    y_pos = y_pos - 0.06;
    uicontrol('Parent', ctrl_panel, 'Style', 'text', 'String', 'Controller Architecture:', ...
              'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.035], ...
              'FontWeight', 'bold', 'HorizontalAlignment', 'left', 'BackgroundColor', [0.98, 0.98, 1.0]);
    y_pos = y_pos - 0.045;
    app.popup_ctrl = uicontrol('Parent', ctrl_panel, 'Style', 'popupmenu', ...
                               'String', {'HZD Feedback Linearization', 'Computed Torque Control', 'ZMP Preview Control (Kajita)'}, ...
                               'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.04], ...
                               'FontSize', 10);

    % Slider: Number of Steps
    y_pos = y_pos - 0.065;
    uicontrol('Parent', ctrl_panel, 'Style', 'text', 'String', 'Number of Steps:', ...
              'Units', 'normalized', 'Position', [0.05, y_pos, 0.60, 0.03], ...
              'HorizontalAlignment', 'left', 'BackgroundColor', [0.98, 0.98, 1.0]);
    app.lbl_steps = uicontrol('Parent', ctrl_panel, 'Style', 'text', 'String', '8', ...
                              'Units', 'normalized', 'Position', [0.70, y_pos, 0.25, 0.03], ...
                              'FontWeight', 'bold', 'BackgroundColor', [0.98, 0.98, 1.0]);
    y_pos = y_pos - 0.035;
    app.sld_steps = uicontrol('Parent', ctrl_panel, 'Style', 'slider', ...
                              'Min', 2, 'Max', 20, 'Value', 8, 'SliderStep', [1/18, 2/18], ...
                              'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.03]);

    % Slider: Step Length
    y_pos = y_pos - 0.06;
    uicontrol('Parent', ctrl_panel, 'Style', 'text', 'String', 'Step Length [m]:', ...
              'Units', 'normalized', 'Position', [0.05, y_pos, 0.60, 0.03], ...
              'HorizontalAlignment', 'left', 'BackgroundColor', [0.98, 0.98, 1.0]);
    app.lbl_steplen = uicontrol('Parent', ctrl_panel, 'Style', 'text', 'String', '0.22', ...
                                'Units', 'normalized', 'Position', [0.70, y_pos, 0.25, 0.03], ...
                                'FontWeight', 'bold', 'BackgroundColor', [0.98, 0.98, 1.0]);
    y_pos = y_pos - 0.035;
    app.sld_steplen = uicontrol('Parent', ctrl_panel, 'Style', 'slider', ...
                                'Min', 0.10, 'Max', 0.35, 'Value', 0.22, ...
                                'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.03]);

    % Slider: Control Gain Kp
    y_pos = y_pos - 0.06;
    uicontrol('Parent', ctrl_panel, 'Style', 'text', 'String', 'Proportional Gain Kp:', ...
              'Units', 'normalized', 'Position', [0.05, y_pos, 0.60, 0.03], ...
              'HorizontalAlignment', 'left', 'BackgroundColor', [0.98, 0.98, 1.0]);
    app.lbl_kp = uicontrol('Parent', ctrl_panel, 'Style', 'text', 'String', '400', ...
                           'Units', 'normalized', 'Position', [0.70, y_pos, 0.25, 0.03], ...
                           'FontWeight', 'bold', 'BackgroundColor', [0.98, 0.98, 1.0]);
    y_pos = y_pos - 0.035;
    app.sld_kp = uicontrol('Parent', ctrl_panel, 'Style', 'slider', ...
                           'Min', 100, 'Max', 1000, 'Value', 400, ...
                           'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.03]);

    % Slider: Push Disturbance Force
    y_pos = y_pos - 0.06;
    uicontrol('Parent', ctrl_panel, 'Style', 'text', 'String', 'Push Disturbance [N]:', ...
              'Units', 'normalized', 'Position', [0.05, y_pos, 0.60, 0.03], ...
              'HorizontalAlignment', 'left', 'BackgroundColor', [0.98, 0.98, 1.0]);
    app.lbl_push = uicontrol('Parent', ctrl_panel, 'Style', 'text', 'String', '0 N', ...
                             'Units', 'normalized', 'Position', [0.70, y_pos, 0.25, 0.03], ...
                             'FontWeight', 'bold', 'BackgroundColor', [0.98, 0.98, 1.0]);
    y_pos = y_pos - 0.035;
    app.sld_push = uicontrol('Parent', ctrl_panel, 'Style', 'slider', ...
                             'Min', 0, 'Max', 120, 'Value', 0, ...
                             'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.03]);

    % Slider callbacks for live label updates
    set(app.sld_steps,   'Callback', @(s,e) set(app.lbl_steps,   'String', sprintf('%d', round(get(s,'Value')))));
    set(app.sld_steplen, 'Callback', @(s,e) set(app.lbl_steplen, 'String', sprintf('%.2f', get(s,'Value'))));
    set(app.sld_kp,      'Callback', @(s,e) set(app.lbl_kp,      'String', sprintf('%.0f', get(s,'Value'))));
    set(app.sld_push,    'Callback', @(s,e) set(app.lbl_push,    'String', sprintf('%.0f N', get(s,'Value'))));

    % Action Buttons
    y_pos = y_pos - 0.07;
    app.btn_run = uicontrol('Parent', ctrl_panel, 'Style', 'pushbutton', ...
                            'String', ' Run Simulation', ...
                            'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.055], ...
                            'FontSize', 11, 'FontWeight', 'bold', ...
                            'BackgroundColor', [0.15, 0.60, 0.35], 'ForegroundColor', 'w', ...
                            'Callback', @(s,e) run_simulation_callback(app));

    y_pos = y_pos - 0.065;
    app.btn_poincare = uicontrol('Parent', ctrl_panel, 'Style', 'pushbutton', ...
                                'String', ' Poincaré Stability Test', ...
                                'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.05], ...
                                'FontSize', 10, 'FontWeight', 'bold', ...
                                'BackgroundColor', [0.2, 0.4, 0.7], 'ForegroundColor', 'w', ...
                                'Callback', @(s,e) run_poincare_callback(app));

    y_pos = y_pos - 0.06;
    app.btn_plots = uicontrol('Parent', ctrl_panel, 'Style', 'pushbutton', ...
                             'String', ' View Detailed Metric Plots', ...
                             'Units', 'normalized', 'Position', [0.05, y_pos, 0.90, 0.05], ...
                             'FontSize', 10, 'FontWeight', 'bold', ...
                             'BackgroundColor', [0.35, 0.35, 0.45], 'ForegroundColor', 'w', ...
                             'Callback', @(s,e) view_plots_callback(app));

    %% 2. Right Display Panel (Animation Canvas & Telemetry)
    app.display_panel = uipanel('Parent', fig, 'Title', ' Real-Time Locomotion Visualizer & Telemetry ', ...
                                'FontSize', 11, 'FontWeight', 'bold', ...
                                'BackgroundColor', 'w', ...
                                'Position', [0.31, 0.02, 0.675, 0.95]);

    % Main Animation Axes (Top)
    app.ax_anim = axes('Parent', app.display_panel, 'Units', 'normalized', ...
                       'Position', [0.08, 0.38, 0.88, 0.58]);
    grid(app.ax_anim, 'on');
    title(app.ax_anim, 'Ready. Select parameters and click "Run Simulation".', ...
          'FontSize', 12, 'FontWeight', 'bold', 'Color', [0.2, 0.3, 0.5]);

    % Secondary Plot Axes (Bottom Left: CoM/ZMP Tracking)
    app.ax_tracking = axes('Parent', app.display_panel, 'Units', 'normalized', ...
                           'Position', [0.08, 0.08, 0.40, 0.22]);
    grid(app.ax_tracking, 'on');
    xlabel(app.ax_tracking, 'Time [s]', 'FontSize', 9);
    ylabel(app.ax_tracking, 'Position [m]', 'FontSize', 9);
    title(app.ax_tracking, 'Trajectory Tracking', 'FontSize', 10, 'FontWeight', 'bold');

    % Secondary Plot Axes (Bottom Right: Phase Portrait / Joint Torques)
    app.ax_phase = axes('Parent', app.display_panel, 'Units', 'normalized', ...
                        'Position', [0.56, 0.08, 0.40, 0.22]);
    grid(app.ax_phase, 'on');
    xlabel(app.ax_phase, '\theta [rad]', 'FontSize', 9);
    ylabel(app.ax_phase, 'd\theta/dt [rad/s]', 'FontSize', 9);
    title(app.ax_phase, 'Phase Portrait / Torques', 'FontSize', 10, 'FontWeight', 'bold');
end

%% ========================================================================
%  SIMULATION TRIGGER CALLBACK
% ========================================================================
function run_simulation_callback(app)
    mode_val = get(app.popup_mode, 'Value');
    n_steps  = round(get(app.sld_steps, 'Value'));
    step_len = get(app.sld_steplen, 'Value');
    kp_val   = get(app.sld_kp, 'Value');
    push_val = get(app.sld_push, 'Value');

    cla(app.ax_anim);
    cla(app.ax_tracking);
    cla(app.ax_phase);

    if mode_val == 1
        % 2D 5-Link Biped Simulation
        ctrl_val = get(app.popup_ctrl, 'Value');
        if ctrl_val == 2
            ctrl_type = 'ComputedTorque';
        else
            ctrl_type = 'HZD_FeedbackLinearization';
        end

        params = Biped5LinkParams();
        params.Kp = kp_val;

        sim_res = simulate_5link_gait(n_steps, [], [], ctrl_type, params);
        app.last_sim_2d = sim_res;

        % Plot summary in bottom axes
        plot(app.ax_tracking, sim_res.time, sim_res.com_pos(:, 1), 'g-', 'LineWidth', 1.8);
        hold(app.ax_tracking, 'on'); grid(app.ax_tracking, 'on');
        plot(app.ax_tracking, sim_res.time, sim_res.com_pos(:, 2), 'k-', 'LineWidth', 1.5);
        title(app.ax_tracking, 'CoM Trajectory (X & Height)');
        legend(app.ax_tracking, 'CoM X', 'CoM Y', 'Location', 'best');

        plot(app.ax_phase, sim_res.q(:, 1), sim_res.qdot(:, 1), 'b-', 'LineWidth', 1.6);
        hold(app.ax_phase, 'on'); grid(app.ax_phase, 'on');
        plot(app.ax_phase, sim_res.q(:, 4), sim_res.qdot(:, 4), 'm-', 'LineWidth', 1.6);
        title(app.ax_phase, 'Phase Portrait (Orbits)');
        legend(app.ax_phase, 'Stance Shank', 'Swing Thigh', 'Location', 'best');

        % Launch animated preview
        animate_biped_2d(sim_res, 1.2);

    else
        % 3D LIPM ZMP Preview Simulation
        push_dist = struct('time', 2.5, 'force', [push_val, 0], 'duration', 0.1);
        sim_3d = simulate_lipm_3d_walk(n_steps, step_len, 0.20, 0.80, push_dist);
        app.last_sim_3d = sim_3d;

        plot(app.ax_tracking, sim_3d.time, sim_3d.px_ref, 'k--', 'LineWidth', 1.5);
        hold(app.ax_tracking, 'on'); grid(app.ax_tracking, 'on');
        plot(app.ax_tracking, sim_3d.time, sim_3d.px_actual, 'r-', 'LineWidth', 1.5);
        plot(app.ax_tracking, sim_3d.time, sim_3d.com_pos(1, :), 'g-', 'LineWidth', 1.8);
        title(app.ax_tracking, 'ZMP & CoM Sagittal Tracking');
        legend(app.ax_tracking, 'ZMP Ref', 'ZMP Act', 'CoM', 'Location', 'best');

        plot(app.ax_phase, sim_3d.px_actual, sim_3d.py_actual, 'r-', 'LineWidth', 1.5);
        hold(app.ax_phase, 'on'); grid(app.ax_phase, 'on');
        plot(app.ax_phase, sim_3d.com_pos(1, :), sim_3d.com_pos(2, :), 'g-', 'LineWidth', 1.8);
        axis(app.ax_phase, 'equal');
        title(app.ax_phase, 'Ground Plane Trajectory');
        legend(app.ax_phase, 'ZMP', 'CoM', 'Location', 'best');

        % Launch 3D animation
        animate_biped_3d(sim_3d, 1.2);
    end
end

function run_poincare_callback(app)
    params = Biped5LinkParams();
    res = poincare_stability_analysis([], params);
    
    msg = sprintf('Poincaré Stability Analysis:\n- Spectral Radius: %.4f\n- Asymptotically Stable: %s\n- Step length: %.3f m', ...
                  res.spectral_radius, mat2str(res.is_stable), res.step_length);
    msgbox(msg, 'Poincaré Stability Result');
end

function view_plots_callback(app)
    mode_val = get(app.popup_mode, 'Value');
    if mode_val == 1
        if ~isempty(app.last_sim_2d)
            plot_locomotion_metrics(app.last_sim_2d, '2D');
        else
            sim_res = simulate_5link_gait(6);
            plot_locomotion_metrics(sim_res, '2D');
        end
    else
        if ~isempty(app.last_sim_3d)
            plot_locomotion_metrics(app.last_sim_3d, '3D');
        else
            sim_3d = simulate_lipm_3d_walk(10);
            plot_locomotion_metrics(sim_3d, '3D');
        end
    end
end
