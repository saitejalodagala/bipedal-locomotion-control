function plot_locomotion_metrics(data, mode)
% PLOT_LOCOMOTION_METRICS Generates publication-quality diagnostic and
% performance figures for 2D and 3D bipedal locomotion simulations.
%
% Inputs:
%   data - Struct from simulate_5link_gait() OR simulate_lipm_3d_walk()
%   mode - '2D' (default if 5-link data) or '3D' (default if LIPM data)

    if nargin < 2
        if isfield(data, 'q_joints')
            mode = '3D';
        else
            mode = '2D';
        end
    end

    switch upper(mode)
        case '2D'
            plot_2d_metrics_internal(data);
        case '3D'
            plot_3d_metrics_internal(data);
        otherwise
            error('Unknown mode: %s. Use ''2D'' or ''3D''.', mode);
    end
end

%% ========================================================================
%  2D 5-LINK BIPED METRICS
% ========================================================================
function plot_2d_metrics_internal(sim)
    time = sim.time;
    q    = sim.q;
    qdot = sim.qdot;
    u    = sim.u;
    
    % Figure 1: Joint States & Phase Portraits
    fig1 = figure('Name', '2D Biped Joint States & Phase Portraits', 'Color', 'w', ...
                  'Position', [100, 100, 1100, 700]);

    % Subplot 1: Joint Angles
    subplot(2, 2, 1);
    plot(time, q(:, 1), 'b-', 'LineWidth', 1.5, 'DisplayName', '\theta_1 (Stance Shank)');
    hold on; grid on;
    plot(time, q(:, 2), 'c-', 'LineWidth', 1.5, 'DisplayName', '\theta_2 (Stance Thigh)');
    plot(time, q(:, 3), 'k-', 'LineWidth', 2.0, 'DisplayName', '\theta_3 (Torso)');
    plot(time, q(:, 4), 'm-', 'LineWidth', 1.5, 'DisplayName', '\theta_4 (Swing Thigh)');
    plot(time, q(:, 5), 'r-', 'LineWidth', 1.5, 'DisplayName', '\theta_5 (Swing Shank)');
    xlabel('Time [s]', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('Angle [rad]', 'FontSize', 10, 'FontWeight', 'bold');
    title('Joint Angles vs Time', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 9);

    % Subplot 2: Joint Velocities
    subplot(2, 2, 2);
    plot(time, qdot(:, 1), 'b-', 'LineWidth', 1.5);
    hold on; grid on;
    plot(time, qdot(:, 2), 'c-', 'LineWidth', 1.5);
    plot(time, qdot(:, 3), 'k-', 'LineWidth', 2.0);
    plot(time, qdot(:, 4), 'm-', 'LineWidth', 1.5);
    plot(time, qdot(:, 5), 'r-', 'LineWidth', 1.5);
    xlabel('Time [s]', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('Velocity [rad/s]', 'FontSize', 10, 'FontWeight', 'bold');
    title('Joint Velocities vs Time', 'FontSize', 11, 'FontWeight', 'bold');

    % Subplot 3: Phase Portrait (Stance Leg)
    subplot(2, 2, 3);
    plot(q(:, 1), qdot(:, 1), 'b-', 'LineWidth', 1.8);
    hold on; grid on;
    plot(q(:, 2), qdot(:, 2), 'c--', 'LineWidth', 1.5);
    xlabel('\theta [rad]', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('d\theta/dt [rad/s]', 'FontSize', 10, 'FontWeight', 'bold');
    title('Phase Portrait: Stance Leg Orbit', 'FontSize', 11, 'FontWeight', 'bold');
    legend('\theta_1 (Shank)', '\theta_2 (Thigh)', 'Location', 'best', 'FontSize', 9);

    % Subplot 4: Phase Portrait (Swing Leg)
    subplot(2, 2, 4);
    plot(q(:, 4), qdot(:, 4), 'm-', 'LineWidth', 1.8);
    hold on; grid on;
    plot(q(:, 5), qdot(:, 5), 'r--', 'LineWidth', 1.5);
    xlabel('\theta [rad]', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('d\theta/dt [rad/s]', 'FontSize', 10, 'FontWeight', 'bold');
    title('Phase Portrait: Swing Leg Orbit', 'FontSize', 11, 'FontWeight', 'bold');
    legend('\theta_4 (Thigh)', '\theta_5 (Shank)', 'Location', 'best', 'FontSize', 9);

    % Figure 2: Control Torques & Ground Impact
    fig2 = figure('Name', '2D Biped Control Torques', 'Color', 'w', ...
                  'Position', [150, 150, 950, 500]);
    
    subplot(2, 1, 1);
    plot(time, u(:, 1), 'b-', 'LineWidth', 1.5, 'DisplayName', 'u_1 (Stance Knee)');
    hold on; grid on;
    plot(time, u(:, 2), 'c-', 'LineWidth', 1.5, 'DisplayName', 'u_2 (Stance Hip)');
    plot(time, u(:, 3), 'm-', 'LineWidth', 1.5, 'DisplayName', 'u_3 (Swing Hip)');
    plot(time, u(:, 4), 'r-', 'LineWidth', 1.5, 'DisplayName', 'u_4 (Swing Knee)');
    
    tau_max = sim.params.torque_max;
    plot(time, tau_max * ones(size(time)), 'k--', 'LineWidth', 1.2, 'DisplayName', '+\tau_{max}');
    plot(time, -tau_max * ones(size(time)), 'k--', 'LineWidth', 1.2, 'DisplayName', '-\tau_{max}');
    
    xlabel('Time [s]', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('Torque [N*m]', 'FontSize', 10, 'FontWeight', 'bold');
    title('Actuator Control Torques with Saturation Limits', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'eastoutside', 'FontSize', 9);
    ylim([-tau_max*1.2, tau_max*1.2]);

    subplot(2, 1, 2);
    com_x = sim.com_pos(:, 1);
    com_y = sim.com_pos(:, 2);
    plot(time, com_x, 'g-', 'LineWidth', 2.0, 'DisplayName', 'CoM X Position');
    hold on; grid on;
    plot(time, com_y, 'k-', 'LineWidth', 1.8, 'DisplayName', 'CoM Y Height');
    xlabel('Time [s]', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('Position [m]', 'FontSize', 10, 'FontWeight', 'bold');
    title('Center of Mass Trajectory vs Time', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 9);
end

%% ========================================================================
%  3D LIPM & ZMP PREVIEW METRICS
% ========================================================================
function plot_3d_metrics_internal(sim)
    time      = sim.time;
    com_pos   = sim.com_pos;
    com_vel   = sim.com_vel;
    px_ref    = sim.px_ref;
    py_ref    = sim.py_ref;
    px_act    = sim.px_actual;
    py_act    = sim.py_actual;
    cp_pos    = sim_3d_safe_cp(sim);
    footsteps = sim.footsteps;
    params    = sim.params;

    fig = figure('Name', '3D LIPM ZMP Preview Locomotion Diagnostics', 'Color', 'w', ...
                 'Position', [100, 80, 1150, 720]);

    % Subplot 1: Sagittal (X) Tracking
    subplot(2, 2, 1);
    plot(time, px_ref, 'k--', 'LineWidth', 1.8, 'DisplayName', 'ZMP Reference');
    hold on; grid on;
    plot(time, px_act, 'r-',  'LineWidth', 1.5, 'DisplayName', 'ZMP Actual');
    plot(time, com_pos(1, :), 'g-', 'LineWidth', 1.8, 'DisplayName', 'CoM Position');
    plot(time, cp_pos(1, :),  'm:', 'LineWidth', 1.5, 'DisplayName', 'Capture Point');
    xlabel('Time [s]', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('X Position [m]', 'FontSize', 10, 'FontWeight', 'bold');
    title('Sagittal (X) Tracking & Preview Performance', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'northwest', 'FontSize', 9);

    % Subplot 2: Coronal (Y) Lateral Oscillation
    subplot(2, 2, 2);
    plot(time, py_ref, 'k--', 'LineWidth', 1.8, 'DisplayName', 'ZMP Reference');
    hold on; grid on;
    plot(time, py_act, 'r-',  'LineWidth', 1.5, 'DisplayName', 'ZMP Actual');
    plot(time, com_pos(2, :), 'g-', 'LineWidth', 1.8, 'DisplayName', 'CoM Position');
    plot(time, cp_pos(2, :),  'm:', 'LineWidth', 1.5, 'DisplayName', 'Capture Point');
    xlabel('Time [s]', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('Y Position [m]', 'FontSize', 10, 'FontWeight', 'bold');
    title('Coronal (Y) Lateral Sway & Stability', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 9);

    % Subplot 3: 2D Ground Plane Footprint & Trajectory Map (X-Y)
    subplot(2, 2, 3);
    hold on; grid on;
    foot_L = params.foot_L;
    foot_W = params.foot_W;
    
    for s = 1:length(footsteps)
        fx = footsteps(s).x;
        fy = footsteps(s).y;
        x_poly = [fx - foot_L/2, fx + foot_L/2, fx + foot_L/2, fx - foot_L/2];
        y_poly = [fy - foot_W/2, fy - foot_W/2, fy + foot_W/2, fy + foot_W/2];
        if strcmp(footsteps(s).foot, 'left')
            patch(x_poly, y_poly, [0.8, 0.85, 1.0], 'EdgeColor', 'b', 'LineWidth', 1.2, 'FaceAlpha', 0.5);
        else
            patch(x_poly, y_poly, [1.0, 0.85, 0.85], 'EdgeColor', 'r', 'LineWidth', 1.2, 'FaceAlpha', 0.5);
        end
    end
    
    plot(px_ref, py_ref, 'k--', 'LineWidth', 1.8, 'DisplayName', 'ZMP Ref');
    plot(px_act, py_act, 'r-',  'LineWidth', 1.5, 'DisplayName', 'ZMP Act');
    plot(com_pos(1, :), com_pos(2, :), 'g-', 'LineWidth', 2.0, 'DisplayName', 'CoM Trail');
    plot(cp_pos(1, :),  cp_pos(2, :),  'm:', 'LineWidth', 1.5, 'DisplayName', 'Capture Point');
    axis equal;
    xlabel('X - Forward [m]', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('Y - Lateral [m]', 'FontSize', 10, 'FontWeight', 'bold');
    title('2D Ground Locomotion Footprint & ZMP Map', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 9);

    % Subplot 4: Tracking Errors & Velocity
    subplot(2, 2, 4);
    zmp_err_x = px_act - px_ref;
    zmp_err_y = py_act - py_ref;
    plot(time, zmp_err_x * 1000, 'r-', 'LineWidth', 1.5, 'DisplayName', 'ZMP X Error [mm]');
    hold on; grid on;
    plot(time, zmp_err_y * 1000, 'b-', 'LineWidth', 1.5, 'DisplayName', 'ZMP Y Error [mm]');
    plot(time, com_vel(1, :),    'g--', 'LineWidth', 1.5, 'DisplayName', 'Forward Vel [m/s]');
    xlabel('Time [s]', 'FontSize', 10, 'FontWeight', 'bold');
    ylabel('Error [mm] / Speed [m/s]', 'FontSize', 10, 'FontWeight', 'bold');
    title('ZMP Tracking Errors & Forward Speed', 'FontSize', 11, 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 9);
end

function cp = sim_3d_safe_cp(sim)
    if isfield(sim, 'cp_pos')
        cp = sim.cp_pos;
    else
        omega0 = sqrt(9.81 / 0.70);
        cp = sim.com_pos(1:2, :) + sim.com_vel(1:2, :) / omega0;
    end
end
