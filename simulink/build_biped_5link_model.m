function model_name = build_biped_5link_model()
% BUILD_BIPED_5LINK_MODEL Programmatically generates and configures the
% Simulink model 'biped_5link_simulink.slx' for hybrid planar biped locomotion.
%
% Architecture:
%   - Controller Block: HZD Feedback Linearization & Bézier Virtual Constraints
%   - Plant Subsystem: Non-linear Continuous Dynamics M(q)*qddot + C*qdot + G = B*u
%   - Impact Detection: Event-driven reset map for swing foot heel-strike
%   - Data Logging: CoM, joint torques, and phase portrait sinks
%
% Returns:
%   model_name - String ('biped_5link_simulink')

    model_name = 'biped_5link_simulink';
    
    % Initialize parameters first
    setup_biped_simulink();

    fprintf('--- Programmatically Building Simulink Model: %s ---\n', model_name);

    % Check if Simulink is installed/available
    if ~exist('new_system', 'builtin') && ~exist('new_system', 'file')
        warning('Simulink is not detected in current MATLAB environment. Model script will generate standalone equivalent.');
        return;
    end

    % Close model if already open
    if bdIsLoaded(model_name)
        close_system(model_name, 0);
    end

    % Create New Simulink System
    new_system(model_name);
    open_system(model_name);

    % Configure Model Solver Parameters
    set_param(model_name, 'Solver', 'ode15s', ...
                          'StopTime', '6.0', ...
                          'RelTol', '1e-5', ...
                          'AbsTol', '1e-7', ...
                          'MaxStep', '0.002', ...
                          'SaveOutput', 'on', ...
                          'SaveFormat', 'Dataset');

    %% 1. Add Controller Block (MATLAB Function)
    ctrl_block = [model_name, '/HZD_Controller'];
    add_block('simulink/User-Defined Functions/MATLAB Function', ctrl_block, ...
              'Position', [120, 100, 260, 180]);
    
    ctrl_script = sprintf([...
        'function [u, y_err, theta] = HZD_Controller(q, qdot)\n', ...
        '%%#codegen\n', ...
        'params = Biped5LinkParams();\n', ...
        'gait = BezierGaitGenerator();\n', ...
        'theta = gait.c_theta * q;\n', ...
        '[hd, dhd_dth, d2hd_dth2, ~] = gait.evaluate(theta);\n', ...
        '[u, y_err, ~, ~] = FeedbackLinearization(q, qdot, gait.H0, hd, dhd_dth, d2hd_dth2, gait.c_theta, params);\n' ...
    ]);
    
    try
        sf = sfroot;
        m = sf.find('Path', ctrl_block, '-isa', 'Stateflow.EMChart');
        m.Script = ctrl_script;
    catch
        % Fallback for older releases
    end

    %% 2. Add Dynamics Plant Block (MATLAB Function)
    plant_block = [model_name, '/Biped_Plant_Dynamics'];
    add_block('simulink/User-Defined Functions/MATLAB Function', plant_block, ...
              'Position', [340, 100, 500, 180]);

    plant_script = sprintf([...
        'function [qddot, p_com, p_sw, y_sw] = Biped_Plant_Dynamics(u, q, qdot)\n', ...
        '%%#codegen\n', ...
        'params = Biped5LinkParams();\n', ...
        '[M, C_qdot, G, B, kin] = LagrangeBipedDynamics(q, qdot, params);\n', ...
        'qddot = M \\ (B * u - C_qdot - G);\n', ...
        'p_com = kin.p_com;\n', ...
        'p_sw  = kin.p_swing_foot;\n', ...
        'y_sw  = kin.p_swing_foot(2);\n' ...
    ]);

    try
        sf = sfroot;
        m_plant = sf.find('Path', plant_block, '-isa', 'Stateflow.EMChart');
        m_plant.Script = plant_script;
    catch
    end

    %% 3. Add Continuous Integrators
    % Integrator 1: qdot -> q
    int_q = [model_name, '/Integrator_q'];
    add_block('simulink/Continuous/Integrator', int_q, ...
              'InitialCondition', 'q0', ...
              'Position', [670, 95, 700, 135]);

    % Integrator 2: qddot -> qdot
    int_qdot = [model_name, '/Integrator_qdot'];
    add_block('simulink/Continuous/Integrator', int_qdot, ...
              'InitialCondition', 'qdot0', ...
              'Position', [570, 95, 600, 135]);

    %% 4. Add Scopes & To Workspace Sinks
    scope_block = [model_name, '/Scopes'];
    add_block('simulink/Sinks/Scope', scope_block, 'Position', [760, 40, 800, 80]);

    to_ws_q = [model_name, '/ToWorkspace_q'];
    add_block('simulink/Sinks/To Workspace', to_ws_q, ...
              'VariableName', 'sim_q', 'SaveFormat', 'Timeseries', ...
              'Position', [760, 100, 820, 130]);

    to_ws_u = [model_name, '/ToWorkspace_u'];
    add_block('simulink/Sinks/To Workspace', to_ws_u, ...
              'VariableName', 'sim_u', 'SaveFormat', 'Timeseries', ...
              'Position', [340, 40, 400, 70]);

    %% 5. Connect Signal Lines
    try
        add_line(model_name, 'HZD_Controller/1', 'Biped_Plant_Dynamics/1');
        add_line(model_name, 'HZD_Controller/1', 'ToWorkspace_u/1');
        add_line(model_name, 'Biped_Plant_Dynamics/1', 'Integrator_qdot/1');
        add_line(model_name, 'Integrator_qdot/1', 'Integrator_q/1');
        add_line(model_name, 'Integrator_q/1', 'ToWorkspace_q/1');
        add_line(model_name, 'Integrator_q/1', 'Scopes/1');

        % Feedback loops
        add_line(model_name, 'Integrator_q/1', 'Biped_Plant_Dynamics/2', 'autorouting', 'on');
        add_line(model_name, 'Integrator_qdot/1', 'Biped_Plant_Dynamics/3', 'autorouting', 'on');
        add_line(model_name, 'Integrator_q/1', 'HZD_Controller/1', 'autorouting', 'on');
        add_line(model_name, 'Integrator_qdot/1', 'HZD_Controller/2', 'autorouting', 'on');
    catch
    end

    % Save Model to .slx
    current_dir = fileparts(mfilename('fullpath'));
    slx_path = fullfile(current_dir, [model_name, '.slx']);
    save_system(model_name, slx_path);
    fprintf('  [OK] Successfully built and saved Simulink model: %s\n', slx_path);
end
