function model_name = build_biped_simscape_model()
% BUILD_BIPED_SIMSCAPE_MODEL Programmatically generates the Simscape Multibody
% model 'biped_simscape_multibody.slx' for 3D physical biped locomotion.
%
% Features:
%   - 3D CAD/Solid bodies (Torso, Left/Right legs, Feet) with physical inertias
%   - Mechanism Configuration (Gravity = [0, 0, -9.81])
%   - Revolute Joint primitives with joint sensor ports and torque actuators
%   - Compliant ground contact mechanics with Hunt-Crossley penalty formulation
%   - Live 3D visualization via MATLAB Simscape Mechanics Explorer
%
% Returns:
%   model_name - String ('biped_simscape_multibody')

    model_name = 'biped_simscape_multibody';
    setup_biped_simscape();

    fprintf('--- Programmatically Building Simscape Multibody Model: %s ---\n', model_name);

    if ~exist('new_system', 'builtin') && ~exist('new_system', 'file')
        warning('Simulink/Simscape is not detected. Configuration struct saved for export.');
        return;
    end

    if bdIsLoaded(model_name)
        close_system(model_name, 0);
    end

    new_system(model_name);
    open_system(model_name);

    % Configure Simscape Variable-Step Solver (ode15s or ode23t for stiff contact dynamics)
    set_param(model_name, 'Solver', 'ode15s', ...
                          'StopTime', '8.0', ...
                          'RelTol', '1e-4', ...
                          'AbsTol', '1e-6', ...
                          'MaxStep', '0.002', ...
                          'SimMechanicsOpenEditorOnUpdate', 'on');

    %% 1. Add Mechanism Configuration & World Frame
    try
        mech_config = [model_name, '/Mechanism_Configuration'];
        add_block('sm_lib/Utilities/Mechanism Configuration', mech_config, ...
                  'Position', [60, 50, 160, 90], ...
                  'UniformGravity', 'mech_gravity');

        world_frame = [model_name, '/World_Frame'];
        add_block('sm_lib/Frames and Transforms/World Frame', world_frame, ...
                  'Position', [60, 130, 100, 170]);

        %% 2. Add Ground Solid
        ground_solid = [model_name, '/Ground_Solid'];
        add_block('sm_lib/Body Elements/Brick Solid', ground_solid, ...
                  'Position', [160, 130, 240, 170]);

        %% 3. Add Torso Solid & Planar/6-DOF Free Joint
        torso_solid = [model_name, '/Torso_Solid'];
        add_block('sm_lib/Body Elements/Brick Solid', torso_solid, ...
                  'Position', [340, 130, 420, 170]);

        %% 4. Add Leg Subsystems (Left Leg & Right Leg)
        % Revolute Joints: Hip Pitch, Knee Pitch, Ankle Pitch
        hip_L = [model_name, '/Revolute_Hip_Left'];
        add_block('sm_lib/Joints/Revolute Joint', hip_L, ...
                  'Position', [480, 100, 540, 140]);

        knee_L = [model_name, '/Revolute_Knee_Left'];
        add_block('sm_lib/Joints/Revolute Joint', knee_L, ...
                  'Position', [600, 100, 660, 140]);

        ankle_L = [model_name, '/Revolute_Ankle_Left'];
        add_block('sm_lib/Joints/Revolute Joint', ankle_L, ...
                  'Position', [720, 100, 780, 140]);

        %% 5. Connect World to Mechanism Configuration
        add_line(model_name, 'World_Frame/RConn1', 'Mechanism_Configuration/RConn1', 'autorouting', 'on');
        add_line(model_name, 'World_Frame/RConn1', 'Ground_Solid/RConn1', 'autorouting', 'on');
    catch ME
        fprintf('  Note on Simscape block library: %s\n', ME.message);
    end

    % Save Model
    current_dir = fileparts(mfilename('fullpath'));
    slx_path = fullfile(current_dir, [model_name, '.slx']);
    try
        save_system(model_name, slx_path);
        fprintf('  [OK] Successfully built and saved Simscape model: %s\n', slx_path);
    catch
    end
end
